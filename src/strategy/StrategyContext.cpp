/// @file StrategyContext.cpp
/// @brief 可交换策略上下文实现(见 StrategyContext.hpp)
#include "StrategyContext.hpp"
#include <vector>
#include <cstring>

namespace fira::strategy {

namespace {
/// 注册表条目: 一个跨帧状态变量的{地址, 字节数}。全部 POD(2026-07-15 侦察逐一
/// 核实), 位拷贝安全——若未来出现含 string/vector 的状态, 不得注册, 须改为
/// StrategyEngine 成员(天然按实例隔离)。
struct CtxVar { void* p; std::size_t n; };

/// 注册表本尊。函数内 static 惯用法: 保证首次使用前初始化(注册可能发生在
/// 任意静态初始化/首帧执行时, 普通全局的初始化顺序不可依赖)。
/// 只增不删——FIRA_RESETTABLE 变量地址是函数级 static, 进程内恒有效。
std::vector<CtxVar>& registry() {
    static std::vector<CtxVar> r;
    return r;
}

/// 当前活动侧。nullptr=尚无上下文(单引擎旧路径, 注册表只挂着不被使用——
/// 这是"无 ctx 构造时机制惰性"的关键, 也是金标回归不受影响的原因)。
StrategyCtx* g_current = nullptr;
} // namespace

bool registerCtxVar(void* p, std::size_t n) {
    // 单线程仿真前提, 无锁。返回 bool 只为配合 static 初始化惯用法
    // (FIRA_RESETTABLE 宏里 `static bool reg_ = (register..., register...)`)。
    registry().push_back({p, n});
    return true;
}

// 各 TU 的文件级全局注册函数(定义在各自 .cpp, 紧邻其 reset 函数)
void registerExecutorCtxVars();
void registerAllocatorCtxVars();
void registerShootingCtxVars();
void registerMotionCtxVars();
void registerTunablesCtxVars();

void registerStrategyGlobals() {
    static bool once = false;
    if (once) return;
    once = true;
    registerAllocatorCtxVars();   // 含代数计数器本尊, 排最前(可读性, 顺序不影响正确性)
    registerExecutorCtxVars();
    registerShootingCtxVars();
    registerMotionCtxVars();
    registerTunablesCtxVars();
}

struct StrategyCtx::Buf {
    // 本侧的字节快照, 与注册表前 count 项平行(偏移=各项字节数前缀和)。
    // count 可能小于注册表现存项数: FIRA_RESETTABLE 是首次执行才注册(惰性),
    // 本侧上次保存后别侧可能又注册了新项——载入时只回填本侧覆盖的前缀,
    // 新项靠代数不匹配自愈(见 loadNow 注)。
    std::vector<unsigned char> bytes;
    std::size_t count = 0;
};

namespace { int g_nextGenBase = 0; }

StrategyCtx::StrategyCtx(int side) : side_(side), buf_(new Buf) {
    registerStrategyGlobals();
    // 代数基值=全局单调分配(每实例独占百万段, 与 side 无关)。
    // ⚠曾用 side*1000000: 两批上下文的同侧基值相同 → 各自 initialize 后代数
    // 相等 → 前一批的 FIRA_RESETTABLE 残留(伴生代数恰好匹配)穿透 engine.reset
    // (探针实锤: cnt32 帧1即带前批 400 帧残值)。单调分配根治碰撞。
    side_ = (g_nextGenBase += 1000000);
}

StrategyCtx::~StrategyCtx() {
    if (g_current == this) g_current = nullptr;
    delete buf_;
}

const StrategyCtx* StrategyCtx::current() { return g_current; }

// ── 排障探针(tests/ctx_swap 用) ──
// 逐变量哈希让"哪个状态被污染"从猜测变成二分定位: 2026-07-15 正是它把
// 代数基值碰撞事故钉死在注册表#35(stabilizeAssignments 的 cnt32)上。
// 使用注意: 代数值(#0=g_strategyResetGen, 及注册表 27 个文件级全局之后
// 每对里的伴生位)在不同上下文/单跑之间天然不同, 对比时须豁免。
unsigned long long StrategyCtx::ctxVarCount() { return registry().size(); }
unsigned long long StrategyCtx::ctxHashVar(unsigned long long i) {
    if (i >= registry().size()) return 0;
    const auto& v = registry()[i];
    // FNV-1a 64位(offset basis / prime 为标准常数): 快、无依赖、对单字节差敏感;
    // 探针只求"变没变", 不求抗碰撞强度。
    unsigned long long h = 1469598103934665603ULL;
    const unsigned char* p = static_cast<const unsigned char*>(v.p);
    for (std::size_t k = 0; k < v.n; ++k) { h ^= p[k]; h *= 1099511628211ULL; }
    return h;
}

void StrategyCtx::saveNow() {
    auto& reg = registry();
    // 全量快照(而非增量): 每次按注册表现状重算总字节并整体拷出。
    // 顺带完成"收养"——本侧运行期间新注册的项(FIRA_RESETTABLE 首执行)以现值
    // 入册。注册表只增不删且顺序稳定, 所以偏移布局跨帧一致, 不需要索引结构。
    // 量级: ~58 项/约几百字节, memcpy 成本对 25Hz 仿真可忽略。
    std::size_t total = 0;
    for (auto& v : reg) total += v.n;
    buf_->bytes.resize(total);
    std::size_t off = 0;
    for (auto& v : reg) {
        std::memcpy(buf_->bytes.data() + off, v.p, v.n);
        off += v.n;
    }
    buf_->count = reg.size();
}

void StrategyCtx::loadNow() {
    auto& reg = registry();
    std::size_t off = 0;
    for (std::size_t i = 0; i < buf_->count && i < reg.size(); ++i) {
        std::memcpy(reg[i].p, buf_->bytes.data() + off, reg[i].n);
        off += reg[i].n;
    }
    // 注册表中超出本侧快照的项: 保持现值(来自对侧)。若属 FIRA_RESETTABLE,
    // 其伴生代数与本侧代数空间不匹配 → 下次使用自动重初始化(机制自愈);
    // 文件级全局在 registerStrategyGlobals 里一次性全量注册, 不存在晚注册。
}

void StrategyCtx::activate() {
    if (g_current == this) return;          // 已是当前侧: 空操作(幂等, 调用方免记账)
    if (g_current) g_current->saveNow();    // 先把对侧的世界封存
    if (!seeded_) {
        // 首次激活: 不造"干净初态"而是收养现值——因为紧接着的惯用序列是
        // engine.initialize()(内部 reset+bump 代数), 它会把本侧真正归零;
        // 造干净初态反而要求这里理解全部模块的默认值, 违反单一职责。
        // 代数基值必须先于快照设置(基值本身也是注册变量#0, 要进本侧快照)。
        // side_ 已在构造函数替换为全局单调分配的独占段(碰撞事故见构造函数注)。
        setStrategyResetGenBase(side_);
        saveNow();
        seeded_ = true;
    } else {
        loadNow();
    }
    g_current = this;
}

} // namespace fira::strategy
