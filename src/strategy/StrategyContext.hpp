#pragma once
/// @file StrategyContext.hpp
/// @brief 可交换策略上下文 —— 自博弈基建(世界模型v2, 2026-07-15)
///
/// 【问题】策略层有 ~58 个跨帧可变状态活在 StrategyEngine 类外(文件级全局
/// g_secondpt/g_robotY1/分配器族/射门族/Tunables/运动参数 + FIRA_RESETTABLE
/// 函数级 static 30 处)——同进程两个引擎实例交替 step 必互相污染
/// (实锤: 同基因两 verify 10:5 vs 3:5)。
///
/// 【解法】注册表+整体位拷贝: 所有类外跨帧状态注册 {地址,字节数}(全部 POD,
/// 侦察 2026-07-15 逐一核实), 每侧引擎持一个 StrategyCtx, step 前 activate():
/// 保存当前侧字节 → 载入本侧字节。FIRA_RESETTABLE 宏自注册(首次执行登记);
/// 文件级全局按 TU 显式注册(registerStrategyGlobals)。
///
/// 【代数空间隔离】每侧上下文占独立 resetGen 数段(base=side*1000000):
/// 晚注册变量首次从对侧漏值时, 其伴生 _resetGen_ 与本侧代数必不相等 →
/// FIRA_RESETTABLE 自动重初始化——机制自愈, 无需注册顺序保证。
///
/// 【恒等性金标】机制激活+单引擎: eval-one faithful@900 必须逐位 -77.1900
/// (save/restore 往返 = 恒等变换)。
#include <cstddef>

namespace fira::strategy {

/// 注册一个跨帧状态变量(POD)。返回 true 供 static 初始化惯用法。线程不安全(单线程仿真)。
bool registerCtxVar(void* p, std::size_t n);

/// 注册 5 个 TU 的文件级全局(RoleExecutor/RoleAllocator/Shooting/MotionControl/
/// Tunables)。幂等; 首个 StrategyCtx 构造时自动调用。
void registerStrategyGlobals();

/// 把 resetGen 计数器设到指定基值(上下文代数空间隔离用)。
void setStrategyResetGenBase(int base);

class StrategyCtx {
public:
    /// side: 1/2/...(决定代数空间基值)。构造不做快照, 首次 activate 时以
    /// "当时的现值"为本侧初始(两侧引擎各自 initialize 后自然分道)。
    explicit StrategyCtx(int side);
    ~StrategyCtx();   // 若为当前侧则注销(防悬垂 current 指针对尸体 saveNow=UB)

    /// 切换到本侧: 保存当前活动侧的所有注册状态 → 载入本侧。
    /// 已是当前侧则为空操作。首次激活=收养现值+设代数基。
    void activate();

    /// 当前活动侧指针(诊断)。
    static const StrategyCtx* current();

    /// 诊断: 注册表变量数 / 第 i 个变量现值的 FNV 哈希(隔离性排障探针)。
    static unsigned long long ctxVarCount();
    static unsigned long long ctxHashVar(unsigned long long i);

private:
    void saveNow();     // 现值 → 本侧缓冲(自动扩容容纳晚注册变量)
    void loadNow();     // 本侧缓冲 → 现值(只写本侧已有的前缀)
    int side_;
    bool seeded_ = false;
    // 缓冲与注册表平行(偏移由注册表决定); 用 vector<unsigned char> 免手工管理
    struct Buf;
    Buf* buf_;
};

} // namespace fira::strategy
