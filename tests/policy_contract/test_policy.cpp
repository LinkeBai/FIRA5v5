/// @file test_policy.cpp
/// @brief 条件化策略矩阵的安全契约单测(世界模型v2, 2026-07-16)。
///
/// 契约(用户硬要求②"检测不到也不会崩"的可断言形式):
///   ① 全盲契约: 矩阵任意非零 + 场上无对手 → conf 恒 0 → 输出逐位=忠实纯跑;
///   ② 零矩阵契约: 有对手 + W=b=0 → 增量恒 0 → 输出逐位=忠实纯跑;
///   ③ 非空性: 有对手 + 非零矩阵 → 输出应在某帧偏离忠实(证明矩阵真在起作用,
///      防"契约靠矩阵失活白过"的假阳性)。
/// L2 动静统一升维(2026-07-18)新增:
///   ④ 静层契约: 注入非忠实静层(L1 站位签名) + 热矩阵 + 无对手 → conf 恒 0
///      → 输出逐位=同静层矩阵关纯跑("全盲回落点=静层而非忠实"的可断言形式);
///   ⑤ 站位行活性: 行0-8全零 + 仅行9-19非零 + 有对手 → 输出应偏离忠实
///      (证明新增的 11 个站位行真被消费——直接抓"switch 漏行"类缺陷)。
///
/// g++ -std=c++17 -O1 -Isrc src/strategy/*.cpp src/core/Geometry.cpp src/core/Log.cpp \
///     tests/policy_contract/test_policy.cpp -o tests/policy_contract/test_policy.exe
#include "strategy/StrategyEngine.hpp"
#include "strategy/Tunables.hpp"
#include <cstdio>
#include <cmath>
#include <vector>

using namespace fira;
using namespace fira::strategy;

static int failures = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { std::printf("  FAIL: %s\n", msg); ++failures; } \
    else         { std::printf("  ok:   %s\n", msg); } \
} while (0)

// 动态脚本盘面(与 tests/ctx_swap 同族): withOpp=false 时对手整队缺席
static VisionResult scriptVision(int f, bool withOpp) {
    VisionResult v{};
    v.numOurRobots = 5;
    auto put = [&](int i, int id, double wx, double wy, double th) {
        v.robotIDs[i] = id;
        v.ourRobots[i] = Pose2D{wx, 180.0 - wy, -th};
    };
    double s = std::sin(f * 0.045), c = std::cos(f * 0.03);
    put(0, 0, 60 + 40 * s, 90 + 30 * c, 0.3 * s);
    put(1, 1, 95 + 30 * c, 70 + 20 * s, -0.2 * c);
    put(2, 2, 25, 100 + 10 * s, 0.1);
    put(3, 3, 25, 80 - 10 * s, -0.1);
    put(4, 4, 8, 90, 0.0);
    if (withOpp) {
        v.numOpponents = 5;
        for (int i = 0; i < 5; ++i)   // 对手持续跑动(让 conf 升满、特征活跃)
            v.opponents[i] = Vec2{150 + 25 * std::sin(f * 0.04 + i),
                                  180.0 - (40 + 25 * i + 8 * c)};
    }
    v.ball = Vec2{110 + 70 * s, 180.0 - (90 + 40 * c)};
    v.ballVisible = true;
    return v;
}

using Trace = std::vector<std::array<WheelVelocity, 12>>;

static Trace run(bool policyOn, const PolicyMatrix& pm, bool withOpp, int frames,
                 const Tunables* staticLayer = nullptr) {
    resetTunables();
    if (staticLayer) setTunables(*staticLayer);   // 静层注入(快照=矩阵基线, L2 ④用)
    setPolicyMatrix(pm);
    GameConfig cfg;
    cfg.policyMatrix = policyOn;
    StrategyEngine eng;
    eng.initialize(cfg);
    Trace tr;
    for (int f = 1; f <= frames; ++f) {
        std::array<WheelVelocity, 12> o{};
        eng.step(scriptVision(f, withOpp), o);
        tr.push_back(o);
    }
    return tr;
}

static int firstDiff(const Trace& a, const Trace& b) {
    for (size_t f = 0; f < a.size() && f < b.size(); ++f)
        for (int c = 1; c <= 5; ++c)
            if (a[f][c].left != b[f][c].left || a[f][c].right != b[f][c].right)
                return (int)f + 1;
    return -1;
}

int main() {
    const int FRAMES = 500;
    PolicyMatrix zero{};                       // 全零矩阵
    PolicyMatrix hot{};                        // 非零矩阵: 每行首列+偏置都给劲
    for (int r = 0; r < kPolicyOut; ++r) {
        hot.W[r][0] = 5.0; hot.W[r][8] = -4.0;
        hot.b[r] = (r % 2) ? 6.0 : -6.0;
    }
    hot.active = zero.active = true;

    Trace faithNoOpp = run(false, zero, false, FRAMES);   // 忠实纯跑(无对手)
    Trace faithOpp   = run(false, zero, true,  FRAMES);   // 忠实纯跑(有对手)

    // ① 全盲契约: 热矩阵+无对手 ⇒ 逐位忠实
    {
        Trace t = run(true, hot, false, FRAMES);
        int d = firstDiff(faithNoOpp, t);
        if (d > 0) std::printf("  [盲] 首个分歧帧 %d\n", d);
        CHECK(d < 0, "①全盲契约: 热矩阵+全场无对手 500帧 输出逐位=忠实");
    }
    // ② 零矩阵契约: 有对手+零矩阵 ⇒ 逐位忠实
    {
        Trace t = run(true, zero, true, FRAMES);
        int d = firstDiff(faithOpp, t);
        if (d > 0) std::printf("  [零] 首个分歧帧 %d\n", d);
        CHECK(d < 0, "②零矩阵契约: 有对手+W=b=0 500帧 输出逐位=忠实");
    }
    // ③ 非空性: 有对手+热矩阵 ⇒ 必须在某帧偏离
    {
        Trace t = run(true, hot, true, FRAMES);
        int d = firstDiff(faithOpp, t);
        std::printf("  [热] 首个分歧帧 %d\n", d);
        CHECK(d > 0, "③非空性: 有对手+热矩阵 应偏离忠实(矩阵真在生效)");
    }
    // ⑥ 诊断快照数据链(2026-07-24 用户终审: 31量+12特征 真的计算+应用+可记录?)
    //    ——LOGI("快层...") 打的就是 policyDiag; 此测证明该快照非空且=生效参数。
    {
        run(true, hot, true, FRAMES);          // 有对手+热矩阵跑满, g_policyDiag=末帧
        const PolicyDiag& pd = policyDiag();
        CHECK(pd.valid, "⑥a 快照valid: applyPolicyMatrix 每帧真填了 policyDiag(记录源)");
        CHECK(pd.conf > 0.5, "⑥b conf爬起: 有对手500帧后 obsConf>0.5(12特征真在被观测)");
        int nDiff = 0; double maxD = 0; int argMax = -1;
        for (int r = 0; r < kPolicyOut; ++r) {
            double delta = std::fabs(pd.actual[r] - pd.base[r]);
            if (delta > 1e-9) ++nDiff;
            if (delta > maxD) { maxD = delta; argMax = r; }
        }
        std::printf("  [审计] 末帧 conf=%.2f, 31量中 %d 个被动层调整, 最大增量 行%d Δ%.2f\n",
                    pd.conf, nDiff, argMax, maxD);
        CHECK(nDiff > 0, "⑥c 计算: 31量中至少一个 actual≠base(动层真算了增量)");
        CHECK(std::fabs(tun().pressShallow - pd.actual[20]) < 1e-9,
              "⑥d 应用: tun().pressShallow == 快照actual[20](算出即写进驱动小车的参数)");
        CHECK(std::fabs(tun().fullbackX - pd.actual[7]) < 1e-9,
              "⑥e 应用: tun().fullbackX == 快照actual[7]");
    }

    // ── L2 动静统一升维(2026-07-18) ──
    // 非忠实静层: r31 站位签名(值全在驱动器基因界内 ⇒ conf=0 时钳制为恒等)
    Tunables r31{};
    r31.endVXishu = 0.8951; r31.windupFrames = 26;  r31.shootLoops = 4;
    r31.approachGain = 1.1351; r31.fullbackSpeed = 87.70;
    r31.goalieSpeed = 60.77;   r31.goalieMoveSpeed = 78.72;
    r31.fullbackX = 43.74;     r31.guardMidX = 65.46;
    r31.guardUpBandLo = 94.81; r31.guardUpBandHi = 131.67;
    r31.guardDnBandLo = 47.12; r31.guardDnBandHi = 87.02;
    r31.vertGuardUpY = 132.64; r31.vertGuardDnY = 50.05;
    r31.vertGuardXLim = 29.46; r31.assistLagX = 37.72; r31.assistLagY = 45.0;
    r31.assistShootDist = 32.37; r31.assistShootDistNear = 37.77;

    // ④ 静层契约: 静层+热矩阵+无对手 ⇒ 逐位=同静层矩阵关纯跑(回落点=静层)
    {
        Trace base = run(false, zero, false, FRAMES, &r31);   // 静层纯跑(矩阵关)
        Trace t    = run(true,  hot,  false, FRAMES, &r31);   // 静层+热矩阵+全盲
        int d = firstDiff(base, t);
        if (d > 0) std::printf("  [静层盲] 首个分歧帧 %d\n", d);
        CHECK(d < 0, "④静层契约: 非忠实静层+热矩阵+无对手 500帧 输出逐位=静层纯跑");
        // 静层本身必须真的不同于忠实(防"静层没注进去所以白过"的假阳性)
        int d2 = firstDiff(faithNoOpp, base);
        std::printf("  [静层活性] 静层纯跑 vs 忠实纯跑 首个分歧帧 %d\n", d2);
        CHECK(d2 > 0, "④静层活性: r31 静层纯跑应偏离忠实(签名真在场)");
    }
    // ⑤ 站位行活性: 行0-8全零 + 仅行9-19非零 ⇒ 有对手时应偏离忠实
    {
        PolicyMatrix sta{};
        for (int r = kPolicyOutLegacy; r < kPolicyOut; ++r) {
            sta.W[r][0] = 8.0; sta.W[r][8] = -6.0;
            sta.b[r] = (r % 2) ? 10.0 : -10.0;
        }
        sta.active = true;
        Trace t = run(true, sta, true, FRAMES);
        int d = firstDiff(faithOpp, t);
        std::printf("  [站位行] 首个分歧帧 %d\n", d);
        CHECK(d > 0, "⑤站位行活性: 仅行9-19非零 应偏离忠实(11 站位行真被消费)");
    }

    std::printf(failures ? "\nRESULT FAIL (%d)\n" : "\nRESULT PASS\n", failures);
    return failures ? 1 : 0;
}
