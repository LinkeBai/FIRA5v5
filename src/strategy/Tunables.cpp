/// @file Tunables.cpp
/// @brief 策略可调参数层实现(见 Tunables.hpp)
#include "Tunables.hpp"
#include <cmath>       // lround(策略矩阵整型参数取整)
#include <algorithm>   // min/max(参数界钳制)

namespace fira::strategy {

static Tunables g_tun{};        // 默认构造 = 忠实旧版常量
// 静层快照(L2 动静统一, 2026-07-18): setTunables 时定格, 供矩阵作"静态基线"。
// 缺省=忠实 ⇒ 旧纯 policy 档(静层未注入)行为逐位不变; L2 合体档注入 L1 站位
// 签名后, conf=0(全盲)回落到该签名而非忠实——"L1 站位签名全盲也在场"。
// applyPolicyMatrix 直写 g_tun 不经 setTunables ⇒ 快照帧间恒稳, 无复利漂移。
static Tunables g_staticBase{};

const Tunables& tun() { return g_tun; }
void setTunables(const Tunables& t) { g_tun = t; g_staticBase = t; }
void resetTunables() { g_tun = Tunables{}; g_staticBase = Tunables{}; }

// ── 条件化策略矩阵(见 .hpp 契约说明; L2 升维 20 行, 2026-07-18) ──
static PolicyMatrix g_policy;
void setPolicyMatrix(const PolicyMatrix& p) { g_policy = p; }
const PolicyMatrix& policyMatrix() { return g_policy; }

// 快层诊断快照(纯观测, 不注册ctx)
static PolicyDiag g_policyDiag;
const PolicyDiag& policyDiag() { return g_policyDiag; }

void applyPolicyMatrix(const double phi[kPolicyFeat], double conf) {
    // 参数界=驱动器基因界的镜像(两处必须同步改; fullbackX下界16=门区红线,
    // vertGuardXLim上界40<禁区41红线; L1 带界区间互不重叠=构造上不可能翻转):
    //   行0-8:  蓄力系数 蓄帧 射环 逼近  后卫速 门速 门移速 后卫x 护球x
    //   行9-19: 护上带下/上 护下带下/上 垂直上y 垂直下y 垂直x限
    //           协助滞后x/y 埋伏远 埋伏近
    //   行20-30(v4 第四批, 2026-07-24): 压浅 压深 压上限U/D 深地板 沉偏
    //           前压帽 攻纵深 攻侧偏 攻挂线 回防门
    static const double LOs[kPolicyOut] = {
        0.80, 10, 1, 0.90,  50,  50,  50, 16, 25,
          70, 110, 35,  75, 115,  30,  25, 20, 15, 25, 20,
           6, 16, 50, 45, 39, 0, 38, 30, 10, 100, 2};
    static const double HIs[kPolicyOut] = {
        1.60, 80, 8, 1.60, 110, 110, 110, 60, 80,
         100, 150, 65, 105, 150,  65,  40, 55, 45, 55, 45,
          30, 45, 100, 85, 55, 12, 75, 70, 45, 140, 4};
    const Tunables& base = g_staticBase;   // 静态基线=静层快照(缺省=忠实)
    const double p0[kPolicyOut] = {
        base.endVXishu, (double)base.windupFrames, (double)base.shootLoops,
        base.approachGain, base.fullbackSpeed, base.goalieSpeed,
        base.goalieMoveSpeed, base.fullbackX, base.guardMidX,
        base.guardUpBandLo, base.guardUpBandHi, base.guardDnBandLo,
        base.guardDnBandHi, base.vertGuardUpY, base.vertGuardDnY,
        base.vertGuardXLim, base.assistLagX, base.assistLagY,
        base.assistShootDist, base.assistShootDistNear,
        base.pressShallow, base.pressDeep, base.pressMaxUp, base.pressMaxDn,
        base.pressFloorDn, base.sinkOffset, base.pushCap, base.atkDepth,
        base.atkSideOff, base.atkArmX, base.atkOppBack};
    Tunables t = g_tun;   // 20 个矩阵参数下面全量重算(基线取快照, 帧间无累积);
                          // 未来新增的非矩阵字段经此穿透
    for (int r = 0; r < kPolicyOut; ++r) {
        double d = g_policy.b[r];
        for (int c = 0; c < kPolicyFeat; ++c) d += g_policy.W[r][c] * phi[c];
        // conf=0 ⇒ p0+0.0 逐位=静态基线(IEEE: x+0.0==x, 参数皆正无-0边界) → 硬契约
        // (驱动器进化出的静层必在 [LO,HI] 内 ⇒ 钳制在 conf=0 时为恒等)
        double v = p0[r] + conf * d;
        v = std::min(HIs[r], std::max(LOs[r], v));
        g_policyDiag.base[r]   = p0[r];   // 诊断快照(不影响下方决策赋值)
        g_policyDiag.actual[r] = v;
        switch (r) {
        case 0:  t.endVXishu = v; break;
        case 1:  t.windupFrames = (int)std::lround(v); break;
        case 2:  t.shootLoops = (int)std::lround(v); break;
        case 3:  t.approachGain = v; break;
        case 4:  t.fullbackSpeed = v; break;
        case 5:  t.goalieSpeed = v; break;
        case 6:  t.goalieMoveSpeed = v; break;
        case 7:  t.fullbackX = v; break;
        case 8:  t.guardMidX = v; break;
        case 9:  t.guardUpBandLo = v; break;
        case 10: t.guardUpBandHi = v; break;
        case 11: t.guardDnBandLo = v; break;
        case 12: t.guardDnBandHi = v; break;
        case 13: t.vertGuardUpY = v; break;
        case 14: t.vertGuardDnY = v; break;
        case 15: t.vertGuardXLim = v; break;
        case 16: t.assistLagX = v; break;
        case 17: t.assistLagY = v; break;
        case 18: t.assistShootDist = v; break;
        case 19: t.assistShootDistNear = v; break;
        case 20: t.pressShallow = v; break;
        case 21: t.pressDeep = v; break;
        case 22: t.pressMaxUp = v; break;
        case 23: t.pressMaxDn = v; break;
        case 24: t.pressFloorDn = v; break;
        case 25: t.sinkOffset = v; break;
        case 26: t.pushCap = v; break;
        case 27: t.atkDepth = v; break;
        case 28: t.atkSideOff = v; break;
        case 29: t.atkArmX = v; break;
        case 30: t.atkOppBack = v; break;
        }
    }
    g_tun = t;
    g_policyDiag.conf = conf;
    g_policyDiag.valid = true;
}

// 上下文注册: 当前生效参数+静层快照+策略矩阵(自博弈双引擎各持一套 → 必须随上下文换)
bool registerCtxVar(void* p, decltype(sizeof(int)) n);   // 声明见 StrategyContext
void registerTunablesCtxVars() {
    registerCtxVar(&g_tun, sizeof(g_tun));
    registerCtxVar(&g_staticBase, sizeof(g_staticBase));
    registerCtxVar(&g_policy, sizeof(g_policy));
}

} // namespace fira::strategy
