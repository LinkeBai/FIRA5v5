/// @file FormationManager.cpp
/// @brief 阵型管理完整实现 — 移植自 taskDecompose() (line 15820) + formInterpret() (line 15920)
/// @date 2026-07-06
///
/// 阵型数据库包含 15 种阵型，覆盖：
///   - 常规阵型 (0-7): 防守/平衡/进攻/边路/压迫
///   - 开球阵型 (100-101): 我方开球/对方开球
///   - 定位球阵型 (102-106): 点球/任意球/球门球/争球/罚球
///
/// 每个阵型定义 5 个角色编号，对应 5 个机器人：
///   角色 1   = 守门员 (Goalie)
///   角色 2-4 = 后卫/边后卫 (Defender, LeftBack, RightBack)
///   角色 5-6 = 中场/进攻中场 (Midfielder, Attacker)
///   角色 7-8 = 边锋 (LeftWing, RightWing)
///   角色 9-10 = 清道夫/组织核心 (Sweeper, Playmaker)

#include "FormationManager.hpp"
#include "Tunables.hpp"   // v4进攻协同·派发真射手门控(tun().guardBallSide)

namespace fira::strategy {

// ═══════════════════════════════════════════════════════════════
//  阵型数据库 (Formation Database)
//  格式: {阵型编号, {GK角色, 后卫, 中场/后卫, 中场/前锋, 前锋/边锋}}
// ═══════════════════════════════════════════════════════════════

static const Formation g_formations[] = {
    // ── 常规阵型 ──────────────────────────────────────────
    {0,  {1, 2, 5, 6, 8}},     // 标准防守阵型: 1-2-1-1
                                //   GK(1) + 后卫(2) + 中场(5) + 前锋(6) + 边锋(8)

    {1,  {1, 2, 5, 7, 6}},     // 标准平衡阵型: 1-1-1-1-1
                                //   GK(1) + 后卫(2) + 中场(5) + 边锋(7) + 前锋(6)

    {2,  {1, 3, 4, 6, 7}},     // 进攻阵型: 1-2-0-1-1
                                //   GK(1) + 左后(3) + 右后(4) + 前锋(6) + 边锋(7)

    {3,  {1, 2, 6, 7, 8}},     // 2前锋进攻阵型: 1-1-0-2-1
                                //   GK(1) + 后卫(2) + 前锋(6) + 边锋(7) + 边锋(8)

    {4,  {1, 2, 3, 4, 5}},     // 防守墙阵型: 1-3-1-0-0
                                //   GK(1) + 后卫(2) + 左后(3) + 右后(4) + 中场(5)

    {5,  {1, 2, 5, 6, 9}},     // 1-3-1 阵型: 1-1-0-2-1
                                //   GK(1) + 后卫(2) + 中场(5) + 前锋(6) + 清道夫(9)

    {6,  {1, 2, 5, 7, 8}},     // 反击阵型: 1-1-0-1-2
                                //   GK(1) + 后卫(2) + 中场(5) + 边锋(7) + 边锋(8)

    {7,  {1, 3, 5, 6, 8}},     // 全场压迫阵型: 1-1-1-1-1
                                //   GK(1) + 左后(3) + 中场(5) + 前锋(6) + 边锋(8)

    // ── 开球阵型 ──────────────────────────────────────────
    {100, {1, 2, 5, 6, 7}},    // 我方开球阵型: 准备进攻
                                //   GK(1) + 后卫(2) + 中场(5) + 前锋(6) + 边锋(7)

    {101, {1, 2, 3, 4, 5}},    // 对方开球阵型: 全员防守
                                //   GK(1) + 后卫(2) + 左后(3) + 右后(4) + 中场(5)

    // ── 定位球阵型 ────────────────────────────────────────
    {102, {1, 2, 5, 6, 7}},    // 点球进攻 (PenaltyKick attack)
    {103, {1, 2, 5, 6, 7}},    // 任意球进攻 (FreeKick attack)
    {104, {1, 2, 3, 4, 5}},    // 球门球防守 (GoalKick defense)
    {105, {1, 2, 5, 6, 8}},    // 争球阵型 (FreeBall)
    {106, {1, 2, 5, 6, 7}},    // 罚球阵型 (PenaltyOnly)

    // ── 特殊阵型 ──────────────────────────────────────────
    {200, {1, 2, 5, 6, 7}},    // 角球进攻
    {201, {1, 2, 3, 4, 5}},    // 角球防守
};

static constexpr int kNumFormations =
    sizeof(g_formations) / sizeof(g_formations[0]);

// ═══════════════════════════════════════════════════════════════
//  阵型选择 (Formation Selection)
//  根据区域、比赛模式、开球状态选择最优阵型
// ═══════════════════════════════════════════════════════════════

int selectFormation(int zone, StartMode startMode, StartState startState,
                    bool isKickoff, int dqDirect, int startTimer) {
    // 老版 taskDecompose：常规比赛 dmformNo = areaNo（阵型号直接等于区号 1-32），
    // 仅开球/定位球阶段覆盖为 100-109。
    // 点球我方开球(旧 line 15874-15885): 前 11 帧按抽签方向出弧线开局
    // (DEDQDirect 0→108 右拐 / 2→109 左拐 / 其余→102 直线), timer>11 后转 102 直冲。
    const bool atk = (startState == StartState::Attack);
    if (isKickoff) {
        switch (startMode) {
            case StartMode::NormalStart: return atk ? 100 : 101;
            case StartMode::PenaltyKick:
                if (!atk) return 103;
                if (startTimer > 11) return 102;
                return dqDirect == 0 ? 108 : (dqDirect == 2 ? 109 : 102);
            case StartMode::FreeKick:    return atk ? 104 : 105;
            case StartMode::FreeBall:    return 106;
            case StartMode::GoalKick:    return 107;
            case StartMode::PenaltyOnly: return 106;
        }
    }
    return zone;   // 常规比赛：阵型号 = 区号
}

// ═══════════════════════════════════════════════════════════════
//  阵型解析 (Formation → Role Array)
//  忠实移植老版 formInterpret() (DecisionMakingx.cpp:15920-16694)
//  返回 roles[0..3]=场上 4 车角色, roles[4]=第 5 车固定守门员(老版角色 12)。
//  角色号沿用老版 charInterpret 编号（与 RoleExecutor 对齐）。
// ═══════════════════════════════════════════════════════════════

std::array<int, 5> interpretFormation(int formNumber, int iWarningFlag,
                                      int down, int flag1, Vec2 ball,
                                      StartState startState) {
    const bool wf0 = (iWarningFlag == 0);   // 我方防守框内挤压标志
    auto mk = [](int a, int b, int c, int d) -> std::array<int, 5> {
        return {a, b, c, d, 12};            // 第 5 位固定守门员
    };

    switch (formNumber) {
    case 1:  return wf0 ? mk(1,27,20,7)  : mk(20,7,1,27);
    case 2:  return wf0 ? mk(27, ball.y>144?1:29, 20, 7)
                        : mk(20, 7, 27, ball.y>144?1:29);
    case 3:  return wf0 ? mk(27,15,20,7) : mk(20,7,27,15);
    case 4:
    case 5:  return down==1 ? mk(8,7,16,15) : mk(7,8,15,16);
    case 6:  return wf0 ? mk(16,22,21,8) : mk(21,8,16,22);
    case 7:  return wf0 ? mk(22, ball.y<36?1:28, 21, 8)
                        : mk(21, 8, 22, ball.y<36?1:28);
    case 8:  return wf0 ? mk(1,22,21,8)  : mk(21,8,1,22);
    case 9:  return wf0 ? mk(1,27,20,8)  : mk(20,8,1,27);
    case 10: {
        int a,b;
        if (ball.y>=145)      { a=3;  b=27; }
        else if (down==1)     { a=15; b=27; }
        else                  { a=27; b=15; }
        return wf0 ? mk(a,b,20,8) : mk(20,8,a,b);
    }
    case 11:
    case 12: return wf0 ? (down==1 ? mk(16,15,32,33) : mk(15,16,32,33))
                        : (down==1 ? mk(32,33,16,15) : mk(32,33,15,16));
    case 13: {
        int a,b;
        if (ball.y<35)        { a=3;  b=22; }
        else if (down==-1)    { a=16; b=22; }
        else                  { a=22; b=16; }
        return wf0 ? mk(a,b,21,7) : mk(21,7,a,b);
    }
    case 14: return wf0 ? mk(1,22,21,7) : mk(21,7,1,22);
    case 15: return ball.y>=140 ? mk(20,8,3,5)
                                : (down==1 ? mk(32,33,16,15) : mk(32,33,15,16));
    case 16: return ball.y<=40 ? mk(21,7,3,6)
                               : (down==-1 ? mk(32,33,15,16) : mk(32,33,16,15));
    case 17: return mk(32,33,1,68);
    case 19:
        if (ball.x<110) {
            if (ball.x<90) return mk(32,33,2, down==1?16:15);
            return mk(32,33,2,68);
        } else if (ball.x<140) {
            return flag1==1 ? mk(32,2,33,68) : mk(2,32,68,33);
        } else {
            return mk(32,2,68,33);
        }
    case 21: return mk(32,33,1,68);
    case 22:
    case 23:
    case 24:
    case 25:
    case 28: return mk(2,68,32,33);
    // v4派发·真射手(2026-07-25): 仿真实测 role1→role2 换射手使 faithful 失球升(留防守洞),
    // 暂撤回观察 poach 独立效果; dispatch 门控开关留待隔离验证后再定。
    case 26:
    case 27:
    case 29:
    case 30: return mk(1,68,32,33);
    case 31:
    case 32: return mk(32,1,68,33);
    // ── 开球 / 定位球阵型 ──
    case 100: return mk(39,40,32,33);
    case 101: return mk(2,68,32,33);
    case 102: return mk(41,2,11,32);
    case 103: return mk(8,7,47,48);
    case 104: return mk(2,64,4,23);
    case 105: return mk(4,64,4,23);
    case 106: return mk(65,32, ball.x>90?68:33, 0);
    case 107: return (startState==StartState::Attack) ? mk(46,4,60,0)
                                                       : mk(2,2,32,33);
    case 108: return mk(43,4,60,11);
    case 109: return mk(44,4,60,11);
    default:  return mk(2,4,15,16);
    }
}

Formation getDefaultFormation() {
    return g_formations[1];  // 平衡阵型
}

} // namespace fira::strategy
