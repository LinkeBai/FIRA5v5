/// @file RoleAllocator.cpp
/// @brief 角色分配 — 逐 case 精准移植自 DecisionMakingx.cpp charPerformance()
/// @date 2026-07-06 / 2026-07-07 更新
/// 原函数: CDecisionMakingx::charPerformance() lines 16718-17988
/// 原函数: CDecisionMakingx::GetBoundAreaNo() line 23027
/// 原函数: CDecisionMakingx::charAllot() line 16698
/// 原函数: CDecisionMakingx::bestManager() line 18155
///
/// 2026-07-07 复核结论（对照老版本 charPerformance() 的完整 case 标签列表）：
/// - 本文件的 case 覆盖率其实已经是 100%——老版本 charPerformance() 里
///   实际存在的 case 标签是 {1-33, 38-50, 60-68}，34-37/49/51-59 这些编号
///   在老版本里根本不存在（不是"漏移植"，是老代码自己的编号就不连续）。
///   之前 docs/CODE_MAPPING.md 里"60% 移植率"指的是部分 case 内部逻辑的
///   精细度，不是 case 数量。
/// - 本次修复了 case 4/5/6/23/60：老版本这几个 case 会用
///   `ballCharacter.Formu`（14 帧回归拟合的球运动轨迹线，见
///   BallPrediction.cpp 的 forcastball14 移植）与防守线求交点来预判拦截
///   位置；此前的移植版本因为当时球轨迹预测本身还没实现，只能退化成"用
///   球当前位置线性估计"，现在 BallPrediction 模块补上了轨迹数据
///   （BallForecast），这里就把真实的交点计算接回去了。计算入口新增了
///   `ballForecast` 和 `flag1` 两个参数（默认值等价于旧的退化行为，不
///   传参数时行为不变）。
/// - case 32/33 老版本里同样用到 `ballCharacter.Formu`，但还牵扯
///   `OpponentRobot[]`、`dangerousflag`、`OppNO`（对手危险度评估，新版
///   目前没有对应模块），这两个 case 暂时保留原来的简化版本，没有动。

#include "RoleAllocator.hpp"
#include "StrategyCommon.hpp"
#include "MotionControl.hpp"
#include "PerformanceTables.hpp"
#include "core/Geometry.hpp"
#include <cmath>
#include <limits>

namespace fira::strategy {

using namespace field;

// 复位代数(见 StrategyCommon.hpp FIRA_RESETTABLE): reset=旧版对象重建的等价物。
// 定义放本文件: 所有 harness(golden/decision_diff/frame_diff/主程序)都链接它。
static int g_strategyResetGen = 0;
int  strategyResetGen() { return g_strategyResetGen; }
void bumpStrategyResetGen() { ++g_strategyResetGen; }
// 上下文代数空间基值(StrategyCtx 每侧独立数段, 晚注册漏值自愈的前提)
void setStrategyResetGenBase(int base) { g_strategyResetGen = base; }

// ═══════════════════════════════════════════════════════════════
//  GetBoundAreaNo — 原 line 23027（边界区域分类）
//  ============
//  将场地分成 8 个边界区域（用于冲撞射门目标点选择）
//  阈值: 15 (边距)
// ═══════════════════════════════════════════════════════════════
static int getBoundAreaNo(Vec2 pt) {
    if (pt.y > walltop / 2.0) {
        if (pt.x < 15.0)                return 1;
        else if (pt.y > walltop - 15.0) return 2;
        else if (pt.x > wallright - 15.0) return 3;
        else                            return 7;
    } else {
        if (pt.x < 15.0)                return 4;
        else if (pt.y < 15.0)           return 5;
        else if (pt.x > wallright - 15.0) return 6;
        else                            return 8;
    }
}

// ═══════════════════════════════════════════════════════════════
//  全局跨帧状态
// ═══════════════════════════════════════════════════════════════
std::array<int, 5> g_prevAssignments = {0, 0, 0, 0, 0};
bool g_prevValid = false;
// 原 oldResult[robotNO] = 该车上一帧的角色号(粘性/连任判定用)。此前误用
// g_prevAssignments(槽位→车号)对比角色号,域不匹配→粘性恒失效→car间角色逐帧互换抖动。
static std::array<int, 5> g_prevRoleOfRobot = {0, 0, 0, 0, 0};

// 老版 EndProcessFlag 的按车快照（index=robot 0-4, 同 g_prevRoleOfRobot 域）。
// 由 StrategyEngine 在每帧 allocateRoles 前用上一帧 actProcess 存下的值灌入。
// charPerformance case1/2 读它锁死当前射手（result*=0.5）——原 oldResult 时序。
static std::array<int, 5> g_endProcessFlagOfRobot = {0, 0, 0, 0, 0};

void setEndProcessFlags(const std::array<int, 5>& flags) {
    g_endProcessFlagOfRobot = flags;
}

// 老版评分层读的三个"决策全局": OpponentRobot[1..5] / defendmount / secondpt1。
// case32 评分是 roleFullback 目标计算的完整翻版(含对手危险度/轨迹交点/防守挤压),
// 且写 secondpt1 供 case33 评分读(旧成员, oldref 默认 secondpt1=0/defendmount=1)。
static std::array<Vec2, 5> g_allocOpp = {Vec2{0,0},Vec2{0,0},Vec2{0,0},Vec2{0,0},Vec2{0,0}};
static int    g_allocDefendmount = 1;
static double g_secondpt1 = 0.0;
// 战术反应层(自适应开关): 对手逐车速度(0基同 g_allocOpp)+前瞻 τ。评分层与执行层
// roleFullback 用同一前瞻公式, 保持"评什么→干什么"镜像一致。τ=0 时逐位同原版。
static std::array<Vec2, 5> g_allocOppVel{};
static double g_allocOppTau = 0.0;

void setAllocatorContext(const std::array<Vec2, 5>& opponents, int defendmount) {
    g_allocOpp = opponents;
    g_allocDefendmount = defendmount;
}

void setAllocatorOppVelocity(const std::array<Vec2, 5>& vel, double tau) {
    g_allocOppVel = vel;
    g_allocOppTau = tau;
}

// ── 开球手钉位与失联降级(保险, 开关 GameConfig::kickerFallback) ──
// 忠实钉位: 役39/41-44/46/65→1号车(robotNo 0), 役40/64→2号车(robotNo 1)。
// 开关开且主开球手失联时: 该役改由在场车按离球距离竞争(失联车恒 10000);
// 关(默认)= 逐位原版钉位。
static bool g_kickerFallback = false;
static std::array<bool, 5> g_allocDetected{true, true, true, true, true};

void setAllocatorKickerFallback(bool on, const std::array<bool, 5>& detected) {
    g_kickerFallback = on;
    g_allocDetected  = detected;
}

static double pinnedKickerScore(int pin, int robotNo, const Pose2D& robot, Vec2 ball) {
    if (g_kickerFallback && !g_allocDetected[pin])
        return g_allocDetected[robotNo] ? robot.position().distTo(ball) : 10000.0;
    return (robotNo == pin) ? 0.0 : 10000.0;
}

// 诊断: 本帧 raw 分配快照(recordStabilizedRoles 在 stabilize 前记, 同旧 oldResult 语义)
int dbgPrevRoleOfRobot(int r) { return (r >= 0 && r < 5) ? g_prevRoleOfRobot[r] : 0; }

void resetRoleAllocatorFrame() {}

// 复位本文件全部跨帧全局(engine.reset 调; 等价旧版对象重建把成员归零)
// 上下文注册: 本 TU 全部文件级跨帧全局 + 代数计数器本尊(StrategyCtx 用)。
void registerAllocatorCtxVars() {
    registerCtxVar(&g_strategyResetGen, sizeof(g_strategyResetGen));
    registerCtxVar(&g_prevAssignments, sizeof(g_prevAssignments));
    registerCtxVar(&g_prevValid, sizeof(g_prevValid));
    registerCtxVar(&g_prevRoleOfRobot, sizeof(g_prevRoleOfRobot));
    registerCtxVar(&g_endProcessFlagOfRobot, sizeof(g_endProcessFlagOfRobot));
    registerCtxVar(&g_allocOpp, sizeof(g_allocOpp));
    registerCtxVar(&g_allocDefendmount, sizeof(g_allocDefendmount));
    registerCtxVar(&g_secondpt1, sizeof(g_secondpt1));
    registerCtxVar(&g_allocOppVel, sizeof(g_allocOppVel));
    registerCtxVar(&g_allocOppTau, sizeof(g_allocOppTau));
    registerCtxVar(&g_kickerFallback, sizeof(g_kickerFallback));
    registerCtxVar(&g_allocDetected, sizeof(g_allocDetected));
}

void resetAllocatorState() {
    g_prevAssignments = {0, 0, 0, 0, 0};
    g_prevValid = false;
    g_prevRoleOfRobot = {0, 0, 0, 0, 0};
    g_endProcessFlagOfRobot = {0, 0, 0, 0, 0};
    for (auto& o : g_allocOpp) o = Vec2{0, 0};
    g_allocDefendmount = 1;
    g_secondpt1 = 0.0;
    g_allocOppVel = {};
    g_allocOppTau = 0.0;
    g_kickerFallback = false;
    g_allocDetected  = {true, true, true, true, true};
}

// ═══════════════════════════════════════════════════════════════
//  computeRolePerformance — 原 charPerformance() 逐 case 精准移植
// ═══════════════════════════════════════════════════════════════
double computeRolePerformance(int role, const Pose2D& robot,
                              int robotNo, Vec2 ball, Vec2 /*targetPt*/,
                              const BallForecast& ballForecast, bool flag1) {

    double result = 0;

    switch (role) {
    // ──── case 1: 冲撞射门 — 原 line 16728 ────
    case 1: {
        double errord = 5.0;
        Vec2 ballPt = ball;
        if (ballPt.x < errord) ballPt.x = errord;
        if (ballPt.y < errord) ballPt.y = errord;
        if (ballPt.x > wallright - errord) ballPt.x = wallright - errord;
        if (ballPt.y > walltop - errord)   ballPt.y = walltop - errord;

        int area = getBoundAreaNo(ballPt);
        Vec2 tempPt = {wallright, walltop / 2.0};  // default
        switch (area) {
            case 1: tempPt = {static_cast<double>(NUMBER2), walltop - static_cast<double>(NUMBER2)}; break;
            case 2: tempPt = {wallright, walltop - static_cast<double>(NUMBER2)}; break;
            case 3: tempPt = {wallright, walltop / 2.0}; break;
            case 4: tempPt = {static_cast<double>(NUMBER2), static_cast<double>(NUMBER2)}; break;
            case 5: tempPt = {wallright, static_cast<double>(NUMBER2)}; break;
            case 6: tempPt = {wallright, walltop / 2.0}; break;
            default: tempPt = {wallright, walltop / 2.0}; break;
        }
        // 旧版: result = GetCharPerformance(1, *pRobot, ballPt, tempPt) (角度×距离查表)
        result = getCharPerformance(1, robot, ballPt, tempPt);
        break;
    }
    // ──── case 2: 射门 — 原 line 16815 ────
    case 2: {
        Vec2 dpt = {wallright + 3.0, walltop / 2.0};
        // 旧版: ballPt=ball(未夹边), result = GetCharPerformance(2, *pRobot, ballPt, dpt)
        result = getCharPerformance(2, robot, ball, dpt);
        break;
    }
    // ──── case 3: 扫后 — 原 line 16830 ────
    case 3:
        result = robot.position().distTo(ball);
        break;

    // ──── case 4: 专职防守 — 原 line 16845 ────
    // 原逻辑：ball.x<60 且球正朝我方球门运动(flag_1)时，用球的拟合轨迹
    // (ballCharacter.Formu) 分别与 x=0、x=23 两条竖线求交点，取 x=23 交点的
    // y 作为防守目标；轨迹与 x=0 的交点若落在 (65,115) 之外则判定"轨迹不可靠"，
    // 退回到"球位置→原点(20,90)连线"的简单线性估计（其余分支同样用此估计）。
    case 4: {
        Vec2 target = {20.0, 90.0};
        if (ball.x < 35.0) {
            target.y = ball.y;
        } else if (ball.x < 60.0 && flag1) {
            Vec2 goal;
            LineEquation lineX0{1.0, 0.0, 0.0};    // x = 0（我方球门线）
            if (geo::lineLineIntersection(ballForecast.trajectory, lineX0, goal) &&
                goal.y < 115.0 && goal.y > 65.0) {
                LineEquation lineX23{1.0, 0.0, -23.0};  // x = 23
                geo::lineLineIntersection(ballForecast.trajectory, lineX23, goal);
                target.y = goal.y;
            } else {
                target.y = (ball.y - 90.0) * target.x / ball.x + 90.0;
            }
        } else {
            target.y = (ball.y - 90.0) * target.x / ball.x + 90.0;
        }
        target.y = clamp(target.y, 60.0, 120.0);
        result = robot.position().distTo(target);
        break;
    }

    // ──── case 5: 大禁区上垂直防守 — 原 line 16887 ────
    // 原逻辑：先用球拟合轨迹与 y=135 求交点，交点 x 落在 (5,40) 内则采用；
    // 否则退回 ball.x*45/|ball.y-90| 的线性估计（同样夹到 [5,40]）。
    case 5: {
        Vec2 pt = {20.0, 135.0};
        Vec2 goal;
        LineEquation lineY135{0.0, 1.0, -135.0};  // y = 135
        if (geo::lineLineIntersection(ballForecast.trajectory, lineY135, goal) &&
            goal.x < 40.0 && goal.x > 5.0) {
            pt.x = goal.x;
        } else {
            pt.x = clamp(ball.x * 45.0 / std::fabs(ball.y - 90.0), 5.0, 40.0);
        }
        if (ball.y < 135.0) pt.x = 20.0;
        result = robot.position().distTo(pt);
        break;
    }

    // ──── case 6: 大禁区下垂直防守 — 原 line 16914（case 5 的镜像，y=45）────
    case 6: {
        Vec2 pt = {20.0, 45.0};
        Vec2 goal;
        LineEquation lineY45{0.0, 1.0, -45.0};  // y = 45
        if (geo::lineLineIntersection(ballForecast.trajectory, lineY45, goal) &&
            goal.x < 40.0 && goal.x > 5.0) {
            pt.x = goal.x;
        } else {
            pt.x = clamp(ball.x * 45.0 / std::fabs(90.0 - ball.y), 5.0, 40.0);
        }
        if (ball.y > 45.0) pt.x = 20.0;
        result = robot.position().distTo(pt);
        break;
    }

    // ──── case 7-10: 小禁区防守 — 原 line 16941 ────
    case 7: {
        Vec2 pt = {20.0, 90.0};
        if (ball.x < 25.0) pt.y = ball.y;
        else pt.y = 20.0 * (ball.y - 90.0) / ball.x + 95.0;
        if (ball.x < 13.0 && ball.y <= 105.0 && ball.y > 65.0) pt.y = ball.y + 4.0;
        pt.y = clamp(pt.y, 72.0, 120.0);
        result = robot.position().distTo(pt);
        break;
    }
    case 8: {
        Vec2 pt = {20.0, 90.0};
        if (ball.x < 25.0) pt.y = ball.y;
        else pt.y = 20.0 * (ball.y - 90.0) / ball.x + 85.0;
        if (ball.x < 13.0 && ball.y <= 105.0 && ball.y > 65.0) pt.y = ball.y - 4.0;
        pt.y = clamp(pt.y, 60.0, 108.0);
        result = robot.position().distTo(pt);
        break;
    }
    case 9: {
        Vec2 pt = {clamp(ball.x * 30.0 / std::max(std::abs(ball.y - 90.0), 1.0), 9.0, 15.0), 120.0};
        result = robot.position().distTo(pt);
        break;
    }
    case 10: {
        // 旧版怪癖(line 293-296): if(x<9)x=9; if(x>20)x=15 —— 判 20 却设 15，
        // 故 15<x≤20 原样放行、>20 才压到 15（与 case 9 的 clamp(9,15) 不同）。忠实复现。
        double px10 = ball.x * 30.0 / std::max(std::abs(90.0 - ball.y), 1.0);
        if (px10 < 9.0) px10 = 9.0;
        if (px10 > 20.0) px10 = 15.0;
        Vec2 pt = {px10, 60.0};
        result = robot.position().distTo(pt);
        break;
    }

    case 11: result = robot.position().distTo({130.0, 90.0}); break;
    case 12: result = 100.0; break;  // 守门员

    case 13: {
        Vec2 pt = {clamp(ball.x - 30.0, 40.0, wallright), ball.y + 30.0};
        result = robot.position().distTo(pt);
        break;
    }
    case 14: {
        Vec2 pt = {clamp(ball.x - 30.0, 40.0, wallright), ball.y - 30.0};
        result = robot.position().distTo(pt);
        break;
    }
    case 15: {
        Vec2 pt = {40.0, clamp(ball.y + 4.0, 95.0, 125.0)};
        result = robot.position().distTo(pt);
        break;
    }
    case 16: {
        Vec2 pt = {40.0, clamp(ball.y - 4.0, 55.0, 85.0)};
        result = robot.position().distTo(pt);
        break;
    }
    case 17: result = robot.position().distTo({30.0, 140.0}); break;
    case 18: result = robot.position().distTo({45.0, 90.0}); break;
    case 19: result = robot.position().distTo({30.0, 40.0}); break;

    // ──── case 20-21: 小禁区垂直防守v2 — 原 line 17134 ──── (保留死区逻辑) ────
    case 20: {
        double tx = ball.x * 30.0 / std::max(std::abs(ball.y - 90.0), 1.0);
        if (tx >= 15.0 && tx <= 24.0) tx = 20.0;  // 死区：中间范围锁定到 20
        tx = (tx < 4.0) ? 4.0 : ((tx >= 20.0) ? 20.0 : tx);
        result = robot.position().distTo({tx, 120.0});
        break;
    }
    case 21: {
        double tx = ball.x * 30.0 / std::max(std::abs(ball.y - 90.0), 1.0);
        if (tx >= 15.0 && tx <= 24.0) tx = 20.0;
        tx = (tx < 4.0) ? 4.0 : ((tx >= 20.0) ? 20.0 : tx);
        result = robot.position().distTo({tx, 60.0});
        break;
    }

    // ──── case 22: 攻方下底垂直挡球 — 原 line 17188 ────
    case 22: {
        double tx = ball.x * 35.0 / std::max(std::abs(ball.y - 80.0), 1.0);
        tx = (tx <= 9.0) ? 5.5 : ((tx >= 35.0) ? 35.0 : tx);  // 保持原 clamp: <=9→5.5
        Vec2 pt = {tx, 45.0};
        if (ball.y > 48.0) pt.x = 30.0;
        result = robot.position().distTo(pt);
        break;
    }

    // ──── case 23: 后场专职防守 — 原 line 17208 ────
    // 与 case 4 同一套轨迹交点逻辑，额外在最后加上 ±13 的 secondpt1 偏移
    // （原版把这条线的机器人往两侧错开，避免和 case 4 的机器人站到同一点）。
    case 23: {
        Vec2 target = {20.0, 90.0};
        if (ball.x < 35.0) {
            target.y = ball.y;
        } else if (ball.x < 60.0 && flag1) {
            Vec2 goal;
            LineEquation lineX0{1.0, 0.0, 0.0};
            if (geo::lineLineIntersection(ballForecast.trajectory, lineX0, goal) &&
                goal.y < 115.0 && goal.y > 65.0) {
                LineEquation lineX23{1.0, 0.0, -23.0};
                geo::lineLineIntersection(ballForecast.trajectory, lineX23, goal);
                target.y = goal.y;
            } else {
                target.y = (ball.y - 90.0) * target.x / ball.x + 90.0;
            }
        } else {
            target.y = (ball.y - 90.0) * target.x / ball.x + 90.0;
        }
        target.y = clamp(target.y, 60.0, 120.0);
        target.y += (target.y > 90.0) ? -13.0 : 13.0;  // 原 secondpt1
        result = robot.position().distTo(target);
        break;
    }

    case 24: {
        Vec2 pt = {20.0, clamp((ball.y - 90.0) * 20.0 / std::max(ball.x, 1.0) + 90.0, 70.0, 110.0)};
        result = robot.position().distTo(pt);
        break;
    }
    case 25: result = robot.position().distTo({50.0, 90.0}); break;
    case 26: result = robot.position().distTo(ball); break;

    // ──── case 27: 攻方上底垂直挡球 — 原 line 17287 ────
    case 27: {
        double tx = ball.x * 35.0 / std::max(std::abs(ball.y - 100.0), 1.0);
        tx = (tx <= 9.0) ? 5.5 : ((tx >= 35.0) ? 35.0 : tx);
        Vec2 pt = {tx, 135.0};
        if (ball.y < 132.0) pt.x = 30.0;
        result = robot.position().distTo(pt);
        break;
    }

    case 28: result = robot.position().distTo({40.0, 50.0}); break;
    case 29: result = robot.position().distTo({40.0, 130.0}); break;
    case 30: result = robot.position().distTo({150.0, 120.0}); break;
    case 31: result = robot.position().distTo({150.0, 60.0}); break;

    // ──── case 32: 后卫 — 原 line 17347 逐行忠实(含对手危险度/轨迹交点/defendmount) ────
    // 写 g_secondpt1(旧 secondpt1) 供 case33 评分读——评分层的跨 case 全局(与执行层
    // g_secondpt 独立)。此前"简化版"丢了对手/防线分支 → 分配漂移(seqH: role32 分错车)。
    case 32: {
        Vec2 target{20.0, 0.0};   // 旧 target.y 初值 0(下方 ball.y-target.y 比较会读到, 原样保留)
        int OppNO = 0;
        double dmin = g_allocOpp[0].distTo(ball);
        for (int i = 1; i < 5; ++i) {
            double d = g_allocOpp[i].distTo(ball);
            if (d < dmin) { dmin = d; OppNO = i; }
        }
        int dangerousflag = (dmin <= 10.0) ? 1 : 0;
        // 战术反应层: 危险标志按逼近速度前瞻(与执行层 roleFullback 同公式);
        // 几何保持忠实。τ=0(自适应关)时逐位同原版。
        if (!dangerousflag && g_allocOppTau > 0.0 && dmin > 1e-9) {
            double ux = (ball.x - g_allocOpp[OppNO].x) / dmin;
            double uy = (ball.y - g_allocOpp[OppNO].y) / dmin;
            double closing = g_allocOppVel[OppNO].x * ux + g_allocOppVel[OppNO].y * uy;
            if (closing > 0 && dmin - closing * g_allocOppTau <= 10.0) dangerousflag = 1;
        }
        if (ball.x < 35.0) {
            if (ball.x >= 25.0 && dangerousflag == 1) {
                LineEquation formu{1.0, 0.0, -23.0};             // x=23 防线
                Vec2 goal;
                if (geo::lineLineIntersection(ballForecast.trajectory, formu, goal)) {
                    if (std::fabs(ball.y - goal.y) > 4.0) {
                        if (goal.y > ball.y)
                            target.y = ball.y + (goal.y - ball.y > 8.0 ? 6.0 :
                                                 goal.y - ball.y > 6.0 ? 4.0 : 2.0);
                        else   // 旧比较 ball.y-target.y(此时 target.y=0), 原样保留
                            target.y = ball.y - (ball.y - target.y > 8.0 ? 6.0 :
                                                 ball.y - target.y > 6.0 ? 4.0 : 2.0);
                    } else target.y = ball.y;
                } else {
                    target.y = (g_allocOpp[OppNO].y > ball.y) ? ball.y - 6.0 : ball.y + 6.0;
                }
            } else target.y = ball.y;
        } else if (ball.x < 60.0 && flag1) {                     // 球向我门运动, 跑预测点
            LineEquation formu{1.0, 0.0, 0.0};                   // x=0
            Vec2 goal;
            if (geo::lineLineIntersection(ballForecast.trajectory, formu, goal) &&
                goal.y < 115.0 && goal.y > 65.0) {
                formu.c = -23.0;                                 // x=23
                geo::lineLineIntersection(ballForecast.trajectory, formu, goal);
                target.y = goal.y;
                if (goal.y > 90.0) target.y += 2.0;
                if (goal.y < 90.0) target.y -= 2.0;
                if (dangerousflag == 1) {
                    LineEquation lineoppball = geo::lineFromTwoPoints(g_allocOpp[OppNO], ball);
                    Vec2 goal2;
                    if (geo::lineLineIntersection(lineoppball, formu, goal2)) {
                        if (std::fabs(goal2.y - target.y) > 4.0) {
                            if (goal2.y > target.y)
                                target.y += (goal2.y - target.y > 8.0 ? 4.0 :
                                             goal2.y - target.y > 6.0 ? 3.0 : 2.0);
                            else
                                target.y -= (target.y - goal2.y > 8.0 ? 4.0 :
                                             target.y - goal2.y > 6.0 ? 3.0 : 2.0);
                        }
                    } else {
                        target.y += (g_allocOpp[OppNO].y > ball.y) ? -4.0 : 4.0;
                    }
                }
                if (g_allocDefendmount == 0 && goal.y > 90.0) target.y -= 2.0;
                if (g_allocDefendmount == 0 && goal.y < 90.0) target.y += 2.0;
            } else {
                target.y = (ball.y - 90.0) * target.x / ball.x + 90.0;
            }
        } else {
            target.y = (ball.y - 90.0) * target.x / ball.x + 90.0;
        }
        if (target.y < 60.0)  target.y = 60.0;
        if (target.y > 120.0) target.y = 120.0;
        g_secondpt1 = (target.y >= 90.0) ? target.y - 13.0 : target.y + 13.0;   // 旧 line 17555
        result = robot.position().distTo(target);
        break;
    }
    // ──── case 33: 帮助后卫 — 原 line 11895 ────
    // 旧版: target={20, secondpt1}; secondpt1 由 case 32(原 line 11675) 算出。
    // 移植 case 32 求 secondpt1 的那段(非对手危险度分支): 差分输入下对手固定在
    // 前场(x>=150), 与后场球距离恒 >10 → dangerousflag 恒 0, 且 defendmount=1,
    // 故对手/defendmount 相关子分支不触发, 此处按 dangerousflag=0 忠实照搬。
    case 33: {
        // 旧 line 17568: target={20, secondpt1} —— 直接读 case32 评分写下的 g_secondpt1
        // (评分层跨 case 全局)。此前内联重算(且按 dangerousflag=0 假设)→ 与忠实 case32
        // 的对手/防守分支脱节 → 分配漂移。charAllot 槽序保证 32 先于 33 评分。
        result = robot.position().distTo({20.0, g_secondpt1});
        break;
    }

    case 38: {
        Vec2 pt = {clamp(ball.x - 70.0, 50.0, wallright), 90.0};
        result = robot.position().distTo(pt);
        break;
    }

    // ──── case 39-46, 64-65: 硬编码机器人分配 ────
    case 39: case 41: case 42: case 43: case 44: case 46: case 65:
        result = pinnedKickerScore(0, robotNo, robot, ball); break;
    case 40: case 64:
        result = pinnedKickerScore(1, robotNo, robot, ball); break;
    case 45: {
        Vec2 pt = {190.0, 90.0};
        if (ball.y >= 160.0)       pt = {165.0, 135.0};
        else if (ball.y >= 130.0)  pt = {180.0, 90.0};
        else if (ball.y >= 110.0)  pt = {185.0, 90.0};
        result = robot.position().distTo(pt);
        break;
    }

    // ──── case 47-48: 防方球门附近 — 原 line 17679 ────
    case 47: {
        Vec2 pt = {40.0, ball.y};
        if (ball.y > 120.0) pt.y = 135.0;
        if (ball.y < 60.0)  pt.y = 45.0;
        result = robot.position().distTo(pt);
        break;
    }
    case 48: {
        Vec2 pt = {55.0, ball.y};
        if (ball.y > 135.0) pt.y = 155.0;
        if (ball.y < 45.0)  pt.y = 45.0;
        result = robot.position().distTo(pt);
        break;
    }

    case 50: result = robot.position().distTo({200.0, 90.0}); break;

    // ──── case 60: 全场协防 — 原 line 17718 ────
    // 原逻辑：球正朝我方球门运动(flag_1)时，用估计球速把拦截点往回收
    // 7 帧的量（ballCharacter.velocity 单位是"厘米/视觉帧"，与
    // BallForecast::velocity 一致，无需换算）。
    // ★2026-07-28 订正★ 原注写"厘米/40ms帧"是笔误(见 BallPrediction.hpp);
    // "无需换算"的结论本身正确——原版逐视觉帧运行, 本式与之同节拍。
    case 60: {
        double px = flag1 ? (ball.x - 30.0 - ballForecast.velocity * 7.0)
                           : (ball.x - 30.0);
        if (ball.x > 200.0) px = ball.x - 40.0;
        if (px < 0.0) px = 0.0;
        double py = 90.0 + (ball.y - 90.0) * px / std::max(ball.x, 1.0);
        // 原: 只在 (90,105) 或 (75,90) 区间内才 clamp
        if (px > 120.0) {
            if (py > 90.0 && py < 105.0) py = 105.0;
            else if (py < 90.0 && py > 75.0) py = 75.0;
        }
        if (px < 50.0) px = 50.0;
        result = robot.position().distTo({px, py});
        break;
    }

    case 61: result = robot.position().distTo({125.0, ball.y}); break;

    // ──── case 62-63: 协防 — 原 line 17745 ────
    case 62: {
        Vec2 pt = {ball.x - 35.0, ball.y + 35.0};
        if (pt.x < 40.0 && pt.y > 45.0) pt = {40.0, 45.0};
        result = robot.position().distTo(pt);
        break;
    }
    case 63: {
        Vec2 pt = {ball.x - 35.0, ball.y - 35.0};
        if (pt.x < 40.0 && ball.y < 135.0) pt = {40.0, 135.0};  // 旧版 case63 用 ball.y(非pt.y);case62 才是 pt.y
        if (pt.y < 5.0) pt.y = 5.0;
        result = robot.position().distTo(pt);
        break;
    }

    // ──── case 66-67: 协防直线射门 — 原 line 17810 ────
    case 66: {
        Vec2 pt = {ball.x - 35.0, ball.y + 35.0};
        if (pt.x < 40.0 && pt.y > 45.0) pt = {40.0, 45.0};
        result = robot.position().distTo(pt);
        break;
    }
    case 67: {
        Vec2 pt = {ball.x - 35.0, ball.y - 35.0};
        if (pt.x < 40.0 && ball.y < 135.0) pt = {40.0, 135.0};  // 修正: 用 ball.y
        if (pt.y < 5.0) pt.y = 5.0;
        result = robot.position().distTo(pt);
        break;
    }

    // ──── case 68: 全场射 — 原 line 12182 ────
    // 忠实照搬旧版: 由球速×angle 外推 targetball(旧 yanchi68=0 → targetball==ball),
    // 再按 targetball.x 分档, 用 homept1/homept2 与 targetball 连线角 theta 反推 Target。
    case 68: {
        constexpr double Pi68 = 3.14159265358979323846;
        // cn_LineAngle(A,B): atan2(B-A), 负则 +2Pi (旧 Geometry.cpp)
        auto lineAngle = [Pi68](Vec2 A, Vec2 B) {
            double a = std::atan2(B.y - A.y, B.x - A.x);
            if (a < 0) a += 2 * Pi68;
            return a;
        };
        // cn_AngleTrim2PI(旧): 越界置0, 归一到 [0,2Pi)
        auto trim2PI = [Pi68](double th) {
            double cn_pi = std::acos(-1.0);
            if (th < -100000000000.0 || th > 1000000.0) th = 0;
            while (th >= 2 * cn_pi) th -= 2 * Pi68;
            while (th < 0) th += 2 * Pi68;
            return th;
        };
        Vec2 homept1 = {0.0, 90.0};
        if (ball.y >= 110.0) homept1.y = 105.0;
        if (ball.y <= 70.0)  homept1.y = 75.0;
        Vec2 homept2;
        if      (ball.y > 150.0) homept2 = {35.0, 130.0};
        else if (ball.y > 115.0) homept2 = {15.0, 115.0};
        else if (ball.y > 65.0)  homept2 = {0.0,  90.0};
        else if (ball.y > 30.0)  homept2 = {15.0, 65.0};
        else                     homept2 = {35.0, 50.0};

        double yanchi68 = 0.0;
        double bvangle = trim2PI(ballForecast.angle);
        Vec2 targetball = {
            ballForecast.velocity * std::cos(bvangle) * yanchi68 + ball.x,
            ballForecast.velocity * std::sin(bvangle) * yanchi68 + ball.y
        };
        Vec2 Target;
        double theta;
        if (targetball.x > 215.0) {
            theta = lineAngle(homept2, targetball);
            Target.x = targetball.x - 50.0;
            Target.y = targetball.y - std::tan(theta) * 50.0;
        } else if (targetball.x > 140.0) {
            theta = lineAngle(homept2, targetball);
            Target.x = targetball.x - 50.0;
            Target.y = targetball.y - std::tan(theta) * 50.0;
        } else if (targetball.x > 110.0) {
            theta = lineAngle(homept2, targetball);
            Target.x = targetball.x - 50.0;
            Target.y = targetball.y - std::tan(theta) * 50.0;
            if (Target.x < 45.0) Target.x = 55.0;
        } else {
            theta = lineAngle(homept1, targetball);
            Target.x = targetball.x - 50.0;
            Target.y = targetball.y - std::tan(theta) * 50.0;
            if (Target.x <= 45.0) {
                Target.x = 55.0;
                if (targetball.y > 135.0) {
                    Target.x = targetball.x - 15.0;
                    Target.y = targetball.y - 15.0;
                    if (Target.y < 135.0) Target.y = 135.0;
                }
                if (targetball.y < 45.0) {
                    Target.x = targetball.x - 15.0;
                    Target.y = targetball.y + 15.0;
                    if (Target.y < 45.0) Target.y = 45.0;
                }
            }
        }
        if (Target.y < 7.0)   Target.y = 7.0;
        if (Target.y > 173.0) Target.y = 173.0;
        result = robot.position().distTo(Target);
        break;
    }

    default:
        result = robot.position().distTo(ball);
        break;
    }

    // ═══════════════════════════════════════════════════════════════
    //  粘性因子 — 原 oldResult[] (逐 case 不同系数)
    // ═══════════════════════════════════════════════════════════════
    // ★忠实旧版 float 精度★ 旧 charPerformance 的 result 是 float:
    // `float result; result=float(dist); if(...) result=float(result*0.92);` ——
    // 每步经 float 截断。新版全 double 时, 两车评分临界并列(如对称站位争同一角色)
    // 的【排序】可与旧翻转(差 <1e-6, decision_diff 容差看不见, 但贪心选车不同 →
    // 分配漂移, C mf8: 68/33 换车)。这里按旧逐步 float 化。
    result = static_cast<float>(result);
    if (g_prevValid) {
        const int prevRole = g_prevRoleOfRobot[robotNo];   // 原 oldResult[robotNO]
        if (role == 1 || role == 2) {
            // 旧版(11133/11154): 上一帧为边线推球或射门(1/2 视为同组) → ×0.92;
            // 且 EndProcessFlag==1(正贴球做末端推球)时再 ×0.5 —— 锁死当前推球手。
            if (prevRole == 1 || prevRole == 2) {
                result = static_cast<float>(result * 0.92);
                if (robotNo >= 0 && robotNo < 5 && g_endProcessFlagOfRobot[robotNo] == 1)
                    result = static_cast<float>(result * 0.5);
            }
        } else if (role == 3) {
            if (prevRole == 3) result = static_cast<float>(result * 0.92);   // 旧 11167
        } else if (role == 12 || role == 26 || role == 28 || role == 29 ||
                   role == 50 || (role >= 39 && role <= 46) || role == 64 || role == 65) {
            // 不使用粘性
        } else {
            if (prevRole == role) result = static_cast<float>(result * 0.9);
        }
    }

    return result;
}

// ═══════════════════════════════════════════════════════════════
//  allocateRoles — 原 charAllot() line 16698
// ═══════════════════════════════════════════════════════════════
void allocateRoles(const std::array<int, 5>& roles,
                   const std::array<Pose2D, 5>& robots,
                   Vec2 ball,
                   const std::array<Vec2, 5>& targetPts,
                   std::array<int, 5>& assignments,
                   const BallForecast& ballForecast, bool flag1) {
    bool used[5] = {false, false, false, false, false};

    // ★忠实旧版 charAllot(line 16698)★：第5车(index 4)【固定】当守门员
    //   ——旧版 `currentOrder[ROBOTAMOUNT]=ROBOTAMOUNT` 把最后一个角色(守门,role 12)
    //   硬定给车5,只有前4个角色在车1-4(index 0-3)间按评分分配(旧版内层 tempi<ROBOTAMOUNT
    //   也把车5排除在评分外)。
    //   此前移植漏了这条固定线，把守门也当普通角色评分(charPerformance 对 role12 返回常数
    //   100)，于是守门被派给"前4角色挑剩下的那辆车"，常落到中场车 → 守门员站位错乱、
    //   门口的车反而去当后卫。这里补回固定线，恢复旧版行为。
    assignments[4] = 4;   // 车5恒守门
    used[4] = true;

    for (int slot = 0; slot < 4; ++slot) {   // 仅分前4个角色，车5已排除(used[4]=true)
        int role = roles[slot];
        double bestScore = std::numeric_limits<double>::max();
        int bestRobot = -1;
        // 幻影车出局(2026-07-28 单车drill实锤: 未识别车位姿是(0,0)幻影, 却照常参与
        // 竞标——单车测试时4个幻影抢角色, 把唯一真车挤进埋伏役68(结构上无射门出口),
        // 遥测873帧站球后40cm等永不到来的队友)。第一轮只让在场车竞标; 一辆都没有
        // 才回落原逻辑(保底)。5车全在=pass0覆盖全部=逐位原版, 金标不动。
        for (int pass = 0; pass < 2 && bestRobot < 0; ++pass) {
            for (int r = 0; r < 5; ++r) {
                if (used[r]) continue;
                if (pass == 0 && !g_allocDetected[r]) continue;
                double score = computeRolePerformance(role, robots[r], r, ball, targetPts[slot],
                                                       ballForecast, flag1);
                if (score < bestScore) { bestScore = score; bestRobot = r; }
            }
        }
        if (bestRobot >= 0) { assignments[slot] = bestRobot; used[bestRobot] = true; }
    }
    g_prevAssignments = assignments;
    g_prevValid = true;
    // ★注意★ 粘性基准 g_prevRoleOfRobot 不在这里记 —— 旧版 oldResult 是每帧
    // 末尾、bestManager(stabilizeAssignments)【之后】才记最终角色。若在此(stabilize
    // 前)记,稳定化改了角色后下一帧粘性基准就差一层→role33/68 归属逐帧漂。
    // 改由 StrategyEngine 在 stabilizeAssignments 后调 recordStabilizedRoles()。
}

// 记录稳定化【之后】每辆车的最终角色,供下一帧粘性(原 oldResult[robotNO])。
// robotRoles[slot]=车索引(0基), roles[slot]=该 slot 角色号。
void recordStabilizedRoles(const std::array<int, 5>& robotRoles,
                           const std::array<int, 5>& roles) {
    for (int slot = 0; slot < 5; ++slot) {
        int r = robotRoles[slot];
        if (r >= 0 && r < 5) g_prevRoleOfRobot[r] = roles[slot];
    }
}

int selectBestRobot(int role, const std::array<Pose2D, 5>& robots,
                    Vec2 ball, Vec2 targetPt,
                    const BallForecast& ballForecast, bool flag1) {
    double bestScore = std::numeric_limits<double>::max();
    int best = 0;
    for (int i = 0; i < 5; ++i) {
        double score = computeRolePerformance(role, robots[i], i, ball, targetPt,
                                               ballForecast, flag1);
        if (score < bestScore) { bestScore = score; best = i; }
    }
    return best;
}

// ═══════════════════════════════════════════════════════════════
//  stabilizeAssignments — 原 bestManager() line 18155 逐语义忠实重写
// ═══════════════════════════════════════════════════════════════
// ★根因修复★ 旧版在【车→角色】域(bestResult[car])上钉位: robotchar32=持有32号
// 角色的【车号】, 漂移时把两车的角色互换。此前实现却拿 assignments[slot](值=车索引
// 0-4)去和角色号 32/33/27/22 比 → 域错配, 所有钉位门恒 false → raw 分配一漂就漂
// (seqH mf5: raw 两侧同为[15 33 32 2], 旧钉回[15 32 2 33], 新不钉)。
// 现按旧语义: 角色数从 roles[slot](原 currentForm)数, 钉位记【robot 索引】(0-3=车
// 1-4, 车5/守门不参与), 互换 = 交换两车所在 slot 的 assignments。
// 门 = charrobot(防守框车数, 车1-4) && count && ForbinCount==0(门区挤压计数,
// 原 preProcess14 line 14660s; 此前误用 inPenalty/禁区罚时, 非旧语义)。
void stabilizeAssignments(const std::array<Pose2D, 5>& robots,
                          const std::array<int, 5>& roles,
                          std::array<int, 5>& assignments,
                          int numRobots, bool /*inPenalty — 保留形参, 旧门是 ForbinCount*/) {

    FIRA_RESETTABLE(int, last32, -1); FIRA_RESETTABLE(int, last33, -1);   // robot 索引(0-3); -1=无
    FIRA_RESETTABLE(int, last27, -1); FIRA_RESETTABLE(int, last22, -1);
    FIRA_RESETTABLE(int, cnt32, 0);  FIRA_RESETTABLE(int, cnt27, 0);  FIRA_RESETTABLE(int, cnt22, 0);

    // 车→角色 视图(robot 0..3 = 车1..4; 旧 bestResult[1..4], 车5 不参与)
    int roleOfRobot[4] = {0, 0, 0, 0};
    int slotOfRobot[4] = {-1, -1, -1, -1};
    for (int s = 0; s < numRobots && s < 5; ++s) {
        int r = assignments[s];
        if (r >= 0 && r < 4) { roleOfRobot[r] = roles[s]; slotOfRobot[r] = s; }
    }
    auto robotWithRole = [&](int role) -> int {
        for (int r = 0; r < 4; ++r) if (roleOfRobot[r] == role) return r;
        return -1;
    };
    auto swapRobots = [&](int ra, int rb) {   // 车 ra↔rb 互换角色(旧 bestResult 两写)
        if (ra == rb || ra < 0 || rb < 0) return;
        int sa = slotOfRobot[ra], sb = slotOfRobot[rb];
        if (sa < 0 || sb < 0) return;
        std::swap(assignments[sa], assignments[sb]);
        std::swap(slotOfRobot[ra], slotOfRobot[rb]);
        std::swap(roleOfRobot[ra], roleOfRobot[rb]);
    };

    // ForbinCount — 原 preProcess14: 车1..5 中落在 x<15 && 65<y<115 的数量分档
    int count2 = 0;
    for (int i = 0; i < numRobots; ++i)
        if (robots[i].x < 15.0 && robots[i].y > 65.0 && robots[i].y < 115.0) count2++;
    const int forbinCount = (count2 > 3) ? 2 : (count2 > 2 ? 1 : 0);

    // charrobot — 原 preProcess14 line 14688: 【车1..4】在防守框 x∈(10,30) y∈(55,125) 数量≥2
    int count3 = 0;
    for (int i = 0; i < 4 && i < numRobots; ++i)
        if (robots[i].x > 10.0 && robots[i].x < 30.0 &&
            robots[i].y > 55.0 && robots[i].y < 125.0) count3++;
    const bool charrobot = (count3 >= 2);

    // ── 32/33 双钉(原 line 18176-18246) — 角色数从 roles[slot 0..3] 数 ──
    int count32_33 = 0;
    for (int s = 0; s < 4 && s < numRobots; ++s)
        if (roles[s] == 32 || roles[s] == 33) count32_33++;
    if (charrobot && count32_33 == 2 && forbinCount == 0) {
        if (cnt32 == 0) {
            last32 = robotWithRole(32); last33 = robotWithRole(33);
            cnt32++;
        } else {
            int cur32 = robotWithRole(32);
            if (cur32 != -1 && last32 != -1 && cur32 != last32) swapRobots(cur32, last32);
            int cur33 = robotWithRole(33);
            if (cur33 != -1 && last33 != -1 && cur33 != last33) swapRobots(cur33, last33);
            cnt32++;
        }
    } else { last32 = last33 = -1; cnt32 = 0; }

    // ── 27 单钉(原 line 18248-18318) — 门: 某车(1..4) 130<y<140 && x<40 ──
    int count27 = 0;
    for (int s = 0; s < 4 && s < numRobots; ++s) if (roles[s] == 27) count27++;
    bool j27 = false;
    for (int i = 0; i < 4 && i < numRobots; ++i)
        if (robots[i].y > 130.0 && robots[i].y < 140.0 && robots[i].x < 40.0) j27 = true;
    if (count27 == 1 && j27 && forbinCount == 0) {
        if (cnt27 == 0) { last27 = robotWithRole(27); cnt27++; }
        else {
            int cur27 = robotWithRole(27);
            if (cur27 != -1 && last27 != -1 && cur27 != last27) swapRobots(cur27, last27);
            cnt27++;
        }
    } else { last27 = -1; cnt27 = 0; }

    // ── 22 单钉(原 line 18320-18390) — 门: 某车(1..4) 40<y<50 && x<40 ──
    int count22 = 0;
    for (int s = 0; s < 4 && s < numRobots; ++s) if (roles[s] == 22) count22++;
    bool m22 = false;
    for (int i = 0; i < 4 && i < numRobots; ++i)
        if (robots[i].y > 40.0 && robots[i].y < 50.0 && robots[i].x < 40.0) m22 = true;
    if (count22 == 1 && m22 && forbinCount == 0) {
        if (cnt22 == 0) { last22 = robotWithRole(22); cnt22++; }
        else {
            int cur22 = robotWithRole(22);
            if (cur22 != -1 && last22 != -1 && cur22 != last22) swapRobots(cur22, last22);
            cnt22++;
        }
    } else { last22 = -1; cnt22 = 0; }
}

} // namespace fira::strategy
