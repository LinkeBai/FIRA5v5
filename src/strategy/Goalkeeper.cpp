/// @file Goalkeeper.cpp
/// @brief 守门员策略实现 — 移植 DecisionMakingx.cpp
/// @date 2026-07-06 / 2026-07-07 复核
///
/// 2026-07-07 复核：runGoalkeeper() 逐行核对老版本 GoalieAction()
/// (line 24226-24764, 539行) 重写；其余 6 个变体查证后确认都是零调用点
/// 死代码，无移植价值，详见 Goalkeeper.hpp 顶部清单。

#include "Goalkeeper.hpp"
#include "StrategyCommon.hpp"
#include "Tunables.hpp"
#include "MotionControl.hpp"
#include "BallPrediction.hpp"
#include <cmath>

namespace fira::strategy {

using namespace field;

namespace {

constexpr int kNoClock = 0, kClockwise = 1, kAntiClock = -1;

// 老版本 decisiondata[12][...] 是运行时从 DecisionData.ini/decisiondata.dat
// 加载的可调参数，新架构没有对应的配置加载机制。以下取自老版本调用点旁边
// 注释里写的数值（如 `decisiondata[12][2];//60.0;`），是近似值，不保证
// 跟实际配置文件完全一致。
// 取自 tests/frame_diff/oldsrc/decisiondata.dat（旧版真身 double[100][10]）实测值，
// 取代此前按调用点旁注释猜的近似值。frame_diff 旧参照亦读同一 .dat，故须逐位取真值。
constexpr double kGoalieHomeX     = 4.3;   // decisiondata[12][0]，球门前站位 X（原猜 3.5）
constexpr double kGoalieCrossOfs  = 42949670.96;  // decisiondata[12][1]（原猜 -5.0；.dat 实为此值，仅 IsFore 路径用）
#define kGoalieSpeed     (tun().goalieSpeed)      // decisiondata[12][2]=75(可调参数层)
#define kGoalieMoveSpeed (tun().goalieMoveSpeed)  // decisiondata[12][3]=75(可调参数层)

/// 原 CDecisionMakingx::GetCrossPtWithGLLine(double x) line 3780
/// 球拟合轨迹线在世界坐标 X = G_OFFSET + x 处的 Y 值
double crossPtWithGLLine(const LineEquation& trajectory, double x) {
    if (trajectory.b == 0.0) return 0.0;
    return -(trajectory.a * (G_OFFSET + x) + trajectory.c) / trajectory.b;
}

} // namespace

// ═══════════════════════════════════════════════════════════════
//  主守门员 AI — 原 GoalieAction() line 24226-24764
//  ============
//  顶层分两条完全独立的路径：
//   - ball.x > CENTER_X（球在对方半场）：简单按比例站位，函数在此 return。
//   - ball.x <= CENTER_X（球在我方半场）：goToken(0-6) 状态机 + 收尾
//     （正对球门 / 撞墙修正 / 长时间贴球不动则蹭开球）。
// ═══════════════════════════════════════════════════════════════
void runGoalkeeper(const Pose2D& robotIn, Vec2 ball, WheelVelocity& out,
                   const BallForecast& ballForecast, bool ballApproaching,
                   const GameConfig& config, int penaltyTimer, int defendCount) {
    // 老版本 g_GoalKeeper/g_timeflag 是跨帧全局计数器（球长时间停在门前
    // 就主动蹭开），这里用函数局部 static 复现同样的跨帧持久性。
    FIRA_RESETTABLE(int, gGoalKeeperStuckCount, 0);
    FIRA_RESETTABLE(int, gTimeFlag, 0);

    Pose2D robot = robotIn;
    robot.theta = normalizeAngle2PI(robot.theta);

    double speed = kGoalieSpeed;
    Vec2 homePt{kGoalieHomeX, CENTER_Y};
    Vec2 target = homePt;

    if (ball.x > CENTER_X) {
        // ── 前场：球在对方半场，站在球门中心↔球的连线上 ──
        target.y = (ball.y - 90.0) * target.x / ball.x + 90.0;
        double dx = robot.x - target.x, dy = robot.y - target.y;
        if (dx * dx + dy * dy > 4.0) {
            toPositionPDGoal(robot, target, speed, 0.0, out);
        } else if (robot.theta < PI) {
            turnToAnglePD(robot, PI / 2.0, kNoClock, out);
        } else {
            turnToAnglePD(robot, 3.0 * PI / 2.0, kNoClock, out);
        }
        return;
    }

    // ── 后场：goToken 状态机 ──
    constexpr double gtError = 4.0;
    bool isGate = false, isFore = false, ballStop = false;
    double kBall = 0.0;
    Vec2 joinPt{0.0, 0.0};
    int goToken = 0;

    // 球是否正连续朝球门方向运动 → 用拟合轨迹线预测拦截点，否则直接跟踪球
    if (ballApproaching && ballForecast.velocity > 0.0) {
        isFore = true;
        target.y = crossPtWithGLLine(ballForecast.trajectory, kGoalieCrossOfs);
        joinPt.y = crossPtWithGLLine(ballForecast.trajectory, 3.0 /*SM_offset*/);
    } else {
        target.y = ball.y;
    }

    if (target.y <= GATE_UP_LINE + 1.0 && target.y >= GATE_DN_LINE - 1.0) isGate = true;

    if (ballForecast.trajectory.b != 0.0) {
        kBall = -ballForecast.trajectory.a / ballForecast.trajectory.b;
        ballStop = false;
    } else {
        ballStop = true;
    }

    if (ball.x < 15.0) {
        if (isGate) {
            goToken = 3;
            target.y = isFore ? joinPt.y : ball.y;
            if (ball.x < robot.x + 4.0) {
                if (ball.y < 65.0 && robot.y > ball.y + 5.0) {
                    goToken = 0;
                } else if (ball.y > 115.0 && robot.y < ball.y - 5.0) {
                    goToken = 0;
                } else if (robot.x > ball.x + 2.0 && std::fabs(robot.y - ball.y) < 7.0 &&
                           robot.position().distTo(ball) < 15.0) {
                    // 贴脸情况：原地停住，不进入下面的 goToken 分发
                    // v4门控·贴脸僵持破解(2026-07-24 取证实锤: 此处早退跳过了
                    // 文件尾的200帧防呆计数, 且防呆的 ball.x>10 门也照不到贴脸
                    // 压身的球——门将可把球焐死无限僵持)。4秒后原地旋转甩球
                    // (与防呆同款±30, 15帧), 甩完计数清零重新累计。
                    if (tun().guardBallSide > 0.5 || tun().fixStable > 0.5) {
                        FIRA_RESETTABLE(int, hugCnt, 0);
                        if (++hugCnt > 100) {
                            out.left  = (ball.y > robot.y) ? -30.0 : 30.0;
                            out.right = (ball.y > robot.y) ?  30.0 : -30.0;
                            if (hugCnt > 115) hugCnt = 0;
                            return;
                        }
                    }
                    out.left = out.right = 0.0;
                    return;
                } else {
                    goToken = 5;
                }
            }
            // ball.x>=robot.x+4：goToken 保持上面已赋的 3（老版本这里也
            // 显式重写成 3，效果相同）
        } else {
            goToken = 3;
        }
        // 以下这段在老版本里是不受 IsGate 分支约束的裸块，无条件执行，
        // 会覆盖掉上面刚设的 target.y / goToken（贴脸 return 除外）。
        if (ball.y < 55.0)       { target.y = 68.0;  goToken = 2; }
        else if (ball.y > 125.0) { target.y = 112.0; goToken = 2; }
        else if (ball.y >= 112.0) {
            target.y = ball.y;
            if (ball.x < robot.x + 4.0) {
                if (ballStop || kBall > 1.0) goToken = (ball.y > robot.y + 4.0) ? 4 : 5;
                else { target.y = 112.0; goToken = 2; }
            } else {
                target.y = 112.0; goToken = 1;
            }
        } else if (ball.y <= 68.0) {
            target.y = ball.y;
            if (ball.x < robot.x + 4.0) {
                if (ballStop || kBall < -1.0) goToken = (ball.y < robot.y - 4.0) ? 4 : 5;
                else { target.y = 68.0; goToken = 2; }
            } else {
                target.y = 68.0; goToken = 1;
            }
        } else {
            target.y = ball.y;
            if (ball.x < robot.x + 4.0) {
                // 老版本这里两个 if 没用 else if，第二个判断的结果会覆盖
                // 第一个——原样保留这个顺序覆盖行为。
                goToken = (ball.y < 70.0  && ball.y < robot.y - 4.0) ? 4 : 5;
                goToken = (ball.y > 110.0 && ball.y > robot.y + 4.0) ? 4 : 5;
            } else {
                goToken = 3;
            }
        }
    } else if (ball.x < 30.0) {
        if (isGate) {
            goToken = 3;
            if (isFore) {
                target.y = joinPt.y;
            } else {
                target.y = ball.y;
                if (target.y < GATE_DN_LINE + gtError + 3.0) target.y = GATE_DN_LINE + gtError;
                if (target.y > GATE_UP_LINE - gtError - 3.0) target.y = GATE_UP_LINE - gtError;
            }
        } else {
            goToken = 3;
            // 老版本这里有一段按 oldBallPt[3]/[6] 趋势选值的 if/else，但
            // 两个分支实际赋的是同一个常量（GATE_DN_LINE / GATE_UP_LINE），
            // 是老代码本身的死分支，直接写成无条件赋值。
            if (ball.y < 66.0)       target.y = GATE_DN_LINE;
            else if (ball.y > 114.0) target.y = GATE_UP_LINE;
            else {
                target.y = ball.y;
                if (target.y > GATE_UP_LINE - gtError - 3.0) target.y = GATE_UP_LINE - gtError - 3.0;
                if (target.y < GATE_DN_LINE + gtError + 3.0) target.y = GATE_DN_LINE + gtError + 3.0;
                goToken = 3;
            }
        }
    } else if (ball.x < homePt.x + 50.0) {
        if (isGate) {
            goToken = 3;
            if (isFore) {
                target.y = joinPt.y;
            } else {
                target.y = ball.y;
                if (target.y <= GATE_DN_LINE + 8.0) target.y = GATE_DN_LINE + 4.0;
                if (target.y >= GATE_UP_LINE - 8.0) target.y = GATE_UP_LINE - 4.0;
            }
        } else {
            if (ball.y < GATE_DN_LINE)      target.y = GATE_DN_LINE + 4.0;
            else if (ball.y > GATE_UP_LINE) target.y = GATE_UP_LINE - 4.0;
            else target.y = ball.y;
            goToken = 2;
        }
    } else if (ball.x < homePt.x + 70.0) {
        if (isGate) {
            goToken = 2;
            if (target.y < GATE_DN_LINE + 12.0) target.y = GATE_DN_LINE + 6.0;
            if (target.y > GATE_UP_LINE - 12.0) target.y = GATE_UP_LINE - 6.0;
        } else {
            if (ball.y < GATE_DN_LINE)      target.y = GATE_DN_LINE + 6.0;
            else if (ball.y > GATE_UP_LINE) target.y = GATE_UP_LINE - 6.0;
            else target.y = ball.y;
            goToken = 2;
        }
    } else if (ball.x < homePt.x + 80.0) {
        if (isGate) {
            if (isFore) {
                if (target.y < CENTER_Y - 10.0)      target.y = GATE_DN_LINE + 10.0;
                else if (target.y > CENTER_Y + 10.0) target.y = GATE_UP_LINE - 10.0;
                else target.y = ball.y;
            } else {
                target.y = CENTER_Y;
            }
        } else {
            target.y = ball.y;
            if (target.y < GATE_DN_LINE) target.y = GATE_DN_LINE + 12.0;
            if (target.y > GATE_UP_LINE) target.y = GATE_UP_LINE - 12.0;
        }
        goToken = 2;
    } else {
        target.y = isGate ? CENTER_Y : ball.y;
        if (target.y < GATE_DN_LINE) target.y = GATE_DN_LINE + 12.0;
        if (target.y > GATE_UP_LINE) target.y = GATE_UP_LINE - 12.0;
        goToken = 2;
    }

    // ── 点球防守：己方防守、点球倒计时窗口内，按抽签方向站定 ──
    if (config.startMode == StartMode::PenaltyKick && config.startState != StartState::Attack &&
        penaltyTimer > 0 && penaltyTimer < 25) {
        if (config.dqsmDirect == 0)      { target.y = 74.0;  goToken = 1; }
        else if (config.dqsmDirect == 2) { target.y = 106.0; goToken = 1; }
    }

    double dx = robot.x - target.x, dy = robot.y - target.y;

    switch (goToken) {
    case 0: {
        Vec2 tempPt{homePt.x, (ball.y < robot.y) ? 60.0 : 120.0};
        toPositionNew(robot, target, tempPt, kGoalieMoveSpeed, 0, out);
        break;
    }
    case 1: {
        if (defendCount == 0) target.y -= 3.0;
        double d2 = dx * dx + dy * dy;
        toPositionPDGoal(robot, target, speed, (d2 < 4.0) ? 0.0 : 10.0, out);
        break;
    }
    case 2:
        toPositionPDGoal(robot, target, speed, 0.0, out);
        break;
    case 3: {
        if (dx * dx + dy * dy < 4.0) {
            toPositionPDGoal(robot, target, speed, 0.0, out);
        } else {
            double dxb = robot.x - ball.x, dyb = robot.y - ball.y;
            if (std::sqrt(dxb * dxb + dyb * dyb) > 60.0) {
                speed = (ballForecast.velocity < 8.0) ? gVMAX - 10.0 : gVMAX - 15.0;
                double dxt = robot.x - target.x, dyt = robot.y - target.y;
                if (std::sqrt(dxt * dxt + dyt * dyt) > 20.0) speed = gVMAX - 10.0;
            } else {
                double dxt = robot.x - target.x, dyt = robot.y - target.y;
                speed = (ballForecast.velocity > 12.5 || std::sqrt(dxt * dxt + dyt * dyt) > 13.0)
                        ? gVMAX : gVMAX - 10.0;
            }
            if (ballForecast.velocity > 15.0 && isGate) speed = gVMAX;
            if (ball.x < 10.0 && isGate) speed = gVMAX;
            toPositionPDGoal(robot, target, speed, 20.0, out);
        }
        break;
    }
    case 4: {
        Vec2 tempBall{homePt.x, (ball.y < robot.y) ? robot.y - 2.0 : robot.y + 2.0};
        Vec2 tempPt{homePt.x, (ball.y < robot.y) ? 60.0 : 120.0};
        if (tempBall.y < 60.0) {
            target.y = 68.0;
            toPositionPDGoal(robot, target, speed, 0.0, out);
        } else if (tempBall.y > 120.0) {
            target.y = 112.0;
            toPositionPDGoal(robot, target, speed, 0.0, out);
        } else {
            toPositionNew(robot, tempBall, tempPt, kGoalieMoveSpeed, 0, out);
        }
        break;
    }
    case 5: {
        Vec2 tempPt1{homePt.x, (ball.y < robot.y) ? 60.0 : 120.0};
        toPositionNew(robot, target, tempPt1, kGoalieMoveSpeed, 0, out);
        break;
    }
    case 6: {
        // 老版本从未把 goToken 赋值为 6，这个分支在原代码里就是死代码；
        // 保留仅为逐行忠实移植，实际不会被触发。
        Vec2 tempPt2{homePt.x - 1.0, (ball.y < robot.y) ? 67.0 : 113.0};
        double dxp = robot.x - tempPt2.x, dyp = robot.y - tempPt2.y;
        if (std::fabs(dxp * dxp + dyp * dyp) < 1.0) {
            toPositionPDGoal(robot, tempPt2, speed, 0.0, out);
        } else {
            turnToAnglePD(robot, PI / 2.0, kNoClock, out);
        }
        break;
    }
    default:
        break;
    }

    // ── 收尾：靠近目标点时正对球门；出了球门范围做撞墙修正；
    //    球长时间贴在门口不动就主动蹭开 ──
    double dxf = robot.x - target.x, dyf = robot.y - target.y;
    if (dxf * dxf + dyf * dyf < 4.0) {
        if (robot.theta < PI) turnToAnglePD(robot, PI / 2.0, kNoClock, out);
        else                  turnToAnglePD(robot, 3.0 * PI / 2.0, kNoClock, out);
    }
    if (robot.y > GATE_UP_LINE || robot.y < GATE_DN_LINE) {
        double theta = normalizeAngle2PI(robot.theta);
        if (theta < PI / 4.0 || (theta > PI && theta - PI < PI / 4.0)) {
            turnToAnglePD(robot, PI / 2.0, kAntiClock, out);
        } else if ((2.0 * PI - theta) < PI / 4.0 || (theta < PI && PI - theta < PI / 4.0)) {
            turnToAnglePD(robot, PI / 2.0, kClockwise, out);
        }
    }

    if (ballForecast.velocity < 0.3 && ball.x > 10.0 && ball.x < 15.0 &&
        ball.y > 65.0 && ball.y < 115.0) {
        ++gGoalKeeperStuckCount;
    } else {
        gGoalKeeperStuckCount = 0;
    }
    if (gGoalKeeperStuckCount > 200) gTimeFlag = 15;
    if (gTimeFlag > 0) {
        out.left  = (ball.y > robot.y) ? -30.0 : 30.0;
        out.right = (ball.y > robot.y) ?  30.0 : -30.0;
        --gTimeFlag;
    }
}


} // namespace fira::strategy
