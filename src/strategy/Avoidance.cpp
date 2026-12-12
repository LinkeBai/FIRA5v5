/// @file Avoidance.cpp
/// @brief 避障模块实现 — 移植自 DecisionMakingx.cpp
/// @date 2026-07-06
///
/// The obstacle-clustering + steer-around-point geometry used by
/// AvoidOpponentRobots() / AvoidSelfRobots() in the legacy code is >90%
/// identical between the two (same 16cm merge threshold, same rotate-into-
/// robot-frame projection, same near/far branch point construction). To
/// avoid five near-duplicate ~120-line copies while keeping every original
/// magic number, that shared geometry lives in clusterAvoid() below; each
/// ported function supplies only the constants/branches that differ in the
/// original (radius base, cluster cap, near-branch test, output speeds).
#include "StrategyCommon.hpp"
#include "Avoidance.hpp"
#include "MotionControl.hpp"
#include "Shooting.hpp"
#include "DecisionData.hpp"
#include "core/Geometry.hpp"
#include <cmath>
#include <vector>
#include <array>

namespace fira::strategy {

static constexpr double BOUND_MARGIN   = 10.0;  // distance from wall to trigger

bool avoidBoundary(const Pose2D& robot, WheelVelocity& out) {
    double x = robot.x, y = robot.y;
    bool triggered = false;

    if (x < BOUND_MARGIN && std::cos(robot.theta) < 0) {
        // Too close to left wall, moving toward it
        turn(30.0, out);
        triggered = true;
    }
    if (x > wallright - BOUND_MARGIN && std::cos(robot.theta) > 0) {
        turn(-30.0, out);
        triggered = true;
    }
    if (y < BOUND_MARGIN && std::sin(robot.theta) < 0) {
        turn(30.0, out);
        triggered = true;
    }
    if (y > walltop - BOUND_MARGIN && std::sin(robot.theta) > 0) {
        turn(-30.0, out);
        triggered = true;
    }
    return triggered;
}

bool avoidBall(const Pose2D& robot, Vec2 ball, Vec2 targetPt, WheelVelocity& out) {
    // Ported from CDecisionMakingx::AvoidBall(). det1..det4 are the original's
    // literal thresholds (comments in the source use the same names).
    constexpr double det1 = 20.0, det2 = 40.0, det3 = 25.0, det4 = 30.0;

    if (!(std::fabs(robot.y - ball.y) < det1 && robot.x > ball.x &&
          robot.x < ball.x + det2 && targetPt.x < ball.x)) {
        return false;
    }

    Vec2 pt1;
    if (ball.y < det3) {
        pt1 = {ball.x - 3.0, ball.y + det4};
        if (targetPt.y < pt1.y) { toPositionN(robot, pt1, 80.0, out); return true; }
    } else if (ball.y > walltop - det3) {
        pt1 = {ball.x - 3.0, ball.y - det4};
        if (targetPt.y > pt1.y) { toPositionN(robot, pt1, 80.0, out); return true; }
    } else if (robot.y >= ball.y) {
        pt1 = {ball.x - 3.0, ball.y + det4};
        if (targetPt.y < pt1.y) { toPositionN(robot, pt1, 80.0, out); return true; }
    } else {
        pt1 = {ball.x - 3.0, ball.y - det4};
        if (targetPt.y > pt1.y) { toPositionN(robot, pt1, 80.0, out); return true; }
    }
    return false;
}

bool avoidSelfBump(const Pose2D& robot, const std::array<Pose2D, 5>& teammates,
                   int myIndex, int flag, WheelVelocity& out) {
    // Ported from CDecisionMakingx::AvoidSelfBump().
    double samespeed = (flag != 0) ? 0.0 : 15.0;
    double theta = normalizeAngle2PI(robot.theta);
    bool applied = false;

    for (int i = 0; i < 5; ++i) {
        if (i == myIndex) continue;
        double dx1 = teammates[i].x - robot.x;
        double dy1 = teammates[i].y - robot.y;
        if (dx1 == 0.0 && dy1 == 0.0) continue;
        double dx = dx1 * std::cos(theta - PI / 2.0) + dy1 * std::sin(theta - PI / 2.0);
        double dy = -dx1 * std::sin(theta - PI / 2.0) + dy1 * std::cos(theta - PI / 2.0);
        if (std::fabs(dy) < 8.0 && std::fabs(dx) < 7.0) {
            if (out.left + out.right > 5.0) {
                if (dx < 0 && dy > 0) { out.left = samespeed; out.right = -samespeed; applied = true; }
                else if (dx > 0 && dy > 0) { out.left = -samespeed; out.right = samespeed; applied = true; }
            } else if (out.left + out.right < -5.0) {
                if (dx > 0 && dy < 0) { out.left = samespeed; out.right = -samespeed; applied = true; }
                else if (dx > 0 && dy > 0) { out.left = -samespeed; out.right = samespeed; applied = true; }
            }
            break; // original breaks on first proximity match regardless of branch taken
        }
    }
    return applied;
}

namespace {

/// Result of the shared clustering/steer-around-point computation.
struct ClusterResult {
    bool found = false;
    Vec2 targetPt;        ///< far-branch steer point (world frame)
    Vec2 tranTempPt1;     ///< near-branch candidate 1 (world frame)
    Vec2 tranTempPt2;     ///< near-branch candidate 2 (world frame)
    double localTempPt1Y = 0.0;   ///< TempPt1.y in the rotated robot-forward frame
    double obstacleLocalY = 0.0;  ///< forward distance (local Y) to the chosen obstacle/cluster
};

/// Faithful port of the obstacle-clustering + steer-around-point geometry
/// shared by AvoidOpponentRobots()/AvoidSelfRobots()/AvoidSelfRobotsM() in
/// DecisionMakingx.cpp. `obstacles` is the flat obstacle point list (already
/// filtered to exclude self); `maxClusters` bounds how many merged-cluster
/// slots are tracked — the original only ever handled 2 cluster slots for
/// these 4-5 obstacle variants (case 1 / case 2 in its switch statement).
ClusterResult clusterAvoid(const Pose2D& robot, Vec2 directionPt,
                            const std::vector<Vec2>& obstacles,
                            int maxClusters, double radiusBase) {
    ClusterResult res;
    const int n = static_cast<int>(obstacles.size());
    if (n == 0) return res;

    // Union-ish flat clustering: obstacles within 16cm of each other merge.
    std::vector<int> flag(n + 1, 0);
    int count = 0;
    for (int i = 1; i < n; ++i) {
        for (int j = i + 1; j <= n; ++j) {
            double d = obstacles[i - 1].distTo(obstacles[j - 1]);
            if (d < 16.0) {
                if (flag[i] == 0 && flag[j] == 0) {
                    flag[i] = flag[j] = count + 1;
                    count++;
                } else if (flag[i] != 0 && flag[j] != 0) {
                    flag[i] = flag[j] = std::min(flag[i], flag[j]);
                } else {
                    flag[i] = flag[j] = (flag[i] == 0 ? flag[j] : flag[i]);
                }
            }
        }
    }

    std::vector<double> radius(maxClusters + 1, radiusBase);
    std::vector<Vec2> centerPt(maxClusters + 1, Vec2{0.0, 0.0});
    std::vector<int> iCount(maxClusters + 1, 0);
    for (int i = 1; i <= n; ++i) {
        int f = flag[i];
        if (f >= 1 && f <= maxClusters) {
            centerPt[f] = centerPt[f] + obstacles[i - 1];
            iCount[f]++;
        }
    }
    for (int c = 1; c <= maxClusters; ++c) {
        if (iCount[c] == 0) continue;
        centerPt[c] = centerPt[c] / static_cast<double>(iCount[c]);
        double r = 0.0;
        for (int j = 1; j <= n; ++j) {
            if (flag[j] == c) {
                double d = obstacles[j - 1].distTo(centerPt[c]);
                if (d > r) r = d;
            }
        }
        radius[c] = r + 12.0;
    }

    // Rotate into robot-forward frame (forward = local +Y) and pick the
    // nearest obstacle/cluster ahead that the robot's path would clip.
    double trantheta = std::atan2(directionPt.y - robot.y, directionPt.x - robot.x);
    trantheta = normalizeAngle2PI(trantheta);
    trantheta = normalizeAngle2PI(trantheta - PI / 2.0);

    std::vector<Vec2> oRobot(n + 1);
    double temp = 200.0;
    int k = -1;
    for (int i = 1; i <= n; ++i) {
        int f = flag[i];
        double dx, dy;
        if (f >= 1 && f <= maxClusters) {
            dx = centerPt[f].x - robot.x;
            dy = centerPt[f].y - robot.y;
        } else {
            dx = obstacles[i - 1].x - robot.x;
            dy = obstacles[i - 1].y - robot.y;
        }
        double lx = dx * std::cos(trantheta) + dy * std::sin(trantheta);
        double ly = -dx * std::sin(trantheta) + dy * std::cos(trantheta);
        oRobot[i] = {lx, ly};
        double rad = (f >= 1 && f <= maxClusters) ? radius[f] : radiusBase;
        if (std::fabs(lx) < rad && ly > 0 && ly < temp) {
            temp = ly;
            k = i;
        }
    }

    if (k < 0 || !(temp > 0 && temp + 5.0 < robot.position().distTo(directionPt)))
        return res;

    int f = flag[k];
    double rad = (f >= 1 && f <= maxClusters) ? radius[f] : radiusBase;
    Vec2 pt1{oRobot[k].x - rad, oRobot[k].y};
    Vec2 pt2{oRobot[k].x + rad, oRobot[k].y};
    auto toWorld = [&](Vec2 p) -> Vec2 {
        return { p.x * std::cos(trantheta) - p.y * std::sin(trantheta) + robot.x,
                 p.x * std::sin(trantheta) + p.y * std::cos(trantheta) + robot.y };
    };
    Vec2 tranPt1 = toWorld(pt1);
    Vec2 tranPt2 = toWorld(pt2);
    bool whichPt1 = oRobot[k].x >= 0;
    Vec2 targetPt = whichPt1 ? tranPt1 : tranPt2;

    // Off-field clamp: if the chosen steer point falls outside the field
    // margin, fall back to the other side of the obstacle.
    if (targetPt.x < 8 || targetPt.x > 212 || targetPt.y < 8 || targetPt.y > 172) {
        whichPt1 = !whichPt1;
        targetPt = whichPt1 ? tranPt1 : tranPt2;
    }

    Vec2 basePt = whichPt1 ? pt1 : pt2;
    Vec2 tempPt1{basePt.x, basePt.y - rad / 2.0};
    Vec2 tempPt2{basePt.x, basePt.y + rad / 2.0};

    res.found = true;
    res.targetPt = targetPt;
    res.tranTempPt1 = toWorld(tempPt1);
    res.tranTempPt2 = toWorld(tempPt2);
    res.localTempPt1Y = tempPt1.y;
    res.obstacleLocalY = oRobot[k].y;
    return res;
}

} // namespace

bool avoidTeammates(const Pose2D& robot, const std::array<Pose2D, 5>& teammates,
                    int myIndex, Vec2 directionPt, double samespeed,
                    WheelVelocity& out) {
    // Ported from CDecisionMakingx::AvoidSelfRobots().
    if (samespeed >= 60.0) samespeed = 60.0;

    std::vector<Vec2> obstacles;
    obstacles.reserve(4);
    for (int i = 0; i < 5; ++i) {
        if (i == myIndex) continue;
        obstacles.push_back(teammates[i].position());
    }

    ClusterResult r = clusterAvoid(robot, directionPt, obstacles, /*maxClusters=*/2, /*radiusBase=*/12.0);
    if (!r.found) return false;

    if (r.obstacleLocalY < 30.0) {
        Vec2 dest = (r.localTempPt1Y < 1.0) ? r.tranTempPt2 : r.tranTempPt1;
        toPositionPD(robot, dest, samespeed, 35.0, out);
    } else {
        toPositionPD(robot, r.targetPt, samespeed, 35.0, out);
    }
    return true;
}

bool avoidOpponents(const Pose2D& robot, const std::array<Vec2, 5>& opponents,
                    int numOpponents, Vec2 directionPt, WheelVelocity& out) {
    // Ported from CDecisionMakingx::AvoidOpponentRobots(). The original
    // clamped its `samespeed` parameter but then never actually used it for
    // the motion command (hardcoded 60/25 PD) — preserved as-is; only
    // detected opponents are used as obstacles (the original always
    // iterated a fixed-size array of 5, phantom-obstacle-at-origin included
    // when fewer than 5 opponents were visible — not preserved, as it isn't
    // a tunable parameter, just a fixed-array artifact).
    std::vector<Vec2> obstacles;
    int count = (numOpponents < 5) ? numOpponents : 5;
    obstacles.reserve(count);
    for (int i = 0; i < count; ++i) obstacles.push_back(opponents[i]);

    ClusterResult r = clusterAvoid(robot, directionPt, obstacles, /*maxClusters=*/2, /*radiusBase=*/12.0);
    if (!r.found) return false;

    if (r.obstacleLocalY < 20.0) {
        Vec2 dest = (robot.position().distTo(r.tranTempPt1) < 10.0) ? r.tranTempPt2 : r.tranTempPt1;
        toPositionPD(robot, dest, 60.0, 25.0, out);
    } else {
        toPositionPD(robot, r.targetPt, 60.0, 25.0, out);
    }
    return true;
}

bool avoidSelfRobots(const Pose2D& robot, const std::array<Pose2D, 5>& teammates,
                     int myIndex, Vec2 directionPt, double samespeed,
                     WheelVelocity& out) {
    // Mapped name for AvoidSelfRobots — avoidTeammates() is the faithful port.
    return avoidTeammates(robot, teammates, myIndex, directionPt, samespeed, out);
}

bool avoidSelfRobotsM(const Pose2D& robot, const std::array<Pose2D, 5>& teammates,
                      int myIndex, Vec2 directionPt, double samespeed,
                      WheelVelocity& out) {
    // Ported from CDecisionMakingx::AvoidSelfRobotsM(). Byte-identical to
    // AvoidSelfRobots() except the final "no obstacle" branch: instead of
    // returning 0 with no command, it drives straight to directionpt @ (50,0).
    if (samespeed >= 60.0) samespeed = 60.0;

    std::vector<Vec2> obstacles;
    obstacles.reserve(4);
    for (int i = 0; i < 5; ++i) {
        if (i == myIndex) continue;
        obstacles.push_back(teammates[i].position());
    }

    ClusterResult r = clusterAvoid(robot, directionPt, obstacles, /*maxClusters=*/2, /*radiusBase=*/12.0);
    if (!r.found) {
        // 原版 else 分支：ToPositionPD(robot,directionpt,50,0,pSpeed); return 0;
        toPositionPD(robot, directionPt, 50.0, 0.0, out);
        return false;
    }

    if (r.obstacleLocalY < 30.0) {
        Vec2 dest = (r.localTempPt1Y < 1.0) ? r.tranTempPt2 : r.tranTempPt1;
        toPositionPD(robot, dest, samespeed, 35.0, out);
    } else {
        toPositionPD(robot, r.targetPt, samespeed, 35.0, out);
    }
    return true;
}

bool avoidAllRobots(const Pose2D& robot, const std::array<Pose2D, 5>& teammates,
                    int myIndex, const std::array<Vec2, 5>& opponents,
                    int numOpponents, Vec2 directionPt, double samespeed,
                    WheelVelocity& out) {
    // Ported from CDecisionMakingx::AvoidALLRobots(). Obstacles = opponents
    // first (as in the original OpponentRobot[] fill) then teammates with self
    // skipped; up to 4 merged clusters. Near-branch threshold 30 with
    // distTo(tranTempPt1)<10 test.
    if (samespeed >= 60.0) samespeed = 60.0;

    std::vector<Vec2> obstacles;
    int numOpp = (numOpponents < 5) ? numOpponents : 5;
    obstacles.reserve(numOpp + 4);
    for (int i = 0; i < numOpp; ++i) obstacles.push_back(opponents[i]);
    for (int i = 0; i < 5; ++i) {
        if (i == myIndex) continue;
        obstacles.push_back(teammates[i].position());
    }

    ClusterResult r = clusterAvoid(robot, directionPt, obstacles, /*maxClusters=*/4, /*radiusBase=*/12.0);
    if (!r.found) return false;  // 原版 else: return 0 (无命令)

    if (r.obstacleLocalY < 30.0) {
        Vec2 dest = (robot.position().distTo(r.tranTempPt1) < 10.0) ? r.tranTempPt2 : r.tranTempPt1;
        toPositionPD(robot, dest, samespeed, 35.0, out);
    } else {
        toPositionPD(robot, r.targetPt, samespeed, 35.0, out);
    }
    return true;
}

bool avoidAllRobotsM(const Pose2D& robot, const std::array<Pose2D, 5>& teammates,
                     int myIndex, const std::array<Vec2, 5>& opponents,
                     int numOpponents, Vec2 directionPt, double samespeed,
                     double endspeed, WheelVelocity& out) {
    // Ported from CDecisionMakingx::AvoidALLRobotsM(). Differs from
    // AvoidALLRobots: samespeed clamp 100, radiusBase 15, near-branch y<20
    // with distTo(tranTempPt1)<20 — but note the original writes tranTempPt2 in
    // BOTH sub-branches (the commented-out lines would have used tranTempPt1),
    // preserved faithfully. Steer speeds hardcoded (70,30); the clear-path
    // fallthrough drives to directionpt @ (samespeed+20, endspeed).
    if (samespeed >= 100.0) samespeed = 100.0;

    std::vector<Vec2> obstacles;
    int numOpp = (numOpponents < 5) ? numOpponents : 5;
    obstacles.reserve(numOpp + 4);
    for (int i = 0; i < numOpp; ++i) obstacles.push_back(opponents[i]);
    for (int i = 0; i < 5; ++i) {
        if (i == myIndex) continue;
        obstacles.push_back(teammates[i].position());
    }

    ClusterResult r = clusterAvoid(robot, directionPt, obstacles, /*maxClusters=*/4, /*radiusBase=*/15.0);
    if (!r.found) {
        // 原版 else：ToPositionPD(robot,directionpt,samespeed+20,endspeed); return 0;
        toPositionPD(robot, directionPt, samespeed + 20.0, endspeed, out);
        return false;
    }

    if (r.obstacleLocalY < 20.0) {
        // 原版两分支都写 TranTempPt2（tranTempPt1 那行被注释掉），忠实保留。
        toPositionPD(robot, r.tranTempPt2, 70.0, 30.0, out);
    } else {
        toPositionPD(robot, r.targetPt, 70.0, 30.0, out);
    }
    return true;
}

bool avoidAll(const Pose2D& robot, Vec2 ball,
              const std::array<Pose2D, 5>& teammates, int myIndex,
              const std::array<Vec2, 5>& opponents, int numOpponents,
              Vec2 directionPt, WheelVelocity& out, double samespeed) {
    if (avoidBoundary(robot, out)) return true;
    if (avoidSelfBump(robot, teammates, myIndex, /*flag=*/0, out)) return true;
    if (avoidBall(robot, ball, directionPt, out)) return true;
    if (avoidTeammates(robot, teammates, myIndex, directionPt, samespeed, out)) return true;
    if (avoidOpponents(robot, opponents, numOpponents, directionPt, out)) return true;
    return false;
}

void processBoundary(const Pose2D& robot, Vec2 ball,
                     int /*fieldHalf*/, WheelVelocity& out) {
    // Slide along the nearest wall if we're too close
    double x = robot.x, y = robot.y;
    double margin = 8.0;

    if (x < margin || x > wallright - margin ||
        y < margin || y > walltop - margin) {
        // Move toward center
        Vec2 center{CENTER_X, CENTER_Y};
        toPositionPD(robot, center, 20.0, 10.0, out);
    }
}

// ═══════════════════════════════════════════════════════════════
//  卡死自恢复 — 移植自 CDecisionMakingx::AvoidSelfDeal() (line 31247)
// ═══════════════════════════════════════════════════════════════
///
/// 原版用 static 局部变量 count / k 跨帧计数。新版改为调用者维护
/// SelfDealState 实例（每机器人一个），消除了原版多机器人共享
/// 同一 static 计数器的竞态问题。
///
/// 算法分三步：
///   (1) 检测阶段：遍历队友，在机器人坐标系中找阻塞者
///       （Y 偏移 < 10cm, X 偏移 < 7cm）
///   (2) 确认阶段：再次验证阻塞状态是否持续，防止误判
///   (3) 脱困阶段：累计 20 帧后根据阻塞位置向相反方向差速脱出

bool avoidSelfDeal(const Pose2D& robot,
                   const std::array<Pose2D, 5>& teammates,
                   int myIndex,
                   double escapeSpeed,
                   SelfDealState& state,
                   WheelVelocity& output) {

    // ── 步骤 1：检测是否有队友阻挡 ──
    double theta = normalizeAngle2PI(robot.theta);

    if (state.stuckFrames == 0) {
        state.blockerIndex = -1;
        for (int i = 0; i < 5; ++i) {
            if (i == myIndex) continue;

            double dx1 = teammates[i].x - robot.x;
            double dy1 = teammates[i].y - robot.y;
            if (dx1 == 0.0 && dy1 == 0.0) continue;

            // 变换到机器人坐标系：X=前进方向(Rotate by theta-Pi/2), Y=侧向
            // 原版: dx = dx1*cos(theta-Pi/2) + dy1*sin(theta-Pi/2)
            //       dy = -dx1*sin(theta-Pi/2) + dy1*cos(theta-Pi/2)
            double ct = std::cos(theta - PI / 2.0);
            double st = std::sin(theta - PI / 2.0);
            double dx = dx1 * ct + dy1 * st;
            double dy = -dx1 * st + dy1 * ct;

            // 队友在正前方 7cm、侧向 10cm 内视为阻挡
            if (std::fabs(dy) < 10.0 && std::fabs(dx) < 7.0) {
                state.blockerIndex  = i;
                state.blockerOffset = {dx, dy};
                state.stuckFrames   = 1;
                break;  // 原版用 !count 保证只找一个
            }
        }
        return state.stuckFrames > 0;
    }

    // ── 步骤 2：确认阻挡状态是否持续 ──
    // 原版：再次读取 blocker 的位置并重新变换验证
    if (state.blockerIndex >= 0) {
        int k = state.blockerIndex;
        double dx1 = teammates[k].x - robot.x;
        double dy1 = teammates[k].y - robot.y;

        double ct = std::cos(theta - PI / 2.0);
        double st = std::sin(theta - PI / 2.0);
        double dx = dx1 * ct + dy1 * st;
        double dy = -dx1 * st + dy1 * ct;

        if (std::fabs(dy) < 10.0 && std::fabs(dx) < 7.0) {
            state.stuckFrames++;
            state.blockerOffset = {dx, dy};
        } else {
            // 阻挡者已移开，重置
            state.blockerIndex = -1;
            state.stuckFrames  = 0;
            state.blockerOffset = {0, 0};
            return false;
        }
    }

    // ── 步骤 3：累计 20 帧后触发脱困动作 ──
    if (state.stuckFrames >= 20) {
        double dx = state.blockerOffset.x;
        double dy = state.blockerOffset.y;
        // 原版脱困逻辑：根据阻挡者相对位置输出差速让机器人旋出
        // dy<=0 → 阻挡者在侧方向左（机器人坐标 Y≤0），差速向右旋出
        // dy>0  → 阻挡者在侧方向右，差速向左旋出
        if (dy <= 0.0) {
            if (dx >= 0.0) {
                // 阻挡者在左前方：左轮慢、右轮快 → 向右前旋出
                output.left  = escapeSpeed;
                output.right = escapeSpeed + 30.0;
            } else {
                // 阻挡者在左后方：左轮快、右轮慢 → 向右后旋出
                output.left  = escapeSpeed + 30.0;
                output.right = escapeSpeed;
            }
        } else {
            if (dx >= 0.0) {
                // 阻挡者在右前方：左轮倒转、右轮更快倒转 → 向左后旋出
                output.left  = -escapeSpeed;
                output.right = -escapeSpeed - 30.0;
            } else {
                // 阻挡者在右后方：左轮更快倒转、右轮倒转 → 向左前旋出
                output.left  = -escapeSpeed - 30.0;
                output.right = -escapeSpeed;
            }
        }
        return true;  // 已触发脱困，调用者应使用 output 而非后续指令
    }

    return state.stuckFrames > 0;  // 被阻挡但尚未到脱困阈值
}

// ═══════════════════════════════════════════════════════════════
//  边界推球 — 移植自 CDecisionMakingx::BoundPushBall() (line 22222-23026)
// ═══════════════════════════════════════════════════════════════

namespace {

// 原 CDecisionMakingx::Getpt2ptAngle() line 23067 — a→b 连线相对 X 轴夹角。
// Shooting.cpp 里同名函数在匿名命名空间内不可见，这里就地复制同一算式。
inline double bpbPt2PtAngle(Vec2 a, Vec2 b) {
    return normalizeAngle2PI(std::atan2(b.y - a.y, b.x - a.x));
}

// 原 CDecisionMakingx::GetBoundAreaNo() line 23027-23066 — 逐行照搬。
//   区域编号 (walltop=180 上, wallright=220 右):
//   上半场(y>90): x<15→1, y>walltop-15→2, x>wallright-15→3, 否则→7
//   下半场      : x<15→4, y<15→5,          x>wallright-15→6, 否则→8
inline int bpbGetBoundAreaNo(Vec2 pt) {
    int areaNo;
    if (pt.y > walltop / 2) {
        if (pt.x < 15)                  areaNo = 1;
        else if (pt.y > walltop - 15)   areaNo = 2;
        else if (pt.x > wallright - 15) areaNo = 3;
        else                            areaNo = 7;
    } else {
        if (pt.x < 15)                  areaNo = 4;
        else if (pt.y < 15)             areaNo = 5;
        else if (pt.x > wallright - 15) areaNo = 6;
        else                            areaNo = 8;
    }
    return areaNo;
}

} // namespace

void boundPushBall(const Pose2D& robotIn, Vec2 ball, const BallForecast& bf,
                   const std::array<Pose2D, 5>& teammates,
                   const std::array<Vec2, 5>& opponents, int numOpp,
                   WheelVelocity& rbV, Vec2 oppGoalie) {
    // 旧版 charRobot 是按值传入、theta 会被就地规范化的副本；这里复制一份。
    Pose2D charRobot = robotIn;
    // 旧版有两个球坐标：形参 ballPt（会被钳制在场内）与成员 ball（原始）。
    // 所有调用点都以同一 ball 传入两者（见 grep 调用点），故此处 ballPt 源自
    // 入参 ball 的副本，而 ball 保留原始未钳制值。
    Vec2 ballPt = ball;

    double  errord, errord1;                       // line 22225-22231
    double  dx, dy, dist;
    double  TurnV;
    double  distT, d1, d2;

    errord  = 10;
    errord1 = 0;

    int areaNo = bpbGetBoundAreaNo(ballPt);        // line 22233 (局部改名 boundAreaNo→areaNo)
    charRobot.theta = normalizeAngle2PI(charRobot.theta);   // 原 cn_AngleTrim2PI
    Vec2 tempPt, target;

    if (ballPt.x < errord1) ballPt.x = errord1;    // line 22236-22243 钳制在场内
    if (ballPt.y < errord1) ballPt.y = errord1;
    if (ballPt.x > wallright - errord1) ballPt.x = wallright - errord1;
    if (ballPt.y > walltop  - errord1) ballPt.y = walltop  - errord1;

    if (ball.x < 35) { TurnV = 40; }               // line 22244-22251 (原 //50)
    else { TurnV = decision_data::basic::turnSpeed; }   // decisiondata[1][0]=70

    distT = decision_data::basic::turnDist;        // decisiondata[1][2]=7
    d1 = 6;                                         // line 22254 离边界距离
    // decisiondata[1][3]：旧代码手注 //8，但迁移后 DecisionData 取 ini 值=10。
    // 依"参数集中"原则取具名常量（偏离旧手注 8→10，见最终报告）。
    d2 = decision_data::basic::reachBoundDist;     // decisiondata[1][3]

    Vec2 cs_robot{charRobot.x, charRobot.y};       // line 22257-22261
    Vec2 goal{wallright + 3.0, CENTER_Y};          // 对方球门中线 (220+3, 90)

    // 原 New_EndProcess(1,...)：写入 rbV 并置 EndProcessFlag。这里调忠实移植的
    // newEndProcess() 复现运动写入；末端标志改用下方局部近似。 line 22264
    newEndProcess(charRobot, goal, ball, 1, opponents, numOpp, rbV, bf, oppGoalie);

    // 真 EndProcessFlag：上面 newEndProcess() 已照老版 New_EndProcess(line 22264)
    // 忠实置位 TU 级镜像 g_endProcessFlag，这里读回作为下方各 EndProcessFlag 门的
    // 判据（原 BoundPushBall 就是读同一个运动层全局，见 gate 22503/22533/22850/…）。
    int EndProcessFlag = lastEndProcessFlag();

    // 桩化 GetWarInformation：就地统计落在 [left,right]×[bottom,top] 矩形内的车。
    // kind=true 统计队友，kind=false 统计对手（与旧函数 line 30216-30238 一致）。
    // 旧版矩形边界用 (int)ball.x 截断，这里保留同样的取整以求逐位一致。
    auto countInRect = [&](double left, double bottom, double right, double top,
                           bool kind) -> int {
        int L = (int)left, B = (int)bottom, R = (int)right, T = (int)top;
        int cnt = 0;
        if (kind) {
            for (int i = 0; i < 5; ++i)
                if (teammates[i].x > L && teammates[i].y > B &&
                    teammates[i].x < R && teammates[i].y < T) cnt++;
        } else {
            for (int i = 0; i < numOpp && i < 5; ++i)
                if (opponents[i].x > L && opponents[i].y > B &&
                    opponents[i].x < R && opponents[i].y < T) cnt++;
        }
        return cnt;
    };

    switch (areaNo) {
    case 1:  // 需要目标车向左旋转
        {
            tempPt.x = 3.0;                         // NUMBER2=3
            tempPt.y = walltop + 3.0;

            // 防止推球误撞队友 line 22275
            if (ballPt.y < 145 && charRobot.x > ballPt.x &&
                (ballPt.y - charRobot.y) / (ballPt.x - charRobot.x) > -3 / 4) {  // 旧整除 -3/4==0
                target.x = ballPt.x + d1;
                target.y = ballPt.y - d2;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 55, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);
                return;
            }

            // 球在身前的处理 line 22295
            if (charRobot.x < errord && charRobot.y >= ballPt.y) {
                target.x = ballPt.x + d1;
                target.y = ballPt.y - d2;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 70, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);
                return;
            }

            // 角度不对时的处理 line 22316
            if (charRobot.x < errord &&
                (charRobot.theta >= 0 && charRobot.theta < .4 * PI ||
                 charRobot.theta > 0.6 * PI && charRobot.theta < 1.4 * PI ||
                 charRobot.theta > 1.6 * PI && charRobot.theta < 2 * PI)) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                Vec2 rbPt{charRobot.x, charRobot.y};
                double Error_theta = bpbPt2PtAngle(rbPt, ballPt) - charRobot.theta;
                if (Error_theta < 0)      Error_theta = -Error_theta;
                if (Error_theta > PI)     Error_theta -= PI;
                if (Error_theta > PI / 2) Error_theta = PI - Error_theta;
                if (dist > distT) {
                    if (Error_theta < 0.15 * PI)
                        toPositionN(charRobot, ballPt, 50, rbV);
                    else {
                        FIRA_RESETTABLE(int, IsBoundFlag, 0);
                        if (charRobot.x <= 5) IsBoundFlag++;
                        else                  IsBoundFlag = 0;
                        if (IsBoundFlag > 20) {
                            Vec2 pt{8, charRobot.y};
                            toPositionN(charRobot, pt, 60, rbV);
                        } else
                            turnToPointPD(charRobot, ballPt, 0, rbV);
                    }
                } else {
                    rbV.left  = TurnV;
                    rbV.right = -TurnV;
                }
                return;
            }

            // 球在角落时的处理 line 22362
            if (ballPt.x < 8 && ballPt.y > walltop - 8) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > distT) toPositionN(charRobot, ballPt, 70, rbV);
                else { rbV.left = TurnV; rbV.right = -TurnV; }
                return;
            }
        }
        break;
    case 2:
        {
            tempPt.x = wallright;                  // line 22383
            tempPt.y = walltop - 3.0 - 3;          // NUMBER2=3
            dx = charRobot.x - ballPt.x;
            dy = charRobot.y - ballPt.y;
            dist = std::sqrt(dx * dx + dy * dy);
            if (ball.x >= CENTER_X && dx < 0 && dist <= 10 &&
                ((charRobot.theta > PI * 5 / 6 && charRobot.theta <= PI) ||
                 (charRobot.theta > PI * 11 / 6 && charRobot.theta <= 2 * PI))) {
                tempPt.x = wallright + 5;
                tempPt.y = walltop / 2;
            }

            // CRect(ball.x, ball.y+7, ball.x+20, ball.y-7), kind=true(队友) line 22396
            int carnum = countInRect(ball.x, ball.y - 7, ball.x + 20, ball.y + 7, true);

            if ((ball.x >= 160 || carnum != 0) && dx < 0 && dist < 7.5) {
                rbV.left = TurnV;  rbV.right = -TurnV;
                return;
            }

            // 球在身前的处理 line 22407
            if (charRobot.y > walltop - errord && charRobot.x >= ballPt.x) {
                target.x = ballPt.x - d2;
                target.y = ballPt.y - d1;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 70, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);

                if (geo::distance(charRobot.position(), ball) < 7 &&
                    charRobot.y > ball.y && charRobot.x - 3.5 > ball.x) {
                    rbV.left = -TurnV; rbV.right = TurnV;
                } else if (geo::distance(charRobot.position(), ball) < 7 &&
                           charRobot.y < ball.y && charRobot.x - 3.5 > ball.x) {
                    rbV.left = TurnV; rbV.right = -TurnV;
                }
                return;
            }
            // 车在边界且出射角度不接近水平 line 22438
            if (charRobot.y > walltop - errord &&
                (charRobot.theta > .2 * PI && charRobot.theta < .8 * PI ||
                 charRobot.theta > 1.2 * PI && charRobot.theta < 1.8 * PI)) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                Vec2 rbPt{charRobot.x, charRobot.y};
                double Error_theta = bpbPt2PtAngle(rbPt, ballPt) - charRobot.theta;
                if (Error_theta < 0)      Error_theta = -Error_theta;
                if (Error_theta > PI)     Error_theta -= PI;
                if (Error_theta > PI / 2) Error_theta = PI - Error_theta;
                if (dist > distT) {
                    if (Error_theta < 0.15 * PI)
                        toPositionN(charRobot, ballPt, 50, rbV);
                    else {
                        FIRA_RESETTABLE(int, IsBoundFlag, 0);
                        if (charRobot.y > 176) IsBoundFlag++;  // 靠近顶部边界
                        else                   IsBoundFlag = 0;
                        if (IsBoundFlag > 20) {
                            Vec2 pt{charRobot.x, 170};
                            toPositionN(charRobot, pt, 60, rbV);
                        } else
                            turnToPointPD(charRobot, ballPt, 0, rbV);
                    }
                } else {
                    rbV.left = TurnV; rbV.right = -TurnV;
                }
                return;
            }

            // 球在角落时的处理 line 22485
            if (ballPt.x > wallright - 8 && ballPt.y > walltop - 8) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > distT) toPositionN(charRobot, ballPt, 70, rbV);
                else { rbV.left = TurnV; rbV.right = -TurnV; }
                return;
            }

            if (EndProcessFlag == 1) {             // line 22503
                newEndProcess(charRobot, goal, ball, 1, opponents, numOpp, rbV, bf, oppGoalie);
                return;
            } else if (dist < 7.0 && cs_robot.y > 170 && cs_robot.x < ball.x && ball.y > 170) {
                rbV.left = TurnV; rbV.right = -TurnV;
                return;
            } else {
                csApproach(charRobot, ballPt, tempPt, 0.0, 1, rbV, oppGoalie, bf);  // ★传真球速 bf(此前丢→球动时 velocity=0 不忠实)
            }
            return;
        }
        break;
    case 3:
        {
            tempPt.x = wallright;                  // line 22523
            tempPt.y = walltop / 2 - 5;
            dx = charRobot.x - ballPt.x;
            dy = charRobot.y - ballPt.y;
            dist = std::sqrt(dx * dx + dy * dy);

            // CRect(ball.x-6, ball.y, ball.x+6, ball.y-10), kind=false(对手) line 22530
            int num = countInRect(ball.x - 6, ball.y - 10, ball.x + 6, ball.y, false);
            if (EndProcessFlag == 0 && num == 0 && dy > 0 && dist < 8) {
                rbV.left = TurnV; rbV.right = -TurnV;
                return;
            }

            // 球在身前的处理 line 22542
            if (charRobot.x > wallright - errord && charRobot.y <= ballPt.y) {
                target.x = ballPt.x - d1;
                target.y = ballPt.y + d2;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 70, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);
                return;
            }

            // 角度不对时的处理 line 22563
            if (charRobot.x > wallright - errord &&
                (charRobot.theta >= 0 && charRobot.theta < .4 * PI ||
                 charRobot.theta > .6 * PI && charRobot.theta < 1.4 * PI ||
                 charRobot.theta > 1.6 * PI && charRobot.theta < 2 * PI)) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                Vec2 rbPt{charRobot.x, charRobot.y};
                double Error_theta = bpbPt2PtAngle(rbPt, ballPt) - charRobot.theta;
                if (Error_theta < 0)      Error_theta = -Error_theta;
                if (Error_theta > PI)     Error_theta -= PI;
                if (Error_theta > PI / 2) Error_theta = PI - Error_theta;
                if (dist > distT) {
                    if (Error_theta < 0.1 * PI)
                        toPositionN(charRobot, ballPt, 50, rbV);
                    else
                        turnToPointPD(charRobot, ballPt, 0, rbV);
                } else {
                    rbV.left = TurnV; rbV.right = -TurnV;
                }
                return;
            }

            FIRA_RESETTABLE(int, count, 0);                  // line 22593
            if (num != 0 && charRobot.y > ball.y && charRobot.y < ball.y + 10 &&
                geo::distance(charRobot.position(), ballPt) < 10)
                count++;
            else
                count = 0;
            if (count > 20) {
                if (charRobot.x <= wallright - 5) {
                    rbV.left = TurnV; rbV.right = -TurnV;
                } else {
                    Vec2 tempPt2{charRobot.x - 5, charRobot.y + 10};
                    toPositionN(charRobot, tempPt2, 60, rbV);
                }
                return;
            }
        }
        break;
    case 4:
        {
            tempPt.x = 3.0;                         // NUMBER2=3 line 22619
            tempPt.y = 3.0;

            // 防止推球误撞队友 line 22623
            if (ballPt.y > 35 && charRobot.x > ballPt.x &&
                (ballPt.y - charRobot.y) / (ballPt.x - charRobot.x) < 3 / 4) {  // 旧整除 3/4==0
                target.x = ballPt.x + d1;
                target.y = ballPt.y + d2;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 55, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);
                return;
            }
            // 球在身前的处理 line 22642
            if (charRobot.x < errord && charRobot.y <= ballPt.y) {
                target.x = ballPt.x + d1;
                target.y = ballPt.y + d2;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 70, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);
                return;
            }

            // 角度不对时的处理 line 22663
            if (charRobot.x < errord &&
                (charRobot.theta >= 0 && charRobot.theta < .4 * PI ||
                 charRobot.theta > .6 * PI && charRobot.theta < 1.4 * PI ||
                 charRobot.theta > 1.6 * PI && charRobot.theta < 2 * PI)) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                Vec2 rbPt{charRobot.x, charRobot.y};
                double Error_theta = bpbPt2PtAngle(rbPt, ballPt) - charRobot.theta;
                if (Error_theta < 0)      Error_theta = -Error_theta;
                if (Error_theta > PI)     Error_theta -= PI;
                if (Error_theta > PI / 2) Error_theta = PI - Error_theta;
                if (dist > distT) {
                    if (Error_theta < 0.1 * PI)
                        toPositionN(charRobot, ballPt, 50, rbV);
                    else {
                        FIRA_RESETTABLE(int, IsBoundFlag, 0);
                        if (charRobot.x < 4) IsBoundFlag++;
                        else                 IsBoundFlag = 0;
                        if (IsBoundFlag > 20) {
                            Vec2 pt{7, charRobot.y};
                            toPositionN(charRobot, pt, 60, rbV);
                        } else
                            turnToPointPD(charRobot, ballPt, 0, rbV);
                    }
                } else {
                    rbV.left = -TurnV; rbV.right = TurnV;
                }
                return;
            }

            // 球在角落时的处理 line 22709
            if (ballPt.x < 8 && ballPt.y < 8) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 6) toPositionN(charRobot, ballPt, 70, rbV);
                else { rbV.left = -TurnV; rbV.right = TurnV; }
                return;
            }
        }
        break;
    case 5:
        {
            tempPt.x = wallright;                  // line 22730
            tempPt.y = 3.0 + 3.0;                  // NUMBER2=3
            dx = charRobot.x - ballPt.x;
            dy = charRobot.y - ballPt.y;
            dist = std::sqrt(dx * dx + dy * dy);
            if (ball.x >= CENTER_X && dx < 0 && dist <= 10 &&
                ((charRobot.theta > PI * 5 / 6 && charRobot.theta <= PI) ||
                 (charRobot.theta > PI * 11 / 6 && charRobot.theta <= 2 * PI))) {
                tempPt.x = wallright + 5;
                tempPt.y = walltop / 2;
            }

            // CRect(ball.x, ball.y+7, ball.x+20, ball.y-7), kind=true(队友) line 22743
            int carnum = countInRect(ball.x, ball.y - 7, ball.x + 20, ball.y + 7, true);

            if ((ball.x >= 160 || carnum != 0) && dx < 0 && dist < 7.5) {
                rbV.left = -TurnV; rbV.right = TurnV;
                return;
            }

            // 球在身前的处理 line 22754
            if (charRobot.y < errord && charRobot.x >= ballPt.x) {
                target.x = ballPt.x - d2;
                target.y = ballPt.y + d1;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 70, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);

                if (geo::distance(charRobot.position(), ball) < 7 &&
                    charRobot.y > ball.y && charRobot.x - 3.5 > ball.x) {
                    rbV.left = -TurnV; rbV.right = TurnV;
                } else if (geo::distance(charRobot.position(), ball) < 7 &&
                           charRobot.y < ball.y && charRobot.x - 3.5 > ball.x) {
                    rbV.left = TurnV; rbV.right = -TurnV;
                }
                return;
            }

            // 角度不对时的处理 line 22787
            if (charRobot.y < errord &&
                (charRobot.theta > .1 * PI && charRobot.theta < .9 * PI ||
                 charRobot.theta > 1.1 * PI && charRobot.theta < 1.9 * PI)) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                Vec2 rbPt{charRobot.x, charRobot.y};
                double Error_theta = bpbPt2PtAngle(rbPt, ballPt) - charRobot.theta;
                if (Error_theta < 0)      Error_theta = -Error_theta;
                if (Error_theta > PI)     Error_theta -= PI;
                if (Error_theta > PI / 2) Error_theta = PI - Error_theta;
                if (dist > distT) {
                    if (Error_theta < 0.15 * PI)
                        toPositionN(charRobot, ballPt, 50, rbV);
                    else {
                        FIRA_RESETTABLE(int, IsBoundFlag, 0);
                        if (charRobot.y < 4) IsBoundFlag++;
                        else                 IsBoundFlag = 0;
                        if (IsBoundFlag > 20) {
                            Vec2 pt{charRobot.x, 7};
                            toPositionN(charRobot, pt, 60, rbV);
                        } else
                            turnToPointPD(charRobot, ballPt, 0, rbV);
                    }
                } else {
                    rbV.left = -TurnV; rbV.right = TurnV;
                }
                return;
            }

            // 球在角落时的处理 line 22833
            if (ballPt.x > wallright - 8 && ballPt.y < 8) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 6) toPositionN(charRobot, ballPt, 70, rbV);
                else { rbV.left = -TurnV; rbV.right = TurnV; }
                return;
            }
            if (EndProcessFlag == 1) {             // line 22850
                newEndProcess(charRobot, goal, ball, 1, opponents, numOpp, rbV, bf, oppGoalie);
                return;
            } else if (dist < 7.0 && cs_robot.y < 10 && cs_robot.x < ball.x && ball.y < 10) {
                rbV.left = -TurnV; rbV.right = +TurnV;
                return;
            } else {
                csApproach(charRobot, ballPt, tempPt, 0.0, 1, rbV, oppGoalie, bf);  // ★传真球速 bf(此前丢→球动时 velocity=0 不忠实)
            }
            return;
        }
        break;
    case 6:
        {
            tempPt.x = wallright;                  // line 22871
            tempPt.y = walltop / 2 + 5;
            dx = charRobot.x - ballPt.x;
            dy = charRobot.y - ballPt.y;
            dist = std::sqrt(dx * dx + dy * dy);

            // CRect(ball.x-6, ball.y+10, ball.x+6, ball.y), kind=false(对手) line 22878
            int num = countInRect(ball.x - 6, ball.y, ball.x + 6, ball.y + 10, false);
            if (EndProcessFlag == 0 && num == 0 && dy < 0 && dist < 8) {
                rbV.left = -TurnV; rbV.right = TurnV;
                return;
            }

            // 球在身前的处理 line 22889
            if (charRobot.x > wallright - errord && charRobot.y >= ballPt.y) {
                target.x = ballPt.x - d1;
                target.y = ballPt.y - d2;
                dx = charRobot.x - target.x;
                dy = charRobot.y - target.y;
                dist = std::sqrt(dx * dx + dy * dy);
                if (dist > 2) toPositionN(charRobot, target, 70, rbV);
                else          turnToPointPD(charRobot, ballPt, 0, rbV);
                return;
            }

            // 角度不对时的处理 line 22911
            if (charRobot.x > wallright - errord &&
                (charRobot.theta >= 0 && charRobot.theta < .4 * PI ||
                 charRobot.theta > .6 * PI && charRobot.theta < 1.4 * PI ||
                 charRobot.theta > 1.6 * PI && charRobot.theta < 2 * PI)) {
                dx = charRobot.x - ballPt.x;
                dy = charRobot.y - ballPt.y;
                dist = std::sqrt(dx * dx + dy * dy);
                Vec2 rbPt{charRobot.x, charRobot.y};
                double Error_theta = bpbPt2PtAngle(rbPt, ballPt) - charRobot.theta;
                if (Error_theta < 0)      Error_theta = -Error_theta;
                if (Error_theta > PI)     Error_theta -= PI;
                if (Error_theta > PI / 2) Error_theta = PI - Error_theta;
                if (dist > distT) {
                    if (Error_theta < 0.1 * PI)
                        toPositionN(charRobot, ballPt, 50, rbV);
                    else
                        turnToPointPD(charRobot, ballPt, 0, rbV);
                } else {
                    rbV.left = -TurnV; rbV.right = TurnV;
                }
                return;
            }

            FIRA_RESETTABLE(int, count, 0);                  // line 22941
            if (num != 0 && charRobot.y > ball.y - 10 && charRobot.y < ball.y &&
                geo::distance(charRobot.position(), ballPt) < 10)
                count++;
            else
                count = 0;
            if (count > 20) {
                if (charRobot.x <= wallright - 5) {
                    rbV.left = -TurnV; rbV.right = TurnV;
                } else {
                    Vec2 tempPt2{charRobot.x - 5, charRobot.y - 10};
                    toPositionN(charRobot, tempPt2, 60, rbV);
                }
                return;
            }
        }
        break;
    case 7:
    case 8:                                         // line 22966
        {
            csApproach(charRobot, ballPt, goal, 0.0, 1, rbV, oppGoalie, bf);
        }
        [[fallthrough]];                            // 旧版 case 8 无 break，落入 default
    default:
        break;
    }

    csApproach(charRobot, ballPt, goal, 0.0, 1, rbV, oppGoalie, bf);   // line 22975 ★传真球速

    // line 22978 — 贴对方球门线时的扫球微调
    if (EndProcessFlag == 0 && charRobot.x > 205 &&
        geo::distance(charRobot.position(), ballPt) < 7.5 && charRobot.x < ball.x) {
        if (ball.y < 90 && ball.y > 70) {
            if (ball.y > charRobot.y) { rbV.left = 60;  rbV.right = -60; }
            else                      { rbV.left = -60; rbV.right = 60;  }
        } else if (ball.y > 90 && ball.y < 115) {
            if (ball.y < charRobot.y) { rbV.left = -60; rbV.right = 60;  }
            else                      { rbV.left = 60;  rbV.right = -60; }
        } else {
            if (ball.y < 90)      { rbV.left = -60; rbV.right = 60; }
            else if (ball.y > 90) { rbV.left = 60;  rbV.right = -60; }
        }
    }
}

} // namespace fira::strategy
