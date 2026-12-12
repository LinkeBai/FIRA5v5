#pragma once
/// @file Avoidance.hpp
/// @brief 避障模块 — 边界/自碰/球/队友/对手聚类避障
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp 的 AvoidBound(), AvoidSelfBump(),
/// AvoidBall(), AvoidSelfRobots(), AvoidOpponentRobots()
///
/// NOTE on avoidBoundary()/processBoundary(): the original AvoidBound() was
/// declared in DecisionMakingx.h but never implemented or called anywhere in
/// the legacy codebase (dead declaration). There is therefore no original
/// algorithm to port for wall avoidance — these two functions are original
/// to the new codebase, not a port.

#include "core/Types.hpp"
#include <vector>
#include <array>

namespace fira::strategy {

/// Check and adjust command to avoid hitting field boundaries.
/// @param robot   current robot pose
/// @param output  (in/out) wheel velocity — may be overridden to avoid wall
/// @returns true if a boundary avoidance correction was applied.
/// @note Not a port — see file header note. No original implementation exists.
bool avoidBoundary(const Pose2D& robot, WheelVelocity& output);

/// Avoid collision with the ball (don't push the ball illegally).
/// Ported from CDecisionMakingx::AvoidBall().
bool avoidBall(const Pose2D& robot, Vec2 ball, Vec2 targetPt,
               WheelVelocity& output);

/// Avoid immediate physical bump with a teammate. Nudges sideways when a
/// teammate is right next to the robot along its current heading.
/// Ported from CDecisionMakingx::AvoidSelfBump() — the original only ever
/// checked against `Robot[]` (own team), never against opponents.
/// @param flag  0 = nudge at speed 15, nonzero = hold (speed 0)
bool avoidSelfBump(const Pose2D& robot,
                   const std::array<Pose2D, 5>& teammates,
                   int myIndex,
                   int flag,
                   WheelVelocity& output);

/// Avoid collision with our own teammates (cluster + steer-around).
/// Ported from CDecisionMakingx::AvoidSelfRobots().
/// @param samespeed  cruise speed while steering around the obstacle cluster
bool avoidTeammates(const Pose2D& robot,
                    const std::array<Pose2D, 5>& teammates,
                    int myIndex,
                    Vec2 directionPt,
                    double samespeed,
                    WheelVelocity& output);

/// Avoid collision with our own teammates — mapped name for AvoidSelfRobots.
/// Thin forwarder to avoidTeammates() (which is the faithful port); provided
/// so the AvoidSelfRobots→avoidSelfRobots name mapping is available directly.
bool avoidSelfRobots(const Pose2D& robot,
                     const std::array<Pose2D, 5>& teammates,
                     int myIndex,
                     Vec2 directionPt,
                     double samespeed,
                     WheelVelocity& output);

/// "M" variant of AvoidSelfRobots. Identical clustering/steer-around geometry,
/// but when no obstacle is in the way it does NOT bail out — it drives straight
/// toward directionPt at (50, 0) PD. Ported from
/// CDecisionMakingx::AvoidSelfRobotsM().
/// @returns true iff an avoidance steer was applied (matches the original's
///          return 1 on avoid, return 0 on the straight-drive fallthrough).
bool avoidSelfRobotsM(const Pose2D& robot,
                      const std::array<Pose2D, 5>& teammates,
                      int myIndex,
                      Vec2 directionPt,
                      double samespeed,
                      WheelVelocity& output);

/// Avoid ALL robots (teammates + opponents) as one obstacle field.
/// Ported from CDecisionMakingx::AvoidALLRobots(). Obstacles are opponents
/// first then teammates (self skipped), clustered up to 4 groups.
/// @returns true iff an avoidance steer was applied (else the original returns
///          0 and applies no command).
bool avoidAllRobots(const Pose2D& robot,
                    const std::array<Pose2D, 5>& teammates,
                    int myIndex,
                    const std::array<Vec2, 5>& opponents,
                    int numOpponents,
                    Vec2 directionPt,
                    double samespeed,
                    WheelVelocity& output);

/// "M" variant of AvoidALLRobots. Larger obstacle radius (15), higher speed
/// clamp (100), tighter near-branch (y<20), and — unlike the non-M version —
/// drives straight toward directionPt at (samespeed+20, endspeed) when clear.
/// Ported from CDecisionMakingx::AvoidALLRobotsM().
/// @returns true iff an avoidance steer was applied.
bool avoidAllRobotsM(const Pose2D& robot,
                     const std::array<Pose2D, 5>& teammates,
                     int myIndex,
                     const std::array<Vec2, 5>& opponents,
                     int numOpponents,
                     Vec2 directionPt,
                     double samespeed,
                     double endspeed,
                     WheelVelocity& output);

/// Avoid collision with opponent robots (cluster + steer-around).
/// Ported from CDecisionMakingx::AvoidOpponentRobots().
/// @note the original ignored its `samespeed` parameter for the actual
///       motion command (always used a hardcoded 60/25 PD); preserved here.
bool avoidOpponents(const Pose2D& robot,
                    const std::array<Vec2, 5>& opponents,
                    int numOpponents,
                    Vec2 directionPt,
                    WheelVelocity& output);

/// Comprehensive avoidance: check walls, self-bump, ball, teammates, opponents.
/// Returns true if any avoidance was triggered.
/// @param samespeed  cruise speed passed down to avoidTeammates (default 70,
///        matching the most common samespeed used at AvoidALLRobots/
///        AvoidSelfRobots call sites in the legacy code).
bool avoidAll(const Pose2D& robot,
              Vec2 ball,
              const std::array<Pose2D, 5>& teammates,
              int myIndex,
              const std::array<Vec2, 5>& opponents,
              int numOpponents,
              Vec2 directionPt,
              WheelVelocity& output,
              double samespeed = 70.0);

/// Boundary processing: adjust path to slide along walls.
/// @note Not a port — see file header note. No original implementation exists.
void processBoundary(const Pose2D& robot, Vec2 ball,
                     int fieldHalf, WheelVelocity& output);

/// 边界推球 —— 球贴近场地边界/角落时的推球脱困策略。
/// 逐行忠实移植自 DecisionMakingx.cpp CDecisionMakingx::BoundPushBall()
/// (line 22222-23026) + GetBoundAreaNo() (line 23027-23066)。
///
/// 依据球在场地边界的落区 (1..8, GetBoundAreaNo) 分支处理：机器人绕到球
/// 与边界之间，再原地差速旋转把球沿墙"扫"向对方半场。
///
/// 桩化点（旧成员依赖 → 新处理，均在 .cpp 内联注释标注）：
///   - GetWarInformation(CRect,...,kind) → 函数内 lambda 就地统计落在矩形
///     内的队友(kind=true)/对手(kind=false)数量，不依赖全局态势缓存。
///   - EndProcessFlag（旧成员：末端贴身标志）→ 局部近似
///     `endProcess = (distToBallPt<=10 && distToBall<=3)`（任务约定阈值）。
///   - New_EndProcess(...) → 调已移植的 newEndProcess()（其自身末端处理为
///     忠实移植，但依赖的对方门将位置在新版为桩，见 Shooting.hpp）。
///   - CS_ToPositionNew(...) → csApproach()（sameSpeed 参数被其忽略）。
///   - 跨帧 static 计数 (IsBoundFlag/count) → 函数内 static 忠实保留初值 0。
///
/// @param robot      当前机器人位姿（世界系，y 向上）
/// @param ball       球当前位置（世界系；旧 ballPt 与成员 ball 同源，见 .cpp）
/// @param bf         球轨迹预测，透传给 newEndProcess()
/// @param teammates  全部队友位姿（用于 kind=true 的矩形态势统计）
/// @param opponents  对手位置数组
/// @param numOpp     有效对手数量
/// @param out        out: 输出轮速
///
/// @note 局部变量 boundAreaNo 改名为 areaNo，避让工程已有的 boundAreaNo() 函数。
void boundPushBall(const Pose2D& robot, Vec2 ball, const BallForecast& bf,
                   const std::array<Pose2D, 5>& teammates,
                   const std::array<Vec2, 5>& opponents, int numOpp,
                   WheelVelocity& out, Vec2 oppGoalie = {0.0, 0.0});

// ═══════════════════════════════════════════════════════════════
//  卡死自恢复
// ═══════════════════════════════════════════════════════════════

/// 机器人卡死状态跟踪。
/// 每个机器人维护一个实例，在 RoleExecutor 中被调用。
/// 原 AvoidSelfDeal() 使用 static 局部变量跨帧计数，新版改为
/// 显式 struct 以支持多机器人独立追踪。
struct SelfDealState {
    int  stuckFrames   = 0;       // 连续被阻挡的帧数（40ms/帧）
    int  blockerIndex  = -1;      // 阻挡机器人的编号（-1 = 无）
    Vec2 blockerOffset = {0, 0};  // 阻挡者在机器人坐标系中的偏移
};

/// 检测并解除机器人卡死状态（被队友持续阻挡无法移动）。
/// 移植自 DecisionMakingx.cpp CDecisionMakingx::AvoidSelfDeal() (line 31247)
///
/// 算法：
///   1. 遍历队友，将队友位置变换到机器人坐标系（X=前进方向, Y=侧向）
///   2. 若任意队友在 |dy|<10cm 且 |dx|<7cm 范围内，计为"被阻挡"
///   3. 连续被同一队友阻挡 ≥20 帧（约 800ms）后触发脱困动作
///   4. 脱困：根据阻挡位置向相反方向差速旋转脱出
///
/// @param robot       当前机器人位姿
/// @param teammates   全部队友位姿数组
/// @param myIndex     自身在 teammates 中的索引
/// @param escapeSpeed 脱困基准速度（原版 samespeed 参数，通常 30）
/// @param state       in/out: 卡死状态追踪（跨帧持久）
/// @param output      out: 若触发脱困则写入轮速
/// @returns true 如果此帧检测到被阻挡（不一定是已脱困，只是"被挡"）
///
/// @note 原版 static 变量 count/k 在多机器人场景下有竞态 bug——
///       一次帧内多机器人调用时共享同一计数器。新版解耦为 per-robot
///       state 消除了这个问题。
bool avoidSelfDeal(const Pose2D& robot,
                   const std::array<Pose2D, 5>& teammates,
                   int myIndex,
                   double escapeSpeed,
                   SelfDealState& state,
                   WheelVelocity& output);

} // namespace fira::strategy
