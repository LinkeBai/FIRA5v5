#pragma once
/// @file RoleAllocator.hpp
/// @brief 角色分配器 — 基于性能评分将角色分配给机器人
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp 的 charAllot(), charPerformance(),
/// GetBestRobot(), robotManager()

#include "core/Types.hpp"
#include <array>

namespace fira::strategy {

/// Compute performance score: lower = better fit for the role.
/// @param role       role number (1-207)
/// @param robot      robot pose
/// @param robotIndex robot number (0-4)
/// @param ball       ball position
/// @param targetPt   role-specific target point
/// @param ballForecast  current fitted ball trajectory (BallTracker::forecast()).
///        Used by cases 4/5/6/23/60 to intersect the ball's predicted path
///        with a defensive line, matching the legacy `ballCharacter.Formu`
///        lookahead in charPerformance(); pass a default-constructed
///        BallForecast{} if unavailable (those cases fall back to the same
///        current-ball-position approximation the legacy code uses when its
///        own trajectory intersection is invalid/out of range).
/// @param flag1      true if the ball has been heading toward the X=0 wall
///        over the last few frames — see BallTracker::approachingLeftWall().
///        Matches the legacy `flag_1` local in charPerformance().
/// @returns cost (lower is better)
double computeRolePerformance(int role, const Pose2D& robot,
                              int robotIndex, Vec2 ball, Vec2 targetPt,
                              const BallForecast& ballForecast = BallForecast{},
                              bool flag1 = false);

/// Allocate roles to robots using greedy cost-minimization.
/// @param roles       5 role numbers (output from interpretFormation)
/// @param robots      5 robot poses (our team)
/// @param ball        ball position
/// @param targetPts   role-specific target points
/// @param assignments output: which robot gets which role slot (index→robotNo)
/// @param ballForecast  see computeRolePerformance()
/// @param flag1         see computeRolePerformance()
void allocateRoles(const std::array<int, 5>& roles,
                   const std::array<Pose2D, 5>& robots,
                   Vec2 ball,
                   const std::array<Vec2, 5>& targetPts,
                   std::array<int, 5>& assignments,
                   const BallForecast& ballForecast = BallForecast{},
                   bool flag1 = false);

/// Get the best robot index for a given role.
int selectBestRobot(int role,
                    const std::array<Pose2D, 5>& robots,
                    Vec2 ball, Vec2 targetPt,
                    const BallForecast& ballForecast = BallForecast{},
                    bool flag1 = false);

/// 角色粘性优化 — 原 bestManager() line 18155
/// 在【车→角色】域上钉位: 32/33/27/22 一旦被某车持有, 漂移时把两车角色互换钉回。
/// @param robots      全部 5 个机器人位姿(0..4=车1..5; 钉位只涉车1..4)
/// @param roles       slot→角色号(原 currentForm, 角色计数从这里数)
/// @param assignments slot→robot索引 (会被修改: 互换两 slot 的车)
/// @param numRobots   机器人数 (5)
/// @param inPenalty   保留形参(旧门是 ForbinCount, 函数内部按旧版从 robots 计算)
void stabilizeAssignments(const std::array<Pose2D, 5>& robots,
                          const std::array<int, 5>& roles,
                          std::array<int, 5>& assignments,
                          int numRobots,
                          bool inPenalty);

/// 记录稳定化【之后】每辆车最终角色，供下一帧角色粘性判定(原 oldResult[])。
/// 必须在 stabilizeAssignments 之后调用(而非 allocateRoles 内)。
void recordStabilizedRoles(const std::array<int, 5>& robotRoles,
                           const std::array<int, 5>& roles);

/// 重置帧内状态（在每帧 allocateRoles 调用前调用）
void resetRoleAllocatorFrame();

/// 灌入老版 EndProcessFlag 的按车快照(index=robot 0-4)。charPerformance case1/2
/// 读它锁死当前射手。须在 allocateRoles 之前调用(值取自上一帧 actProcess)。
void setEndProcessFlags(const std::array<int, 5>& flags);

/// 灌入评分层"决策全局": 对方 5 车位置(旧 OpponentRobot[1..5], index 0-4=对方车1-5)
/// + defendmount。case32 评分(后卫)读它们算对手危险度/轨迹交点/防守挤压, 并写
/// secondpt1 供 case33 评分读。须每帧在 allocateRoles 之前调用(旧版 preProcess14 算好)。
void setAllocatorContext(const std::array<Vec2, 5>& opponents, int defendmount);

/// 世界模型战术反应层(自适应开关): 对手逐车速度(0基同 setAllocatorContext)+前瞻 τ 秒。
/// case32 评分的危险判定/拦截线用"τ 秒后预计位置"(与执行层同公式); τ=0 逐位同原版。
void setAllocatorOppVelocity(const std::array<Vec2, 5>& vel, double tau);

/// 开球手失联降级(保险): on 且主开球手(1/2号车)失联时, 钉位役(39-46/64/65)改由
/// 在场车按离球距离竞争。detected[i]=车 i+1 本帧是否被识别。off(默认)=逐位原版。
void setAllocatorKickerFallback(bool on, const std::array<bool, 5>& detected);

/// 诊断: 本帧稳定化前 raw 分配(robot r 0-4 的角色号, 同旧 oldResult[car] 语义)
int dbgPrevRoleOfRobot(int r);

/// 复位分配层全部跨帧全局(engine.reset 调)
void resetAllocatorState();

} // namespace fira::strategy

