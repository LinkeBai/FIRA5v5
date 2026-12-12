#pragma once
/// @file SetPieces.hpp
/// @brief 定位球处理 — 点球/任意球/门球/争球
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp 的 PenaltyOrFreeKick(), FreeBallKick(),
/// RobotReturn2Pt(), LefPenaltyOnly(), LefGoalKick()

#include "core/Types.hpp"
#include <array>

namespace fira::strategy {

/// Execute penalty kick or free kick for the specified robot.
/// @param robot     current robot pose
/// @param ball      ball position
/// @param startMode PenaltyKick or FreeKick
/// @param fieldHalf which side we are on
/// @param output    wheel velocity command
void executePenaltyOrFreeKick(const Pose2D& robot, Vec2 ball,
                              StartMode startMode, FieldHalf fieldHalf,
                              WheelVelocity& output);

/// Return robots to their home positions (reset after goal / "归位" button).
///
/// 移植自老版本 RobotReturn2Pt() (DecisionMakingx.cpp:4018-4416)，按
/// startMode × startState（FreeBall 按球所在象限）查表得到 5 车目标
/// (x,y,theta)，到位前 toPositionPD 接近，到位后 turnToAnglePD 转向。
///
/// @param robots     5 车当前位姿（0-indexed，对应 1-5 号车）
/// @param startMode  开球模式（决定用哪张点位表）
/// @param startState 攻防状态（Attack/Defense，FreeBall 模式下忽略，改用 ball 象限）
/// @param ball       球当前位置（仅 FreeKick/FreeBall 用到，取球门反向站位/象限）
/// @param opponents  对方 5 车位置（0-indexed，世界系）。忠实老版
///        RobotReturn2Pt→AvoidALLRobots 读 OpponentRobot[1..5] 全部当障碍避让，
///        归位途中才会绕开挡在路径上的对手。未检测到的槽位传上一帧/缺省值即可
///        （与老版读陈旧 OpponentRobot[] 同构）。
/// @param outputs    5 车轮速指令输出
/// @param frictionFloor 默认false=逐位老版(frame_diff H1/H2 保护)。true=归位摩擦
///   地板(2026-07-19 真机实锤: 车3目标在身后, toPositionN 转身相输出仅±15量级,
///   仿真无摩擦地板转得动, 真车亚静摩擦原地发抖永不归位): 距目标>10cm 且输出
///   max(|L|,|R|)<20 时, 换成 minRotSpeed 幅度的果断原地转(保持原差动方向),
///   对齐后 toPositionN 自然进入大指令驱动相。
void returnToHomePositions(const std::array<Pose2D, 5>& robots,
                           StartMode startMode, StartState startState,
                           Vec2 ball,
                           const std::array<Vec2, 5>& opponents,
                           std::array<WheelVelocity, 5>& outputs,
                           bool frictionFloor = false,
                           std::array<bool, 5>* arrivedOut = nullptr);

/// Execute free ball / face-off situation.
void executeFreeBall(const Pose2D& robot, Vec2 ball,
                     FieldHalf fieldHalf, WheelVelocity& output);

/// Execute goal kick (defensive).
void executeGoalKick(const Pose2D& robot, Vec2 ball,
                     FieldHalf fieldHalf, WheelVelocity& output);

/// Execute penalty-only (attacking penalty).
void executePenaltyOnly(const Pose2D& robot, Vec2 ball,
                        FieldHalf fieldHalf, WheelVelocity& output);


} // namespace fira::strategy
