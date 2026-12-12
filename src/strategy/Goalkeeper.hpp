#pragma once
/// @file Goalkeeper.hpp
/// @brief 守门员策略 — 移植 DecisionMakingx.cpp 守门员函数
/// @date 2026-07-06 / 2026-07-07 复核
///
/// 2026-07-07 复核结论：runGoalkeeper()（原 GoalieAction()，实际接入
/// RoleExecutor case 1、真正会被调用的那个）逐行核对并重写成忠实移植。
/// 其余 6 个变体逐一查证调用点后确认**全部是零调用点的死代码**——老版本
/// 里都只有函数定义，整个源码没有任何地方调用它们，不存在"忠实移植"的
/// 意义，以下全部保留原来的简化版占位不变。
///
///   GoalieAction()  line 24226-24764 (539行) — 主守门员 AI          ✅ 已忠实移植 → runGoalkeeper()
///   GoalieAction1() line 1755  — 变体1: 点球防守                     ⚪ 死代码（零调用点）
///   GoalieAction2() line 25271 — 变体2: 扩展                         ⚪ 死代码（零调用点）
///   GoaliePtc()     line 24771 — PTC 轨迹拦截                        ⚪ 死代码（零调用点）
///   GoaliePtc1()    line 25016 — PTC 变体1                           ⚪ 死代码（零调用点）
///   GoaliePtc2()    line 25144 — PTC 变体2                           ⚪ 死代码（零调用点）
///   GoalKeeperx()   line 24206 — 守门员扩展                          ⚪ 死代码（零调用点）

#include "core/Types.hpp"

namespace fira::strategy {

/// 主守门员 AI — 原 GoalieAction() line 24226-24764，逐行核对移植。
///
/// 老版本依赖三类新版没有直接对应物的外部状态，用带默认值的参数表示：
/// @param ballForecast   球拟合轨迹（BallTracker::forecast()）—— 用于
///        "球是否正朝球门运动"的预判站位（原 ballCharacter.Formu/velocity）
/// @param ballApproaching 球是否连续几帧朝球门方向运动
///        （BallTracker::approachingLeftWall()，原 flag_1 同款逻辑）
/// @param config         比赛配置，用于点球倒计时判断（原 dmDEG）
/// @param penaltyTimer   点球倒计时帧数（原全局 timer），默认 0（不在点球
///        倒计时窗口内，是最常见的情况）
/// @param defendCount    我方后场禁区内的机器人数量（原全局 defendmount，
///        由其他决策函数逐帧统计，新版目前没有对应统计，默认 0）
///
/// @note decisiondata[12][0..3] 是老版本从 DecisionData.ini/decisiondata.dat
///       运行时加载的可调参数，新架构没有加载机制，取自调用点旁边注释里
///       写的数值（如 `decisiondata[12][2];//60.0;`）作为近似值，具体见
///       Goalkeeper.cpp 里的 kGoalieHomeX/kGoalieSpeed 等常量注释。
void runGoalkeeper(const Pose2D& robot, Vec2 ball, WheelVelocity& out,
                   const BallForecast& ballForecast = BallForecast{},
                   bool ballApproaching = false,
                   const GameConfig& config = GameConfig{},
                   int penaltyTimer = 0, int defendCount = 0);

} // namespace fira::strategy
