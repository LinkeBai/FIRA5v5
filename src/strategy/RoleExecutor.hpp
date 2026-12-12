#pragma once
/// @file RoleExecutor.hpp
/// @brief 完整角色执行器 — 移植 charInterpret() 全部 48+ 个 case
/// @date 2026-07-06
///
/// 原函数: CDecisionMakingx::charInterpret() line 18473
/// 覆盖 case: 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,
///           20,21,22,23,24,25,26,27,28,29,30,31,32,33,38,39,40,41,
///           42,43,44,46,47,48,50,60,61,62,63,64,65,66,67,68,
///           201,202,203,204,205,206,207,208
///
/// 前后端分离: 本模块为【后端】纯计算逻辑，只接收 Pose2D/Vec2 输入，
///            输出 WheelVelocity，不依赖任何 UI 框架

#include "core/Types.hpp"
#include <array>

namespace fira::strategy {

/// 执行单个角色行为 — 完整移植自 charInterpret() switch 语句
/// @param robotNo   机器人编号 (1-5)
/// @param role      角色编号 (0-208，见上表)
/// @param robot     机器人当前位姿
/// @param ball      球位置 (世界坐标)
/// @param robots    全部 5 个机器人的位姿 (1-indexed, 1-5)
/// @param opponents 对方机器人位置 (1-indexed)
/// @param numOpp    对方机器人数量
/// @param roleTarget 该角色的目标位置
/// @param ballTracker 球追踪器引用
/// @param formation 当前阵型编号
/// @param config    比赛配置
/// @param ballApproaching 球是否连续几帧朝我方球门方向运动
///        （BallTracker::approachingLeftWall()），传给 case 1 的
///        runGoalkeeper() 判断是否启用轨迹预判站位
/// @param output    输出轮速指令
void executeRole(int robotNo, int role,
                 const Pose2D& robot, Vec2 ball,
                 const std::array<Pose2D, 12>& robots,
                 const std::array<Vec2, 12>& opponents, int numOpp,
                 Vec2 roleTarget, int formation,
                 const GameConfig& config,
                 const BallForecast& ballForecast,
                 bool ballApproaching,
                 const std::array<Vec2, 7>& ballHist,  // 球最近7帧位置([0]=当前)，旧版 oldBallPt
                 WheelVelocity& output);

/// 角色日志钩子（架构原则4：可定位到 车/角色/函数）。默认空操作；
/// 调试时注入回调即可看到每辆车每帧执行了哪个角色函数。
void setRoleLogger(void (*fn)(int robotNo, int role, const char* func));

/// 灌入旧版帧全局 defendmount/charrobot（防守框内小车数派生，见
/// DecisionMakingx.cpp:14638-14701）。引擎须在每帧 actProcess 前调用；
/// case32 roleFullback 读它们选目标分支。此前桩化为 0。
void setDefenseCounts(int defendmount, int charrobot, int iWarningFlag2 = 100);
double dbgSecondpt();   ///< 诊断: g_secondpt
double dbgRobotY1();    ///< 诊断: g_robotY1
double dbgRobotY2();    ///< 诊断: g_robotY2
void resetExecutorState();  ///< 复位执行层跨帧全局(engine.reset 调)

/// 世界模型战术反应层(自适应开关): 对手逐车速度(下标1..5同 opponents)+前瞻 τ 秒。
/// 后卫危险判定/拦截线用"τ 秒后预计位置"打提前量; τ=0(开关关)逐位同原版。
void setExecutorOppVelocity(const std::array<Vec2, 6>& vel, double tau);

/// 定位球开球窗口帧计数(旧 taskDecompose timer), 引擎每帧灌入(窗口外 0)。
/// 守点球门将(case 12→runGoalkeeper)按 timer∈(0,25) 走抽签方向预站位。
void setExecutorStartTimer(int timer);
/// 同一开球计时按 25Hz 折算(= 帧数 / 策略节拍倍率), 供开球 39/40 号按原版物理时长执行。
void setExecutorStartTime25(double t25);

/// 原 MidActAndDefend() line 24897 — 中前卫攻防 (case 61)。逐行忠实移植。
/// 桩化：bf.trajectory←ballCharacter.Formu；bf.velocity←球速；ballHist←oldBallPt。
/// 默认参数 → isStop=true/isBack=false/velocity=0(待接入 BallForecast/ballHist)。
void midActAndDefend(const Pose2D& robot, Vec2 ball, WheelVelocity& out,
                     const BallForecast& bf = {},
                     const std::array<Vec2, 7>& ballHist = {});

} // namespace fira::strategy
