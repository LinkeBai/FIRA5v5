#pragma once
/// @file MotionControl.hpp
/// @brief 运动控制模块 — 差速驱动机器人的所有运动原语
/// @date 2026-07-06
///
/// 移植自原 DecisionMakingx.cpp 第 26–1630 行的运动函数。
/// 包含 PD 角度控制、PD 位置控制、圆弧运动、避障运动等共计 20 个函数。
///
/// 机器人运动学模型：差速驱动 (differential drive)
///   - 轮距 (wheelBase) = 7.5 cm（半轮距 3.75 cm × 2）
///   - 左轮正转 = 前进，右轮正转 = 前进
///   - 原地旋转：左轮 = -speed, 右轮 = +speed

#include "core/Types.hpp"
#include "core/Geometry.hpp"

namespace fira::strategy {

// ═══════════════════════════════════════════════════════════════
//  运动参数结构体
// ═══════════════════════════════════════════════════════════════

/// PD 控制器全局参数
/// 原 DecisionMakingx.h 中的 AngleParameter 和 MoveParameter
struct MotionParams {
    // ── 角度 PD 控制参数 ──
    double kpAngle       = 2.5;    // 角度比例增益 (Kp)
    double kdAngle       = 0.1;    // 角度微分增益 (Kd)
    double angleError    = 5.0;    // 可分辨的最小角度（度）
    double maxAngleSpeed = 120.0;  // 最大旋转速度
    double maxAngle      = 30.0;   // 用全速旋转的最大角度差（度）
    double minRotSpeed   = 40.0;   // 最小转速（克服原地旋转静摩擦，死区外保底）

    // ── 位置 PD 控制参数 ──
    double kpPosition    = 1.8;    // 位置比例增益 (Kp)
    double kdPosition    = 0.05;   // 位置微分增益 (Kd)
    double maxSpeed      = 60.0;   // 最大平移速度 (cm/s)
    double endSpeed      = 10.0;   // 到达终点时的速度

    // ── 几何参数 ──
    double wheelBase     = 7.5;    // 半轮距 (cm)，原代码中 3.75*2=7.5
};

void setMotionParams(const MotionParams& p);
const MotionParams& motionParams();

// ── 忠实镜像老版 m_MoveParameter / m_AngleParameter（原 Defines.h 结构体）──
// 架构原则3「参数集中」：忠实移植的运动函数从这里取【共享】PD 参数，不内联魔数。
// 值取自旧版 DecisionMakingx.cpp 构造初始化 line 4554-4568（与老版一字不差）。
// 注：函数【专用】的一次性常量（如 champion 的速度分段 170/0.16、弧线 sp=45）
// 老版本身就是内联字面量、不在这两个结构里，按原则5「照搬即照搬」保持内联。
struct MoveParams {   // 原 MoveParameter
    double max_distance  = 40.0;   // 常规减速斜坡起点
    double max_distanceG = 25.0;   // 守门员版减速斜坡起点
    double V_MAX         = 70.0;
    double V_max         = 70.0;
    double kp4pospd      = 12.0;   // 常规位置 PD 比例增益
    double kd4pospd      = 2.0;    // (微分项旧版恒 *0，实际未用)
    double kp4pospdG     = 18.5;   // 守门员版比例增益
    double kd4pospdG     = 0.0;
};
struct AngleParams {  // 原 AngleParameter
    double Kp            = 18.0;
    double Kd            = 2.0;
    double AngleError    = 5.0 * PI / 180.0;   // 可分辨最小角 5°
    double MaxAngleSpeed = 40.0;               // 旧版 80.0/2
    double MaxAngle      = 75.0 * PI / 180.0;  // 全速旋转最大角 75°
};
const MoveParams&  moveParams();
const AngleParams& angleParams();

// ═══════════════════════════════════════════════════════════════
//  辅助函数
// ═══════════════════════════════════════════════════════════════

/// 将值钳制在 [min, max] 范围内（三参数版本）
inline double clamp(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/// 将值钳制在 [-limit, +limit] 范围内（两参数版本）
inline double clamp(double v, double limit) {
    return clamp(v, -limit, limit);
}

// ═══════════════════════════════════════════════════════════════
//  一、旋转运动原语 (Rotation Primitives)
// ═══════════════════════════════════════════════════════════════

/// 1.1 原地旋转
/// speed>0 逆时针, speed<0 顺时针
void turn(double speed, WheelVelocity& out);

/// 1.2 PD 角度控制器 — 旋转到目标角度
/// @param clockwise  1=顺时针, -1=逆时针, 0=最短路径
/// @param fixWrapDeadzone 默认false=逐位老版(Golden Master 覆盖, 不可默认改动):
///   死区判定用 normalizeAngle2PI 未卷绕的 Difference, 车转过头一点(负向小误差)
///   会被卷成接近2π, 判不出"已到位"→ 再修正→ 再转过头, 永不收敛(2026-07-19
///   归位角度震荡实锤)。true=判定改用最短路径角距离, 逻辑等价"真的够近就停"。
///   只应由不受 frame_diff 保护的新调用点(如归位)显式传 true。
void turnToAnglePD(const Pose2D& robot, double targetAngle,
                   int clockwise, WheelVelocity& out, bool fixWrapDeadzone = false);

/// 1.3 无方向限制的角度 PD 控制（原 s_TurnToAnglePD）
void turnToAnglePD(const Pose2D& robot, double targetAngle,
                   WheelVelocity& out, bool fixWrapDeadzone = false);

/// 1.4 PD 旋转到面向目标点
void turnToPointPD(const Pose2D& robot, Vec2 target,
                   int clockwise, WheelVelocity& out);


// ═══════════════════════════════════════════════════════════════
//  二、平移运动原语 (Translation Primitives)
// ═══════════════════════════════════════════════════════════════

/// 2.1 沿固定角度移动（带航向校正）
/// @param angle  目标航向角 (rad)
/// @param speed  前进速度
void moveOnAngle(const Pose2D& robot, double angle,
                 double speed, WheelVelocity& out);

/// 2.2 简单移向目标点（无减速曲线，原 Move2Pt 无速度参数版）
void moveToPoint(const Pose2D& robot, Vec2 target,
                 WheelVelocity& out);

/// 2.3 移向目标点（指定速度，原 Move2Pt 带速度版）
void moveToPoint(const Pose2D& robot, Vec2 target,
                 double speed, WheelVelocity& out);

/// 2.4 基础 PD 位置控制 — 距离越近速度越慢
/// @param cruiseSpeed  巡航速度
/// @param endSpeed     到达时的速度
void toPositionPD(const Pose2D& robot, Vec2 target,
                  double cruiseSpeed, double endSpeed,
                  WheelVelocity& out);

/// 2.5 Champion 版 — 分级速度：远快近慢，防打滑
/// 原 ToPositionPDchampion (line 596)
void toPositionPDChampion(const Pose2D& robot, Vec2 target,
                          double robotSpeed, double endSpeed,
                          WheelVelocity& out);

/// 2.6 Champion New 版 — 改进的分级速度 + 加速度限制
/// 原 ToPositionPDchampionnew (line 34214)
void toPositionPDChampionNew(const Pose2D& robot, Vec2 target,
                             double endSpeed, WheelVelocity& out);

/// 2.7 速度限制版 — 与 toPositionPD 相同但限制最大速度
/// 原 ToPositionPDlimit (line 937)
void toPositionPDLimit(const Pose2D& robot, Vec2 target,
                       double cruiseSpeed, double endSpeed,
                       WheelVelocity& out);

/// 2.8 Goal 版 — 守门员专用，近距离减速
/// 原 ToPositionPDGoal (line 1543)
void toPositionPDGoal(const Pose2D& robot, Vec2 target,
                      double startSpeed, double endSpeed,
                      WheelVelocity& out);


/// 2.10 New 版 — 带球的非直线接近
/// 原 ToPositionNew (line 1114)
void toPositionNew(const Pose2D& robot, Vec2 ball,
                   Vec2 directionPt, double sameSpeed,
                   int ifEndProcess, WheelVelocity& out);

/// 2.11 N 版 — 导航到目标点（带障碍物绕行）
/// 原 ToPositionN (line 1288)
void toPositionN(const Pose2D& robot, Vec2 directionPt,
                 double sameSpeed, WheelVelocity& out);

/// 2.12 NPTC 版 — 导航到目标点 PTC 变体
/// 原 ToPositionNPTC (line 1415)
void toPositionNPTC(const Pose2D& robot, Vec2 directionPt,
                    double sameSpeed, WheelVelocity& out);

/// 2.13 M 版 — N 版的镜像变体
/// 原 ToPositionM (line 30663)
void toPositionM(const Pose2D& robot, Vec2 directionPt,
                 double sameSpeed, WheelVelocity& out);


// ═══════════════════════════════════════════════════════════════
//  三、圆弧运动原语 (Arc / Circle Motion)
// ═══════════════════════════════════════════════════════════════

/// 3.1 沿圆弧运动 — 根据半径和速度计算左右轮速
/// @param radius  转弯半径 (cm)，正=右转，负=左转，0=原地转
/// @param speed   线速度
void driveCircle(double radius, double speed, WheelVelocity& out);


/// 3.4 圆弧经过目标点（完整版，原 CirclePassTarget line 126）
/// 根据机器人当前位置和目标点计算最佳圆弧半径
void driveCirclePassTarget(const Pose2D& robot, Vec2 target,
                           double sameSpeed, int clockwise,
                           WheelVelocity& out);

// ═══════════════════════════════════════════════════════════════
//  四、曲线射门接近运动 (Curve Shoot Approach)
// ═══════════════════════════════════════════════════════════════

/// 4.1 CS 版接近 — 曲线射门的接近阶段
/// 原 CS_ToPositionNew (line 25592)
/// @param oppGoalie 对方守门员位置(世界系)，向下传给 csCurveShootFball→newEndProcess；
///        默认 {0,0}=未识别，与旧版全局 OpponentGoalKeeper 缺省行为一致。
void csApproach(const Pose2D& robot, Vec2 ball,
                Vec2 directionPt, double sameSpeed,
                int ifEndProcess, WheelVelocity& out,
                Vec2 oppGoalie = {0.0, 0.0},
                const BallForecast& bf = BallForecast{});

/// 4.2 CS 版接近变体 1
/// 原 CS_ToPositionNew1 (line 30058)
void csApproach1(const Pose2D& robot, Vec2 ball,
                 Vec2 directionPt, double sameSpeed,
                 int ifEndProcess, WheelVelocity& out);


/// 4.4 CS 版接近 fyp 变体
/// 原 CS_ToPositionNewfyp (line 26358)
void csApproachFyp(const Pose2D& robot, Vec2 ball,
                   Vec2 directionPt, int ifEndProcess,
                   WheelVelocity& out, Vec2 oppGoalie = {0.0, 0.0},
                   const BallForecast& bf = BallForecast{},
                   const std::array<Vec2, 7>& ballHist = {});   // 球史(engine ballHist_, [0]=最新; 全零=冷启动)

/// 4.2b CS 版对齐接近 — 原 CS_ToPositiontoAngle (line 30824)
/// @param ball 老版函数体内用的全局 ball，提为入参
int csToPositionToAngle(const Pose2D& robot, Vec2 target, Vec2 directionPt,
                        double sameSpeed, Vec2 ball, WheelVelocity& out);

/// 4.2c CS 版 68 接近 — 原 CS_ToPosition68 (line 34600)
int csToPosition68(const Pose2D& robot, Vec2 ball, Vec2 directionPt,
                   double sameSpeed, int ifEndProcess, WheelVelocity& out);


/// 4.7 射门专用位置控制
/// 原 ToPositionForShoot (line 28634)
void toPositionForShoot(const Pose2D& robot, Vec2 directionPt,
                        int flag, double sameSpeed,
                        WheelVelocity& out);

// ═══════════════════════════════════════════════════════════════
//  五、动作后朝向修正
// ═══════════════════════════════════════════════════════════════

/// 射门/传球后自动校正机器人朝向——对齐到垂直或水平方向。
/// 移植自 DecisionMakingx.cpp CDecisionMakingx::AdaptAngle() (line 24969)
///
/// 老版本在 20+ 处 charInterpret case 的尾部调用此函数，确保机器人
/// 执行完进攻/防守动作后朝向合理（便于后续移动和视觉识别）。
///
/// @param robot     当前机器人位姿（theta 会被规范化）
/// @param angleFlag 0 = 对齐垂直（Pi/2 或 3Pi/2），非0 = 对齐水平（0 或 Pi）
/// @param out       输出轮速
///
/// @note 使用 turnToAnglePD() 最短路径旋转，等效于原版 NOCLOCK(0) 参数。
void adaptAngle(const Pose2D& robot, int angleFlag, WheelVelocity& out);

} // namespace fira::strategy
