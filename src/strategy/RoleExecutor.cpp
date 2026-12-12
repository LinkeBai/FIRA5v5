/// @file RoleExecutor.cpp
/// @brief 完整角色执行 — 移植 DecisionMakingx.cpp charInterpret() 全部 case
/// @date 2026-07-06
///
/// 原函数行号: line 18473-22107 (约 2600 行)
/// 本移植保留所有战术逻辑，统一使用新类型接口

#include "RoleExecutor.hpp"
#include "StrategyCommon.hpp"
#include <algorithm>   // std::clamp(动态防守包)
#include "Tunables.hpp"
#include "MotionControl.hpp"
#include "Shooting.hpp"
#include "Goalkeeper.hpp"
#include "Avoidance.hpp"
#include "PenaltyAreaGuard.hpp"
#include "SetPieces.hpp"
#include "BallPrediction.hpp"
#include "DecisionData.hpp"
#include "core/Geometry.hpp"
#include <cmath>

namespace fira::strategy {

using namespace field;

// ══════════════════════════════════════════════════════════
//  日志钩子（架构原则4）+ 角色独立命名函数（架构原则2）
//  switch 只做一行分发，真正逻辑在各 roleXxx() 里，可定位到 车/角色/函数。
//  逐个 case 从旧版 charInterpret 忠实照搬；旧版叠加的 AvoidXxx 由本文件末尾
//  的全局 avoidAll 统一处理（新架构既定：避障在角色之后统一施加）。
// ══════════════════════════════════════════════════════════
namespace { void (*g_roleLog)(int, int, const char*) = nullptr; }
void setRoleLogger(void (*fn)(int, int, const char*)) { g_roleLog = fn; }
#define ROLE_LOG(car, role, fn) do { if (g_roleLog) g_roleLog((car), (role), (fn)); } while (0)

// ── 跨 case 共享的旧版全局（后卫 case32 写 → 帮助后卫 case33 读）──
// 旧版为 CDecisionMakingx 成员：secondpt(回归点 y)、robotY1(协防车 y)、robotY2(后卫车 y)。
// 忠实用文件级 static 复现「跨车/跨帧共享」语义。初值取旧版成员默认(0/90)。
namespace {
    double g_secondpt = 90.0;   // 旧 secondpt
    double g_robotY1  = 0.0;    // 旧 robotY1（case33 写、case32 读）
    double g_robotY2  = 0.0;    // 旧 robotY2（case32 写、case33 读）
    // 旧版帧全局：防守框内小车数量派生的两个标志（DecisionMakingx.cpp:14638-14701）。
    // defendmount: x<30 && 55<y<125 的车数 →>3=2 / >2=1 / else 0。
    // charrobot : 车1-4(不含守门) 中 10<x<30 && 55<y<125 的车数 →>=2=1 / else 0。
    // case32 roleFullback 读它们选目标分支; 此前桩化为 0 → 车挤在大禁区时分歧。
    int g_defendmount = 0;
    int g_charrobot   = 0;
    int g_iWarningFlag2 = 100;   // 旧 iWarningFlag2(门区挤压回收计数, preProcess14)
    // 世界模型战术反应层(自适应开关): 对手逐车速度(下标1..5同 opponents)+前瞻时长。
    // τ=0(开关关)时前瞻位==当前位, 全部消费点逐位同原版。
    std::array<Vec2, 6> g_oppVel{};
    double g_oppTau = 0.0;
    // 定位球开球窗口帧计数(旧 taskDecompose timer): 守点球门将按 timer∈(0,25)
    // 走抽签方向预站位(Goalkeeper.cpp PK 分支)。窗口外恒 0 = 常规守门。
    int g_startTimer = 0;
    double g_startTime25 = 0.0;   // 开球计时(25Hz 折算), 39/40 号用
}

// 由引擎每帧在 actProcess 前灌入（对照旧版：这两值在 MiroSot_DecisionMaking 入口前算好）。
void setDefenseCounts(int defendmount, int charrobot, int iWarningFlag2) {
    g_defendmount = defendmount;
    g_charrobot   = charrobot;
    g_iWarningFlag2 = iWarningFlag2;
}

// 战术反应层: 引擎每帧灌入对手速度与前瞻时长(自适应关时灌零)。
void setExecutorOppVelocity(const std::array<Vec2, 6>& vel, double tau) {
    g_oppVel = vel;
    g_oppTau = tau;
}

// 定位球开球窗口: 引擎每帧灌入窗口帧计数(窗口外灌 0)。
void setExecutorStartTimer(int timer) { g_startTimer = timer; }
void setExecutorStartTime25(double t25) { g_startTime25 = t25; }

// 诊断读数(对比旧版 secondpt/robotY1/robotY2, 定位跨角色状态偏离)
double dbgSecondpt() { return g_secondpt; }
double dbgRobotY1()  { return g_robotY1; }
double dbgRobotY2()  { return g_robotY2; }

// 复位本文件全部跨帧全局(engine.reset 调; 函数级 static 由 FIRA_RESETTABLE 代数机制复位)
// 上下文注册: 本 TU 全部文件级跨帧全局(StrategyCtx 位拷贝换入换出用)。
// g_roleLog(日志钩子)是配置非状态, 双引擎共享无害, 不注册。
void registerExecutorCtxVars() {
    registerCtxVar(&g_secondpt, sizeof(g_secondpt));
    registerCtxVar(&g_robotY1, sizeof(g_robotY1));
    registerCtxVar(&g_robotY2, sizeof(g_robotY2));
    registerCtxVar(&g_defendmount, sizeof(g_defendmount));
    registerCtxVar(&g_charrobot, sizeof(g_charrobot));
    registerCtxVar(&g_iWarningFlag2, sizeof(g_iWarningFlag2));
    registerCtxVar(&g_oppVel, sizeof(g_oppVel));
    registerCtxVar(&g_oppTau, sizeof(g_oppTau));
    registerCtxVar(&g_startTimer, sizeof(g_startTimer));
    registerCtxVar(&g_startTime25, sizeof(g_startTime25));
}

void resetExecutorState() {
    g_iWarningFlag2 = 100;
    g_secondpt = 90.0;
    g_robotY1  = 0.0;
    g_robotY2  = 0.0;
    g_defendmount = 0;
    g_charrobot   = 0;
    g_oppVel = {};
    g_oppTau = 0.0;
}

// case 17/18/19/25：定点防守 — 忠实照搬旧版 charInterpret(20147-20198, 20524-20537)。
// 站到固定点 pt：远(>distError)则过去 + AvoidBall；到位则 AdaptAngle 对齐。
// 远处主运动分两种(以旧源为准)：case17/18 用 AvoidSelfRobotsM(pt,80)（ToPositionN 被注释）；
// case19/25 用 ToPositionN(pt,80)。adaptFlag：1=水平对齐，0=垂直对齐。
// OutOfForbbidenZone(禁区退出微调)暂略(定点均在禁区外)。
static void roleFixedPointGuard(int car, int role, const Pose2D& robot, Vec2 ball,
                                const std::array<Pose2D, 12>& robots,
                                Vec2 pt, int adaptFlag, bool useSelfRobotsM,
                                WheelVelocity& out) {
    ROLE_LOG(car, role, "roleFixedPointGuard");
    const double distError = 2.0;                 // 旧 m_...distError=2.0
    if (robot.position().distTo(pt) > distError) {
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        if (useSelfRobotsM)
            avoidSelfRobotsM(robot, tm, car - 1, pt, 80.0, out);  // 旧 17/18: AvoidSelfRobotsM(pt,80)
        else
            toPositionN(robot, pt, 80.0, out);                    // 旧 19/25: ToPositionN(pt,80)
        avoidBall(robot, ball, pt, out);                          // 旧 17/18/19/25: AvoidBall(ball,pt)
    } else
        adaptAngle(robot, adaptFlag, out);        // 旧 AdaptAngle(rbV,flag)
}

// case 38：中间跟球 — 忠实照搬旧版 charInterpret(21229-21245)。
// 目标 (ball.x-70, 90)，只设下限 50(无上限)；远则 ToPositionN(80)，到位则 TurnToAnglePD(0)。
static void roleMidChase(int car, int role, const Pose2D& robot, Vec2 ball,
                         const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleMidChase");
    const double distError = 2.0;
    Vec2 pt = {ball.x - 70.0, 90.0};
    if (pt.x < 50.0) pt.x = 50.0;                 // 旧：仅下限，无上限
    if (robot.position().distTo(pt) > distError) {
        toPositionN(robot, pt, 80.0, out);        // 旧 ToPositionN(pt,80)
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        avoidSelfRobots(robot, tm, car - 1, pt, 70.0, out);   // 旧 21239: AvoidSelfRobots(pt,70)
    } else
        turnToAnglePD(robot, 0.0, 0, out);        // 旧 TurnToAnglePD(0,NOCLOCK)
}

// case 28/29：大禁区角上定点等球 — 忠实照搬旧版 charInterpret(20652-20679)。
// 远则 ToPositionPD(pt,speed,0)；到位则 TurnToAnglePD(turnAngle)。之后【无条件】AvoidBall(ball,pt)。
static void roleCornerWait(int car, int role, const Pose2D& robot, Vec2 ball,
                           Vec2 pt, double turnAngle, double speed, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleCornerWait");
    const double distError = 2.0;
    if (robot.position().distTo(pt) > distError)
        toPositionPD(robot, pt, speed, 0.0, out);   // 旧 ToPositionPD(pt,speed,0)
    else
        turnToAnglePD(robot, turnAngle, 0, out);    // 旧 TurnToAnglePD(turnAngle,NOCLOCK)
    avoidBall(robot, ball, pt, out);                // 旧 20663/20677: AvoidBall(ball,pt) — 无条件
}

// case 47：大禁区上跟球 x=40 — 忠实照搬旧版 charInterpret(21369-21434)。
// 三分支：① 球穿越大禁区边缘(35≤x<46)→ ToPositionNew 拦截到 (50,140/120/40/60)；
// ② 贴身(x>38 且 dist<8)→ 原地甩开 ±25；③ 否则保位 x=40 随 ball.y，到位后按球位转向。
static void roleBigAreaTrackUp(int car, int role, const Pose2D& robot, Vec2 ball,
                               const BallForecast& bf, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigAreaTrackUp");
    const double distError = 2.0;
    if (ball.x < 46 && ball.x >= 35) {
        Vec2 temp;
        if (ball.y > robot.y) { temp = {50, 140}; if (ball.y < 90) temp = {50, 120}; }
        else                  { temp = {50,  40}; if (ball.y > 90) temp = {50,  60}; }
        toPositionNew(robot, ball, temp, 65.0, 2, out);      // 旧 ToPositionNew(ball,temp,65,2)
    } else if (ball.x > 38 && robot.position().distTo(ball) < 8) {
        if (ball.y > 90) { out.left = -25; out.right =  25; }
        else             { out.left =  25; out.right = -25; }
    } else {
        Vec2 pt = {40, ball.y};
        if (pt.y > 120) pt.y = 135;
        if (pt.y < 60)  pt.y = 45;
        if (robot.position().distTo(pt) > distError)
            toPositionPD(robot, pt, 60.0, bf.velocity, out); // 旧 ToPositionPD(pt,60,ballCharacter.velocity)
        else if (ball.y < 120 && ball.y > 60)
            turnToAnglePD(robot, PI / 2, 0, out);
        else
            turnToAnglePD(robot, -PI, 0, out);
    }
}

// case 48：大禁区上跟球 x=55 — 忠实照搬旧版 charInterpret(21436-21492)。
// 与 47 同构，阈值/拦截点/速度不同：拦截窗 49<x<60、temp x=60(仅 2 分点)、速度 60；保位 x=55。
static void roleBigAreaTrackLow(int car, int role, const Pose2D& robot, Vec2 ball,
                                const BallForecast& bf, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigAreaTrackLow");
    const double distError = 2.0;
    if (ball.x < 60 && ball.x > 49) {
        Vec2 temp = (ball.y > robot.y) ? Vec2{60, 140} : Vec2{60, 40};
        toPositionNew(robot, ball, temp, 60.0, 2, out);      // 旧 ToPositionNew(ball,temp,60,2)
    } else if (ball.x > 38 && robot.position().distTo(ball) < 8) {
        if (ball.y > 90) { out.left = -25; out.right =  25; }
        else             { out.left =  25; out.right = -25; }
    } else {
        Vec2 pt = {55, ball.y};
        if (ball.y > 135) pt.y = 135;
        if (ball.y < 45)  pt.y = 45;
        if (robot.position().distTo(pt) > distError)
            toPositionPD(robot, pt, 60.0, bf.velocity, out);
        else if (ball.y < 120 && ball.y > 60)
            turnToAnglePD(robot, PI / 2, 0, out);
        else
            turnToAnglePD(robot, -PI, 0, out);
    }
}

// case 50：对方门前定位 — 忠实照搬旧版 charInterpret(21494-21536)。
// 定位 (200,90)，球贴对方门角(x>197)时挪到 (197,70/110)；到位按球位转向；
// 末尾贴身(x>190 且 dist<10)甩开 ±50，无条件覆盖前面输出。
static void roleOppGoalStation(int car, int role, const Pose2D& robot, Vec2 ball,
                               const BallForecast& bf, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleOppGoalStation");
    const double distError = 2.0;
    Vec2 pt = {200, 90};
    if (ball.x > 197 && ball.y < 80)  pt = {197, 70};
    if (ball.x > 197 && ball.y > 100) pt = {197, 110};
    if (robot.position().distTo(pt) > distError)
        toPositionPD(robot, pt, 80.0, bf.velocity, out);   // 旧 ToPositionPD(pt,80,ballCharacter.velocity)
    else if (ball.y < 120 && ball.y > 60)
        turnToAnglePD(robot, PI / 2, 0, out);
    else
        turnToAnglePD(robot, -PI, 0, out);
    if (ball.x > 190 && robot.position().distTo(ball) < 10) {   // 贴身甩开，覆盖上面
        if (ball.y > robot.y) { out.left =  50; out.right = -50; }
        else                  { out.left = -50; out.right =  50; }
    }
}

// case 62/63：上/下协助 — 忠实照搬旧版 charInterpret(21592-21646)。
// pt=(ball.x-35, ball.y±35)（NUMBERLAX=NUMBERLAY=35，Defines.h:76-77）；pt.x 仅下限 45；
// 远则 ToPositionN(80)，到位则 AdaptAngle(1)。旧版叠加的 AvoidSelfRobotsM/AvoidBall 全局处理。
static void roleFlankAssist(int car, int role, const Pose2D& robot, Vec2 ball,
                            double yOff, double avoidSpeed,
                            const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleFlankAssist");
    const double distError = 2.0;
    Vec2 pt = {ball.x - 35.0, ball.y + yOff};
    if (pt.x < 45.0) pt.x = 45.0;                 // 旧：仅下限，无上限
    if (robot.position().distTo(pt) > distError) {
        toPositionN(robot, pt, 80.0, out);        // 旧 ToPositionN(pt,80)
        // 旧 21607-21610 的 AvoidALLRobots/AvoidSelfRobots 块被注释掉，活代码是 AvoidSelfRobotsM+AvoidBall
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        avoidSelfRobotsM(robot, tm, car - 1, pt, avoidSpeed, out);  // 旧 21611(62,60)/21639(63,70)
        avoidBall(robot, ball, pt, out);                           // 旧 21613/21640: AvoidBall(ball,pt)
    } else
        adaptAngle(robot, 1, out);                // 旧 AdaptAngle(rbV,1)
}

// case 9：小禁区上垂直挡球 — 忠实照搬旧版 charInterpret(19565-19606)。
// 球近(dist<8 且 ball.x<robot.x+3)→ 旋转 30/-30；否则站 x≈随球+守门员y修正、y=120；
// AvoidSelfBump 由全局 avoidAll 近似处理。cs_y=守门员(car5) y。
static void roleSmallAreaVertUp(int car, int role, const Pose2D& robot, Vec2 ball,
                                const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleSmallAreaVertUp");
    const double distError = 2.0;
    if (robot.position().distTo(ball) < 8 && ball.x < robot.x + 3) {
        out.left = 30; out.right = -30; return;
    }
    Vec2 pt;
    if (robot.x < 16 && robot.y > 64 && robot.y < 116) {
        pt = {20, 120};                               // 已深入门内固定点
    } else {
        double cs_y = robots[5].y;                    // 守门员 y (Robot[ROBOTAMOUNT])
        if (cs_y > 125) cs_y = 125;
        if (cs_y < 110) cs_y = 110;
        pt.y = 120;
        pt.x = ball.x * 30 / std::fabs(ball.y - 90);
        if (pt.x < 9) pt.x = 9;
        pt.x = pt.x + (cs_y - 110);
        if (pt.x > 15) pt.x = 15;
    }
    if (robot.position().distTo(pt) > distError)
        toPositionNPTC(robot, pt, 80.0, out);
    else
        adaptAngle(robot, 1, out);
    std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
    avoidSelfBump(robot, tm, car - 1, 0, out);   // 旧 19603: AvoidSelfBump(pt,0)
}

// case 10：小禁区下垂直挡球 — 忠实照搬旧版 charInterpret(19607-19648)。10 与 9 镜像。
static void roleSmallAreaVertDn(int car, int role, const Pose2D& robot, Vec2 ball,
                                const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleSmallAreaVertDn");
    const double distError = 2.0;
    if (robot.position().distTo(ball) < 8 && ball.x < robot.x + 3) {
        out.left = -30; out.right = 30; return;
    }
    Vec2 pt;
    if (robot.x < 16 && robot.y > 64 && robot.y < 116) {
        pt = {20, 60};
    } else {
        double cs_y = robots[5].y;
        if (cs_y > 70) cs_y = 70;
        if (cs_y < 55) cs_y = 55;
        pt.y = 60;
        pt.x = ball.x * 30 / std::fabs(90 - ball.y);
        pt.x = ball.x;                                // 旧版此处覆盖上一行(死代码)，照搬
        if (pt.x < 9) pt.x = 9;
        pt.x = pt.x + (70 - cs_y);
        if (pt.x > 15) pt.x = 15;
    }
    if (robot.position().distTo(pt) > distError)
        toPositionNPTC(robot, pt, 80.0, out);
    else
        adaptAngle(robot, 1, out);
    std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
    avoidSelfBump(robot, tm, car - 1, 0, out);   // 旧 19645: AvoidSelfBump(pt,0)
}

// case 7：小禁区上半跟球 — 忠实照搬旧版 charInterpret(19472-19517)。
// 4 分支：① 球在小禁区右缘(21<x≤26)且高于车→ ToPositionNew 拦到(20,140)；
// ② 略左(16<x≤21)同条件→ ToPositionPD(pt,80,2)；③ 贴身(x>16,dist<7.2,ball低)→甩开;
// ④ 否则保位 x=20、y 由投影公式(近球直接 ball.y)算并钳到[72,120]，ToPositionPDGoal/AdaptAngle。
static void roleSmallAreaTrackUp(int car, int role, const Pose2D& robot, Vec2 ball, WheelVelocity& out) {
    using namespace decision_data;
    ROLE_LOG(car, role, "roleSmallAreaTrackUp");
    const double distError = 2.0;
    if (ball.x > XIAOJINGQU && ball.x <= XIAOJINGQU + 5.0 && ball.y < 130 && ball.y > robot.y + 3) {
        toPositionNew(robot, ball, {smallAreaUp::stationX, 140}, 80.0, 2, out);
    } else if (ball.x > XIAOJINGQU - 5.0 && ball.x <= XIAOJINGQU && ball.y < 130 && ball.y > robot.y + 3) {
        toPositionPD(robot, {smallAreaUp::stationX, 140}, 80.0, 2.0, out);
    } else if (ball.x > XIAOJINGQU - 5.0 && robot.position().distTo(ball) < grab::touchDist && ball.y < robot.y) {
        out.left = -25; out.right = 25;
    } else {
        Vec2 pt = {smallAreaUp::stationX, ball.y};
        if (ball.x < XIAOJINGQU + 7.0) pt.y = ball.y;
        else pt.y = pt.x * (ball.y - 90) / ball.x + 90 + smallAreaUp::yOffset;
        if (ball.x < XIAOJINGQU - 5.0 && ball.y <= 115 && ball.y > 65) pt.y = ball.y + 4 + 0.5;
        if (pt.y > smallAreaUp::yUpper) pt.y = smallAreaUp::yUpper;
        if (pt.y < smallAreaUp::yLower) pt.y = smallAreaUp::yLower;
        if (robot.position().distTo(pt) > distError)
            toPositionPDGoal(robot, pt, 60.0, 0.0, out);
        else
            adaptAngle(robot, 0, out);
    }
}

// case 8：小禁区下半跟球 — 忠实照搬旧版 charInterpret(19518-19564)。8 与 7 镜像。
static void roleSmallAreaTrackDn(int car, int role, const Pose2D& robot, Vec2 ball, WheelVelocity& out) {
    using namespace decision_data;
    ROLE_LOG(car, role, "roleSmallAreaTrackDn");
    const double distError = 2.0;
    if (ball.x > XIAOJINGQU && ball.x <= XIAOJINGQU + 5.0 && ball.y > 50 && ball.y < robot.y + 3) {
        toPositionNew(robot, ball, {smallAreaDn::stationX, 40}, 80.0, 2, out);
    } else if (ball.x > XIAOJINGQU - 5.0 && ball.x <= XIAOJINGQU && ball.y > 50 && ball.y < robot.y + 3) {
        toPositionPD(robot, {smallAreaDn::stationX, 40}, 80.0, 2.0, out);
    } else if (ball.x > XIAOJINGQU - 5.0 && robot.position().distTo(ball) < grab::touchDist && ball.y > robot.y) {
        out.left = 25; out.right = -25;
    } else {
        Vec2 pt = {smallAreaDn::stationX, ball.y};
        if (ball.x < XIAOJINGQU + 7.0) pt.y = ball.y;
        else pt.y = pt.x * (ball.y - 90) / ball.x + 90 - smallAreaUp::yOffset;   // 旧版用 d[7][3]
        if (ball.x < XIAOJINGQU && ball.y <= 115 && ball.y > 65) pt.y = ball.y - 4 - 0.5;
        if (pt.y > smallAreaDn::yUpper) pt.y = smallAreaDn::yUpper;
        if (pt.y < smallAreaDn::yLower) pt.y = smallAreaDn::yLower;
        if (robot.position().distTo(pt) > distError)
            toPositionPDGoal(robot, pt, 60.0, 0.0, out);
        else
            adaptAngle(robot, 0, out);
    }
}

// case 20/21：小禁区垂直防守 — 忠实照搬旧版 charInterpret(20199-20279)。
// 球近(dist<7.2 且 ball.x<robot.x+3)→旋转±30；否则站位 x=ball.x*30/|ball.y-90|(钳[xMin,20])、
// y=120/60；远则移动(20用ToPositionPD，21用ToPositionN)，到位则按 pt.x<18 选对齐方式。
static void roleSmallVertGuard(int car, int role, const Pose2D& robot, Vec2 ball,
                               double yTarget, double xMin, int spinSign, bool useN,
                               const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    using namespace decision_data;
    ROLE_LOG(car, role, "roleSmallVertGuard");
    const double distError = 2.0;
    if (robot.position().distTo(ball) < grab::touchDist && ball.x < robot.x + 3) {
        out.left = 30.0 * spinSign; out.right = -30.0 * spinSign; return;
    }
    Vec2 pt;
    if (robot.x < 15 && robot.y > 65 && robot.y < 115) {
        pt = {20, yTarget};                           // 已深入门内固定点
    } else {
        pt.y = yTarget;
        // 旧: pt.x=(ball.x-wallleft)*fabs((pt.y-90)/(ball.y-90))。此前误把 |pt.y-90| 当 30，
        // 但 decisiondata[21][1]=59(|.|=31)、[20][1]=122(|.|=32)，须用真实 yTarget。
        pt.x = (ball.x - wallleft) * std::fabs((yTarget - 90.0) / (ball.y - 90.0));
        if (pt.x < 5) pt.x = xMin;
        if (pt.x > 20) pt.x = 20;
    }
    if (robot.position().distTo(pt) > distError) {
        if (useN) toPositionN(robot, pt, 80.0, out);            // 旧 case21 ToPositionN
        else      toPositionPD(robot, pt, 80.0, 0.0, out);      // 旧 case20 ToPositionPD(pt,80,0)
    } else {
        adaptAngle(robot, pt.x < 18 ? 1 : 0, out);              // 旧 AdaptAngle(1/0)
    }
    std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
    avoidSelfBump(robot, tm, car - 1, 0, out);                 // 旧 20235/20276: AvoidSelfBump(pt,0)
}

// case 5/6：大禁区上/下垂直防守 — 忠实照搬旧版 charInterpret(19379-19471)。
// 用球轨迹(BallForecast.trajectory)与 y=135/45 线求交点定站位 x(交点在(5,40)内则用之，
// 否则 x=ball.x*45/|ball.y-90| 钳[5,40])；ball 在中线侧时 x=20；远则 ToPositionN 过去
// (深入门内先挪到(35,±)),到位 AdaptAngle(1);末尾贴身甩球 ±30。
static void roleBigVertGuardUp(int car, int role, const Pose2D& robot, Vec2 ball,
                               const BallForecast& bf,
                               const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigVertGuardUp");
    const double distError = 2.0;
    Vec2 pt{0, 135};
    LineEquation formu{0, 1, -135};                 // y=135
    Vec2 goal;
    if (geo::lineLineIntersection(bf.trajectory, formu, goal) && goal.x < 40 && goal.x > 5)
        pt.x = goal.x;
    else {
        pt.x = ball.x * 45 / std::fabs(ball.y - 90);
        if (pt.x > 40) pt.x = 40;
        if (pt.x < 5)  pt.x = 5;
    }
    if (ball.y < 135) pt.x = 20;
    if (robot.position().distTo(pt) > distError) {
        if (robot.x < 35 && robot.y < 130) pt = {35, 140};
        toPositionN(robot, pt, 80.0, out);          // 旧 ToPositionN(pt,80)
    } else
        adaptAngle(robot, 1, out);
    { std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
      avoidSelfBump(robot, tm, car - 1, 0, out); }  // 旧 19415: AvoidSelfBump(pt,0)
    if (ball.x < robot.x + 2 && robot.position().distTo(ball) < 8) {   // 甩球
        out.left = 30; out.right = -30;
    }
}

static void roleBigVertGuardDn(int car, int role, const Pose2D& robot, Vec2 ball,
                               const BallForecast& bf,
                               const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigVertGuardDn");
    const double distError = 2.0;
    Vec2 pt{0, 45};
    LineEquation formu{0, 1, -45};                  // y=45
    Vec2 goal;
    if (geo::lineLineIntersection(bf.trajectory, formu, goal) && goal.x < 40 && goal.x > 5)
        pt.x = goal.x;
    else {
        pt.x = ball.x * 45 / std::fabs(90 - ball.y);
        if (pt.x > 40) pt.x = 40;
        if (pt.x < 5)  pt.x = 5;
    }
    if (ball.y > 45) pt.x = 20;
    if (robot.position().distTo(pt) > distError) {
        if (robot.x < 35 && robot.y > 50) pt = {35, 40};
        toPositionN(robot, pt, 70.0, out);          // 旧 ToPositionN(pt,70)
    } else
        adaptAngle(robot, 1, out);
    { std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
      avoidSelfBump(robot, tm, car - 1, 0, out); }  // 旧 19461: AvoidSelfBump(pt,0)
    if (ball.x < robot.x + 2 && robot.position().distTo(ball) < 8) {   // 甩球
        out.left = -30; out.right = 30;
    }
}

// case 4：专职后卫 — 忠实照搬旧版 charInterpret(19267-19378)。
// 贴身(dist<8, ball.x∈(15,30))→甩开±25；否则算防守点 target(x=20；y 由球轨迹∩x=23 或
// 投影公式)钳[60,120]，远则 ToPositionPDGoal(60,0)/到位按朝向转向；球在侧需上顶时 ToPositionNew；
// 末尾做横向对齐修正。flag_1 = ballApproaching。
// 【桩化】defendmount(target.y+3 微调)无该跨帧计数→按 !=0 跳过；iWarningFlag2 回收分支
//         (调 position() 占位)→跳过。二者均为小行为缺口，待补跨帧状态。
static void roleDedicatedDefense(int car, int role, const Pose2D& robot, Vec2 ball,
                                 const BallForecast& bf, bool ballApproaching, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleDedicatedDefense");
    const double distError = 2.0;
    if (robot.position().distTo(ball) < 8 && ball.x < 30 && ball.x > 15) {
        if (ball.y > robot.y) { out.left =  25; out.right = -25; }
        else                  { out.left = -25; out.right =  25; }
        return;
    }
    Vec2 target{20, 90};
    if (ball.x < 35) {
        target.y = ball.y;
    } else if (ball.x < 60 && ballApproaching) {
        Vec2 goal;
        LineEquation lineGoal{1, 0, 0};                 // x=0（球门线）
        if (geo::lineLineIntersection(bf.trajectory, lineGoal, goal) && goal.y < 115 && goal.y > 65) {
            LineEquation line23{1, 0, -23};             // x=23（后卫线）
            geo::lineLineIntersection(bf.trajectory, line23, goal);
            target.y = goal.y;                          // 旧版此后 if(defendmount==0) +3 → 桩化跳过
        } else {
            target.y = (ball.y - 90) * target.x / ball.x + 90;
        }
    } else {
        target.y = (ball.y - 90) * target.x / ball.x + 90;
    }
    if (target.y < 60)  target.y = 60;
    if (target.y > 120) target.y = 120;
    if (robot.position().distTo(target) > distError)
        toPositionPDGoal(robot, target, 60.0, 0.0, out);
    else if (robot.theta < PI)
        turnToAnglePD(robot, PI / 2, 0, out);
    else
        turnToAnglePD(robot, 3 * PI / 2, 0, out);
    // 球在侧、需上顶
    if (target.y > 90 && ball.y > robot.y && ball.y < 125 && ball.x < 24 && ball.x > 16)
        toPositionNew(robot, ball, {25, 140}, 70.0, 2, out);
    else if (target.y < 90 && ball.y < robot.y && ball.y > 55 && ball.x < 24 && ball.x > 16)
        toPositionNew(robot, ball, {25, 40}, 70.0, 2, out);
    // 横向对齐修正（robot 深入门线内且未对准水平）
    if (robot.y > 65 && robot.y < 115 && robot.x < 15) {
        double a = std::fmod(robot.theta, 2 * PI); if (a < 0) a += 2 * PI;
        if (a > PI) a -= PI;                            // cn_AngleTrimPI → [0,π)
        double angle_e = (a > PI / 2) ? (PI - a) : a;
        if (angle_e > 0.2) turnToAnglePD(robot, 0.0, 0, out);
    }
    // 【桩化】iWarningFlag2==100 时 position(target) 回收分支：跳过
}

// case 30/31：上/下斜冲射门 — 忠实照搬旧版 charInterpret(20680-20810)。
// 用球轨迹与斜线(x+3y=520 / x-3y=-20)求交点判断能否斜射；命中(或时序保持 shootsign>0)
// 则朝斜射瞄准点 (300,73.3)/(300,166.667) 用 ToPositionM 全速冲；否则让球/等球位。
// shootsign 用函数内 static 忠实复现旧版(全车共享的射门保持计数)。
// 球趋势 ballHist(=旧 oldBallPt，都世界系，直接比)。avoidALLRobots 由全局 avoidAll 近似。
static void roleDiagShootUp(int car, int role, const Pose2D& robot, Vec2 ball,
                            const BallForecast& bf, const std::array<Vec2, 7>& bh,
                            const std::array<Pose2D, 12>& robots,
                            const std::array<Vec2, 12>& opponents, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleDiagShootUp");
    FIRA_RESETTABLE(int, shootsign1, 0);
    const double distError = 2.0;
    Vec2 pt{150, 120};
    Vec2 goal{};
    LineEquation formu{1, 3, -520};                       // x+3y=520
    if (bf.trajectory.b != 0) geo::lineLineIntersection(bf.trajectory, formu, goal);
    else { goal.x = ball.x; goal.y = (520 - ball.x) / 3; }
    double cs_k = (goal.x - pt.x) / 60 + 0.78;
    bool trendUp = (bh[0].y < bh[3].y && bh[3].y < bh[6].y);   // 旧 oldBallPt[0]<[3]<[6]
    if ((ball.x + 3 * ball.y < 535 && ball.x + 3 * ball.y > 505 && ball.x > 145)
        || (goal.x < 220 && goal.x > 170
            && ball.distTo(goal) < bf.velocity * std::fabs(goal.x - pt.x) / cs_k && trendUp)) {
        goal = {300, 73.3};   toPositionM(robot, goal, 80.0, out);  shootsign1 = 3;
    } else if (shootsign1 != 0) {
        goal = {300, 73.3};   toPositionM(robot, goal, 80.0, out);  shootsign1--;
    } else if (ball.x < robot.x && robot.position().distTo(ball) < 25) {
        pt.y = trendUp ? 135 : 95;   toPositionM(robot, pt, 80.0, out);
    } else if (robot.position().distTo(pt) > distError) {
        toPositionN(robot, pt, 70.0, out);
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        std::array<Vec2, 5> op;    for (int i = 0; i < 5; ++i) op[i] = opponents[i + 1];
        avoidAllRobots(robot, tm, car - 1, op, 5, pt, 60.0, out);   // 旧 20739: AvoidALLRobots(pt,60)
    } else {
        turnToAnglePD(robot, -0.32175, 0, out);
    }
}

static void roleDiagShootDn(int car, int role, const Pose2D& robot, Vec2 ball,
                            const BallForecast& bf, const std::array<Vec2, 7>& bh,
                            const std::array<Pose2D, 12>& robots,
                            const std::array<Vec2, 12>& opponents, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleDiagShootDn");
    FIRA_RESETTABLE(int, shootsign2, 0);
    const double distError = 2.0;
    Vec2 pt{150, 60};
    Vec2 goal{};
    LineEquation formu{1, -3, 20};                        // x-3y=-20
    if (bf.trajectory.b != 0) geo::lineLineIntersection(bf.trajectory, formu, goal);
    else { goal.x = ball.x; goal.y = (ball.x + 20) / 3; }
    double cs_k = pt.distTo(goal) / 60 + 0.78;
    bool trendDn = (bh[0].y > bh[3].y && bh[3].y > bh[6].y);
    if ((ball.x - 3 * ball.y < 35 && ball.x - 3 * ball.y > 5 && ball.x > 145)
        || (goal.x < 220 && goal.x > 170
            && ball.distTo(goal) < bf.velocity * pt.distTo(goal) / cs_k && trendDn)) {
        goal = {300, 166.667}; toPositionM(robot, goal, 80.0, out); shootsign2 = 3;
    } else if (shootsign2 != 0) {
        goal = {300, 166.667}; toPositionM(robot, goal, 80.0, out); shootsign2--;
    } else if (ball.x < robot.x && robot.position().distTo(ball) < 25) {
        pt.y = trendDn ? 45 : 85;    toPositionM(robot, pt, 80.0, out);
    } else if (robot.position().distTo(pt) > distError) {
        toPositionN(robot, pt, 80.0, out);
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        std::array<Vec2, 5> op;    for (int i = 0; i < 5; ++i) op[i] = opponents[i + 1];
        avoidAllRobots(robot, tm, car - 1, op, 5, pt, 60.0, out);   // 旧 20802: AvoidALLRobots(pt,60)
    } else {
        turnToAnglePD(robot, 0.4636476, 0, out);
    }
}

// case 60：全场协助 — 忠实照搬旧版 charInterpret(21538-21585)。
// 站到球后方前瞻点：pt.x=ball.x-30(球来时再减 velocity*10；ball.x>110 时 -40)钳[50,∞]、
// pt.y=90+(ball.y-90)*pt.x/ball.x 投影(pt.x>120 时避开门口窄带)；远则 ToPositionN(90)，
// 到位则 AdaptAngle(1)，球贴对方门(x≥190)时改朝球门 TurnToPointPD。flag_1=ballApproaching。
static void roleFullAssist(int car, int role, const Pose2D& robot, Vec2 ball,
                           const BallForecast& bf, bool ballApproaching,
                           const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleFullAssist");
    const double distError = 2.0;
    Vec2 pt;
    pt.x = ballApproaching ? (ball.x - 30 - bf.velocity * 10) : (ball.x - 30);
    if (ball.x > 110) pt.x = ball.x - 40;
    if (pt.x < 0) pt.x = 0;
    pt.y = 90 + (ball.y - 90) * pt.x / ball.x;
    if (pt.x > 120) {
        if (pt.y > 90 && pt.y < 105) pt.y = 105;
        else if (pt.y < 90 && pt.y > 75) pt.y = 75;
    }
    if (pt.x < 50) pt.x = 50;
    // OutOfForbbidenZone(pt) 禁区退出微调暂略
    std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
    if (robot.position().distTo(pt) > distError) {
        toPositionN(robot, pt, 90.0, out);
        avoidSelfRobotsM(robot, tm, car - 1, pt, 60.0, out);  // 旧 21570: AvoidSelfRobotsM(pt,60)（无威胁退化 ToPositionPD(pt,50,0)）
    } else if (ball.x < 190)
        adaptAngle(robot, 1, out);
    else {
        turnToPointPD(robot, {220, 90}, 0, out);
        avoidSelfRobotsM(robot, tm, car - 1, {220, 90}, 60.0, out);  // 旧 21582: AvoidSelfRobotsM((220,90),60)
    }
}

// case 23：小禁区辅助专职后卫 — 忠实照搬旧版 charInterpret(20389-20505)。
// 结构同 case 4，多一个 defendflag：target.y>90 时 -11 且 defendflag=1，否则 +11 且 =0
// （defendflag 是全车共享跨帧标志，供 32/33 协同读；本 case 只写，用 static 复现）。
// 旧版的"向两边推球"块是注释掉的死代码，未移植。iWarningFlag2 回收分支桩化跳过。
static void roleAuxDefense(int car, int role, const Pose2D& robot, Vec2 ball,
                           const BallForecast& bf, bool ballApproaching,
                           const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleAuxDefense");
    FIRA_RESETTABLE(int, defendflag, 0);                    // 旧版全局，全车共享
    const double distError = 2.0;
    Vec2 target{20, 90};
    if (ball.x < 35) {
        target.y = ball.y;
    } else if (ball.x < 60 && ballApproaching) {
        Vec2 goal;
        LineEquation lineGoal{1, 0, 0};
        if (geo::lineLineIntersection(bf.trajectory, lineGoal, goal) && goal.y < 115 && goal.y > 65) {
            LineEquation line23{1, 0, -23};
            geo::lineLineIntersection(bf.trajectory, line23, goal);
            target.y = goal.y;
        } else {
            target.y = (ball.y - 90) * target.x / ball.x + 90;
        }
    } else {
        target.y = (ball.y - 90) * target.x / ball.x + 90;
    }
    if (target.y < 60)  target.y = 60;
    if (target.y > 120) target.y = 120;
    if (target.y > 90) { target.y -= 11; defendflag = 1; }   // 旧 20423-20428
    else               { target.y += 11; defendflag = 0; }
    if (robot.position().distTo(target) > distError)
        toPositionPDGoal(robot, target, 60.0, 0.0, out);
    else if (robot.theta < PI)
        turnToAnglePD(robot, PI / 2, 0, out);
    else
        turnToAnglePD(robot, 3 * PI / 2, 0, out);
    {   std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        avoidSelfBump(robot, tm, car - 1, 1, out); }   // 旧 20445: AvoidSelfBump(target,1)
    if (robot.position().distTo(ball) < 8 && ball.x < 27 && ball.x > 15) {   // 球近甩开
        if (ball.y > robot.y) { out.left = 25;  out.right = -25; }
        else                  { out.left = -25; out.right = 25; }
    }
    if (robot.y > 65 && robot.y < 115 && robot.x < 15) {   // 横向对齐修正
        double a = std::fmod(robot.theta, 2 * PI); if (a < 0) a += 2 * PI;
        if (a > PI) a -= PI;
        double angle_e = (a > PI / 2) ? (PI - a) : a;
        if (angle_e > 0.2) turnToAnglePD(robot, 0.0, 0, out);
    }
    (void)defendflag;   // 目前无读者(待 32/33 移植后读)
}

// case 24：小禁区辅助专职后卫2 — 忠实照搬旧版 charInterpret(20507-20522)。
static void roleAuxDefense2(int car, int role, const Pose2D& robot, Vec2 ball, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleAuxDefense2");
    const double distError = 2.0;
    Vec2 pt{20, (ball.y - 90) * 20 / ball.x + 90};
    if (pt.y < 70)  pt.y = 70;
    if (pt.y > 110) pt.y = 110;
    if (robot.position().distTo(pt) > distError)
        toPositionNPTC(robot, pt, 80.0, out);     // 旧 ToPositionNPTC(pt,80)
    else
        adaptAngle(robot, 0, out);                // 旧 AdaptAngle(rbV,0)
}

// ══════════════════════════════════════════════════════════════════
//  以下 14 个 role 忠实照搬旧版 charInterpret（陈旭东版 DecisionMakingx.cpp）。
//  旧版内联的 Avoid* 一律交给 switch 末尾的全局 avoidAll 统一处理（本文件既定架构）。
//  魔数取自 陈旭东版 DecisionData.ini（÷100 还原），做成 case 内具名常量并标旧行号。
// ══════════════════════════════════════════════════════════════════

// case 1：边线推球 — 忠实照搬旧版 charInterpret(19142-19189)。
static void roleBoundPush(int car, int role, const Pose2D& robot, Vec2 ball,
                          const BallForecast& bf,
                          const std::array<Pose2D, 5>& teammates,
                          const std::array<Vec2, 5>& opps, int numOpp,
                          WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBoundPush");
    // 注: 贴我方墙死球(角落/靠边不解围)的修复移到 StrategyEngine 级"角落解围仲裁"
    // (cornerRescue), 作为最后输出级避免被禁区名额帽/阵型 hold 吞掉。见 StrategyEngine.cpp。
    const double distError = 2.0;
    double denom = robot.x - ball.x;
    if (std::fabs(denom) < 1e-10) denom = 1e-10;                 // 除零护栏
    double jy = (35 - ball.x) * (robot.y - ball.y) / denom + ball.y;
    if (jy > 50 && jy < 130 && (ball.x - 35) * (robot.x - 35) < 0) {
        Vec2 pt{40, 45};
        if (robot.x < 35 && robot.y < 130 && robot.y > 50)      // 车在禁区内
            pt.y = (ball.y > 90) ? 135 : 45;
        else                                                     // 直冲会进禁区
            pt.y = (jy > 90) ? 135 : 45;
        if (robot.position().distTo(pt) > distError)
            toPositionPD(robot, pt, 80, 35, out);
        else
            turnToPointPD(robot, ball, 0, out);
    } else {
        boundPushBall(robot, ball, bf, teammates, opps, numOpp, out, identifyOppGoalie(opps, numOpp));  // case1 主功能
        avoidSelfRobots(robot, teammates, car - 1, ball, 65.0, out);   // 旧 19186: AvoidSelfRobots(ball,65)
    }
}

// case 2：防撞墙射门 — 忠实照搬旧版 charInterpret(19190-19211)。
// zhuangqiangshijian 为旧版成员跨帧计数 → case 内 static 忠实保留。
static void roleAntiWallShoot(int car, int role, const Pose2D& robot, Vec2 ball,
                              const std::array<Vec2, 7>& ballHist,
                              const BallForecast& bf,
                              const std::array<Pose2D, 5>& teammates,
                              const std::array<Vec2, 5>& opps, int numOpp,
                              bool ballApproaching, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleAntiWallShoot");
    FIRA_RESETTABLE(int, zhuangqiangshijian, 0);                          // 旧 zhuangqiangshijian
    const double boundDist   = decision_data::pushBall::boundDist;    // [2][0]=6.5
    const double hitWallTime = decision_data::pushBall::hitWallTime;  // [2][3]=400
    std::array<Vec2, 5> opp5 = opps;
    Vec2 oppGoalie = identifyOppGoalie(opps, numOpp);                 // 旧全局 OpponentGoalKeeper
    midShoot1(robot, ball, out, bf, opp5, numOpp, ballApproaching, false, oppGoalie, ballHist);   // 旧 Vect_MidShoot1(+球史)
    if (robot.x < wallleft + boundDist || robot.x > wallright - boundDist ||
        robot.y > walltop - boundDist  || robot.y < wallbottom + boundDist) {
        zhuangqiangshijian++;
        if (zhuangqiangshijian > 40) {
            boundPushBall(robot, ball, bf, teammates, opps, numOpp, out, identifyOppGoalie(opps, numOpp));
            avoidSelfRobots(robot, teammates, car - 1, ball, 65.0, out);  // 旧 19203: AvoidSelfRobots(ball,65)
        }
        // fixStable(2026-07-28 真机"一贴边两车对着墙撞"): 原版贴墙前40帧(90Hz≈0.44s)
        // 完全无自避让, 而68僚机的埋伏点正压在接近走廊上 → 墙边贴脸互怼。
        // 贴墙即刻起就避让队友(不改主链输出的其余部分, 只在有队友威胁时接管)。
        else if (tun().fixStable > 0.5) {
            avoidSelfRobots(robot, teammates, car - 1, ball, 65.0, out);
        }
        if (zhuangqiangshijian > 40 + hitWallTime)
            zhuangqiangshijian = 0;
    }
    // ── v4门控·贴对方门墙收尾(2026-07-26 真机两场+仿真钉墙实锤: 球贴对方门墙(x>212)时
    // 多在门柱外(y均120/偏门心+22), midShoot1/boundPushBall 沿墙横推把球越抹越偏门柱、
    // 或从球正下方前顶把球顶出门口, 净进球=0。★放 boundPushBall 之后覆盖它。改用 csApproach
    // 朝门心(224,90): 它自动绕到"球相对门心的场内侧后方", 把偏门柱的球领回门心再怼过门线
    // (偏上则从更高y切入下压、偏下则从更低y上抬), 不再横推/前顶。触发放宽到"贴墙(x>212)且
    // 够近(<24)"——旧判据 robot.x<ball.x-2 在车球都贴 x=220 墙(车仅y偏)时恒假=没触发。
    // 门关(guardBallSide<0.5)=逐位老版。──
    if (tun().fixShoot > 0.5 && ball.x > 212.0 &&
        robot.position().distTo(ball) < 24.0) {
        csApproach(robot, ball, Vec2{224.0, 90.0}, 0.0, 2, out, oppGoalie, bf);
    }
}

// case 3：扫球 — 忠实照搬旧版 charInterpret(19212-19265)。
static void roleSweepBall(int car, int role, const Pose2D& robot, Vec2 ball,
                          const std::array<Pose2D, 12>& robots, WheelVelocity& out,
                          const BallForecast& bf) {
    ROLE_LOG(car, role, "roleSweepBall");
    const double distError = 2.0;
    double denom = robot.x - ball.x;
    if (std::fabs(denom) < 1e-10) denom = 1e-10;                 // 除零护栏
    double jy = (35 - ball.x) * (robot.y - ball.y) / denom + ball.y;
    if (jy > 50 && jy < 130 && (ball.x - 35) * (robot.x - 35) < 0) {
        if (robot.x < 35 && robot.y < 130 && robot.y > 50) {
            Vec2 pt{40, 45};
            if (ball.y > 130) {
                pt.y = 135;
                if (robot.position().distTo(pt) > distError) toPositionPD(robot, pt, 80, 35, out);
                else turnToPointPD(robot, ball, 0, out);
            } else if (ball.y < 50) {
                pt.y = 45;
                if (robot.position().distTo(pt) > distError) toPositionPD(robot, pt, 80, 35, out);
                else turnToPointPD(robot, ball, 0, out);
            } else {
                clearBall(robot, ball, out, bf);
            }
        } else {
            Vec2 pt{40, (jy > 90) ? 135.0 : 45.0};
            if (robot.position().distTo(pt) > distError) toPositionPD(robot, pt, 80, 35, out);
            else turnToPointPD(robot, ball, 0, out);
        }
    } else {
        clearBall(robot, ball, out, bf);                         // case3 主功能 ★传bf
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        avoidSelfRobots(robot, tm, car - 1, ball, 65.0, out);    // 旧 19263: AvoidSelfRobots(ball,65)
    }
}

// case 13/14：边界上/下协助 — 忠实照搬旧版 charInterpret(19983-20022)。
// yOff=+30(13)/-30(14)。ball.x<robot.x → CS_ToPositionN1(pt,ball,0,20,80)=csApproach1
// (Obstacle=ball,directionpt=pt,samespeed=80;其 TurnRadius 桩15 vs 旧20 属子参差异,已注)；
// 否则 toPositionN(90)。旧版尾随 AvoidBall 由 switch 末尾全局 avoidAll 统一处理。
static void roleBoundAssist(int car, int role, const Pose2D& robot, Vec2 ball,
                            double yOff, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBoundAssist");
    const double distError = 2.0;
    Vec2 pt{ball.x - 30, ball.y + yOff};
    if (pt.x < 45) pt.x = 45;
    outOfForbiddenZone(robot, pt);
    if (robot.position().distTo(pt) > distError) {
        if (ball.x < robot.x) csApproach1(robot, ball, pt, 80, 0, out);  // 旧 CS_ToPositionN1(pt,ball,0,20,80)
        else                  toPositionN(robot, pt, 90, out);
        avoidBall(robot, ball, pt, out);                                 // 旧 19997/20017: AvoidBall(ball,pt)
    } else {
        turnToPointPD(robot, ball, 0, out);
    }
}

// case 15：大禁区上护球 — 忠实照搬旧版 charInterpret(20023-20083)。
// ── 动态防守包 v4(2026-07-23, tun().guardBallSide>0.5 启用; 0=忠实逐位不变) ──
// 用户裁决: 护球线(区前 x=38 静线)废案——"不需要护球线"。v4 人力重排:
//   A. 15/16 → 拦截手(本函数): 顶上"球→我门(0,90)"射门走廊, 双层梯次
//      (浅层 ball.x-14 / 深层 ball.x-26, 下限=区边38), y 站走廊线上±5 拆直线
//      ——位置随球动, 球第一优先, 不再有任何固定驻点;
//   B. 32/33 → 门前双卫(roleFullback/roleHelpFullback 内门控): 深度随球下沉
//      clamp(ball.x-5, 16.5, fullbackX), 球永不在身后; 16.5 恒在门区(x≤15)外,
//      禁区计数仍 = 32+33+门将 = 3, 与忠实版持平, 无新增 PK 面。
// 规则红线: 15/16 目标与路径全程禁区外(侧翼通道 y>130/y<50 不属禁区, 可合法
// 深入); 老版绕行几何接回(v2/v3 实锤: 没有它路径斜穿禁区 → PK 3-8次/场)。
static void guardBallSideDynamic(int car, const Pose2D& robot, Vec2 ball,
                                 const std::array<Pose2D, 12>& robots,
                                 bool isUp, WheelVelocity& out) {
    // 常数→基因(2026-07-24 第四批升维, 行20-24; 默认=当日手调值)
    const double press = isUp ? tun().pressShallow : tun().pressDeep;   // 浅/深两层梯次
    const double xMax  = isUp ? tun().pressMaxUp : tun().pressMaxDn;    // 球远时的支援上限
    const double xMin  = isUp ? 38.0 : tun().pressFloorDn;  // 深层地板错层: 球近区时
    // 两层曾同钳38、目标仅差10cm——真机双车贴脸互挤跳舞(2026-07-24 实锤)
    double x = std::clamp(ball.x - press, xMin, xMax);
    // 站到 我门(0,90)→球 连线的 x 深度处; t 截断在球之前(不越过球)
    double t = (ball.x > 1.0) ? std::clamp(x / ball.x, 0.0, 1.0) : 0.0;
    double y = 90.0 + (ball.y - 90.0) * t + (isUp ? 6.0 : -6.0);
    Vec2 pt{x, std::clamp(y, 15.0, 165.0)};
    const bool ballInBox = ball.x < 35.0 && ball.y > 50.0 && ball.y < 130.0;
    if (ballInBox) {
        // 球进禁区: 区内是门前双卫(32/33)+门将的法域; 浅层拦截手走侧翼合法
        // 通道(贴禁区 y 沿外侧)掐球侧后点, 深层钉区边球侧半区封二点/回传。
        const bool upSide = ball.y >= 90.0;
        if (isUp) {
            const double laneY = upSide ? 135.0 : 45.0;    // 沿外 5cm(133/47 实锤被挤进线内)
            pt = {std::clamp(ball.x - 4.0, 12.0, 34.0), laneY};
        } else {
            pt = {40.0, upSide ? 115.0 : 65.0};            // 36.5 实锤超调跌 x≤35 → 禁区4台
        }
    }
    // 禁区绕行(v3, 2026-07-23 仿真门禁二锤: v2 目标点合法但路径抄近路斜穿
    // 禁区, 球在区边弹跳时反复穿越滞留>1s → PK 3-8次/场)。接回老版同款
    // 绕行几何: 区内被弹出, 区外目标被折到区边绕行——路径全程合规。
    {
        Vec2 robotpt{robot.x, robot.y};
        FIRA_RESETTABLE(int, j, 0);
        Rect rect(0, 130, 35, 50);
        if (robot.x < 35 && robot.y > 50 && robot.y < 130) j = 1;
        if (j == 1) outOfForbiddenZoneZq(robotpt, rect, 8, 1, pt, j, pt);
        else        avoidEnterForbiddenZoneLC(robotpt, rect, 5, pt);
    }
    if (robot.position().distTo(pt) > 2.0) {
        toPositionPD(robot, pt, 70, 0, out);
        std::array<Pose2D, 5> tm;
        for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        avoidSelfRobots(robot, tm, car - 1, pt, 70.0, out);
        avoidBall(robot, ball, pt, out);
    } else {
        turnToAnglePD(robot, PI / 2, 0, out);
    }
}

static void roleBigAreaGuardUp(int car, int role, const Pose2D& robot, Vec2 ball,
                               const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigAreaGuardUp");
    if (tun().guardBallSide > 0.5) {
        guardBallSideDynamic(car, robot, ball, robots, true, out);
        return;
    }
    const double distError = 2.0;
    // 旧 decisiondata[15] ← ini[大禁区上护球]（÷100）
    const double X15 = tun().guardMidX;                         // [15][0]=38(可调参数层v3)
    const double YUP15 = tun().guardUpBandHi, YDN15 = tun().guardUpBandLo;   // [15][1..2]=133/87(站位基因L1)
    static constexpr double CHEJU15 = 3.0;                                    // [15][3]
    static constexpr double TOUCH = decision_data::grab::touchDist;                   // [0][0]
    Vec2 pt;
    if (ball.x < DAJINGQU + 10.0 && ball.x > DAJINGQU && ball.y > robot.y + 3 && ball.y < 145) {
        pt = {X15, 165}; toPositionNew(robot, ball, pt, 70, 0, out);
    } else if (ball.x < DAJINGQU && ball.x > DAJINGQU - 5.0 && ball.y > robot.y && ball.y < 145) {
        pt = {X15, 165}; toPositionPD(robot, pt, 70, 0, out);
    } else if (ball.y < robot.y && ball.x > DAJINGQU - 5.0 && robot.position().distTo(ball) < TOUCH) {
        out.left = -30; out.right = 30;
    } else {
        pt.x = X15; pt.y = ball.y + CHEJU15;
        if (pt.y <= YDN15) pt.y = YDN15;
        else if (pt.y >= YUP15) pt.y = YUP15;
        Vec2 robotpt{robot.x, robot.y};
        FIRA_RESETTABLE(int, j, 0);
        Rect rect(0, 130, 35, 50);                              // 旧 CRect(L,T,R,B)
        if (robot.x < 35 && robot.y > 50 && robot.y < 130) j = 1;
        if (j == 1) outOfForbiddenZoneZq(robotpt, rect, 8, 1, pt, j, pt);
        else        avoidEnterForbiddenZoneLC(robotpt, rect, 5, pt);
        if (robot.position().distTo(pt) > distError) {
            toPositionPD(robot, pt, 70, 0, out);
            std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
            avoidSelfRobots(robot, tm, car - 1, pt, 70.0, out);   // 旧 20074: AvoidSelfRobots(pt,70)
            avoidBall(robot, ball, pt, out);                      // 旧 20075: AvoidBall(ball,pt)
        }
        else turnToAnglePD(robot, PI / 2, 0, out);
    }
}

// case 16：大禁区下护球 — 忠实照搬旧版 charInterpret(20084-20146)。15 的镜像。
static void roleBigAreaGuardDn(int car, int role, const Pose2D& robot, Vec2 ball,
                               const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigAreaGuardDn");
    if (tun().guardBallSide > 0.5) {
        guardBallSideDynamic(car, robot, ball, robots, false, out);
        return;
    }
    const double distError = 2.0;
    const double X16 = tun().guardMidX;                         // [16][0]=38(可调参数层v3)
    const double YUP16 = tun().guardDnBandHi, YDN16 = tun().guardDnBandLo;   // [16][1..2]=92/48(站位基因L1)
    static constexpr double CHEJU = 3.0;                                      // [15][3]
    static constexpr double TOUCH = decision_data::grab::touchDist;
    Vec2 pt;
    if (ball.x < DAJINGQU + 10.0 && ball.x > DAJINGQU && ball.y < robot.y - 3 && ball.y > 35) {
        pt = {X16, 15}; toPositionNew(robot, ball, pt, 70, 0, out);
    } else if (ball.x < DAJINGQU && ball.x > DAJINGQU - 5.0 && ball.y < robot.y && ball.y > 35) {
        pt = {X16, 15}; toPositionPD(robot, pt, 70, 0, out);
    } else if (ball.y > robot.y && ball.x > 35 && robot.position().distTo(ball) < TOUCH) {
        out.left = 30; out.right = -30;
    } else {
        pt.x = X16; pt.y = ball.y - CHEJU;
        if (pt.y >= YUP16) pt.y = YUP16;
        else if (pt.y <= YDN16) pt.y = YDN16;
        Vec2 robotpt{robot.x, robot.y};
        FIRA_RESETTABLE(int, j, 0);
        Rect rect(0, 130, 35, 50);
        if (robot.x < 35 && robot.y > 50 && robot.y < 130) j = 1;
        if (j == 1) outOfForbiddenZoneZq(robotpt, rect, 8, 1, pt, j, pt);
        else        avoidEnterForbiddenZoneLC(robotpt, rect, 5, pt);
        outOfForbiddenZone(robot, pt);                          // 旧 case16 多这一步
        if (robot.position().distTo(pt) > distError) {
            toPositionPD(robot, pt, 70, 0, out);
            std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
            avoidSelfRobotsM(robot, tm, car - 1, pt, 70.0, out); // 旧 20137: AvoidSelfRobotsM(pt,70)（无威胁退化 ToPositionPD(pt,50,0)）
            avoidBall(robot, ball, pt, out);                     // 旧 20138: AvoidBall(ball,pt)
        }
        else turnToAnglePD(robot, PI / 2, 0, out);
    }
}

// case 22：大禁区下垂直防守 — 忠实照搬旧版 charInterpret(20280-20388)。
static void roleBigVertGuardDn2(int car, int role, const Pose2D& robot, Vec2 ball, int robotNo,
                                const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigVertGuardDn2");
    const double distError = 2.0;
    static constexpr double X0_22 = 2.5;                                // 旧 [22][0]
    const double Y22 = tun().vertGuardDnY, XLIM22 = tun().vertGuardXLim;    // [22][1..2]=47/35(站位基因L1)
    // 甩球门放宽(v4门控, 同 case27: 站位 x=ball.x-3 落在 +3 门的等号边界, 只有
    // 超调才偶发触发——y∈(36,50) 带边际半死区)。
    const double flick22 = tun().guardBallSide > 0.5 ? 4.5 : 3.0;
    if (robot.position().distTo(ball) < 8 && ball.x < robot.x + flick22 && ball.y <= robot.y + 3) {
        out.left = -30; out.right = 30;
    } else if (ball.y > 42 && ball.y <= 48 && ball.x > robot.x + 3 && ball.x < 60) {
        Vec2 pt{50, Y22}; toPositionNew(robot, ball, pt, 80, 2, out);
    } else {
        Vec2 pt, target;
        int k = (ball.x < 20) ? 35 : 45;
        pt.y = Y22;
        double denom = std::fabs(90 - ball.y); if (denom < 1e-10) denom = 1e-10;   // 除零护栏
        pt.x = k * ball.x / denom;
        if (ball.y > 35 && ball.y < 55) pt.x = ball.x - 3;
        target.x = pt.x;
        int count1 = 0;
        for (int i = 1; i <= 4; i++) {
            if (i == robotNo) continue;
            if (robots[i].y < 45 && robots[i].y > ball.y && ball.y >= 25 &&
                ball.x <= robots[i].x + 4 && ball.x >= robots[i].x - 4 && ball.x <= 10 && robots[i].y > 30)
                count1 = 1;
        }
        if (target.x <= 7) pt.x = X0_22;
        else if (target.x >= XLIM22) pt.x = XLIM22;
        else pt.x = target.x;
        if (ball.y > 48 && ball.x < 15) pt.x = 9;
        else if (ball.y > 48 && ball.x > XLIM22) pt.x = XLIM22;
        if (count1 == 1) pt.x = 12;
        Vec2 robotpt{robot.x, robot.y};
        FIRA_RESETTABLE(int, j, 0);
        Rect rect(0, 131, 36, 49);
        if (robot.x < 35 && robot.y > 50 && robot.y < 130) j = 1;
        if (j == 1) outOfForbiddenZoneZq(robotpt, rect, 8, 1, pt, j, pt);
        else        avoidEnterForbiddenZone(robotpt, rect, 3, pt);
        if (robot.position().distTo(pt) > distError) {
            if (robot.x > 70 || robot.x < 35) toPositionN(robot, pt, 80, out);
            else                              toPositionN(robot, pt, 60, out);
        } else {
            adaptAngle(robot, 1, out);
        }
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        avoidSelfBump(robot, tm, robotNo - 1, 0, out);   // 旧 20385: AvoidSelfBump(pt,0)
    }
}

// case 27：大禁区上垂直防守 — 忠实照搬旧版 charInterpret(20543-20650)。22 的镜像(上)。
static void roleBigVertGuardUp2(int car, int role, const Pose2D& robot, Vec2 ball, int robotNo,
                                const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleBigVertGuardUp2");
    const double distError = 2.0;
    static constexpr double X0_27 = 2.5;                                // 旧 [27][0]
    const double Y27 = tun().vertGuardUpY, XLIM27 = tun().vertGuardXLim;    // [27][1..2]=133/35(站位基因L1)
    // 甩球门放宽(v4门控, 2026-07-24 取证实锤: 站位 x=ball.x-3 与严格门
    // ball.x<robot.x 恰好互斥——车贴着球罚站, y∈(130,144) 带成"无人动球"死区)。
    const double flick27 = tun().guardBallSide > 0.5 ? 4.5 : 0.0;
    if (robot.position().distTo(ball) < 8 && ball.x < robot.x + flick27 && ball.y >= robot.y - 3) {
        out.left = 30; out.right = -30;
    } else if (ball.y > 132 && ball.y <= 138 && ball.x > robot.x + 3 && ball.x < 50) {
        Vec2 pt{60, Y27}; toPositionNew(robot, ball, pt, 80, 2, out);
    } else {
        Vec2 pt, target;
        pt.y = Y27;
        double denom = ball.y - 90; if (std::fabs(denom) < 1e-10) denom = 1e-10;    // 除零护栏
        pt.x = (135.0 - 90.0) * ball.x / denom;
        if (ball.y < 145 && ball.y > 125) pt.x = ball.x - 3;
        target.x = pt.x;
        if (target.x <= 7) pt.x = X0_27;
        else if (target.x >= XLIM27) pt.x = XLIM27;
        else pt.x = target.x;
        if (ball.y < 132 && ball.x < 12) pt.x = 6;
        else if (ball.y < 132 && ball.x > XLIM27) pt.x = XLIM27;
        int count = 0;
        for (int i = 1; i <= 4; i++) {
            if (i == robotNo) continue;
            if (robots[i].y > 135 && robots[i].y < ball.y && ball.y <= 155 &&
                ball.x <= robots[i].x + 4 && ball.x >= robots[i].x - 4 && ball.x <= 10 && robots[i].y < 150)
                count = 1;
        }
        if (count == 1) pt.x = 12;
        Vec2 robotpt{robot.x, robot.y};
        FIRA_RESETTABLE(int, j, 0);
        Rect rect(0, 130, 35, 50);
        if (robot.x < 35 && robot.y > 50 && robot.y < 130) j = 1;
        if (j == 1) outOfForbiddenZoneZq(robotpt, rect, 8, 1, pt, j, pt);
        else        avoidEnterForbiddenZoneLC(robotpt, rect, 5, pt);
        if (robot.position().distTo(pt) > distError) {
            if (robot.x > 70 || robot.x < 35) toPositionN(robot, pt, 80, out);
            else                              toPositionN(robot, pt, 60, out);
        } else {
            adaptAngle(robot, 1, out);
        }
        std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
        avoidSelfBump(robot, tm, robotNo - 1, 0, out);   // 旧 20648: AvoidSelfBump(pt,0)
    }
}

// 警察对齐修正（旧 case32/33 尾部，深入门线内且未对准水平则转到 0）。
// 原 position()(line 30793): 门区挤压回收——先垂直躲开守门员(±8), 离守门员>=20 或
// 躲开后再爬向 target; 速度 50。gate(调用点): iWarningFlag2==100 && y∈(65,115) &&
// x<15 && dist(本车,车5)<12。
static void positionCrawl(const Pose2D& robot, Vec2 target, const Pose2D& car5, WheelVelocity& out) {
    Vec2 pt{robot.x, robot.y};
    if (robot.y > car5.y) pt.y += 8.0; else pt.y -= 8.0;
    if (robot.position().distTo(pt) > 3.0 && car5.position().distTo(robot.position()) < 20.0)
        toPositionN(robot, pt, 50, out);
    else
        toPositionN(robot, target, 50, out);
}

static void policeAlign(const Pose2D& robot, WheelVelocity& out) {
    if (robot.y > 65 && robot.y < 115 && robot.x < 15) {
        // ★忠实旧版(21211-21219)★ cn_AngleTrimPI → [-π,π]【带符号】;
        // angle_e = angle>π/2 ? π-angle : angle —— 负角(θ<0)时 angle_e<0 恒不>0.2
        // → 不触发。此前先归 [0,2π) 再折 → 负角被误判触发(seqB c4: θ=-0.93
        // 新触发 spin/旧不触发, 28 帧分歧)。
        double a = normalizeAnglePI(robot.theta);
        double angle_e = (a > PI / 2) ? (PI - a) : a;
        if (angle_e > 0.2) turnToAnglePD(robot, 0, 0, out);
    }
}

// case 32：后卫 — 忠实照搬旧版 charInterpret(20811-21150)。
// 【桩化】charrobot(是否同时有后卫+辅助后卫)、defendmount 无新版真实源 → 桩 0
//   (取 defendmount==0 分支、单后卫路径)；iWarningFlag2==100 的 position() 回收分支跳过。
// secondpt/robotY1/robotY2 用文件级 g_* 复现跨车共享，供 case33 读。flag_1=ballApproaching。
static void roleFullback(int car, int role, const Pose2D& robot, Vec2 ball, int robotNo,
                         const std::array<Pose2D, 12>& robots,
                         const std::array<Vec2, 12>& opponents,
                         const BallForecast& bf, bool ballApproaching, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleFullback");
    const double distError = 2.0;
    const int charrobot = g_charrobot, defendmount = g_defendmount;  // 引擎每帧灌入(原帧全局)
    // 最近敌方车 → 危险标志
    double dmin = opponents[1].distTo(ball); int OppNO = 1;
    for (int oppi = 2; oppi <= 5; oppi++) {
        double d = opponents[oppi].distTo(ball);
        if (d < dmin) { dmin = d; OppNO = oppi; }
    }
    int dangerousflag = (dmin <= 10) ? 1 : 0;
    // 战术反应层(自适应开关): 危险标志按"逼近速度"前瞻——对手 τ 秒内将进
    // 10cm 圈则提前进入拦截模式。只前瞻离散标志; 拦截线/偏移几何保持忠实
    // (v1 把预测点灌进连续几何, 速度噪声被放大成目标抖动, 20局×5实测有害)。
    if (!dangerousflag && g_oppTau > 0.0 && dmin > 1e-9) {
        double ux = (ball.x - opponents[OppNO].x) / dmin;
        double uy = (ball.y - opponents[OppNO].y) / dmin;
        double closing = g_oppVel[OppNO].x * ux + g_oppVel[OppNO].y * uy;  // cm/s
        if (closing > 0 && dmin - closing * g_oppTau <= 10) dangerousflag = 1;
    }

    if (robot.position().distTo(ball) < 8 && ball.x < 30 && ball.x > 15) {
        if (ball.y > robot.y) { out.left = 25; out.right = -25; }
        else                  { out.left = -25; out.right = 25; }
        policeAlign(robot, out);
        return;
    }
    // 【试过即撤·2026-07-24】第四攻击手(32 也压上, 场上只留门将): 12局仿真
    // 双料翻车——vs faithful 26:5→18:14(失球×3, 解围球反击打穿空后场),
    // vs r65 12:6→10:11。三攻击手+中场闸线(58)即甜点, 第四台是过拟合贪功。
    double fbX = tun().fullbackX;                               // [32][0]=20(可调参数层v3)
    if (tun().guardBallSide > 0.5) {
        // v4 门前双卫(全攻全守): ①线随球退——球逼近则沉到门前, 球永不在身后;
        // 下限16.5恒在门区(x≤15)外, 门区只留门将; ②前压策动——球进对方半场,
        // 提线随球深入, 断球即在中场出球。沉偏/前压帽=基因(行25/26)。
        if (ball.x < fbX + 10.0)  fbX = std::clamp(ball.x - tun().sinkOffset, 16.5, fbX);
        else if (ball.x > 110.0)  fbX = std::clamp(ball.x - 72.0, 38.0, tun().pushCap);
    }
    Vec2 target{fbX, 90};
    if (ball.x < 35) {
        if (ball.x >= XIAOJINGQU + 5.0 && dangerousflag == 1) {
            LineEquation formu{1, 0, -(XIAOJINGQU + 3.0)};       // x=24
            Vec2 goal;
            if (geo::lineLineIntersection(bf.trajectory, formu, goal)) {
                if (std::fabs(ball.y - goal.y) > 4) {
                    if (goal.y > ball.y) {
                        if (goal.y - ball.y > 8) target.y = ball.y + 6;
                        else if (goal.y - ball.y > 6) target.y = ball.y + 4;
                        else target.y = ball.y + 2;
                    } else {
                        if (ball.y - target.y > 8) target.y = ball.y - 6;
                        else if (ball.y - target.y > 6) target.y = ball.y - 4;
                        else target.y = ball.y - 2;
                    }
                } else {
                    target.y = ball.y;
                }
            } else {
                target.y = (opponents[OppNO].y > ball.y) ? (ball.y - 6) : (ball.y + 6);
            }
        } else {
            target.y = ball.y;
        }
    } else if (ball.x < 60 && ballApproaching) {                // back
        LineEquation formu{1, 0, 0};                            // x=0
        Vec2 goal;
        if (geo::lineLineIntersection(bf.trajectory, formu, goal) && goal.y < 115 && goal.y > 65) {
            formu.c = -(XIAOJINGQU + 3.0);                       // x=24
            geo::lineLineIntersection(bf.trajectory, formu, goal);
            target.y = goal.y;
            if (goal.y > 90) target.y += 2;
            if (goal.y < 90) target.y -= 2;
            if (dangerousflag == 1) {
                LineEquation lineoppball = geo::lineFromTwoPoints(opponents[OppNO], ball);
                Vec2 goal2;
                if (geo::lineLineIntersection(lineoppball, formu, goal2)) {
                    if (std::fabs(goal2.y - target.y) > 4) {
                        if (goal2.y > target.y) {
                            if (goal2.y - target.y > 8) target.y += 4;
                            else if (goal2.y - target.y > 6) target.y += 3;
                            else target.y += 2;
                        } else {
                            if (target.y - goal2.y > 8) target.y -= 4;
                            else if (target.y - goal2.y > 6) target.y -= 3;
                            else target.y -= 2;
                        }
                    }
                } else {
                    if (opponents[OppNO].y > ball.y) target.y -= 4;
                    else target.y += 4;
                }
            }
            if (defendmount == 0 && goal.y > 90) target.y -= 2;
            if (defendmount == 0 && goal.y < 90) target.y += 2;
        } else {
            double bx = (std::fabs(ball.x) < 1e-10) ? 1e-10 : ball.x;
            target.y = (ball.y - 90) * target.x / bx + 90;
        }
    } else {
        double bx = (std::fabs(ball.x) < 1e-10) ? 1e-10 : ball.x;
        target.y = (ball.y - 90) * target.x / bx + 90;
    }
    // Yvalue / secondpt（回归点）—— charrobot==0 单后卫路径
    double robotY = robot.y;
    g_robotY2 = robot.y;
    double Yvalue = target.y;
    if (charrobot == 1) {
        if (robotY > g_robotY1) {
            Yvalue = (target.y >= 90) ? target.y + 3 : target.y + 7;
            if (Yvalue > 120) Yvalue = 120;
            if (Yvalue < 70)  Yvalue = 70;
            g_secondpt = Yvalue - 9.0;   // ★decisiondata[32][2]=9(实测.dat), 旧版用此值; 此前误硬编 10 → secondpt 差 1.0 → role33 全场景漂
        } else {
            Yvalue = (target.y <= 90) ? target.y - 3 : target.y - 7;
            if (Yvalue < 60)  Yvalue = 60;
            if (Yvalue > 110) Yvalue = 110;
            g_secondpt = Yvalue + 9.0;   // ★同上: 10→9
        }
    } else {
        Yvalue = target.y;
        if (Yvalue < 60)  Yvalue = 60;
        if (Yvalue > 120) Yvalue = 120;
        if (target.y > 90)  g_secondpt = Yvalue - 10 - 3;
        if (target.y <= 90) g_secondpt = Yvalue + 10 + 3;
    }
    target.y = Yvalue;
    if (robot.position().distTo(target) > distError) {
        toPositionN(robot, target, tun().fullbackSpeed, out);   // 旧 80(可调参数层)
        // fixStable(2026-07-27 真机实锤"后卫撞门将/互撞"): 原版32/33无任何自避让
        if (tun().fixStable > 0.5) {
            std::array<Pose2D, 5> tmFb; for (int i = 0; i < 5; ++i) tmFb[i] = robots[i + 1];
            avoidSelfRobotsM(robot, tmFb, car - 1, target, 60.0, out);
        }
    } else {
        if (robot.theta < PI) turnToAnglePD(robot, PI / 2, 0, out);
        else                  turnToAnglePD(robot, 3 * PI / 2, 0, out);
    }
    // 向两边推球
    if (target.y > 90 && ball.y > robot.y && ball.y < 132 &&
        ball.x < XIAOJINGQU + 4.0 && ball.x > XIAOJINGQU - 4.0 && (robotY > g_robotY1 || defendmount == 0)) {
        Vec2 pt{XIAOJINGQU + 5.0, 140}; toPositionNew(robot, ball, pt, 70, 2, out);
    } else if (target.y < 90 && ball.y < robot.y && ball.y > 48 &&
        ball.x < XIAOJINGQU + 4.0 && ball.x > XIAOJINGQU - 4.0 && (robotY < g_robotY1 || defendmount == 0)) {
        Vec2 pt{XIAOJINGQU + 5.0, 40}; toPositionNew(robot, ball, pt, 70, 2, out);
    }
    policeAlign(robot, out);
    // 原 21145/21221: iWarningFlag2==100 挤压回收 → position() 慢爬(此前桩化跳过
    // → bump 清零后无人接手输出(0,0), 旧版此处 12.6/3.0 慢爬——seqB c4=28 帧即此)。
    if (g_iWarningFlag2 == 100 && robot.y > 65 && robot.y < 115 && robot.x < 15 &&
        robots[5].position().distTo(robot.position()) < 12.0)
        positionCrawl(robot, target, robots[5], out);
}

// case 33：帮助后卫 — 忠实照搬旧版 charInterpret(21151-21228)。
// v4(guardBallSide门控)加身份转换: 对手回防不及 → 变第三攻击手前插(全攻全守)。
// ── 冲球补射·顶向球门 helper(仅 guardBallSide 门控路径复用; 老版无此函数)──
// 把"驶向球当前位置"升级为"驶向 预测球位 + 朝门(220,90)穿透点":
//  ① BallForecast 沿球速方向外推(leadFrames≈到球距离/1.5, 位移封顶 40cm)→ 运动球提前量;
//     静球 disp≈0 退化为原点方向。② directionPt = pred + 单位(GOAL-pred)×30cm →
//     机器人在球后时穿过球把球顶向门, 且 dist(robot,directionPt)≈distRB+30>20 → 不入减速支 → 满力。
// toPositionForShoot 收世界系 directionPt(其内部自做 y=180-y/θ=2π-θ 翻转, 调用方不翻)。
// 【调用面·2026-07-28 订正, 原注已过期且危险】四个调用点:
//   :1331 / :1466 在 guardBallSide>0.5 内(部署档=0, 死支);
//   **:1415 / :1419 在 tun().fixShoot>0.5 内 —— 部署档 fixShoot=1 ⇒ 实战活跃**。
//   原注"只被 guardBallSide 触达/对金标零影响"是错的: 任何以为本函数是死代码
//   而放松审查的改动, 都会直接落到真机场上。金标默认档 fixShoot=0 故金标仍恒等。
// 【前提】机器人须在球的球门对侧(球后); 各调用点已加 robot.x<ball.x-5 守卫, 否则回落站位。
static void poachTowardGoal(const Pose2D& robot, Vec2 ball,
                            const BallForecast& bf, WheelVelocity& out) {
    const Vec2 GOAL{220.0, 90.0};
    double distRB     = robot.position().distTo(ball);
    // ⚠ 1.5=25Hz假设下的车速常数(1.5cm/40ms=37.5cm/s); 现~96Hz下每帧实走≈0.94cm
    //   (实测满油门巡航≈90cm/s) ⇒ 提前量约欠 1.5×(非早期误判的3.6×——bf.velocity
    //   本身已是"每视觉帧位移", 两者不叠乘)。帧率无关写法待赛后A/B:
    //   disp = bf.velocity * fps * distRB / 90.0。同时 12cm 封顶须一并重标。
    double leadFrames = distRB / 1.5;                 // 每帧≈1.5cm(25Hz标定, 见上)
    double disp       = bf.velocity * leadFrames;     // bf.velocity=cm/帧
    // 近距 poach(dist<22)只需微量提前量迎横滚球; 大提前量会把瞄点甩偏→打不进
    // (2026-07-25 仿真实测: 封顶40cm 使 gate-on 进球反降, 砍到12cm)。
    if (disp > 12.0) disp = 12.0;                      // 封顶防外推过头(近距 poach)
    double bvangle = normalizeAngle2PI(bf.angle);     // bf.angle=世界系弧度
    Vec2 pred{ ball.x + std::cos(bvangle) * disp,
               ball.y + std::sin(bvangle) * disp };
    pred.x = std::clamp(pred.x, 0.0, 220.0);
    pred.y = std::clamp(pred.y, 0.0, 180.0);
    double gx = GOAL.x - pred.x, gy = GOAL.y - pred.y;
    double gnorm = std::sqrt(gx * gx + gy * gy);
    Vec2 dir = pred;
    if (gnorm > 1e-6) {
        dir.x = pred.x + gx / gnorm * 30.0;           // 门侧穿透 30cm
        dir.y = pred.y + gy / gnorm * 30.0;
    }
    toPositionForShoot(robot, dir, 0, 100, out);
}

static void roleHelpFullback(int car, int role, const Pose2D& robot, Vec2 ball,
                             const std::array<Pose2D, 12>& robots,
                             const std::array<Vec2, 12>& opponents,
                             const BallForecast& bf, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleHelpFullback");
    const double distError = 2.0;
    g_robotY1 = robot.y;
    // 全攻全守·身份转换 v2(2026-07-24 真机实锤"转换慢/进攻乏力/被压着打"):
    // ①门槛放宽: 球过中线(>115)即评估, 回防判定 ≤3(含对方门将——原 ≤2 等于
    //   要求对面场上仅剩1台回防, 几乎不触发, 第三攻击手名存实亡);
    // ②带滞回的决断: 挂上后只要球不回撤(<105)就坚决打完这波(不再因 oppBack
    //   逐帧抖动而中途折返——转换要快, 犹豫才是最慢的);
    // ③站位更前(球后35cm, 上限170)、转移提速(100)。
    FIRA_RESETTABLE(int, atk33, 0);
    if (tun().guardBallSide > 0.5) {
        // 挂载线/回防门/纵深/侧偏=基因(行27-30, 2026-07-24 第四批升维)
        if (!atk33 && ball.x > tun().atkArmX) {
            int oppBack = 0;
            for (int i = 1; i <= 5; ++i)
                if (opponents[i].x > ball.x - 10.0) ++oppBack;
            if (oppBack <= (int)std::lround(tun().atkOppBack)) atk33 = 1;
        } else if (atk33 && ball.x < tun().atkArmX - 10.0) {
            atk33 = 0;
        }
        if (atk33) {
            // 进攻协同·33守上路/上角(与68下路对称, 上下拉开覆盖两角、不堆走廊)。
            // 球到上角→扎上角撞墙接应/补射; 否则站球斜后上路。3辆进攻时的第三威胁点。
            Vec2 pt{std::clamp(ball.x - 38.0, 90.0, 195.0),      // 留接应纵深+往上拉开
                    std::clamp(ball.y + 32.0, 92.0, 168.0)};     // 与68(球后+下)上下分
            // 审查修正: 补加 robot.x<ball.x-5(车在球门对侧/球后), 否则会把球顶离门 → 回落站位先绕后。
            if (robot.position().distTo(ball) < 22.0 && ball.x > 178.0 && ball.y > 85.0 &&
                robot.x < ball.x - 5.0) {
                poachTowardGoal(robot, ball, bf, out);           // 车在球后→顶向门(220,90)+提前量满力补射
            } else if (robot.position().distTo(pt) > distError) {
                toPositionN(robot, pt, 100, out);
                std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
                avoidSelfRobotsM(robot, tm, car - 1, pt, 70.0, out);
                avoidBall(robot, ball, pt, out);
            } else {
                turnToPointPD(robot, ball, 0, out);              // 到位朝球等补射
            }
            return;
        }
    }
    double fbX2 = tun().fullbackX;                              // [33][0]=20(可调参数层v3)
    if (tun().guardBallSide > 0.5) {
        // v4 门前双卫: 与 case32 同款线随球退/前压(梯次由 g_secondpt 的 y 错位承担)。
        if (ball.x < fbX2 + 10.0)  fbX2 = std::clamp(ball.x - tun().sinkOffset, 16.5, fbX2);
        else if (ball.x > 110.0)   fbX2 = std::clamp(ball.x - 72.0, 38.0, tun().pushCap);
    }
    Vec2 target{fbX2, g_secondpt};
    if (robot.position().distTo(target) > distError) {
        toPositionN(robot, target, tun().fullbackSpeed, out);   // 旧 80(可调参数层)
        // fixStable(2026-07-27): 33 助后卫同样无自避让, 与 32 同治
        if (tun().fixStable > 0.5) {
            std::array<Pose2D, 5> tmHf; for (int i = 0; i < 5; ++i) tmHf[i] = robots[i + 1];
            avoidSelfRobotsM(robot, tmHf, car - 1, target, 60.0, out);
        }
    } else {
        if (robot.theta < PI) turnToAnglePD(robot, PI / 2, 0, out);
        else                  turnToAnglePD(robot, 3 * PI / 2, 0, out);
    }
    std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
    avoidSelfBump(robot, tm, car - 1, 1, out);                  // 旧 21172: AvoidSelfBump(target,1)
    // 向两边推球
    if (target.y > 90 && ball.y > robot.y && ball.y < 132 &&
        ball.x < XIAOJINGQU + 4.0 && ball.x > XIAOJINGQU - 4.0 && g_robotY1 > g_robotY2) {
        Vec2 pt{XIAOJINGQU + 5.0, 140}; toPositionNew(robot, ball, pt, 70, 2, out);
    } else if (target.y < 90 && ball.y < robot.y && ball.y > 48 &&
        ball.x < XIAOJINGQU + 4.0 && ball.x > XIAOJINGQU - 4.0 && g_robotY1 < g_robotY2) {
        Vec2 pt{XIAOJINGQU + 5.0, 40}; toPositionNew(robot, ball, pt, 70, 2, out);
    }
    // 球近旋转
    if (robot.position().distTo(ball) < 8 && ball.x < 27 && ball.x > 15) {
        if (ball.y > robot.y) { out.left = 25; out.right = -25; }
        else                  { out.left = -25; out.right = 25; }
    }
    policeAlign(robot, out);
    // 原 21145/21221: iWarningFlag2==100 挤压回收 → position() 慢爬(此前桩化跳过
    // → bump 清零后无人接手输出(0,0), 旧版此处 12.6/3.0 慢爬——seqB c4=28 帧即此)。
    if (g_iWarningFlag2 == 100 && robot.y > 65 && robot.y < 115 && robot.x < 15 &&
        robots[5].position().distTo(robot.position()) < 12.0)
        positionCrawl(robot, target, robots[5], out);
}

// case 66/67：上/下协助直冲射门 — 忠实照搬旧版 charInterpret(21663-21810)。
// yOff=+30(66)/-30(67)。upSide=true(66)：ds1 条件不查 sign；false(67)：需 sign==1。
// shootsign/sign 为 case 内跨帧 static。theta 阈值瞄准点照搬。
static void roleAssistDirectShoot(int car, int role, const Pose2D& robot, Vec2 ball,
                                  const BallForecast& bf, double yOff, bool upSide,
                                  const std::array<Pose2D, 12>& robots, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleAssistDirectShoot");
    FIRA_RESETTABLE(int, shootsignUp, 0); FIRA_RESETTABLE(int, signUp, 0);                     // case66 static
    FIRA_RESETTABLE(int, shootsignDn, 0); FIRA_RESETTABLE(int, signDn, 0);                     // case67 static
    int& shootsign = upSide ? shootsignUp : shootsignDn;
    int& sign      = upSide ? signUp : signDn;
    const double distError = 2.0;
    const double NUMBERLAX = tun().assistLagX;   // [66/67][0]=35(站位基因L1); [1]=30 由调用点 yOff 传入
    Vec2 homept{220, 90};
    Vec2 pt{ball.x - NUMBERLAX, ball.y + yOff};
    if (pt.x < 45) pt.x = 45;
    double dx2 = homept.x - robot.x, dy2 = homept.y - robot.y;
    double theta = normalizeAngle2PI(std::atan2(dy2, dx2));
    Vec2 robotpt{robot.x, robot.y};
    LineEquation line_b2d = geo::lineFromTwoPoints(homept, robotpt);
    double ds  = geo::pointToLineDist(ball, line_b2d);
    double dx1 = ball.x - robot.x, dy1 = ball.y - robot.y;
    double ds1 = std::sqrt(dx1 * dx1 + dy1 * dy1);
    bool shootCond = upSide
        ? (ds1 < 40 && robot.y > ball.y + 5 && robot.x < ball.x - 5 && std::fabs(ds) < 10 &&
           (theta < PI / 12 || theta < 23 * PI / 12 || (11 * PI / 12 < theta && theta < 13 * PI / 12)))
        : (ds1 < 40 && sign == 1 && robot.y < ball.y - 5 && robot.x < ball.x - 5 && std::fabs(ds) < 10 &&
           (theta < PI / 12 || theta < 23 * PI / 12 || (11 * PI / 12 < theta && theta < 13 * PI / 12)));
    if (shootCond) {
        // shootCond 已含 robot.x<ball.x-5 + 共线 → 车在球后, poach 安全。gate-off 走原调用。
        if (tun().fixShoot > 0.5) poachTowardGoal(robot, ball, bf, out);
        else                          toPositionForShoot(robot, ball, 0, 100, out);
        shootsign = (bf.velocity < 0.7) ? 8 : 3;
    } else if (shootsign != 0) {
        if (tun().fixShoot > 0.5) poachTowardGoal(robot, ball, bf, out);
        else                          toPositionForShoot(robot, ball, 0, 100, out);
        shootsign--;
    } else {
        if (ball.x > 185 && 65 < ball.y && ball.y < 115) {
            if (upSide) { pt = {160, 120}; theta = -0.147 * PI; }
            else        { pt = {160, 60};  theta =  0.147 * PI; }
        }
        if (upSide) { if (pt.y > 175) pt.y = 175; }
        else        { if (pt.y < 7)   pt.y = 7; }
        outOfForbiddenZone(robot, pt);
        if (robot.position().distTo(pt) > distError) {
            toPositionN(robot, pt, 80, out);                        // 旧 21720/21796: ToPositionN(pt,80)
            std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots[i + 1];
            avoidSelfRobotsM(robot, tm, car - 1, pt, 60.0, out);    // 旧 21721/21797: AvoidSelfRobotsM(pt,60)
            avoidBall(robot, ball, pt, out);                       // 旧 21722/21798: AvoidBall(ball,pt)
        } else {
            turnToAnglePD(robot, theta, 0, out);
            if (theta < PI / 14 || theta < 27 * PI / 14 || (13 * PI / 14 < theta && theta < 15 * PI / 14))
                sign = 1;
        }
    }
    (void)sign;
}

// case 68：全场协助射门 — 忠实照搬旧版 charInterpret(21811-21957)。
// 【桩化】EndProcessFlag(末端处理标志)无真实源 → 传 0(=不做末端)。yanchi68=0 → 预测点=ball。
static void roleFullAssistShoot(int car, int role, const Pose2D& robot, Vec2 ball,
                                const BallForecast& bf,
                                const std::array<Pose2D, 12>& robots68, WheelVelocity& out) {
    ROLE_LOG(car, role, "roleFullAssistShoot");
    const double distError = 2.0;
    // ── v4进攻协同·68守下路/下角(2026-07-25, guardBallSide门控 + 进攻时机): 与
    // 33(上路)上下对称拉开——2辆(主射+68)时68占下路第二威胁, 3辆(+33)时上下双角
    // 都有人。覆盖下角撞墙射门得分点、天然分散不堆下角。球到下角就扎下角接二点/
    // 补射; 否则站球斜后下路(横向拉开, 纵深不太深)。门关/球在我方半场→走原逻辑。
    if (tun().guardBallSide > 0.5 && ball.x > 140.0) {
        // 留接应纵深(球后38, 能接二点)+ 只往下拉开——不跑去远端角落空站(实测拉角落
        // 丢接应致主射孤立、进球24→11)。与33(球后+上)上下分, 覆盖下路第二威胁。
        Vec2 t{std::clamp(ball.x - 38.0, 90.0, 195.0),
               std::clamp(ball.y - 32.0, 12.0, 88.0)};
        // 根因1+3+4 合并: 仅加 robot.x<ball.x-5(车在球门对侧/球后)守卫; 满足→poachTowardGoal
        // 顶向门(220,90)+BallForecast提前量+满力(穿透点在 poach 内)。不加共线判据: 顶向门
        // 由 poach 穿透点承担, 保留下角撞墙的重定向能力(审查: ds68<10 会误废撞墙补射)。
        // 不满足→落 else-if 的 toPositionN(t,88) 站位先绕到球后。
        if (robot.position().distTo(ball) < 22.0 && ball.x > 178.0 && ball.y < 95.0 &&
            robot.x < ball.x - 5.0) {
            poachTowardGoal(robot, ball, bf, out);           // 车在球后→顶向门+提前量满力补射
        } else if (robot.position().distTo(t) > distError) {
            toPositionN(robot, t, 88, out);
            std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots68[i + 1];
            avoidSelfRobotsM(robot, tm, car - 1, t, 70.0, out);
            avoidBall(robot, ball, t, out);
        } else {
            turnToPointPD(robot, ball, 0, out);              // 到位朝球等补射
        }
        return;
    }
    int ptflag = 0;
    Vec2 Target, homept{223, 90}, homept1{0, 90}, targetball, pt{220, 90}, homept2;
    if (ball.y > 100) homept.y = 100;
    if (ball.y < 80)  homept.y = 80;
    if (ball.y >= 110) homept1.y = 105;
    if (ball.y <= 70)  homept1.y = 75;
    if (ball.y > 150)      homept2 = {35, 130};
    else if (ball.y > 115) homept2 = {15, 115};
    else if (ball.y > 65)  homept2 = {0, 90};
    else if (ball.y > 30)  homept2 = {15, 65};
    else                   homept2 = {35, 50};
    double yanchi68 = 0;
    double bvangle = normalizeAngle2PI(bf.angle);
    targetball.x = bf.velocity * std::cos(bvangle) * yanchi68 + ball.x;
    targetball.y = bf.velocity * std::sin(bvangle) * yanchi68 + ball.y;
    double theta;
    if (targetball.x > 215) {
        theta = geo::lineAngle(homept2, targetball);
        Target.x = targetball.x - tun().assistShootDist;
        Target.y = targetball.y - std::tan(theta) * tun().assistShootDist;   // 旧 40(站位基因L1)
    } else if (targetball.x > 140) {
        theta = geo::lineAngle(homept2, targetball);
        Target.x = targetball.x - tun().assistShootDist;
        Target.y = targetball.y - std::tan(theta) * tun().assistShootDist;   // 旧 40(站位基因L1)
    } else if (targetball.x > 110) {
        pt = targetball;
        theta = geo::lineAngle(homept2, targetball);
        Target.x = targetball.x - tun().assistShootDist;
        Target.y = targetball.y - std::tan(theta) * tun().assistShootDist;   // 旧 40(站位基因L1)
        if (Target.x < 45) Target.x = 55;
    } else {
        ptflag = 1;
        pt = targetball;
        theta = geo::lineAngle(homept1, targetball);
        Target.x = targetball.x - tun().assistShootDistNear;
        Target.y = targetball.y - std::tan(theta) * tun().assistShootDistNear;   // 旧 32(站位基因L1)
        if (Target.x <= 45) {
            Target.x = 55;
            if (targetball.y > 135) {
                Target.x = targetball.x - 15; Target.y = targetball.y - 15;
                if (Target.y < 135) Target.y = 135;
            }
            if (targetball.y < 45) {
                Target.x = targetball.x - 15; Target.y = targetball.y + 15;
                if (Target.y > 45) Target.y = 45;
            }
        }
    }
    if (Target.y < 7)   Target.y = 7;
    if (Target.y > 173) Target.y = 173;
    if (!std::isfinite(Target.x) || !std::isfinite(Target.y)) { Target = ball; }   // tan 非有限护栏(极角 π/2)，正常输入不触发
    outOfForbiddenZone(robot, Target);
    if (robot.position().distTo(Target) > distError) {
        csToPosition68(robot, ball, Target, 60, 0, out);        // 桩：EndProcessFlag→0
        // v4门控·补自避让(2026-07-24 取证实锤: 68 站位在射门走廊上且角色内
        // 无任何 self-robot 避让="盲车", 与追球手/33 的解耦全靠对方单边避让)。
        if (tun().guardBallSide > 0.5 || tun().fixStable > 0.5) {
            std::array<Pose2D, 5> tm; for (int i = 0; i < 5; ++i) tm[i] = robots68[i + 1];
            avoidSelfRobotsM(robot, tm, car - 1, Target, 60.0, out);
        }
    } else {
        turnToAnglePD(robot, 0, 0, out);
        if (ptflag == 1) turnToPointPD(robot, ball, 0, out);
    }
}

void executeRole(int robotNo, int role,
                 const Pose2D& robot, Vec2 ball,
                 const std::array<Pose2D, 12>& robots,
                 const std::array<Vec2, 12>& opponents, int numOpp,
                 Vec2 roleTarget, int /*formation*/,
                 const GameConfig& config,
                 const BallForecast& ballForecast,
                 bool ballApproaching,
                 const std::array<Vec2, 7>& ballHist,
                 WheelVelocity& out) {

    double distToBall = robot.position().distTo(ball);
    (void)ballHist;  // 供带球历史趋势的 case（30/31 等）使用
    auto half = config.fieldHalf;

    // 叶子(boundPushBall 等)需要的 5 元队友/敌方数组（我方在 robots[1..5]，敌方在 opponents[1..5]）
    std::array<Pose2D, 5> teammates; for (int i = 0; i < 5; ++i) teammates[i] = robots[i + 1];
    std::array<Vec2, 5>   opps;      for (int i = 0; i < 5; ++i) opps[i] = opponents[i + 1];
    (void)teammates; (void)opps;

    switch (role) {

    // ══════════════════════════════════════════════════════════
    //  0: 静止 (stop)
    // ══════════════════════════════════════════════════════════
    case 0:
        out.left = out.right = 0;
        break;

    // ══════════════════════════════════════════════════════════
    //  1: 大范围防守 — 原 charInterpret case 1（非守门员！守门员是 case 12）
    //  站在球门前 x≈40，随球上下选高/低位；贴到球且球在我方半场则朝对方推球。
    // ══════════════════════════════════════════════════════════
    case 1:
        roleBoundPush(robotNo, role, robot, ball, ballForecast, teammates, opps, numOpp, out);
        break;

    // ══════════════════════════════════════════════════════════
    //  2: 撞墙射门 — 原 case 2
    // ══════════════════════════════════════════════════════════
    case 2:
        roleAntiWallShoot(robotNo, role, robot, ball, ballHist, ballForecast, teammates, opps, numOpp, ballApproaching, out);
        break;

    // ══════════════════════════════════════════════════════════
    //  3: 扫球 — 原 case 3
    // ══════════════════════════════════════════════════════════
    case 3:
        roleSweepBall(robotNo, role, robot, ball, robots, out, ballForecast);
        break;

    // ══════════════════════════════════════════════════════════
    //  4: 专职防守 — 原 case 4
    // ══════════════════════════════════════════════════════════
    case 4: roleDedicatedDefense(robotNo, role, robot, ball, ballForecast, ballApproaching, out); break;

    // ══════════════════════════════════════════════════════════
    //  5: 大禁区上垂直防守 — 原 case 5
    // ══════════════════════════════════════════════════════════
    case 5: roleBigVertGuardUp(robotNo, role, robot, ball, ballForecast, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  6: 大禁区下垂直防守 — 原 case 6
    // ══════════════════════════════════════════════════════════
    case 6: roleBigVertGuardDn(robotNo, role, robot, ball, ballForecast, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  7: 小禁区上半防守 — 原 case 7
    // ══════════════════════════════════════════════════════════
    case 7: roleSmallAreaTrackUp(robotNo, role, robot, ball, out); break;

    // ══════════════════════════════════════════════════════════
    //  8: 小禁区下半防守 — 原 case 8
    // ══════════════════════════════════════════════════════════
    case 8: roleSmallAreaTrackDn(robotNo, role, robot, ball, out); break;

    // ══════════════════════════════════════════════════════════
    //  9-10: 小禁区垂直防守 — 原 case 9-10
    // ══════════════════════════════════════════════════════════
    case 9:  roleSmallAreaVertUp(robotNo, role, robot, ball, robots, out); break;
    case 10: roleSmallAreaVertDn(robotNo, role, robot, ball, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  11: 直线射门 — 原 case 11 (主力进攻)
    // ══════════════════════════════════════════════════════════
    case 11: { // 直冲射门 — 忠实移植自旧版 DecisionMakingx.cpp line 19649-19845
        using namespace fira::geo;

        // ── 参数集中：旧版常量表（原则3），标注旧行号与原名 ──
        static constexpr double MOCA     = 0.0025;      // 旧 moca      line 4452
        static constexpr double DIZENG   = 2.865236;    // 旧 dizeng    line 4459
        static constexpr double QIUSUBI  = 42.0;        // 旧 qiusubi   line 4443
        static constexpr double DEC_X    = 140.0;       // 旧 decisiondata[11][0] line 19664
        static constexpr double DEC_Y    = 90.0;        // 旧 decisiondata[11][1] line 19665
        static constexpr double ZHICHONG[50] = {        // 旧 zhichong[0..49] line 4460-4508
            0, 0, 0, 0.042082, 0.042082, 0.084163, 0.084163, 0.269753, 0.497298,
            0.912934, 1.249995, 1.710257, 2.259753, 2.813427, 3.478908, 4.028876,
            4.791662, 5.554403, 6.220986, 6.976735, 7.806225, 8.699473, 9.544229,
            10.70727, 11.78994, 12.96350, 14.21360, 15.51326, 16.97170, 18.42579,
            19.92817, 21.64443, 23.31292, 25.02341, 26.90341, 28.78175, 30.74726,
            32.67629, 34.98494, 37.36318, 39.50234, 41.81746, 44.25980, 46.61902,
            49.07044, 51.52772, 54.36601, 56.66586, 59.35234, 62.21757
        };
        constexpr double EPS = 1e-9;

        // ── 跨帧全局：忠实保留初值 ──
        FIRA_RESETTABLE(int,  shootsign3, 0);              // 旧 shootsign3 初值 line 4450
        FIRA_RESETTABLE(int,  readyflag, 1);              // 旧 readyflag  初值 line 4449
        FIRA_RESETTABLE(Vec2, factpt, {DEC_X, DEC_Y}); // 旧 factpt 初值 {140,90} line 19656

        // ── down 桩化(近似)：旧由 oldBallPt[0/3/6].y 单调性判定 line 18475 → 用 ballHist 近似 ──
        int down = 0;
        if (ballHist[0].y > ballHist[3].y && ballHist[3].y > ballHist[6].y)      down = 1;
        else if (ballHist[0].y < ballHist[3].y && ballHist[3].y < ballHist[6].y) down = -1;

        Vec2 pt, goal, directionpt;
        directionpt.x = 220;  // 旧 400
        directionpt.y = 90;   // 旧 140
        int chongflag = 0; (void)chongflag;
        pt.x = DEC_X; pt.y = DEC_Y;

        LineEquation formu; formu.a = 0; formu.b = 1; formu.c = -90; // y=90（旧 -140）
        if (std::fabs(ballForecast.trajectory.b) > EPS)
            lineLineIntersection(ballForecast.trajectory, formu, goal);
        else { goal.x = ball.x; goal.y = 90; }

        double t, s1, s2;
        s1 = ball.distTo(goal);
        double Vt = MOCA * s1;
        double ybv = lineAngle(ballForecast.trajectory);
        ybv = normalizeAnglePI(ybv);
        ybv = std::fabs(ballForecast.velocity * std::sin(ybv));
        if (ybv < 0.35 && ball.y < factpt.y + 4.5 && ball.y > factpt.y - 4.5) { s1 = 0; chongflag = 1; }
        { double denom = (2.0 * ballForecast.velocity - Vt) / 2.0;
          t = (std::fabs(denom) > EPS) ? std::fabs(s1 / denom) : 0.0; }
        if (ballForecast.velocity < 0.18 && ball.y < factpt.y + 4.5 && ball.y > factpt.y - 4.5) {
            goal.x = ball.x; goal.y = 90; }

        if (readyflag == 1) {
            double robottheta = normalizeAngle2PI(robot.theta);
            if (robot.position().distTo(pt) <= 2 &&
                (robottheta <= (4.0/180.0)*PI || std::fabs(robottheta - PI) <= (4.0/180.0)*PI ||
                 2*PI - robottheta <= (4.0/180.0)*PI)) {
                readyflag = 0; factpt.x = robot.x; factpt.y = robot.y;
            }
        }

        int tt = (int)t;
        if (t <= 49) s2 = ZHICHONG[tt];
        else         s2 = ZHICHONG[49] + DIZENG * (t - 49);

        double distlimit, balltime, rbttime;
        balltime = (ballForecast.velocity > EPS) ? (1.875 / ballForecast.velocity) : 1e18;
        double dist, V;
        dist = robot.x - factpt.x;
        if (dist < 2.5)    V = 25;
        else if (dist < 3) V = 25 + 15 * (dist - 2.5);
        else               V = 32.5 + 30 * (dist - 3);
        if (V > 100) V = 100;
        V = V / QIUSUBI;
        rbttime = 4 / V;
        if (balltime < rbttime) distlimit = balltime * V; else distlimit = 4;
        if (ballForecast.velocity > 0.2) {
            double fuhao = normalizeAngle2PI(ballForecast.angle);
            if ((fuhao >= 3*PI/2 + PI/6 && fuhao <= 2*PI) || fuhao <= PI/3 + PI/18) distlimit = -distlimit;
        }

        // ── 直冲条件（照搬旧版括号/运算符优先级 line 19768）──
        if (goal.x < 220 && goal.x > 142 &&
            (   (ball.y < 95 && ball.y > 85) ||
                (ball.y < 150 && ball.y > 80 && down == 1 || ball.y > 30 && ball.y < 100 && down == -1)
                && pt.distTo(goal) > s2 - distlimit && readyflag == 0
                && robot.y < 95 && robot.y > 85)) {
            goal.x = 230;  // 旧 500
            double dist2, V2;
            dist2 = robot.x - factpt.x;
            if (dist2 < 2.5)    V2 = 25;
            else if (dist2 < 3) V2 = 25 + 15 * (dist2 - 2.5);
            else                V2 = 32.5 + 30 * (dist2 - 3);
            if (V2 > 100) V2 = 100;
            toPositionPD(robot, goal, V2, 0, out);
            shootsign3 = 5;
        } else {
            if (shootsign3 != 0) {
                goal.x = 230;
                double dist2, V2;
                dist2 = robot.x - factpt.x;
                if (dist2 < 2.5)    V2 = 25;
                else if (dist2 < 3) V2 = 25 + 15 * (dist2 - 2.5);
                else                V2 = 32.5 + 30 * (dist2 - 3);
                if (V2 > 100) V2 = 100;
                toPositionPD(robot, goal, V2, 0, out);
                shootsign3--;
            } else {
                if (robot.position().distTo(pt) > 3) {
                    readyflag = 1;
                    // 旧 19835: AvoidALLRobotsM(pt,70,0)（远）/ ToPositionPDchampion(pt,0,0)（近）
                    if (robot.position().distTo(pt) > 25)
                        avoidAllRobotsM(robot, teammates, robotNo - 1, opps, numOpp, pt, 70.0, 0.0, out);
                    else
                        toPositionPDChampion(robot, pt, 0, 0, out);
                } else {
                    turnToAnglePD(robot, 0, 0, out);
                }
            }
        }
        endProcessForHitMid(1, robot, directionpt, ball, out); // 旧 EndProcess_Forhit_mid(1,...)
        break;
    }

    // ══════════════════════════════════════════════════════════
    //  12: 守门员 (GoalieAction) — 原 charInterpret case 12，专职门将。
    //  formInterpret 固定给第 5 车分配角色 12。用完整守门员状态机。
    // ══════════════════════════════════════════════════════════
    case 12:
        // g_startTimer: 守点球窗口(timer∈(0,25))门将走抽签方向预站位, 常规恒 0
        runGoalkeeper(robot, ball, out, ballForecast, ballApproaching, config,
                      g_startTimer);
        break;

    // ══════════════════════════════════════════════════════════
    //  13-14: 边界球协攻 — 原 case 13-14
    // ══════════════════════════════════════════════════════════
    case 13: roleBoundAssist(robotNo, role, robot, ball,  30.0, out); break;
    case 14: roleBoundAssist(robotNo, role, robot, ball, -30.0, out); break;

    // ══════════════════════════════════════════════════════════
    //  15-16: 大禁区拦截 — 原 case 15-16
    // ══════════════════════════════════════════════════════════
    case 15: roleBigAreaGuardUp(robotNo, role, robot, ball, robots, out); break;
    case 16: roleBigAreaGuardDn(robotNo, role, robot, ball, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  17-19: 定点防守 — 原 case 17-19
    // ══════════════════════════════════════════════════════════
    case 17: roleFixedPointGuard(robotNo, role, robot, ball, robots, {30.0, 140.0}, 1, true,  out); break;
    case 18: roleFixedPointGuard(robotNo, role, robot, ball, robots, {45.0,  90.0}, 1, true,  out); break;
    case 19: roleFixedPointGuard(robotNo, role, robot, ball, robots, {30.0,  40.0}, 0, false, out); break;

    // ══════════════════════════════════════════════════════════
    //  20-21: 小禁区防守变体 — 原 case 20-21
    // ══════════════════════════════════════════════════════════
    case 20: roleSmallVertGuard(robotNo, role, robot, ball, decision_data::smallVertUp::y, decision_data::smallVertUp::xMin,  1, false, robots, out); break;
    case 21: roleSmallVertGuard(robotNo, role, robot, ball, decision_data::smallVertDn::y, decision_data::smallVertDn::xMin, -1, true,  robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  22-27: 大禁区防守变体 — 原 case 22,27
    // ══════════════════════════════════════════════════════════
    case 22: roleBigVertGuardDn2(robotNo, role, robot, ball, robotNo, robots, out); break;
    case 27: roleBigVertGuardUp2(robotNo, role, robot, ball, robotNo, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  23-24: 小禁区专职防守 — 原 case 23-24
    // ══════════════════════════════════════════════════════════
    case 23: roleAuxDefense(robotNo, role, robot, ball, ballForecast, ballApproaching, robots, out); break;
    case 24: roleAuxDefense2(robotNo, role, robot, ball, out); break;

    // ══════════════════════════════════════════════════════════
    //  25-29: 定位点 — 原 case 25,28,29
    // ══════════════════════════════════════════════════════════
    case 25: roleFixedPointGuard(robotNo, role, robot, ball, robots, {50.0, 90.0}, 1, false, out); break;
    case 26: csClearBall(robot, ball, out); break;  // 原 case 26(line 20538): 整体即 CS_ClearBall()
    case 28: roleCornerWait(robotNo, role, robot, ball, {40.0,  50.0}, 0.1 * PI, 65.0, out); break;
    case 29: roleCornerWait(robotNo, role, robot, ball, {40.0, 130.0}, 0.9 * PI, 55.0, out); break;

    // ══════════════════════════════════════════════════════════
    //  30-31: 斜线射门 — 原 case 30-31
    // ══════════════════════════════════════════════════════════
    case 30: roleDiagShootUp(robotNo, role, robot, ball, ballForecast, ballHist, robots, opponents, out); break;
    case 31: roleDiagShootDn(robotNo, role, robot, ball, ballForecast, ballHist, robots, opponents, out); break;

    // ══════════════════════════════════════════════════════════
    //  32-33: 全面防守 — 原 case 32-33
    // ══════════════════════════════════════════════════════════
    case 32: roleFullback(robotNo, role, robot, ball, robotNo, robots, opponents, ballForecast, ballApproaching, out); break;
    case 33: roleHelpFullback(robotNo, role, robot, ball, robots, opponents, ballForecast, out); break;

    // ══════════════════════════════════════════════════════════
    //  38: 中间拦截 — 原 case 38
    // ══════════════════════════════════════════════════════════
    case 38: roleMidChase(robotNo, role, robot, ball, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  39-46: 测试/特殊运动 — 原 case 39-46
    // ══════════════════════════════════════════════════════════
    // 我方开球(原版 case 39/40, STARTTIME=8): 39 号开球手贴球顺时针转(左+40/右-40)
    // 把球拨向本方, timer<8 后停; 40 号接球手 timer<8 原地等, 之后全速冲出接球。
    // 2026-09-22 修正: 此前移植成 39 恒 turn(40)(=左-40/右+40, 方向反且不停)、
    // 40 从第1帧就冲(仿真与原版逐帧对照实锤)。计时按 25Hz 折算, 真机高节拍下
    // 拨球物理时长与原版一致(否则 90Hz 下只转 0.08s)。
    case 39:
        if (g_startTime25 < 8.0) { out.left = 40.0; out.right = -40.0; }
        else                     { out.left = 0.0;  out.right = 0.0; }
        break;
    case 40: {
        // 冲刺方向按车头实际朝向取正/倒开, 恒朝对方球门(+x): 归位末段的转向(原版
        // TurnToAnglePD 象限逻辑)把朝向 0 与 π 视为等价, 车可能车尾朝前停下, 原版
        // 盲冲 +120 会冲回本方半场(仿真实锤冲进本方门区)。车体前后对称, 倒开等效。
        const double dir = (std::cos(robot.theta) >= 0.0) ? 1.0 : -1.0;
        if (g_startTime25 < 8.0) out.left = out.right = 0.0;
        else                     out.left = out.right = 120.0 * dir;
        break;
    }
    case 41:   // 点球主罚(原版: 盲直走90/90→正撞门线中央的门将, 实测转化2/8)
        if (tun().fixSetpiece > 0.5) {
            // 修(2026-07-27 两段式): ①未到球后→csApproach绕到球后; ②已在球后且够近
            // →全速穿球怼向门将另一侧的角(逐帧看门将当前y, 它追哪边就打另一边)。
            // 慢推带球怼不开贴线追踪的门将, 必须爆发击球让球速>门将横移。
            std::array<Vec2, 5> opp5w;
            for (int i = 0; i < 5; ++i) opp5w[i] = opponents[i + 1];
            Vec2 gk41 = identifyOppGoalie(opp5w, numOpp);
            const double aimY = (gk41.y > 90.0) ? 74.0 : 106.0;
            const bool behind41 = robot.x < ball.x - 2.0 &&
                                  robot.position().distTo(ball) < 25.0;
            if (robot.x > 196.0) {
                out.left = out.right = 0.0;   // 门区线前急停(进攻车入门区=判门球), 球带速自己飞
            } else if (behind41) {
                toPositionForShoot(robot, Vec2{224.0, aimY}, 0, 100, out);  // 全速穿球打角
            } else {
                csApproach(robot, ball, Vec2{224.0, aimY}, 0.0, 2, out, gk41, ballForecast);
            }
            if (std::getenv("FIRA_DBG_PK"))
                std::fprintf(stderr, "[PK41] car%d rb(%.0f,%.0f) ball(%.0f,%.0f) gk(%.0f,%.0f) aimY=%.0f behind=%d out(%.0f,%.0f)\n",
                             robotNo, robot.x, robot.y, ball.x, ball.y, gk41.x, gk41.y, aimY, (int)behind41, out.left, out.right);
        } else {
            out.left = out.right = 90.0;   // 向前直走(逐位原版)
        }
        break;
    case 42: turnToAnglePD(robot, PI/15.0, 0, out); break;  // 快速转身
    case 43: out.left = 16; out.right = 10; break;    // 右拐弧线
    case 44: out.left = 10; out.right = 16; break;    // 左拐弧线
    case 46: out.left = out.right = 70.0; break;      // 延时直走

    // ══════════════════════════════════════════════════════════
    //  47-48: 大禁区跟踪 — 原 case 47-48
    // ══════════════════════════════════════════════════════════
    case 47: roleBigAreaTrackUp(robotNo, role, robot, ball, ballForecast, out); break;
    case 48: roleBigAreaTrackLow(robotNo, role, robot, ball, ballForecast, out); break;

    // ══════════════════════════════════════════════════════════
    //  50: 对方球门附近定位 — 原 case 50
    // ══════════════════════════════════════════════════════════
    case 50: roleOppGoalStation(robotNo, role, robot, ball, ballForecast, out); break;

    // ══════════════════════════════════════════════════════════
    //  60: 全场协攻 — 原 case 60
    // ══════════════════════════════════════════════════════════
    case 60: roleFullAssist(robotNo, role, robot, ball, ballForecast, ballApproaching, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  61: 中场攻防 (5-5) — 原 case 61
    // ══════════════════════════════════════════════════════════
    case 61:  // 原 case 61(line 21587): 整体即 MidActAndDefend()
        midActAndDefend(robot, ball, out, ballForecast, ballHist);
        break;

    // ══════════════════════════════════════════════════════════
    //  62-63: 上下协防 — 原 case 62-63
    // ══════════════════════════════════════════════════════════
    case 62: roleFlankAssist(robotNo, role, robot, ball,  35.0, 60.0, robots, out); break;
    case 63: roleFlankAssist(robotNo, role, robot, ball, -35.0, 70.0, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  64-65: 冲刺 — 原 case 64-65
    // ══════════════════════════════════════════════════════════
    case 64: out.left = out.right = 90.0; break;
    case 65: out.left = out.right = 100.0; break;

    // ══════════════════════════════════════════════════════════
    //  66-67: 协防直线射门 — 原 case 66-67
    // ══════════════════════════════════════════════════════════
    case 66: roleAssistDirectShoot(robotNo, role, robot, ball, ballForecast,  tun().assistLagY, true,  robots, out); break;
    case 67: roleAssistDirectShoot(robotNo, role, robot, ball, ballForecast, -tun().assistLagY, false, robots, out); break;

    // ══════════════════════════════════════════════════════════
    //  68: 全场协攻新 — 原 case 68
    // ══════════════════════════════════════════════════════════
    case 68:
        roleFullAssistShoot(robotNo, role, robot, ball, ballForecast, robots, out);
        break;

    // ══════════════════════════════════════════════════════════
    //  201-208: 测试/诊断模式
    // ══════════════════════════════════════════════════════════
    case 201: turn(30.0, out); break;
    case 202: out.left = out.right = 0; break;  // friction measurement
    case 203: toPositionPD(robot, {180.0, 90.0}, 50.0, 20.0, out); break;
    case 204: toPositionPD(robot, ball, 50.0, 20.0, out); break;
    case 205: driveCircle(40.0, 30.0, out); break;
    case 206: case 207: {
        Vec2 predicted = (role == 207) ? Vec2{ball.x + 20, ball.y + 10} : ball;
        toPositionPD(robot, predicted, 50.0, 20.0, out);
        break;
    }
    case 208: toPositionPD(robot, {160.0, 90.0}, 50.0, 20.0, out); break;

    // ══════════════════════════════════════════════════════════
    //  default: 停止
    // ══════════════════════════════════════════════════════════
    default:
        out.left = out.right = 0;
        break;
    }

    // ── 避障 ──
    // 【结构性修复】删除旧的"每 case 之后无条件 avoidAll"。旧版 charInterpret 是各
    // case 内联、选择性调不同 Avoid*(见各 roleXxx 内的旧行号注释)，而非统一全局避障。
    // 无条件 avoidAll 会覆盖每个 case 本该有的运动输出(frame_diff 实测轮速一致率因此
    // 从 ~21% 掉到 ~16%)。选择性内联避障按 case 逐个接入(依赖避障原语先修正)。
    (void)roleTarget;
}

// ═══════════════════════════════════════════════════════════════
//  中前卫攻防 — 原 MidActAndDefend() line 24897-24966. 逐行忠实移植。
//  桩化：ballCharacter.Formu→bf.trajectory;.velocity→bf.velocity;oldBallPt→ballHist。
//  默认参数下 trajectory.b==0→isStop=true、ballHist 全0→isBack=false、velocity=0。
// ═══════════════════════════════════════════════════════════════
void midActAndDefend(const Pose2D& robot, Vec2 ball, WheelVelocity& out,
                     const BallForecast& bf,
                     const std::array<Vec2, 7>& ballHist) {
    Vec2 targetPt, crossPt, homePt;
    double speed = 60.0, detx = 0.0, dety = 0.0;
    bool isUp, isBack, isStop;
    homePt.x = 125.0; homePt.y = 90.0;
    isUp   = (ball.y > 90.0);
    isBack = (ballHist[0].x > ballHist[3].x && ballHist[3].x > ballHist[6].x);
    isStop = (bf.trajectory.b == 0.0);
    double theta = normalizeAngle2PI(robot.theta);
    targetPt = homePt; crossPt = homePt;
    if (ball.x > 125.0) {
        if (isBack) {
            if (bf.trajectory.b != 0.0)   // NaN护栏
                crossPt.y = -(bf.trajectory.a * (field::G_OFFSET + 127.0) + bf.trajectory.c) / bf.trajectory.b;
            else crossPt.y = ball.y;
            targetPt.y = ball.y;
            if (!isStop) targetPt.y = crossPt.y;
            if (isUp) { if (targetPt.y > 175.0) targetPt.y = 175.0; else if (targetPt.y < 90.0) targetPt.y = 90.0; }
            else      { if (targetPt.y > 90.0)  targetPt.y = 90.0;  else if (targetPt.y < 5.0)  targetPt.y = 5.0;  }
        } else {
            targetPt.y = ball.y;
        }
        toPositionPDGoal(robot, targetPt, speed, bf.velocity, out);
        detx = targetPt.x - robot.x; dety = targetPt.y - robot.y;
        if ((detx * detx + dety * dety) <= 3.0 * 3.0) {
            if (theta < PI) turnToAnglePD(robot, PI / 2.0, 0, out);
            else            turnToAnglePD(robot, 3.0 * PI / 2.0, 0, out);
        }
    }
}

} // namespace fira::strategy
