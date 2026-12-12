/// @file Shooting.cpp
/// @brief 射门模块实现 — 移植 DecisionMakingx.cpp
/// @date 2026-07-06 / 2026-07-07 复核
///
/// 2026-07-07 复核：只有 curveShoot()（原 CS_CurveShoot line 27869）和
/// endProcess()（原 EndProcess line 3067-3321）是逐行核对过老版本源码的
/// 忠实移植；其余函数是之前另起炉灶写的简化版，看起来像但没有逐行核对，
/// 详见 Shooting.hpp 顶部的完整清单。

#include "Shooting.hpp"
#include <algorithm>
#include "Tunables.hpp"
#include "MotionControl.hpp"
#include "core/Geometry.hpp"
#include <cmath>

namespace fira::strategy {

using namespace field;

namespace {

/// 原 CDecisionMakingx::Getpt2ptAngle() line 23067 — a→b 连线相对 X 轴的夹角
double pt2ptAngle(Vec2 a, Vec2 b) {
    return normalizeAngle2PI(std::atan2(b.y - a.y, b.x - a.x));
}

/// 老版本 `qiusubi` 成员变量（DecisionMakingx.cpp line 4443: `qiusubi = 42;`）
/// 球速→机器人前置量的换算系数，射门/末端处理里多处用到。
constexpr double kQiuSuBi = 42.0;

} // namespace

// ═══════════════════════════════════════════════════════════════
//  EndProcessFlag 全局镜像 —— 忠实复现老版 CDecisionMakingx::EndProcessFlag
//  ============
//  老版是一个运动层成员全局标志：当前处理的这辆车是否正在做"末端射门"动作
//  （贴球对齐 / 直线踢击）。老版在 EndProcess / New_EndProcess /
//  EndProcess_Forhit_mid 的函数开头置 0、在各"正在末端踢"分支置 1，随后
//  charPerformance() 评分时读它来锁死当前射手（result*=0.5，防中途换人）。
//  新架构无该运动层全局，这里用一个 TU 级变量原样承载：上述三个末端函数在
//  忠实的同一批分支里写它；StrategyEngine 每车执行角色后用 lastEndProcessFlag()
//  读走、按车存一帧，供下一帧 RoleAllocator 评分读取。
static int g_endProcessFlag = 0;

int  lastEndProcessFlag()  { return g_endProcessFlag; }
void resetEndProcessFlag() { g_endProcessFlag = 0; }

// ── 射门末端/接近函数的跨帧 static 集中承载 ──
// 老版这些是函数内 static；新版 hoist 到此结构，便于【隔离测试】把它们复位到
// "刚上电"状态（micro-table 探针逐点独立、与旧版 probeRole 的 reset() 对齐）。
// 每个末端函数把原 `static X x=v;` 改成 `X& x = g_ss.field;`，行为不变、可复位。
namespace {
struct ShootStatics {
    int    mid1_k        = 0;    // midShoot1 目标选择帧计数
    int    ep_time       = 0;    // endProcess 蓄力计数
    int    nep_time      = 0;    // newEndProcess 蓄力计数
    int    nep_endtimes  = 10;   // newEndProcess 收尾计数
    double nep_V         = 0.0;  // newEndProcess endprocessV
    Vec2   nep_pos       {0.0, 0.0};
    int    ephm_time     = 0;    // endProcessForHitMid 蓄力计数
    int    ephm_endtimes = 15;
    int    cs_m          = 0;    // curveShoot 盲冲标记
    int    nep_calls     = 0;    // 诊断: newEndProcess 累计调用数
};
ShootStatics g_ss;
} // namespace
void resetShootStatics() { g_ss = ShootStatics{}; }
// 上下文注册: 射门族跨帧全局(StrategyCtx 用)
bool registerCtxVar(void* p, decltype(sizeof(int)) n);   // 声明见 StrategyContext
void registerShootingCtxVars() {
    registerCtxVar(&g_endProcessFlag, sizeof(g_endProcessFlag));
    registerCtxVar(&g_ss, sizeof(g_ss));
}
int  dbgNepCalls()      { return g_ss.nep_calls; }
int  dbgNepTime()       { return g_ss.nep_time; }

// ═══════════════════════════════════════════════════════════════
//  射门目标选择
// ═══════════════════════════════════════════════════════════════

Vec2 selectShootTarget(Vec2 ball, FieldHalf half) {
    // fixShoot(2026-07-27 真机实锤"老是带到门框外沿"): 原版瞄门柱本身(70/110零余量),
    // 任何2-3cm带球漂移即出框。收进门内8cm(78/102)——仍远离站中的门将, 但吃得住执行误差。
    const double yLo = tun().fixShoot > 0.5 ? GOAL_Y_MIN + 8.0 : GOAL_Y_MIN;
    const double yHi = tun().fixShoot > 0.5 ? GOAL_Y_MAX - 8.0 : GOAL_Y_MAX;
    if (half == FieldHalf::Right) {
        return {GOAL_LINE_X, ball.y > CENTER_Y ? yLo : yHi};
    } else {
        return {wallright, ball.y > CENTER_Y ? yLo : yHi};
    }
}

Vec2 selectShootTargetSmart(const Pose2D& robot, Vec2 /*ball*/,
                            const std::array<Vec2, 5>& oppRobots,
                            int numOpponents, double oppGoalieY) {
    // 原 choosebestpt()：三条参考线都从机器人出发，不是从球出发。
    Vec2 robotpt = robot.position();
    const double smY = tun().fixShoot > 0.5 ? 8.0 : 0.0;   // 上下候选点同收8cm(同上)
    Vec2 targetpt{220.0, 90.0}, targetpt1{220.0, 110.0 - smY}, targetpt2{220.0, 70.0 + smY};
    LineEquation line  = geo::lineFromTwoPoints(robotpt, targetpt);
    LineEquation line1 = geo::lineFromTwoPoints(robotpt, targetpt1);
    LineEquation line2 = geo::lineFromTwoPoints(robotpt, targetpt2);

    int sign1 = 0, sign2 = 0;
    for (int i = 0; i < numOpponents && i < 5; ++i) {
        const Vec2& opp = oppRobots[i];
        if (opp.x < 180.0) continue;
        if ((line1.a * opp.x + line1.b * opp.y) < -line1.c &&
            (line.a  * opp.x + line.b  * opp.y) >= -line.c) {
            ++sign1;  // 落在"上边界线以下、中线以上"——上半区
        }
        if ((line2.a * opp.x + line2.b * opp.y) > -line2.c &&
            (line.a  * opp.x + line.b  * opp.y) <= -line.c) {
            ++sign2;  // 落在"下边界线以上、中线以下"——下半区
        }
    }

    Vec2 directpt{224.0, 90.0};
    if (sign1 < sign2)      directpt.y = 100.0;
    else if (sign1 > sign2) directpt.y = 80.0;
    else                     directpt.y = (oppGoalieY >= 90.0) ? 80.0 : 100.0;
    return directpt;
}

// 原 Startx() line 14603-14611 —— 对方门将识别，逐行照搬。
Vec2 identifyOppGoalie(const std::array<Vec2, 5>& oppRobots, int numOpp) {
    Vec2 goalie{150.0, 0.0};   // 旧 OpponentGoalKeeper 初值
    for (int i = 0; i < numOpp && i < 5; ++i) {
        const Vec2& o = oppRobots[i];
        if (o.x > 205.0 && o.x < 225.0 && o.y < 115.0 && o.y > 65.0)
            goalie = o;        // 多命中取最后一个（同旧版循环覆盖）
    }
    return goalie;
}

// ═══════════════════════════════════════════════════════════════
//  曲线射门 — 原 CS_CurveShoot() line 27869
//  ============
//  1. 计算球→目标方向线，机器人→球方向线
//  2. 取中垂线交点作为圆弧圆心
//  3. 以弧线接近球，到位后直线射门
// ═══════════════════════════════════════════════════════════════
void curveShoot(const Pose2D& robot, Vec2 ball, Vec2 shootTarget,
                bool endProcess, WheelVelocity& out,
                const BallForecast& ballForecast, int clockTrend) {
    Vec2 csRobot = robot.position();
    double distToBall = csRobot.distTo(ball);

    // ── 接近速度：近距离恒速，远距离随距离线性增长 ──
    double samespeed = (distToBall <= 20.0) ? 68.0 : (0.5 * distToBall + 58.0);

    // ── 球→目标方向线，用于后续求圆弧圆心 ──
    LineEquation lineB2D = geo::lineFromTwoPoints(ball, shootTarget);

    // ── 求圆弧圆心：以"球→机器人"和"球→目标"夹角的偏移方向，
    //    在机器人所在点画一条射线，与 lineB2D 的交点即为圆心 ──
    double angle  = pt2ptAngle(ball, shootTarget);   // 球→目标 方向角
    double angle1 = pt2ptAngle(csRobot, ball);       // 机器人→球 方向角
    angle = normalizeAngle2PI(angle - angle1);
    if (angle > PI) angle = 2.0 * PI - angle;
    double angle2 = angle - PI / 9.0;

    double disiredAngle;
    if (angle2 > 0.0) {
        double angle3;
        // 判断机器人在 lineB2D 的哪一侧，决定往哪个方向偏移夹角
        double lineYAtRobotX = (lineB2D.b != 0.0)
            ? (-lineB2D.a * csRobot.x - lineB2D.c) / lineB2D.b
            : csRobot.y;
        if (csRobot.y < lineYAtRobotX) angle3 = angle1 + angle2;
        else                           angle3 = angle1 - angle2;

        LineEquation lineM2C = geo::lineFromPointAngle(csRobot, angle3);
        Vec2 csCirclePt;
        geo::lineLineIntersection(lineM2C, lineB2D, csCirclePt);
        disiredAngle = std::atan2(csCirclePt.y - robot.y, csCirclePt.x - robot.x);
    } else {
        disiredAngle = pt2ptAngle(csRobot, shootTarget);
    }

    // ── 速度基准 ka：靠近球时降速，endProcess 模式下额外保证不低于球速 ──
    double ka = samespeed;
    if (endProcess) {
        if (distToBall < 35.0) ka = ka * (distToBall / 40.0) + 10.0;
        else                   ka = samespeed;
        if (ka < ballForecast.velocity * kQiuSuBi + 12.0 && distToBall < 10.0)
            ka = ballForecast.velocity * kQiuSuBi + 12.0;
    }

    // ── 球速向量补偿：球在运动时，把期望朝向和球的运动方向做向量合成 ──
    if (ballForecast.velocity > 0.1) {
        double ballAngle = normalizeAngle2PI(ballForecast.angle);
        double k1 = ballForecast.velocity * kQiuSuBi * std::cos(ballAngle) + ka * std::cos(disiredAngle);
        double k2 = ballForecast.velocity * kQiuSuBi * std::sin(ballAngle) + ka * std::sin(disiredAngle);
        disiredAngle = normalizeAngle2PI(std::atan2(k2, k1));
        ka = std::sqrt(k1 * k1 + k2 * k2);
        if (ka > 140.0) ka = 140.0;
    }

    // ── 四象限 PD：按角度误差所在象限选择加减速方向 ──
    double robotAngle = normalizeAngle2PI(robot.theta);
    double angleE = normalizeAngle2PI(robotAngle - disiredAngle);
    double kp4new = 15.0;
    double la = 0.5 * PI;
    double speedE;

    if (angleE <= PI / 2.0) {
        speedE = kp4new * angleE;
        samespeed = (std::fabs(angleE) > la) ? 0.0 : ka * (la - std::fabs(angleE)) / la;
        out.left  = samespeed + speedE / 2.0;
        out.right = samespeed - speedE / 2.0;
    } else if (angleE <= PI) {
        speedE = kp4new * (PI - angleE);
        samespeed = (std::fabs(PI - angleE) > la) ? 0.0 : ka * (la - std::fabs(PI - angleE)) / la;
        out.left  = -(samespeed + speedE / 2.0);
        out.right = -(samespeed - speedE / 2.0);
    } else if (angleE < 1.5 * PI) {
        speedE = kp4new * (angleE - PI);
        samespeed = (std::fabs(angleE - PI) > la) ? 0.0 : ka * (la - std::fabs(angleE - PI)) / la;
        out.left  = -(samespeed - speedE / 2.0);
        out.right = -(samespeed + speedE / 2.0);
    } else {
        speedE = kp4new * (2.0 * PI - angleE);
        samespeed = (std::fabs(2.0 * PI - angleE) > la) ? 0.0 : ka * (la - std::fabs(2.0 * PI - angleE)) / la;
        out.left  = samespeed - speedE / 2.0;
        out.right = samespeed + speedE / 2.0;
    }

    // ── 收尾：贴近球时的最后微调转向 + (endProcess时)末端处理 ──
    newQuickCurve(robot, ball, out, ballForecast, clockTrend);
    if (endProcess) {
        newEndProcess(robot, shootTarget, ball, /*flag=*/1, {}, 0, out, ballForecast);  // ★传真球速(此前丢)
    }
}

// ═══════════════════════════════════════════════════════════════
//  带球速预测的曲线射门 — 原 CS_CurveShootfball() line 27653
//  ============
//  考虑球速对接近路径的影响——球速越快，提前量越大
// ═══════════════════════════════════════════════════════════════
void curveShootForecast(const Pose2D& robot, Vec2 ball,
                        Vec2 fball, Vec2 directionPt,
                        int /*hitwall*/, WheelVelocity& out,
                        int ifEndProcess, const BallForecast& ballForecast,
                        int clockTrend) {
    // 老版本 v_xishu（备战时给 CS_ToPositionNew 的速度系数）/ vx（防打滑限速）
    constexpr double kVXishu = 1.2;
    constexpr double kVx = 385.0;

    Vec2 csRobot = robot.position();
    double dist = csRobot.distTo(fball);
    double samespeed = (dist <= 35.0) ? 68.0 : (0.5 * dist + 50.5);
    samespeed *= kVXishu;

    // ── 圆弧圆心：球→机器人的中垂线，与球→目标线的交点 ──
    Vec2 csMiddle{(csRobot.x + ball.x) / 2.0, (csRobot.y + ball.y) / 2.0};
    LineEquation lineB2D = geo::lineFromTwoPoints(ball, directionPt);
    LineEquation lineB2R = geo::lineFromTwoPoints(ball, csRobot);
    Vec2 csTempt;
    LineEquation lineM2C = geo::perpendicularLine(csMiddle, lineB2R, csTempt);
    Vec2 csCirclePt;
    geo::lineLineIntersection(lineM2C, lineB2D, csCirclePt);
    double disiredAngle = std::atan2(csCirclePt.y - robot.y, csCirclePt.x - robot.x);

    // ── 贴近且基本对准目标方向时，直接瞄准 directionPt（跳过圆弧）──
    double d1 = csRobot.distTo(ball);
    double d2 = std::fabs(d1 * std::sin(robot.theta - pt2ptAngle(csRobot, ball)));
    double angle = normalizeAngle2PI(robot.theta - pt2ptAngle(csRobot, directionPt));
    if (angle > PI) angle = 2.0 * PI - angle;
    if (angle < 0.2 * PI && d1 < 12.0 && d2 < 3.5) {
        disiredAngle = pt2ptAngle(csRobot, directionPt);
    }

    double ka = samespeed;

    // ── endProcess 模式下的近距离速度精细化（38 作为软下限/软上限）──
    if (ifEndProcess >= 0) {
        if (dist < 35.0) {
            ka = ka * (dist / 40.0) + 10.0;
            ka = std::max(38.0, ka);
        } else {
            ka = samespeed;
        }
        if (ka < ballForecast.velocity * kQiuSuBi + 10.0 && dist < 10.0) {
            ka = ballForecast.velocity * kQiuSuBi + 10.0;
            ka = std::min(38.0, ka);
        }
    }

    // ── 球速向量补偿：注意这里的系数是固定的 25，不是 CS_CurveShoot 用的
    //    qiusubi(42) —— 老版本两处就是不同的常量，原样保留这个差异 ──
    if (ballForecast.velocity > 0.1) {
        double ballAngle = normalizeAngle2PI(ballForecast.angle);
        double k1 = ballForecast.velocity * 25.0 * std::cos(ballAngle) + ka * std::cos(disiredAngle);
        double k2 = ballForecast.velocity * 25.0 * std::sin(ballAngle) + ka * std::sin(disiredAngle);
        disiredAngle = normalizeAngle2PI(std::atan2(k2, k1));
        ka = std::sqrt(k1 * k1 + k2 * k2);
        if (ka > 72.0) ka = 72.0;
    }

    double robotAngle = normalizeAngle2PI(robot.theta);
    double angleE = normalizeAngle2PI(robotAngle - disiredAngle);

    // ── kp4new：角度误差接近象限边界(±30°内)时动态放大，否则用默认 15 ──
    double kp4new = 15.0;
    double distFromBoundary =
        (angleE <= PI / 2.0)       ? std::fabs(angleE) :
        (angleE <= PI)             ? std::fabs(PI - angleE) :
        (angleE < 1.5 * PI)        ? std::fabs(angleE - PI) :
                                      std::fabs(2.0 * PI - angleE);
    if (distFromBoundary < PI / 6.0) {
        kp4new = std::max(10.0, (90.0 / PI) * distFromBoundary);
    }

    double la = 0.5 * PI;
    double speedE;
    auto applySlipLimit = [&](double ss) {
        if (ss * speedE / 2.0 > kVx) speedE = (kVx / ss) * 2.0;
    };

    if (angleE <= PI / 2.0) {
        speedE = kp4new * angleE;
        samespeed = (std::fabs(angleE) > la) ? 0.0 : ka * (la - std::fabs(angleE)) / la;
        applySlipLimit(samespeed);
        out.left  = samespeed + speedE / 2.0;
        out.right = samespeed - speedE / 2.0;
    } else if (angleE <= PI) {
        speedE = kp4new * (PI - angleE);
        samespeed = (std::fabs(PI - angleE) > la) ? 0.0 : ka * (la - std::fabs(PI - angleE)) / la;
        applySlipLimit(samespeed);
        out.left  = -(samespeed + speedE / 2.0);
        out.right = -(samespeed - speedE / 2.0);
    } else if (angleE < 1.5 * PI) {
        speedE = kp4new * (angleE - PI);
        samespeed = (std::fabs(angleE - PI) > la) ? 0.0 : ka * (la - std::fabs(angleE - PI)) / la;
        applySlipLimit(samespeed);
        out.left  = -(samespeed - speedE / 2.0);
        out.right = -(samespeed + speedE / 2.0);
    } else {
        speedE = kp4new * (2.0 * PI - angleE);
        samespeed = (std::fabs(2.0 * PI - angleE) > la) ? 0.0 : ka * (la - std::fabs(2.0 * PI - angleE)) / la;
        applySlipLimit(samespeed);
        out.left  = samespeed - speedE / 2.0;
        out.right = samespeed + speedE / 2.0;
    }

    // ── 收尾：贴近球时的最后微调转向 + (ifEndProcess!=0时)末端处理 ──
    newQuickCurve(robot, ball, out, ballForecast, clockTrend);
    if (ifEndProcess != 0) {
        newEndProcess(robot, directionPt, ball, /*flag=*/1, {}, 0, out, ballForecast);  // ★传真球速(此前丢)
    }
}

// ═══════════════════════════════════════════════════════════════
//  中路射门 — 原 Vect_MidShoot() line 2353 —— 死代码，见 .hpp 注释，
//  以下仍是简化版占位，未改动。
// ═══════════════════════════════════════════════════════════════
// 忠实移植 Vect_MidShoot (DecisionMakingx.cpp line 2353)。
// 老版签名 (robot*, ball&, pSpeed) 无 directionpt；沿用现有 midShoot 签名，
// shootTarget 未用（老版从常量/球门推目标）。
// 注：老版此函数整块被 /* ... */ 注释包裹（死代码），此处仍按任务要求忠实还原。
// 桩化：AvoidPt2Pt(...) 新版无对应避障原语 → 退化为 moveToPoint，待接入。
void midShoot(const Pose2D& robot, Vec2 ball, Vec2 shootTarget,
              WheelVelocity& out) {
    (void)shootTarget;
    constexpr int NOCLOCK = 0;   // 原 Globe.h #define NOCLOCK 0

    Vec2 goal{RGATE_X + 1, RGATE_Y};
    (void)goal;
    Vec2 top_goalcorner{wallright, GATE_UP_LINE};
    Vec2 down_goalcorner{wallright, GATE_DN_LINE};

    if (robot.x < ball.x - 5 && robot.x < wallright - 3) {   // line 2371
        double dx = ball.x - robot.x, dy = ball.y - robot.y;
        double thetaR2Ball = normalizeAngle2PI(std::atan2(dy, dx));
        thetaR2Ball -= PI;
        if (thetaR2Ball < 0) thetaR2Ball += 2*PI;

        dx = top_goalcorner.x - robot.x; dy = top_goalcorner.y - robot.y;
        double thetaR2goal1 = normalizeAngle2PI(std::atan2(dy, dx));
        thetaR2goal1 -= PI;
        if (thetaR2goal1 < 0) thetaR2goal1 += 2*PI;

        dx = down_goalcorner.x - robot.x; dy = down_goalcorner.y - robot.y;
        double thetaR2goal2 = normalizeAngle2PI(std::atan2(dy, dx));
        thetaR2goal2 -= PI;
        if (thetaR2goal2 < 0) thetaR2goal2 += 2*PI;

        if (thetaR2Ball > thetaR2goal2 && thetaR2Ball < thetaR2goal1) {
            Vec2 target{ball.x, ball.y};
            double theta = normalizeAngle2PI(robot.theta);
            theta -= thetaR2Ball;
            if (theta > PI/2)  theta -= PI;
            if (theta < -PI/2) theta += PI;
            if (std::fabs(theta) > 50.0*PI/180.0) {
                turnToPointPD(robot, target, NOCLOCK, out);
                return;
            } else if (std::fabs(theta) < 20.0*PI/180.0) {
                moveToPoint(robot, target, moveParams().V_MAX, out);
                return;
            }
        }
    }

    // ── 中位点接近 (line 2418) ──
    double deta_y = 0;
    if (ball.x < wallright - 20) {
        if (robot.y > CENTER_Y) {
            if (robot.y > ball.y + 2) deta_y = 10;
        } else {
            if (robot.y < ball.y - 2) deta_y = -10;
            if (robot.y < CENTER_Y)   deta_y = 20;
        }
    }
    if (robot.x > wallright - 15) {
        if (robot.y > CENTER_Y - 15 && robot.y < CENTER_Y + 15)
            deta_y = ball.y - RGATE_Y;
    }

    double denom = std::sqrt((wallright - ball.x)*(wallright - ball.x) +
                             (ball.y - CENTER_Y)*(ball.y - CENTER_Y) + 0.0001);
    Vec2 mball{ball.x - 4*(wallright - ball.x)/denom,
               ball.y - 4*(ball.y - CENTER_Y)/denom};
    Vec2 midPoint = getMidPoint(robot, mball, deta_y);
    if (midPoint.x == -1) {
        Vec2 obsPt{ball.x, ball.y};
        Vec2 bgGoal{wallright, CENTER_Y};
        LineEquation bg_line = geo::lineFromTwoPoints(ball, bgGoal);
        Vec2 target;
        target.x = ball.x - 20;
        if (bg_line.b != 0)
            target.y = -(bg_line.a*target.x + bg_line.c)/bg_line.b;
        else
            target.y = ball.y;
        if (target.y > walltop - BOUND1) target.y = walltop - BOUND1;
        else if (target.y < wallbottom + BOUND1) target.y = wallbottom + BOUND1;
        if (robot.y < ball.y) target.y = ball.y - 10;
        else                  target.y = ball.y + 10;
        // AvoidPt2Pt(obsPt, target) 桩化——新版无点对点避障原语，待接入
        (void)obsPt;
        moveToPoint(robot, target, out);
    } else {
        moveToPoint(robot, midPoint, out);
    }
}

// ═══════════════════════════════════════════════════════════════
//  中路 fyp 曲线接近 — 原 Vect_MidShoot1() line 2227-2311
//  ============
//  唯一真正被调用的 MidShoot 变体（RoleExecutor case 2）。逻辑：
//   1. 每 ~50 帧（ball.x>185 触发重置）重选一次射门目标 goal
//   2. 若有对手贴身逼抢（<9cm）且球正朝我方运动且球速够快 → 直接扑球
//   3. 否则沿 CS_ToPositionNewfyp 曲线接近 goal
//   4. 贴近球门线（x>185）且很近球（<7.2cm）时做最后的旋转微调
// ═══════════════════════════════════════════════════════════════
void midShoot1(const Pose2D& robot, Vec2 ball, WheelVelocity& out,
               const BallForecast& ballForecast,
               const std::array<Vec2, 5>& oppRobots, int numOpp,
               bool ballApproaching, bool endProcessActive, Vec2 oppGoalie,
               const std::array<Vec2, 7>& ballHist) {
    int& k = g_ss.mid1_k;   // 原 static int k=0（hoist 到 g_ss，供隔离复位）
    // decisiondata[2][1]≈wallright+3, decisiondata[2][2]≈walltop/2+5
    Vec2 goal{223.0, 95.0};

    if (ball.x > 185.0) k = 1;
    else                k = k + 1;
    if (k > 50 || ball.x <= 185.0) k = 0;
    if (k == 1) {
        goal = selectShootTargetSmart(robot, ball, oppRobots, numOpp, oppGoalie.y);
    }

    // ★忠实旧版 for(t=1..5)★ 此前以为 else 分支 fyp"幂等"改成只调 1 次——错:
    // fyp→newEndProcess 内 time++ 非幂等, 旧版每帧调 5 次 → 蓄力斜率 5 倍
    // (seqA c1: old 8帧顶满 132, new 40帧, 真机=射门蓄力慢 5 倍!)。逐字恢复:
    // 对手带球逼近(逐对手判)则扑球 break, 否则每轮都跑 fyp。
    for (int t = 0; t < tun().shootLoops; ++t) {   // 旧 for(t=1..5)(可调: 蓄力倍率)
        if (t < numOpp && oppRobots[t].distTo(ball) < 9.0 && ballApproaching &&
            ballForecast.velocity > 1.5) {
            toCatchBall(robot, ball, 1, out, ballForecast, oppGoalie);
            break;
        }
        csApproachFyp(robot, ball, goal, 2, out, oppGoalie, ballForecast, ballHist);
    }

    // 贴近球门线时的最后旋转微调（原版 EndProcessFlag==0 && x>185 && 贴球 && x<ball.x）
    // 真 flag: 上面 csApproachFyp/toCatchBall 内部的 newEndProcess 已按老版忠实置位
    // g_endProcessFlag(原 Vect_MidShoot1 line 2264 前的 CS_ToPositionNewfyp 同款), 这里
    // 读回替代此前恒 false 的 endProcessActive 桩参(老版 gate 2267 就是读运动层全局)。
    if (lastEndProcessFlag() == 0 && robot.x > 185.0 &&
        robot.position().distTo(ball) < 7.2 /*decisiondata[0][0]*/ && robot.x < ball.x) {
        if (ball.y < 90.0 && ball.y > 72.0) {
            if (ball.y > robot.y) { out.left = 70.0; out.right = -70.0; }
            else                  { out.left = -70.0; out.right = 70.0; }
        } else if (ball.y > 90.0 && ball.y < 108.0) {
            if (ball.y < robot.y) { out.left = -70.0; out.right = 70.0; }
            else                  { out.left = 70.0; out.right = -70.0; }
        } else {
            if (ball.y < 90.0)      { out.left = -70.0; out.right = 70.0; }
            else if (ball.y > 90.0) { out.left = 70.0; out.right = -70.0; }
        }
    }
}

// ═══════════════════════════════════════════════════════════════
//  贴身扑球 — 原 ToCatchBall() line 31670
// ═══════════════════════════════════════════════════════════════
void toCatchBall(const Pose2D& robot, Vec2 ball, int ifEndProcess,
                 WheelVelocity& out, const BallForecast& ballForecast,
                 Vec2 oppGoalie) {
    Vec2 shootTarget{225.0, 90.0};
    Vec2 target{(robot.x + ball.x) / 2.0, (robot.y + ball.y) / 2.0};
    // 原版这里有 if(velocity>0.5){...}else{...}，两个分支调用的是完全
    // 相同的表达式，直接写成一次调用。
    toPositionPD(robot, target, 80.0, 30.0 + kQiuSuBi * ballForecast.velocity, out);
    if (ifEndProcess == 1) {
        newEndProcess(robot, shootTarget, ball, /*flag=*/1, {}, 0, out,
                      ballForecast, oppGoalie);
    }
}

void midShoot2(const Pose2D& robot, Vec2 ball, Vec2 dpt,
               int endP, WheelVelocity& out) {
    midShoot(robot, ball, dpt, out);
    if (endP && robot.position().distTo(ball) < 15.0) {
        endProcess(robot, dpt, ball, out);
    }
}

// 忠实移植 CS_Endshoot (DecisionMakingx.cpp line 34397)。
// 签名映射：robot* → const Pose2D&, ball/directionpt → Vec2；返回 int (i) 照旧。
// 跨帧 static int m（盲冲标记）忠实保留初值 0。
int csEndShoot(const Pose2D& robot, Vec2 ball, Vec2 directionPt,
               double sameSpeed, int ifEndProcess, WheelVelocity& out) {
    (void)ifEndProcess;   // 老版 IfEndprocess 入参在函数体内未使用
    double samespeed = sameSpeed;
    int& m = g_ss.cs_m;   // 原 static int m=0 盲冲标记（hoist 到 g_ss，供隔离复位）

    Vec2 cs_robot{robot.x, robot.y}, cs_tempt;
    double robotangle = normalizeAngle2PI(robot.theta);

    Vec2 cs_pt1, cs_pt2;
    Circle cs_circle;
    LineEquation line_r2m = geo::lineFromPointAngle(cs_robot, robotangle);  // 小车直线
    LineEquation line_r2m_m = geo::perpendicularLine(cs_robot, line_r2m, cs_tempt);
    LineEquation line_r2m_t, line_r2m_b, line_r2m_l, line_r2m_r;

    cs_circle = {cs_robot.x, cs_robot.y, m ? 3.5 : 3.0};
    geo::lineCircleIntersection(line_r2m_m, cs_circle, cs_pt1, cs_pt2);
    if (cs_pt1.y > cs_pt2.y) {
        line_r2m_t = geo::perpendicularLine(cs_pt1, line_r2m_m, cs_tempt);
        line_r2m_b = geo::perpendicularLine(cs_pt2, line_r2m_m, cs_tempt);
    } else {
        line_r2m_t = geo::perpendicularLine(cs_pt2, line_r2m_m, cs_tempt);
        line_r2m_b = geo::perpendicularLine(cs_pt1, line_r2m_m, cs_tempt);
    }

    cs_circle.r = 35;
    geo::lineCircleIntersection(line_r2m, cs_circle, cs_pt1, cs_pt2);
    if (cs_pt1.x > cs_pt2.x) {
        line_r2m_r = geo::perpendicularLine(cs_pt1, line_r2m, cs_tempt);
        line_r2m_l = geo::perpendicularLine(cs_pt2, line_r2m, cs_tempt);
    } else {
        line_r2m_r = geo::perpendicularLine(cs_pt2, line_r2m, cs_tempt);
        line_r2m_r = geo::perpendicularLine(cs_pt1, line_r2m, cs_tempt);  // 照搬老版笔误
    }
    (void)line_r2m_l;

    int i = 0;
    LineEquation line_R;
    Vec2 jointpt_M, jointpt_U, jointpt_D;
    line_R.a = 1; line_R.b = 0; line_R.c = -220;
    geo::lineLineIntersection(line_R, line_r2m,   jointpt_M);
    geo::lineLineIntersection(line_R, line_r2m_t, jointpt_U);
    geo::lineLineIntersection(line_R, line_r2m_b, jointpt_D);

    // NaN 护栏：各直线 b/a 不为 0 才做除法比较（老版隐含非退化）
    bool ok = line_r2m_t.b != 0 && line_r2m.b != 0 && line_r2m_b.b != 0 &&
              line_r2m_m.a != 0 && line_r2m_r.a != 0;
    if (ok &&
        ball.y < -(line_r2m_t.a*ball.x + line_r2m_t.c)/line_r2m_t.b &&
        ball.y > -(line_r2m.a*ball.x + line_r2m.c)/line_r2m.b &&
        ball.x > -(line_r2m_m.b*ball.y + line_r2m_m.c)/line_r2m_m.a &&
        ball.x < -(line_r2m_r.b*ball.y + line_r2m_r.c)/line_r2m_r.a) {
        i = 1; m = 30;
    } else if (ok &&
        ball.y <= -(line_r2m.a*ball.x + line_r2m.c)/line_r2m.b &&
        ball.y >  -(line_r2m_b.a*ball.x + line_r2m_b.c)/line_r2m_b.b &&
        ball.x >  -(line_r2m_m.b*ball.y + line_r2m_m.c)/line_r2m_m.a &&
        ball.x <  -(line_r2m_r.b*ball.y + line_r2m_r.c)/line_r2m_r.a) {
        i = 2; m = 30;
    } else {
        i = 0;
    }

    if (m) m--;

    double ds = jointpt_M.y - directionPt.y;
    ds = ds/4;
    if (jointpt_U.y < 110 && jointpt_D.y > 70 && i) {
        bool fwd = (robotangle >= 0 && robotangle < PI/2) ||
                   (robotangle > 3*PI/2 && robotangle < PI*2);
        if (i == 1) {
            if (fwd) {
                out.left = samespeed + ds/3; out.right = samespeed - ds/3;
                if (ds < 0) { out.left = samespeed - ds/3; out.right = samespeed + ds/3; }
            } else {
                out.left = -(samespeed - ds/3); out.right = -(samespeed + ds/3);
                if (ds < 0) { out.left = -samespeed + ds/3; out.right = -samespeed + ds/3; }
            }
        } else if (i == 2) {
            if (fwd) {
                out.left = samespeed - ds/3; out.right = samespeed + ds/3;
                if (ds > 0) { out.left = samespeed + ds/3; out.right = samespeed - ds/3; }
            } else {
                out.left = -(samespeed - ds/3); out.right = -(samespeed + ds/3);
                if (ds > 0) { out.left = -samespeed - ds/3; out.right = -samespeed - ds/3; }
            }
        } else if (m) {
            if (fwd) { out.left = samespeed;  out.right = samespeed; }
            else     { out.left = -samespeed; out.right = -samespeed; }
        }
    }
    return i;
}

// ═══════════════════════════════════════════════════════════════
//  末端处理 — 原 EndProcess() line 3067
//  ============
//  机器人在球附近时，判断是否有射门角度
//  - 机器人面向球门且球在脚边 → 全速推射
//  - 角度偏移 → PD 旋转对齐
// ═══════════════════════════════════════════════════════════════
void endProcess(const Pose2D& robot, Vec2 /*shootTarget*/,
                Vec2 ballPt, WheelVelocity& out,
                int ifEndProcess, Vec2 oppGoalie) {
    // 老版本用一个跨帧 static 计数器给"贴身微调"阶段做加速斜坡
    // （time<=2 时速度从 20 线性爬升，避免贴住球的瞬间猛地转向）。
    int& time = g_ss.ep_time;   // 原 static（hoist 到 g_ss，供隔离复位）

    double maxspeed = 150.0;
    Vec2 eGoal{wallright + 3.0, walltop / 2.0};
    if (ballPt.x > 195.0) eGoal.x = 226.0;
    if (oppGoalie.y != 0.0 && ballPt.x > 110.0) {
        eGoal.y = (oppGoalie.y > 90.0) ? 80.0 : 100.0;
    }

    double maxd = 15.0, maxe = 3.2;
    Vec2 rbPt = robot.position();
    double dist = rbPt.distTo(ballPt);
    double anglerb2ball   = pt2ptAngle(rbPt, ballPt);
    double anglerb2target = pt2ptAngle(rbPt, eGoal);

    double angle1 = normalizeAngle2PI(anglerb2ball - anglerb2target);
    if (angle1 > PI && angle1 <= 2.0 * PI) angle1 -= 2.0 * PI;

    double angle2 = normalizeAngle2PI(robot.theta);
    double angle3 = normalizeAngle2PI(angle2 - anglerb2ball);
    g_endProcessFlag = 0;   // 老版 EndProcess line 3113
    double distE = std::fabs(dist * std::sin(angle3));

    // ── 贴身微调：距离和角度偏差都很小时，做精细旋转对齐 ──
    if (ifEndProcess > 0 && dist <= maxd && distE <= maxe) {
        if (time < 20) ++time;

        double kk = 0.85;
        double anglelimit = (150.0 - robot.x - 5.0) / (150.0 - 5.0) * PI * 0.2 + PI * 0.2;
        if (anglelimit > PI * 0.4) anglelimit = PI * 0.4;

        // 老版本这里有一段按 OpponentGoalKeeper 选 pt1/pt2.y 的 if/else，
        // 但两个分支都赋值成同一个 CENTER_Y（老代码本身的死分支），
        // 等价于恒定 pt1=pt2={wallright, CENTER_Y}，故直接写成常量。
        Vec2 pt1{wallright, CENTER_Y}, pt2{wallright, CENTER_Y};

        if ((angle3 < PI * 0.2 && angle3 >= 0.0) || (angle3 > PI * 1.8 && angle3 < 2.0 * PI)) {
            double anglek = normalizeAngle2PI(robot.theta - anglerb2target);
            if (anglek > PI) anglek -= 2.0 * PI;
            double anglet1 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt1));
            if (anglet1 > PI) anglet1 -= 2.0 * PI;
            double anglet2 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt2));
            if (anglet2 > PI) anglet2 -= 2.0 * PI;
            double anglet3 = (std::fabs(anglet1) > std::fabs(anglet2)) ? std::fabs(anglet2) : std::fabs(anglet1);

            if (anglet3 < anglelimit || anglet1 * anglet2 < 0.0) {
                if (anglek > 0.0) {
                    out.left = (anglek < PI / 2.0) ? (60.0 * (PI / 2.0 - std::fabs(anglek)) / (PI * 2.0) + 80.0) : 80.0;
                    out.right = out.left * std::fabs(std::cos(anglek)) * kk;
                } else {
                    out.right = (anglek < PI / 2.0) ? (60.0 * (PI / 2.0 - std::fabs(anglek)) / (PI * 2.0) + 80.0) : 80.0;
                    out.left = out.right * std::fabs(std::cos(anglek)) * kk;
                }
                if (time <= 2) {
                    out.left  = time / 2.0 * (std::fabs(out.left)  - 20.0) + 20.0;
                    out.right = time / 2.0 * (std::fabs(out.right) - 20.0) + 20.0;
                }
            }
        } else if (angle3 > PI - PI * 0.2 && angle3 < PI + PI * 0.2) {
            double anglek = normalizeAngle2PI(robot.theta + PI - anglerb2target);
            if (anglek > PI) anglek -= 2.0 * PI;
            double anglet1 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt1) + PI);
            if (anglet1 > PI) anglet1 -= 2.0 * PI;
            double anglet2 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt2) + PI);
            if (anglet2 > PI) anglet2 -= 2.0 * PI;
            double anglet3 = (std::fabs(anglet1) > std::fabs(anglet2)) ? std::fabs(anglet2) : std::fabs(anglet1);

            if (anglet3 < anglelimit || anglet1 * anglet2 < 0.0) {
                if (anglek > 0.0) {
                    out.right = (anglek < PI / 2.0) ? (60.0 * (PI / 2.0 - std::fabs(anglek)) / (PI * 2.0) + 80.0) : 80.0;
                    out.right = -out.right;
                    out.left = out.right * std::fabs(std::cos(anglek)) * kk;
                } else {
                    out.left = (anglek < PI / 2.0) ? (60.0 * (PI / 2.0 - std::fabs(anglek)) / (PI * 2.0) + 80.0) : 80.0;
                    out.left = -out.left;
                    out.right = out.left * std::fabs(std::cos(anglek)) * kk;
                }
                if (time <= 2) {
                    out.left  = -(time / 2.0 * (std::fabs(out.left)  - 20.0) + 20.0);
                    out.right = -(time / 2.0 * (std::fabs(out.right) - 20.0) + 20.0);
                }
            }
        }
        g_endProcessFlag = 1;   // 老版 EndProcess line 3251（贴身微调块末尾, 无条件）
    } else {
        time = 0;
    }

    // ── 直线快攻窗口：面向球门/背向球门、姿态角在允许范围内、
    //    且未被对方守门员挡住时，全速直冲 ──
    bool forwardWindow =
        ((angle3 < PI * 0.2 && angle3 >= 0.0) || (angle3 > PI * 1.8 && angle3 < 2.0 * PI)) &&
        std::fabs(angle1) < PI * 0.45 && distE <= maxe &&
        ((angle2 >= 0.0 && angle2 <= PI * 0.45) || (angle2 >= PI * 1.55 && angle2 <= 2.0 * PI));
    bool backwardWindow =
        (angle3 > PI - PI * 0.2 && angle3 < PI + PI * 0.2) &&
        std::fabs(angle1) < PI * 0.45 && distE <= maxe &&
        (angle2 >= PI * 0.55 && angle2 <= PI * 1.45);

    if (forwardWindow) {
        double temp = robot.y + (wallright - robot.x) * std::tan(angle2);
        if (oppGoalie.y != 0.0) {
            bool clear = (oppGoalie.y > 90.0  && temp >= 71.0 && temp <= oppGoalie.y - 8.0) ||
                         (oppGoalie.y <= 90.0 && temp >= oppGoalie.y + 8.0 && temp <= 109.0);
            if (clear) {
                if (ballPt.x > 150.0) {
                    out.left = out.right = maxspeed;
                } else {
                    out.left = out.right = 120.0 - (150.0 - ballPt.x) / 50.0 * 40.0;
                    if (std::fabs(out.left) <= 100.0) out.left = out.right = 80.0;
                }
            }
        } else if (temp >= 71.0 && temp <= 109.0) {
            out.left = out.right = maxspeed;
        }
        g_endProcessFlag = 1;   // 老版 EndProcess line 3285（正面窗口末尾, 无条件）
    } else if (backwardWindow) {
        double temp = robot.y + (wallright - robot.x) * std::tan(angle2);
        if (oppGoalie.y != 0.0) {
            bool clear = (oppGoalie.y > 90.0  && temp >= 71.0 && temp <= oppGoalie.y - 8.0) ||
                         (oppGoalie.y <= 90.0 && temp >= oppGoalie.y + 8.0 && temp <= 109.0);
            if (clear) {
                if (ballPt.x > 150.0) {
                    out.left = out.right = -maxspeed;
                } else {
                    out.left = out.right = -(120.0 - (150.0 - ballPt.x) / 50.0 * 40.0);
                    if (std::fabs(out.left) <= 100.0) out.left = out.right = -80.0;
                }
            }
        } else if (temp >= 71.0 && temp <= 109.0) {
            out.left = out.right = -maxspeed;
        }
        g_endProcessFlag = 1;   // 老版 EndProcess line 3316（背面窗口末尾, 无条件）
    }
}

// ═══════════════════════════════════════════════════════════════
//  新末端处理 — 原 New_EndProcess() line 31706-32093 (388行)
//  ============
//  比 EndProcess() 更精细：贴身微调阶段的目标转向点(pt1/pt2)会按对方
//  守门员位置偏移、有基于距离的角度系数自适应(anglexishuA/C)、有更严格
//  的防打滑限速(vx+vxup)。跨帧持久状态用函数局部 static 复现。
// ═══════════════════════════════════════════════════════════════
void newEndProcess(const Pose2D& robot, Vec2 shootTarget,
                   Vec2 ballPt, int flag,
                   const std::array<Vec2, 5>& /*oppRobots*/,
                   int /*numOpp*/, WheelVelocity& out,
                   const BallForecast& ballForecast, Vec2 oppGoalie) {
    const double kEndVXishu = tun().endVXishu;   // 旧 End_vxishu=1.1(可调参数层)
    constexpr double kVx = 385.0, kVxUp = 80.0;
    const int kTimeLimit = tun().windupFrames;   // 旧 timelimit=48(可调参数层)
    constexpr double kWeiTiaoYuLiang = 0.017;

    int&    time        = g_ss.nep_time;      // 原 static（hoist 到 g_ss，供隔离复位）
    ++g_ss.nep_calls;                             // 诊断计数
    int&    endtimes    = g_ss.nep_endtimes;
    double& endprocessV = g_ss.nep_V;
    Vec2&   endprocessRobotPos = g_ss.nep_pos;

    double sSpeed = 120.0 * kEndVXishu;
    double maxspeed = 180.0 * kEndVXishu;
    Vec2 eGoal{wallright + 3.0, walltop / 2.0};

    const double maxd = tun().nepMaxD, maxe = tun().nepMaxE;   // 出脚窗(默认=原版10/3.0)
    Vec2 rbPt = robot.position();
    double dist = rbPt.distTo(ballPt);
    double anglerb2ball   = pt2ptAngle(rbPt, ballPt);
    double anglerb2target = pt2ptAngle(rbPt, eGoal);

    double angle1 = normalizeAngle2PI(anglerb2ball - anglerb2target);
    if (angle1 > PI) angle1 -= 2.0 * PI;

    double angle2 = normalizeAngle2PI(robot.theta);
    double angle3 = normalizeAngle2PI(angle2 - anglerb2ball);
    g_endProcessFlag = 0;   // 老版 New_EndProcess line 31742
    double distE = std::fabs(dist * std::sin(angle3));

    if ((flag > 0 && dist <= maxd && distE <= maxe) || endtimes < 10) {
        constexpr double kk = 1.0;
        double anglelimit = (150.0 - robot.x) / 150.0 * PI * 0.15 + PI * 0.2 + time * 0.006 * PI;
        if (anglelimit > PI * 0.4) anglelimit = PI * 0.4;

        Vec2 pt1{wallright, 0.0}, pt2{wallright, 0.0};
        if (oppGoalie.y != 0.0) {
            if (oppGoalie.y > 90.0) { pt1.y = CENTER_Y;      pt2.y = CENTER_Y - 20.0; }
            else                    { pt1.y = CENTER_Y + 20.0; pt2.y = CENTER_Y; }
        } else {
            pt1.y = CENTER_Y + 20.0; pt2.y = CENTER_Y - 20.0;
        }

        if (time == 0) {
            endprocessV = std::fabs(kQiuSuBi * ballForecast.velocity);
            endprocessRobotPos = rbPt;
        }
        double dToRobotAtEntry = shootTarget.distTo(endprocessRobotPos);
        double anglexishuA = 0.000871;
        double anglexishuC = (dToRobotAtEntry > 110.0) ? 0.75 : 0.77;
        double anglexishu = (anglexishuA * dToRobotAtEntry + anglexishuC) - kWeiTiaoYuLiang;
        if (anglexishu >= 1.0) anglexishu = 1.0;

        // ── 正面朝球门（±0.2π内）──
        if ((angle3 < PI * 0.2 && angle3 >= 0.0) || (angle3 > PI * 1.8 && angle3 < 2.0 * PI)) {
            if (time < kTimeLimit) ++time;
            double anglek = normalizeAngle2PI(robot.theta - anglerb2target);
            double anglet1 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt1));
            if (anglet1 > PI) anglet1 -= 2.0 * PI;
            double anglet2 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt2));
            if (anglet2 > PI) anglet2 -= 2.0 * PI;
            double anglet3 = (std::fabs(anglet1) > std::fabs(anglet2)) ? std::fabs(anglet2) : std::fabs(anglet1);
            if (anglek > PI) anglek -= 2.0 * PI;

            if (anglet3 < anglelimit || anglet1 * anglet2 < 0.0) {
                if (anglek > 0.0) {
                    if (anglek < PI / 2.0) {
                        out.left = (endprocessV > 50.0 * kEndVXishu)
                                   ? (90.0 / kTimeLimit) * time + endprocessV
                                   : (90.0 / kTimeLimit) * time + 50.0 * kEndVXishu;
                        if (out.left > sSpeed) out.left = sSpeed;
                    } else {
                        out.left = 100.0;
                    }
                    out.right = out.left * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    if (out.right < out.left * anglexishu) out.right = out.left * anglexishu;
                    // 原版此处 sqrt(L²-4*(vx+vxup)) 在轮速不够大时根号内为负
                    // 会产生 NaN（老版本自带的隐患，非本次移植引入）；经确认
                    // 加 max(0,...) 保护，是本函数唯一主动偏离原始数值的地方。
                    if (std::fabs(out.left - out.right) / 2.0 >
                        (kVx + kVxUp) / ((std::fabs(out.left) + std::fabs(out.right)) / 2.0)) {
                        out.right = std::sqrt(std::max(0.0, out.left * out.left - 4.0 * (kVx + kVxUp)));
                    }
                    if (ballPt.x >= 175.0 && ballPt.y > 40.0 && ballPt.y < 140.0) {
                        out.right = out.left * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    }
                } else {
                    if (anglek > -PI / 2.0) {
                        out.right = (endprocessV > 50.0 * kEndVXishu)
                                    ? (90.0 / kTimeLimit) * time + endprocessV
                                    : (90.0 / kTimeLimit) * time + 50.0 * kEndVXishu;
                        if (out.right > sSpeed) out.right = sSpeed;
                    } else {
                        out.right = 100.0;
                    }
                    out.left = out.right * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    if (out.left < out.right * anglexishu) out.left = out.right * anglexishu;
                    if (std::fabs(out.right - out.left) / 2.0 >
                        (kVx + kVxUp) / ((std::fabs(out.left) + std::fabs(out.right)) / 2.0)) {
                        out.left = std::sqrt(std::max(0.0, out.right * out.right - 4.0 * (kVx + kVxUp)));
                    }
                    if (ballPt.x >= 175.0 && ballPt.y > 40.0 && ballPt.y < 140.0) {
                        out.left = out.right * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    }
                }
                g_endProcessFlag = 1;   // 老版 New_EndProcess line 31911（正面 anglet3 块内）
            }
        }
        // ── 背面朝球门（Pi ± 0.2π内）──
        else if (angle3 > 0.8 * PI && angle3 < 1.2 * PI) {
            if (time < kTimeLimit) ++time;
            double anglek = normalizeAngle2PI(robot.theta - anglerb2target + PI);
            double anglet1 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt1) + PI);
            if (anglet1 > PI) anglet1 -= 2.0 * PI;
            double anglet2 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt2) + PI);
            if (anglet2 > PI) anglet2 -= 2.0 * PI;
            double anglet3 = (std::fabs(anglet1) > std::fabs(anglet2)) ? std::fabs(anglet2) : std::fabs(anglet1);
            if (anglek > PI) anglek -= 2.0 * PI;

            if (anglet3 < anglelimit || anglet1 * anglet2 < 0.0) {
                if (anglek > 0.0) {
                    if (anglek < PI / 2.0) {
                        out.right = (endprocessV > 50.0 * kEndVXishu)
                                    ? (90.0 / kTimeLimit) * time + endprocessV
                                    : (90.0 / kTimeLimit) * time + 50.0 * kEndVXishu;
                        if (out.right > sSpeed) out.right = sSpeed;
                    } else {
                        out.right = 100.0;
                    }
                    out.right = -out.right;
                    out.left = out.right * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    if (std::fabs(out.left) < std::fabs(out.right) * anglexishu)
                        out.left = out.right * anglexishu;
                    if (std::fabs(out.right * out.right - out.left * out.left) > 4.0 * (kVx + kVxUp)) {
                        out.left = -std::sqrt(std::max(0.0, out.right * out.right - 4.0 * (kVx + kVxUp)));
                    }
                    if (ballPt.x >= 175.0 && ballPt.y > 40.0 && ballPt.y < 140.0) {
                        out.left = out.right * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    }
                } else {
                    if (anglek > -PI / 2.0) {
                        out.left = (endprocessV > 50.0 * kEndVXishu)
                                   ? (90.0 / kTimeLimit) * time + endprocessV
                                   : (90.0 / kTimeLimit) * time + 50.0 * kEndVXishu;
                        if (out.left > sSpeed) out.left = sSpeed;
                    } else {
                        out.left = 100.0;
                    }
                    out.left = -out.left;
                    out.right = out.left * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    if (std::fabs(out.right) < std::fabs(out.left) * anglexishu)
                        out.right = out.left * anglexishu;
                    if (std::fabs(out.right * out.right - out.left * out.left) > 4.0 * (kVx + kVxUp)) {
                        out.right = -std::sqrt(std::max(0.0, out.left * out.left - 4.0 * (kVx + kVxUp)));
                    }
                    if (ballPt.x >= 175.0 && ballPt.y > 40.0 && ballPt.y < 140.0) {
                        out.right = out.left * (PI / 2.0 - kk * std::fabs(anglek)) / (PI / 2.0);
                    }
                }
                g_endProcessFlag = 1;   // 老版 New_EndProcess line 32010（背面 anglet3 块内）
            }
        }

        if (flag > 0 && dist <= maxd && distE <= maxe) endtimes = 0;
        if (endtimes < 10) ++endtimes;
    } else if (endtimes == 10) {
        time = 0;
    }

    // ── 直线快攻窗口：正面 ──
    bool forwardWindow =
        ((angle3 < PI * 0.2 && angle3 >= 0.0) || (angle3 > PI * 1.8 && angle3 < 2.0 * PI)) &&
        std::fabs(angle1) < PI * 0.45 && distE <= maxe && dist <= maxd &&
        ((angle2 >= 0.0 && angle2 <= PI * 0.45) || (angle2 >= PI * 1.55 && angle2 <= 2.0 * PI));
    if (forwardWindow) {
        double temp = robot.y + (wallright - robot.x) * std::tan(angle2);
        if (oppGoalie.y != 0.0) {
            bool clear = (oppGoalie.y > 90.0  && temp >= 74.0 && temp <= oppGoalie.y - 8.0) ||
                         (oppGoalie.y <= 90.0 && temp >= oppGoalie.y + 8.0 && temp <= 106.0);
            if (clear) {
                out.left = out.right = (ballPt.x > 150.0) ? maxspeed : (180.0 - (150.0 - ballPt.x) * 0.5);
                g_endProcessFlag = 1;   // 老版 New_EndProcess line 32048
            }
        } else if (temp >= 74.0 && temp <= 106.0) {
            out.left = out.right = maxspeed;
            g_endProcessFlag = 1;       // 老版 New_EndProcess line 32056
        }
    } else {
        // ── 直线快攻窗口：背面 ──
        bool backwardWindow =
            (angle3 > PI - PI * 0.2 && angle3 < PI + PI * 0.2) &&
            std::fabs(angle1) < PI * 0.45 && distE <= maxe && dist <= maxd &&
            (angle2 >= 0.55 * PI && angle2 <= PI * 1.45);
        if (backwardWindow) {
            double temp = robot.y + (wallright - robot.x) * std::tan(angle2);
            if (oppGoalie.y != 0.0) {
                bool clear = (oppGoalie.y > 90.0  && temp >= 74.0 && temp <= oppGoalie.y - 8.0) ||
                             (oppGoalie.y <= 90.0 && temp >= oppGoalie.y + 8.0 && temp <= 106.0);
                if (clear) {
                    out.left = out.right = (ballPt.x > 150.0) ? -maxspeed : -(180.0 - (150.0 - ballPt.x) * 0.5);
                    g_endProcessFlag = 1;   // 老版 New_EndProcess line 32080
                }
            } else if (temp >= 74.0 && temp <= 106.0) {
                out.left = out.right = -maxspeed;
                g_endProcessFlag = 1;       // 老版 New_EndProcess line 32088
            }
        }
    }
}



// ═══════════════════════════════════════════════════════════════
//  贴身微调转向 — 原 New_QuickCurve() line 33481-33636
//  ============
//  唯一真正被调用的 QuickCurve 变体。球贴近(<10cm)机器人正前方时，按
//  球速分档做小幅旋转/侧移微调，帮助最后一下把球顶正。
// ═══════════════════════════════════════════════════════════════
void newQuickCurve(const Pose2D& robot, Vec2 ball, WheelVelocity& out,
                   const BallForecast& ballForecast, int clockTrend) {
    // 老版本 fball = ballCharacter.velocity*cos/sin(angle)*0 + ball，速度项
    // 乘 0 恒为死代码，fball 恒等于 ball，直接用 ball。
    double dx1 = ball.x - robot.x, dy1 = ball.y - robot.y;
    double ct = std::cos(robot.theta - PI / 2.0), st = std::sin(robot.theta - PI / 2.0);
    double dx =  dx1 * ct + dy1 * st;
    double dy = -dx1 * st + dy1 * ct;
    double dist = robot.position().distTo(ball);

    constexpr double R = 3.75 * 3.0;
    constexpr double V = 40.0;  // 老版本 velocity<=0.8 和 >0.8 两个分支都是 40，无实际分支
    double V1 = 15.0 + kQiuSuBi * ballForecast.velocity;
    double V3 = kQiuSuBi * ballForecast.velocity + 10.0;
    int clock = (clockTrend == 0) ? 1 : clockTrend;  // 老版本 clock 默认初值为 1

    double v = ballForecast.velocity;
    if (dist < 10.0 && std::fabs(dx) < (3.75 + 2.0 + 4.0) && std::fabs(dy) < 3.75 + 8.0 &&
        v < 2.0 && v > 0.6) {
        if (dist < 9.0 && std::fabs(dx) < 8.0 && std::fabs(dy) < 3.75 + 2.0 && v < 2.0 && v > 0.6) {
            if (dist < 9.0 && std::fabs(dx) > 3.75 + 1.5 && std::fabs(dx) < 8.0 &&
                std::fabs(dy) < 3.75 + 1.0 && v > 0.6) {
                // 贴身旋转微调
                if (clock == -1) {
                    if (dx > 0) { out.left =  V / R * (R + 3.75); out.right =  V / R * (R - 3.75); }
                    else        { out.left = -V / R * (R - 3.75); out.right = -V / R * (R + 3.75); }
                } else if (clock == 1) {
                    if (dx > 0) { out.left = -V / R * (R + 3.75); out.right = -V / R * (R - 3.75); }
                    else        { out.left =  V / R * (R - 3.75); out.right =  V / R * (R + 3.75); }
                }
            } else if (std::fabs(dx) > 3.75 + 1.0 && std::fabs(dx) < 7.2 &&
                       std::fabs(dy) <= 3.75 + 1.0 && v > 0.4 && v <= 0.6) {
                // 顶球前推/回收
                if      (dx > 0 && dy > 0) { out.left = -V3; out.right = -V3; }
                else if (dx > 0 && dy < 0) { out.left =  V3; out.right =  V3; }
                else if (dx < 0 && dy > 0) { out.left = -V3; out.right = -V3; }
                else if (dx < 0 && dy < 0) { out.left =  V3; out.right =  V3; }
                else {
                    if      (dx > 0 && ball.y < 90.0) { out.left = -V3; out.right = -V3; }
                    else if (dx > 0 && ball.y > 90.0) { out.left =  V3; out.right =  V3; }
                    else if (dx < 0 && ball.y < 90.0) { out.left =  V3; out.right =  V3; }
                    else                               { out.left = -V3; out.right = -V3; }
                }
            }
        }
        // 侧移微调：球速很慢(<0.6)且偏在侧前方一个小窗口内
        if (dist < 10.0 && std::fabs(dx) > 1.0 && std::fabs(dx) <= (3.75 + 2.0 + 3.5) &&
            std::fabs(dy) > (3.75 + 1.0) && std::fabs(dy) < (3.75 + 2.0 + 6.0) && v < 0.6) {
            constexpr double V2 = 0.0;
            if (dx >= 1.0 && dx <= (3.75 + 2.0 + 3.5) && dy >= 3.75 && dy <= (3.75 + 8.0)) {
                out.left = V1; out.right = V2;
            }
            if (dx >= 1.0 && dx <= (3.75 + 2.0 + 3.5) && dy <= -3.75 && dy >= -(3.75 + 8.0)) {
                out.left = -V1; out.right = -V2;
            }
            if (dx <= -1.0 && dx >= -(3.75 + 2.0 + 3.5) && dy >= 3.75 && dy <= (3.75 + 8.0)) {
                out.left = V2; out.right = V1;
            }
            // 老版本这第四个 if 用的是 dx>=1（跟第一个条件重复，非 dx<=-1），
            // 是原代码本身的笔误，原样保留。
            if (dx >= 1.0 && dx <= (3.75 + 2.0 + 3.5) && dy <= -3.75 && dy >= -(3.75 + 8.0)) {
                out.left = -V2; out.right = -V1;
            }
        }
    }
}


// ═══════════════════════════════════════════════════════════════
//  中位点 — 原 GetMidPoint()
//  ============
//  在球和机器人之间找一个最佳接球点
// ═══════════════════════════════════════════════════════════════
Vec2 getMidPoint(const Pose2D& robot, Vec2 ball, double detaY) {
    double midX = (robot.x + ball.x) / 2.0;
    double midY = (robot.y + ball.y) / 2.0 + detaY;
    midX = clamp(midX, 10.0, 210.0);
    midY = clamp(midY, 10.0, 170.0);
    return {midX, midY};
}

Vec2 getMidPoint(const Pose2D& robot, Vec2 ball,
                 Vec2 shootTarget, double detaY) {
    // 加权中位：偏向射门目标方向
    double midX = (robot.x > ball.x) ? ball.x + 10.0 : robot.x + 10.0;
    double midY = (ball.y + shootTarget.y) / 2.0 + detaY;
    midX = clamp(midX, 10.0, 210.0);
    midY = clamp(midY, 10.0, 170.0);
    return {midX, midY};
}

// ═══════════════════════════════════════════════════════════════
//  撞墙反弹曲线射门 — 移植自 CDecisionMakingx::hitwallCS_CurveShoot() (line 33639)
// ═══════════════════════════════════════════════════════════════
///
/// 与 curveShoot() 的核心区别：
///   1. 圆心计算：用"中点垂线交点法"（机器人-球中点作垂线，与球-方向线相交）
///      而非 curveShoot() 的纯角度法
///   2. 接近速度公式不同：≤35cm = 68，>35cm = 0.5*dist + 50.5
///   3. 四象限 kp4new: min(10, (90/Pi)*|angleError|) 当 |angleError| < Pi/6
///   4. ka 上限 70（而非 curveShoot 的 75）
///   5. 结尾调用 newQuickCurve() + newEndProcess()（和 curveShoot 一致）
///
/// @note hitwall 参数在老版本函数体内从未被引用，是死参数，忠实保留。

void hitwallCurveShoot(const Pose2D& robot, Vec2 ball, Vec2 directionPt,
                       int ifEndProcess, WheelVelocity& output,
                       const BallForecast& ballForecast, int /*hitwall*/) {

    // ── 1. 距离与接近速度 ──
    Vec2 fball = ball;  // 原版在此处将 fball 设为当前球位置
    double dist = robot.position().distTo(fball);

    double samespeed;
    if (dist <= 35.0) {
        samespeed = 68.0;
    } else {
        samespeed = 0.5 * dist + 50.5;
    }

    double kp4new = 15.0;   // 默认 PD 角度增益
    double vemax  = 140.0;  // 最大速度（老版声明但未使用，保留占位）
    (void)vemax;

    // ── 2. 圆心计算（中点垂线交点法）──
    // 原版：
    //   cs_middlePt = (robot + fball) / 2
    //   StdLineForm(fball, directionPt, &line_b2d)
    //   StdLineForm(fball, cs_robot, &line_b2r)
    //   cn_PointPerpendLine(cs_middlePt, &line_b2r, &line_m2c, &cs_tempt)
    //   cn_2LinesCrossPoint(&line_m2c, &line_b2d, &cs_circlePt)
    Vec2 csMiddlePt = {(robot.x + fball.x) / 2.0, (robot.y + fball.y) / 2.0};
    Vec2 csRobot{robot.x, robot.y};

    // 球→方向线 与 球→机器人线
    LineEquation lineB2D = geo::lineFromTwoPoints(fball, directionPt);
    double angleB2R = geo::lineAngle(fball, csRobot);

    // 过 csMiddlePt 且垂直于 ball→robot 线的直线
    LineEquation lineM2C = geo::lineFromPointAngle(csMiddlePt, angleB2R + PI / 2.0);

    // 两线交点 → 圆心（geo::lineLineIntersection 两点式重载）
    Vec2 csCirclePt;
    if (!geo::lineLineIntersection(
            csMiddlePt,
            {csMiddlePt.x + std::cos(angleB2R + PI / 2.0),
             csMiddlePt.y + std::sin(angleB2R + PI / 2.0)},
            fball, directionPt, csCirclePt)) {
        // 退化：直接指向球
        csCirclePt = fball;
    }

    double disiredAngle = std::atan2(csCirclePt.y - robot.y,
                                     csCirclePt.x - robot.x);

    // ── 3. 近距离角度修正 ──
    double d1 = robot.position().distTo(fball);
    double d2 = std::fabs(d1 * std::sin(robot.theta - geo::lineAngle(csRobot, fball)));
    double angleLimit = 0.2 * PI;
    double angle = normalizeAngle2PI(robot.theta - geo::lineAngle(csRobot, directionPt));
    if (angle > PI) angle = 2.0 * PI - angle;

    if (angle < angleLimit) {
        if (d1 < 12.0 && d2 < 3.5)
            disiredAngle = geo::lineAngle(csRobot, fball);
    }

    // ── 4. 距离速度缩放 ──
    double la = 0.5 * PI;
    double ka = samespeed;

    if (ifEndProcess >= 0) {
        if (robot.position().distTo(fball) < 35.0) {
            ka = ka * (robot.position().distTo(fball) / 40.0) + 10.0;
            ka = std::max(35.0, ka);
        } else {
            ka = samespeed;
        }

        if (ka < ballForecast.velocity * kQiuSuBi + 10.0 &&
            robot.position().distTo(fball) < 10.0) {
            ka = ballForecast.velocity * kQiuSuBi + 10.0;
            ka = std::min(35.0, ka);
        }
    }

    // ── 5. 球速向量补偿 ──
    if (ballForecast.velocity > 0.1) {
        double dBallVelAngle = normalizeAngle2PI(ballForecast.angle);

        double k1 = ballForecast.velocity * kQiuSuBi * std::cos(dBallVelAngle)
                    + ka * std::cos(disiredAngle);
        double k2 = ballForecast.velocity * kQiuSuBi * std::sin(dBallVelAngle)
                    + ka * std::sin(disiredAngle);

        disiredAngle = std::atan2(k2, k1);
        disiredAngle = normalizeAngle2PI(disiredAngle);

        ka = std::sqrt(k1 * k1 + k2 * k2);
        if (ka > 70.0) ka = 70.0;
    }

    // ── 6. PD 角度控制（四象限）──
    double robotAngle = normalizeAngle2PI(robot.theta);
    double Angle_e = robotAngle - disiredAngle;
    Angle_e = normalizeAngle2PI(Angle_e);

    // 四象限 kp4new 调整（按原版逐行移植）
    if (Angle_e <= PI / 2.0) {
        if (std::fabs(Angle_e) < PI / 6.0) {
            kp4new = (90.0 / PI) * std::fabs(Angle_e);
            kp4new = std::max(10.0, kp4new);
        }
    } else if (Angle_e <= PI) {
        if (std::fabs(PI - Angle_e) < PI / 6.0) {
            kp4new = (90.0 / PI) * std::fabs(PI - Angle_e);
            kp4new = std::max(10.0, kp4new);
        }
    } else if (Angle_e < 3.0 * PI / 2.0) {
        if (std::fabs(Angle_e - PI) < PI / 6.0) {
            kp4new = (90.0 / PI) * std::fabs(Angle_e - PI);
            kp4new = std::max(10.0, kp4new);
        }
    } else {
        if (std::fabs(2.0 * PI - Angle_e) < PI / 6.0) {
            kp4new = (90.0 / PI) * std::fabs(2.0 * PI - Angle_e);
            kp4new = std::max(10.0, kp4new);
        }
    }

    // ── 7. 轮速输出 ──
    double speed_e;
    if (Angle_e <= PI / 2.0) {
        speed_e = kp4new * Angle_e;
        if (std::fabs(Angle_e) > la)
            samespeed = 0.0;
        else
            samespeed = ka * (la - std::fabs(Angle_e)) / la;
        output.left  = samespeed + speed_e / 2.0;
        output.right = samespeed - speed_e / 2.0;
    } else if (Angle_e <= PI) {
        speed_e = kp4new * (PI - Angle_e);
        if (std::fabs(PI - Angle_e) > la)
            samespeed = 0.0;
        else
            samespeed = ka * (la - std::fabs(PI - Angle_e)) / la;
        output.left  = -(samespeed + speed_e / 2.0);
        output.right = -(samespeed - speed_e / 2.0);
    } else if (Angle_e < 3.0 * PI / 2.0) {
        speed_e = kp4new * (Angle_e - PI);
        if (std::fabs(Angle_e - PI) > la)
            samespeed = 0.0;
        else
            samespeed = ka * (la - std::fabs(Angle_e - PI)) / la;
        output.left  = -(samespeed - speed_e / 2.0);
        output.right = -(samespeed + speed_e / 2.0);
    } else {
        speed_e = kp4new * (2.0 * PI - Angle_e);
        if (std::fabs(2.0 * PI - Angle_e) > la)
            samespeed = 0.0;
        else
            samespeed = ka * (la - std::fabs(2.0 * PI - Angle_e)) / la;
        output.left  = samespeed - speed_e / 2.0;
        output.right = samespeed + speed_e / 2.0;
    }

    // ── 8. 结尾：贴身微调 + 末端处理 ──
    // 原版 line 33847-33852: New_QuickCurve + New_EndProcess
    newQuickCurve(robot, ball, output, ballForecast);
    if (ifEndProcess != 0) {
        newEndProcess(robot, directionPt, ball, 1, {}, 0, output, ballForecast);
    }
}

// ═══════════════════════════════════════════════════════════════
//  撞墙中路末端处理 — 原 EndProcess_Forhit_mid() line 2728-3061. 逐行忠实移植。
//  跨帧 static(time/endtimes) 函数内忠实复现。maxspeed=160/maxd=11/maxe=3.8。
//  step=5、zsg_time 属引擎全局,新架构无对应物,已略;EndProcessFlag→可选 endFlag 输出。
// ═══════════════════════════════════════════════════════════════
void endProcessForHitMid(int i, const Pose2D& robot, Vec2 shootTarget,
                         Vec2 ball, WheelVelocity& out,
                         Vec2 oppGoalie, int* endFlag) {
    int& time     = g_ss.ephm_time;      // 原 static（hoist 到 g_ss，供隔离复位）
    int& endtimes = g_ss.ephm_endtimes;

    double maxspeed = 160.0;
    double maxd = 11.0, maxe = 3.8;
    double dist = robot.position().distTo(ball);
    Vec2 rbPt = robot.position();
    double anglerb2ball   = pt2ptAngle(rbPt, ball);
    double anglerb2target = pt2ptAngle(rbPt, shootTarget);
    double angle1 = normalizeAngle2PI(anglerb2ball - anglerb2target);
    if (angle1 > PI && angle1 <= 2.0 * PI) angle1 -= 2.0 * PI;
    double angle2 = normalizeAngle2PI(robot.theta);
    double angle3 = normalizeAngle2PI(angle2 - anglerb2ball);
    if (endFlag) *endFlag = 0;
    g_endProcessFlag = 0;   // 老版 EndProcess_Forhit_mid line 2757
    double distE = std::fabs(dist * std::sin(angle3));

    if (i == 1 && ((dist <= maxd && distE <= maxe) || (endtimes < 10))) {
        double anglelimit, anglet1, anglet2, anglet3, kk = 1.0;
        anglelimit = (200.0 - robot.x) / 200.0 * PI * 0.1 + PI * 0.18 + time * 0.006 * PI;
        if (anglelimit > PI * 0.5) anglelimit = PI * 0.5;
        Vec2 pt1, pt2;
        pt1.x = pt2.x = wallright;
        if (oppGoalie.y != 0.0) {
            if (oppGoalie.y > 90.0) { pt1.y = CENTER_Y;        pt2.y = CENTER_Y - 20.0; }
            else                    { pt1.y = CENTER_Y + 20.0; pt2.y = CENTER_Y; }
        } else { pt1.y = CENTER_Y + 20.0; pt2.y = CENTER_Y - 20.0; }

        if ((angle3 < PI * 0.2 && angle3 >= 0.0) || (angle3 > PI * 1.8 && angle3 < 2.0 * PI)) {
            if (time < 25) time++;
            double anglek = normalizeAngle2PI(robot.theta - anglerb2target);
            anglet1 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt1)); if (anglet1 > PI) anglet1 -= 2.0 * PI;
            anglet2 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt2)); if (anglet2 > PI) anglet2 -= 2.0 * PI;
            anglet3 = (std::fabs(anglet1) > std::fabs(anglet2)) ? std::fabs(anglet2) : std::fabs(anglet1);
            if (anglek > PI) anglek -= 2.0 * PI;
            if (anglet3 < anglelimit || anglet1 * anglet2 < 0.0) {
                if (anglek > 0.0) { out.left = (anglek < PI/2.0) ? (4.0*time+60.0) : 100.0; out.right = out.left*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                else              { out.right = (anglek < PI/2.0) ? (4.0*time+60.0) : 100.0; out.left = out.right*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                if (endFlag) *endFlag = 1;
        g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
                g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
            }
        } else if (angle3 > 0.8 * PI && angle3 < 1.2 * PI) {
            if (time < 25) time++;
            double anglek = normalizeAngle2PI(robot.theta - anglerb2target + PI);
            anglet1 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt1) + PI); if (anglet1 > PI) anglet1 -= 2.0 * PI;
            anglet2 = normalizeAngle2PI(robot.theta - pt2ptAngle(rbPt, pt2) + PI); if (anglet2 > PI) anglet2 -= 2.0 * PI;
            anglet3 = (std::fabs(anglet1) > std::fabs(anglet2)) ? std::fabs(anglet2) : std::fabs(anglet1);
            if (anglek > PI) anglek -= 2.0 * PI;
            if (anglet3 < anglelimit || anglet1 * anglet2 < 0.0) {
                if (anglek > 0.0) { out.right = (anglek < PI/2.0) ? (4.0*time+60.0) : 100.0; out.right = -out.right; out.left = out.right*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                else              { out.left = (anglek < PI/2.0) ? (4.0*time+60.0) : 100.0; out.left = -out.left; out.right = out.left*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                if (endFlag) *endFlag = 1;
        g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
                g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
            }
        }
        if (i > 0 && dist <= maxd && distE <= maxe) endtimes = 0;
        if (endtimes < 10) endtimes++;
    } else {
        if (endtimes == 10 && (ball.x > 115.0 || ball.x < 105.0)) time = 0;
    }

    if (i == 2 && ((dist <= maxd && distE <= maxe) || (endtimes < 10))) {
        double kk = 1.0;
        double anglelimit = (200.0 - robot.x) / 200.0 * PI * 0.1 + PI * 0.18 + time * 0.006 * PI;
        if (anglelimit > PI * 0.5) anglelimit = PI * 0.5;
        if ((angle3 < PI * 0.2 && angle3 >= 0.0) || (angle3 > PI * 1.8 && angle3 < 2.0 * PI)) {
            if (time < 30) time++;
            double anglek = normalizeAngle2PI(robot.theta - anglerb2target); if (anglek > PI) anglek -= 2.0 * PI;
            if (anglek < anglelimit) {
                if (anglek > 0.0) { out.left = (anglek < PI/2.0) ? (3.0*time+20.0) : 100.0; out.right = out.left*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                else              { out.right = (anglek < PI/2.0) ? (3.0*time+20.0) : 100.0; out.left = out.right*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                if (endFlag) *endFlag = 1;
        g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
                g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
            }
        } else if (angle3 > 0.8 * PI && angle3 < 1.2 * PI) {
            if (time < 30) time++;
            double anglek = normalizeAngle2PI(robot.theta - anglerb2target + PI); if (anglek > PI) anglek -= 2.0 * PI;
            if (anglek < anglelimit) {
                if (anglek > 0.0) { out.right = (anglek < PI/2.0) ? (3.0*time+20.0) : 100.0; out.right = -out.right; out.left = out.right*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                else              { out.left = (anglek < PI/2.0) ? (3.0*time+20.0) : 100.0; out.left = -out.left; out.right = out.left*(PI/2.0-kk*std::fabs(anglek))/(PI/2.0); }
                if (endFlag) *endFlag = 1;
        g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
                g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
            }
        }
        if (i > 0 && dist <= maxd && distE <= maxe) endtimes = 0;
        if (endtimes < 10) endtimes++;
    } else {
        if (endtimes == 10 && (ball.x > 115.0 || ball.x < 105.0)) time = 0;
    }

    if (((angle3 < PI*0.2 && angle3 >= 0.0) || (angle3 > PI*1.8 && angle3 < 2.0*PI)) &&
        std::fabs(angle1) < PI*0.45 && distE <= maxe && dist <= maxd &&
        ((angle2 >= 0.0 && angle2 <= PI*0.45) || (angle2 >= PI*1.55 && angle2 <= 2.0*PI))) {
        double temp = robot.y + (wallright - robot.x) * std::tan(angle2);
        if (oppGoalie.y != 0.0) {
            if ((oppGoalie.y > 140.0 && temp >= 114.0 && temp <= oppGoalie.y - 8.0) ||
                (oppGoalie.y <= 140.0 && temp >= oppGoalie.y + 8.0 && temp <= 166.0)) {
                if (ball.x > 280.0) out.left = out.right = maxspeed;
                else                out.left = out.right = (120.0 - (154.0 - ball.x) * 0.5);
            }
        } else if (temp >= 113.0 && temp <= 176.0) out.left = out.right = maxspeed;
        if (endFlag) *endFlag = 1;
        g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
    } else if ((angle3 > PI - PI*0.2 && angle3 < PI + PI*0.2) &&
               std::fabs(angle1) < PI*0.45 && distE <= maxe && dist <= maxd &&
               ((angle2 >= 0.0 && angle2 <= PI*0.45) || (angle2 >= PI*1.55 && angle2 <= 2.0*PI))) {
        double temp = robot.y + (wallright - robot.x) * std::tan(angle2);
        if (oppGoalie.y != 0.0) {
            if ((oppGoalie.y > 140.0 && temp >= 114.0 && temp <= oppGoalie.y - 8.0) ||
                (oppGoalie.y <= 140.0 && temp >= oppGoalie.y + 8.0 && temp <= 166.0)) {
                if (ball.x > 280.0) out.left = out.right = -maxspeed;
                else                out.left = out.right = -(120.0 - (280.0 - ball.x) * 0.5);
            }
        } else if (temp >= 113.0 && temp <= 167.0) out.left = out.right = -maxspeed;
        if (endFlag) *endFlag = 1;
        g_endProcessFlag = 1;   // 老版 EndProcess_Forhit_mid 末端踢分支
    }
}

// ═══════════════════════════════════════════════════════════════
//  曲线扫球/解围 — 原 CS_ClearBall() line 28777-28825. 逐行忠实移植。
//  调 toPositionNew()(原 ToPositionNew) — 已忠实,非占位。
// ═══════════════════════════════════════════════════════════════
void csClearBall(const Pose2D& robot, Vec2 ball, WheelVelocity& out) {
    Vec2 goal{wallright, walltop / 2.0};
    if (ball.x < 40.0) {
        Vec2 pt{40.0, ball.y};
        if (robot.position().distTo(pt) > 3.0) toPositionN(robot, pt, 55.0, out);
        else                                   turnToAnglePD(robot, PI / 2.0, 0, out);
        if (robot.position().distTo(ball) < 8.0 && ball.x < robot.x) {
            if (ball.y > robot.y) { out.left = 15.0;  out.right = -15.0; }
            else                  { out.left = -15.0; out.right = 15.0; }
        }
    } else if (ball.x < 55.0 && ball.y < 130.0 && ball.y > 50.0) {
        Vec2 pt; pt.x = 40.0;
        if (robot.y > ball.y) { pt.y = 40.0;  toPositionNew(robot, ball, pt, 55.0, 0, out); }
        else                  { pt.y = 140.0; toPositionNew(robot, ball, pt, 55.0, 0, out); }
    } else {
        toPositionNew(robot, ball, goal, 70.0, 2, out);
    }
}

// ═══════════════════════════════════════════════════════════════
//  扫球 — 原 ClearBall() line 2548-2577. 逐行忠实移植 (case 3)。
//  两次调 CS_ToPositionNew(→csApproach)，第二次在 robot.x>ball.x 时覆盖轮速。
// ═══════════════════════════════════════════════════════════════
void clearBall(const Pose2D& robot, Vec2 ball, WheelVelocity& out, const BallForecast& bf) {
    Vec2 goal{wallright, walltop / 2.0};
    csApproach(robot, ball, goal, 0.0, 2, out, {0.0, 0.0}, bf);   // ★传真球速 bf
    if (robot.x > ball.x) {
        Vec2 pt;
        pt.x = ball.x + 100.0;                     // 旧 det=30 内联
        pt.y = 2.0 * ball.y - robot.y;
        if (pt.y > ball.y) pt.y = ball.y + 5.0; else pt.y = ball.y - 5.0;
        if (ball.y < 30.0)                pt.y = ball.y - 5.0;
        else if (ball.y > walltop - 30.0) pt.y = ball.y + 5.0;
        csApproach(robot, ball, pt, 0.0, 0, out, {0.0, 0.0}, bf); // ★传真球速 bf
    }
}

} // namespace fira::strategy
