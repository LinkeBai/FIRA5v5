/// @file PenaltyAreaGuard.cpp
/// @brief 禁区超时限制实现 — 移植自 DecisionMakingx.cpp
/// @date 2026-07-06
///
/// 原函数：
///   Aoidenterbiddenzone()  — 计算进入禁区后的安全退出点
///   Outofforbiddenzonezq() — 判断是否需要强制离开
///   OutOfForbbidenZone()   — 检查是否在禁区外

#include "PenaltyAreaGuard.hpp"
#include "MotionControl.hpp"
#include "core/Geometry.hpp"
#include <algorithm>
#include <cmath>

namespace fira::strategy {

PenaltyAreaGuard::PenaltyAreaGuard() { reset(); }

void PenaltyAreaGuard::reset() {
    timer_.fill(0);
    wasInside_.fill(false);
}

void PenaltyAreaGuard::update(const Pose2D& robot, int robotIndex,
                               const Rect& rect, int maxTime) {
    // 检查机器人是否在禁区内
    bool inside = rect.contains(
        static_cast<int>(robot.x),
        static_cast<int>(robot.y));

    if (inside) {
        // 在禁区内，计时器递增
        if (wasInside_[robotIndex]) {
            timer_[robotIndex]++;
        } else {
            timer_[robotIndex] = 1;
        }
    } else {
        // 离开禁区，计时器衰减（不是立即清零，防止反复进出）
        if (timer_[robotIndex] > 0) {
            timer_[robotIndex] -= 2;  // 衰减速度是累积速度的 2 倍
            if (timer_[robotIndex] < 0) timer_[robotIndex] = 0;
        }
    }

    // 限制最大计数值
    if (timer_[robotIndex] > maxTime * 2) {
        timer_[robotIndex] = maxTime * 2;
    }

    wasInside_[robotIndex] = inside;
}

bool PenaltyAreaGuard::mustLeave(int robotIndex) const {
    return timer_[robotIndex] >= (int)(75 * rateScale_ + 0.5);  // 75帧=3秒@25fps(节拍倍率换算)
}

Vec2 PenaltyAreaGuard::getExitPoint(const Pose2D& robot,
                                     const Rect& rect) const {
    // 计算离开禁区的最近目标点
    // 将机器人推出禁区边界（选最近的边）

    double cx = clamp(robot.x,
                      static_cast<double>(rect.left),
                      static_cast<double>(rect.right));
    double cy = clamp(robot.y,
                      static_cast<double>(rect.top),
                      static_cast<double>(rect.bottom));

    // 如果机器人不在禁区内，返回当前位置
    if (cx == robot.x && cy == robot.y) {
        return {robot.x, robot.y};
    }

    // 确定推出方向（哪条边最近）
    double distLeft   = std::abs(robot.x - rect.left);
    double distRight  = std::abs(robot.x - rect.right);
    double distTop    = std::abs(robot.y - rect.top);
    double distBottom = std::abs(robot.y - rect.bottom);

    double minDist = std::min({distLeft, distRight, distTop, distBottom});

    Vec2 exitPt = {robot.x, robot.y};

    if (minDist == distLeft) {
        exitPt.x = rect.left - 10.0;  // 左边线外 10cm
    } else if (minDist == distRight) {
        exitPt.x = rect.right + 10.0;
    } else if (minDist == distTop) {
        exitPt.y = rect.top - 10.0;
    } else {
        exitPt.y = rect.bottom + 10.0;
    }

    // 安全边界
    exitPt.x = clamp(exitPt.x, 5.0, 215.0);
    exitPt.y = clamp(exitPt.y, 5.0, 175.0);

    return exitPt;
}

bool PenaltyAreaGuard::isInOpponentPenaltyArea(Vec2 pos,
                                                FieldHalf half) const {
    using namespace field;
    // 对方禁区是指对方球门前的区域
    if (half == FieldHalf::Left) {
        // 我们在左半场，对方禁区在右侧
        return pos.x >= wallright - DAJINGQU &&
               pos.y >= GOAL_DN_LINE && pos.y <= GOAL_UP_LINE;
    } else {
        // 我们在右半场，对方禁区在左侧
        return pos.x <= DAJINGQU &&
               pos.y >= GOAL_DN_LINE && pos.y <= GOAL_UP_LINE;
    }
}

// ═══════════════════════════════════════════════════════════════
//  忠实移植：旧版 4 个"绕/退禁区"函数（自由函数，世界系，不加坐标翻转）
// ═══════════════════════════════════════════════════════════════

// 旧版 CDecisionMakingx::OutOfForbbidenZone (line 28955)
int outOfForbiddenZone(const Pose2D& robot, Vec2& pt) {
    double dJiontPt_y;
    double denom = robot.x - pt.x;
    if (std::abs(denom) < 1e-9) dJiontPt_y = pt.y;   // NaN护栏：连线水平→不触发绕行
    else dJiontPt_y = (35 - pt.x) * (robot.y - pt.y) / denom + pt.y;   // 原 28958
    if (dJiontPt_y > 50 && dJiontPt_y < 130 && (robot.x - 35) * (pt.x - 35) < 0) {   // 原 28960
        if (robot.x < 35) {
            if (robot.y > 130)      { pt.x = 40; pt.y = 135; }
            else if (robot.y < 50)  { pt.x = 40; pt.y = 45; }
        } else {
            if (pt.y > 130)         { pt.x = 40; pt.y = 135; }
            else if (pt.y < 50)     { pt.x = 40; pt.y = 45; }
        }
    }
    if (robot.x < 35 && pt.x < 35) {                 // 原 28989
        if (pt.y > 130 && (pt.y - 130) * (robot.y - 130) < 0)      { pt.x = 40; pt.y = 135; }
        else if (pt.y < 50 && (pt.y - 50) * (robot.y - 50) < 0)    { pt.x = 40; pt.y = 45; }
    }
    return 1;
}

// 旧版 CDecisionMakingx::Outofforbiddenzonezq (line 31321)。j 为调用方持有的跨帧标志。
int outOfForbiddenZoneZq(Vec2 robotpt, const Rect& rect, int i, int sign,
                         Vec2 target, int& j, Vec2& pt) {
    int m = j;
    double b = double(rect.bottom) - i, c = double(rect.right) + i, d = double(rect.top) + i;
    Vec2 targetteam[4] = {
        { (double)rect.right, d + i }, { (double)rect.right, b - i },
        { c + i, d - i },              { c + i, b + i } };
    if (sign == 0) { pt = target; }
    else {
        Vec2 targetpt = targetteam[0];
        for (int k = 1; k < 4; k++)
            if (pt.distTo(targetpt) > pt.distTo(targetteam[k])) targetpt = targetteam[k];
        pt = targetpt;
        m = (robotpt.x < c && robotpt.y < d && robotpt.y > b) ? 1 : 0;   // 原 31358
    }
    j = m;
    return 1;
}

// 旧版 CDecisionMakingx::Aoidenterbiddenzone (line 31380)
int avoidEnterForbiddenZone(Vec2 robotpt, const Rect& rect, int i, Vec2& pt) {
    double a = rect.left, b = rect.bottom, c = rect.right, d = rect.top;
    Vec2 pt1 = pt;
    if ((robotpt.x > c && pt1.x > c) || (robotpt.x < a && pt1.x < a) ||
        (robotpt.y > d && pt1.y > d) || (robotpt.y < b && pt1.y < b)) {
        // 直接退出
    } else {
        LineEquation Line[4], r2t = geo::lineFromTwoPoints(robotpt, pt1);
        Line[0] = {0, 1, -(double)rect.top};    Line[1] = {0, 1, -(double)rect.bottom};
        Line[2] = {1, 0, -(double)rect.left};   Line[3] = {1, 0, -(double)rect.right};
        Vec2 allcross[4] = {}; int jj = 0;
        for (int k = 0; k < 4; k++) { Vec2 t; if (geo::lineLineIntersection(Line[k], r2t, t)) allcross[jj++] = t; }
        Vec2 crosspt[2] = {}; int sn = 0;
        for (int k = 0; k < 4; k++)
            if ((rect.left - 1.0) <= allcross[k].x && (rect.right + 1.0) >= allcross[k].x &&
                (rect.bottom - 1.0) <= allcross[k].y && (rect.top + 1.0) >= allcross[k].y)
                crosspt[sn < 2 ? sn : 1] = allcross[k], sn++;
        Vec2 tt[4] = { {c, d + i}, {c, b - i}, {c + i, d + i}, {c + i, b - i} };
        if (sn >= 2) {
            Vec2 tp = tt[0];
            for (int k = 1; k < 4; k++) if (pt1.distTo(tp) > pt1.distTo(tt[k])) tp = tt[k];
            pt1.x = tp.x;
            if ((crosspt[0].x - rect.right) * (crosspt[1].x - rect.right) > 0)
                pt1 = (tp.y > 90) ? tt[3] : tt[2];
        }
        pt = pt1;
    }
    return 1;
}

// 旧版 CDecisionMakingx::AoidenterbiddenzoneLC (line 31486) — 改进版
int avoidEnterForbiddenZoneLC(Vec2 robotpt, const Rect& rect, int i, Vec2& pt) {
    double a = rect.left, b = rect.bottom, c = rect.right, d = rect.top;
    Vec2 pt1 = pt;
    if ((robotpt.x > c && pt1.x > c) || (robotpt.x < a && pt1.x < a) ||
        (robotpt.y > d && pt1.y > d) || (robotpt.y < b && pt1.y < b)) {
        // 直接退出
    } else {
        LineEquation Line[4], r2t = geo::lineFromTwoPoints(robotpt, pt1);
        Line[0] = {0, 1, -(double)rect.top};    Line[1] = {0, 1, -(double)rect.bottom};
        Line[2] = {1, 0, -(double)rect.left};   Line[3] = {1, 0, -(double)rect.right};
        Vec2 allcross[4] = {}; int jj = 0;
        for (int k = 0; k < 4; k++) { Vec2 t; if (geo::lineLineIntersection(Line[k], r2t, t)) allcross[jj++] = t; }
        Vec2 crosspt[4] = {}; int sn = 0;
        for (int k = 0; k < 4; k++)
            if ((rect.left - 1.0) <= allcross[k].x && (rect.right + 1.0) >= allcross[k].x &&
                (rect.bottom - 1.0) <= allcross[k].y && (rect.top + 1.0) >= allcross[k].y)
                crosspt[sn] = allcross[k], sn++;
        Vec2 tt[4] = { {c, d + i}, {c, b - i}, {c + i, d + i}, {c + i, b - i} };
        if (sn > 1) {                                // 原 31547：>1（非 >=2）
            Vec2 tp = tt[0];
            for (int k = 1; k < 4; k++) if (pt1.distTo(tp) > pt1.distTo(tt[k])) tp = tt[k];
            if (pt1.x < c && robotpt.x > c) pt1.x = tp.x;
            if (pt1.x > c && robotpt.x < c) pt1 = (robotpt.y <= 90) ? tt[3] : tt[2];
            if ((crosspt[0].x - rect.right) * (crosspt[1].x - rect.right) > 0)
                pt1 = (tp.y > 90) ? tt[3] : tt[2];
        }
        pt = pt1;
    }
    return 1;
}

} // namespace fira::strategy
