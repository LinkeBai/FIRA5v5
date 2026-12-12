/// @file BallPrediction.cpp
/// @brief 球轨迹预测实现 — 移植自 DecisionMakingx.cpp
/// @date 2026-07-06

#include "BallPrediction.hpp"
#include <cmath>
#include <array>

namespace fira::strategy {

// ── Simple forecast ──────────────────────────────────────────

Vec2 forecastBall(Vec2 ball, Vec2 prevBall, int steps) {
    Vec2 vel = ball - prevBall;
    return ball + vel * static_cast<double>(steps);
}

// ── BallTracker ──────────────────────────────────────────────

void BallTracker::observe(Vec2 ball) {
    history_.push_back(ball);
    if (history_.size() > kMaxHistory)
        history_.pop_front();
}

BallForecast BallTracker::forecast() const {
    BallForecast f;
    if (history_.empty()) return f;

    // Build a 14-sample window, padding the front with the oldest sample —
    // matches preProcess14()'s startup behavior (its `ii==1` case fills all
    // 14 history slots with the very first observed ball position).
    std::array<Vec2, kMaxHistory> w{};
    size_t n = history_.size();
    size_t pad = (n < kMaxHistory) ? (kMaxHistory - n) : 0;
    for (size_t i = 0; i < kMaxHistory; ++i) {
        w[i] = (i < pad) ? history_.front() : history_[i - pad];
    }

    double averX = 0, averY = 0, averXY = 0, averXX = 0, averYY = 0;
    for (const Vec2& p : w) {
        averX  += p.x;
        averY  += p.y;
        averXY += p.x * p.y;
        averXX += p.x * p.x;
        averYY += p.y * p.y;
    }
    averX /= kMaxHistory; averY /= kMaxHistory;
    averXY /= kMaxHistory; averXX /= kMaxHistory; averYY /= kMaxHistory;

    double tempX = averXX - averX * averX;
    double tempY = averYY - averY * averY;

    // Weighted-pair-distance velocity estimate (cm per 40ms frame) — the
    // exact 11-pair formula from forcastball14(), divided by 22.
    double velSum = w[4].distTo(w[6])  + w[3].distTo(w[5])  + w[2].distTo(w[4])  +
                    w[1].distTo(w[3])  + w[5].distTo(w[7])  + w[7].distTo(w[9])  +
                    w[9].distTo(w[11]) + w[11].distTo(w[13]) + w[6].distTo(w[8]) +
                    w[8].distTo(w[10]) + w[10].distTo(w[12]);
    f.velocity = velSum / 22.0;

    if (tempX == 0.0 && tempY == 0.0) {
        f.trajectory = LineEquation{0.0, 0.0, 0.0};
    } else if (tempX == 0.0 && tempY != 0.0) {
        f.trajectory = LineEquation{-1.0, 0.0, w[13].x};
    } else {
        double a = (averXY - averX * averY) / tempX;
        double c = averY - a * averX;
        f.trajectory = LineEquation{a, -1.0, c};
    }

    Vec2 footLast, footFirst;
    geo::perpendicularLine(w[13], f.trajectory, footLast);
    geo::perpendicularLine(w[0], f.trajectory, footFirst);
    f.angle = geo::lineAngle(footFirst, footLast);

    double dx = w[13].x - w[0].x;
    double dy = w[13].y - w[0].y;
    f.position = {w[13].x + dx, w[13].y + dy};
    return f;
}

Vec2 BallTracker::velocity() const {
    BallForecast f = forecast();
    return {f.velocity * std::cos(f.angle), f.velocity * std::sin(f.angle)};
}

double BallTracker::direction() const {
    return forecast().angle;
}

Vec2 BallTracker::predict(int steps) const {
    if (history_.empty()) return {0.0, 0.0};
    BallForecast f = forecast();
    Vec2 v{f.velocity * std::cos(f.angle), f.velocity * std::sin(f.angle)};
    return history_.back() + v * static_cast<double>(steps);
}

bool BallTracker::approachingLeftWall() const {
    if (history_.empty()) return false;
    size_t n = history_.size();
    size_t pad = (n < kMaxHistory) ? (kMaxHistory - n) : 0;
    auto at = [&](size_t i) -> Vec2 {
        return (i < pad) ? history_.front() : history_[i - pad];
    };
    // oldBallPt[0], oldBallPt[3], oldBallPt[6] in the legacy code are the
    // last 7 frames of this same 14-frame window, at relative offsets 7/10/13.
    Vec2 p0 = at(7), p3 = at(10), p6 = at(13);
    return p0.x > p3.x && p3.x > p6.x;
}

int BallTracker::clockTrend() const {
    if (history_.empty()) return 0;
    size_t n = history_.size();
    size_t pad = (n < kMaxHistory) ? (kMaxHistory - n) : 0;
    auto at = [&](size_t i) -> Vec2 {
        return (i < pad) ? history_.front() : history_[i - pad];
    };
    constexpr Vec2 kDirectionPt{220.0, 90.0};
    auto lineAngleFromDir = [&](Vec2 p) {
        return normalizeAngle2PI(std::atan2(p.y - kDirectionPt.y, p.x - kDirectionPt.x));
    };
    double angle1 = lineAngleFromDir(at(7));
    double angle2 = lineAngleFromDir(at(10));
    double angle3 = lineAngleFromDir(at(13));
    if (angle3 > angle2 && angle2 > angle1) return 1;
    if (angle1 > angle2 && angle2 > angle3) return -1;
    return 0;
}

void BallTracker::reset() { history_.clear(); }

// ── Long-horizon forecast ────────────────────────────────────

namespace {

/// Ported from getValLine(mode='x', ...) in the legacy Geometry.cpp: solve
/// a*x+b*y+c=0 for y at a given x. Returns {-1,-1} when the line is
/// vertical in this parametrization (b==0), matching the original sentinel.
Vec2 pointOnLineAtX(double x, const LineEquation& line) {
    if (line.b == 0.0) return {-1.0, -1.0};
    return {x, (-line.a * x - line.c) / line.b};
}

/// Reflect + clamp a projected ball position the same way
/// forcastball_long() does: mirror across the 0/220 and 0/180 field
/// boundaries, then clamp to the [7,213]x[7,173] in-bounds margin.
Vec2 reflectAndClampToField(Vec2 p) {
    if (p.x < 0)   p.x = -p.x;
    if (p.x > 220) p.x = 440 - p.x;
    if (p.y < 0)   p.y = -p.y;
    if (p.y > 180) p.y = 360 - p.y;
    if (p.x < 7)   p.x = 7;
    if (p.x > 213) p.x = 213;
    if (p.y < 7)   p.y = 7;
    if (p.y > 173) p.y = 173;
    return p;
}

} // namespace

BallForecast forecastLong(const BallForecast& tracked, Vec2 ball,
                          char mode, int time) {
    BallForecast out;
    out.trajectory = tracked.trajectory;
    double proV = tracked.velocity * 0.8;
    double proAngle = normalizeAngle2PI(tracked.angle);

    int proTimeZhen = 90;
    if (mode == 'z') proTimeZhen = time;
    if (mode == 's') proTimeZhen = 90 * time; // ~90 frames/sec conversion

    // D1a(2026-07-28): 拟合线 b==0(竖直/静止球)时 pointOnLineAtX 返回(-1,-1)哨兵,
    // 经反射钳制后落到左下角(7,7)——上下墙间竖直弹跳恰是最需预判的场景, 按它派车
    // 比不预测更糟。b==0 改走极坐标外推(方向角本就来自拟合, 不依赖 y=f(x) 参数化)。
    Vec2 proBall;
    if (out.trajectory.b == 0.0) {
        proBall = {ball.x + proV * std::cos(proAngle) * proTimeZhen,
                   ball.y + proV * std::sin(proAngle) * proTimeZhen};
    } else {
        proBall = pointOnLineAtX(ball.x + proV * std::cos(proAngle) * proTimeZhen,
                                 out.trajectory);
    }
    proBall = reflectAndClampToField(proBall);

    out.angle    = proAngle;
    out.position = proBall;
    out.velocity = proV;
    return out;
}

BallForecast forecastLong(const BallForecast& tracked, Vec2 ball) {
    // forcastball_long(FORCASTBALL*) hardcodes a 120-frame (~1s) horizon,
    // equivalent to the mode='z' overload called with time=120.
    return forecastLong(tracked, ball, 'z', 120);
}

// ── Bezier curves ────────────────────────────────────────────

std::vector<Vec2> bezierCurve(Vec2 p0, Vec2 p1, int n) {
    return geo::bezier1(p0, p1, n);
}

std::vector<Vec2> bezierCurve(Vec2 p0, Vec2 c, Vec2 p2, int n) {
    return geo::bezier2(p0, c, p2, n);
}

// D1c(2026-07-28): 变阶调度器——原版 bezier_n 按控制点数分派 0→一阶/1→二阶/2→三阶,
// 恰好吃下 forecastBallLong2 的至多2个撞墙点做平滑循迹路径。移植期漏项, 现补齐。
std::vector<Vec2> bezierCurve(Vec2 p0, const std::vector<Vec2>& control, Vec2 pn, int n) {
    switch (control.size()) {
        case 0:  return geo::bezier1(p0, pn, n);
        case 1:  return geo::bezier2(p0, control[0], pn, n);
        case 2:  return geo::bezier3(p0, control[0], control[1], pn, n);
        default: return geo::bezier1(p0, pn, n);   // 原版 default 同款降阶
    }
}

std::vector<Vec2> bezierCurve(Vec2 p0, Vec2 c1, Vec2 c2, Vec2 p3, int n) {
    return geo::bezier3(p0, c1, c2, p3, n);
}

// ═══════════════════════════════════════════════════════════════
//  多段弹墙预测 — 移植自 CDecisionMakingx::forcastball_long2() (line 15052)
// ═══════════════════════════════════════════════════════════════
///
/// 与 forecastLong() 的主要差异：
///   1. 速度衰减系数 0.85（forecastLong 用 0.8）
///   2. 精确计算每次撞墙的碰撞点坐标（用于路径规划与撞墙射门）
///   3. 处理角落同时撞击两面墙的情况（jiaocuoFlag 机制）
///   4. 最终 clamp margin 更紧（8cm vs 10cm）
///
/// 原版维护了大量全局状态（P_line/pro_Pwall/knock_num 等）；
/// 新版简化为返回 wallPoints + 最终 BallForecast，不再维护
/// 跨帧全局状态表。

BallForecast forecastBallLong2(const BallForecast& tracked, Vec2 ball,
                                char mode, int timeFrames,
                                std::vector<Vec2>& wallPoints) {
    BallForecast out;
    out.trajectory = tracked.trajectory;
    out.angle      = normalizeAngle2PI(tracked.angle);
    out.velocity   = tracked.velocity * 0.85;  // 原版 speed decay = 0.85

    // ── 时间换算 ──
    int proTimeZhen = 90;
    if (mode == 'z') proTimeZhen = timeFrames;
    if (mode == 's') proTimeZhen = 90 * timeFrames;

    double proAngle = out.angle;
    double proV     = out.velocity;

    // ── 沿轨迹线外推(D1a 2026-07-28: b==0 竖直球改极坐标外推, 同 forecastLong) ──
    Vec2 proBall;
    if (out.trajectory.b == 0.0) {
        proBall = {ball.x + proV * std::cos(proAngle) * static_cast<double>(proTimeZhen),
                   ball.y + proV * std::sin(proAngle) * static_cast<double>(proTimeZhen)};
    } else {
        proBall = pointOnLineAtX(
            ball.x + proV * std::cos(proAngle) * static_cast<double>(proTimeZhen),
            out.trajectory);
    }

    // ── 撞墙检测与反射 ──
    // 检测顺序与老版本一致：左壁 → 右壁 → 下壁 → 上壁
    // 每面墙都检查"碰撞点是否落在相邻墙的角落上"（jiaocuoFlag）

    auto wallX_at = [&](double wallX, Vec2 origin, double angle) -> Vec2 {
        Vec2 pt;
        pt.x = wallX;
        if (std::cos(angle) == 0.0)
            pt.y = origin.y;
        else
            pt.y = origin.y + (wallX - origin.x) * std::tan(angle);
        return pt;
    };

    auto wallY_at = [&](double wallY, Vec2 origin, double angle) -> Vec2 {
        Vec2 pt;
        pt.y = wallY;
        if (std::sin(angle) == 0.0)
            pt.x = origin.x;
        else
            pt.x = origin.x + (wallY - origin.y) / std::tan(angle);
        return pt;
    };

    constexpr double kWallMargin    = 2.5;
    constexpr double kWallLeft      = kWallMargin;
    constexpr double kWallRight     = 220.0 - kWallMargin;
    constexpr double kWallBottom    = kWallMargin;
    constexpr double kWallTop       = 180.0 - kWallMargin;

    // ── 1) 左壁 (x < 2.5) ──
    if (proBall.x < kWallLeft) {
        proBall.x = -proBall.x + 5.0;
        Vec2 wp = wallX_at(kWallLeft, ball, proAngle);
        // 角落处理：碰撞点是否超出上/下壁
        bool jiaocuo = false;
        if (wp.y > kWallTop) {
            wp.y = 360.0 - wp.y - 5.0;
            jiaocuo = true;
        }
        if (wp.y < kWallBottom) {
            wp.y = -wp.y + 5.0;
            jiaocuo = true;
        }
        if (!jiaocuo) wallPoints.push_back(wp);
        else          wallPoints.push_back({kWallLeft, wp.y});   // D1b: 记真实反射y(原写死左下角)
    }

    // ── 2) 右壁 (x > 217.5) ──
    if (proBall.x > kWallRight) {
        proBall.x = 440.0 - proBall.x - 5.0;
        Vec2 wp = wallX_at(kWallRight, ball, proAngle);
        bool jiaocuo = false;
        if (wp.y > kWallTop) {
            wp.y = 360.0 - wp.y - 5.0;
            jiaocuo = true;
        }
        if (wp.y < kWallBottom) {
            wp.y = -wp.y + 5.0;
            jiaocuo = true;
        }
        if (!jiaocuo) wallPoints.push_back(wp);
        else          wallPoints.push_back({kWallRight, wp.y});  // D1b: 右上角曾被记成右下角
    }

    // ── 3) 下壁 (y < 2.5) ──
    if (proBall.y < kWallBottom) {
        proBall.y = -proBall.y + 5.0;
        Vec2 wp = wallY_at(kWallBottom, ball, proAngle);
        bool jiaocuo = false;
        if (wp.x > kWallRight) {
            wp.x = 440.0 - wp.x - 5.0;
            jiaocuo = true;
        }
        if (wp.x < kWallLeft) {
            wp.x = -wp.x + 5.0;
            jiaocuo = true;
        }
        if (!jiaocuo) wallPoints.push_back(wp);
        else          wallPoints.push_back({wp.x, kWallBottom});  // D1b: 记真实反射x
    }

    // ── 4) 上壁 (y > 177.5) ──
    if (proBall.y > kWallTop) {
        proBall.y = 360.0 - proBall.y - 5.0;
        Vec2 wp = wallY_at(kWallTop, ball, proAngle);
        bool jiaocuo = false;
        if (wp.x > kWallRight) {
            wp.x = 440.0 - wp.x - 5.0;
            jiaocuo = true;
        }
        if (wp.x < kWallLeft) {
            wp.x = -wp.x + 5.0;
            jiaocuo = true;
        }
        if (!jiaocuo) wallPoints.push_back(wp);
        else          wallPoints.push_back({wp.x, kWallTop});     // D1b: 记真实反射x
    }

    // ── 边界收紧 (8cm margin) ──
    if (proBall.x < 8.0)  proBall.x = 8.0;
    if (proBall.x > 212.0) proBall.x = 212.0;
    if (proBall.y < 8.0)  proBall.y = 8.0;
    if (proBall.y > 172.0) proBall.y = 172.0;

    out.position = proBall;
    return out;
}

} // namespace fira::strategy
