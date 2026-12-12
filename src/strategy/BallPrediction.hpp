#pragma once
/// @file BallPrediction.hpp
/// @brief 球轨迹预测 — 14帧回归/长程预测/Bezier 路径规划
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp 的 forcastball14(), forcastball_long(),
/// bezier1/2/3/n()

#include "core/Types.hpp"
#include "core/Geometry.hpp"
#include <vector>
#include <deque>

namespace fira::strategy {

/// Predict ball position N steps ahead using current velocity estimate.
/// @param ball      current ball position
/// @param prevBall  previous ball position (used to estimate velocity)
/// @param steps     number of 40ms steps to predict forward
/// @returns predicted ball position after `steps` frames.
Vec2 forecastBall(Vec2 ball, Vec2 prevBall, int steps = 1);

/// Forecast ball trajectory with rolling history.
/// Maintains up to 14 frames of history to compute velocity and direction.
/// forecast()/velocity()/direction()/predict() are all derived from the
/// same 14-frame regression fit ported from CDecisionMakingx::forcastball14()
/// (equivalent to the legacy `ballCharacter` struct, refit on every observe()
/// rather than once per frame in preProcess14() — same math, called lazily).
class BallTracker {
public:
    /// Add a new ball observation.
    void observe(Vec2 ball);

    /// Predict ball position N steps (40ms frames) ahead, extrapolating
    /// linearly along the fitted trajectory at the current velocity()
    /// (which is already in cm per strategy frame — see velocity()).
    Vec2 predict(int steps = 1) const;

    /// Current velocity estimate, in **cm per strategy frame (= 每视觉帧)**.
    /// ★2026-07-28 注释订正★ 此前写作 "cm per 40ms frame" 是移植期(07-06)的
    /// 笔误, 并直接误导了后续多轮审计(有人据此推断"90Hz下单位断裂3.6倍, 应乘
    /// rateScale 复位"——错的)。事实: 原版 CDecisionMakingx 逐视觉帧运行
    /// (FIRADlg.cpp:3929 Startx 内联在 IdentifyAll 之后, GrabThreadProc 无节流),
    /// 原作者自注相机 77-100fps(DecisionMakingx.cpp:15009 "90是帧与秒的转换系数")
    /// ⇒ 本量的时间基准就是视觉帧长, 从来不是 40ms。我们现在 strategyHz=90
    /// (实测~96Hz)正落在原生带内, 是更忠实的节拍。
    /// ★严禁★ 对本量及任何消费它的原版阈值(Goalkeeper 8/12.5/15、Shooting
    /// 1.5/0.6/2.0 等)按 25Hz 做单位换算或补 frS()——那会把球速项相对原版标定
    /// 推向相反方向的错误侧。frS() 只服务我方新增的帧常数。
    Vec2 velocity() const;

    /// Get trajectory direction angle (rad).
    double direction() const;

    /// Get the ball forecast structure (compatible with FORCASTBALL /
    /// legacy `ballCharacter`). Pads history with repeated first-observation
    /// samples until 14 real frames are available, matching preProcess14()'s
    /// startup behavior (ii==1 case fills all 14 slots with the first ball).
    BallForecast forecast() const;

    /// True if the ball's X position has decreased monotonically over the
    /// last three sampled points, 3 frames apart (i.e. heading toward the
    /// X=0 wall). Ported from the `flag_1` local variable computed at the
    /// top of CDecisionMakingx::charPerformance() — several role-cost cases
    /// (4, 5/6, 23, 60 in RoleAllocator.cpp) gate ball-trajectory lookahead
    /// on this flag.
    bool approachingLeftWall() const;

    /// Ball's recent turning sense relative to the fixed point (220,90),
    /// compared across the same 3 history samples used by
    /// approachingLeftWall() (6 frames apart). Returns 1, -1, or 0 (no
    /// clear trend — the legacy code left its `clock` variable at its
    /// initial value of 1 in this case, so a caller wanting exact legacy
    /// behavior should treat 0 the same as 1).
    /// Ported from the `clock` computation at the top of
    /// CDecisionMakingx::New_QuickCurve() (line 33510-33521).
    int clockTrend() const;

    /// Clear history.
    void reset();

private:
    static constexpr size_t kMaxHistory = 14;
    std::deque<Vec2> history_;
};

/// Long-horizon ball position forecast: extrapolates `tracked`'s fitted
/// trajectory forward ~120 frames (~1s) at 0.8x its estimated velocity,
/// reflecting off the field walls and clamping to the in-bounds margin.
/// Ported from CDecisionMakingx::forcastball_long(FORCASTBALL*).
/// @param tracked  current trajectory fit, e.g. BallTracker::forecast()
/// @param ball     current ball position
BallForecast forecastLong(const BallForecast& tracked, Vec2 ball);

/// Long-horizon forecast variant with an explicit time horizon.
/// Ported from CDecisionMakingx::forcastball_long(FORCASTBALL*, char, int).
/// @param mode  'z' = `time` is a frame count directly;
///              's' = `time` is seconds, converted at 90 frames/sec
/// @param time  horizon value, interpreted per `mode`
BallForecast forecastLong(const BallForecast& tracked, Vec2 ball,
                          char mode, int time);

/// Generate Bezier curve points for smooth path planning.
/// Ported from bezier1/2/3/n() in DecisionMakingx.cpp.
std::vector<Vec2> bezierCurve(Vec2 p0, Vec2 p1, int numPoints);
std::vector<Vec2> bezierCurve(Vec2 p0, Vec2 control, Vec2 p2, int numPoints);
std::vector<Vec2> bezierCurve(Vec2 p0, Vec2 c1, Vec2 c2, Vec2 p3, int numPoints);
/// 变阶调度器(D1c, 原版 bezier_n): 按控制点数 0/1/2 分派一/二/三阶, 其余降一阶。
std::vector<Vec2> bezierCurve(Vec2 p0, const std::vector<Vec2>& control, Vec2 pn, int numPoints);

// ═══════════════════════════════════════════════════════════════
//  多段弹墙预测
// ═══════════════════════════════════════════════════════════════

/// 多段弹墙球轨迹预测 — 模拟球在场地上弹墙的完整路径。
/// 移植自 DecisionMakingx.cpp CDecisionMakingx::forcastball_long2() (line 15052)
///
/// 与 forecastLong() 的区别：
///   - 速度衰减系数不同：0.85（forecastLong 用 0.8）
///   - 记录每一次撞墙点的坐标列表（用于路径规划与避障）
///   - 额外检测同时撞击两面墙（角落）的情况
///   - 边界处理后 clamp 到更紧的 margin（8cm vs forecastLong 的 10cm）
///
/// @param tracked     当前球轨迹拟合结果（BallTracker::forecast()）
/// @param ball        球当前位置
/// @param mode        'z' = time 为帧数直接值; 's' = time 为秒数（按 ~90帧/s 换算）
/// @param timeFrames  'z' 模式下为帧数，'s' 模式下为秒数
/// @param wallPoints  out: 记录的撞墙点坐标列表（按碰撞顺序），传入引用
/// @returns 更新后的 BallForecast（position=最终位置, velocity=衰减后速度,
///          angle=最终方向, trajectory=当前轨迹线）
///
/// @note 原版有全局变量 P_line/pro_Pwall/knock_num 管理撞墙历史和
///       方向变化追踪；新版简化为返回撞墙点列表 + 最终预测结果，
///       不再维护跨帧全局状态。
BallForecast forecastBallLong2(const BallForecast& tracked, Vec2 ball,
                                char mode, int timeFrames,
                                std::vector<Vec2>& wallPoints);

} // namespace fira::strategy
