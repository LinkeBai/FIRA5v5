#pragma once
/// @file PenaltyAreaGuard.hpp
/// @brief 禁区超时限制 — FIRA 规则：机器人在禁区内不能超过规定时间
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp:
///   - Aoidenterbiddenzone()      line 31380
///   - AoidenterbiddenzoneLC()    line 31486
///   - Outofforbiddenzonezq()     line 31321
///   - OutOfForbbidenZone()       line 28955
///
/// 规则约束：
///   - 防守机器人不能在自己的禁区内停留超过 3 秒
///   - 进攻机器人不能在对禁区内停留超过规定时间
///   - 超时后系统会强制机器人离开禁区

#include "core/Types.hpp"
#include <array>

namespace fira::strategy {

/// 禁区守门员 — 监控禁区超时并强制驱离
class PenaltyAreaGuard {
public:
    PenaltyAreaGuard();

    /// 更新禁区计时器
    /// @param robot      机器人当前位置
    /// @param robotIndex 机器人编号 (1-5)
    /// @param rect       禁区矩形区域 (世界坐标)
    /// @param maxTime    最大允许停留时间 (帧数, 默认 75 帧 = 3 秒)
    void update(const Pose2D& robot, int robotIndex,
                const Rect& rect, int maxTime = 75);

    /// 检查指定机器人是否必须离开禁区
    /// @returns true 如果机器人超时，必须立即离开
    bool mustLeave(int robotIndex) const;
    /// 策略节拍倍率(2026-07-27): 75帧=3s按25Hz标定, 高节拍等比放大
    void setRateScale(double s) { rateScale_ = (s > 0.1) ? s : 1.0; }

    /// 获取强制离开的目标点（禁区外最近的安全点）
    Vec2 getExitPoint(const Pose2D& robot, const Rect& rect) const;

    /// 为进攻方检查是否在对方禁区内（对方禁区无超时限制，但用于决策）
    bool isInOpponentPenaltyArea(Vec2 pos, FieldHalf half) const;

    /// 重置所有计时器
    void reset();

    /// 获取机器人在禁区内停留的帧数
    int timeInPenalty(int robotIndex) const { return timer_[robotIndex]; }

private:
    std::array<int, 12> timer_;        // 每个机器人的禁区计时器 (帧)
    double rateScale_ = 1.0;
    std::array<bool, 12> wasInside_;   // 上一帧是否在禁区内
};

// ── 忠实移植自旧版的 4 个"绕/退禁区"自由函数（世界系，就地改 pt）──
int outOfForbiddenZone(const Pose2D& robot, Vec2& pt);                                   // 旧 OutOfForbbidenZone
int outOfForbiddenZoneZq(Vec2 robotpt, const Rect& rect, int i, int sign,
                         Vec2 target, int& j, Vec2& pt);                                 // 旧 Outofforbiddenzonezq
int avoidEnterForbiddenZone(Vec2 robotpt, const Rect& rect, int i, Vec2& pt);           // 旧 Aoidenterbiddenzone
int avoidEnterForbiddenZoneLC(Vec2 robotpt, const Rect& rect, int i, Vec2& pt);         // 旧 AoidenterbiddenzoneLC

} // namespace fira::strategy
