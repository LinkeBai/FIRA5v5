#pragma once
/// @file OpponentModel.hpp
/// @brief 对手感知器 —— 每帧从对手 5 车位姿/速度提取阵型特征并在线分类。
/// @date 2026-07-14
///
/// 【定位】"世界决策模型"的感知层: 时刻检查对手阵型(位置/方向/速度), 输出
/// 可解释的阵型原型(archetype), 供决策库(按原型选参数档/战术)查表。
/// 规则式分类+滞回(连续 N 帧同判才切换), 确定性、可离线在 match_sim 验证。
///
/// 【坐标】世界系(我门 x=0)。速度由调用方喂帧差(cm/帧, ×25=cm/s)。
#include "core/Types.hpp"
#include <array>

namespace fira::strategy {

enum class OppArchetype : int {
    Balanced  = 0,   ///< 均衡/未知
    AllOut    = 1,   ///< 高压全攻: 多车压入我方半场且向我门推进
    Turtle    = 2,   ///< 龟缩防守: 重心深居本方, 侵略度低
    WingUp    = 3,   ///< 侧重上路(y 大)
    WingDown  = 4,   ///< 侧重下路(y 小)
};
static constexpr int kOppArchetypeCount = 5;

struct OpponentEstimate {
    OppArchetype archetype = OppArchetype::Balanced;
    // 特征(每帧更新, 供 UI/日志/决策库)
    double lineX      = 220.0;  ///< 对手最前压场上车的 x(防线/锋线深度, 越小越逼近我门)
    double centroidX  = 165.0;  ///< 对手场上车重心 x
    double centroidY  = 90.0;   ///< 重心 y
    double spreadY    = 0.0;    ///< y 散布(展开程度)
    double aggression = 0.0;    ///< 朝我门平均速度分量 cm/s(正=压过来)
    int    inOurHalf  = 0;      ///< 在我方半场(x<110)的对手车数
    double avgSpeed   = 0.0;    ///< 对手平均速率 cm/s
    double peakSpeed  = 0.0;    ///< 对手巅峰速率(缓衰减): 队伍"能力特质", 区别于瞬时状态
    std::array<Vec2, 5> vel{};  ///< 逐车平滑速度 cm/s(跟踪器槽位序): 战术层前瞻用

    // ── 逐对手运动学池化特征(2026-07-16, 条件化策略矩阵输入; 用户硬要求①) ──
    // 排列不变设计: 跟踪器槽位不保证身份恒定, 原始 5×4 矩阵会把"谁是几号"的
    // 排列噪声灌进策略——池化量只对"整体在干什么"敏感, 对槽位排列免疫。
    double maxApproach   = 0.0; ///< 最快逼近车的朝我门速度 cm/s(max(-vx), 下限0)
    int    nApproaching  = 0;   ///< 正在压来的车数(vx < -15cm/s)
    double nearBallSpeed = 0.0; ///< 离球最近对手的速率 cm/s(需喂球位, 否则0)
    double nearGoalDist  = 220; ///< 最近对手到我门(0,90)的距离 cm(威胁贴脸度)

    // ── 观测置信度(2026-07-16, 用户硬要求②"检测不到也不崩"的数学契约载体) ──
    // "本帧有效更新"的 EMA∈[0,1]: 对手缺席/静止画面/未成熟 → 衰向 0。
    // 条件化策略以 conf 缩放增量: conf=0 ⇒ 参数逐位=忠实基线(可断言恒等式)。
    double obsConf = 0.0;
};

class OpponentModel {
public:
    /// 每帧喂对手位置(cur)与上一帧位置(prev), index 0-4=对方车1-5。
    /// framesPerSec 默认 25(40ms 帧)。ballPos 供 nearBallSpeed 特征(可缺省)。
    void observe(const std::array<Vec2, 5>& cur,
                 const std::array<Vec2, 5>& prev,
                 double framesPerSec = 25.0,
                 Vec2 ballPos = Vec2{-1, -1});

    const OpponentEstimate& estimate() const { return est_; }
    void reset();       ///< 软复位(进球重开等): 保留 peakSpeed 特质
    void hardReset();   ///< 硬复位(换对手/新比赛): 全清

private:
    OpponentEstimate est_{};
    OppArchetype pending_ = OppArchetype::Balanced;
    int pendingCount_ = 0;      // 滞回: 新原型连续帧计数
    int warm_ = 0;              // 前几帧速度不可信
    int mature_ = 0;            // 活跃观察帧计数: 特征(尤其 peakSpeed)成熟前不切原型
    std::array<double, 3> spdWin_{};  // 最近 3 个活跃帧均速: peakSpeed 取窗口最小值,
    int spdWinN_ = 0;                 // 抗真机对手下标乱序造出的 1~2 帧假速度尖峰
    std::array<Vec2, 5> velEma_{};    // 逐车速度 EMA(战术层前瞻的源)
};

} // namespace fira::strategy
