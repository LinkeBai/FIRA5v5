#pragma once
/// @file FormationManager.hpp
/// @brief 阵型管理器 — 阵型选择与角色映射
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp 的 taskDecompose() + formInterpret()

#include "core/Types.hpp"
#include <array>

namespace fira::strategy {

/// Role numbers (matching original charInterpret switch cases).
enum class Role : int {
    Goalie      = 1,
    Defender    = 2,
    LeftBack    = 3,
    RightBack   = 4,
    Midfielder  = 5,
    Attacker    = 6,
    LeftWing    = 7,
    RightWing   = 8,
    Sweeper     = 9,
    Playmaker   = 10,
    // ... extended roles 11-207 from original
    NUM_ROLES   = 207
};

/// Formation definition — maps the 5 robot slots to role numbers.
struct Formation {
    int formNumber;
    int roles[5];  // role numbers for each position
};

/// Determine which formation to use based on ball zone and game config.
/// 常规比赛：阵型号 = 区号(1-32)；开球/定位球阶段：100-109。
/// @param zone       ball zone (1-32 from ZoneClassifier)
/// @param startMode  current set-piece mode
/// @param startState attack/defense（决定开球阵型 100/101 等）
/// @param isKickoff  whether we are in kickoff / set-piece phase
/// @param dqDirect   点球抽签方向 DEDQDirect (0=右拐→108, 2=左拐→109, 其余=直线→102)
/// @param startTimer 开球窗口帧计数(旧 taskDecompose timer): 点球进攻 timer>11 后
///                   由弧线开局(108/109)转直冲(102)。默认 0=窗口首帧语义。
/// @returns formation number (1-32 或 100-109)
int selectFormation(int zone, StartMode startMode, StartState startState,
                    bool isKickoff, int dqDirect = 1, int startTimer = 0);

/// Convert formation number to role array (忠实移植 formInterpret)。
/// @param formNumber  formation number output by selectFormation()
/// @param iWarningFlag 我方防守框挤压标志(0=挤压)，切换角色排布
/// @param down        球的上下运动趋势(1/-1/0)
/// @param flag1       球是否向我方运动
/// @param ball        球当前位置(世界坐标)
/// @param startState  攻防状态(部分定位球阵型用)
/// @returns array of 5 role numbers (老版 charInterpret 编号，[4]=守门员12)
std::array<int, 5> interpretFormation(int formNumber, int iWarningFlag,
                                      int down, int flag1, Vec2 ball,
                                      StartState startState);

/// Get the default formation (all positions).
Formation getDefaultFormation();

} // namespace fira::strategy
