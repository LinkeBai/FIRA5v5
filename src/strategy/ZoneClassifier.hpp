#pragma once
/// @file ZoneClassifier.hpp
/// @brief 场地区域分类器 — 球位置 → 战术区域编号 (1–12)
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp CDecisionMakingx::GetAreaNo() (line 15638)

#include "core/Types.hpp"

namespace fira::strategy {

/// Classify the ball position into a zone number.
/// @param ball  Ball position in world coordinates (cm).
/// @param half  Which side we are defending.
/// @returns Zone number 1-12.
int classifyZone(Vec2 ball, FieldHalf half = FieldHalf::Left);

/// Human-readable zone name for debugging.
const char* zoneName(int zone);

/// 边界区域分类 — 忠实移植老版 GetBoundAreaNo() (DecisionMakingx.cpp:23027)。
/// 把场地按靠哪面墙分成 8 个边界区，供边界推球(boundPushBall)选推球方向。
/// 区号布局（左上=1，见原注释）：
///   上半场: 左墙=1 上墙=2 右墙=3 中间=7
///   下半场: 左墙=4 下墙=5 右墙=6 中间=8
/// @param pt  球（或点）的世界坐标
/// @returns 边界区号 1-8
int boundAreaNo(Vec2 pt);

} // namespace fira::strategy
