#pragma once
/// @file PerformanceTables.hpp
/// @brief 角色性能查表 — 移植 DecisionMakingx.h 中的 100 个数组
/// @date 2026-07-06
///
/// 原代码: DecisionMakingx.h 中声明的 charPerformancescore* 系列数组
/// 每个数组有 285 个 double 元素，代表不同参数组合下的角色成本
///
/// 数组命名规则: charPerformancescoreABC
///   A   = 角色编号 (0-17)
///   BC  = 参数索引 (00-90, 间隔 10)
///
/// 位置对应:
///   [0]   = 距离权重
///   [1]   = 角度权重
///   [2]   = 边界距离
///   [3-4] = 禁区偏移
///   [5-9] = 角色特定参数
///   [10-284] = 查表值

#include <array>
#include "core/Types.hpp"

namespace fira::strategy {

/// 获取指定角色和参数索引的查表数据
/// @param role       角色编号 (0-17)
/// @param paramIdx   参数索引 (0-9)
/// @param tableIdx   查表索引 (0-284)
/// @returns 查表值
double lookupPerformance(int role, int paramIdx, int tableIdx);

/// 使用查表计算角色性能成本
/// 原 charPerformance() line 16718
/// @param role       角色编号
/// @param robot      机器人位姿
/// @param robotNo    机器人编号
/// @param ball       球位置
/// @param targetPt   角色目标位置
/// @returns 成本值 (越低越好)
double computePerformanceTable(int role, const Pose2D& robot, int robotNo,
                                Vec2 ball, Vec2 targetPt);

/// 初始化查表数据 (从原代码的数组初始化)
void initPerformanceTables();

/// GetCharPerformance 忠实移植 (原 DecisionMakingx line 23329)
/// 角度×距离查表: 车->球连线夹角(angle)、车头->球夹角(angle2)分桶后查 285 维距离表
/// @param no       角色号(旧版函数体内未使用, 仅保留签名)
/// @param myRobot  小车位姿(用 theta 计算车头夹角)
/// @param ball     球位置
/// @param dpt      目标点
/// @returns 查表成本 (越低越好)
double getCharPerformance(int no, const Pose2D& myRobot, Vec2 ball, Vec2 dpt);

} // namespace fira::strategy
