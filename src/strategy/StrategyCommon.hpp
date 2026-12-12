#pragma once
/// @file StrategyCommon.hpp
/// @brief 策略模块公共头 — 场地常量 using 声明
/// @date 2026-07-08
///
/// 每个策略 .cpp 文件包含此头即可使用场地常量

#include "core/Types.hpp"

namespace fira::strategy {

// Bring field constants into strategy namespace
using fira::field::wallleft;
using fira::field::wallright;
using fira::field::walltop;
using fira::field::wallbottom;
using fira::field::CENTER_X;
using fira::field::CENTER_Y;
using fira::field::LINE1;
using fira::field::LINE2;
using fira::field::LINE3;
using fira::field::LINE4;
using fira::field::BOUND1;
using fira::field::BOUND2;
using fira::field::G_OFFSET;
using fira::field::GOAL_DN_LINE;
using fira::field::GOAL_UP_LINE;
using fira::field::GOALL_DN_LINE;
using fira::field::GOALL_UP_LINE;
using fira::field::GOAL_Y_WIDTH_M;
using fira::field::GOAL_Y_WIDTH_L;
using fira::field::GOAL_X_WIDTH_M;
using fira::field::GOAL_X_WIDTH_L;
using fira::field::DAJINGQU;
using fira::field::XIAOJINGQU;
using fira::field::GOAL_LINE_X;
using fira::field::GOAL_Y_MIN;
using fira::field::GOAL_Y_MAX;
using fira::field::gVMAX;
using fira::field::DAJINGQU;
using fira::field::XIAOJINGQU;
using fira::field::GOAL_DN_LINE;
using fira::field::GOAL_UP_LINE;
using fira::field::GOALL_DN_LINE;
using fira::field::GOALL_UP_LINE;
using fira::field::Tperiod;
using fira::field::BoundMinDist;
using fira::field::CORNERANGLE;
using fira::field::BACKANGLE;
using fira::field::FORTHANGLE;

// ═══════════════════════════════════════════════════════════════
//  跨帧 static 复位机制(忠实旧版 reset=对象重建 → 一切成员归零)
// ═══════════════════════════════════════════════════════════════
// 旧 CDecisionMakingx 的跨帧状态全是成员, 复位=重建对象。新版散落各 .cpp 的
// 函数级 static 无法从外部清 → engine.reset() 后带脏状态(钉位/蓄力/标志跨局残留;
// frame_diff 跨序列污染即此)。机制: 全局"复位代数" + 自复位声明宏。
int  strategyResetGen();      ///< 当前复位代数
void bumpStrategyResetGen();  ///< 复位所有 FIRA_RESETTABLE 状态(engine.reset 调)

/// 声明"可复位跨帧 static": 语义 = 旧版成员变量(reset 即回初值)。
/// 用法: 把 `static int j = 0;` 换成 `FIRA_RESETTABLE(int, j, 0);`
// 可交换上下文注册(自博弈基建, 2026-07-15): 声明见 StrategyContext.hpp。
// FIRA_RESETTABLE 变量首次执行时自注册{地址,字节}(值+伴生代数一起), 使双引擎
// 上下文切换能整体位拷贝换入换出——代数机制只隔离复位时序, 不隔离实例。
// (本文件已处于 fira::strategy 命名空间内——不得再嵌套开 namespace fira,
//  否则会生成 fira::strategy::fira 劫持全库的 ::fira 限定查找)
bool registerCtxVar(void* p, decltype(sizeof(int)) n);

#define FIRA_RESETTABLE(TYPE, NAME, ...)                                        \
    static TYPE NAME = __VA_ARGS__;                                             \
    {                                                                           \
        static int NAME##_resetGen_ = ::fira::strategy::strategyResetGen();     \
        static bool NAME##_ctxReg_ =                                            \
            (::fira::strategy::registerCtxVar(&NAME, sizeof(NAME)),             \
             ::fira::strategy::registerCtxVar(&NAME##_resetGen_, sizeof(int))); \
        (void)NAME##_ctxReg_;                                                   \
        if (NAME##_resetGen_ != ::fira::strategy::strategyResetGen()) {         \
            NAME = __VA_ARGS__;                                                 \
            NAME##_resetGen_ = ::fira::strategy::strategyResetGen();            \
        }                                                                       \
    }

} // namespace fira::strategy
