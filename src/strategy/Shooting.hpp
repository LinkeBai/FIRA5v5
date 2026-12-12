#pragma once
/// @file Shooting.hpp
/// @brief 射门模块 — 移植自 DecisionMakingx.cpp
/// @date 2026-07-06 / 2026-07-07 复核
///
/// 2026-07-07 复核结论：之前这份文件头注释写的"全部移植"不准确。逐条对照
/// 老版本源码后发现，除下面明确标注 ✅ 的两个函数外，其余全部是另起炉灶
/// 写的简化版（只是变量名和被调用点碰巧和老版本对得上，控制律本身不同），
/// 未来复核/移植时请勿假设"能编译过、看起来像"就等于"忠实移植"，务必去
/// 老版本对应行号逐行核对。
///
/// 2026-07-07 全量复核完成状态（逐条对照老版本源码确认）：
///
///   CS_CurveShoot()        line 27869        — 曲线射门 (主力射门)      ✅ 已忠实移植 → curveShoot()
///   EndProcess()           line 3067-3321     — 末端精细对齐            ✅ 已忠实移植 → endProcess()
///   CS_CurveShootfball()   line 27653-27868   — 带球速预测的曲线射门     ✅ 已忠实移植 → curveShootForecast()（无调用点）
///   New_EndProcess()       line 31706-32093   — 新末端处理(对方门将感知) ✅ 已忠实移植 → newEndProcess()
///   New_QuickCurve()       line 33481-33636   — 贴身微调转向            ✅ 已忠实移植 → newQuickCurve()
///   Vect_MidShoot1()       line 2227-2311     — 中路 fyp 曲线接近       ✅ 已忠实移植 → midShoot1()（唯一被调用的变体）
///   ToCatchBall()          line 31670-31699   — 贴身扑球                ✅ 已忠实移植 → toCatchBall()
///   choosebestpt()         line 31609-31668   — 按对手分布选射门角      ✅ 已忠实移植 → selectShootTargetSmart()
///   Vect_MidShoot()        line 2353          — 中路射门                ⚪ 死代码（整个被注释包裹，从未编译），非移植
///   Vect_MidShoot2()       line 25464         — 中路射门变体2           ⚪ 死代码（零调用点），非移植
///   FG_EndProcess()        line 3568          — 守门员末端处理          ⚪ 死代码（整个被注释包裹），fgEndProcess()占位不变
///   QuickCurve()           line 32975         — 快速曲线                ⚪ 死代码（整个被注释包裹），quickCurveShoot()占位不变
///   New_QuickCurve2zone()  line 33858         — 双区快速曲线            ⚪ 死代码（零调用点），newQuickCurve2Zone()占位不变
///   GetMidPoint() ×2重载   line 3797/3867     — 射门中位点              ⚪ 死代码（整个被注释包裹+唯一调用点也是死代码），getMidPoint()占位不变
///
/// "死代码"指老版本源码里该函数体被 `/* 注：以后可能会用到 */` 注释包裹
/// （从未编译进最终二进制），或函数已定义但全源码零调用点（孤立未使用）；
/// 这两种情况都不存在"忠实移植"的意义，新版对应位置保留原来的简化版占位。

#include "core/Types.hpp"
#include <array>

namespace fira::strategy {

// ── 射门目标选择 ───────────────────────────────────────

Vec2 selectShootTarget(Vec2 ball, FieldHalf half = FieldHalf::Left);

/// 原 choosebestpt() line 31609-31668 — 逐行核对移植（2026-07-07）。
/// 从机器人向三个球门参考点 (220,90)/(220,110)/(220,70) 连线，统计
/// x>=180 的对方机器人落在"上半区"还是"下半区"，射向对手较少的一侧；
/// 双方数量相等时用对方守门员 Y 坐标 tie-break。
/// @param robot 机器人当前位姿（老版本的三条参考线以机器人为起点，
///        不是以球为起点——这是此前占位实现里搞错的地方）
Vec2 selectShootTargetSmart(const Pose2D& robot, Vec2 ball,
                            const std::array<Vec2, 5>& oppRobots,
                            int numOpponents,
                            double oppGoalieY = 0.0);

/// 原 Startx() line 14603-14611 对方门将识别 —— 逐行照搬。
/// 世界系。初值 {150,0}；扫对手，取落在对方球门框内
/// (x∈(205,225) 且 y∈(65,115)) 者当门将（多个命中取最后一个，同旧版循环覆盖）。
/// 未识别则 y 保持 0，下游 newEndProcess/choosebestpt 按 `.y!=0` 判断是否已识别。
Vec2 identifyOppGoalie(const std::array<Vec2, 5>& oppRobots, int numOpp);

// ── 曲线射门 ────────────────────────────────────────────

/// 原 CS_CurveShoot() line 27869 — 曲线弧线接近 + 射门
/// @param endProcess    对应老版本的 IfEndprocess：true 时启用"球速补偿"和
///        末端精细对齐（对应老版本 IfEndprocess=1）；false 时跳过两者
///        （老版本的 IfEndprocess 实际是三态 <0/0/>0，这里简化成两态，
///        取的是两态里最常见的调用值）
/// @param ballForecast  当前球轨迹预测（BallTracker::forecast()），用于
///        "球速向量补偿"——老版本用 ballCharacter.velocity/angle 把机器人
///        的目标朝向和球的运动方向做向量合成，追前置量；不传则等价于球
///        静止（老版本 ballCharacter.velocity<=0.1 时也会跳过这一步）。
/// @note  本函数结尾老版本会无条件调用 New_QuickCurve()，endProcess=true
///        时还会调用 New_EndProcess()——这两个函数本身有几百行、依赖对方
///        守门员位置等新版目前没有的状态，尚未移植，这里仍用之前的简化版
///        newEndProcess() 顶替，不算忠实移植的一部分；结尾的 New_QuickCurve()
///        已在 2026-07-07 忠实移植（newQuickCurve()），已接回调用。
/// @param clockTrend 见 newQuickCurve()/BallTracker::clockTrend()
void curveShoot(const Pose2D& robot, Vec2 ball, Vec2 shootTarget,
                bool endProcess, WheelVelocity& output,
                const BallForecast& ballForecast = BallForecast{},
                int clockTrend = 1);

/// 原 CS_CurveShootfball() line 27653-27868 — 带球速补偿的曲线射门。
/// 2026-07-07 逐行核对移植；结构上和 curveShoot() 接近但有真实差异：
/// 圆心用中垂线交点法（不是角度法）、球速补偿用固定系数 25（不是
/// qiusubi=42）、多了按角度误差动态调整的 kp4new、多了 vx=385 防打滑限速。
/// @param fball      预测球位置（接近速度按机器人到 fball 的距离计算）
/// @param hitwall    老版本此参数在函数体内从未被引用，是死参数，忠实保留
/// @param ifEndProcess 对应老版本 IfEndprocess：>=0 时启用 ka 精细化，
///        !=0 时结尾叠加 New_EndProcess()（未忠实移植，用 newEndProcess() 顶替）
/// @note 结尾的 New_QuickCurve() 已忠实移植（newQuickCurve()），已接回调用。
/// @note 该函数在新版目前没有任何调用点（孤立、未接入 RoleExecutor）。
void curveShootForecast(const Pose2D& robot, Vec2 ball,
                        Vec2 fball, Vec2 directionPt,
                        int hitwall, WheelVelocity& output,
                        int ifEndProcess = 1,
                        const BallForecast& ballForecast = BallForecast{},
                        int clockTrend = 1);

// ── 中路射门 ────────────────────────────────────────────

/// 原 Vect_MidShoot() line 2353 — @note 2026-07-07 复核：这个函数在老版本
/// 里整个被包在 `/* 注：以后可能会用到 */` 的注释块中，从未编译进最终
/// 二进制、也没有任何调用点——是彻底的死代码，不存在"忠实移植"这回事。
/// 保留这个简化版占位不变。
void midShoot(const Pose2D& robot, Vec2 ball, Vec2 shootTarget,
              WheelVelocity& output);

/// 原 Vect_MidShoot1() line 2227-2311 — 中路 fyp 曲线接近 + 贴身扑球。
/// 2026-07-07 复核：这是 Vect_MidShoot 三个变体里唯一真正被调用的
/// （RoleExecutor case 2），已逐行核对移植。
/// @param ballForecast     球轨迹，用于扑球判定阈值 (velocity>1.5)
/// @param oppRobots,numOpp 对方机器人位置，用于"对手贴身逼抢→直接扑球"判定
/// @param ballApproaching  球是否连续几帧朝我方运动（原 oldBallPt[0..6] 判断）
/// @param endProcessActive 对应老版本全局 `EndProcessFlag==0` 的取反；默认
///        false 表示"当前不在末端处理状态"，是最常见情况
/// @note 原函数每 ~50 帧（ball.x>185 时重置计数）用 choosebestpt() 重新选一次
///       射门目标，现已接到忠实移植的 selectShootTargetSmart()（2026-07-07）。
void midShoot1(const Pose2D& robot, Vec2 ball, WheelVelocity& output,
               const BallForecast& ballForecast = BallForecast{},
               const std::array<Vec2, 5>& oppRobots = {},
               int numOpp = 0, bool ballApproaching = false,
               bool endProcessActive = false, Vec2 oppGoalie = {0.0, 0.0},
               const std::array<Vec2, 7>& ballHist = {});

/// 原 Vect_MidShoot2() line 25464 — @note 2026-07-07 复核：定义存在但在
/// 整个老版本源码里找不到任何调用点，属于孤立未使用代码（跟 Vect_MidShoot
/// 不同，这个没被注释掉，只是没人调用），忠实移植的价值存疑，保留这个
/// 简化版占位不变。
void midShoot2(const Pose2D& robot, Vec2 ball, Vec2 dpt,
               int endP, WheelVelocity& output);

/// 原 ToCatchBall() line 31670 — 贴身扑球：移动到机器人与球的中点，
/// 球速越快终点速度补偿越大；ifEndProcess=1 时叠加末端处理。
/// 供 midShoot1() 在检测到对手贴身逼抢球时调用。
void toCatchBall(const Pose2D& robot, Vec2 ball, int ifEndProcess,
                 WheelVelocity& output,
                 const BallForecast& ballForecast = BallForecast{},
                 Vec2 oppGoalie = {0.0, 0.0});

// ── 末端处理 ────────────────────────────────────────────

/// 原 EndProcess() line 3067-3321 — 接近球后的最终射门对齐
/// @param ifEndProcess  对应老版本第一个参数 `i`：>0 时才做近距离精细角度
///        对齐（旋转微调 + 加速斜坡）；老版本调用点观察到的实际取值都是 1，
///        默认给 1。
/// @param oppGoalie     对方守门员位置，用于动态选择射门瞄准 Y 坐标；
///        老版本用 `OpponentGoalKeeper.y!=0` 判断"是否已识别对方守门员"，
///        新版目前没有对方守门员识别模块，默认 {0,0} 等价于"未识别"，
///        与老版本在同样情况下的行为一致（不是简化，是如实反映现状）。
/// @note  `shootTarget` 形参和老版本一样，在函数体内没有被使用
///        （目标点固定用球门线中点 wallright/2 计算，是老版本本身的写法）。
void endProcess(const Pose2D& robot, Vec2 shootTarget,
                Vec2 ballPt, WheelVelocity& output,
                int ifEndProcess = 1, Vec2 oppGoalie = {0.0, 0.0});

/// 老版 CDecisionMakingx::EndProcessFlag 的读取/复位接口（TU 级镜像，见 .cpp）。
/// endProcess/newEndProcess/endProcessForHitMid 在忠实的"末端射门"分支里写它；
/// StrategyEngine 每车执行角色后读走、按车存一帧，供下一帧评分锁死当前射手。
int  lastEndProcessFlag();
void resetEndProcessFlag();
int  dbgNepCalls();   ///< 诊断: newEndProcess 累计调用次数
int  dbgNepTime();    ///< 诊断: nep_time 蓄力计数

/// 复位所有射门末端/接近函数的跨帧 static 到"刚上电"状态。
/// 供隔离测试(micro-table 逐点探针)在每点前调用, 与旧版 probeRole 的 reset() 对齐,
/// 使有状态射门 role(1/2/11…)的单帧对照可信。比赛主循环【不要】调它。
void resetShootStatics();

/// 原 New_EndProcess() line 31706 — 新末端处理
/// 增加对方门将位置感知 + 角度系数自适应
/// 2026-07-07 逐行核对老版本 New_EndProcess()（line 31706-32093，388行）
/// 重写。老版本用了三类跨帧持久状态，这里同样用函数局部 static 复现：
/// `time`/`endtimes`（贴身微调的加速斜坡与"最近是否命中过"计数）、
/// `endprocessV`/`endprocessRobotPos`（进入微调状态那一刻的球速快照）。
/// `oppRobots`/`numOpp` 是老版本占位签名里就有、但函数体内从未被引用的
/// 死参数，原样保留不用。
/// @param oppGoalie 对方守门员位置，同 endProcess()；默认 {0,0} = 未识别
/// @note 老版本这里有 4 处 `sqrt(v² - 4*(vx+vxup))`：当轮速不够大时根号
///       内为负，老版本本身就会产生 NaN（不是移植引入的新问题）。经与
///       用户确认，这里在 sqrt 前加 `std::max(0.0, ...)` 保护，是唯一一处
///       主动偏离原始数值行为的地方，专门加了注释标注。
void newEndProcess(const Pose2D& robot, Vec2 shootTarget,
                   Vec2 ballPt, int flag,
                   const std::array<Vec2, 5>& oppRobots,
                   int numOpp, WheelVelocity& output,
                   const BallForecast& ballForecast = BallForecast{},
                   Vec2 oppGoalie = {0.0, 0.0});


// ── 快速曲线 ────────────────────────────────────────────


/// 原 New_QuickCurve() line 33481-33636 — 贴身微调转向。
/// 2026-07-07 逐行核对移植；这是唯一真正被调用的 QuickCurve 变体
/// （被 `curveShoot()`/`curveShootForecast()` 结尾无条件调用，此前那两个
/// 函数因为这里还没忠实移植而选择不调用任何顶替逻辑，现在可以接回去了）。
/// @param ballForecast 球速/角度，用于判断微调力度分档
/// @param clockTrend   球最近的转弯方向趋势，见 BallTracker::clockTrend()；
///        默认 1，对应老版本 `clock` 变量的初始值
void newQuickCurve(const Pose2D& robot, Vec2 ball, WheelVelocity& output,
                   const BallForecast& ballForecast = BallForecast{},
                   int clockTrend = 1);


// ── 辅助 ────────────────────────────────────────────────

/// 原 GetMidPoint() — 计算射门中位点
/// 在球和机器人之间找一个最佳接球点
Vec2 getMidPoint(const Pose2D& robot, Vec2 ball,
                 double detaY = 0.0);
Vec2 getMidPoint(const Pose2D& robot, Vec2 ball,
                 Vec2 shootTarget, double detaY);

// ═══════════════════════════════════════════════════════════════
//  撞墙反弹射门
// ═══════════════════════════════════════════════════════════════

/// 撞墙反弹曲线射门 — 带球速补偿的弧线接近 + 射门。
/// 移植自 DecisionMakingx.cpp CDecisionMakingx::hitwallCS_CurveShoot() (line 33639)
///
/// 与 curveShoot() 的主要差异：
///   - 圆心用中点垂线交点法计算（而非角度法）
///   - 接近速度分段：≤35cm 为 68，>35cm 为 0.5*dist+50.5
///   - 球速补偿用固定系数 50（而非 curveShootForecast 的 25）
///   - 按角度偏差分四象限用不同 PD 增益 kp4new
///
/// @param robot        当前机器人位姿
/// @param ball         球当前位置
/// @param directionPt  射门目标方向点
/// @param ifEndProcess ≥0 时启用 ka 精细化缩放（距离 <35cm 时缩放，≥35cm 用原值）；
///        ≠0 时结尾叠加 newEndProcess()
/// @param output       输出轮速
/// @param ballForecast 球轨迹预测，用于球速向量补偿（原 ballCharacter）
/// @param hitwall      保留参数，与原版一样——函数体内从未被引用，是死参数
///
/// @note 结尾会调用 newQuickCurve()（已忠实移植）完成贴身微调。
///       若 ifEndProcess ≠ 0 则追加调用 newEndProcess()。
void hitwallCurveShoot(const Pose2D& robot, Vec2 ball, Vec2 directionPt,
                       int ifEndProcess, WheelVelocity& output,
                       const BallForecast& ballForecast = BallForecast{},
                       int hitwall = 0);

/// 原 EndProcess_Forhit_mid() line 2728 — 撞墙中路末端处理 (case 11 结尾)。逐行忠实。
/// @param i 老版角色分支(1/2),两套加速斜坡。@param oppGoalie .y==0=未识别。
/// @param endFlag 可选输出=老版 EndProcessFlag(0/1)。step=5/zsg_time 引擎全局已略。
void endProcessForHitMid(int i, const Pose2D& robot, Vec2 shootTarget,
                         Vec2 ball, WheelVelocity& out,
                         Vec2 oppGoalie = {0.0, 0.0}, int* endFlag = nullptr);

/// 原 CS_ClearBall() line 28777 — 曲线扫球/解围 (case 26)。逐行忠实,调 toPositionNew()。
void csClearBall(const Pose2D& robot, Vec2 ball, WheelVelocity& out);

/// 原 ClearBall() line 2548 — 扫球 (case 3)。逐行忠实,两次调 csApproach。
void clearBall(const Pose2D& robot, Vec2 ball, WheelVelocity& out,
               const BallForecast& bf = BallForecast{});

/// 原 CS_Endshoot() line 34397 — 末端盲冲射门。返回命中区 i(0/1/2)。
/// 跨帧 static m 盲冲标记忠实保留。逐行忠实移植。
int csEndShoot(const Pose2D& robot, Vec2 ball, Vec2 directionPt,
               double sameSpeed, int ifEndProcess, WheelVelocity& out);

} // namespace fira::strategy
