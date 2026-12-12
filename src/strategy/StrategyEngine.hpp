#pragma once
/// @file StrategyEngine.hpp
/// @brief 策略引擎 — 顶层决策循环
/// @date 2026-07-06
///
/// 移植自 DecisionMakingx.cpp 的 Startx(), MiroSot_DecisionMaking(),
/// preProcess14(), actProcess(), charInterpret(), bestManager()
///
/// This is the MAIN orchestrator that ties together:
///   VisionResult → ZoneClassifier → FormationManager →
///   RoleAllocator → MotionControl/Shooting/Goalkeeper/Avoidance →
///   WheelVelocity[5]

#include "core/Types.hpp"
#include "core/Geometry.hpp"
#include "strategy/MotionControl.hpp"
#include "strategy/ZoneClassifier.hpp"
#include "strategy/FormationManager.hpp"
#include "strategy/RoleAllocator.hpp"
#include "strategy/BallPrediction.hpp"
#include "strategy/Shooting.hpp"
#include "strategy/Goalkeeper.hpp"
#include "strategy/Avoidance.hpp"
#include "strategy/SetPieces.hpp"
#include "strategy/PenaltyAreaGuard.hpp"
#include "strategy/OpponentModel.hpp"
#include "strategy/Tunables.hpp"
#include "strategy/RoleExecutor.hpp"
#include <array>

namespace fira::strategy {

/// Complete strategy engine. Takes vision results, outputs wheel commands.
class StrategyEngine {
public:
    StrategyEngine();
    ~StrategyEngine();

    /// Initialize with game configuration.
    void initialize(const GameConfig& config);

    /// Main step: vision in, wheel commands out.
    /// Replaces: Startx() → MiroSot_DecisionMaking() → actProcess()
    ///
    /// @param vision     structured detection result (our robots, opp, ball)
    /// @param outputs    wheel velocity commands for robots 1-5
    void step(const VisionResult& vision,
              std::array<WheelVelocity, 12>& outputs);

    /// Reset internal state (after goal / before new half).
    void reset();

    /// 归位控制环：每帧调用，按当前开球模式/攻防状态把 5 车驱向各自的归位点。
    /// 移植自老版本 RobotReturn2Pt()（决策主循环里 nReset 分支的那一路）。
    /// 与 step() 平行、二选一：点"归位"时走这条，点"开始比赛"时走 step()。
    ///
    /// @param vision   当前视觉结果
    /// @param outputs  1-5 号车轮速指令
    void home(const VisionResult& vision,
              std::array<WheelVelocity, 12>& outputs);

    /// Get the current formation number (for UI display).
    int currentFormation() const { return currentForm_; }

    /// Get the current zone (for UI display).
    int currentZone() const { return currentZone_; }

    /// 诊断: 本帧角色列表 slot 0-4(原 currentForm[1..5])
    int currentRolesDbg(int s) const { return (s >= 0 && s < 5) ? currentRoles_[s] : 0; }

    /// 对手阵型估计(感知层输出, 供 UI/决策库查表)
    const OpponentEstimate& opponentEstimate() const { return oppModel_.estimate(); }

    /// 【总开关】自适应世界模型: 开=感知对手原型并按已注册专家档切换;
    /// 关=纯忠实原版(立即回退默认参数)。运行时可切, 不重置比赛状态。
    void setAdaptiveEnabled(bool on) {
        config_.adaptiveProfiles = on;
        if (!on) resetTunables();
    }
    bool adaptiveEnabled() const { return config_.adaptiveProfiles; }

    /// 【L2子开关】条件化策略矩阵(动静统一升维, 2026-07-19): 开=每帧按感知置信度
    /// 门控静层+动态增量(见 Tunables.hpp applyPolicyMatrix); 关=矩阵不生效。
    /// 与 setAdaptiveEnabled 同款直接改 config_、不经 initialize()/reset()——
    /// 运行时可切、不扰动比赛内跨帧状态(角色分配/蓄力/滚动历史等)。
    /// 调用方还须 fira::strategy::setPolicyMatrix() 注入矩阵数据本身。
    void setPolicyMatrixEnabled(bool on) { config_.policyMatrix = on; }
    bool policyMatrixEnabled() const { return config_.policyMatrix; }

    /// 战术反应层·反击预警(离散信号): 对手已压入我方侧且高速冲向我门。
    /// 生效期后卫奔位提速(见 preProcess); 供 UI 状态栏/日志读。
    bool counterThreat() const { return counterThreat_; }

    /// 注册某对手原型的专家参数档(世界决策模型·决策库)。config.adaptiveProfiles=true
    /// 时每帧按感知原型套用; 未注册原型用忠实默认。
    void setArchetypeProfile(OppArchetype a, const Tunables& t) {
        int i = (int)a;
        if (i >= 0 && i < kOppArchetypeCount) { archProfiles_[i] = t; archHas_[i] = true; }
    }

    /// 每辆车(1-5)当前分到的角色编号，供 UI 画面叠加显示。index 0 未用。
    /// 映射同 actProcess/game_debug：slot 车号=robotRoles_[slot]+1，角色=currentRoles_[slot]。
    std::array<int, 6> carRoles() const {
        std::array<int, 6> r{};
        for (int slot = 0; slot < 5; ++slot) {
            int car = robotRoles_[slot] + 1;
            if (car >= 1 && car <= 5) r[car] = currentRoles_[slot];
        }
        return r;
    }

    /// 每辆车(1-5)当前角色目标点，供场景检查/调试读取。index[i]=car i 的目标(=roleTargets_[i-1])。
    std::array<Vec2,6> carTargets() const {
        std::array<Vec2,6> t{};
        for (int c=1;c<=5;++c) t[c]=roleTargets_[c-1];
        return t;
    }

    /// Access internal robot state (for debugging).
    const std::array<Pose2D, 12>& robots() const { return robots_; }

private:
    // ── Pipeline stages ────────────────────────────────────

    /// Pre-process vision data: update coordinates, flip Y, mirror for right half.
    void preProcess(const VisionResult& vision);

    /// Main decision-making loop.
    void makeDecision(const VisionResult& vision);

    /// Execute role behaviors for each robot.
    void actProcess(std::array<WheelVelocity, 12>& outputs);

    /// Execute a single role behavior.
    /// Ported from the giant charInterpret() switch statement.
    void executeRole(int robotNo, int role, WheelVelocity& output);

    // ── State ──────────────────────────────────────────────

    GameConfig config_;
    bool initialized_ = false;

    // Robot states (1-indexed, matching original)
    std::array<Pose2D, 12> robots_;
    std::array<Pose2D, 12> prevRobots_;
    std::array<Vec2, 12>   opponents_;
    std::array<Vec2, 12>   prevOpponents_;
    Vec2 ball_;
    Vec2 prevBall_;

    // Ball tracking
    BallTracker ballTracker_;

    // Formation state
    int currentForm_ = 0;
    int currentZone_ = 1;
    std::array<int, 5> currentRoles_ = {0,0,0,0,0};  // interpretFormation 结果(每帧算一次)
    // ── 角色集防弹回(v4门控, 2026-07-24): 新集立即生效(转换零延迟), 只有
    // "回到最近25帧待过的某个集"(=A↔B↔A 二元 或 A→B→C→A 三角循环特征)才要
    // 求连续5帧确认——震荡被拦, 正当单向转换分毫不损。治区界抖动引发的角色
    // 震荡(每车百余次/场 → 目标远点互跳/轮速打架 → 车抽搐/冻结)。──
    std::array<int, 5> roleStableSet_ = {0,0,0,0,0};      // 现役角色集
    std::array<std::array<int, 5>, 3> roleRecent_{};      // 最近离开的3集(环形)
    std::array<long, 3> roleRecentFrame_ = {-1000, -1000, -1000};
    int  roleRecentHead_ = 0;                             // 环形写头
    int  rolePendCount_ = 0;                              // 循环去向连续确认帧数
    bool roleStableInit_ = false;                         // 现役集已初始化
    // ── zone 空间滞回(v4门控, 2026-07-24 病根层): 球骑区界切线像素噪声致
    // zone 逐帧翻转是角色震荡的源头; zone 只在球移过 kZoneHystCm 才切换。──
    Vec2 zoneAnchor_{};                                   // 上次 zone 切换处球位
    bool zoneAnchorInit_ = false;

    // 本帧每辆车(1-5)是否被识别到。未识别的车不下发指令、保持上一帧位置。
    std::array<bool, 6> carDetected_ = {};

    // formInterpret 的动态输入（原 iWarningFlag / down / flag_1 / oldBallPt）
    int iWarningFlag_ = 100;   // 我方防守框挤压计数：>3 车挤压时递减到 0
    int ballDown_     = 0;     // 球上下趋势: 1/-1/0
    int ballFlag1_    = 0;     // 球是否向我方运动
    std::array<Vec2, 7> ballHist_ = {};  // 球最近 7 帧位置（[0]=当前）

    // 老版 EndProcessFlag 的按车存储（index=车号 1-5, [0] 未用）。
    // actProcess 中每车执行角色后, 用 Shooting::lastEndProcessFlag() 读走该车
    // 末端函数的输出存进来。跨帧保留(不每帧清)——评分在下一帧读, 忠实老版
    // "全局标志持续到下一帧 charPerformance" 的时序。
    std::array<int, 6> endProcessFlag_{};

    // Role assignments (robot index → role number)
    std::array<int, 5> robotRoles_;

    // Role-specific target points
    std::array<Vec2, 5> roleTargets_;

    // Penalty area timeout guard (FIRA rules)

    // 对手感知器(世界决策模型·感知层): 每帧分类对手阵型原型
    OpponentModel oppModel_;

    // 决策库: 按对手原型的专家参数档(adaptiveProfiles 开启时查表切换)
    std::array<Tunables, kOppArchetypeCount> archProfiles_{};
    std::array<bool, kOppArchetypeCount>     archHas_{};

    // 战术反应层·反击预警(3帧确认/12帧释放滞回, 防速度估计抖动造成档位闪烁)
    bool counterThreat_ = false;
    int  ctOn_ = 0;
    int  ctOff_ = 0;

    // 策略节拍倍率(config.strategyRateScale): 我方新增帧常数经 frS() 换算,
    // 25Hz基线(=1.0)下逐位不变(金标/仿真恒1)。原版常数不经此路。
    double rateScale_ = 1.0;
    int frS(int n25) const { return (int)(n25 * rateScale_ + 0.5); }

    // ── 角落解围仲裁(tun().guardBallSide 门控, 2026-07-26 真机两场+仿真钉墙实锤):
    // 球死在我方门墙角/靠边(x<~22, 门框GATE外)时禁区名额帽/阵型把四车钉在球外无人清,
    // 真机死球18-28秒。此仲裁作最后输出级(不被下游 hold 吞): 滞留>阈值且最近场上车够不到
    // 时, 派最近非守门车满速去够球+朝中场推(反击), latch 到球离角(x>清出线)才松手。
    // 门关(guardBallSide<0.5)=不触发, 金标逐位不变。──
    int  cornerDeadFrames_ = 0;                 // 球滞留死角连续帧数
    int  cornerRescueCar_  = -1;                // 已派解围车(-1=无, latch)
    Vec2 rescueLatchBall_{-1, -1};              // 派车时的球锚点(位移>35cm=解围成功松手)
    Vec2 rescueBallRef_{-1, -1};                // 静止检测参考点(位移>4cm即刷新)
    int  rescueStillFrames_ = 0;                // 球连续静止帧数(通用死球判据)
    int  finishDwell_      = 0;                 // 球滞留对方门口贴门线连续帧数(补射只救真卡)

    // 定位球冻结(fixSetpiece 门控, 规则: 哨响后只有主罚车可动, 其余车须待球动或10秒):
    // 窗口起点记球位+锁定主罚车, 球动>5cm 或 250帧(10s@25Hz)解禁。
    Vec2 spBallStart_{-1, -1};
    int  spKickerCar_ = -1;
    int  spFreezeTimer_ = 0;
    bool spFreezeOn_ = false;

    // ── 慢层锁存(tun().slowLayer 门控): 复用进化矩阵, 但φ只在对手原型(OpponentModel
    // 已带滞回的离散分类)稳定切换时才重采样并锁存, 原型内φ恒定→参数不再逐帧抖
    // ("每秒都在变"); conf 仍用实时 obsConf(感知不到→衰0→逐位忠实)。切换时线性斜坡
    // 过渡。状态为实例成员→自博弈 engA/engB 天然各持一套, 无需 ctx 注册。──
    int    slowArch_  = -1;                    // 已锁存对手原型(-1=未初始化)
    int    slowDwell_ = 0;                     // 距上次切换帧数(最小驻留门, 防A↔B抖)
    double slowRamp_  = 0.0;                   // 切换斜坡进度 0..1
    double phiSlowTarget_[kPolicyFeat] = {};   // 本次锁存目标φ(切换瞬间采样)
    double phiSlowPrev_[kPolicyFeat]   = {};   // 斜坡起点φ(上次生效φ)
    double phiSlowEff_[kPolicyFeat]    = {};   // 上帧实际生效φ(斜坡插值结果)


    // 保险·主攻远球救援(config.attackRescue): 每车"背球计帧"与接管闩
    std::array<int, 6>  rescueAway_{};
    std::array<bool, 6> rescueOn_{};
    std::array<bool, 6> gpEsc_{};       // 门袋脱出进行中(日志去重)
    int                 edgeArm_ = 0;      // 边带低速武装计数(死球解围v4快速路径)
    bool                rescueSweep_ = false; // v6单向latch: 上线即扫到底, 释放才重置
    // 双端直冲射门(chargeShot): 0=未挂 1=绕后 2=调角 3=直冲
    std::array<int, 6>  chargePhase_{};
    std::array<int, 6>  chargeDir_{};     // +1=正端冲 -1=反端冲(调角时定死, 冲刺不换端)
    std::array<double, 6> chargeAimY_{};  // 挂载时锁定的死角y(78/102), 一次充能不换角
    std::array<int, 6>    chargeCool_{};  // 中止后冷却帧号(此前禁止重挂载, 防抖动循环)
    std::array<double, 6> chargeLastD_{}; // 冲刺距离反馈: 上帧距球
    std::array<int, 6>    chargeNoClose_{}; // 连续未接近帧计数(位置反馈中止判据)
    std::array<int, 6>    chargeT0_{};    // 起冲帧号(超时保险)

    // 保险·互撞解锁(config.mutualUnstick): 逐对"接触死锁计帧"+逐车让位期限/弧向
    int pairJam_[6][6] = {};            // [小车号][大车号] 连续死锁帧计数
    std::array<int, 6> yieldUntil_{};   // frameCount_ < 此值期间该车执行倒车让位
    std::array<int, 6> yieldTurn_{};    // 让位弧方向 ±1
    int unstickCount_ = 0;              // 触发总数(诊断/工装统计; reset 不清, 跨局累计)
    std::array<int, 6> missFrames_{};   // 保险·丢失滑行: 逐车连续未识别帧计数

    // 保险·环境卡死解锁(config.envUnstick): 单车"自身位移为零计帧"+让位期限/弧向。
    // 与 mutualUnstick 的 yieldUntil_/yieldTurn_ 各自独立(状态不共享, 判定共享
    // 检测节奏但互不覆盖对方已下发的让位指令——applyEnvUnstick 见 .cpp)。
    std::array<int, 6> selfJam_{};        // 连续"命令大但位移小"帧计数
    std::array<int, 6> envYieldUntil_{};  // frameCount_ < 此值期间该车执行倒车打破僵局
    std::array<int, 6> envYieldTurn_{};   // 倒车弧方向 ±1(首触发按车号奇偶, 之后逐次换边)
    std::array<long, 6> envLastTrig_{};   // 上次触发帧号(快速重触发=没逃出去→倒更久)
    std::array<int, 6> homeStall_{};      // 归位低指令僵持计帧(让行/避障双冻结检测)
    std::array<int, 6> homeEscape_{};     // frameCount_ < 此值期间归位逃逸倒车
    int envUnstickCount_ = 0;             // 触发总数(诊断; reset 不清, 跨局累计)

    /// 单车环境卡死检测+倒车打破僵局。step()/homing() 两条输出管线各调用一次
    /// (homing 走独立最小管线, 不经过 step() 的互撞解锁等后段, 故需单独接入)。
    // adaptive=true(仅归位路径): 倒车逐次换边+快速重触发加时(2026-07-23)。
    // 比赛路径恒 false=逐位旧行为(固定奇偶侧+15帧)——历史堂员行为保真红线。
    void applyEnvUnstick(std::array<WheelVelocity, 12>& outputs, bool adaptive = false);

    // 保险·拉锯断路器(config.standoffBreaker): 窗口化让死检测+侧移窗口。
    // 判据用50帧窗位移而非逐帧位移——真机视觉抖动32%帧>0.6cm, 逐帧判据在
    // 噪声下永不连续满足(补真B世界实验: 互撞解锁0触发实锤); 窗口化位移把
    // 噪声平均掉, 三种世界(清洁/补真/真机)判定行为一致。
    Vec2 posHist_[6][50] = {};           // 逐车位置环形历史(50帧≈2s)
    int  histIdx_ = 0, histWarm_ = 0;
    int  pairNear_[6][6] = {};           // 该对"贴近+双窗位移小"连续帧计数
    int  pairCool_[6][6] = {};           // 同对触发冷却(防连发)
    std::array<int, 6>  breakerUntil_{}; // frameCount_ < 此值期间该车执行侧移
    std::array<Vec2, 6> breakerTarget_{};// 侧移目标点
    int breakerCount_ = 0;               // 触发总数(诊断; reset 不清, 跨局累计)

public:
    /// 互撞解锁累计触发次数(诊断)
    int unstickCount() const { return unstickCount_; }
    /// 环境卡死解锁累计触发次数(诊断)
    int envUnstickCount() const { return envUnstickCount_; }
    /// 拉锯断路器累计触发次数(诊断)
    int breakerCount() const { return breakerCount_; }

    // ── 全息诊断·纯观测只读窗 (2026-07-26; A遥测+B俯视+C回放共用) ──
    //    全部 const, 只 return/比较私有成员, 绝不写状态/不进决策路径(金标不受影响)。
    Vec2 ballBelief()        const { return ball_; }                          // 引擎信念系球位(Y已翻转)
    Vec2 opponentPos(int i)  const { return (i >= 1 && i < 6) ? opponents_[i] : Vec2{}; } // 信念系对手(1-5)
    int  fieldHalf()         const { return (int)config_.fieldHalf; }         // 0=Left 1=Right
    bool carDetected(int c)  const { return (c >= 1 && c < 6) && carDetected_[c]; }    // 本帧该车是否识别到
    int  endProcessFrame()   const { return endProcessFlag_[0]; }            // 射门/踢球末端标志(帧全局)
    bool yielding(int c)     const { return (c >= 1 && c < 6) && yieldUntil_[c]    > frameCount_; }
    bool envYielding(int c)  const { return (c >= 1 && c < 6) && envYieldUntil_[c] > frameCount_; }
    bool breaking(int c)     const { return (c >= 1 && c < 6) && breakerUntil_[c]  > frameCount_; }
    bool rescuing(int c)     const { return (c >= 1 && c < 6) && rescueOn_[c]; }
    int  engineFrame()       const { return frameCount_; }
    const double* phiSlowEff() const { return phiSlowEff_; }                  // 慢层实际生效φ[kPolicyFeat]

private:

    // 定位球开球窗口(旧 taskDecompose IsStart/timer 状态机): 点球/任意球/门球/争球
    // 在开始比赛后的一小段窗口内用定位球阵型(102-109), 超时转常规。NormalStart
    // 不走此机(沿用 <50 帧归位路径, 保持 frame_diff 对齐)。
    bool inStartWindow_ = false;
    int  startTimer_ = 0;

    // 卡死自恢复状态（每机器人独立追踪）
    SelfDealState dealStates_[5];

    // Frame counter
    int frameCount_ = 0;

    // 旧 iWarningFlag2(门区挤压回收计数): ForbinCount==1 时递减钳0, 否则回 100。
    int iWarningFlag2_ = 100;

    // 【增强】后场解围(clearanceBoost 用): 75帧球位环形缓冲(位移滞留判定)+清球状态
    std::array<Vec2, 75> clearRing_{};
    int  clearRingIdx_ = 0;
    int  clearWarm_ = 0;
    bool clearing_ = false;
    Vec2 clearAnchor_{};
    int clearStagnation_ = 0;   // (v1 遗留, 保留字段)
};

} // namespace fira::strategy
