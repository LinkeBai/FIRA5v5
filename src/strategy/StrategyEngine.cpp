/// @file StrategyEngine.cpp
/// @brief 策略引擎顶层完整实现 — 移植自 DecisionMakingx.cpp
/// @date 2026-07-06
///
/// 包含原 MiroSot_DecisionMaking() (line 14716) 的完整决策循环：
///   preProcess → classifyZone → selectFormation → interpretFormation
///   → allocateRoles → actProcess → executeRole (charInterpret)
///
/// 执行流程（每帧 40ms）：
///   1. preProcess() — 坐标变换、Y轴翻转、半场镜像
///   2. classifyZone() — 球位置 → 区域编号 (1-23)
///   3. selectFormation() — 区域+模式 → 阵型编号
///   4. interpretFormation() — 阵型编号 → 5个角色编号
///   5. allocateRoles() — 5个角色 → 5个机器人（成本最小化分配）
///   6. actProcess() — 为每个机器人执行角色行为
///   7. avoidAll() — 碰撞检测和安全检查

#include "StrategyCommon.hpp"
#include "StrategyEngine.hpp"
#include "core/Log.hpp"
#include <cmath>
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cstdio>

namespace fira::strategy {

// ═══════════════════════════════════════════════════════════════
//  构造与初始化
// ═══════════════════════════════════════════════════════════════

StrategyEngine::StrategyEngine()  = default;
StrategyEngine::~StrategyEngine() = default;

void StrategyEngine::initialize(const GameConfig& config) {
    config_ = config;
    rateScale_ = (config.strategyRateScale > 0.1) ? config.strategyRateScale : 1.0;
    reset();
    initialized_ = true;

    // 设置运动控制参数 —— 逐项对照老版 Initialize()（DecisionMakingx.cpp:4553-4567）。
    //
    // ⚠ 单位换算：老版 PD 用「弧度」算角度误差(SameSpeed = Kp*theta_rad)，
    //   新版 turnToAnglePD/moveOnAngle 用「度」(speed = kpAngle*errDeg)。
    //   要等效必须把老版增益乘 π/180：
    //     老 Kp=18.0(rad) → 新 kpAngle = 18.0*π/180 ≈ 0.3142
    //     老 Kd=2.0 (rad) → 新 kdAngle =  2.0*π/180 ≈ 0.0349
    //   之前误填 2.5/0.1（当成度制增益），实际转向增益是老版的约 8 倍，
    //   会导致转向剧烈过冲/震荡。
    MotionParams mp;
    mp.kpAngle       = 18.0 * DEG2RAD;   // 老 m_AngleParameter.Kp = 18.0 (rad)
    mp.kdAngle       =  2.0 * DEG2RAD;   // 老 m_AngleParameter.Kd = 2.0  (rad)
    mp.angleError    = 5.0;              // 老 AngleError = 5°（新版本就用度，直接 5）
    mp.maxAngleSpeed = 45.0;             // 转向修正上限（边走边转，温和些防画弧过猛）
    mp.minRotSpeed   = 0.0;              // 关闭最小转速下限（原地转+朝向延迟会打转）
    mp.maxAngle      = 75.0;             // 老 MaxAngle = 75°
    // 位置：老 kp4pospd=12/kd4pospd=2 是弧度制航向修正增益，新版 moveOnAngle
    // 复用 kpAngle 做航向修正（未单独区分），故此处不再单独换算；平移速度上限
    // 取老版 V_MAX=70。
    mp.kpPosition    = 12.0 * DEG2RAD;   // 老 kp4pospd = 12 (rad)
    mp.kdPosition    =  2.0 * DEG2RAD;   // 老 kd4pospd = 2  (rad)
    mp.maxSpeed      = 70.0;             // 老 V_MAX = 70.0
    setMotionParams(mp);
}

void StrategyEngine::reset() {
    // ★等价旧版"对象重建"★ 旧 reset=重建 CDecisionMakingx, 一切成员归零。
    // 新版策略层跨帧状态散落各 .cpp: 函数级 static 走 FIRA_RESETTABLE 代数复位,
    // 文件级全局走各自 reset 函数。缺这步 → 复位后带脏状态(钉位/蓄力/标志跨局残留)。
    bumpStrategyResetGen();
    resetShootStatics();
    resetEndProcessFlag();
    resetAllocatorState();
    resetExecutorState();

    // 重置所有状态
    for (auto& r : robots_)        r = Pose2D{};
    for (auto& r : prevRobots_)    r = Pose2D{};
    // 对手初始位=对方门前(220,90)而非(0,0): OPP 未采色时 numOpponents=0, 这些值
    // 会一直生效——(0,0)是我方角旗, 5个"幽灵对手"会误触发 dangerousflag/幽灵避障。
    // 放对方门前无害(远离我方球权区), 一旦真检测到对手立即被覆盖。
    for (auto& o : opponents_)     o = Vec2{220.0, 90.0};
    for (auto& o : prevOpponents_) o = Vec2{220.0, 90.0};
    ball_       = Vec2{};
    prevBall_   = Vec2{};
    ballTracker_.reset();
    currentForm_ = 0;
    currentZone_ = 1;
    frameCount_  = 0;
    roleStableSet_ = {};
    roleRecent_    = {};
    roleRecentFrame_ = {-1000, -1000, -1000};
    roleRecentHead_ = 0;
    rolePendCount_ = 0;
    roleStableInit_ = false;
    zoneAnchor_    = Vec2{};
    zoneAnchorInit_ = false;
    // 慢层锁存复位: 重开后下次观测首帧重新锁存(不带旧对手原型脏状态)
    slowArch_  = -1;
    slowDwell_ = 0;
    slowRamp_  = 0.0;
    robotRoles_  = {};
    roleTargets_ = {};
    endProcessFlag_ = {};
    currentRoles_ = {0,0,0,0,0};
    carDetected_  = {};
    // formInterpret 动态输入(此前漏 reset → 跨局残留: A/B 的 iWarningFlag/球史
    // 带进下一局 → 阵型解析 68/33 漂移)。旧 Initialize() line 4548: iWarningFlag=100。
    iWarningFlag_ = 100;
    iWarningFlag2_ = 100;
    counterThreat_ = false; ctOn_ = 0; ctOff_ = 0;
    cornerDeadFrames_ = 0; cornerRescueCar_ = -1; finishDwell_ = 0;
    rescueBallRef_ = {-1, -1}; rescueStillFrames_ = 0;
    spBallStart_ = {-1, -1}; spKickerCar_ = -1; spFreezeTimer_ = 0; spFreezeOn_ = false;
    rescueAway_ = {};
    chargePhase_ = {};
    chargeDir_ = {};
    chargeAimY_ = {};
    gpEsc_ = {};
    edgeArm_ = 0;
    rescueSweep_ = false;
    chargeCool_ = {};
    chargeLastD_ = {};
    chargeNoClose_ = {};
    chargeT0_ = {};
    rescueOn_ = {};
    for (auto& row : pairJam_) for (auto& v : row) v = 0;
    yieldUntil_ = {};
    yieldTurn_ = {};
    missFrames_ = {};
    // 开球窗口: 一切开球模式武装(旧 IsStart=1)。普通开球=阵型100(旋转开球+冲抢)
    // /101(防守), 40帧; 此前用"前50帧站桩归位"顶替 → 真开球比对手慢2秒(开球争抢
    // 25/30 落后的根因), 已忠实化。
    inStartWindow_ = true;
    startTimer_ = 0;
    clearStagnation_ = 0;
    clearRingIdx_ = 0; clearWarm_ = 0; clearing_ = false; clearAnchor_ = Vec2{};
    for (auto& p : clearRing_) p = Vec2{};
    ballDown_     = 0;
    ballFlag1_    = 0;
    for (auto& h : ballHist_) h = Vec2{};
    oppModel_.reset();
    for (auto& s : dealStates_) s = SelfDealState{};
}

// ═══════════════════════════════════════════════════════════════
//  归位控制环 — 原 RobotReturn2Pt()（决策主循环 nReset 分支）
// ═══════════════════════════════════════════════════════════════

void StrategyEngine::home(const VisionResult& vision,
                          std::array<WheelVelocity, 12>& outputs) {
    if (!initialized_) return;

    // 归位时钟(2026-07-24 真机实锤"归位一直转圈"): home() 此前不走 frameCount_,
    // 而 homeEscape_/envYieldUntil_ 等死限全是"frameCount_+N"——时钟冻结则
    // 死限永不到期, 倒车弧一旦触发就永久执行(现场=车绕圈不止), 换边/加时
    // 逻辑也因 envLastTrig_ 恒等于冻结帧号而失效。统一单调钟: 归位每拍同样
    // 推进帧号。frameCount_ 在比赛语义里只作安全计时器/日志时钟(各处死限
    // 均为相对+N, 无绝对帧号依赖), 归位期间推进不污染比赛路径(金标不涉 home)。
    ++frameCount_;
    fira::Log::setFrame(frameCount_);

    // 调试：记录策略引擎实际收到的原始视觉数据（每 15 帧一次），
    // 确认 5 辆车是否都送进来、车号是否正确。
    if (config_.debugGameLog) {
        static int vdbg = 0;
        if ((vdbg++ % 15) == 0) {
            FILE* f = std::fopen("homing_debug.log", "a");
            if (f) {
                std::fprintf(f, "-- vision: numOurRobots=%d  ids=[", vision.numOurRobots);
                for (int i = 0; i < vision.numOurRobots; ++i)
                    std::fprintf(f, "%d(%.0f,%.0f) ", vision.robotIDs[i] + 1,
                                 vision.ourRobots[i].x, vision.ourRobots[i].y);
                std::fprintf(f, "]\n");
                std::fclose(f);
            }
            LOGI("STRATEGY", "homing: numOurRobots=%d", vision.numOurRobots);
        }
    }

    // 与 step() 一样先做坐标预处理（Y 翻转 / 右半场镜像），
    // 使 robots_/ball_ 与归位点位表处于同一世界坐标系。
    preProcess(vision);

    // 调试补全(2026-07-19 车3零输出排障): 归位真实消费的是 preProcess 后的
    // 世界系 ball_/opponents_——此前只记我方车, 反解两轮(球/单对手全场扫描)
    // 均无法复现真机零输出, 缺的正是这两项真实输入。
    if (config_.debugGameLog) {
        static int wdbg = 0;
        if ((wdbg++ % 15) == 0) {
            FILE* f = std::fopen("homing_debug.log", "a");
            if (f) {
                std::fprintf(f, "-- world: ball(%.1f,%.1f) nOpp=%d opp=[", ball_.x, ball_.y,
                             vision.numOpponents);
                for (int i = 1; i <= 5; ++i)
                    std::fprintf(f, "(%.0f,%.0f) ", opponents_[i].x, opponents_[i].y);
                std::fprintf(f, "]\n");
                std::fclose(f);
            }
        }
    }

    std::array<Pose2D, 5> ourRobots;
    std::array<Vec2, 5>   ourOpp;
    for (int i = 0; i < 5; ++i) {
        ourRobots[i] = robots_[i + 1];
        ourOpp[i]    = opponents_[i + 1];   // 忠实老版 AvoidALLRobots 读 OpponentRobot[1..5]
    }

    std::array<WheelVelocity, 5> homeOutputs;
    std::array<bool, 5> homeArrived{};
    returnToHomePositions(ourRobots, config_.startMode, config_.startState,
                          ball_, ourOpp, homeOutputs, config_.homingFrictionFloor,
                          &homeArrived);

    for (auto& o : outputs) o = WheelVelocity{};
    for (int i = 0; i < 5; ++i)
        outputs[i + 1] = homeOutputs[i];
    // 【用户令 2026-07-24】归位路径的环境卡死解锁已摘除(倒车弧+换边=现场
    // "转圈"观感; 根因"家点被占"已由 homeSettled 就地到位改判解决)。
    // 【已删除·用户令 2026-07-24】低指令僵持逃逸(未到位+指令近零 1s → 倒车
    // 0.6s)整体移除: 真机上两后卫归位后因到位判定差一点点, 反复"微调-逃逸"
    // 循环='一直在动'。用户裁决: 宁可车停着差一点, 也不要自动跳舞——车挤堆
    // 冻结时上手扰动即可。归位处只保留 envUnstick 的"大指令顶墙"档(cc>12,
    // 停稳的车永不触发)。(void)homeArrived 保留供诊断/将来使用。
    (void)homeArrived;
    // 未识别到的车不下发指令（避免用 (0,0) 幻影位置驱动）——放最后, 覆盖一切
    for (int i = 1; i <= 5; ++i)
        if (!carDetected_[i]) outputs[i] = {0, 0};
}

// 保险·环境卡死解锁(config.envUnstick, 2026-07-19): 单车持续给足指令但自身
// 位移趋零 → 判定车顶墙/场边角落等"车-环境"死锁(区别于 mutualUnstick 的
// "车-车"死锁, 后者要求双方均静止+距离<11cm, 环境卡死只有单车、无对方车参照)。
// 检测: 连续25帧(1s)|位移|<0.6cm 且 |L|+|R|>15(策略仍在拼命下指令) → 倒车弧
// 15帧(0.6s)打破僵局。无对方车可借方向, 按车号奇偶固定分侧(避免总往同一侧
// 倒车又撞回原处)。与 mutualUnstick 共存时: 若某车已被后者接管让位, 本帧跳过
// 该车判定(不清零计数, 只是不下发/不新触发), 避免两套倒车指令互相覆盖。
void StrategyEngine::applyEnvUnstick(std::array<WheelVelocity, 12>& outputs, bool adaptive) {
    for (int c = 1; c <= 5; ++c) {
        if (!carDetected_[c]) { selfJam_[c] = 0; continue; }
        if (yieldUntil_[c] > frameCount_) continue;   // mutualUnstick 正在处理, 让路
        if (breakerUntil_[c] > frameCount_) { selfJam_[c] = 0; continue; }   // 断路器侧移中
        double mv = robots_[c].position().distTo(prevRobots_[c].position());
        // 净前进分量判据(2026-07-19 空场首测修正): 首版 |L|+|R|>15 把"原地转向"
        // (左右轮反号, 位移为零是正常动作)误判为卡死——车1 场地中央转身被强插
        // 倒车×3 实锤。改判 |平移指令|>12: 真卡死(顶墙推进, 如 45/59、-75/-65)
        // 仍触发, 原地转向(-41/34)/微调(12/-3)不再误伤。
        double cc = std::fabs(outputs[c].left + outputs[c].right) * 0.5;
        bool stuck = mv < 0.6 && cc > 12.0;
        if (!stuck) { selfJam_[c] = 0; continue; }
        if (++selfJam_[c] < 25) continue;
        selfJam_[c] = 0;
        // 换边+加时(2026-07-23, 仅 adaptive=归位路径: 归位堆车时固定同侧倒车
        // →原路撞回, 每秒循环 140+ 次)。比赛路径保持固定奇偶侧+15帧——
        // 金标教训(同日): 该逻辑曾误入比赛路径, 同种子战局 1:0 变 0:3,
        // 历史堂员行为保真被破, 金标回归当场拦截。
        if (adaptive) {
            const bool rapid = envLastTrig_[c] != 0 && frameCount_ - envLastTrig_[c] < frS(75);
            envLastTrig_[c] = frameCount_;
            if (envYieldTurn_[c] == 0) envYieldTurn_[c] = (c % 2 == 0) ? 1 : -1;
            else                       envYieldTurn_[c] = -envYieldTurn_[c];
            envYieldUntil_[c] = frameCount_ + frS(rapid ? 30 : 15);
        } else {
            envYieldTurn_[c] = (c % 2 == 0) ? 1 : -1;
            envYieldUntil_[c] = frameCount_ + 15;
        }
        ++envUnstickCount_;
        LOGI("STRATEGY", "环境卡死解锁: 车%d 倒车打破僵局(第%d次, 侧=%+d)",
             c, envUnstickCount_, envYieldTurn_[c]);
    }
    for (int c = 1; c <= 5; ++c) {
        if (envYieldUntil_[c] <= frameCount_ || !carDetected_[c]) continue;
        outputs[c].left  = -45.0 + 10.0 * envYieldTurn_[c];
        outputs[c].right = -45.0 - 10.0 * envYieldTurn_[c];
    }
}

// ═══════════════════════════════════════════════════════════════
//  预处理：视觉数据 → 内部状态
//  原 preProcess14() line 14783
// ═══════════════════════════════════════════════════════════════

void StrategyEngine::preProcess(const VisionResult& vision) {
    // 保存上一帧状态（用于滤波和预测）
    prevRobots_    = robots_;
    prevOpponents_ = opponents_;
    prevBall_      = ball_;

    // ── 复制我方机器人 ──
    // 关键：vision.ourRobots[] 是按“识别顺序”打包的（第 0/1/2… 个被识别到的车），
    // 真实车号在 vision.robotIDs[] 里（0-4 → 1-5 号车）。必须按车号回填 robots_，
    // 否则 robots_[2] 不是 2 号车而是“第 2 个被识别到的车”，导致每辆车拿到别人的
    // 目标、指令发错车（现场症状：归位时只有个别车动、且到不了自己的位置）。
    carDetected_ = {};   // 每帧先清空，下面按识别结果置位
    for (int i = 0; i < vision.numOurRobots; ++i) {
        int id = vision.robotIDs[i];          // 0-4 = 车号-1
        if (id < 0 || id > 4) continue;       // 无效车号跳过
        carDetected_[id + 1] = true;
        Pose2D robot = vision.ourRobots[i];
        // Y轴翻转：图像坐标 Y↓ → 世界坐标 Y↑。
        // theta 同步取负：Y 翻转是关于 x 轴的反射，方向角 θ→−θ；漏掉会导致朝向
        // 与位置不在同一坐标系，运动控制修正不到位、车原地打转。
        robot.y = walltop - robot.y;
        robot.theta = normalizeAnglePI(-robot.theta);
        robots_[id + 1] = robot;              // 按真实车号回填
    }

    // ── 复制球（legacy: robots_[11] 也存球位置）──
    ball_ = vision.ball;
    ball_.y = walltop - ball_.y;

    // ── 复制对方机器人 ──
    for (int i = 0; i < vision.numOpponents; ++i) {
        opponents_[i + 1] = vision.opponents[i];
        opponents_[i + 1].y = walltop - opponents_[i + 1].y;
    }

    // ── 右半场坐标镜像 ──
    // 如果我们在右半场防守，需要将所有坐标镜像到左半场视角
    if (config_.fieldHalf == FieldHalf::Right) {
        for (int i = 1; i <= 5; ++i) {
            robots_[i].x = wallright - robots_[i].x;
            robots_[i].y = walltop  - robots_[i].y;
            robots_[i].theta = normalizeAnglePI(robots_[i].theta + PI);
        }
        ball_.x = wallright - ball_.x;
        ball_.y = walltop  - ball_.y;
        for (int i = 1; i <= 5; ++i) {
            opponents_[i].x = wallright - opponents_[i].x;
            opponents_[i].y = walltop  - opponents_[i].y;
        }
    }

    // ── 更新球追踪器（14帧历史）──
    ballTracker_.observe(ball_);

    // ── 对手感知(世界决策模型·感知层): 特征提取+阵型原型在线分类 ──
    {
        std::array<Vec2, 5> oc, op;
        for (int i = 0; i < 5; ++i) { oc[i] = opponents_[i + 1]; op[i] = prevOpponents_[i + 1]; }
        // 开球窗内不观察: 双方同时重开, 对面也在演"开球戏"(重心深+低速+单车冲=
        // 活像龟缩), 每次进球重开都污染一轮 EMA → 原版类对手被反复误判(实测 Δ-120
        // 的头号嫌疑)。窗内保持上一判定, 窗关后再学。
        if (!inStartWindow_)
            // C3(2026-07-28): fps 硬编 25 而实际按 strategyHz 跑(~96Hz) → 对手速度低估
        // ~3.8×(OpponentModel 是我方新增 SI 单位模块, 非原版逐帧语义 ⇒ 这是真 bug);
        // 连带 300cm/s 视觉跳变护栏松掉同样倍数。rateScale_ 在金标/仿真恒 1.0 ⇒ 逐位恒等。
        oppModel_.observe(oc, op, 25.0 * rateScale_, ball_);   // 球位供 nearBallSpeed 特征
        // 决策库查表(世界决策模型·决策层): 按感知原型套专家档, 未注册回落忠实。
        // ★进攻相位门★ 专家档(克星)是进攻型基因(蓄力快/门将慢), 防守相位套用是
        // 失分主源(占比诊断: 各风格 10-41% 时间被误判龟缩, 防守时挨打)。
        // 球在对方半场(x>110)才启用档, 守势一律忠实基线。
        if (config_.adaptiveProfiles) {
            // 反击预警(快层·离散信号): 对手车已压入我方侧(x<140)且以 ≥45cm/s
            // 冲向我门(vx<-45), 同时球不在对方深区(x<150) → 3帧确认置位,
            // 条件消失 12 帧后释放(滞回防闪烁)。
            bool raw = false;
            const auto& ovel = oppModel_.estimate().vel;
            for (int i = 1; i <= 5 && !raw; ++i)
                raw = opponents_[i].x < 140.0 && ovel[i - 1].x < -45.0 &&
                      ball_.x < 150.0;
            if (raw) { if (++ctOn_ >= 3) { counterThreat_ = true; ctOff_ = 0; } }
            else { ctOn_ = 0; if (counterThreat_ && ++ctOff_ >= 12) counterThreat_ = false; }

            // ⚠反击预警目前只作观测信号(状态栏/比赛日志标注), 不改行为——
            // "预警期后卫提速15%"已试过并被数据否决(vs龟缩+70 但 vs原版/莽攻/强速
            // 全拖累, 合计+184→+29: 提速在快对手面前=拦截点过冲)。真机日志攒够后
            // 再定正确响应。
            int a = (int)oppModel_.estimate().archetype;
            if (a >= 0 && a < kOppArchetypeCount && archHas_[a] && ball_.x > 110.0)
                setTunables(archProfiles_[a]);
            else resetTunables();
        }
        // ── 条件化策略矩阵(世界模型v2 封顶件, 2026-07-16; 与档位表互斥, 优先) ──
        // 参数=忠实+conf×(W·φ+b) 每帧连续: 对手站位/运动一变参数即跟(用户蓝图
        // "随时根据对手策略和站位调整")。无进攻相位门——train=deploy 下策略在
        // 部署条件里进化, 防守相位的应答同样由进化决定。conf=0(全盲)⇒逐位忠实。
        if (config_.policyMatrix && policyMatrix().active) {
            const auto& e = oppModel_.estimate();
            // φ 归一化标度(与进化侧无耦合, 只需长期固定; 记录: 2026-07-16 定版)
            const double phi[kPolicyFeat] = {
                (e.lineX - 110.0) / 110.0,  (e.centroidX - 110.0) / 110.0,
                (e.centroidY - 90.0) / 90.0, e.spreadY / 60.0,
                e.aggression / 50.0,         e.inOurHalf / 4.0,
                e.avgSpeed / 80.0,           e.peakSpeed / 80.0,
                e.maxApproach / 80.0,        e.nApproaching / 4.0,
                e.nearBallSpeed / 80.0,      (e.nearGoalDist - 110.0) / 110.0,
            };
            // ── 慢层(2026-07-25, 用户令"快层改慢层"): tun().slowLayer>0.5 时, φ 不再
            // 逐帧喂实时值, 而是只在对手原型(OpponentModel 已带滞回)稳定切换时才
            // 锁存/重采样, 原型内 φ 恒定→矩阵输出恒定, 治"每秒都在变"; conf 仍用
            // 实时 obsConf(感知不到→衰0→逐位忠实, 保"看不到也不崩"契约)。切换时
            // 线性斜坡过渡防跳变。关(默认)=逐帧连续快层, 逐位不变。──
            if (tun().slowLayer > 0.5) {
                constexpr int kSlowMinDwell = 50;   // 两次切换最小驻留帧(防原型 A↔B 抖)
                constexpr int kSlowRamp     = 15;   // 切换斜坡帧(过渡时长)
                int arch = (int)e.archetype;
                bool doSwitch = (slowArch_ < 0) ||
                                (arch != slowArch_ && slowDwell_ >= kSlowMinDwell);
                if (doSwitch) {
                    bool first = (slowArch_ < 0);
                    for (int c = 0; c < kPolicyFeat; ++c) {
                        phiSlowPrev_[c]   = first ? phi[c] : phiSlowEff_[c];
                        phiSlowTarget_[c] = phi[c];
                    }
                    slowRamp_  = first ? 1.0 : 0.0;
                    slowArch_  = arch;
                    slowDwell_ = 0;
                    if (!first) {
                        static const char* kAn[kOppArchetypeCount] =
                            {"均衡", "全攻", "龟缩", "侧上", "侧下"};
                        LOGI("STRATEGY", "慢层 原型切换→%d(%s), 锁存φ重采样(斜坡%d帧)",
                             arch, (arch >= 0 && arch < kOppArchetypeCount) ? kAn[arch] : "?",
                             kSlowRamp);
                    }
                } else {
                    if (slowDwell_ < 1000000) ++slowDwell_;
                    if (slowRamp_ < 1.0)
                        slowRamp_ = std::min(1.0, slowRamp_ + 1.0 / kSlowRamp);
                }
                double phiEff[kPolicyFeat];
                for (int c = 0; c < kPolicyFeat; ++c) {
                    phiEff[c] = phiSlowPrev_[c] +
                                (phiSlowTarget_[c] - phiSlowPrev_[c]) * slowRamp_;
                    phiSlowEff_[c] = phiEff[c];
                }
                applyPolicyMatrix(phiEff, e.obsConf);
            } else {
                applyPolicyMatrix(phi, e.obsConf);
            }
            // 快层增量诊断(2026-07-24 用户令"让黑箱开口"): 每25帧(1s)一次, conf
            // >0.01 才打(睡着=不刷屏)。列|动层增量|Top5的参数 基线→实际, 直接
            // 看动层每秒把哪几个量往哪调、调多少——判快层是有效自适应还是噪声。
            if ((frameCount_ % 25) == 0) {
                const auto& pd = policyDiag();
                if (pd.valid && pd.conf > 0.01) {
                    static const char* kNm[kPolicyOut] = {
                        "endVXishu","windupFrames","shootLoops","approachGain","fullbackSpeed",
                        "goalieSpeed","goalieMoveSpeed","fullbackX","guardMidX",
                        "guardUpBandLo","guardUpBandHi","guardDnBandLo","guardDnBandHi",
                        "vertGuardUpY","vertGuardDnY","vertGuardXLim","assistLagX","assistLagY",
                        "assistShootDist","assistShootDistNear","pressShallow","pressDeep",
                        "pressMaxUp","pressMaxDn","pressFloorDn","sinkOffset","pushCap",
                        "atkDepth","atkSideOff","atkArmX","atkOppBack"};
                    int idx[kPolicyOut];
                    for (int i = 0; i < kPolicyOut; ++i) idx[i] = i;
                    std::sort(idx, idx + kPolicyOut, [&](int a, int b) {
                        return std::fabs(pd.actual[a] - pd.base[a]) >
                               std::fabs(pd.actual[b] - pd.base[b]); });
                    char buf[512]; int off = 0;
                    for (int k = 0; k < 5 && off < (int)sizeof(buf) - 48; ++k) {
                        int r = idx[k];
                        off += std::snprintf(buf + off, sizeof(buf) - off,
                            "%s%s %.1f→%.1f(%+.1f)", k ? ", " : "",
                            kNm[r], pd.base[r], pd.actual[r], pd.actual[r] - pd.base[r]);
                    }
                    LOGI("STRATEGY", "快层 conf=%.2f 增量Top5: %s", pd.conf, buf);
                    // 12个对手特征原始实测值(此前只在仿真csv, 真机零记录)——直接
                    // 核对: 质心/侵略性/速度是否随对手合理变化, 还是识别噪声乱跳。
                    LOGI("STRATEGY", "快层φ(对手实测) 线X=%.0f 质心(%.0f,%.0f) Y展=%.0f "
                         "侵略=%.1f 我半场=%.1f 均速=%.0f 峰速=%.0f 逼近速=%.0f 逼近数=%.1f "
                         "近球速=%.0f 近门距=%.0f",
                         e.lineX, e.centroidX, e.centroidY, e.spreadY, e.aggression,
                         e.inOurHalf, e.avgSpeed, e.peakSpeed, e.maxApproach,
                         e.nApproaching, e.nearBallSpeed, e.nearGoalDist);
                }
            }
        }
        // 战术反应层(快层, 同一自适应开关): 对手逐车速度 → 后卫危险预判/拦截提前量。
        // τ=0.3s ≈ 高速车 30cm 提前量; 开关关时灌零速+τ0, 消费点逐位同原版。
        {
            std::array<Vec2, 6> ev{};
            std::array<Vec2, 5> av{};
            double tau = 0.0;
            if (config_.adaptiveProfiles || config_.policyMatrix) {   // 矩阵模式同享快层
                const auto& vel = oppModel_.estimate().vel;
                for (int i = 0; i < 5; ++i) { ev[i + 1] = vel[i]; av[i] = vel[i]; }
                tau = 0.3;
            }
            setExecutorOppVelocity(ev, tau);
            setAllocatorOppVelocity(av, tau);
        }
    }

    // ── 球历史（原 oldBallPt）+ 上下趋势 down / 向我方运动 flag_1 ──
    // 原 formInterpret 用 oldBallPt[0]/[3]/[6] 判定球的运动趋势。
    for (int k = 6; k >= 1; --k) ballHist_[k] = ballHist_[k - 1];
    ballHist_[0] = ball_;
    // ★忠实旧版(DecisionMakingx.cpp:18476)★ down 链式单调判定。
    // ⚠存储序：旧 oldBallPt[0]=【最旧】、[6]=最新；新 ballHist_[0]=【最新】、[6]=最旧(反序)。
    // 旧 down=1 条件 oldBallPt[0].y>[3].y>[6].y = 最旧>中>最新 = y 随时间【递减】。
    // 换成新版反序索引: 最旧=ballHist_[6]、最新=ballHist_[0] → [6].y>[3].y>[0].y。
    // 此前误用 [0]>[3]>[6](当[0]=最旧算)→ down 物理取反 → 阵型 15/16(上下护球)漂移
    // (seqH mf5: 老 down≠1 给15, 新 down=1 给16, state诊断定位)。flag_1 经 BallTracker.at 已补偿, 此处独立。
    if (ballHist_[6].y > ballHist_[3].y && ballHist_[3].y > ballHist_[0].y)
        ballDown_ = 1;
    else if (ballHist_[6].y < ballHist_[3].y && ballHist_[3].y < ballHist_[0].y)
        ballDown_ = -1;
    else
        ballDown_ = 0;
    // flag_1=1 ⇔ 球向我方球门(x 递减)。旧 [0]=最旧: [0].x>[3].x>[6].x = 旧>新 = 递减;
    // 新 ballHist_[0]=最新 → 忠实换算 [6].x>[3].x>[0].x。此前 [0]>[3]>[6] 判成
    // "x 递增=1" → 方向反了 → form19 x<140 段角色列表走错支(C: 每帧 [32,2,33,68]
    // vs 旧 [2,32,68,33], 列表对拍暴露)。
    ballFlag1_ = (ballHist_[6].x > ballHist_[3].x &&
                  ballHist_[3].x > ballHist_[0].x) ? 1 : 0;
}

// ═══════════════════════════════════════════════════════════════
//  决策制定：区域 → 阵型 → 角色 → 分配
//  原 MiroSot_DecisionMaking() line 14716
// ═══════════════════════════════════════════════════════════════

void StrategyEngine::makeDecision(const VisionResult& /*vision*/) {
    // ── iWarningFlag：数我方车在防守框(x<30, 55<y<125)内的数量 ──
    // 原 line 14640-14657：≥4 车挤压时递减到 0，用于切换角色排布。
    int defendCount = 0;
    for (int i = 1; i <= 5; ++i)
        if (robots_[i].x < 30 && robots_[i].y > 55 && robots_[i].y < 125)
            defendCount++;
    if (defendCount > 3) {
        if (--iWarningFlag_ < 0) iWarningFlag_ = 0;
    } else {
        iWarningFlag_ = 100;
    }

    // ── 步骤1：区域分类 (原 GetAreaNo，1-32) ──
    int rawZone = classifyZone(ball_, config_.fieldHalf);
    // ── 步骤1.5：zone 空间滞回(v4门控, 2026-07-24 取证实锤——病根层修复):
    // 球骑区界切线(右墙带 y≈160/65/18、y≈90 中线)时像素噪声→zone 逐帧翻转
    // (翻转率49-66%)→角色 A↔B↔A 震荡(每车百余次/场)→双控制器轮速打架→
    // 车抽搐/冻结(净位移≈0)。铁证: 球静止(218,65)骑 z28|z29, zone 逐帧翻,
    // 角色1↔2 翻17次/车零位移4.3s。修法: zone 只在球相对"上次切换点"移动
    // >kZoneHystCm 才切换——静止/骑线抖动(±1-2cm)被滤(维持旧 zone), 球真滚
    // 过去(快球一帧8cm/慢球累积)才切。门关=逐帧直判, 逐位忠实(金标)。
    if ((tun().guardBallSide > 0.5 || tun().fixStable > 0.5) && zoneAnchorInit_) {
        if (rawZone != currentZone_) {
            const double moved = std::hypot(ball_.x - zoneAnchor_.x,
                                            ball_.y - zoneAnchor_.y);
            if (moved < 4.0) rawZone = currentZone_;   // 骑线抖动: 维持旧 zone
            else zoneAnchor_ = ball_;                  // 真过界: 锚点跟到切换处
        }
        // rawZone==currentZone: 锚点保持在上次切换点(骑线移动累积不清零)
    } else {
        zoneAnchor_ = ball_;
        zoneAnchorInit_ = true;
    }
    currentZone_ = rawZone;

    // ── 步骤2：阵型选择 (常规: 阵型号=区号; 开球/定位球窗口: 100-109) ──
    currentForm_ = selectFormation(currentZone_, config_.startMode,
                                   config_.startState, inStartWindow_,
                                   config_.dqDirect, startTimer_);

    // ── 步骤3：阵型解析 (原 formInterpret) ──
    currentRoles_ = interpretFormation(currentForm_, iWarningFlag_, ballDown_,
                                       ballFlag1_, ball_, config_.startState);
    // ── 步骤3.5：角色集防弹回(v4门控, 2026-07-24 真机+日志双实锤: 球在区界
    // 抖动 → 角色震荡每车百余次/场, 目标远点互跳 → 轮速打架 = 车抽搐/冻结)。
    // 非对称设计(v1"全集冻结5帧"实锤防守迟滞: 失球3→13/PKA 4→10 即废):
    // 【新集立即生效】(转换速度=忠实分毫不损); 只有"回到最近25帧待过的某个集"
    // (=A↔B↔A 二元 或 A→B→C→A 三角循环特征——v2 从单集弹回扩到环形3集覆盖
    // 三角)才要求连续5帧确认。定位球阵型(form≥100)豁免; 门关=逐帧直判逐位忠实。
    auto commitRole = [&]() {                      // 现役集压入环形历史, 采纳新集
        roleRecent_[roleRecentHead_] = roleStableSet_;
        roleRecentFrame_[roleRecentHead_] = frameCount_;
        roleRecentHead_ = (roleRecentHead_ + 1) % 3;
        roleStableSet_ = currentRoles_;
        rolePendCount_ = 0;
    };
    if ((tun().guardBallSide > 0.5 || tun().fixStable > 0.5) && currentForm_ < 100) {
        if (!roleStableInit_) {                    // 首帧: 现役集直接采纳
            roleStableSet_ = currentRoles_;
            roleStableInit_ = true;
        }
        if (currentRoles_ == roleStableSet_) {
            rolePendCount_ = 0;                    // 与现役一致
        } else {
            bool bounceBack = false;               // 去向=最近25帧待过的某集?
            for (int k = 0; k < 3; ++k)
                if (frameCount_ - roleRecentFrame_[k] < 25 &&
                    currentRoles_ == roleRecent_[k]) { bounceBack = true; break; }
            if (!bounceBack)      commitRole();               // 单向新转换: 零延迟
            else if (++rolePendCount_ >= 5) commitRole();     // 循环去向攒稳5帧=真回迁
            else currentRoles_ = roleStableSet_;              // 循环未攒稳: 稳住现役
        }
    } else {
        roleStableSet_ = currentRoles_;            // 门关/定位球: 直通并同步现役
        roleStableInit_ = true;
        rolePendCount_ = 0;
    }
    auto& roles = currentRoles_;

    // ── 步骤4：计算每个角色的目标位置 ──
    // 守门员：球门线前方
    roleTargets_[0] = Vec2{wallleft + G_OFFSET, CENTER_Y};
    // 后卫：后场防守位置
    roleTargets_[1] = Vec2{LINE1, GOAL_UP_LINE};
    roleTargets_[2] = Vec2{LINE2, GOAL_DN_LINE};
    // 中场：中场位置，随球移动
    roleTargets_[3] = Vec2{LINE3, ball_.y};
    // 前锋：接近对方球门
    roleTargets_[4] = Vec2{wallright - DAJINGQU, CENTER_Y};

    // ── 根据球位置动态调整目标位置 ──
    for (int i = 0; i < 5; ++i) {
        // 目标位置向球方向偏移 20%，保证阵型紧凑
        roleTargets_[i] = roleTargets_[i] + (ball_ - roleTargets_[i]) * 0.2;
        // 边界限制
        roleTargets_[i].x = clamp(roleTargets_[i].x + wallleft, wallright - roleTargets_[i].x);
        roleTargets_[i].y = clamp(roleTargets_[i].y + wallbottom, walltop - roleTargets_[i].y);
    }

    // ── 步骤5：角色分配 ──
    // 用成本最小化算法将5个角色分配给5个机器人
    std::array<Pose2D, 5> ourRobots = {
        robots_[1], robots_[2], robots_[3], robots_[4], robots_[5]
    };
    // 灌入上一帧 actProcess 存下的按车 EndProcessFlag(车号 1-5 → robot 0-4),
    // 供本帧评分锁死当前射手(原 charPerformance 读的运动层全局)。
    // ★忠实旧域语义★ 旧 EndProcessFlag 是【单一全局】: 评分时所有车读同一个值
    // (= 上一帧 actProcess 里最后一次末端函数写下的)。此前按车独立 → 只有"自己
    // 末端踢过"的车享 ×0.5 → 排名与旧不同(C: EPF=1 时 68/33 分给不同车)。
    // endProcessFlag_[0] 存帧级单值(actProcess 尾采集)。
    std::array<int, 5> epfByRobot;
    epfByRobot.fill(endProcessFlag_[0]);
    setEndProcessFlags(epfByRobot);

    // 开球手失联降级(保险开关): 灌本帧识别状态, 主开球手失联时钉位役就近降级
    {
        std::array<bool, 5> det;
        for (int i = 0; i < 5; ++i) det[i] = carDetected_[i + 1];
        setAllocatorKickerFallback(config_.kickerFallback, det);
    }

    // ── 帧全局 defendmount/charrobot(原 preProcess14 line 14638-14701, 在分配【前】算好)──
    // 评分层 case32 也读 defendmount+对手位置(原 charPerformance 读决策全局), 故这里
    // (而非 actProcess)计算并同时灌执行层(setDefenseCounts)与评分层(setAllocatorContext)。
    {
        int count = 0;
        for (int i = 1; i <= 5; ++i)
            if (robots_[i].x < 30 && robots_[i].y < 125 && robots_[i].y > 55) count++;
        int defendmount = (count > 3) ? 2 : (count > 2 ? 1 : 0);
        int count3 = 0;
        for (int i = 1; i <= 4; ++i)   // 原 for(i=1;i<ROBOTAMOUNT;i++) → 1..4, 不含守门车5
            if (robots_[i].x < 30 && robots_[i].x > 10 &&
                robots_[i].y < 125 && robots_[i].y > 55) count3++;
        int charrobot = (count3 < 2) ? 0 : 1;
        // iWarningFlag2(原 preProcess14 line 14676-14683): ForbinCount==1 → 递减钳0, 否则 100
        int count2 = 0;
        for (int i = 1; i <= 5; ++i)
            if (robots_[i].x < 15 && robots_[i].y > 65 && robots_[i].y < 115) count2++;
        int forbin = (count2 > 3) ? 2 : (count2 > 2 ? 1 : 0);
        if (forbin == 1) { if (--iWarningFlag2_ < 0) iWarningFlag2_ = 0; }
        else iWarningFlag2_ = 100;
        setDefenseCounts(defendmount, charrobot, iWarningFlag2_);
        std::array<Vec2, 5> opp5;
        for (int i = 0; i < 5; ++i) opp5[i] = opponents_[i + 1];
        setAllocatorContext(opp5, defendmount);
    }

    allocateRoles(roles, ourRobots, ball_, roleTargets_, robotRoles_,
                  ballTracker_.forecast(), ballTracker_.approachingLeftWall());

    // ★粘性基准记录在稳定化【之前】★ 旧版调用序(DecisionMakingx.cpp:14727-14730):
    // charAllot → robotManager(此处 oldResult[car]=currentResult[car] ← 【原始分配】)
    // → bestManager(钉位改 bestResult 再写回 currentResult)。即 oldResult = 稳定化前
    // 的 raw 分配, 执行用稳定化后的。此前记在 stabilize 之后 → 粘性基准差一层 →
    // 数帧后分配漂移(seqH mf5: 同角色集但 32/33/2 分错车)。
    recordStabilizedRoles(robotRoles_, currentRoles_);

    // ── 角色粘性优化 (bestManager) ──
    bool inPenalty = (currentZone_ == 100 || currentZone_ == 101);
    stabilizeAssignments(ourRobots, currentRoles_, robotRoles_, 5, inPenalty);


    // ══【主动偏离·增强】后场解围(config_.clearanceBoost, 默认 false=完全忠实)══
    // 数据依据(match_sim 20 场基线): 球被压在本方 1/3 区最长 159-172 秒仍 0:0——
    // 旧设计后卫只站桩挡枪、前锋目标钳 x≥55 不回场, 后场无人清球。
    // 触发: 球 x<73.3 且球速 <8cm/s 连续 >50 帧(2s);
    // 动作: 离球最近的非守门车所在 slot 临时改 role26(旧版现成"清球"case,
    //       csClearBall 往对方半场/边路踢); 球出 1/3 区或提速即自动解除。
    // 放在 stabilize 之后、粘性记录之前已记 raw——本覆盖不进粘性基准, 纯执行层替换。
    // ⚠ 实验结论(match_sim 20场×2轮 A/B, 保留代码供后续改进参考, 默认必须 false):
    //   v1 瞬时球速门: 围困中触发不了(球被拨动速度常超阈), 常规低速组织却误拉后卫
    //      → 滞留 36.8→39.5%, 失球 14→25。【否决】
    //   v2 位移滞留门(75帧位移<12cm+滞回): 围困中把最近的堵枪后卫拉去清球 → 射门
    //      走廊洞开, 旧队门口带 50→73 次, 滞留 36.8→46.9%, 抖动 246→445。【否决】
    //   教训: 围困的瓶颈不是"没人想清球"而是"清球车要绕到球后方=穿过人堆做不到"。
    //   正解方向: 设计式解围配合(如贴墙楔形: 一车顶住+一车沿墙扫)——另立实验。
    if (config_.clearanceBoost) {
        clearRing_[clearRingIdx_] = ball_;
        clearRingIdx_ = (clearRingIdx_ + 1) % 75;
        if (clearWarm_ < 75) ++clearWarm_;
        Vec2 old75 = clearRing_[clearRingIdx_];   // 环上最旧
        if (!clearing_) {
            if (clearWarm_ >= 75 && ball_.x < 73.3 && ball_.distTo(old75) < 12.0) {
                clearing_ = true;
                clearAnchor_ = ball_;
            }
        } else {
            if (ball_.x > 85.0 || ball_.distTo(clearAnchor_) > 30.0)
                clearing_ = false;
        }
        if (clearing_) {
            int best = -1; double bd = 1e18;
            for (int r = 0; r < 4; ++r) {           // 车1-4(不动守门车5)
                double d = ourRobots[r].position().distTo(ball_);
                if (d < bd) { bd = d; best = r; }
            }
            if (best >= 0)
                for (int s = 0; s < 5; ++s)
                    if (robotRoles_[s] == best) { currentRoles_[s] = 26; break; }
        }
    }
}

// ═══════════════════════════════════════════════════════════════
//  执行角色行为：为每个机器人执行其分配的角色
//  原 actProcess() line 18392 + charInterpret() line 18473
// ═══════════════════════════════════════════════════════════════

void StrategyEngine::actProcess(std::array<WheelVelocity, 12>& outputs) {
    // defendmount/charrobot 已在 makeDecision 分配前算好并灌入(评分层+执行层共用,
    // 忠实旧版 preProcess14 的时序), 此处不再重复计算。

    // 复用 makeDecision 已算好的角色列表（原 formInterpret 结果）
    auto& roles = currentRoles_;

    // ★忠实旧版执行顺序★ 旧 actProcess 是 for(i=1;i<=5) charInterpret(i,currentResult[i])
    // ——按【车号 1..5】顺序执行, 而非按分配 slot 顺序。跨角色帧全局(g_secondpt
    // case32写→case33读, g_robotY1/Y2 互写读)对执行顺序敏感: slot 序≠车号序时读到
    // 陈旧值 → 目标点/到位判定分歧(frame_diff 场景A role33 frame5 暴露)。故先建
    // 车号→角色/slot 映射, 再严格按车号 1..5 执行。
    int roleOfCar[6] = {0,0,0,0,0,0};
    int slotOfCar[6] = {0,0,0,0,0,0};
    for (int slot = 0; slot < 5; ++slot) {
        int car = robotRoles_[slot] + 1;
        if (car >= 1 && car <= 5) { roleOfCar[car] = roles[slot]; slotOfCar[car] = slot; }
    }

    for (int car = 1; car <= 5; ++car) {
        int role = roleOfCar[car];
        const Pose2D& robot = robots_[car];

        // ── 1. 执行角色行为 ──
        // ★忠实旧版★ 车与车之间【不复位】EndProcessFlag(旧 actProcess 无复位;
        // 末端函数各自在入口清 0), 帧内自然演化; 帧尾取单值供下一帧评分(旧的
        // 单一全局语义)。此前每车复位+按车存 → 评分域语义偏离。
        executeRole(car, role, outputs[car]);

        // ── 【删除】毯式卡死自恢复 ──
        // 旧版 AvoidSelfDeal 在决策环里的两处调用(19931/19967)均落在 19846-19976
        // 的块注释【死代码】内——老版比赛环从不调它。此前每帧每车无条件调 →
        // 定点/慢速车(后卫钉位、守门站桩)被误判"卡死"打(-30,-60)逃逸弧, 覆盖正常
        // 输出(frame_diff A/B/D/E/G 首分歧全是该定值对)。忠实 = 不调。
        (void)slotOfCar;
    }
    // 帧尾: 采集本帧末端标志单值(最后写它的末端函数留下的), 供下一帧评分。
    endProcessFlag_[0] = lastEndProcessFlag();
}

// ═══════════════════════════════════════════════════════════════
//  角色行为执行 — 原 charInterpret() 的 switch 语句
//  根据角色编号调用对应的运动/射门/防守函数
// ═══════════════════════════════════════════════════════════════

void StrategyEngine::executeRole(int robotNo, int role,
                                  WheelVelocity& output) {
    const Pose2D& robot = robots_[robotNo];

    // 委托给 RoleExecutor 处理全部 48+ 个角色 case
    fira::strategy::executeRole(robotNo, role, robot, ball_, robots_, opponents_, 5,
                roleTargets_[robotNo - 1], currentForm_, config_,
                ballTracker_.forecast(), ballTracker_.approachingLeftWall(), ballHist_, output);
}



// ═══════════════════════════════════════════════════════════════
//  主入口点 step() — 每帧调用一次 (25Hz)
//  原 Startx() line 14591 → MiroSot_DecisionMaking() line 14716
// ═══════════════════════════════════════════════════════════════

void StrategyEngine::step(const VisionResult& vision,
                           std::array<WheelVelocity, 12>& outputs) {
    if (!initialized_) return;

    frameCount_++;
    fira::Log::setFrame(frameCount_);

    // step内部分段秒表(2026-07-27 真机step 8.2ms vs 仿真0.04ms 之谜): 每200步一行。
    using SClk = std::chrono::steady_clock;
    const auto sp0 = SClk::now();

    // ── 重置角色分配器帧状态 ──
    resetRoleAllocatorFrame();

    // ── 阶段1：预处理（坐标变换、镜像）──
    preProcess(vision);
    const auto sp1 = SClk::now();

    // ★2026-07-14 忠实化★ 此前普通开球前 50 帧走"站桩归位"(step 提前返回不决策):
    // 车已被归位按钮摆好, 再归位=原地站 2 秒, 而旧版从哨响第 1 帧就打开球窗
    // (阵型100=旋转开球+冲抢/101=防守)——开球争抢 25/30 落后的根因。删除该块,
    // 普通开球与定位球统一走阶段 2.5 开球窗(赛前摆位由归位按钮负责, 与旧版同)。

    // ── 阶段2.5：开球窗口计时(旧 taskDecompose IsStart/timer/timelimit) ──
    // 窗口内 makeDecision 用开球/定位球阵型(100-109), 超时(帧)后永久转常规:
    // 普通开球 40 / 点球守 30 / 点球攻 35 / 门球 40 / 任意球·争球 80
    // (旧 line 15839-15851)。
    // v4门开·开球窗防呆(2026-07-24 真机实锤): 现场"停哪儿打哪儿", 球不在中圈
    // 却挂着开球阵型(form=100 撑满40帧)——39(原地自转)/40(盲冲)无球可开, 纯属
    // 开场转圈2秒。普通开球且球离中圈>25cm → 视为无开球, 立即转常规阵型。
    // 仿真开球恒摆中圈(<25cm), 此判定不触发, 联赛/金标行为零影响。
    if (inStartWindow_ && (tun().guardBallSide > 0.5 || tun().fixStable > 0.5) &&
        config_.startMode == StartMode::NormalStart &&
        ball_.distTo({110.0, 90.0}) > 25.0) {
        inStartWindow_ = false;
        LOGI("STRATEGY", "开球窗跳过: 球(%.0f,%.0f)不在中圈, 直接转常规", ball_.x, ball_.y);
    }
    if (inStartWindow_) {
        ++startTimer_;
        int timelimit;
        if (config_.startMode == StartMode::NormalStart)
            timelimit = frS(40);   // 原版 40 帧@25Hz=1.6s; 按节拍换算保持物理时长(拨球+接球冲完整走完)
        else if (config_.startMode == StartMode::PenaltyKick)
            timelimit = (config_.startState != StartState::Attack) ? 30 : 35;
        else if (config_.startMode == StartMode::GoalKick)
            timelimit = 40;
        else
            timelimit = 80;
        if (startTimer_ >= timelimit) inStartWindow_ = false;
    }
    // 窗口帧计数下发执行层(守点球门将预站位用; 窗口外/常规恒 0)
    setExecutorStartTimer(inStartWindow_ ? startTimer_ : 0);
    setExecutorStartTime25(inStartWindow_ ? startTimer_ / rateScale_ : 0.0);

    // ── 阶段3：决策制定 ──
    const auto sp2 = SClk::now();
    makeDecision(vision);
    const auto sp3 = SClk::now();

    // ── 阶段4：执行角色行为 ──
    actProcess(outputs);
    const auto sp4 = SClk::now();
    if (std::getenv("FIRA_DBG_PK") && frameCount_ <= 60)
        std::fprintf(stderr, "[SPW] f=%d win=%d timer=%d form=%d roles=%d,%d,%d,%d,%d kick=%d frz=%d\n",
                     frameCount_, (int)inStartWindow_, startTimer_, currentForm_,
                     currentRoles_[0], currentRoles_[1], currentRoles_[2], currentRoles_[3], currentRoles_[4],
                     spKickerCar_, (int)spFreezeOn_);

    // ── 阶段4.45：保险·主攻远球救援(开关, 默认关=逐位原版) ──
    // 旧版固有缺陷(现场日志 frame140 盘面, 新旧引擎逐位同为 (-37.6,-52.4),
    // tests/field_repro 复现): 射门役在"车在己方深处+球远在对方半场"的冷盘面
    // 以 ~19cm/s 倒车弧线蟹爬接近 120cm 外的球——真车贴电机死区=原地转圈。
    // 检测: 射门役距球>40cm 且指令净接近速度<25cm/s(正常快攻链 60+)持续 25 帧
    // (1s) → 接管为"奔球后站位"(同 executePenaltyOrFreeKick), 距球<30cm 交还原链。
    if (config_.attackRescue) {
        auto isShooter = [](int role) {
            return role == 2 || role == 11 || role == 30 || role == 31 || role == 68;
        };
        auto roles = carRoles();
        for (int c = 1; c <= 5; ++c) {
            if (!carDetected_[c] || !isShooter(roles[c])) {
                rescueAway_[c] = 0; rescueOn_[c] = false;
                continue;
            }
            double dist = robots_[c].position().distTo(ball_);
            if (rescueOn_[c]) {
                if (dist < 30.0) { rescueOn_[c] = false; rescueAway_[c] = 0; }
            } else if (dist > 40.0) {
                double fwd = (outputs[c].left + outputs[c].right) / 2.0;
                double bearing = std::atan2(ball_.y - robots_[c].y,
                                            ball_.x - robots_[c].x);
                double radial = fwd * std::cos(robots_[c].theta - bearing);
                if (radial < 25.0) {                  // 净接近速度不足(含背球/原地转/蟹爬)
                    // frS 换算(2026-07-28 补漏: 90Hz下1s判据缩成0.28s→30秒抢管15次拉锯)
                    if (++rescueAway_[c] >= (int)frS(25)) {
                        rescueOn_[c] = true;
                        LOGI("STRATEGY", "远球救援接管: 车%d 役%d 距球%.0fcm 接近速度%.0fcm/s 持续过低",
                             c, roles[c], dist, radial);
                    }
                } else {
                    rescueAway_[c] = 0;
                }
            } else {
                rescueAway_[c] = 0;
            }
            if (rescueOn_[c]) {
                // 全速奔"球后 8cm"(球→对方门反向), 到位后由原链(dist<30 释放)接管细活。
                // 用归位同款 toPositionN(先转向后直奔, 90 速)——executePenaltyOrFreeKick
                // 是点球短距用的(30速+PD允许倒车), 跨场调用会退化成同款倒车蟹爬。
                Vec2 goal{wallright, CENTER_Y};
                Vec2 dir = goal - ball_;
                Vec2 approach = ball_;
                if (dir.length() > 1e-6) approach = ball_ - dir.normalized() * 8.0;
                toPositionN(robots_[c], approach, 90.0, outputs[c]);
            }
        }
    }

    // ── 阶段4.46：调角直冲 v4-minimal(chargeShot, 2026-07-28 02:30 用户令
    //    "一点一点改, 先来调角直冲这个最关键") ──
    // 只做临门一脚: 车已在球后且大致在射门线上才接管(站位交给原链)。
    // v3真机血债三修: ①冲刺带位置反馈——连续frS(8)帧距球不缩=中止(朝向180°翻转
    //   跑反从100cm逃逸变20cm内刹住, 反向端因此可保留); ②删冲刺中的角度中止
    //   (起冲↔调角抖动循环根源), 小漂移靠微分修正, 大错误距离反馈兜底;
    // ③中止带冷却frS(25), 禁止立即重挂载。保留v3有效件: 主攻粘锁/瞄角锁死/僚机接应位。
    if (tun().chargeShot > 0.5) {
        auto isShooterC = [](int role) {
            return role == 2 || role == 11 || role == 30 || role == 31 || role == 68;
        };
        auto rolesC = carRoles();
        auto lineClear = [&](double aimY) {
            double clear = 1e9;
            const double vx = 220.0 - ball_.x, vy = aimY - ball_.y;
            const double L2 = vx * vx + vy * vy;
            if (L2 < 1e-9) return clear;
            for (int oi = 1; oi <= 5; ++oi) {
                const Vec2& o = opponents_[oi];
                double t = std::clamp(((o.x - ball_.x) * vx + (o.y - ball_.y) * vy) / L2, 0.0, 1.0);
                const double dx = o.x - (ball_.x + t * vx), dy = o.y - (ball_.y + t * vy);
                clear = std::min(clear, std::sqrt(dx * dx + dy * dy));
            }
            return clear;
        };
        // 主攻粘锁: 已挂载者保持; 无人挂载才按距离竞标
        int charger = -1;
        for (int c = 1; c <= 5; ++c)
            if (chargePhase_[c] > 0 && carDetected_[c] && isShooterC(rolesC[c]) && !rescueOn_[c]) {
                charger = c; break;
            }
        if (charger < 0) {
            double dBest = 1e9;
            for (int c = 1; c <= 5; ++c) {
                if (!carDetected_[c] || !isShooterC(rolesC[c]) || rescueOn_[c]) continue;
                if (robots_[c].x > 208.0) continue;          // 门前/门内的车无主攻资格(1号进门实锤)
                if (frameCount_ < chargeCool_[c]) continue;  // 冷却车无资格→僚机顶上=轮转(2号不射实锤)
                double d = robots_[c].position().distTo(ball_);
                if (d < dBest) { dBest = d; charger = c; }
            }
        }
        auto abortCharge = [&](int c, int coolFrames) {
            chargePhase_[c] = 0; chargeAimY_[c] = 0.0;
            chargeCool_[c] = frameCount_ + coolFrames;
        };
        for (int c = 1; c <= 5; ++c) {
            if (!carDetected_[c] || !isShooterC(rolesC[c]) || rescueOn_[c]) {
                if (c != charger) chargePhase_[c] = 0;
                continue;
            }
            const Pose2D& rb = robots_[c];
            if (c != charger) {
                chargePhase_[c] = 0;
                // 僚机接应位(v3验证有效)
                if (charger > 0 && ball_.x > 118.0) {
                    double sCh = (robots_[charger].y >= ball_.y) ? 1.0 : -1.0;
                    Vec2 st{std::clamp(ball_.x - 35.0, 110.0, 185.0),
                            std::clamp(ball_.y - sCh * 34.0, 20.0, 160.0)};
                    if (rb.position().distTo(st) > 4.0) {
                        toPositionN(rb, st, 85.0, outputs[c]);
                        std::array<Pose2D, 5> tmW; for (int i = 0; i < 5; ++i) tmW[i] = robots_[i + 1];
                        avoidSelfRobotsM(rb, tmW, c - 1, st, 60.0, outputs[c]);
                    } else {
                        turnToPointPD(rb, ball_, 0, outputs[c]);
                    }
                }
                continue;
            }
            // ── 以下仅主攻 ──
            double dBall = rb.position().distTo(ball_);
            // 挂载: 冷却期外 + 球在进攻半场 + 距球8~50cm + 已在球后射门线附近
            if (chargePhase_[c] == 0) {
                if (frameCount_ < chargeCool_[c]) continue;
                if (!(ball_.x > 118.0 && ball_.x < 206.0 && dBall > 8.0 && dBall < 50.0)) continue;
                const double clUp = lineClear(102.0), clDn = lineClear(78.0);
                double aimY = (std::fabs(clUp - clDn) > 3.0) ? (clUp > clDn ? 102.0 : 78.0)
                                                             : (ball_.y > CENTER_Y ? 78.0 : 102.0);
                double lx0 = 220.0 - ball_.x, ly0 = aimY - ball_.y;
                double ln0 = std::hypot(lx0, ly0); if (ln0 < 1e-6) continue;
                lx0 /= ln0; ly0 /= ln0;
                const double proj0 = (rb.x - ball_.x) * lx0 + (rb.y - ball_.y) * ly0;
                const double lat0  = std::fabs(-(rb.x - ball_.x) * ly0 + (rb.y - ball_.y) * lx0);
                if (proj0 < -6.0 && lat0 < 20.0) {          // 在球后±20cm走廊内 → 接管
                    chargePhase_[c] = 2; chargeAimY_[c] = aimY;
                } else continue;                             // 站位交给原链
            }
            // 释放: 球回撤/跟丢
            if (ball_.x < 108.0 || dBall > 75.0) { abortCharge(c, (int)frS(15)); continue; }
            const Vec2 corner{220.0, chargeAimY_[c]};
            double lx = corner.x - ball_.x, ly = corner.y - ball_.y;
            double ln = std::hypot(lx, ly);
            if (ln < 1e-6) { abortCharge(c, (int)frS(15)); continue; }
            lx /= ln; ly /= ln;
            const double proj = (rb.x - ball_.x) * lx + (rb.y - ball_.y) * ly;
            double bear = std::atan2(corner.y - ball_.y, corner.x - ball_.x);
            double errF = normalizeAnglePI(bear - rb.theta);
            double errB = normalizeAnglePI(bear - (rb.theta + PI));
            // 相位2: 就近端原地对线(双端: 转角永≤90°)
            if (chargePhase_[c] == 2) {
                if (proj > -2.0) { abortCharge(c, (int)frS(15)); continue; }   // 球到身后→交还原链
                int    dir = (std::fabs(errF) <= std::fabs(errB)) ? 1 : -1;
                double err = (dir > 0) ? errF : errB;
                if (std::fabs(err) < 0.13) {
                    chargePhase_[c] = 3; chargeDir_[c] = dir;
                    chargeLastD_[c] = dBall; chargeNoClose_[c] = 0;
                    chargeT0_[c] = frameCount_;
                } else {
                    double w = std::clamp(err * 60.0, -40.0, 40.0);
                    outputs[c].left = -w; outputs[c].right = w;
                    continue;
                }
            }
            // 相位3: ±满速直冲(位置反馈是唯一裁判, 不再看角度)
            if (chargePhase_[c] == 3) {
                if (rb.x > 204.0) { abortCharge(c, (int)frS(20)); continue; }  // 门线前刹车(1号惯性进门实锤)
                if (proj > 2.0) { abortCharge(c, (int)frS(10)); continue; }    // 穿球=成功交棒
                // 位置反馈: 距球连续frS(8)帧无缩短 → 冲错方向/被挡, 中止冷却
                if (dBall >= chargeLastD_[c] - 0.05) {
                    if (++chargeNoClose_[c] > (int)frS(8)) { abortCharge(c, (int)frS(25)); continue; }
                } else chargeNoClose_[c] = 0;
                chargeLastD_[c] = dBall;
                if (frameCount_ - chargeT0_[c] > (int)frS(40)) { abortCharge(c, (int)frS(25)); continue; }
                double errNow = (chargeDir_[c] > 0) ? errF : errB;
                double corr = std::clamp(errNow * 40.0, -18.0, 18.0);
                double base = 100.0 * chargeDir_[c];
                outputs[c].left  = base - corr * chargeDir_[c];
                outputs[c].right = base + corr * chargeDir_[c];
            }
        }
    }

    // ── 阶段4.48：保险·互撞解锁(开关, 默认关=逐位原版) ──
    // 真机实锤(2026-07-15 蓝队4车): role1×role68 顶角互别、role68 全速怼趴窝
    // role32/33——接触死锁无解围(旧版毯式 AvoidSelfDeal 本就是死代码, 忠实不接;
    // attackRescue 只救距球>40cm)。仿真 separateCars 每帧弹开重叠, 真车保险杠
    // 咬死+电机堵转=sim2real 缝隙。
    // 检测: 两车距<11cm 且双方帧位移<0.6cm 且至少一方 |L|+|R|>15, 持续20帧(0.8s)
    // → 让位方=离球远者(都有指令时; 同距取大车号)/唯一有指令方, 倒车弧15帧(0.6s),
    // 与所有邻车分离>16cm 提前释放。放在 PenaltyOnly 之前: 解锁指令可被
    // 更高层规则覆盖(规则优先), 但覆盖场景(开球手/点球)几乎不与死锁并发。
    if (config_.mutualUnstick) {
        for (int a = 1; a <= 5; ++a) for (int b = a + 1; b <= 5; ++b) {
            if (!carDetected_[a] || !carDetected_[b]) { pairJam_[a][b] = 0; continue; }
            double d  = robots_[a].position().distTo(robots_[b].position());
            double ma = robots_[a].position().distTo(prevRobots_[a].position());
            double mb = robots_[b].position().distTo(prevRobots_[b].position());
            double ca = std::fabs(outputs[a].left) + std::fabs(outputs[a].right);
            double cb = std::fabs(outputs[b].left) + std::fabs(outputs[b].right);
            bool jam = d < 11.0 && ma < 0.6 && mb < 0.6 && (ca > 15.0 || cb > 15.0);
            if (!jam) { pairJam_[a][b] = 0; continue; }
            if (++pairJam_[a][b] < 20) continue;
            pairJam_[a][b] = 0;
            int y;                              // 让位车
            if (ca > 15.0 && cb > 15.0) {
                double da = robots_[a].position().distTo(ball_);
                double db = robots_[b].position().distTo(ball_);
                y = (da > db + 0.5) ? a : (db > da + 0.5 ? b : std::max(a, b));
            } else {
                y = (ca > 15.0) ? a : b;        // 趴窝方(后卫钉位)不动, 撞入方让
            }
            int other = (y == a) ? b : a;
            yieldUntil_[y] = frameCount_ + frS(15);
            // 倒车弧向: 让车尾扫离对方所在侧
            double bear = std::atan2(robots_[other].y - robots_[y].y,
                                     robots_[other].x - robots_[y].x);
            yieldTurn_[y] = (normalizeAnglePI(bear - robots_[y].theta) > 0) ? 1 : -1;
            ++unstickCount_;
            LOGI("STRATEGY", "互撞解锁: 车%d 倒车让位(对方车%d 距%.1fcm, 第%d次)",
                 y, other, d, unstickCount_);
        }
        for (int c = 1; c <= 5; ++c) {
            if (yieldUntil_[c] <= frameCount_ || !carDetected_[c]) continue;
            bool clear = true;
            for (int o = 1; o <= 5 && clear; ++o)
                if (o != c && carDetected_[o] &&
                    robots_[c].position().distTo(robots_[o].position()) < 16.0)
                    clear = false;
            if (clear) { yieldUntil_[c] = 0; continue; }
            outputs[c].left  = -45.0 + 10.0 * yieldTurn_[c];
            outputs[c].right = -45.0 - 10.0 * yieldTurn_[c];
        }
    }

    // ── 阶段4.485：保险·拉锯断路器(开关, 默认关=逐位原版) ──
    // 真机实锤(2026-07-19 空场): 防守窄带两车互相让行→双方微指令僵持("让死",
    // 与互撞解锁的"顶死"互为镜像), 互撞解锁弹开后策略又派回原地, 单场拉锯7次。
    // 检测独立于互撞解锁且窗口化抗噪: 两车贴近(<12cm)持续2s 且 双方50帧窗位移
    // 均<4cm(逐帧位移判据在真机视觉抖动下永不连续满足——补真B世界0触发实锤)。
    // 处置: 离球远者侧移脱离(垂直两车连线取靠场中一侧25cm), 换进位几何破循环。
    if (config_.standoffBreaker) {
        for (int c = 1; c <= 5; ++c) posHist_[c][histIdx_] = robots_[c].position();
        histIdx_ = (histIdx_ + 1) % 50;
        if (histWarm_ < 50) { ++histWarm_; }
        else {
            for (int a = 1; a <= 5; ++a) for (int b = a + 1; b <= 5; ++b) {
                if (!carDetected_[a] || !carDetected_[b]) { pairNear_[a][b] = 0; continue; }
                double d = robots_[a].position().distTo(robots_[b].position());
                if (d >= 12.0) { pairNear_[a][b] = 0; continue; }
                // 环上 histIdx_ 位=50帧前(刚被覆盖前的最旧位)
                double dispA = robots_[a].position().distTo(posHist_[a][histIdx_]);
                double dispB = robots_[b].position().distTo(posHist_[b][histIdx_]);
                if (dispA > 4.0 || dispB > 4.0) { pairNear_[a][b] = 0; continue; }
                // 2026-07-28 真机实锤(日志: 双卫9cm站桩被判死锁, 车5门将被踢到(30,114)):
                // ①"让死"前提是双方都在出力却动不了——静止站桩(指令≈0)是队形不是死锁;
                // ②持续/冷却帧常数补 frS 换算(90Hz下0.55s误判为"静止2秒"的漏网项)。
                double effA = std::fabs(outputs[a].left) + std::fabs(outputs[a].right);
                double effB = std::fabs(outputs[b].left) + std::fabs(outputs[b].right);
                if (effA < 10.0 || effB < 10.0) { pairNear_[a][b] = 0; continue; }
                if (++pairNear_[a][b] < (int)frS(50)) continue;
                pairNear_[a][b] = 0;
                if (frameCount_ < pairCool_[a][b]) continue;
                pairCool_[a][b] = frameCount_ + (int)frS(250);  // 同对10秒冷却防连发
                double da = robots_[a].position().distTo(ball_);
                double db = robots_[b].position().distTo(ball_);
                int y = (da > db) ? a : b;                    // 让位方=离球远者
                const int gkBrk = robotRoles_[4] + 1;         // 门将永不被断路器搬离门线
                if (y == gkBrk) y = (y == a) ? b : a;
                if (y == gkBrk) continue;                     // 双方都是门将号(异常)则放弃
                int other = (y == a) ? b : a;
                double dx = robots_[other].x - robots_[y].x;
                double dy = robots_[other].y - robots_[y].y;
                double n = std::hypot(dx, dy);
                if (n < 1e-6) { dx = 1.0; dy = 0.0; n = 1.0; }
                double px = -dy / n, py = dx / n;             // 两车连线的垂直方向
                Vec2 t1{robots_[y].x + 25.0 * px, robots_[y].y + 25.0 * py};
                Vec2 t2{robots_[y].x - 25.0 * px, robots_[y].y - 25.0 * py};
                auto offCenter = [](const Vec2& p) {
                    return std::fabs(p.x - 110.0) + std::fabs(p.y - 90.0);
                };
                breakerTarget_[y] = offCenter(t1) < offCenter(t2) ? t1 : t2;
                breakerUntil_[y] = frameCount_ + frS(100);    // 侧移窗≤4s(到点提前释放)
                yieldUntil_[y] = 0;                           // 覆盖可能同时在跑的倒车让位
                ++breakerCount_;
                LOGI("STRATEGY", "拉锯断路器: 车%d 侧移脱离让死(与车%d 距%.1fcm 双窗位移<4cm, 目标(%.0f,%.0f), 总第%d次)",
                     y, other, d, breakerTarget_[y].x, breakerTarget_[y].y, breakerCount_);
            }
        }
        // 侧移执行(在互撞解锁让位之后: 断路指令覆盖普通让位)
        for (int c = 1; c <= 5; ++c) {
            if (breakerUntil_[c] <= frameCount_ || !carDetected_[c]) continue;
            if (robots_[c].position().distTo(breakerTarget_[c]) < 3.0) {
                breakerUntil_[c] = 0;                         // 到点提前释放
                continue;
            }
            toPositionPD(robots_[c], breakerTarget_[c], 60.0, 30.0, outputs[c]);
        }
    }

    // ── 阶段4.49：保险·环境卡死解锁(开关, 默认关=逐位原版) ──
    // 见 applyEnvUnstick 实现注释。放在 mutualUnstick 之后: 已被后者接管让位的
    // 车这里跳过(yieldUntil_[c] > frameCount_ 检查), 两套保险不互相打架。
    // v4门开时比赛路径也用自适应版(2026-07-24 真机实锤: 车2 角落被夹, 固定侧
    // 倒车→原路撞回, 每秒重触发×13 = 场上"一直转圈"; 换边+快速重触发加时倒
    // 30帧才能破几何死角)。门关=固定奇偶侧15帧, 逐位忠实(金标)。
    if (config_.envUnstick) applyEnvUnstick(outputs, /*adaptive=*/(tun().guardBallSide > 0.5 || tun().fixStable > 0.5));

    // ── 阶段4.49：门袋直线脱出(fixStable门控, 2026-07-29 赛后实锤"防守队员进门
    //    出不来"+门将框死) ──
    // 门袋(越过门线、门宽带内)是转向死区: 任何"先转向后直奔"原语在门内壁上磨死。
    // 唯一有效动作=沿±x纯直线进/退(按车头朝向选前进或倒车, 零转向), 出场即交还。
    // 与名额帽同为位置规则触发, 非卡死乱抖(用户7-24裁决豁免范围)。两侧门袋都管。
    if (tun().fixStable > 0.5) {
        for (int c = 1; c <= 5; ++c) {
            if (!carDetected_[c]) { gpEsc_[c] = false; continue; }
            const Pose2D& rp = robots_[c];
            // 门限 1.5(2026-09-22 修, 原 4.5): 门将目标站位 x=G_OFFSET=5, 实际在 4~5
            // 晃动, 旧门限一半时间把【站位的门将】判成"卡门袋"→强制 55 直线开出、
            // 角色再拉回, 门将在门线上来回晃=门空(仿真: 被冲到我方门口 615→1127)。
            // 真进门袋的车世界坐标被视觉层钳到 x≈0(clamp[0,220]), 1.5 足以抓到。
            const bool inOurPocket = rp.x < 1.5   && rp.y > 60.0 && rp.y < 120.0;
            const bool inOppPocket = rp.x > 218.5 && rp.y > 60.0 && rp.y < 120.0;
            if (!inOurPocket && !inOppPocket) { gpEsc_[c] = false; continue; }
            if (!gpEsc_[c]) {
                gpEsc_[c] = true;
                LOGI("STRATEGY", "门袋脱出: 车%d (%.0f,%.0f) 直线%s出", c, rp.x, rp.y,
                     inOurPocket ? "东" : "西");
            }
            const double fieldDir = inOurPocket ? 1.0 : -1.0;      // 场内方向(±x)
            const double sgn = (std::cos(rp.theta) * fieldDir >= 0.0) ? 1.0 : -1.0;
            outputs[c].left  = 55.0 * sgn;                          // 纯直线, 零转向
            outputs[c].right = 55.0 * sgn;
        }
    }

    // ── 阶段4.65：定位球冻结(fixSetpiece 门控, 2026-07-27) ──
    // 规则: 哨响后只有主罚车可动, 其余车须待【球动】或【10秒】后才可动。此前引擎只有
    // 固定帧数窗口(点球35帧≈1.4s), 非主罚车在窗口内跑活跃角色=抢跑违例风险。
    // 实现: 定位球窗口首帧记球位+锁最近球的非守门车为主罚; 冻结期非主罚车(守方连门将
    // 也除外——守门可动)输出压零; 球动>5cm 或 250帧(10s)解禁。门关=逐位原版。
    if (tun().fixSetpiece > 0.5 && config_.startMode != StartMode::NormalStart) {
        const bool inSetpieceWindow = inStartWindow_;
        if (inSetpieceWindow && spKickerCar_ < 0) {
            spBallStart_ = ball_;
            spFreezeOn_ = true;
            spFreezeTimer_ = 0;
            if (config_.startState == StartState::Attack) {
                double dmin = 1e9;
                const int gkC = robotRoles_[4] + 1;
                for (int i = 1; i <= 5; ++i) {
                    if (!carDetected_[i] || i == gkC) continue;
                    double d = robots_[i].position().distTo(ball_);
                    if (d < dmin) { dmin = d; spKickerCar_ = i; }
                }
            } else {
                spKickerCar_ = robotRoles_[4] + 1;   // 守方: 只许门将动(护门), 场上车冻结
            }
        }
        if (spFreezeOn_) {
            ++spFreezeTimer_;
            const bool ballMoved = spBallStart_.x >= 0 &&
                                   ball_.distTo(spBallStart_) > 5.0;
            if (ballMoved || spFreezeTimer_ > frS(250)) {
                spFreezeOn_ = false;
                LOGI("STRATEGY", "定位球解禁: %s(第%d帧)",
                     ballMoved ? "球已动" : "满10秒", spFreezeTimer_);
            } else {
                for (int i = 1; i <= 5; ++i)
                    if (i != spKickerCar_) outputs[i] = {0.0, 0.0};
            }
        }
    } else if (spKickerCar_ >= 0 || spFreezeOn_) {
        spKickerCar_ = -1; spFreezeOn_ = false; spBallStart_ = {-1, -1};
    }

    // ── 阶段4.7：角落解围仲裁(guardBallSide 门控, 2026-07-26 真机两场+仿真钉墙实锤) ──
    // 球死在我方门墙角/靠边(x<22, 门框GATE外)时禁区名额帽/阵型把场上车钉在球外无人清=
    // 真机死球18-28秒(最近车恒~25cm)。作最后输出级(此前修在 roleBoundPush 被此下游 hold
    // 吞掉): 滞留>20帧且最近非守门车够不到(>12cm)时, 派最近非守门车去够球并朝中场(223,90)
    // 顶=解围反击; latch 到球离角(x>28)或派车丢失才松手, 免"够近就松手"抖动。球贴我方左墙
    // 推 +x 不进自家门。门关(guardBallSide<0.5)=不触发, 金标逐位不变。
    if (tun().fixCorner > 0.5) {   // 2026-07-27 改独立开关(脱离v4阵型包, 原版站位下也可用)
        const double GDN = 70.0, GUP = 110.0;
        // x<26(2026-07-26 真机第三场: 阈值22漏掉 x=22-25 角球71帧无人清, 放宽到26)
        // +全边线带(2026-07-27 真机实锤"球到边沿也卡死": 上下边线中段(y<10/y>170, x<150)
        //  死球同样无人扫——扩覆盖, 扫向(223,90)=朝中前场解围即反击, 不朝自家门无乌龙险)
        // v2 通用死球判据(2026-07-27 真机实锤(41.3,170)双双擦线漏网——几何带打地鼠
        // 打不完, 改"静止即死球"): 球位移<4cm 连续0.8s = 静止; 静止且在我方半场(x<105),
        // 或静止贴任一边线(全场), 即视为死球候选。门框正前带(x<35且y∈[66,114])除外
        // (门将/后卫地盘, 防自摆乌龙)。
        if (rescueBallRef_.x < 0 || ball_.distTo(rescueBallRef_) > 4.0) {
            rescueBallRef_ = ball_; rescueStillFrames_ = 0;
        } else if (rescueStillFrames_ < 100000) ++rescueStillFrames_;
        const bool ballStill = rescueStillFrames_ > frS(20);
        // v4(2026-07-28 用户第5次实锤"边角前锋晃动不解围"——结构性死因: 晃动的车
        // 每碰球一下位移>4cm→静止计时清零→解围永远武装不起来, 被它本该接管的
        // 晃动亲手饿死)。边带快速路径: 球在边带(距最近墙<16cm)且真实球速<25cm/s
        // 持续frS(8)≈0.09s 即武装——碰球只会短暂提速, 饿不死。区域扩到全场边带
        // (含对方半场边角), 只挖两个门前带(我门前=后卫地盘, 对门前=补射仲裁地盘)。
        const double fpsR = 25.0 * rateScale_;
        const double vBr = ballTracker_.forecast().velocity * fpsR;
        const double wallD = std::min(std::min(ball_.x, 220.0 - ball_.x),
                                      std::min(ball_.y, 180.0 - ball_.y));
        const bool inEdgeBand = wallD < 16.0 &&
            !(ball_.x < 35.0  && ball_.y > GDN - 4.0 && ball_.y < GUP + 4.0) &&
            !(ball_.x > 212.0 && ball_.y > 60.0 && ball_.y < 120.0);
        if (inEdgeBand && vBr < 25.0) { if (edgeArm_ < 100000) ++edgeArm_; }
        else edgeArm_ = 0;
        const bool edgeSlow = edgeArm_ > (int)frS(8);
        // 对手控球排除: 对手车贴球(<15cm)=活球争夺, 交给正常防守, 不派解围
        double dOppBall = 1e9;
        for (int oi = 1; oi <= 5; ++oi)
            dOppBall = std::min(dOppBall, opponents_[oi].distTo(ball_));
        bool ballDeadCorner = dOppBall > 15.0 &&
                              (edgeSlow ||                       // v4: 全场边带低速(晃不死)
                               (ballStill &&
                                (ball_.x < 105.0 ||
                                 ((ball_.y < 12.0 || ball_.y > 168.0) && ball_.x < 150.0)) &&
                                !(ball_.x < 35.0 && ball_.y > GDN - 4.0 && ball_.y < GUP + 4.0)));
        if (!ballDeadCorner) { cornerDeadFrames_ = 0; cornerRescueCar_ = -1; rescueSweep_ = false; }
        else {
            ++cornerDeadFrames_;
            const int gkCar = robotRoles_[4] + 1;
            // 派车优先前锋类角色(2026-07-27 真机实锤: 曾拽后卫离线出击=防线洞+撞车;
            // 前锋不受禁区回避钳制(引擎级直驱), 正是该进去捞球反击的人)
            auto rRoles = carRoles();
            auto isFwd = [](int r){ return r==1||r==2||r==3||r==11||r==30||r==31||r==38||r==66||r==67||r==68; };
            int nearest = -1; double dmin = 1e9;
            for (int pass = 0; pass < 2 && nearest < 0; ++pass) {
                for (int i = 1; i <= 5; ++i) {
                    if (!carDetected_[i] || i == gkCar) continue;
                    if (pass == 0 && !isFwd(rRoles[i])) continue;   // 第一轮只考虑前锋
                    double d = robots_[i].position().distTo(ball_);
                    if (d < dmin) { dmin = d; nearest = i; }
                }
            }
            // v3(2026-07-27): 去掉"最近车>12cm才派"死条件——真机实锤后卫悬停球旁
            // 8-11cm干瞪眼, 永不触发。球静止就派最近车(哪怕贴着球), 卡住的车自己变扫球手。
            if (cornerRescueCar_ < 0 && cornerDeadFrames_ > frS(10) && nearest > 0) {
                cornerRescueCar_ = nearest;                    // latch 派车
                rescueLatchBall_ = ball_;                      // 锚点(位移>35cm=解围成功)
                LOGI("STRATEGY", "死球解围: 车%d→球(%.0f,%.0f) 最近距%.0fcm 静止%d帧",
                     nearest, ball_.x, ball_.y, dmin, rescueStillFrames_);
            }
            if (cornerRescueCar_ > 0 &&
                (ball_.distTo(rescueLatchBall_) > 35.0 || !carDetected_[cornerRescueCar_])) {
                LOGI("STRATEGY", "死球解围完成: 球移%.0fcm", ball_.distTo(rescueLatchBall_));
                cornerRescueCar_ = -1;                         // 球被扫走35cm/车丢=松手
                rescueSweep_ = false;
            }
            if (cornerRescueCar_ > 0) {
                // 角落让位: 诊断帧实锤两后卫的角落贴堵站位正压在死球上, 推球手在
                // 自家人夹缝里被弹成圆弧。解围期间, 其余贴球(<26cm)非门将车退到
                // 球的场内侧避位点(顺推球线法向), 让出推球走廊。
                {
                    const int gkC2 = robotRoles_[4] + 1;
                    for (int oc = 1; oc <= 5; ++oc) {
                        if (oc == cornerRescueCar_ || oc == gkC2 || !carDetected_[oc]) continue;
                        if (robots_[oc].position().distTo(ball_) > 26.0) continue;
                        double cx = 110.0 - ball_.x, cy = 90.0 - ball_.y;   // 球→场心方向
                        double cn = std::hypot(cx, cy); if (cn < 1e-6) { cx = 1; cy = 0; cn = 1; }
                        Vec2 yield{ball_.x + cx / cn * 30.0, ball_.y + cy / cn * 30.0};
                        yield.x = std::clamp(yield.x, 8.0, 212.0);
                        yield.y = std::clamp(yield.y, 8.0, 172.0);
                        toPositionN(robots_[oc], yield, 80, outputs[oc]);
                    }
                }
                const int c = cornerRescueCar_;
                // v4 通用推球几何: 推球线=球→(223,90)。接近点=球后10cm沿推球线
                // (旧版硬编x轴, 横墙球的接近点贴在墙上=磨蹭)。到位判据用沿线投影。
                const Vec2 swp{223.0, 90.0};
                double ux = swp.x - ball_.x, uy = swp.y - ball_.y;
                double un = std::hypot(ux, uy); if (un < 1e-6) { ux = 1; uy = 0; un = 1; }
                ux /= un; uy /= un;
                Vec2 apprPt{ball_.x - ux * 10.0, ball_.y - uy * 10.0};
                apprPt.x = std::clamp(apprPt.x, 5.0, 215.0);
                apprPt.y = std::clamp(apprPt.y, 5.0, 175.0);
                const double proj = (robots_[c].x - ball_.x) * ux + (robots_[c].y - ball_.y) * uy;
                const double latS = -(robots_[c].x - ball_.x) * uy + (robots_[c].y - ball_.y) * ux;
                const double lat  = std::fabs(latS);
                // v5(2026-07-28 "根本没碰到球还左右晃"实锤): v4的proj<-2下界是边界翻转
                // 陷阱——车冲到投影-2时条件失效, 目标瞬间翻回球后接近点=就地掉头, 循环
                // =永远差3cm碰不到球。改: 上线(横偏<13)即冲, 冲到**穿过球**(proj>+4)
                // 才算完(自然退出=球被扫走→35cm释放); 球前方时接近点加横向偏置绕行。
                if (lat < 13.0 && proj < 4.0) rescueSweep_ = true;   // 单向latch: 上线即定扫
                if (rescueSweep_) {
                    toPositionN(robots_[c], swp, 100, outputs[c]);    // 扫到底(释放才重置, 零回翻)
                } else {
                    Vec2 ap = apprPt;
                    if (proj > -2.0) {                                // 在球前/侧前: 偏置绕行不怼球
                        const double side = (latS >= 0) ? 1.0 : -1.0;
                        ap.x += -uy * side * 14.0; ap.y += ux * side * 14.0;
                        ap.x = std::clamp(ap.x, 5.0, 215.0);
                        ap.y = std::clamp(ap.y, 5.0, 175.0);
                    }
                    toPositionN(robots_[c], ap, 100, outputs[c]);     // 进推球线后位
                }
            }
        }
    }

    // ── 阶段4.8：临门果断补射仲裁(guardBallSide 门控, 2026-07-26 真机第三场实锤) ──
    // 攻修让球落对方门口大增(18%→55% in [70,110]), 但临门 csApproach 的 measured approach
    // 到门口后不够果断(图f00339: R33在球后218.6,99.9 却轮速L49/R41 绕着调整不满速直捅)→
    // 球停门口不越线, 321秒仅1球=用户"不够锐利"。作最后输出级: 球在对方门口贴门线
    // (x>216, |y-90|<22)且最近已检测车在球后(x<ball.x)够近(<20cm)时, 让它 toPositionN 直扑
    // 门后点(238,球y)=满速沿+x直顶把球怼过门线(toPositionN 自动把车导到球y行再直冲, 不需
    // 预对齐)。门关(guardBallSide<0.5)=不触发, 金标逐位不变。
    {
        bool ballAtMouthWall = (ball_.x > 216.0 && std::fabs(ball_.y - 90.0) < 22.0);
        if (!ballAtMouthWall) finishDwell_ = 0; else ++finishDwell_;
        // 只在球"真卡门线"(dwell>15帧≈0.75s)时才补射: 正常快射球秒过门线不触发(不加aggression/
        // 不暴露防守), 只救"到门口却停住不越线"的真病(2026-07-26 自博弈: 无dwell补射失球14→20净-10;
        // 加dwell后仅真卡时触发, 防守平衡不受损, 契合用户"进球同时利于回撤")。
        if (tun().fixFinish > 0.5 && ballAtMouthWall && finishDwell_ > frS(15)) {   // 独立开关(2026-07-27)
            auto frRoles = carRoles();
            // 只让进攻角色(射手2/11/30/31/68 + 助后卫33 + 协冲66/67)补射; 防守车留守回撤
            auto isAtk = [](int r){ return r==2||r==11||r==30||r==31||r==68||r==33||r==66||r==67; };
            int nf = -1; double dmf = 1e9;
            for (int i = 1; i <= 5; ++i) {
                if (!carDetected_[i] || !isAtk(frRoles[i])) continue;
                double d = robots_[i].position().distTo(ball_);
                if (d < dmf) { dmf = d; nf = i; }
            }
            if (nf > 0 && dmf < 20.0 && robots_[nf].x < ball_.x + 2.0)
                toPositionN(robots_[nf], Vec2{238.0, ball_.y}, 120, outputs[nf]);   // 满速直顶过门线
        }
    }

    // ── 阶段5：定位球处理 ──
    // ★2026-07-14 忠实化★ 点球/任意球/门球/争球改走"开球窗口+定位球阵型"路径
    // (阶段2.5 + selectFormation 102-109 + 角色 41/43/44/47/48 等), 与旧版
    // taskDecompose 同构: 窗口内单一开球手执行罐头动作(规则: 只有罚球车可动),
    // 其余车按阵型站位, 超时自动转常规。此前这里对全部 5 车(含门将)每帧毯式覆盖
    // executePenaltyOrFreeKick——群殴罚球违反规则且永不解除, 已拆除。
    // PenaltyOnly(纯点球表演项)无旧版参照, 保留直冲覆盖。
    if (config_.startMode == StartMode::PenaltyOnly) {
        for (int i = 1; i <= 5; ++i)
            executePenaltyOnly(robots_[i], ball_,
                               config_.fieldHalf, outputs[i]);
    }

    // ── 阶段6：安全检查 ──
    // 未识别到的车不下发指令（否则会拿 (0,0) 幻影位置算出的垃圾指令乱动）。
    // 保险·丢失滑行(config.lostCarCoast, 2026-07-17): 短时闪断(≤12帧=0.5s)按
    // 最后已知位姿(robots_ 本就保持)继续执行——真机阈值边缘的识别抖动不再
    // 造成"抽搐/趴窝"; 超时仍零指令(长丢=真不知道车在哪, 幻影指令更危险)。
    for (int i = 1; i <= 5; ++i) {
        if (carDetected_[i]) { missFrames_[i] = 0; continue; }
        ++missFrames_[i];
        if (!config_.lostCarCoast || missFrames_[i] > frS(12)) outputs[i] = {0, 0};
    }
    // ★移植纠错(2026-07-13)★ 此前这里有一个把左右轮速统一钳到 ±gVMAX(60) 的全局限幅。
    // 但旧版(陈旭东)MiroSot 决策末端【无】此全局钳位：各运动函数自带内部上限
    // (vemax=110/140、New_EndProcess maxspeed=198),末端射门可达 132/198。frame_diff
    // 旧参照直接读 rbV(见 oldref_frame.cpp wheel()),实测 role2 末端 132。该 ±60 全局钳
    // 把所有高速射门/接近打死成 60,与旧版整链严重不符,故删除以逐帧对齐旧版。

    // 如果启用了发射器，确保停止时有零速度命令
    if (frameCount_ % 100 == 0) {
        // 每 4 秒（100 帧）检查一次异常
        for (int i = 1; i <= 5; ++i) {
            if (std::abs(outputs[i].left)  > gVMAX * 1.5 ||
                std::abs(outputs[i].right) > gVMAX * 1.5) {
                outputs[i] = {0, 0};  // 异常值清零
            }
        }
    }

    // ── 调试日志（每 15 帧）：诊断"开始比赛没反应" ──
    // config.debugGameLog 门禁: 无条件追加曾在联赛夜灌满磁盘(91GB, 2026-07-17)
    static int gdbg = 0;
    if (config_.debugGameLog && (gdbg++ % 15) == 0) {
        FILE* f = std::fopen("game_debug.log", "a");
        if (f) {
            // 每辆车分到的角色：robotRoles_[slot]+1 号车 → currentRoles_[slot]
            int roleOfCar[6] = {0,0,0,0,0,0};
            for (int slot = 0; slot < 5; ++slot) {
                int carNo = robotRoles_[slot] + 1;
                if (carNo >= 1 && carNo <= 5) roleOfCar[carNo] = currentRoles_[slot];
            }
            std::fprintf(f, "==== frame %d  zone=%d form=%d  numOur=%d  ball(%.1f,%.1f) vis=%d ====\n",
                         frameCount_, currentZone_, currentForm_, vision.numOurRobots,
                         ball_.x, ball_.y, vision.ballVisible ? 1 : 0);
            // 额外汇入统一大日志（GUI 下也可见此关键节拍）；ball_ 为世界系(与车 pos 同系)
            LOGI("STRATEGY", "zone=%d form=%d numOur=%d ball(%.1f,%.1f) vis=%d",
                 currentZone_, currentForm_, vision.numOurRobots,
                 ball_.x, ball_.y, vision.ballVisible ? 1 : 0);
            // 动作意图提示：从轮速反推该车这一帧大致在做什么（供人/AI 读日志判决策）
            auto motionHint = [](double L, double R) -> const char* {
                if (std::fabs(L) < 3.0 && std::fabs(R) < 3.0) return "停";
                if (std::fabs(L - R) <= 8.0) return (L + R) > 0 ? "前进" : "后退";
                return "转向";
            };
            for (int i = 1; i <= 5; ++i) {
                // roleTargets_[i-1] = car i 的【阵型站位点】(固定站位朝球拉20%)，
                // ★注意★ 这不是进攻手真正的射门/追球目标——那是在 executeRole 各 case
                // 内部算的、不外露。此处记站位仅供参考阵型，判进攻请看动作提示+轮速。
                const Vec2& sta = roleTargets_[i - 1];
                const char* hint = motionHint(outputs[i].left, outputs[i].right);
                std::fprintf(f, "car%d role=%d pos(%.1f,%.1f) th=%.0f 站位(%.1f,%.1f) %s -> L=%.1f R=%.1f\n",
                             i, roleOfCar[i], robots_[i].x, robots_[i].y,
                             robots_[i].theta * 57.2958, sta.x, sta.y, hint,
                             outputs[i].left, outputs[i].right);
                LOGD("STRATEGY", "car%d role=%d pos(%.1f,%.1f) th=%.0f 站位(%.1f,%.1f) %s L=%.1f R=%.1f",
                     i, roleOfCar[i], robots_[i].x, robots_[i].y,
                     robots_[i].theta * 57.2958, sta.x, sta.y, hint,
                     outputs[i].left, outputs[i].right);
            }
            std::fclose(f);
        }
    }

    // step分段汇总(每200步): 定位真机step耗时在哪一段(预处理/决策/执行/保险尾)
    {
        const auto sp5 = SClk::now();
        auto ms = [](SClk::time_point a, SClk::time_point b) {
            return std::chrono::duration<double, std::milli>(b - a).count(); };
        static double aPre = 0, aGap = 0, aDec = 0, aAct = 0, aTail = 0;
        static int aN = 0;
        aPre += ms(sp0, sp1); aGap += ms(sp1, sp2); aDec += ms(sp2, sp3);
        aAct += ms(sp3, sp4); aTail += ms(sp4, sp5);
        if (++aN >= 200) {
            LOGI("STEPPERF", "step分段均值: 预处理%.2f 窗口%.2f 决策%.2f 执行%.2f 保险尾%.2f ms",
                 aPre/aN, aGap/aN, aDec/aN, aAct/aN, aTail/aN);
            aPre = aGap = aDec = aAct = aTail = 0; aN = 0;
        }
    }
}

} // namespace fira::strategy
