/// @file match_sim.cpp
/// @brief 5v5 虚拟对打仿真+批量数据采集 —— 新版 StrategyEngine vs 旧版陈旭东决策链。
///
/// 【模式】
///   单场回放:  match_sim.exe                     (1 场 180s, 写 replay_data.js)
///   批量采集:  match_sim.exe batch [场数=10]     (新左/新右各 N 场, 换边消侧偏,
///              每场初始条件按种子抖动; 写 stats.csv + 汇总对比报表)
///
/// 【两队接线】双方引擎都天然"防守 x=0": 哪队在右半场, 就把世界旋转 180°
///   (x'=220-x, y'=180-y, θ'=θ+π)喂给它——180° 旋转保手性, 输出轮速直接可用。
///
/// 【物理】差速轮运动学(40ms) + 车-球接触推挤 + 摩擦/墙反弹 + 车-车分离,
///   球门口 y∈[65,115] 越 x 线判进球。
///
/// 【每场指标】进球/乌龙 | 控球率(最后触球方时间份额) | 领地率(球在对方半场时间)
///   | 射门口进入次数 | 后场滞留(球在本方 1/3 区连续时长: 均值/峰值/占比=解围能力)
///   | 开球首触(帧数+归属) | 卡死/死锁/角色抖动事件 | 坏轮速。
#include "core/Types.hpp"
#include "core/Log.hpp"
#include "strategy/StrategyEngine.hpp"
#include "strategy/StrategyContext.hpp"   // 自博弈: 可交换上下文(selfplay 模式用)
#include "strategy/Tunables.hpp"
#include "oldref_frame.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>   // strtod(replay 轨迹解析)
#include <deque>
#include <map>
#include <string>
#include <vector>

using namespace fira;
using namespace fira::strategy;

// ───────────────────────── 物理常量 ─────────────────────────
static constexpr double DT        = 0.04;
static constexpr double WHEELBASE = 7.5;
static constexpr double CAR_HALF  = 3.75;
static constexpr double BALL_R    = 2.14;
static constexpr double CONTACT   = CAR_HALF + BALL_R;
static constexpr double FRICTION  = 0.985;
// 我方策略节拍(2026-09-22): FIRA_NEWHZ=90 等 → 每 40ms 帧细分 gSub 个物理子步, 我方引擎
// 每子步决策一次(真机 strategyHz=90 的对照), 旧队仍每 40ms 决策一次(子步间保持轮速)。
// 默认 gSub=1: 逐位同旧(金标不动)。
static int    gSub  = 1;
static int    gOldEvery = 0;     // FIRA_OLDHZ: 旧队每隔几个子步决策一次(0=仅子步0, 即 25Hz)
static bool   gNewHold = false;   // FIRA_NEWHOLD=1: 物理照细分, 但我方也只在子步0决策(=25Hz), 隔离"物理细分"本身的影响
static double gDTs  = DT;        // 子步时长
static double gFric = FRICTION;  // 子步摩擦 = FRICTION^(1/gSub)
static constexpr double WALL_E    = 0.60;
static constexpr double KICK_GAIN = 1.15;
// ─── 球门几何 ───
// 规程原文(FIRA小型组5v5 规则1.c): 球门宽 40cm → y∈[70,110]。
// 历史仿真误用 50cm(65/115); 修正挂在裁判开关上: 裁判关(FIRA_NOREF, 金标回归
// 专用)时保留旧值以逐位复现 -77.1900 等历史锚点, 裁判开=规则世界。
static double GOAL_Y0 = 70.0, GOAL_Y1 = 110.0;   // main 里按 gRefereeOn 回填
static bool gRefereeOn = true;                   // 用户令: 仿真永远按规则判罚
// 真机物理补真(2026-07-17 夜, 25fps修复后残差): FIRA_LATENCY=指令延迟帧数
// (真机链 曝光+处理33ms+电台+电机 ≈2帧@40ms), FIRA_DEADBAND=轮速静摩擦死区
// (指令绝对值低于此值轮子不转)。默认0=关闭, 金标/历史战果逐位不受影响。
// 施加对象: runMatch=仅新链(受训方从严, 老链保持理想), selfplay=双侧对称。
static int    gLatency  = 0;
static double gDeadband = 0.0;
// 补真v2(2026-07-19): FIRA_JITTER=视觉位置抖动幅度(cm, 逐轴均匀±a)。真机实锤:
// 僵持期静止车单帧位移中位数0.37cm、32%帧≥0.6cm——数学精确坐标下"让死"类
// 僵持无法复现(微指令蠕动自解/卡死计数器永不重置两头都失真)。
// 默认0=关(金标逐位); NOREF 强制0。抖动流确定性: 每场按种子重播种。
static double gJitter = 0.0;
// 补真v3·钉墙(2026-07-26, 真机第二场诊断): 真机球贴门墙时墙提供法向反力=球无法穿墙,
// 车顶向墙只剩切向(y)分量, 偏门柱(y∉门口)的球被钉住无法凭"朝前顶"进/清——这正是
// 真机"贴对方墙打不进"和"贴我方墙不解围"的物理根, 而理想仿真(任何前顶都给球净法向
// 冲量+撞墙弹回)看不见。gWallPin=true 时: 门墙(x≈0/220)且球偏门口(y∉[GOAL_Y0,GOAL_Y1])
// 时, 顶向墙的法向速度被清零、只留切向(可沿墙蹭向门口), 位置钳在墙内不穿墙。门口内
// 的球不钉(可被顶过门线进球)=正确临门仍成立。默认关(保联赛/金标历史可比), 仅空场
// /scenario 工装开。
static bool   gWallPin  = false;

static constexpr double WHEEL_CAP = 140.0;

struct Car  { double x, y, th; double L = 0, R = 0; };
struct Ball { double x = 110, y = 90, vx = 0, vy = 0; };

// 确定性 LCG(每场一个种子, 抖动初始条件; 不用 rand 保证可复现)
struct Rng {
    unsigned s;
    explicit Rng(unsigned seed) : s(seed * 2654435761u + 12345u) {}
    double uni(double a, double b) {          // [a,b)
        s = s * 1664525u + 1013904223u;
        return a + (b - a) * ((s >> 8) & 0xFFFFFF) / 16777216.0;
    }
};

// ── 对手信息丢失注入(2026-07-16 用户令: 丢了对手信息也要能正确决策并取胜) ──
// FIRA_DROPOUT=<百分比> 启用: 按种子确定性生成"失明窗"(0.5~2s 成段, 模拟真机
// 跟丢而非白噪)。窗内喂引擎的 numOpponents=0 → 走部署同款盲路径(OppTracker
// 滑行衰减 + obsConf 契约)。可复现: 同种子同窗。
static int gDropoutPct = -1;   // -1=auto(规则世界按种子轮换0/15/30%), env 固定值优先
struct DropSched {
    Rng rng; bool blind = false; int until = 0; int pct = 0;
    // pct: env 固定值 > auto(按种子轮换 0/15/30%——冠军必须全盲谱适应) > NOREF 恒0
    DropSched(unsigned seed, int seedKey) : rng(seed) {
        pct = (gDropoutPct >= 0) ? gDropoutPct
            : (gRefereeOn ? (seedKey % 3) * 15 : 0);
    }
    int step(int f) {   // 返回可见对手数: 5=全见; 盲窗内 0/1/2 随机(用户境界:
                        // "知道一两辆车也不能弃策"——部分信息必须照常发挥)
        if (pct <= 0) return 5;
        if (f >= until) {
            if (blind) {                        // 失明窗结束 → 可见段
                blind = false;
                until = f + 25 + (int)rng.uni(0, 100);
            } else {                            // 按占比概率开新失明窗
                double meanBlind = 38.0, meanSee = meanBlind * (100.0 - pct) / std::max(1, pct);
                if (rng.uni(0, meanSee + meanBlind) < meanBlind) {
                    blind = true;
                    until = f + 13 + (int)rng.uni(0, 50);   // 0.5~2.5s 窗
                } else {
                    until = f + 13;
                }
            }
        }
        return blind ? (int)rng.uni(0, 2.999) : 5;
    }
};

// 视觉抖动流(补真v2): gJitter>0 时 makeVision 逐观测量抽取; =0 时零抽取,
// 不推进任何随机流——金标/历史战果逐位安全。每场在 runMatch/selfplay 重播种。
static Rng gJitRng(1u);

// ───────────────────────── 世界 ─────────────────────────
// A 队恒在左(防 x=0), B 队恒在右。哪个引擎控哪队由 newOnLeft 决定。
static Car  gA[5], gB[5];
static Ball gBall;
static int  gLastTouch = 0;   // 1=A 2=B
static double gOldWheelScale = 1.0;   // 联赛风格: 旧队轮速缩放
static long gArchCount[8] = {0};      // 诊断: 感知原型逐帧占比(adaptive 评估用)
static double gFeatSum[8] = {0};      // 诊断: 对手特征累加(cX/cY/spreadY/aggr/inHalf/avgSpd/peakSpd/lineX)
static long   gFeatN = 0;             // 有效对手可见帧计数(校准分类阈值用)

static void placeKickoff(bool aKicks, Rng& rng, double jitter) {
    const double P[5][3] = {{95,90,0},{60,70,0},{60,110,0},{35,90,0},{8,90,0}};
    for (int i = 0; i < 5; ++i) {
        double jx = rng.uni(-jitter, jitter), jy = rng.uni(-jitter, jitter);
        double jx2 = rng.uni(-jitter, jitter), jy2 = rng.uni(-jitter, jitter);
        gA[i] = {P[i][0] + jx, P[i][1] + jy, P[i][2], 0, 0};
        gB[i] = {220.0 - P[i][0] + jx2, 180.0 - P[i][1] + jy2,
                 normalizeAnglePI(P[i][2] + PI), 0, 0};
    }
    if (aKicks) gA[0].x = 104; else gB[0].x = 116;
    gBall = Ball{};
    gBall.x += rng.uni(-1.5, 1.5); gBall.y += rng.uni(-1.5, 1.5);
    gLastTouch = 0;
}

// 定位球演示摆位(按规则大意): 新队(左)执行定位球进攻, 旧队(右)防守。
// 点球: 球在罚球点/罚球车在球后/其余车在中线另一侧/守方门将贴门线轴平行门线;
// 门球: 我方门区发球; 任意球: 犯规点; 争球: 争球点双方等距。
static void placeSetpiece(int mode, Rng& rng) {
    auto set = [&](Car* t, int i, double x, double y, double th) {
        t[i] = {x + rng.uni(-1.0, 1.0), y + rng.uni(-1.0, 1.0), th, 0, 0};
    };
    gBall = Ball{}; gLastTouch = 0;
    switch (mode) {
    case 1:  // 点球
        gBall.x = 182.5; gBall.y = 90;
        set(gA,0, 170,90, 0);                                    // 罚球手(球后)
        set(gA,1, 95,60, 0);  set(gA,2, 95,120, 0); set(gA,3, 60,90, 0);
        set(gA,4, 8,90, PI/2);
        set(gB,0, 100,40, PI); set(gB,1, 100,140, PI);
        set(gB,2, 80,70, PI);  set(gB,3, 80,110, PI);
        set(gB,4, 214,90, PI/2);                                 // 守门贴门线
        break;
    case 2:  // 门球(我方门区发球)
        gBall.x = 15; gBall.y = 100;
        set(gA,0, 6,100, 0);                                     // 发球车
        set(gA,1, 45,60, 0);  set(gA,2, 45,120, 0); set(gA,3, 80,90, 0);
        set(gA,4, 8,80, PI/2);
        set(gB,0, 62,60, PI); set(gB,1, 62,120, PI);
        set(gB,2, 95,90, PI); set(gB,3, 130,90, PI); set(gB,4, 214,90, PI/2);
        break;
    case 3:  // 任意球(犯规点)
        gBall.x = 140; gBall.y = 60;
        set(gA,0, 128,60, 0);
        set(gA,1, 90,60, 0);  set(gA,2, 90,120, 0); set(gA,3, 55,90, 0);
        set(gA,4, 8,90, PI/2);
        set(gB,0, 165,55, PI); set(gB,1, 165,75, PI);
        set(gB,2, 190,90, PI); set(gB,3, 150,120, PI); set(gB,4, 214,90, PI/2);
        break;
    case 4:  // 争球(争球点, 双方等距)
        gBall.x = 160; gBall.y = 45;
        set(gA,0, 135,45, 0);
        set(gA,1, 90,60, 0);  set(gA,2, 90,120, 0); set(gA,3, 55,90, 0);
        set(gA,4, 8,90, PI/2);
        set(gB,0, 185,45, PI); set(gB,1, 150,90, PI);
        set(gB,2, 190,120, PI); set(gB,3, 170,140, PI); set(gB,4, 214,90, PI/2);
        break;
    }
}

// ───────────────────────── 决策接线 ─────────────────────────
// side=0: 该引擎队在左(直喂); side=1: 在右(旋转 180° 喂)。
static VisionResult makeVision(const Car* our, const Car* opp, int side,
                               int visOpp = 5) {
    VisionResult v;
    v.numOurRobots = 5;
    // 失明窗: 只喂前 visOpp 个对手(0=全盲, 1/2=部分可见——感知层 n<2 自动走
    // 保守路径+conf 衰减, 策略不许弃权)
    v.numOpponents = std::min(5, std::max(0, visOpp));
    for (int i = 0; i < 5; ++i) {
        // 补真v2: 视觉位置抖动(gJitter=0 时零抽取, 逐位不动)
        double jx = 0, jy = 0, ojx = 0, ojy = 0;
        if (gJitter > 0) {
            jx  = gJitRng.uni(-gJitter, gJitter); jy  = gJitRng.uni(-gJitter, gJitter);
            ojx = gJitRng.uni(-gJitter, gJitter); ojy = gJitRng.uni(-gJitter, gJitter);
        }
        double x  = (side ? 220.0 - our[i].x : our[i].x) + jx;
        double y  = (side ? 180.0 - our[i].y : our[i].y) + jy;
        double th = side ? normalizeAnglePI(our[i].th + PI) : our[i].th;
        v.robotIDs[i]  = i;
        v.ourRobots[i] = Pose2D{x, field::walltop - y, -th};
        v.ourRobotsPixel[i] = Vec2{x * 8, y * 6};
        double ox = (side ? 220.0 - opp[i].x : opp[i].x) + ojx;
        double oy = (side ? 180.0 - opp[i].y : opp[i].y) + ojy;
        v.opponents[i] = Vec2{ox, field::walltop - oy};
    }
    double bjx = 0, bjy = 0;
    if (gJitter > 0) { bjx = gJitRng.uni(-gJitter, gJitter); bjy = gJitRng.uni(-gJitter, gJitter); }
    double bx = (side ? 220.0 - gBall.x : gBall.x) + bjx;
    double by = (side ? 180.0 - gBall.y : gBall.y) + bjy;
    v.ball = Vec2{bx, field::walltop - by};
    v.ballPixel = Vec2{bx * 8, by * 6};
    v.ballVisible = true;
    return v;
}
static void stepOld(Car* our, const Car* opp, int side) {
    double o[5][3], p[5][2], b[2];
    for (int i = 0; i < 5; ++i) {
        o[i][0] = side ? 220.0 - our[i].x : our[i].x;
        o[i][1] = side ? 180.0 - our[i].y : our[i].y;
        o[i][2] = side ? normalizeAnglePI(our[i].th + PI) : our[i].th;
        p[i][0] = side ? 220.0 - opp[i].x : opp[i].x;
        p[i][1] = side ? 180.0 - opp[i].y : opp[i].y;
    }
    b[0] = side ? 220.0 - gBall.x : gBall.x;
    b[1] = side ? 180.0 - gBall.y : gBall.y;
    oldframe::runFrame(o, p, b);
    for (int i = 0; i < 5; ++i) {
        oldframe::WheelOut w = oldframe::wheel(i + 1);
        our[i].L = w.left * gOldWheelScale;
        our[i].R = w.right * gOldWheelScale;
    }
}

// ───────────────────────── 陪练联赛(League) ─────────────────────────
// 治"迭代最优被爆冷": 冠军须同时打赢多种风格的陪练(maximin), 而非只赢上一版。
// 风格 = 旧引擎的轮速缩放(必然生效) + decisiondata 热改(协防线 [33][0]/门将速
// [12][2..3], 旧代码每帧读)。
struct LeagueStyle { const char* name; double scale; double line33, gk2, gk3; };
static double gOrig33_0 = 20, gOrig12_2 = 75, gOrig12_3 = 75;   // main 里从 .dat 实测回填
// 高压队 extra pokes 的原值(main 回填): [32][0]=后卫线孪生条目(莽攻只推了[33][0]
// 半条线, 感知"高压"占比恒0%的根因), [11][0]=直冲锚点x, [66/67][0]=协攻贴球距
// (方向反: 越小越贴), [15/16][0]=大禁区护球中场线x。2026-07-15 侦察定位。
static double gOrig32_0 = 20, gOrig11_0 = 130, gOrig66_0 = 35, gOrig67_0 = 35,
              gOrig15_0 = 38, gOrig16_0 = 38;
// 上翼队 y 锚原值(main 回填): [11][1]=直冲锚 y, [15/16][1]=大禁区护球 y,
// [7/8][1]=小禁区跟球 y。旧队坐标系 y 低=我方视角 y 高(180° 旋转)。
static double gOrig11_1 = 90, gOrig15_1 = 90, gOrig16_1 = 90,
              gOrig7_1 = 90, gOrig8_1 = 90;
static const LeagueStyle kLeague[] = {
    {"原版",   1.00, -1, -1, -1},          // -1 = 用原值
    {"弱速队", 0.85, -1, -1, -1},          // 败者/低电压队(爆冷源!)
    {"强速队", 1.12, -1, -1, -1},
    // 龟缩协防线 14→16.5(2026-07-16 锚点再平衡): 14 在门区(≤15)内=结构性违规,
    // 规则世界里每局送 7.7 个点球(PKF153/20局实测), "最硬防守"沦为送分器;
    // 16.5=门区外最深合法位, 龟缩性格保留。动态犯规锚点(弱速PKF40等)不修——
    // 真实的不完美对手, 冠军惩罚它们是正当能力。
    {"龟缩队", 0.95, 16.5, 88, 88},
    {"莽攻队", 1.08, 32, 58, 58},          // 防线前压+门将减速
    {"高压队", 1.05, 125, 70, 70},         // 全场紧逼: 双后卫线压入对方半场(+extra)
    {"上翼队", 1.00, -1, -1, -1},          // 侧翼偏置: 进攻链 y 锚压向单侧(+extra)
    // 木桩队(2026-07-16 用户境界定义"全盲也能赢/空场必须进球"): 对手全程零轮速
    // 站桩。配合 100% 盲 = "不依赖对手信息也必须把球打进"的速攻考题。
    {"木桩队", 0.00, -1, -1, -1},
};
// 联赛/数据集仍用前 5 风格(历史可比性); 高压(5)/上翼(6)为陪练专用,
// 仅 eval-one/evolve-vs/style-dep 可选 —— 档位验证后再考虑入籍联赛。
static constexpr int kLeagueN = 5;
static constexpr int kLeagueNAll = 8;
static void applyLeagueStyle(int k) {
    const LeagueStyle& s = kLeague[k];
    gOldWheelScale = s.scale;
    oldframe::pokeDecisionData(33, 0, s.line33 > 0 ? s.line33 : gOrig33_0);
    oldframe::pokeDecisionData(12, 2, s.gk2   > 0 ? s.gk2   : gOrig12_2);
    oldframe::pokeDecisionData(12, 3, s.gk3   > 0 ? s.gk3   : gOrig12_3);
    // 各风格额外 pokes。恒写(其他风格=原值)保证幂等——league/dataset 循环里连续
    // 切风格, 漏恢复会把残留带进下一风格。
    bool press = (k == 5);
    oldframe::pokeDecisionData(32, 0, press ? 125.0 : gOrig32_0);
    oldframe::pokeDecisionData(11, 0, press ? 160.0 : gOrig11_0);
    oldframe::pokeDecisionData(66, 0, press ? 18.0  : gOrig66_0);
    oldframe::pokeDecisionData(67, 0, press ? 18.0  : gOrig67_0);
    oldframe::pokeDecisionData(15, 0, press ? 90.0  : gOrig15_0);
    oldframe::pokeDecisionData(16, 0, press ? 90.0  : gOrig16_0);
    // 上翼队: 进攻/护球 y 锚压到旧队系低侧(其 y=25 = 我方视角 y=155 → 感知"上翼");
    // 后卫线(32/33)不动——侧翼是"进攻走单边", 不是压迫。
    // (v1 用 40: 上翼占比仅 12%——后卫留中路把重心拽回 105, 判据线 115 够不着)
    bool wing = (k == 6);
    oldframe::pokeDecisionData(11, 1, wing ? 25.0 : gOrig11_1);
    oldframe::pokeDecisionData(15, 1, wing ? 25.0 : gOrig15_1);
    oldframe::pokeDecisionData(16, 1, wing ? 25.0 : gOrig16_1);
    oldframe::pokeDecisionData(7, 1,  wing ? 25.0 : gOrig7_1);
    oldframe::pokeDecisionData(8, 1,  wing ? 25.0 : gOrig8_1);
}

// ───────── 规则裁判(2026-07-15, 规程原文: FIRA小型组5v5, 用户提供.doc) ─────────
// 用户令: 仿真永远按规则判罚——违规后果通过"真判罚"(中断+按规则摆定位球盘面)
// 进入进化的环境地形, 而非人工惩罚项(约束经环境注入, 进化自然学会合规)。
// 可机判条款(标准动作按用户指示剔除; 裁量条款从严近似):
//   PK 点球(规11.1/11.5): 己方门区>1台防守 或 禁区(含门区)>3台防守;
//   GK 门球(规12.2):     对方门区>1台进攻 或 对方禁区>3台进攻;
//   GK 门球(规11.2):     球滞留门区超10秒(门将未能踢出);
//   FB 争球(规13.2):     门区外僵局10秒, 就近争球点。
// 判定近似: "机器人多于50%在区内"→车中心在区内; 拥挤须持续1秒(25帧)才判
// (瞬时穿越不罚, 对应裁判"未影响比赛可不判"的裁量, 规8有利原则)。
// 几何(规1.d/e): 门区15×50(x≤15,|y-90|≤25), 禁区35×80(x≤35,|y-90|≤40),
// "禁区包含门区"; 弧带(沿门线25/垂直5)并入矩形从严近似。
struct RefVerdict { int type; bool aBenefits; Vec2 spot; };   // type: 0无 1PK 2GK 3FB
struct RefState {
    int pkA = 0, pkB = 0;       // 防守拥挤持续帧(下标=被罚方)
    int gkA = 0, gkB = 0;       // 进攻拥挤持续帧(下标=受益方=防守方)
    int holdA = 0, holdB = 0;   // 球滞留门区计时
    int stall = 0;              // 门区外僵局计时
};
static bool inGoalArea(double x, double y, bool leftGoal) {
    double dx = leftGoal ? x : 220.0 - x;
    return dx <= 15.0 && std::fabs(y - 90.0) <= 25.0;
}
static bool inPenaltyArea(double x, double y, bool leftGoal) {
    double dx = leftGoal ? x : 220.0 - x;
    return dx <= 35.0 && std::fabs(y - 90.0) <= 40.0;
}
static RefVerdict refereeCheck(RefState& rs) {
    if (!gRefereeOn) return {0, true, {}};
    int gaA = 0, paA = 0, gaB = 0, paB = 0;                   // 防守侧计数
    int atkGaA = 0, atkPaA = 0, atkGaB = 0, atkPaB = 0;       // 进攻侧计数
    for (int i = 0; i < 5; ++i) {
        if (inGoalArea(gA[i].x, gA[i].y, true))     ++gaA;    // A车守A门(左)
        if (inPenaltyArea(gA[i].x, gA[i].y, true))  ++paA;
        if (inGoalArea(gB[i].x, gB[i].y, false))    ++gaB;    // B车守B门(右)
        if (inPenaltyArea(gB[i].x, gB[i].y, false)) ++paB;
        if (inGoalArea(gB[i].x, gB[i].y, true))     ++atkGaA; // B车攻入A门区
        if (inPenaltyArea(gB[i].x, gB[i].y, true))  ++atkPaA;
        if (inGoalArea(gA[i].x, gA[i].y, false))    ++atkGaB;
        if (inPenaltyArea(gA[i].x, gA[i].y, false)) ++atkPaB;
    }
    const int GRACE = 25;                                     // 拥挤持续1s才判
    rs.pkA = (gaA > 1 || paA > 3) ? rs.pkA + 1 : 0;
    rs.pkB = (gaB > 1 || paB > 3) ? rs.pkB + 1 : 0;
    if (rs.pkA >= GRACE) {
        if (std::getenv("FIRA_REFLOG")) {                     // 违例诊断(默认关)
            std::printf("[REF] PK对A: 门区%d 禁区%d | A:", gaA, paA);
            for (int i = 0; i < 5; ++i) std::printf(" (%.0f,%.0f)", gA[i].x, gA[i].y);
            std::printf(" 球(%.0f,%.0f)\n", gBall.x, gBall.y);
        }
        rs = RefState{}; return {1, false, {}};
    }   // B 向 A 罚点球
    if (rs.pkB >= GRACE) { rs = RefState{}; return {1, true,  {}}; }
    rs.gkA = (atkGaA > 1 || atkPaA > 3) ? rs.gkA + 1 : 0;
    rs.gkB = (atkGaB > 1 || atkPaB > 3) ? rs.gkB + 1 : 0;
    if (rs.gkA >= GRACE) { rs = RefState{}; return {2, true,  {}}; }   // A 发门球
    if (rs.gkB >= GRACE) { rs = RefState{}; return {2, false, {}}; }
    rs.holdA = inGoalArea(gBall.x, gBall.y, true)  ? rs.holdA + 1 : 0;
    rs.holdB = inGoalArea(gBall.x, gBall.y, false) ? rs.holdB + 1 : 0;
    if (rs.holdA >= 250) { rs = RefState{}; return {2, true,  {}}; }
    if (rs.holdB >= 250) { rs = RefState{}; return {2, false, {}}; }
    bool inGa = inGoalArea(gBall.x, gBall.y, true) || inGoalArea(gBall.x, gBall.y, false);
    rs.stall = (!inGa && std::hypot(gBall.vx, gBall.vy) < 1.0) ? rs.stall + 1 : 0;
    if (rs.stall >= 250) {
        rs = RefState{};
        // 四争球点(规13/附录1图一): x=55/165, y=30/150——双重实证:
        // ①规程附录1图示"30cm"(距底墙); ②老版争球归位表(SetPieces FreeBall,
        // 争球手站(30,30)等处面朝距球25cm)反推球位=(55,30)/(165,150)等。
        // (此前按象限中心推定 y=45/135, 差15cm, 2026-07-15 深夜校准)
        Vec2 fb{gBall.x < 110 ? 55.0 : 165.0, gBall.y < 90 ? 30.0 : 150.0};
        return {3, true, fb};
    }
    return {0, true, {}};
}
// 判罚执行: 按规则摆盘(方向参数化——受益方任一侧皆可; 调用方随后须 reset 双方引擎)。
// 摆位为规则文字的忠实近似: 点球=攻1车在球后/守门贴门线轴平行门线/其余中线另侧;
// 门球=受益方门区发球其余出区; 争球=双方各1车沿纵向距球25cm, 其余该1/4场外。
static void refPlace(const RefVerdict& v, Rng& rng) {
    Car* atk = v.aBenefits ? gA : gB;
    Car* def = v.aBenefits ? gB : gA;
    bool aAtt = v.aBenefits;
    auto X  = [&](double x)  { return aAtt ? x : 220.0 - x; };
    auto Y  = [&](double y)  { return aAtt ? y : 180.0 - y; };
    auto TH = [&](double th) { return aAtt ? th : normalizeAnglePI(th + PI); };
    auto set = [&](Car* t, int i, double x, double y, double th) {
        t[i] = {X(x) + rng.uni(-1.0, 1.0), Y(y) + rng.uni(-1.0, 1.0), TH(th), 0, 0};
    };
    gBall = Ball{}; gLastTouch = 0;
    switch (v.type) {
    case 1:   // 点球(规11附录5): 罚球点37.5cm, 坐标系=受益方攻右
        gBall.x = X(182.5); gBall.y = Y(90);
        set(atk,0, 170,90, 0);
        set(atk,1, 95,60, 0);  set(atk,2, 95,120, 0);
        set(atk,3, 60,90, 0);  set(atk,4, 8,90, PI/2);
        set(def,0, 100,40, PI); set(def,1, 100,140, PI);
        set(def,2, 80,70, PI);  set(def,3, 80,110, PI);
        set(def,4, 214,90, PI/2);                        // 守门贴门线, 轴平行门线
        break;
    case 2:   // 门球(规12附录6): 受益方(防守方)在己方门区发球, 对方出门区
        gBall.x = X(10); gBall.y = Y(100);
        set(atk,0, 6,100, 0);                            // 发球车(受益方门将位)
        set(atk,1, 45,60, 0);  set(atk,2, 45,120, 0);
        set(atk,3, 80,90, 0);  set(atk,4, 20,80, PI/2);
        set(def,0, 130,60, PI); set(def,1, 130,120, PI);
        set(def,2, 160,90, PI); set(def,3, 100,90, PI);  set(def,4, 214,90, PI/2);
        break;
    case 3: { // 争球(规13附录7): 球置争球点, 双方各1车沿纵向(x)距球25cm
        gBall.x = v.spot.x; gBall.y = v.spot.y;
        gA[0] = {v.spot.x - 25, v.spot.y, 0, 0, 0};
        gB[0] = {v.spot.x + 25, v.spot.y, PI, 0, 0};
        const double Q[3][2] = {{60, 70}, {60, 110}, {35, 90}};   // 其余车回own half
        for (int i = 1; i <= 3; ++i) {
            gA[i] = {Q[i-1][0] + rng.uni(-1, 1), Q[i-1][1] + rng.uni(-1, 1), 0, 0, 0};
            gB[i] = {220 - Q[i-1][0] + rng.uni(-1, 1), 180 - Q[i-1][1] + rng.uni(-1, 1), PI, 0, 0};
        }
        gA[4] = {8, 90, PI/2, 0, 0}; gB[4] = {212, 90, PI/2, 0, 0};
        break; }
    }
}

// ───────────────────────── 物理 ─────────────────────────
static void integrateCar(Car& c) {
    double L = std::max(-WHEEL_CAP, std::min(WHEEL_CAP, c.L));
    double R = std::max(-WHEEL_CAP, std::min(WHEEL_CAP, c.R));
    double v = (L + R) * 0.5, w = (R - L) / WHEELBASE;
    c.th = normalizeAnglePI(c.th + w * gDTs);
    c.x = std::max(2.0, std::min(218.0, c.x + v * std::cos(c.th) * gDTs));
    c.y = std::max(2.0, std::min(178.0, c.y + v * std::sin(c.th) * gDTs));
}
static void separateCars(Car& a, Car& b) {
    double dx = b.x - a.x, dy = b.y - a.y, d = std::sqrt(dx*dx + dy*dy);
    if (d < 1e-6) { b.x += 0.1; return; }
    if (d < 2 * CAR_HALF) {
        double push = (2 * CAR_HALF - d) * 0.5; dx /= d; dy /= d;
        a.x -= dx * push; a.y -= dy * push; b.x += dx * push; b.y += dy * push;
    }
}
static void ballVsCar(const Car& c, int team) {
    double dx = gBall.x - c.x, dy = gBall.y - c.y, d = std::sqrt(dx*dx + dy*dy);
    if (d >= CONTACT || d < 1e-6) return;
    double nx = dx / d, ny = dy / d;
    double L = std::max(-WHEEL_CAP, std::min(WHEEL_CAP, c.L));
    double R = std::max(-WHEEL_CAP, std::min(WHEEL_CAP, c.R));
    double v = (L + R) * 0.5, w = (R - L) / WHEELBASE;
    double cvx = v * std::cos(c.th) - w * dy, cvy = v * std::sin(c.th) + w * dx;
    double vn = cvx * nx + cvy * ny;
    gBall.x = c.x + nx * CONTACT; gBall.y = c.y + ny * CONTACT;
    if (vn > 0) {
        gBall.vx = nx * vn * KICK_GAIN + cvx * 0.15;
        gBall.vy = ny * vn * KICK_GAIN + cvy * 0.15;
        gLastTouch = team;
    }
    // ★钉墙补真: 球贴门墙且偏门口→墙挡法向(顶向墙的vx清零)、只留切向可沿墙蹭, 位置钳墙内
    // 不穿墙。门口内(y∈[GOAL_Y0,GOAL_Y1])不钉=正确临门(顶过门线)仍成立。见 gWallPin 注。
    if (gWallPin) {
        bool inMouth = (gBall.y > GOAL_Y0 && gBall.y < GOAL_Y1);
        if (!inMouth) {
            if (gBall.x > 220.0 - BALL_R - 3.0) {          // 对方门墙
                gBall.x = std::min(gBall.x, 220.0 - BALL_R);
                if (gBall.vx > 0) gBall.vx = 0;
                gBall.vy *= 0.6;
            }
            if (gBall.x < BALL_R + 3.0) {                   // 我方门墙
                gBall.x = std::max(gBall.x, BALL_R);
                if (gBall.vx < 0) gBall.vx = 0;
                gBall.vy *= 0.6;
            }
        }
    }
}
static int integrateBall() {   // 0 无 / 1 A队进球(出右门) / 2 B队进球(出左门)
    gBall.x += gBall.vx * gDTs; gBall.y += gBall.vy * gDTs;
    gBall.vx *= gFric; gBall.vy *= gFric;
    bool m = (gBall.y > GOAL_Y0 && gBall.y < GOAL_Y1);
    if (gBall.x < BALL_R)       { if (m) return 2; gBall.x = BALL_R;       gBall.vx = -gBall.vx * WALL_E; }
    if (gBall.x > 220 - BALL_R) { if (m) return 1; gBall.x = 220 - BALL_R; gBall.vx = -gBall.vx * WALL_E; }
    if (gBall.y < BALL_R)       { gBall.y = BALL_R;       gBall.vy = -gBall.vy * WALL_E; }
    if (gBall.y > 180 - BALL_R) { gBall.y = 180 - BALL_R; gBall.vy = -gBall.vy * WALL_E; }
    return 0;
}

static void logConcede(const struct MatchStats& s, int frame);   // 前置声明(失球情境库)
static void snapWorld();                                          // 前置声明(50帧盘面环形历史)
static void resetSnapHist();

// ───────────────────────── 每场统计 ─────────────────────────
struct MatchStats {
    int  seed = 0, newSide = 0;              // newSide: 0=新队在左 1=在右
    int  goalsNew = 0, goalsOld = 0, ownGoalsNew = 0, ownGoalsOld = 0;
    long possNew = 0, possOld = 0;           // 控球帧(按最后触球)
    long terrNew = 0;                        // 球在对方半场的帧数(新队视角)
    int  mouthNew = 0, mouthOld = 0;         // 攻入对方门口带次数
    long ownThirdNew = 0, ownThirdOld = 0;   // 球滞留本方 1/3 区帧数
    int  maxOwnSpanNew = 0, maxOwnSpanOld = 0;   // 最长连续滞留(解围延迟)
    int  koWonNew = 0, koWonOld = 0;         // 开球争抢首触
    int  stuckNew = 0, thrashNew = 0, deadlock = 0, badWheel = 0;
    int  frames = 0;
    // 裁判判罚计数(新队/A 视角): For=判给我方, Ag=判给对方
    int  pkFor = 0, pkAg = 0, gkFor = 0, gkAg = 0, fbCnt = 0;
};

// ── 卡死/边线晃动诊断(FIRA_JAMLOG=1 开, 2026-09-21 用户实锤"禁区边卡死/来回晃"
//    "角色矛盾卡死") ── 只读不写, 关闭时零开销零行为影响(金标不动)。
//   JAM: 我方两车心距<14cm、25 帧内各自位移<2cm、且两车都在被指令行驶(|L|+|R|>40)
//        → 记一次(同对 50 帧内不重复)。只看位移会把并肩静止站位误计
//   EDGE: 单车 50 帧内穿越己方禁区边界(x=35.5 或 y=49.5/130.5, 限 x<45) ≥4 次
long gJamN = 0, gEdgeN = 0;
long gRoleChg = 0, gFlipBack = 0, gRoleFrames = 0;   // 角色切换/12帧内翻回(抖动特征)
std::map<std::string, long> gFlipPairs;               // 翻回的角色对
long gBoxHistN[6] = {}, gBoxHistO[6] = {};
long gOwnGoalsNewSum = 0;
double gFb32x = 0, gFb33x = 0, gFbSep = 0;
long gFb32n = 0, gFb33n = 0, gFbSepN = 0, gFbFrames = 0, gFb32behind = 0, gFb33behind = 0;
double gFbSpeed = 0; long gFbSpeedN = 0, gFbMoving = 0;
std::map<std::string, int> gJamRoles;
static void jamDiag(int f, const Car* cars, int newSide, const std::array<int, 6>& roles,
                    const StrategyEngine& eng, const std::array<WheelVelocity, 12>& cmd) {
    static const bool on = std::getenv("FIRA_JAMLOG") != nullptr;
    if (!on) return;
    static std::array<std::array<double, 2>, 5> hist[25];
    static int lastJam[5][5];
    static std::array<int, 5> lastIn{}, cross{}; static std::array<int, 5> crossWin{};
    if (f == 0) { for (auto& a : lastJam) for (int& v : a) v = -1000; cross = {}; crossWin = {}; }
    auto cx = [&](int i) { return newSide == 0 ? cars[i].x : 220.0 - cars[i].x; };
    auto cy = [&](int i) { return cars[i].y; };
    {   // 角色切换与翻回: A→B→A 且两次切换相隔<12帧 = 抖动
        static int curR[5], prvR[5], chgF[5];
        if (f == 0) for (int i = 0; i < 5; ++i) { curR[i] = roles[i + 1]; prvR[i] = -1; chgF[i] = -1000; }
        else for (int i = 0; i < 5; ++i) {
            if (roles[i + 1] == curR[i]) continue;
            if (std::getenv("FIRA_NOKO") && (eng.currentFormation() >= 100 || curR[i] >= 39 && curR[i] <= 46 || roles[i + 1] >= 39 && roles[i + 1] <= 46)) {
                prvR[i] = curR[i]; curR[i] = roles[i + 1]; chgF[i] = f; continue;   // 排除开球/定位球窗口
            }
            ++gRoleChg;
            if (roles[i + 1] == prvR[i] && f - chgF[i] < 12) {
                ++gFlipBack;
                int a = curR[i], b = roles[i + 1]; if (a > b) std::swap(a, b);
                ++gFlipPairs[std::to_string(a) + "↔" + std::to_string(b)];
                static int shown = 0;
                if (std::getenv("FIRA_FLIPTRACE") && a == 2 && b == 39 && shown++ < 6)
                    std::printf("FLIP f%d 车%d %d→%d→%d(间隔%d帧) 阵型%d 球(%.0f,%.0f)\n", f, i + 1, prvR[i], curR[i],
                                roles[i + 1], f - chgF[i], eng.currentFormation(), gBall.x, gBall.y);
            }
            prvR[i] = curR[i]; curR[i] = roles[i + 1]; chgF[i] = f;
        }
        ++gRoleFrames;
    }
    auto& h = hist[f % 25];
    const auto old = hist[(f + 1) % 25];
    for (int i = 0; i < 5; ++i) h[i] = {cx(i), cy(i)};
    if (f >= 25)
        for (int i = 0; i < 5; ++i)
            for (int j = i + 1; j < 5; ++j) {
                if (std::hypot(cx(i) - cx(j), cy(i) - cy(j)) > 14.0) continue;
                if (std::hypot(cx(i) - old[i][0], cy(i) - old[i][1]) > 2.0) continue;
                if (std::hypot(cx(j) - old[j][0], cy(j) - old[j][1]) > 2.0) continue;
                if (std::fabs(cmd[i + 1].left) + std::fabs(cmd[i + 1].right) < 40) continue;
                if (std::fabs(cmd[j + 1].left) + std::fabs(cmd[j + 1].right) < 40) continue;
                if (f - lastJam[i][j] < 50) { lastJam[i][j] = f; continue; }
                lastJam[i][j] = f; ++gJamN;
                int a = roles[i + 1], b = roles[j + 1]; if (a > b) std::swap(a, b);
                bool inBox = cx(i) < 40 || cx(j) < 40;
                ++gJamRoles[std::to_string(a) + "+" + std::to_string(b) + (inBox ? "@区边" : "")];
            }
    for (int i = 0; i < 5; ++i) {
        const double x = cx(i), y = cy(i);
        int in = (x < 35.5 && y > 49.5 && y < 130.5) ? 1 : 0;
        if (x < 45 && f > 0 && in != lastIn[i]) ++cross[i];
        lastIn[i] = in;
        if (++crossWin[i] >= 50) { if (cross[i] >= 4) ++gEdgeN; cross[i] = 0; crossWin[i] = 0; }
    }
    {   // 后卫站位诊断: 球在我方门前(x 35-60, |y-90|<40)时, 角色32/33 的位置
        const double bx = newSide == 0 ? gBall.x : 220.0 - gBall.x, by = gBall.y;
        if (bx >= 35 && bx < 60 && std::fabs(by - 90) < 40) {
            int i32 = -1, i33 = -1;
            for (int c = 1; c <= 5; ++c) { if (roles[c] == 32) i32 = c - 1; if (roles[c] == 33) i33 = c - 1; }
            ++gFbFrames;
            if (i32 >= 0) { gFb32x += cx(i32); ++gFb32n; gFb32behind += (cx(i32) < bx) ? 1 : 0; }
            if (i33 >= 0) { gFb33x += cx(i33); ++gFb33n; gFb33behind += (cx(i33) < bx) ? 1 : 0; }
            if (i32 >= 0 && i33 >= 0) { gFbSep += std::hypot(cx(i32) - cx(i33), cy(i32) - cy(i33)); ++gFbSepN; }
            if (f >= 1) {   // 上一帧位置 = hist[(f-1)%25](本帧已写入 h)
                const auto& pv = hist[(f + 24) % 25];
                for (int ii : {i32, i33}) {
                    if (ii < 0) continue;
                    const double v = std::hypot(cx(ii) - pv[ii][0], cy(ii) - pv[ii][1]);
                    gFbSpeed += v; ++gFbSpeedN; if (v > 0.8) ++gFbMoving;
                }
            }
        }
    }
}

static MatchStats runMatch(StrategyEngine& engine, int seed, int newSide,
                           int frames, bool writeReplay,
                           int spMode = -1, GameConfig* liveCfg = nullptr) {
    // spMode>=0: 定位球演示——首次摆位用 placeSetpiece(spMode), 进球后转普通开球
    // (双方引擎同步重配 NormalStart, 谁进球对方开)。需传 liveCfg 以便重配新引擎。
    MatchStats st; st.seed = seed; st.newSide = newSide; st.frames = frames;
    Rng rng(static_cast<unsigned>(seed));
    gJitRng = Rng(static_cast<unsigned>(seed) * 2246822519u + 3u);   // 抖动流每场重播种
    const int NEW_TEAM = newSide == 0 ? 1 : 2;   // A=1 B=2

    FILE* js = nullptr;
    if (writeReplay) {
        js = std::fopen("tests/match_sim/replay_data.js", "w");
        if (js) std::fprintf(js, "const MATCH_FRAMES=[\n");
    }
    std::vector<std::string> evjs;

    Car* newCars = newSide == 0 ? gA : gB;
    Car* oldCars = newSide == 0 ? gB : gA;

    bool firstPlace = true;
    auto restart = [&](bool aKicks) {
        if (spMode >= 0 && firstPlace) {
            placeSetpiece(spMode, rng);          // 定位球演示开局
        } else {
            if (spMode >= 0 && liveCfg) {
                // 定位球打完出球权后, 后续重开=普通开球(双方同步重配)
                liveCfg->startMode  = StartMode::NormalStart;
                liveCfg->startState = aKicks ? StartState::Attack : StartState::Defense;
                engine.initialize(*liveCfg);
                oldframe::setStartConfig(0, aKicks ? 1 : 0);
            }
            placeKickoff(aKicks, rng, 3.0);
        }
        firstPlace = false;
        resetSnapHist();
        engine.reset(); oldframe::reset();
        // 2026-07-14: 不再冻结暖机 50 帧。两侧开球窗(新=阵型100/101, 旧=IsStart)
        // 都在实况帧里跑——与真场一致, 开球争抢首次真实进入仿真。
        // (此前暖机把新侧的窗烧掉而旧侧实况跑窗, 两侧不对等 → 战报虚高)
    };
    restart(true);
    bool koOpen = true;                        // 开球首触未定
    int scoreA = 0, scoreB = 0;
    RefState refSt;                            // 规则裁判状态(判罚/进球/重开时清零)
    DropSched drop(static_cast<unsigned>(seed) * 7919u + 17u, seed);   // 失明窗(确定性)
    // 规则6执法状态: 开球方须先把球踢回本方半场, 违规重开, 二次违规换开球权。
    // 对方先触球则义务解除(开球被抢=义务对象消失)。
    bool koPendA = true; int koViol = 0;       // koPendA 语义: 当前开球方=A?
    bool koPend = true;

    std::array<int, 6> lastRole{}; int roleChg = 0, roleWin = 0;
    double stX = 0, stY = 0; int stF = 0, stCar = -1;
    int slow = 0, ownSpanN = 0, ownSpanO = 0;

    std::array<WheelVelocity, 12> outN{};
    std::deque<std::array<WheelVelocity, 12>> latQ;   // 指令延迟队列(FIRA_LATENCY)
    for (int f = 0; f < frames; ++f) {
        // 中场(规5/规6, 2026-07-16 用户指令: 比赛=上下半场共10分钟):
        // 半场换开球权(上半场A开→下半场B开)。场地不换(仿真坐标系对称, 换场无物理
        // 意义)。NOREF 不启用(保金标轨迹逐位)。
        if (gRefereeOn && f == frames / 2 && f > 0) {
            restart(false);
            koOpen = true;
            koPend = true; koPendA = false; koViol = 0;
            evjs.push_back("[" + std::to_string(f) + ",\"halftime\",\"中场休息:下半场易边开球\"]");
        }
        const int visN = drop.step(f);
        int goal = 0;
        for (int sub = 0; sub < gSub && !goal; ++sub) {
        if (sub == 0 || !gNewHold) engine.step(makeVision(newCars, oldCars, newSide, visN), outN);
            if (sub == 0) ++gArchCount[(int)engine.opponentEstimate().archetype];
            { const auto& fe = engine.opponentEstimate();          // 对手特征累加(校准阈值)
              if (fe.obsConf > 0.3) {
                gFeatSum[0]+=fe.centroidX; gFeatSum[1]+=fe.centroidY; gFeatSum[2]+=fe.spreadY;
                gFeatSum[3]+=fe.aggression; gFeatSum[4]+=fe.inOurHalf; gFeatSum[5]+=fe.avgSpeed;
                gFeatSum[6]+=fe.peakSpeed; gFeatSum[7]+=fe.lineX; ++gFeatN;
              } }
            std::array<WheelVelocity, 12> outApply = outN;
            if (gLatency > 0) {   // 指令延迟: 本帧算的轮速 k 帧后才到电机
                latQ.push_back(outN);
                if ((int)latQ.size() > gLatency) { outApply = latQ.front(); latQ.pop_front(); }
                else outApply = {};   // 队列未满=上电初期无指令, 与真机一致
            }
            if (gDeadband > 0)    // 静摩擦死区: 低于阈值轮子不转
                for (auto& w : outApply) {
                    if (std::fabs(w.left)  < gDeadband) w.left  = 0;
                    if (std::fabs(w.right) < gDeadband) w.right = 0;
                }
            for (int i = 0; i < 5; ++i) { newCars[i].L = outApply[i+1].left; newCars[i].R = outApply[i+1].right; }
            if (gOldEvery > 0 ? (sub % gOldEvery == 0) : (sub == 0))
            stepOld(oldCars, newCars, newSide == 0 ? 1 : 0);   // 旧队默认 25Hz
            if (std::getenv("FIRA_KODIAG") && f < 14 && sub == 0) {   // 开球前几帧: 两队角色与轮速
                auto rr = engine.carRoles();
                std::printf("KO f%2d 球(%.1f,%.1f) |新:", f, gBall.x, gBall.y);
                for (int i = 0; i < 5; ++i)
                    std::printf(" c%d r%d(%.0f,%.0f)[%.0f,%.0f]", i + 1, rr[i + 1], newCars[i].x, newCars[i].y, newCars[i].L, newCars[i].R);
                std::printf(" |旧:");
                for (int i = 0; i < 5; ++i)
                    std::printf(" c%d r%d(%.0f,%.0f)[%.0f,%.0f]", i + 1, oldframe::roleOfCar(i + 1), oldCars[i].x, oldCars[i].y, oldCars[i].L, oldCars[i].R);
                std::printf("\n");
            }

            for (int i = 0; i < 5; ++i)
                for (double w : {gA[i].L, gA[i].R, gB[i].L, gB[i].R})
                    if (!std::isfinite(w) || std::fabs(w) > 500) ++st.badWheel;

            for (int i = 0; i < 5; ++i) { integrateCar(gA[i]); integrateCar(gB[i]); }
            for (int i = 0; i < 5; ++i)
                for (int j = 0; j < 5; ++j) {
                    if (j > i) { separateCars(gA[i], gA[j]); separateCars(gB[i], gB[j]); }
                    separateCars(gA[i], gB[j]);
                }
            for (int i = 0; i < 5; ++i) { ballVsCar(gA[i], 1); ballVsCar(gB[i], 2); }
        goal = integrateBall();
        }
        snapWorld();                        // 失球情境库: 环形存最近 50 帧盘面

        // ── 规则裁判: 检测→真判罚(摆盘+双方引擎复位), 违规后果进入环境地形 ──
        if (!goal && gRefereeOn) {
            RefVerdict rv = refereeCheck(refSt);
            if (rv.type) {
                bool newBen = (rv.aBenefits == (newSide == 0));
                if      (rv.type == 1) (newBen ? st.pkFor : st.pkAg)++;
                else if (rv.type == 2) (newBen ? st.gkFor : st.gkAg)++;
                else                   st.fbCnt++;
                refPlace(rv, rng);
                resetSnapHist();
                refSt = RefState{};
                engine.reset(); oldframe::reset();
                koOpen = false;             // 判罚重开不计开球争抢
                koPend = false;             // 定位球重开非开球, 规则6义务不适用
            }
        }

        // ── 指标 ──
        if (gLastTouch) {
            bool isNew = (gLastTouch == NEW_TEAM);
            (isNew ? st.possNew : st.possOld)++;
            if (koOpen) { koOpen = false; (isNew ? st.koWonNew : st.koWonOld)++; }
        }
        double bxNew = newSide == 0 ? gBall.x : 220.0 - gBall.x;   // 新队视角球 x
        if (bxNew > 110) st.terrNew++;
        if (bxNew < 73.3) { st.ownThirdNew++; if (++ownSpanN > st.maxOwnSpanNew) st.maxOwnSpanNew = ownSpanN; }
        else ownSpanN = 0;
        if (bxNew > 146.7){ st.ownThirdOld++; if (++ownSpanO > st.maxOwnSpanOld) st.maxOwnSpanOld = ownSpanO; }
        else ownSpanO = 0;
        {   // 门口带进入(进攻威胁): 球进入对方 x<10/x>210 且 y 在口内, 上升沿计数
            static thread_local bool inMouth = false;
            bool now = (bxNew > 210 && gBall.y > GOAL_Y0 && gBall.y < GOAL_Y1);
            if (now && !inMouth) st.mouthNew++;
            bool nowO = (bxNew < 10 && gBall.y > GOAL_Y0 && gBall.y < GOAL_Y1);
            static thread_local bool inMouthO = false;
            if (nowO && !inMouthO) st.mouthOld++;
            inMouth = now; inMouthO = nowO;
        }
        auto roles = engine.carRoles();
        jamDiag(f, newCars, newSide, roles, engine, outN);   // FIRA_JAMLOG 诊断(默认关, 零行为影响)
        if (std::getenv("FIRA_JAMLOG")) {   // 两队己方禁区人数分布(诊断原版为何不堆区)
            auto cnt = [&](const Car* cs, bool left) { int n = 0; for (int i = 0; i < 5; ++i) {
                double dx = left ? cs[i].x : 220.0 - cs[i].x; if (dx <= 35 && std::fabs(cs[i].y - 90) <= 40) ++n; } return n; };
            ++gBoxHistN[std::min(5, cnt(newCars, newSide == 0))];
            ++gBoxHistO[std::min(5, cnt(oldCars, newSide != 0))];
        }
        for (int c = 1; c <= 5; ++c)
            if (roles[c] != lastRole[c]) { ++roleChg; lastRole[c] = roles[c]; }
        if (++roleWin >= 50) {
            if (roleChg > 8) { st.thrashNew++;
                evjs.push_back("[" + std::to_string(f) + ",\"role_thrash\",\"新队50帧换角色" + std::to_string(roleChg) + "次\"]"); }
            roleChg = 0; roleWin = 0;
        }
        {
            int ni = 0; double nd = 1e9;
            for (int i = 0; i < 4; ++i) {
                double d = std::hypot(newCars[i].x - gBall.x, newCars[i].y - gBall.y);
                if (d < nd) { nd = d; ni = i; }
            }
            if (nd < 50) {
                if (ni == stCar && std::hypot(newCars[ni].x - stX, newCars[ni].y - stY) < 1.5) {
                    if (++stF == 75) { st.stuckNew++;
                        evjs.push_back("[" + std::to_string(f) + ",\"stuck\",\"新队" + std::to_string(ni+1) + "号贴球3秒不动\"]"); }
                } else { stCar = ni; stX = newCars[ni].x; stY = newCars[ni].y; stF = 0; }
            } else { stCar = -1; stF = 0; }
        }
        if (std::hypot(gBall.vx, gBall.vy) < 1.0) {
            if (++slow == 300) { st.deadlock++;
                evjs.push_back("[" + std::to_string(f) + ",\"deadlock\",\"球12秒未动\"]"); }
        } else slow = 0;

        if (js && (f & 1) == 0) {
            std::fprintf(js, "[%d,%.1f,%.1f", f, gBall.x, gBall.y);
            const Car* L = gA; const Car* R = gB;
            for (int i = 0; i < 5; ++i)
                std::fprintf(js, ",%.1f,%.1f,%.2f,%d", L[i].x, L[i].y, L[i].th,
                             newSide == 0 ? roles[i+1] : oldframe::roleOfCar(i+1));
            for (int i = 0; i < 5; ++i)
                std::fprintf(js, ",%.1f,%.1f,%.2f,%d", R[i].x, R[i].y, R[i].th,
                             newSide == 0 ? oldframe::roleOfCar(i+1) : roles[i+1]);
            // 帧尾追加世界模型状态[43]=感知原型 [44]=反击预警(HUD 实时显示"在想什么")
            std::fprintf(js, ",%d,%d],\n", (int)engine.opponentEstimate().archetype,
                         engine.counterThreat() ? 1 : 0);
        }

        if (goal) {
            bool newScored = (goal == NEW_TEAM);
            bool own = (goal == 1 && gLastTouch == 2) || (goal == 2 && gLastTouch == 1);
            if (newScored) { st.goalsNew++; if (own) st.ownGoalsOld++; }
            else           { st.goalsOld++; if (own) st.ownGoalsNew++; logConcede(st, f); }
            if (goal == 1) ++scoreA; else ++scoreB;
            evjs.push_back("[" + std::to_string(f) + ",\"goal_" +
                (goal == 1 ? "L" : "R") + "\",\"" +
                (newScored ? "新队进球" : "旧队进球") + (own ? "(乌龙)" : "") + " " +
                std::to_string(scoreA) + ":" + std::to_string(scoreB) + "\"]");
            restart(goal == 2);
            koOpen = true;
            koPend = true; koPendA = (goal == 2); koViol = 0;   // 新开球, 规则6武装
        }

        // ── 规则6执法: 开球方须先将球踢回本方半场(裁判在场时) ──
        // 违规(开球方触球后球先进对方半场)→重开; 二次违规→换开球权(规6原文)。
        // 对方先触球=开球被抢, 义务解除。判界带3cm滞回防中线抖动误判。
        if (gRefereeOn && koPend && !goal) {
            int kicker = koPendA ? 1 : 2;
            if (gLastTouch == 3 - kicker) {
                koPend = false;                                  // 被抢, 义务解除
            } else if (gLastTouch == kicker) {
                bool backOwn  = koPendA ? (gBall.x < 107.0) : (gBall.x > 113.0);
                bool intoOpp  = koPendA ? (gBall.x > 113.0) : (gBall.x < 107.0);
                if (backOwn) { koPend = false; koViol = 0; }     // 合规: 已踢回本方
                else if (intoOpp) {                              // 违规: 先进对方半场
                    ++koViol;
                    bool nextA = (koViol >= 2) ? !koPendA : koPendA;
                    if (koViol >= 2) koViol = 0;
                    evjs.push_back("[" + std::to_string(f) + ",\"ko_violation\",\"开球未回半场→" +
                        (nextA == koPendA ? "重开" : "换开球权") + "\"]");
                    restart(nextA);
                    koOpen = true;
                    koPend = true; koPendA = nextA;
                }
            }
        }
    }

    if (js) {
        std::fprintf(js, "];\nconst MATCH_EVENTS=[\n");
        for (auto& e : evjs) std::fprintf(js, "%s,\n", e.c_str());
        std::fprintf(js, "];\nconst MATCH_SCORE=[%d,%d];\n", scoreA, scoreB);
        std::fprintf(js, "const MATCH_ADAPTIVE=%d;\nconst MATCH_NEWSIDE=%d;\n",
                     engine.adaptiveEnabled() ? 1 : 0, newSide);
        std::fclose(js);
    }
    return st;
}

// ───────────────────────── 进化自博弈(AlphaGo 思路的规则策略版) ─────────────────────────
// 基因 = 运动控制参数向量(setMotionParams 全局, 只影响新队; 旧队=固定陪练锚点)。
// 评估 = 对旧版打 K 场(换边+多种子), 复合适应度; (μ+λ) 进化: 精英保留+高斯变异。
// 【sim2real 警示】适应度是"仿真物理下"的棋力; 上真车前只取排名靠前且改动温和的
// 候选, 并在真场复验。演化过程附带把失球场景追加进 cases.jsonl(情境库, 供回归)。
struct Genome {
    // 基因 v2(可调参数层 Tunables, 每项都被策略每帧真实消费):
    // [endVXishu, windupFrames, shootLoops, approachGain, fullbackSpeed, goalieSpeed, goalieMoveSpeed]
    double g[7];
    static Genome faithful() {   // 忠实基线 = Tunables 默认
        return {{1.1, 48, 5, 1.2, 80, 75, 75}};
    }
    void apply() const {
        Tunables t;
        t.endVXishu       = g[0];
        t.windupFrames    = std::max(1, (int)std::lround(g[1]));
        t.shootLoops      = std::max(1, (int)std::lround(g[2]));
        t.approachGain    = g[3];
        t.fullbackSpeed   = g[4];
        t.goalieSpeed     = g[5];
        t.goalieMoveSpeed = g[6];
        setTunables(t);
    }
    Genome mutated(Rng& rng, double sigma) const {
        static const double LO[7] = {0.80, 10, 1, 0.90, 50, 50, 50};
        static const double HI[7] = {1.60, 80, 8, 1.60, 110, 110, 110};
        Genome c = *this;
        for (int i = 0; i < 7; ++i) {
            double span = HI[i] - LO[i];
            c.g[i] += rng.uni(-1, 1) * sigma * span * 0.15;
            c.g[i] = std::max(LO[i], std::min(HI[i], c.g[i]));
        }
        return c;
    }
};

// 复合适应度: 赢球为纲, 威胁/解围/纪律为目
static double fitnessOldComposite(const MatchStats& s);   // 留档(下方), 不再使用
static double fitness(const MatchStats& s) {
    // ★净胜球唯一制(2026-07-16 用户令: "进球比别人多才是一切的目的")★
    // 旧综合分(威胁0.5/领地0.08/卡顿0.3加权)实锤会说谎: r5 三池门全过却直接
    // 对决输忠实 5:10——辅助项淹没了胜负本身。现在 10 分=1 净胜球;
    // 微量破同分项(门口带差×0.001)只影响同净胜球候选的排序, 永远扭不动胜负。
    return 10.0 * (s.goalsNew - s.goalsOld) + 0.001 * (s.mouthNew - s.mouthOld);
}
static double fitnessOldComposite(const MatchStats& s) {
    double ownThirdPct = 100.0 * s.ownThirdNew / std::max(1, s.frames);
    return 10.0 * (s.goalsNew - s.goalsOld)
         - 6.0 * s.ownGoalsNew
         + 0.5 * (s.mouthNew - s.mouthOld)
         - 0.08 * ownThirdPct
         - 0.05 * s.thrashNew
         - 0.3 * s.stuckNew;
}

// 失球情境库: 存【失球前 2 秒】盘面(50 帧环形历史最旧帧)——存进球瞬间没有抢救
// 意义(球已压门线; 首版车轮战 95%+ 复败即此教训, 那批题已作废重采)。
struct WorldSnap { Car A[5], B[5]; double bx, by; };
static WorldSnap gHist[50];
static int gHistIdx = 0, gHistWarm = 0;
static void snapWorld() {
    WorldSnap& w = gHist[gHistIdx];
    for (int i = 0; i < 5; ++i) { w.A[i] = gA[i]; w.B[i] = gB[i]; }
    w.bx = gBall.x; w.by = gBall.y;
    gHistIdx = (gHistIdx + 1) % 50;
    if (gHistWarm < 50) ++gHistWarm;
}
static void resetSnapHist() { gHistIdx = 0; gHistWarm = 0; }
static void logConcede(const MatchStats& s, int frame) {
    if (gHistWarm < 50) return;                 // 开局 2 秒内失球, 无有效前置盘面
    const WorldSnap& w = gHist[gHistIdx];       // 环上最旧 = T-50 帧(2 秒前)
    FILE* f = std::fopen("tests/match_sim/cases.jsonl", "a");
    if (!f) return;
    std::fprintf(f, "{\"seed\":%d,\"side\":%d,\"frame\":%d,\"ball\":[%.1f,%.1f]",
                 s.seed, s.newSide, frame, w.bx, w.by);
    std::fprintf(f, ",\"A\":[");
    for (int i = 0; i < 5; ++i)
        std::fprintf(f, "%s[%.1f,%.1f,%.2f]", i ? "," : "", w.A[i].x, w.A[i].y, w.A[i].th);
    std::fprintf(f, "],\"B\":[");
    for (int i = 0; i < 5; ++i)
        std::fprintf(f, "%s[%.1f,%.1f,%.2f]", i ? "," : "", w.B[i].x, w.B[i].y, w.B[i].th);
    std::fprintf(f, "]}\n");
    std::fclose(f);
}

// ───────────────────────── 主入口 ─────────────────────────
int main(int argc, char** argv) {
    fira::Log::setMinLevel(fira::LogLevel::ERROR);
    // 规则裁判默认在场(用户令: 仿真永远按规则判罚)。FIRA_NOREF=1 关闭=遗留物理
    // (含旧50cm门宽), 专供忠实金标回归(-77.1900/10.9% 等历史锚点逐位复现)。
    gRefereeOn = (std::getenv("FIRA_NOREF") == nullptr);
    if (!gRefereeOn && !std::getenv("FIRA_GOAL40")) { GOAL_Y0 = 65.0; GOAL_Y1 = 115.0; }   // FIRA_GOAL40: 无裁判也用真实40cm门
    // 对手信息丢失注入(FIRA_DROPOUT=百分比, 默认0=不丢; 金标不受影响)
    if (const char* dp = std::getenv("FIRA_DROPOUT")) gDropoutPct = std::atoi(dp);
    if (const char* lt = std::getenv("FIRA_LATENCY"))  gLatency  = std::atoi(lt);
    if (const char* db = std::getenv("FIRA_DEADBAND")) gDeadband = std::atof(db);
    if (const char* jt = std::getenv("FIRA_JITTER"))   gJitter   = std::atof(jt);
    if (!gRefereeOn) { gDropoutPct = 0; gJitter = 0.0; }   // NOREF: 金标世界恒不丢不抖
    oldframe::init("tests/frame_diff/oldsrc/decisiondata.dat");
    gOrig33_0 = oldframe::peekDecisionData(33, 0);
    gOrig12_2 = oldframe::peekDecisionData(12, 2);
    gOrig12_3 = oldframe::peekDecisionData(12, 3);
    gOrig32_0 = oldframe::peekDecisionData(32, 0);
    gOrig11_0 = oldframe::peekDecisionData(11, 0);
    gOrig66_0 = oldframe::peekDecisionData(66, 0);
    gOrig67_0 = oldframe::peekDecisionData(67, 0);
    gOrig15_0 = oldframe::peekDecisionData(15, 0);
    gOrig16_0 = oldframe::peekDecisionData(16, 0);
    gOrig11_1 = oldframe::peekDecisionData(11, 1);
    gOrig15_1 = oldframe::peekDecisionData(15, 1);
    gOrig16_1 = oldframe::peekDecisionData(16, 1);
    gOrig7_1  = oldframe::peekDecisionData(7, 1);
    gOrig8_1  = oldframe::peekDecisionData(8, 1);
    bool batch  = (argc > 1 && std::strcmp(argv[1], "batch") == 0);
    bool evolve = (argc > 1 && std::strcmp(argv[1], "evolve") == 0);
    bool gaunt  = (argc > 1 && std::strcmp(argv[1], "gauntlet") == 0);
    int nMatch = (argc > 2) ? std::atoi(argv[2]) : 10;
    bool boost = (argc > 3 && std::strcmp(argv[3], "boost") == 0);   // 开启后场解围增强
    if (boost) std::printf("※ 新队开启【后场解围增强】(clearanceBoost)\n");

    GameConfig cfg;
    cfg.clearanceBoost = boost;   // 须在 initialize 前设置(引擎拷走 config)
    // ── 规则世界 = 部署配置(train=deploy, 2026-07-16 用户实锤修复) ──
    // 此前仿真评估从未开启四增强/开球回半场, 冠军在"无开球规则的世界"里进化
    // (回放里开球不往回开被用户当场抓获)。规则世界与 MainWindow::syncGameConfig
    // 完全一致; NOREF=纯忠实遗留物理(金标回归专用, 不含增强)。
    if (gRefereeOn) {
        cfg.kickerFallback       = true;
        cfg.attackRescue         = true;
        cfg.mutualUnstick        = true;
    }
    // 消融工装(2026-09-22): FIRA_APPCFG=1 → 配置与 MainWindow::syncGameConfig 逐项一致
    // (上面的块与真机已漂移: 真机 mutualUnstick 关、standoffBreaker/lostCarCoast 开);
    // FIRA_CFGOFF=逗号列表 逐项关闭: kf 开球手降级 ar 远球救援
    // mu 互撞解锁 sb 拉锯断路器 lc 丢失滑行 all 全关(=纯原版配置)
    if (const char* hz = std::getenv("FIRA_NEWHZ")) {
        gSub = std::max(1, (int)std::lround(std::atof(hz) / 25.0));
        gDTs = DT / gSub; gFric = std::pow(FRICTION, 1.0 / gSub);
        cfg.strategyRateScale = gSub;   // 与真机 syncGameConfig 同: 我方帧常数等比换算
        if (std::getenv("FIRA_NEWHOLD")) { gNewHold = true; cfg.strategyRateScale = 1.0; }
        if (const char* oh = std::getenv("FIRA_OLDHZ"))
            gOldEvery = std::max(1, (int)std::lround(gSub * 25.0 / std::max(1.0, std::atof(oh))));
    }
    if (std::getenv("FIRA_APPCFG")) {
         cfg.kickerFallback = true;  cfg.attackRescue = true;
        cfg.mutualUnstick = false;        cfg.envUnstick = false;     cfg.standoffBreaker = true;
        cfg.lostCarCoast = true;          
    }
    if (const char* off = std::getenv("FIRA_CFGOFF")) {
        std::string o = std::string(",") + off + ",";
        auto has = [&](const char* k) { return o.find(std::string(",") + k + ",") != std::string::npos
                                               || o.find(",all,") != std::string::npos; };
        if (has("kf"))  cfg.kickerFallback = false;
        if (has("ar"))  cfg.attackRescue = false;
        if (has("mu"))  cfg.mutualUnstick = false;
        if (has("sb"))  cfg.standoffBreaker = false;
        if (has("lc"))  cfg.lostCarCoast = false;
        if (has("all")) cfg.envUnstick = false;
    }
    StrategyEngine engine;
    engine.initialize(cfg);
    const int FRAMES = 4500;   // 3 分钟/场

    if (gaunt) {
        // ── 车轮战: 用失球情境库(cases.jsonl)当回归题库 ──
        // gauntlet [最大题数=200] [参数档路径(可选, 缺省=忠实)]
        // 每题: 从失球前快照摆盘(球速未知→静置近似), 新引擎接管当年失球的一方,
        // 预热后跑 150 帧(6s), 若再次被进球 = "复败"。报告复败率——冠军参数应
        // 显著低于忠实基线(证明真的学会救这些局), 至少不能更差。
        int maxCases = (argc > 2) ? std::atoi(argv[2]) : 200;
        if (argc > 3) {
            Tunables t; FILE* pf = std::fopen(argv[3], "r");
            if (pf) {
                char k[64]; double v; int n = 0;
                while (std::fscanf(pf, " %63[^=]=%lf", k, &v) == 2) {
                    if      (!std::strcmp(k, "endVXishu"))       { t.endVXishu = v;         ++n; }
                    else if (!std::strcmp(k, "windupFrames"))    { t.windupFrames = (int)v; ++n; }
                    else if (!std::strcmp(k, "shootLoops"))      { t.shootLoops = (int)v;   ++n; }
                    else if (!std::strcmp(k, "approachGain"))    { t.approachGain = v;      ++n; }
                    else if (!std::strcmp(k, "fullbackSpeed"))   { t.fullbackSpeed = v;     ++n; }
                    else if (!std::strcmp(k, "goalieSpeed"))     { t.goalieSpeed = v;       ++n; }
                    else if (!std::strcmp(k, "goalieMoveSpeed")) { t.goalieMoveSpeed = v;   ++n; }
            else if (!std::strcmp(k, "fullbackX"))       { t.fullbackX = v;        ++n; }
            else if (!std::strcmp(k, "guardMidX"))       { t.guardMidX = v;        ++n; }
                else if (!std::strcmp(k, "fullbackX"))       { t.fullbackX = v;        ++n; }
                else if (!std::strcmp(k, "guardMidX"))       { t.guardMidX = v;        ++n; }
                // 站位表基因组 L1(2026-07-16 晚)
                else if (!std::strcmp(k, "guardUpBandLo")) { t.guardUpBandLo = v; ++n; }
                else if (!std::strcmp(k, "guardUpBandHi")) { t.guardUpBandHi = v; ++n; }
                else if (!std::strcmp(k, "guardDnBandLo")) { t.guardDnBandLo = v; ++n; }
                else if (!std::strcmp(k, "guardDnBandHi")) { t.guardDnBandHi = v; ++n; }
                else if (!std::strcmp(k, "vertGuardUpY")) { t.vertGuardUpY = v; ++n; }
                else if (!std::strcmp(k, "vertGuardDnY")) { t.vertGuardDnY = v; ++n; }
                else if (!std::strcmp(k, "vertGuardXLim")) { t.vertGuardXLim = v; ++n; }
                else if (!std::strcmp(k, "assistLagX")) { t.assistLagX = v; ++n; }
                else if (!std::strcmp(k, "assistLagY")) { t.assistLagY = v; ++n; }
                else if (!std::strcmp(k, "assistShootDist")) { t.assistShootDist = v; ++n; }
                else if (!std::strcmp(k, "assistShootDistNear")) { t.assistShootDistNear = v; ++n; }
                else if (!std::strcmp(k, "guardBallSide")) { t.guardBallSide = v; ++n; }
                else if (!std::strcmp(k, "slowLayer")) { t.slowLayer = v; ++n; }
                else if (!std::strcmp(k, "fixCorner")) { t.fixCorner = v; ++n; }
                else if (!std::strcmp(k, "fixShoot")) { t.fixShoot = v; ++n; }
                else if (!std::strcmp(k, "fixFinish")) { t.fixFinish = v; ++n; }
                else if (!std::strcmp(k, "fixSetpiece")) { t.fixSetpiece = v; ++n; }
                else if (!std::strcmp(k, "fixStable")) { t.fixStable = v; ++n; }
                else if (!std::strcmp(k, "chargeShot")) { t.chargeShot = v; ++n; }
                else if (!std::strcmp(k, "fixApproachPick")) { t.fixApproachPick = v; ++n; }
                else if (!std::strcmp(k, "fixCurve")) { t.fixCurve = v; ++n; }
                else if (!std::strcmp(k, "nepMaxD")) { t.nepMaxD = v; ++n; }
                else if (!std::strcmp(k, "nepMaxE")) { t.nepMaxE = v; ++n; }
                else if (!std::strcmp(k, "pressShallow")) { t.pressShallow = v; ++n; }
                else if (!std::strcmp(k, "pressDeep")) { t.pressDeep = v; ++n; }
                else if (!std::strcmp(k, "pressMaxUp")) { t.pressMaxUp = v; ++n; }
                else if (!std::strcmp(k, "pressMaxDn")) { t.pressMaxDn = v; ++n; }
                else if (!std::strcmp(k, "pressFloorDn")) { t.pressFloorDn = v; ++n; }
                else if (!std::strcmp(k, "sinkOffset")) { t.sinkOffset = v; ++n; }
                else if (!std::strcmp(k, "pushCap")) { t.pushCap = v; ++n; }
                else if (!std::strcmp(k, "atkDepth")) { t.atkDepth = v; ++n; }
                else if (!std::strcmp(k, "atkSideOff")) { t.atkSideOff = v; ++n; }
                else if (!std::strcmp(k, "atkArmX")) { t.atkArmX = v; ++n; }
                else if (!std::strcmp(k, "atkOppBack")) { t.atkOppBack = v; ++n; }
                }
                std::fclose(pf);
                if (n >= 4) { setTunables(t); std::printf("※ 参数档 %s 已加载(%d 项)\n", argv[3], n); }
            }
        }
        FILE* cf = std::fopen("tests/match_sim/cases.jsonl", "r");
        if (!cf) { std::printf("无 cases.jsonl(先跑 batch/evolve 积累失球情境)\n"); return 0; }
        char line[1024];
        int total = 0, reconcede = 0;
        while (total < maxCases && std::fgets(line, sizeof line, cf)) {
            int seed, side, frame; double bx, by;
            double a[5][3], b[5][3];
            int n = std::sscanf(line,
                "{\"seed\":%d,\"side\":%d,\"frame\":%d,\"ball\":[%lf,%lf]"
                ",\"A\":[[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf]]"
                ",\"B\":[[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf]]}",
                &seed, &side, &frame, &bx, &by,
                &a[0][0],&a[0][1],&a[0][2], &a[1][0],&a[1][1],&a[1][2],
                &a[2][0],&a[2][1],&a[2][2], &a[3][0],&a[3][1],&a[3][2], &a[4][0],&a[4][1],&a[4][2],
                &b[0][0],&b[0][1],&b[0][2], &b[1][0],&b[1][1],&b[1][2],
                &b[2][0],&b[2][1],&b[2][2], &b[3][0],&b[3][1],&b[3][2], &b[4][0],&b[4][1],&b[4][2]);
            if (n != 35) continue;
            ++total;
            // 摆盘
            for (int i = 0; i < 5; ++i) {
                gA[i] = {a[i][0], a[i][1], a[i][2], 0, 0};
                gB[i] = {b[i][0], b[i][1], b[i][2], 0, 0};
            }
            gBall = Ball{}; gBall.x = bx; gBall.y = by; gLastTouch = 0;
            Car* newCars = side == 0 ? gA : gB;
            Car* oldCars = side == 0 ? gB : gA;
            const int NEW_TEAM = side == 0 ? 1 : 2;
            engine.reset(); oldframe::reset();
            std::array<WheelVelocity, 12> o{};
            for (int k = 0; k < 50; ++k)
                engine.step(makeVision(newCars, oldCars, side), o);   // 预热(开球窗)
            for (int f = 0; f < 150; ++f) {
                engine.step(makeVision(newCars, oldCars, side), o);
                for (int i = 0; i < 5; ++i) { newCars[i].L = o[i+1].left; newCars[i].R = o[i+1].right; }
                stepOld(oldCars, newCars, side == 0 ? 1 : 0);
                for (int i = 0; i < 5; ++i) { integrateCar(gA[i]); integrateCar(gB[i]); }
                for (int i = 0; i < 5; ++i)
                    for (int j = 0; j < 5; ++j) {
                        if (j > i) { separateCars(gA[i], gA[j]); separateCars(gB[i], gB[j]); }
                        separateCars(gA[i], gB[j]);
                    }
                for (int i = 0; i < 5; ++i) { ballVsCar(gA[i], 1); ballVsCar(gB[i], 2); }
                int goal = integrateBall();
                if (goal) { if (goal != NEW_TEAM) ++reconcede; break; }
            }
        }
        std::fclose(cf);
        std::printf("车轮战: %d 题, 复败 %d (%.1f%%)\n",
                    total, reconcede, total ? 100.0 * reconcede / total : 0.0);
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "eval-gauntlet") == 0) {
        // eval-gauntlet <参数档|faithful> <模数> <余数集(如"012")> [题数上限]
        // ★失败回放引导进化的原子评估(2026-07-15, 研究线C)★ 按 (题号%模数)∈余数集
        // 取题——模数分池天然分层跨时段, train/val/test 互斥(如 mod5: 训练012/验证3/
        // 测试4)。进程隔离原子性同 eval-one。输出: FIT <-100×复败率> RECONCEDE n TOTAL m
        if (argc < 5) { std::printf("eval-gauntlet <params|faithful> <mod> <rems> [cap]\n"); return 1; }
        if (std::strcmp(argv[2], "faithful") != 0) {
            // 审查修复(2026-07-18): 此内联加载器曾只认 7 键——gauntlet 进化的
            // 13 个站位基因在评估侧从未生效(冻结忠实)。补全 20 静态键。
            Tunables t; FILE* pf2 = std::fopen(argv[2], "r");
            if (!pf2) { std::printf("BAD_PARAMS\n"); return 1; }
            char k[64]; double v; int n2 = 0;
            while (std::fscanf(pf2, " %63[^=]=%lf", k, &v) == 2) {
                if      (!std::strcmp(k, "endVXishu"))       { t.endVXishu = v;         ++n2; }
                else if (!std::strcmp(k, "windupFrames"))    { t.windupFrames = (int)v; ++n2; }
                else if (!std::strcmp(k, "shootLoops"))      { t.shootLoops = (int)v;   ++n2; }
                else if (!std::strcmp(k, "approachGain"))    { t.approachGain = v;      ++n2; }
                else if (!std::strcmp(k, "fullbackSpeed"))   { t.fullbackSpeed = v;     ++n2; }
                else if (!std::strcmp(k, "goalieSpeed"))     { t.goalieSpeed = v;       ++n2; }
                else if (!std::strcmp(k, "goalieMoveSpeed")) { t.goalieMoveSpeed = v;   ++n2; }
                else if (!std::strcmp(k, "fullbackX"))       { t.fullbackX = v;        ++n2; }
                else if (!std::strcmp(k, "guardMidX"))       { t.guardMidX = v;        ++n2; }
                else if (!std::strcmp(k, "guardUpBandLo")) { t.guardUpBandLo = v; ++n2; }
                else if (!std::strcmp(k, "guardUpBandHi")) { t.guardUpBandHi = v; ++n2; }
                else if (!std::strcmp(k, "guardDnBandLo")) { t.guardDnBandLo = v; ++n2; }
                else if (!std::strcmp(k, "guardDnBandHi")) { t.guardDnBandHi = v; ++n2; }
                else if (!std::strcmp(k, "vertGuardUpY")) { t.vertGuardUpY = v; ++n2; }
                else if (!std::strcmp(k, "vertGuardDnY")) { t.vertGuardDnY = v; ++n2; }
                else if (!std::strcmp(k, "vertGuardXLim")) { t.vertGuardXLim = v; ++n2; }
                else if (!std::strcmp(k, "assistLagX")) { t.assistLagX = v; ++n2; }
                else if (!std::strcmp(k, "assistLagY")) { t.assistLagY = v; ++n2; }
                else if (!std::strcmp(k, "assistShootDist")) { t.assistShootDist = v; ++n2; }
                else if (!std::strcmp(k, "assistShootDistNear")) { t.assistShootDistNear = v; ++n2; }
                else if (!std::strcmp(k, "guardBallSide")) { t.guardBallSide = v; ++n2; }
                else if (!std::strcmp(k, "slowLayer")) { t.slowLayer = v; ++n2; }
                else if (!std::strcmp(k, "fixCorner")) { t.fixCorner = v; ++n2; }
                else if (!std::strcmp(k, "fixShoot")) { t.fixShoot = v; ++n2; }
                else if (!std::strcmp(k, "fixFinish")) { t.fixFinish = v; ++n2; }
                else if (!std::strcmp(k, "fixSetpiece")) { t.fixSetpiece = v; ++n2; }
                else if (!std::strcmp(k, "fixStable")) { t.fixStable = v; ++n2; }
                else if (!std::strcmp(k, "chargeShot")) { t.chargeShot = v; ++n2; }
                else if (!std::strcmp(k, "fixApproachPick")) { t.fixApproachPick = v; ++n2; }
                else if (!std::strcmp(k, "fixCurve")) { t.fixCurve = v; ++n2; }
                else if (!std::strcmp(k, "nepMaxD")) { t.nepMaxD = v; ++n2; }
                else if (!std::strcmp(k, "nepMaxE")) { t.nepMaxE = v; ++n2; }
                else if (!std::strcmp(k, "pressShallow")) { t.pressShallow = v; ++n2; }
                else if (!std::strcmp(k, "pressDeep")) { t.pressDeep = v; ++n2; }
                else if (!std::strcmp(k, "pressMaxUp")) { t.pressMaxUp = v; ++n2; }
                else if (!std::strcmp(k, "pressMaxDn")) { t.pressMaxDn = v; ++n2; }
                else if (!std::strcmp(k, "pressFloorDn")) { t.pressFloorDn = v; ++n2; }
                else if (!std::strcmp(k, "sinkOffset")) { t.sinkOffset = v; ++n2; }
                else if (!std::strcmp(k, "pushCap")) { t.pushCap = v; ++n2; }
                else if (!std::strcmp(k, "atkDepth")) { t.atkDepth = v; ++n2; }
                else if (!std::strcmp(k, "atkSideOff")) { t.atkSideOff = v; ++n2; }
                else if (!std::strcmp(k, "atkArmX")) { t.atkArmX = v; ++n2; }
                else if (!std::strcmp(k, "atkOppBack")) { t.atkOppBack = v; ++n2; }
            }
            std::fclose(pf2);
            if (n2 < 4) { std::printf("BAD_PARAMS\n"); return 1; }
            setTunables(t);
        }
        int mod = std::atoi(argv[3]);
        const char* rems = argv[4];
        long cap = (argc > 5) ? std::atol(argv[5]) : 1000000;
        if (mod < 2) { std::printf("BAD_MOD\n"); return 1; }
        FILE* cf = std::fopen("tests/match_sim/cases.jsonl", "r");
        if (!cf) { std::printf("NO_CASES\n"); return 1; }
        char line[1024];
        long idx = -1; int total = 0, reconcede = 0;
        while (total < cap && std::fgets(line, sizeof line, cf)) {
            ++idx;
            int r = (int)(idx % mod);
            bool pick = false;
            for (const char* c = rems; *c; ++c) if (*c - '0' == r) { pick = true; break; }
            if (!pick) continue;
            int seed, side, frame; double bx, by;
            double a[5][3], b[5][3];
            int n = std::sscanf(line,
                "{\"seed\":%d,\"side\":%d,\"frame\":%d,\"ball\":[%lf,%lf]"
                ",\"A\":[[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf]]"
                ",\"B\":[[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf]]}",
                &seed, &side, &frame, &bx, &by,
                &a[0][0],&a[0][1],&a[0][2], &a[1][0],&a[1][1],&a[1][2],
                &a[2][0],&a[2][1],&a[2][2], &a[3][0],&a[3][1],&a[3][2], &a[4][0],&a[4][1],&a[4][2],
                &b[0][0],&b[0][1],&b[0][2], &b[1][0],&b[1][1],&b[1][2],
                &b[2][0],&b[2][1],&b[2][2], &b[3][0],&b[3][1],&b[3][2], &b[4][0],&b[4][1],&b[4][2]);
            if (n != 35) continue;
            ++total;
            for (int i = 0; i < 5; ++i) {
                gA[i] = {a[i][0], a[i][1], a[i][2], 0, 0};
                gB[i] = {b[i][0], b[i][1], b[i][2], 0, 0};
            }
            gBall = Ball{}; gBall.x = bx; gBall.y = by; gLastTouch = 0;
            Car* newCars = side == 0 ? gA : gB;
            Car* oldCars = side == 0 ? gB : gA;
            const int NEW_TEAM = side == 0 ? 1 : 2;
            engine.reset(); oldframe::reset();
            std::array<WheelVelocity, 12> o{};
            for (int k = 0; k < 50; ++k)
                engine.step(makeVision(newCars, oldCars, side), o);
            for (int f = 0; f < 150; ++f) {
                engine.step(makeVision(newCars, oldCars, side), o);
                for (int i = 0; i < 5; ++i) { newCars[i].L = o[i+1].left; newCars[i].R = o[i+1].right; }
                stepOld(oldCars, newCars, side == 0 ? 1 : 0);
                for (int i = 0; i < 5; ++i) { integrateCar(gA[i]); integrateCar(gB[i]); }
                for (int i = 0; i < 5; ++i)
                    for (int j = 0; j < 5; ++j) {
                        if (j > i) { separateCars(gA[i], gA[j]); separateCars(gB[i], gB[j]); }
                        separateCars(gA[i], gB[j]);
                    }
                for (int i = 0; i < 5; ++i) { ballVsCar(gA[i], 1); ballVsCar(gB[i], 2); }
                int goal = integrateBall();
                if (goal) { if (goal != NEW_TEAM) ++reconcede; break; }
            }
        }
        std::fclose(cf);
        std::printf("FIT %.4f RECONCEDE %d TOTAL %d\n",
                    total ? -100.0 * reconcede / total : 0.0, reconcede, total);
        return 0;
    }

    // 参数档加载(league/evolve-league/selfplay/policy 复用)。
    // 返回 0=失败 1=Tunables档 2=策略矩阵档(policy=1 头 + p 行, 已注入
    // setPolicyMatrix, 调用方须置 cfg.policyMatrix=true 并重 initialize)。
    // L2 双布局(2026-07-18): p 键先收平坦原始下标, 读完按计数判定布局——
    // 260=新20行档; 117=旧9行档(r5-r19)自动升维; 其余维数=拒载。
    auto loadParamFile = [](const char* path) -> int {
        Tunables t; FILE* pf = std::fopen(path, "r");
        if (!pf) return 0;
        char k[64]; double v; int nStatic = 0;
        bool isPolicy = false;
        PolicyMatrix pm;
        static_assert(kPolicyGenes > kPolicyGenesLegacy, "布局前提: 新档维数大于旧档");
        double praw[kPolicyGenes] = {};
        bool   pseen[kPolicyGenes] = {};
        int np = 0, pmax = -1, pOver = 0, rowsDecl = 0;
        while (std::fscanf(pf, " %63[^=]=%lf", k, &v) == 2) {
            if (!std::strcmp(k, "policy"))     { isPolicy = (v != 0); continue; }
            if (!std::strcmp(k, "policyRows")) { rowsDecl = (int)v;   continue; }
            if (k[0] == 'p' && k[1] >= '0' && k[1] <= '9') {
                // 严格数字校验(审查修复): atoi 会把 "p1x" 当基因1, 与 Python 侧
                // isdigit 拒绝不镜像——统一为忽略非纯数字 p 键
                bool digits = true;
                for (const char* c = k + 1; *c; ++c)
                    if (*c < '0' || *c > '9') { digits = false; break; }
                if (!digits) continue;
                int idx = std::atoi(k + 1);
                if (idx >= 0 && idx < kPolicyGenes) {
                    if (!pseen[idx]) { pseen[idx] = true; ++np; }
                    praw[idx] = v;
                    if (idx > pmax) pmax = idx;
                } else {
                    ++pOver;   // 越界 p 键=超维/未来布局档(审查修复: 曾被静默截断)
                }
                continue;
            }
            if      (!std::strcmp(k, "endVXishu"))       { t.endVXishu = v;         ++nStatic; }
            else if (!std::strcmp(k, "windupFrames"))    { t.windupFrames = (int)v; ++nStatic; }
            else if (!std::strcmp(k, "shootLoops"))      { t.shootLoops = (int)v;   ++nStatic; }
            else if (!std::strcmp(k, "approachGain"))    { t.approachGain = v;      ++nStatic; }
            else if (!std::strcmp(k, "fullbackSpeed"))   { t.fullbackSpeed = v;     ++nStatic; }
            else if (!std::strcmp(k, "goalieSpeed"))     { t.goalieSpeed = v;       ++nStatic; }
            else if (!std::strcmp(k, "goalieMoveSpeed")) { t.goalieMoveSpeed = v;   ++nStatic; }
            else if (!std::strcmp(k, "fullbackX"))       { t.fullbackX = v;        ++nStatic; }
            else if (!std::strcmp(k, "guardMidX"))       { t.guardMidX = v;        ++nStatic; }
            // 站位表基因组 L1(2026-07-16 晚)
            else if (!std::strcmp(k, "guardUpBandLo")) { t.guardUpBandLo = v; ++nStatic; }
            else if (!std::strcmp(k, "guardUpBandHi")) { t.guardUpBandHi = v; ++nStatic; }
            else if (!std::strcmp(k, "guardDnBandLo")) { t.guardDnBandLo = v; ++nStatic; }
            else if (!std::strcmp(k, "guardDnBandHi")) { t.guardDnBandHi = v; ++nStatic; }
            else if (!std::strcmp(k, "vertGuardUpY")) { t.vertGuardUpY = v; ++nStatic; }
            else if (!std::strcmp(k, "vertGuardDnY")) { t.vertGuardDnY = v; ++nStatic; }
            else if (!std::strcmp(k, "vertGuardXLim")) { t.vertGuardXLim = v; ++nStatic; }
            else if (!std::strcmp(k, "assistLagX")) { t.assistLagX = v; ++nStatic; }
            else if (!std::strcmp(k, "assistLagY")) { t.assistLagY = v; ++nStatic; }
            else if (!std::strcmp(k, "assistShootDist")) { t.assistShootDist = v; ++nStatic; }
            else if (!std::strcmp(k, "assistShootDistNear")) { t.assistShootDistNear = v; ++nStatic; }
            else if (!std::strcmp(k, "guardBallSide")) { t.guardBallSide = v; ++nStatic; }
            else if (!std::strcmp(k, "slowLayer")) { t.slowLayer = v; ++nStatic; }
            else if (!std::strcmp(k, "fixCorner")) { t.fixCorner = v; ++nStatic; }
            else if (!std::strcmp(k, "fixShoot")) { t.fixShoot = v; ++nStatic; }
            else if (!std::strcmp(k, "fixFinish")) { t.fixFinish = v; ++nStatic; }
            else if (!std::strcmp(k, "fixSetpiece")) { t.fixSetpiece = v; ++nStatic; }
            else if (!std::strcmp(k, "fixStable")) { t.fixStable = v; ++nStatic; }
            else if (!std::strcmp(k, "chargeShot")) { t.chargeShot = v; ++nStatic; }
            else if (!std::strcmp(k, "fixApproachPick")) { t.fixApproachPick = v; ++nStatic; }
            else if (!std::strcmp(k, "fixCurve")) { t.fixCurve = v; ++nStatic; }
            else if (!std::strcmp(k, "nepMaxD")) { t.nepMaxD = v; ++nStatic; }
            else if (!std::strcmp(k, "nepMaxE")) { t.nepMaxE = v; ++nStatic; }
            else if (!std::strcmp(k, "pressShallow")) { t.pressShallow = v; ++nStatic; }
            else if (!std::strcmp(k, "pressDeep")) { t.pressDeep = v; ++nStatic; }
            else if (!std::strcmp(k, "pressMaxUp")) { t.pressMaxUp = v; ++nStatic; }
            else if (!std::strcmp(k, "pressMaxDn")) { t.pressMaxDn = v; ++nStatic; }
            else if (!std::strcmp(k, "pressFloorDn")) { t.pressFloorDn = v; ++nStatic; }
            else if (!std::strcmp(k, "sinkOffset")) { t.sinkOffset = v; ++nStatic; }
            else if (!std::strcmp(k, "pushCap")) { t.pushCap = v; ++nStatic; }
            else if (!std::strcmp(k, "atkDepth")) { t.atkDepth = v; ++nStatic; }
            else if (!std::strcmp(k, "atkSideOff")) { t.atkSideOff = v; ++nStatic; }
            else if (!std::strcmp(k, "atkArmX")) { t.atkArmX = v; ++nStatic; }
            else if (!std::strcmp(k, "atkOppBack")) { t.atkOppBack = v; ++nStatic; }
        }
        std::fclose(pf);
        if (isPolicy) {
            if (pOver > 0) return 0;   // 含越界 p 键=超维档, 拒载(禁止静默截断)
            // 三代布局(2026-07-24 升维): 31行/403维(v3) · 20行/260维(v2) ·
            // 9行/117维(v1)。policyRows 声明优先(审查修复: 恰在低维界后截断的
            // 高维档若按键数判会被误认旧档), 无声明按键数回退; W 行主序 ⇒ 平坦
            // 前缀跨代同位, 偏置段整体平移; 缺失行零填充=conf增量恒零。
            if (rowsDecl != 0 && rowsDecl != kPolicyOut && rowsDecl != kPolicyOutV2 &&
                rowsDecl != kPolicyOutLegacy)
                return 0;              // 未知布局版本声明
            int rows = 0;
            if (rowsDecl == kPolicyOut || (rowsDecl == 0 && np == kPolicyGenes))
                rows = kPolicyOut;
            else if (rowsDecl == kPolicyOutV2 ||
                     (rowsDecl == 0 && np == kPolicyGenesV2 && pmax < kPolicyGenesV2))
                rows = kPolicyOutV2;
            else if (rowsDecl == kPolicyOutLegacy ||
                     (rowsDecl == 0 && np == kPolicyGenesLegacy && pmax < kPolicyGenesLegacy))
                rows = kPolicyOutLegacy;
            else
                return 0;   // 矩阵维数不明/不完整=拒载(半个大脑比没有大脑危险)
            const int genes = rows * kPolicyFeat + rows;
            if (np != genes || pmax >= genes) return 0;
            for (int i = 0; i < rows * kPolicyFeat; ++i)
                pm.W[i / kPolicyFeat][i % kPolicyFeat] = praw[i];
            for (int r = 0; r < rows; ++r)
                pm.b[r] = praw[rows * kPolicyFeat + r];
            // 合体档(L2 常态): 静态键=静层, 先注入 → setTunables 定格 g_staticBase
            // 快照 = 矩阵的"静态基线"(全盲回落点, L1 站位签名在场)。
            if (nStatic > 0) setTunables(t);
            pm.active = true;
            setPolicyMatrix(pm);
            return 2;
        }
        if (np > 0) return 0;   // 有 p 键却无 policy=1 头=破损合体档, 拒载
                                // (审查修复: 曾被半加载为纯静态档, 矩阵无声蒸发)
        if (nStatic < 4) return 0;
        setTunables(t);
        return 1;
    };

    if (argc > 1 && std::strcmp(argv[1], "drill-ko") == 0) {
        // drill-ko [参数档|faithful] [帧数=60]  (2026-09-22 用户"开球站位偏后/拨球动作")
        // 我方开球全流程: 普通开球+我方开球配置, 我方从散开位置 home() 归位 200 帧(8s),
        // 球摆中圈圆心, 对手静止在对方半场; 然后 reset 开赛 step(), 打印球与 1/2 号车轨迹。
        if (argc > 2 && std::strcmp(argv[2], "faithful") != 0) {
            if (!loadParamFile(argv[2])) { std::printf("BAD_PARAMS\n"); return 1; }
        }
        const int fr = (argc > 3) ? std::atoi(argv[3]) : 60;
        cfg.startMode = StartMode::NormalStart; cfg.startState = StartState::Attack;
        engine.initialize(cfg);
        gRefereeOn = false;
        Car A0[5] = {{80, 120, 0, 0, 0}, {70, 50, 0, 0, 0}, {40, 130, 0, 0, 0}, {40, 50, 0, 0, 0}, {15, 90, 0, 0, 0}};
        Car B0[5] = {{140, 90, PI, 0, 0}, {160, 60, PI, 0, 0}, {160, 120, PI, 0, 0}, {190, 90, PI, 0, 0}, {212, 90, PI, 0, 0}};
        for (int i = 0; i < 5; ++i) { gA[i] = A0[i]; gB[i] = B0[i]; }
        gBall = Ball{}; gBall.x = 110; gBall.y = 90; gLastTouch = 0;
        std::array<WheelVelocity, 12> out{};
        for (int f = 0; f < 200; ++f) {                  // 归位(对手/球静止)
            engine.home(makeVision(gA, gB, 0, 5), out);
            for (int i = 0; i < 5; ++i) { gA[i].L = out[i + 1].left; gA[i].R = out[i + 1].right; integrateCar(gA[i]); }
            gBall.x = 110; gBall.y = 90; gBall.vx = gBall.vy = 0;
        }
        std::printf("归位后: 1号(%.1f,%.1f,θ=%.2f) 2号(%.1f,%.1f,θ=%.2f) 球(%.1f,%.1f)\n",
            gA[0].x, gA[0].y, gA[0].th, gA[1].x, gA[1].y, gA[1].th, gBall.x, gBall.y);
        engine.reset();
        for (int f = 0; f < fr; ++f) {
            engine.step(makeVision(gA, gB, 0, 5), out);
            auto rr = engine.carRoles();
            for (int i = 0; i < 5; ++i) { gA[i].L = out[i + 1].left; gA[i].R = out[i + 1].right; }
            for (int i = 0; i < 5; ++i) integrateCar(gA[i]);
            for (int i = 0; i < 5; ++i) for (int j = i + 1; j < 5; ++j) separateCars(gA[i], gA[j]);
            for (int i = 0; i < 5; ++i) { ballVsCar(gA[i], 1); ballVsCar(gB[i], 2); }
            integrateBall();
            if (f < 20 || f % 5 == 0)
                std::printf("f%2d 球(%5.1f,%5.1f) v(%6.1f,%6.1f) | 1号r%d(%5.1f,%5.1f)[%4.0f,%4.0f] 2号r%d(%5.1f,%5.1f)[%4.0f,%4.0f]\n",
                    f, gBall.x, gBall.y, gBall.vx, gBall.vy, rr[1], gA[0].x, gA[0].y, gA[0].L, gA[0].R,
                    rr[2], gA[1].x, gA[1].y, gA[1].L, gA[1].R);
        }
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "drill-gm") == 0) {
        // drill-gm <参数档|faithful> <次数> <种子> [帧数=100]
        // ★门前夹心球演练(2026-09-22 用户真机实锤"球在门将与后卫之间很难解围,
        //   对方一冲就进")★ 每次: 球随机落在门将与后卫线之间(x 9~16, y 72~108),
        // 我方门将在门线、两后卫在 x=20, 旧队(对手引擎)前锋从正前方 25~45cm 冲来,
        // 双方引擎闭环真打。先冻结空转 60 帧(开球窗过期+球跟踪历史稳定), 再放开计时。
        // 结局: 失球(含乌龙) / 解围(球 x>45) / 僵持(时限到仍在门前)。无裁判(真机
        // 裁判很少判, 用户令只看解围与失球)。配置同 eval-one: FIRA_APPCFG/CFGOFF 生效。
        if (argc < 5) { std::printf("drill-gm <params|faithful> <n> <seed> [frames=100]\n"); return 1; }
        if (std::strcmp(argv[2], "faithful") != 0) {
            int pm = loadParamFile(argv[2]);
            if (!pm) { std::printf("BAD_PARAMS\n"); return 1; }
            if (pm == 2) { cfg.policyMatrix = true; }
        }
        engine.initialize(cfg);
        const int n = std::atoi(argv[3]);
        Rng rng(static_cast<unsigned>(std::atoi(argv[4])));
        const int fr = (argc > 5) ? std::atoi(argv[5]) : 100;
        gRefereeOn = false;
        int nGoal = 0, nOwn = 0, nClear = 0, nStuck = 0; long clearFrames = 0;
        long nSwap78 = 0; int trialsWithSwap = 0;   // 7/8 号在两车间对调次数(角色矛盾诊断)
        std::array<WheelVelocity, 12> out{};
        for (int t = 0; t < n; ++t) {
            const double bx = rng.uni(9.0, 16.0), by = rng.uni(72.0, 108.0);
            const double side = (by < 90.0) ? 1.0 : -1.0;          // 朝中路方向
            Car A0[5] = {
                {70.0, 60.0, 0.0, 0, 0}, {70.0, 120.0, 0.0, 0, 0},
                {20.0, by + rng.uni(-4.0, 4.0), PI / 2, 0, 0},       // 后卫1: 挡在球正前
                {20.0, by + side * 13.0, PI / 2, 0, 0},              // 后卫2: 中路侧错位
                {4.3, std::clamp(by, 70.0, 110.0), PI / 2, 0, 0}};   // 门将
            Car B0[5] = {
                {bx + rng.uni(25.0, 45.0), by + rng.uni(-15.0, 15.0), PI, 0, 0},   // 前锋冲门
                {bx + 60.0, 90.0 + rng.uni(-20.0, 20.0), PI, 0, 0},
                {150.0, 60.0, PI, 0, 0}, {150.0, 120.0, PI, 0, 0}, {212.0, 90.0, PI, 0, 0}};
            engine.reset(); oldframe::reset(); resetSnapHist();
            for (int w = 0; w < 60; ++w) {                          // 冻结空转
                for (int i = 0; i < 5; ++i) { gA[i] = A0[i]; gB[i] = B0[i]; }
                gBall = Ball{}; gBall.x = bx; gBall.y = by; gLastTouch = 0;
                engine.step(makeVision(gA, gB, 0, 5), out);
                stepOld(gB, gA, 1);
            }
            for (int i = 0; i < 5; ++i) { gA[i] = A0[i]; gB[i] = B0[i]; }
            gBall = Ball{}; gBall.x = bx; gBall.y = by; gLastTouch = 0;
            int res = 0;                                             // 0 僵持 1 失球 2 解围
            std::array<int, 6> prevR{}; bool havePrev = false; int swapsThis = 0;
            std::vector<std::string> trace;                          // FIRA_DRILLTRACE: 失球局逐帧轨迹
            static const bool doTrace = std::getenv("FIRA_DRILLTRACE") != nullptr;
            for (int f = 0; f < fr && !res; ++f) {
                engine.step(makeVision(gA, gB, 0, 5), out);
                for (int i = 0; i < 5; ++i) { gA[i].L = out[i + 1].left; gA[i].R = out[i + 1].right; }
                stepOld(gB, gA, 1);
                for (int i = 0; i < 5; ++i) { integrateCar(gA[i]); integrateCar(gB[i]); }
                for (int i = 0; i < 5; ++i)
                    for (int j = 0; j < 5; ++j) {
                        if (j > i) { separateCars(gA[i], gA[j]); separateCars(gB[i], gB[j]); }
                        separateCars(gA[i], gB[j]);
                    }
                for (int i = 0; i < 5; ++i) { ballVsCar(gA[i], 1); ballVsCar(gB[i], 2); }
                if (doTrace && (f % 4 == 0)) {
                    auto rr = engine.carRoles(); char b[400]; int k = 0;
                    k += std::snprintf(b + k, sizeof b - k, "  f%3d 球(%5.1f,%5.1f)v(%5.1f,%5.1f) |", f, gBall.x, gBall.y, gBall.vx, gBall.vy);
                    for (int i = 0; i < 5; ++i) if (gA[i].x < 45)
                        k += std::snprintf(b + k, sizeof b - k, " 我r%d(%4.1f,%5.1f)[%3.0f,%3.0f]", rr[i + 1], gA[i].x, gA[i].y, gA[i].L, gA[i].R);
                    k += std::snprintf(b + k, sizeof b - k, " | 敌(%4.1f,%5.1f)", gB[0].x, gB[0].y);
                    trace.push_back(b);
                }
                {   // 7↔8 对调: 本帧某车 7→8 且另一车 8→7
                    auto rr = engine.carRoles();
                    if (havePrev) {
                        bool a = false, b = false;
                        for (int c = 1; c <= 5; ++c) {
                            if (prevR[c] == 7 && rr[c] == 8) a = true;
                            if (prevR[c] == 8 && rr[c] == 7) b = true;
                        }
                        if (a && b) ++swapsThis;
                    }
                    prevR = rr; havePrev = true;
                }
                const int g = integrateBall();
                if (g == 2) { res = 1; if (gLastTouch == 1) ++nOwn; }
                else if (gBall.x > 45.0) { res = 2; clearFrames += f; }
            }
            if (res == 1) ++nGoal; else if (res == 2) ++nClear; else ++nStuck;
            nSwap78 += swapsThis; if (swapsThis) ++trialsWithSwap;
            if (doTrace && res == 1 && nGoal <= 4) {
                std::printf("== 失球局 #%d (球初始 %.1f,%.1f) 最后触球=%s\n", t, bx, by, gLastTouch == 1 ? "我方(乌龙)" : "对方");
                for (auto& l : trace) std::printf("%s\n", l.c_str());
            }
        }
        std::printf("SWAP78 共%ld次 发生在%d/%d局\n", nSwap78, trialsWithSwap, n);
        std::printf("DRILL n=%d 失球 %d(乌龙%d) %.1f%% | 解围 %d %.1f%% 平均%.1f帧 | 僵持 %d %.1f%%\n",
            n, nGoal, nOwn, 100.0 * nGoal / n, nClear, 100.0 * nClear / n,
            nClear ? (double)clearFrames / nClear : 0.0, nStuck, 100.0 * nStuck / n);
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "scenario") == 0) {
        // scenario <盘面.jsonl> [行号=1] [帧数=750] [参数档|faithful] [breaker=0|1]
        // ★僵持情境闭环回放(补真v2, 2026-07-19)★ 真机僵持盘面(格式同 cases.jsonl,
        // 坐标=仿真世界系)喂新引擎闭环演化: 输出经 FIRA_LATENCY/DEADBAND 施加,
        // 差速积分+车车分离+车球接触; 无对手视觉(visOpp=0, 空场同款)、无裁判、
        // 老引擎不参赛。配 FIRA_JITTER/DEADBAND = 三件套补真。
        // 报告: 逐车净位移 / 让死帧(两车<12cm且双方|L|+|R|<10) / 三保险触发数。
        // 用途: 真机僵持一次入库, 之后复现/修复/回归全在仿真里迭代。
        if (argc < 3) { std::printf("scenario <file> [line=1] [frames=750] [params|faithful] [breaker=0|1]\n"); return 1; }
        int lineNo = (argc > 3) ? std::atoi(argv[3]) : 1;
        int fr     = (argc > 4) ? std::atoi(argv[4]) : 750;
        if (argc > 5 && std::strcmp(argv[5], "faithful") != 0) {
            int pmMode = loadParamFile(argv[5]);
            if (!pmMode) { std::printf("BAD_PARAMS\n"); return 1; }
            if (pmMode == 2) cfg.policyMatrix = true;
        }
        cfg.kickerFallback = true;   // 真机App同款保险
        cfg.attackRescue = true;  cfg.mutualUnstick = true;
        cfg.envUnstick = true;    
        cfg.standoffBreaker = (argc > 6) && (std::atoi(argv[6]) != 0);  // A/B对照用
        engine.initialize(cfg);
        gRefereeOn = false;                     // 诊断工装: 不判罚不摆盘重开
        gWallPin   = true;                       // 空场工装: 开钉墙补真(复现贴墙打不进/不解围)
        FILE* scf = std::fopen(argv[2], "r");
        if (!scf) { std::printf("NO_SCENARIO_FILE\n"); return 1; }
        char sline[1024]; int lcount = 0; bool got = false;
        int sseed = 0, sside = 0, sframe = 0; double sbx = 0, sby = 0;
        double sa[5][3], sb[5][3];
        while (std::fgets(sline, sizeof sline, scf)) {
            if (++lcount < lineNo) continue;
            int n = std::sscanf(sline,
                "{\"seed\":%d,\"side\":%d,\"frame\":%d,\"ball\":[%lf,%lf]"
                ",\"A\":[[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf]]"
                ",\"B\":[[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf],[%lf,%lf,%lf]]}",
                &sseed, &sside, &sframe, &sbx, &sby,
                &sa[0][0],&sa[0][1],&sa[0][2], &sa[1][0],&sa[1][1],&sa[1][2],
                &sa[2][0],&sa[2][1],&sa[2][2], &sa[3][0],&sa[3][1],&sa[3][2], &sa[4][0],&sa[4][1],&sa[4][2],
                &sb[0][0],&sb[0][1],&sb[0][2], &sb[1][0],&sb[1][1],&sb[1][2],
                &sb[2][0],&sb[2][1],&sb[2][2], &sb[3][0],&sb[3][1],&sb[3][2], &sb[4][0],&sb[4][1],&sb[4][2]);
            if (n == 35) { got = true; break; }
        }
        std::fclose(scf);
        if (!got) { std::printf("BAD_SCENARIO_LINE\n"); return 1; }
        for (int i = 0; i < 5; ++i) {
            gA[i] = {sa[i][0], sa[i][1], sa[i][2], 0, 0};
            gB[i] = {sb[i][0], sb[i][1], sb[i][2], 0, 0};
        }
        gBall = Ball{}; gBall.x = sbx; gBall.y = sby; gLastTouch = 0;
        engine.reset();
        gJitRng = Rng(static_cast<unsigned>(sseed) * 2246822519u + 3u);
        double startX[5], startY[5];
        for (int i = 0; i < 5; ++i) { startX[i] = gA[i].x; startY[i] = gA[i].y; }
        long deadFrames = 0; int deadPairs[5][5] = {};
        std::array<WheelVelocity, 12> so{};
        std::deque<std::array<WheelVelocity, 12>> slatQ;
        // 球去向统计(2026-07-26 空场工装): 进球数(出右门=攻/出左门=乌龙)+球x/y极值+
        // 最近车到球的最小距离。进球后把球复位到起始盘面点=可重复的临门/解围演练。
        const double sbx0 = gBall.x, sby0 = gBall.y;
        int goalsFor = 0, goalsAgn = 0, firstGoalF = -1;
        double bxMin = gBall.x, bxMax = gBall.x, byMin = gBall.y, byMax = gBall.y;
        double nearestEver = 1e9;
        int roleSnap[6] = {0}; int roleSnapF = fr / 3;   // 1/3处角色快照(诊断谁被派)
        double belBX = 0, belBY = 0; double snapWL[6] = {0}, snapWR[6] = {0};
        for (int f = 0; f < fr; ++f) {
            if (f == roleSnapF) {
                auto rr = engine.carRoles(); for (int i=1;i<=5;++i) roleSnap[i]=rr[i];
                Vec2 bb = engine.ballBelief(); belBX = bb.x; belBY = bb.y;
                for (int i=1;i<=5;++i) { snapWL[i]=so[i].left; snapWR[i]=so[i].right; }
            }
            engine.step(makeVision(gA, gB, 0, /*visOpp*/0), so);
            std::array<WheelVelocity, 12> ap = so;
            if (gLatency > 0) {
                slatQ.push_back(so);
                if ((int)slatQ.size() > gLatency) { ap = slatQ.front(); slatQ.pop_front(); }
                else ap = {};
            }
            if (gDeadband > 0)
                for (auto& w : ap) {
                    if (std::fabs(w.left)  < gDeadband) w.left  = 0;
                    if (std::fabs(w.right) < gDeadband) w.right = 0;
                }
            for (int i = 0; i < 5; ++i) { gA[i].L = ap[i+1].left; gA[i].R = ap[i+1].right; }
            for (int i = 0; i < 5; ++i) integrateCar(gA[i]);        // B 站桩不动
            for (int i = 0; i < 5; ++i)
                for (int j = 0; j < 5; ++j) {
                    if (j > i) separateCars(gA[i], gA[j]);
                    separateCars(gA[i], gB[j]);
                }
            for (int i = 0; i < 5; ++i) ballVsCar(gA[i], 1);
            int gg = integrateBall();
            if (gg) {
                if (gg == 1) ++goalsFor; else ++goalsAgn;
                if (firstGoalF < 0) firstGoalF = f;
                gBall = Ball{}; gBall.x = sbx0; gBall.y = sby0;   // 复位重演下一次临门/解围
            }
            bxMin = std::min(bxMin, gBall.x); bxMax = std::max(bxMax, gBall.x);
            byMin = std::min(byMin, gBall.y); byMax = std::max(byMax, gBall.y);
            for (int i = 0; i < 5; ++i) {
                double dnb = std::hypot(gA[i].x - gBall.x, gA[i].y - gBall.y);
                if (dnb < nearestEver) nearestEver = dnb;
            }
            for (int i = 0; i < 5; ++i) for (int j = i + 1; j < 5; ++j) {
                double d = std::hypot(gA[i].x - gA[j].x, gA[i].y - gA[j].y);
                double ci = std::fabs(so[i+1].left) + std::fabs(so[i+1].right);
                double cj = std::fabs(so[j+1].left) + std::fabs(so[j+1].right);
                if (d < 12.0 && ci < 10.0 && cj < 10.0) { ++deadFrames; ++deadPairs[i][j]; }
            }
        }
        std::printf("SCENARIO frames=%d breaker=%d deadband=%.1f jitter=%.2f\n",
                    fr, cfg.standoffBreaker ? 1 : 0, gDeadband, gJitter);
        for (int i = 0; i < 5; ++i)
            std::printf("  车%d: 净位移=%.1fcm 终点=(%.1f,%.1f)\n", i + 1,
                        std::hypot(gA[i].x - startX[i], gA[i].y - startY[i]), gA[i].x, gA[i].y);
        std::printf("  让死帧总数=%ld", deadFrames);
        for (int i = 0; i < 5; ++i) for (int j = i + 1; j < 5; ++j)
            if (deadPairs[i][j]) std::printf("  车%d-车%d=%d", i + 1, j + 1, deadPairs[i][j]);
        std::printf("\n  互撞解锁=%d 环境卡死=%d 断路器=%d\n",
                    engine.unstickCount(), engine.envUnstickCount(), engine.breakerCount());
        std::printf("  ★球去向: 进球(攻/右门)=%d 乌龙(左门)=%d 首球帧=%d | 球起(%.1f,%.1f)→终(%.1f,%.1f)"
                    " x∈[%.1f,%.1f] y∈[%.1f,%.1f] 最近车距球=%.1fcm\n",
                    goalsFor, goalsAgn, firstGoalF, sbx0, sby0, gBall.x, gBall.y,
                    bxMin, bxMax, byMin, byMax, nearestEver);
        std::printf("  角色快照@%d帧: 车1=%d 车2=%d 车3=%d 车4=%d 车5=%d | 信念球=(%.1f,%.1f)\n",
                    roleSnapF, roleSnap[1], roleSnap[2], roleSnap[3], roleSnap[4], roleSnap[5], belBX, belBY);
        std::printf("  轮速快照@%d帧: 车1(%.0f,%.0f) 车2(%.0f,%.0f) 车3(%.0f,%.0f) 车4(%.0f,%.0f) 车5(%.0f,%.0f)\n",
                    roleSnapF, snapWL[1],snapWR[1], snapWL[2],snapWR[2], snapWL[3],snapWR[3], snapWL[4],snapWR[4], snapWL[5],snapWR[5]);
        return 0;
    }

    // ── replay: 真机轨迹离线复盘(2026-07-26, task#19) ──
    // replay <match_record.jsonl> [params.ini|faithful] [outlog.jsonl]
    // 读 App '比赛数据输出' 录的 match_record.jsonl, 逐帧重建 VisionResult 喂 StrategyEngine,
    // dump 全部可观测内部态(角色/目标/区号/阵型/对手模型/名额帽/保险 + replay轮速vs录制轮速).
    // 换 params 重跑同轨迹=反事实验证. 纯离线, 不进评分/进化. 位置来自轨迹(开环, 不积分).
    if (argc > 1 && std::strcmp(argv[1], "replay") == 0) {
        if (argc < 3) { std::printf("replay <match_record.jsonl> [params|faithful] [outlog]\n"); return 1; }
        cfg.kickerFallback = true;
        cfg.attackRescue = true; cfg.mutualUnstick = true; cfg.envUnstick = true; 
        bool faithful = (argc <= 3) || std::strcmp(argv[3], "faithful") == 0;
        if (!faithful) { int pm = loadParamFile(argv[3]); if (!pm) { std::printf("BAD_PARAMS %s\n", argv[3]); return 1; } if (pm == 2) cfg.policyMatrix = true; }
        gRefereeOn = false;
        engine.initialize(cfg); engine.reset();
        FILE* tf = std::fopen(argv[2], "r"); if (!tf) { std::printf("NO_TRACE_FILE %s\n", argv[2]); return 1; }
        FILE* lg = (argc > 4) ? std::fopen(argv[4], "w") : nullptr;
        static const char* kArchN[kOppArchetypeCount] = {"均衡", "全攻", "龟缩", "侧上", "侧下"};
        // 角色号→短名(match_sim 不链 Qt, 完整移植 FieldViewWidget::roleShortName)
        auto rn = [](int r) -> const char* { switch (r) {
            case 0:return"静止";case 1:return"边推球";case 2:return"撞墙射";case 3:return"扫球";case 4:return"后卫";
            case 5:return"上垂防";case 6:return"下垂防";case 7:return"上跟球";case 8:return"下跟球";case 9:return"上挡球";
            case 10:return"下挡球";case 11:return"直冲射";case 12:return"守门";case 13:return"上协助";case 14:return"下协助";
            case 15:return"上护球";case 16:return"下护球";case 17:case 18:case 19:case 25:return"定点防";case 20:return"上小垂";
            case 21:return"下小垂";case 22:return"下垂防";case 23:case 24:return"辅助防";case 26:return"扫球";case 27:return"上垂防";
            case 28:case 29:return"角球等";case 30:return"上斜射";case 31:return"下斜射";case 32:return"后卫";case 33:return"助后卫";
            case 38:return"中场追";case 47:return"上区跟";case 48:return"下区跟";case 50:return"门前站";case 60:return"全场助";
            case 61:return"中前卫";case 66:return"上协冲";case 67:return"下协冲";case 68:return"全场射";
            default:return"[?]"; } };
        // 解析 "key":[[a,b,..],[..]] 变长组 → out[组][字段], 返回组数
        auto readGroups = [](const char* s, const char* key, int fields, double out[5][4]) -> int {
            const char* p = std::strstr(s, key); if (!p) return 0; p += std::strlen(key);
            while (*p == ' ') ++p; if (*p != '[') return 0; ++p; int n = 0;
            while (n < 5) { while (*p == ' ' || *p == ',') ++p; if (*p != '[') break; ++p;
                for (int f = 0; f < fields; ++f) { out[n][f] = std::strtod(p, const_cast<char**>(&p)); while (*p == ' ' || *p == ',') ++p; }
                while (*p && *p != ']') ++p; if (*p == ']') ++p; ++n; }
            return n; };
        char line[8192]; long fno = 0, divRoles = 0, divCmd = 0;
        while (std::fgets(line, sizeof line, tf)) {
            if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
            double t = 0, bx = 0, by = 0;
            if (const char* q = std::strstr(line, "\"t\":"))     std::sscanf(q + 4, "%lf", &t);
            if (const char* q = std::strstr(line, "\"ball\":[")) std::sscanf(q + 8, "%lf,%lf", &bx, &by);
            int bvis = (std::strstr(line, "\"ballVis\":true") != nullptr);
            double our[5][4] = {{0}}, opp[5][4] = {{0}}, cmd[5][4] = {{0}};
            int nOur = readGroups(line, "\"our\":", 4, our);
            int nOpp = readGroups(line, "\"opp\":", 2, opp);
            int nCmd = readGroups(line, "\"cmd\":", 2, cmd);
            int recRoles[5] = {0};
            if (const char* q = std::strstr(line, "\"roles\":["))
                std::sscanf(q + 9, "%d,%d,%d,%d,%d", &recRoles[0], &recRoles[1], &recRoles[2], &recRoles[3], &recRoles[4]);
            // 重建 VisionResult(vision原始系, 不翻转; step()内 preProcess 自会翻进信念系). robotIDs 保留.
            VisionResult v; v.timestamp = t; v.ball = Vec2{bx, by}; v.ballVisible = (bvis != 0);
            v.numOurRobots = nOur;
            for (int i = 0; i < nOur; ++i) { v.ourRobots[i] = Pose2D{our[i][0], our[i][1], our[i][2]}; v.robotIDs[i] = (int)our[i][3]; }
            v.numOpponents = nOpp; for (int i = 0; i < nOpp; ++i) v.opponents[i] = Vec2{opp[i][0], opp[i][1]};
            std::array<WheelVelocity, 12> out{}; engine.step(v, out);
            auto roles = engine.carRoles(); auto tg = engine.carTargets(); const auto& e = engine.opponentEstimate();
            int arch = (int)e.archetype;
            std::printf("== f=%05ld t=%.3f == zone=%d form=%d arch=%d(%s) conf=%.2f ct=%d 末端=%d\n",
                fno, t, engine.currentZone(), engine.currentFormation(), arch,
                (arch >= 0 && arch < kOppArchetypeCount) ? kArchN[arch] : "?", e.obsConf, engine.counterThreat(), engine.endProcessFrame());
            std::printf("  球(%.1f,%.1f) vis=%d  [信念系: 球y=%.1f]\n", bx, by, bvis, field::walltop - by);
            for (int c = 1; c <= 5; ++c) {
                std::printf("  车%d %-6s tgt(%.0f,%.0f) 轮(%.1f,%.1f)", c, rn(roles[c]), tg[c].x, tg[c].y, out[c].left, out[c].right);
                if (c - 1 < nCmd) { double dl = out[c].left - cmd[c-1][0], dr = out[c].right - cmd[c-1][1];
                    std::printf(" | rec轮(%.1f,%.1f)%s", cmd[c-1][0], cmd[c-1][1], (std::fabs(dl) < 0.5 && std::fabs(dr) < 0.5) ? "OK" : "!!");
                    if (std::fabs(dl) >= 0.5 || std::fabs(dr) >= 0.5) ++divCmd; }
                if (roles[c] != recRoles[c-1]) { std::printf(" | rec角色=%s!", rn(recRoles[c-1])); ++divRoles; }
                std::printf(" det=%d", engine.carDetected(c));
                if (engine.yielding(c))    std::printf(" [互撞让位]");
                if (engine.envYielding(c)) std::printf(" [环卡倒车]");
                if (engine.breaking(c))    std::printf(" [断路侧移]");
                if (engine.rescuing(c))    std::printf(" [远球救援]");
                std::printf("\n");
            }
            std::printf("  对手: lineX=%.0f cx=%.0f cy=%.0f spreadY=%.0f aggr=%+.0f inOurHalf=%d avg=%.0f peak=%.0f maxAppr=%.0f nAppr=%d\n",
                e.lineX, e.centroidX, e.centroidY, e.spreadY, e.aggression, e.inOurHalf, e.avgSpeed, e.peakSpeed, e.maxApproach, e.nApproaching);
            if (lg) {
                std::fprintf(lg, "{\"f\":%ld,\"t\":%.3f,\"zone\":%d,\"form\":%d,\"arch\":%d,\"conf\":%.3f,\"roles\":[%d,%d,%d,%d,%d],\"tgt\":[",
                    fno, t, engine.currentZone(), engine.currentFormation(), arch, e.obsConf, roles[1], roles[2], roles[3], roles[4], roles[5]);
                for (int c = 1; c <= 5; ++c) std::fprintf(lg, "%s[%.1f,%.1f]", c > 1 ? "," : "", tg[c].x, tg[c].y);
                std::fprintf(lg, "],\"cmd\":["); for (int c = 1; c <= 5; ++c) std::fprintf(lg, "%s[%.1f,%.1f]", c > 1 ? "," : "", out[c].left, out[c].right);
                std::fprintf(lg, "],\"recRoles\":[%d,%d,%d,%d,%d]}\n", recRoles[0], recRoles[1], recRoles[2], recRoles[3], recRoles[4]);
            }
            ++fno;
        }
        std::fclose(tf); if (lg) std::fclose(lg);
        std::printf("\n==== replay 完成: %ld 帧 | 角色分歧 %ld | 轮速分歧 %ld(vs录制) ====\n", fno, divRoles, divCmd);
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "league") == 0) {
        // league [参数档] —— 当前参数打全联赛对战矩阵(每风格 10种子×2边×90s=20局)
        // 审查修复(2026-07-18): 曾把返回值当真值——矩阵档静默不挂矩阵(测的是静层
        // 裸跑却宣称"已加载"), 坏档静默跑纯忠实。现: 坏档硬失败, 矩阵档挂矩阵。
        if (argc > 2) {
            int m = loadParamFile(argv[2]);
            if (!m) { std::printf("BAD_PARAMS %s\n", argv[2]); return 1; }
            if (m == 2) { cfg.policyMatrix = true; engine.initialize(cfg); }
            std::printf("※ 参数档 %s 已加载%s\n", argv[2],
                        m == 2 ? "(策略矩阵已挂)" : "");
        }
        std::printf("════ 联赛对战矩阵(每风格 20 局×90s) ════\n");
        double minFit = 1e18; int minK = 0;
        for (int k = 0; k < kLeagueN; ++k) {
            applyLeagueStyle(k);
            for (int i = 0; i < 8; ++i) gArchCount[i] = 0;   // ★每风格重置分类统计(诊断慢层自适应)
            for (int i = 0; i < 8; ++i) gFeatSum[i] = 0; gFeatN = 0;   // 特征累加重置(校准阈值)
            int gf = 0, ga = 0; double fit = 0;
            for (int side = 0; side <= 1; ++side)
                for (int m = 0; m < 10; ++m) {
                    MatchStats s = runMatch(engine, 300 + m, side, 2250, false);
                    gf += s.goalsNew; ga += s.goalsOld; fit += fitness(s);
                }
            long tot = 0; for (int i = 0; i < 5; ++i) tot += gArchCount[i];
            std::printf("  vs %-8s 进球 %3d:%-3d fit=%+8.2f | 判原型%%: 均衡%.0f 全攻%.0f 龟缩%.0f 侧上%.0f 侧下%.0f\n",
                kLeague[k].name, gf, ga, fit,
                100.0*gArchCount[0]/std::max(1L,tot), 100.0*gArchCount[1]/std::max(1L,tot),
                100.0*gArchCount[2]/std::max(1L,tot), 100.0*gArchCount[3]/std::max(1L,tot),
                100.0*gArchCount[4]/std::max(1L,tot));
            double fn = (double)std::max(1L, gFeatN);
            std::printf("            特征均值: cX=%.0f lineX=%.0f cY=%.0f spreadY=%.0f aggr=%.1f inHalf=%.1f avgSpd=%.0f peakSpd=%.0f\n",
                gFeatSum[0]/fn, gFeatSum[7]/fn, gFeatSum[1]/fn, gFeatSum[2]/fn, gFeatSum[3]/fn, gFeatSum[4]/fn, gFeatSum[5]/fn, gFeatSum[6]/fn);
            if (fit < minFit) { minFit = fit; minK = k; }
        }
        applyLeagueStyle(0);
        std::printf("  ── 最差对局: vs %s (maximin=%+.2f) ── 这就是会爆冷的短板\n",
                    kLeague[minK].name, minFit);
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "dataset") == 0) {
        // dataset [每风格场数=6] —— 监督学习数据生产线(标签免费: 风格=真值)。
        // 每 25 帧(1s)从"新队视角的 OpponentModel 特征"里抽一行, 附真实风格标签,
        // 写 tests/match_sim/opp_dataset.csv → train_classifier.py 训极小分类器。
        int nPer = (argc > 2) ? std::atoi(argv[2]) : 6;
        FILE* ds = std::fopen("tests/match_sim/opp_dataset.csv", "w");
        if (!ds) return 1;
        // match 列=全局场次号: 训练脚本按【场】切分/聚合窗口(同场帧强相关,
        // 跨场窗口或按行切分都会泄漏; 此前无此列只能按行段近似, 测试集带边别偏置)。
        std::fprintf(ds, "match,lineX,centroidX,centroidY,spreadY,aggression,inOurHalf,avgSpeed,peakSpeed,label\n");
        long rows = 0, matchIdx = 0;
        for (int k = 0; k < kLeagueN; ++k) {
            applyLeagueStyle(k);
            for (int side = 0; side <= 1; ++side)
                for (int m = 0; m < nPer; ++m, ++matchIdx) {
                    // 手工版 runMatch(简化): 只为驱动世界+每秒采样特征
                    Rng rng(1300 + m);
                    Car* newCars = side == 0 ? gA : gB;
                    Car* oldCars = side == 0 ? gB : gA;
                    placeKickoff(true, rng, 3.0);
                    resetSnapHist();
                    engine.reset(); oldframe::reset();
                    std::array<WheelVelocity, 12> o{};
                    for (int w = 0; w < 50; ++w)
                        engine.step(makeVision(newCars, oldCars, side), o);
                    for (int f = 0; f < 2250; ++f) {
                        engine.step(makeVision(newCars, oldCars, side), o);
                        for (int i = 0; i < 5; ++i) { newCars[i].L = o[i+1].left; newCars[i].R = o[i+1].right; }
                        stepOld(oldCars, newCars, side == 0 ? 1 : 0);
                        for (int i = 0; i < 5; ++i) { integrateCar(gA[i]); integrateCar(gB[i]); }
                        for (int i = 0; i < 5; ++i)
                            for (int j = 0; j < 5; ++j) {
                                if (j > i) { separateCars(gA[i], gA[j]); separateCars(gB[i], gB[j]); }
                                separateCars(gA[i], gB[j]);
                            }
                        for (int i = 0; i < 5; ++i) { ballVsCar(gA[i], 1); ballVsCar(gB[i], 2); }
                        if (integrateBall()) { placeKickoff(true, rng, 3.0); engine.reset(); oldframe::reset(); continue; }
                        if (f > 250 && (f % 25) == 0) {   // 成熟后每秒一行
                            const auto& e = engine.opponentEstimate();
                            std::fprintf(ds, "%ld,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.2f,%.2f,%d\n",
                                matchIdx, e.lineX, e.centroidX, e.centroidY, e.spreadY,
                                e.aggression, e.inOurHalf, e.avgSpeed, e.peakSpeed, k);
                            ++rows;
                        }
                    }
                }
        }
        std::fclose(ds);
        applyLeagueStyle(0);
        std::printf("数据集: %ld 行 × 8特征 → tests/match_sim/opp_dataset.csv\n", rows);
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "selfplay") == 0) {
        // selfplay <参数档A|faithful> <参数档B|faithful> <seed0> <局数n> [帧数]
        // ★新 vs 新(世界模型v2·自博弈, 2026-07-15)★ 双 StrategyEngine 各持一个
        // StrategyCtx(可交换上下文): 每侧 step 前整体换入自己的 58 项跨帧状态,
        // 同进程零污染(tests/ctx_swap 恒等/隔离双测背书)。
        // A 恒守左门, B 恒守右门(B 喂 180°旋转世界, 轮速旋转不变直接用);
        // 开球权按局序交替(消开球先手偏置)。输出 A 视角:
        //   FIT <A适应度和> GFA <A进球> GFB <B进球> KOA <A首触> KOB <B首触>
        // 用途: 名人堂联赛(对手=历史冠军)/镜像对称验收(A=B=faithful 时 GFA≈GFB)。
        if (argc < 6) { std::printf("selfplay <pA|faithful> <pB|faithful> <seed0> <n> [frames]\n"); return 1; }
        int seed0 = std::atoi(argv[4]);
        int n = std::atoi(argv[5]);
        int fr = (argc > 6) ? std::atoi(argv[6]) : 2250;

        // 每侧一套 上下文+引擎+参数。参数注入必须发生在本侧上下文激活期间
        // (g_tun 是注册状态, 随上下文换入换出——这正是"每侧各打各的参数"的机制)。
        StrategyCtx ctxA(1), ctxB(2);
        StrategyEngine engA, engB;
        // 每侧独立配置: 参数注入/矩阵注入都发生在本侧上下文激活期间
        // (g_tun 与 g_policy 均为注册状态, 随上下文换入换出 → 各打各的大脑)。
        ctxA.activate();
        resetTunables();                       // 洗净基线(2026-07-18): 新建上下文
        setPolicyMatrix(PolicyMatrix{});       // 首次激活会继承当前全局——不洗则
                                               // faithful侧变成对面参数的镜像(实锤:
                                               // 历史守门格=候选vs自己, 恒近零)
        int mA = 1;
        if (std::strcmp(argv[2], "faithful") != 0) {
            mA = loadParamFile(argv[2]);
            if (!mA) { std::printf("BAD_PARAMS_A\n"); return 1; }
        }
        GameConfig cfgA = cfg; cfgA.policyMatrix = (mA == 2);
        engA.initialize(cfgA);
        ctxB.activate();
        resetTunables();                       // 同上: B侧洗净再加载
        setPolicyMatrix(PolicyMatrix{});
        int mB = 1;
        if (std::strcmp(argv[3], "faithful") != 0) {
            mB = loadParamFile(argv[3]);
            if (!mB) { std::printf("BAD_PARAMS_B\n"); return 1; }
        }
        GameConfig cfgB = cfg; cfgB.policyMatrix = (mB == 2);
        engB.initialize(cfgB);
        if (std::getenv("FIRA_CTXPROBE")) {   // 合体bug探针(2026-07-18凌晨)
            ctxA.activate();
            std::printf("[PROBE] load后 A: fullbackX=%.2f windup=%d policy=%d\n",
                        tun().fullbackX, tun().windupFrames, (int)policyMatrix().active);
            ctxB.activate();
            std::printf("[PROBE] load后 B: fullbackX=%.2f windup=%d policy=%d\n",
                        tun().fullbackX, tun().windupFrames, (int)policyMatrix().active);
        }

        double fitSum = 0; int gfa = 0, gfb = 0, koa = 0, kob = 0;
        int pkf = 0, pka = 0, gkf = 0, gka = 0, fbn = 0;   // 判罚计数(A 视角)
        // 全守率统计(FIRA_DEFSTAT=1, 仅观测不改行为): 球在A半场(x<110)的帧里,
        // A 车"参与防守"= 在球门侧(x<球x+15) 或 贴球压迫(<25cm)。
        const bool defstat = std::getenv("FIRA_DEFSTAT") != nullptr;
        long dsFrames = 0; double dsPart = 0;
        for (int m = 0; m < n; ++m) {
            Rng rng(static_cast<unsigned>(seed0 + m));
            gJitRng = Rng(static_cast<unsigned>(seed0 + m) * 2246822519u + 3u);   // 抖动流重播种
            bool aKicks = (m % 2 == 0);        // 开球权逐局交替(消先手偏置)
            const bool firstKickA = aKicks;    // 中场易边开球用(规6)
            placeKickoff(aKicks, rng, 3.0);
            ctxA.activate(); engA.reset();
            ctxB.activate(); engB.reset();
            MatchStats st; st.seed = seed0 + m; st.newSide = 0; st.frames = fr;
            bool koOpen = true;
            RefState refSt;                    // 规则裁判(自博弈同样受规则地形约束)
            // 规则6执法状态(与 runMatch 同款; 引擎侧开球回半场逻辑已于 2026-09-22 删除,
            // 此处仿真裁判仍按规则6执法)
            bool koPend = true, koPendA = aKicks; int koViol = 0;
            // 失明窗: 两侧独立日程(各自相机各自跟丢, 更贴真机)
            DropSched dropA(static_cast<unsigned>(seed0 + m) * 7919u + 1u, seed0 + m);
            DropSched dropB(static_cast<unsigned>(seed0 + m) * 7919u + 2u, seed0 + m);
            std::array<WheelVelocity, 12> oa{}, ob{};
            std::deque<std::array<WheelVelocity, 12>> latQA, latQB;   // FIRA_LATENCY
            for (int f = 0; f < fr; ++f) {
                // 中场易边开球(与 runMatch 同款, 规5/规6)
                if (gRefereeOn && f == fr / 2 && f > 0) {
                    placeKickoff(!firstKickA, rng, 3.0);
                    ctxA.activate(); engA.reset();
                    ctxB.activate(); engB.reset();
                    koOpen = true;
                    koPend = true; koPendA = !firstKickA; koViol = 0;
                }
                // 每侧 step 前换入本侧世界(顺序 A 先 B 后, 帧内固定)
                ctxA.activate();
                if (f == 100 && m == 0 && std::getenv("FIRA_CTXPROBE"))
                    std::printf("[PROBE] f100 A: fullbackX=%.2f windup=%d policy=%d\n",
                                tun().fullbackX, tun().windupFrames, (int)policyMatrix().active);
                engA.step(makeVision(gA, gB, 0, dropA.step(f)), oa);
                ctxB.activate();
                if (f == 100 && m == 0 && std::getenv("FIRA_CTXPROBE"))
                    std::printf("[PROBE] f100 B: fullbackX=%.2f windup=%d policy=%d\n",
                                tun().fullbackX, tun().windupFrames, (int)policyMatrix().active);
                engB.step(makeVision(gB, gA, 1, dropB.step(f)), ob);
                std::array<WheelVelocity, 12> aA = oa, aB = ob;
                if (gLatency > 0) {   // 双侧对称延迟(公平世界)
                    latQA.push_back(oa); latQB.push_back(ob);
                    if ((int)latQA.size() > gLatency) { aA = latQA.front(); latQA.pop_front(); } else aA = {};
                    if ((int)latQB.size() > gLatency) { aB = latQB.front(); latQB.pop_front(); } else aB = {};
                }
                if (gDeadband > 0)
                    for (auto* arr : {&aA, &aB})
                        for (auto& w : *arr) {
                            if (std::fabs(w.left)  < gDeadband) w.left  = 0;
                            if (std::fabs(w.right) < gDeadband) w.right = 0;
                        }
                for (int i = 0; i < 5; ++i) {
                    gA[i].L = aA[i+1].left; gA[i].R = aA[i+1].right;
                    gB[i].L = aB[i+1].left; gB[i].R = aB[i+1].right;
                }
                for (int i = 0; i < 5; ++i)
                    for (double w : {gA[i].L, gA[i].R, gB[i].L, gB[i].R})
                        if (!std::isfinite(w) || std::fabs(w) > 500) ++st.badWheel;
                for (int i = 0; i < 5; ++i) { integrateCar(gA[i]); integrateCar(gB[i]); }
                for (int i = 0; i < 5; ++i)
                    for (int j = 0; j < 5; ++j) {
                        if (j > i) { separateCars(gA[i], gA[j]); separateCars(gB[i], gB[j]); }
                        separateCars(gA[i], gB[j]);
                    }
                // 手性公平(2026-07-17夜): 接触顺序按帧奇偶交替——固定A先B后时,
                // 后处理者覆盖推球效果, 50/50争球系统性偏B(镜像KOA104:KOB131实锤)。
                // 仅修自博弈(不换边故偏置不对消); eval-one换边40局自然对消不改(保金标)。
                if (f % 2 == 0) { for (int i = 0; i < 5; ++i) { ballVsCar(gA[i], 1); ballVsCar(gB[i], 2); } }
                else            { for (int i = 0; i < 5; ++i) { ballVsCar(gB[i], 2); ballVsCar(gA[i], 1); } }
                int goal = integrateBall();
                if (defstat && gBall.x < 110.0) {             // 全守率采样(观测层)
                    ++dsFrames;
                    int part = 0;
                    for (int i = 0; i < 5; ++i) {
                        double dx = gA[i].x - gBall.x, dy = gA[i].y - gBall.y;
                        if (gA[i].x < gBall.x + 15.0 || dx * dx + dy * dy < 625.0) ++part;
                    }
                    dsPart += part;
                }
                // 规则裁判(A 视角计数; 判罚后双方引擎各在本侧上下文里复位)
                if (!goal && gRefereeOn) {
                    RefVerdict rv = refereeCheck(refSt);
                    if (rv.type) {
                        if      (rv.type == 1) (rv.aBenefits ? st.pkFor : st.pkAg)++;
                        else if (rv.type == 2) (rv.aBenefits ? st.gkFor : st.gkAg)++;
                        else                   st.fbCnt++;
                        refPlace(rv, rng);
                        refSt = RefState{};
                        ctxA.activate(); engA.reset();
                        ctxB.activate(); engB.reset();
                        koOpen = false;
                        koPend = false;      // 定位球重开非开球
                    }
                }
                // 规则6执法(自博弈): 逻辑与 runMatch 同款
                if (gRefereeOn && koPend && !goal) {
                    int kicker = koPendA ? 1 : 2;
                    if (gLastTouch == 3 - kicker) {
                        koPend = false;
                    } else if (gLastTouch == kicker) {
                        bool backOwn = koPendA ? (gBall.x < 107.0) : (gBall.x > 113.0);
                        bool intoOpp = koPendA ? (gBall.x > 113.0) : (gBall.x < 107.0);
                        if (backOwn) { koPend = false; koViol = 0; }
                        else if (intoOpp) {
                            ++koViol;
                            bool nextA = (koViol >= 2) ? !koPendA : koPendA;
                            if (koViol >= 2) koViol = 0;
                            placeKickoff(nextA, rng, 3.0);
                            ctxA.activate(); engA.reset();
                            ctxB.activate(); engB.reset();
                            koOpen = true;
                            koPend = true; koPendA = nextA;
                        }
                    }
                }
                if (gLastTouch) {
                    bool isA = (gLastTouch == 1);
                    (isA ? st.possNew : st.possOld)++;
                    if (koOpen) { koOpen = false; (isA ? koa : kob)++; }
                }
                if (gBall.x > 110) st.terrNew++;
                if (gBall.x < 73.3) st.ownThirdNew++;
                if (gBall.x > 146.7) st.ownThirdOld++;
                if (goal) {
                    if (goal == 1) { st.goalsNew++; ++gfa; }
                    else           { st.goalsOld++; ++gfb; }
                    aKicks = (goal != 1);      // 被进球方开球(与 runMatch 同规)
                    placeKickoff(aKicks, rng, 3.0);
                    ctxA.activate(); engA.reset();
                    ctxB.activate(); engB.reset();
                    koOpen = true;
                    koPend = true; koPendA = aKicks; koViol = 0;   // 规则6重新武装
                }
            }
            fitSum += fitness(st);
            pkf += st.pkFor; pka += st.pkAg; gkf += st.gkFor; gka += st.gkAg; fbn += st.fbCnt;
        }
        if (defstat && dsFrames) {
            std::printf("DEFSTAT 我半场帧 %ld  平均参与防守 %.2f/5\n",
                        dsFrames, dsPart / dsFrames);
        }
        std::printf("FIT %.4f GFA %d GFB %d KOA %d KOB %d PKF %d PKA %d GKF %d GKA %d FB %d\n",
                    fitSum, gfa, gfb, koa, kob, pkf, pka, gkf, gka, fbn);
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "eval-unstick") == 0) {
        // eval-unstick <风格k> <seed0> <局数n> [帧数] —— 互撞解锁 A/B 的"开"侧
        // (关侧=eval-one faithful 同参)。输出多带 UNSTICK 触发计数: 仿真里
        // separateCars 每帧弹开重叠, 预期触发≈0, FIT 应与 faithful 逐位/近位一致
        // ——证明无误触发副作用; 真收益在真车(物理锁死场景)。
        if (argc < 5) { std::printf("eval-unstick <k> <seed0> <n> [frames]\n"); return 1; }
        int K = std::atoi(argv[2]), seed0 = std::atoi(argv[3]), n = std::atoi(argv[4]);
        int fr = (argc > 5) ? std::atoi(argv[5]) : 2250;
        if (K < 0 || K >= kLeagueNAll) { std::printf("BAD_STYLE\n"); return 1; }
        cfg.mutualUnstick = true;
        engine.initialize(cfg);
        applyLeagueStyle(K);
        double fit = 0; int gf = 0, ga = 0;
        for (int side = 0; side <= 1; ++side)
            for (int m = 0; m < n; ++m) {
                MatchStats s = runMatch(engine, seed0 + m, side, fr, false);
                fit += fitness(s); gf += s.goalsNew; ga += s.goalsOld;
            }
        std::printf("FIT %.4f GF %d GA %d UNSTICK %d\n", fit, gf, ga, engine.unstickCount());
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "eval-one") == 0) {
        // eval-one <参数档|faithful> <风格k> <seed0> <局数n> <帧数> [部署原型idx]
        // ★原子评估(每评估一进程)★ 根治进程内跨场泄漏: 旧引擎有函数级 static
        // (bestManager ii/robotchar, EndProcess time 等), oldframe::reset() 重建对象
        // 清不掉 → 同进程内后场比赛依赖历史(同基因两次 verify 结果不同, 实锤)。
        // 进程隔离保证每次评估从洁净宇宙开始; 由外部驱动器(evolve_driver.py)并行调度。
        // 输出单行: FIT <fitness> GF <进球> GA <失球>
        //
        // [部署原型idx](第7参, 0-4=Balanced/AllOut/Turtle/WingUp/WingDown):
        // ★train=deploy★ 给出时不做全时注入, 而是把参数档注册到该原型并开自适应
        // ——评估条件与实战部署完全一致(感知门控+进攻相位门)。依据: 2026-07-15
        // 终验实锤全时进化的龟缩克星决赛+83.6, 部署路径却-11.7(训练赢在防守基因,
        // 部署的进攻相位门恰好把防守相位扔回忠实)。
        if (argc < 6) { std::printf("eval-one <params|faithful|adaptive> <k> <seed0> <n> <frames> [deployArch]\n"); return 1; }
        int pmEval = 0;   // 参数档类型(0=无/1=静态/2=矩阵): deployArch 互斥守卫用
        if (std::strcmp(argv[2], "adaptive") == 0) {
            // 世界决策模型全链路: 感知(OpponentModel)→查库(原型专家档)→执行。
            // 基底=忠实; 感知到"龟缩"原型时切龟缩克星档(联赛进化产出)。
            if (!loadParamFile("tests/match_sim/profile_turtle.ini")) {
                std::printf("NO_TURTLE_PROFILE\n"); return 1;
            }
            Tunables turtle = tun();
            resetTunables();
            engine.setArchetypeProfile(OppArchetype::Turtle, turtle);
            // 高压(AllOut)/侧翼(Wing) 档可选注册(与 MainWindow 加载行为对齐):
            // 缺文件不报错, 该原型回落忠实。
            if (loadParamFile("tests/match_sim/profile_allout.ini")) {
                Tunables allout = tun();
                resetTunables();
                engine.setArchetypeProfile(OppArchetype::AllOut, allout);
            }
            if (loadParamFile("tests/match_sim/profile_wing.ini")) {
                Tunables wing = tun();
                resetTunables();
                engine.setArchetypeProfile(OppArchetype::WingUp,   wing);
                engine.setArchetypeProfile(OppArchetype::WingDown, wing);
            }
            // 重建 config 开启自适应(engine.initialize 已拷走旧 config)
            cfg.adaptiveProfiles = true;
            engine.initialize(cfg);
        } else if (std::strcmp(argv[2], "faithful") != 0) {
            pmEval = loadParamFile(argv[2]);
            if (!pmEval) { std::printf("BAD_PARAMS\n"); return 1; }
            if (pmEval == 2) {                   // 条件化策略矩阵档: 开矩阵模式
                cfg.policyMatrix = true;
                engine.initialize(cfg);
            }
        }
        // train=deploy: 第7参给出 → 撤销全时注入, 改注册到指定原型+开自适应
        if (argc > 7 && std::strcmp(argv[2], "faithful") != 0 &&
            std::strcmp(argv[2], "adaptive") != 0) {
            if (pmEval == 2) {
                // 审查修复: 矩阵+自适应双开=灾难组合——档位换挡每帧 setTunables/
                // resetTunables 反复改写静层快照, 矩阵基线随之翻覆
                std::printf("BAD_COMBO 矩阵档不支持部署原型模式(第7参)\n"); return 1;
            }
            int arch = std::atoi(argv[7]);
            if (arch < 0 || arch >= kOppArchetypeCount) { std::printf("BAD_ARCH\n"); return 1; }
            Tunables cand = tun();
            resetTunables();
            engine.setArchetypeProfile((OppArchetype)arch, cand);
            cfg.adaptiveProfiles = true;
            engine.initialize(cfg);
        }
        int K = std::atoi(argv[3]);
        int seed0 = std::atoi(argv[4]);
        int n = std::atoi(argv[5]);
        int fr = (argc > 6) ? std::atoi(argv[6]) : 2250;
        if (K < 0 || K >= kLeagueNAll) { std::printf("BAD_STYLE\n"); return 1; }
        applyLeagueStyle(K);
        double fit = 0; int gf = 0, ga = 0;
        int sPkF = 0, sPkA = 0, sGkF = 0, sGkA = 0, sFb = 0;   // 判罚计数(新队视角)
        // 诊断输出(2026-07-19, 纯增量追加, 不改任何决策/判罚逻辑): 控球率/领地率/
        // 门口带进攻威胁——net-goal fitness 之外的可读诊断量, 供参数搜索时人工核对
        // "进攻强度"用, 不作为选拔依据(选拔仍只看 FIT, 防重蹈 r5 综合分覆辙)。
        long sPossNew = 0, sPossOld = 0, sTerrNew = 0, sFrames = 0;
        int  sMouthNew = 0, sMouthOld = 0;
        for (int side = 0; side <= 1; ++side)
            for (int m = 0; m < n; ++m) {
                MatchStats s = runMatch(engine, seed0 + m, side, fr, false);
                fit += fitness(s); gf += s.goalsNew; ga += s.goalsOld;
                sPkF += s.pkFor; sPkA += s.pkAg; sGkF += s.gkFor; sGkA += s.gkAg; sFb += s.fbCnt;
                sPossNew += s.possNew; sPossOld += s.possOld; sTerrNew += s.terrNew;
                sMouthNew += s.mouthNew; sMouthOld += s.mouthOld; sFrames += s.frames;
                gOwnGoalsNewSum += s.ownGoalsNew;   // 乌龙(诊断)
            }
        long tot = 0; for (int i = 0; i < 5; ++i) tot += gArchCount[i];
        double possPct = 100.0 * sPossNew / std::max(1L, sPossNew + sPossOld);
        double terrPct = 100.0 * sTerrNew / std::max(1L, sFrames);
        std::printf("FIT %.4f GF %d GA %d PKF %d PKA %d GKF %d GKA %d FB %d "
                    "POSS %.1f%% TERR %.1f%% MOUTH %d:%d "
                    "ARCH 均衡%.0f%% 高压%.0f%% 龟缩%.0f%% 上%.0f%% 下%.0f%%\n",
            fit, gf, ga, sPkF, sPkA, sGkF, sGkA, sFb, possPct, terrPct, sMouthNew, sMouthOld,
            100.0*gArchCount[0]/std::max(1L,tot), 100.0*gArchCount[1]/std::max(1L,tot),
            100.0*gArchCount[2]/std::max(1L,tot), 100.0*gArchCount[3]/std::max(1L,tot),
            100.0*gArchCount[4]/std::max(1L,tot));
        if (std::getenv("FIRA_JAMLOG")) {
            std::printf("JAM %ld EDGE %ld | 卡死角色对:", gJamN, gEdgeN);
            for (auto& kv : gJamRoles) std::printf(" %s×%d", kv.first.c_str(), kv.second);
            std::printf("\n");
            std::printf("OWNGOAL %ld\n", gOwnGoalsNewSum);
            std::printf("ROLE 切换 %ld 翻回 %ld 帧 %ld\n", gRoleChg, gFlipBack, gRoleFrames);
            std::printf("FLIPS"); for (auto& kv : gFlipPairs) std::printf(" %s=%ld", kv.first.c_str(), kv.second); std::printf("\n");
            std::printf("FBPOS 球在门前帧%ld | 32在场%.0f%% 均x=%.1f 在球后%.0f%% | 33在场%.0f%% 均x=%.1f 在球后%.0f%% | 32-33间距%.1f\n",
                gFbFrames, 100.0 * gFb32n / std::max(1L, gFbFrames), gFb32x / std::max(1L, gFb32n),
                100.0 * gFb32behind / std::max(1L, gFb32n), 100.0 * gFb33n / std::max(1L, gFbFrames),
                gFb33x / std::max(1L, gFb33n), 100.0 * gFb33behind / std::max(1L, gFb33n),
                gFbSep / std::max(1L, gFbSepN));
            std::printf("FBMOVE 后卫在门前危险时刻 平均每帧移动%.2fcm 仍在跑位(>0.8cm/帧)占%.0f%%\n",
                gFbSpeed / std::max(1L, gFbSpeedN), 100.0 * gFbMoving / std::max(1L, gFbSpeedN));
            std::printf("BOXHIST 新:"); for (long v : gBoxHistN) std::printf(" %ld", v);
            std::printf(" | 旧:"); for (long v : gBoxHistO) std::printf(" %ld", v); std::printf("\n");
        }
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "evolve-vs") == 0) {
        // evolve-vs <风格k> [代数=5] [种群=8] —— 单风格特化专家进化。
        // 世界决策模型的"数据库"生产线: 每风格产一个专家档 profiles/style<k>.ini,
        // 运行时由 OpponentModel 感知原型后查表切换(自适应 > 任何静态参数)。
        int K   = (argc > 2) ? std::atoi(argv[2]) : 3;
        int GEN = (argc > 3) ? std::atoi(argv[3]) : 5;
        int POP = (argc > 4) ? std::atoi(argv[4]) : 8;
        if (K < 0 || K >= kLeagueNAll) { std::printf("风格号 0..%d\n", kLeagueNAll - 1); return 1; }
        auto evalVs = [&](const Genome& gm, int seed0) {
            gm.apply();
            applyLeagueStyle(K);
            double fit = 0;
            for (int side = 0; side <= 1; ++side)
                for (int m = 0; m < 4; ++m)
                    fit += fitness(runMatch(engine, seed0 + m, side, 2250, false));
            return fit;
        };
        std::printf("════ 特化专家进化 vs %s: %d 代 × %d 种群(16局/候选) ════\n",
                    kLeague[K].name, GEN, POP);
        Rng grng(9000 + K);
        std::vector<Genome> pop;
        pop.push_back(Genome::faithful());
        for (int i = 1; i < POP; ++i) pop.push_back(Genome::faithful().mutated(grng, 1.0));
        Genome best = pop[0]; double bestVal = -1e18;
        for (int gen = 0; gen < GEN; ++gen) {
            std::vector<std::pair<double, int>> ranked;
            for (int i = 0; i < POP; ++i)
                ranked.push_back({evalVs(pop[i], 500), i});
            std::sort(ranked.begin(), ranked.end(),
                      [](auto& a, auto& b){ return a.first > b.first; });
            double valFit = evalVs(pop[ranked[0].second], 700);
            if (valFit > bestVal) { bestVal = valFit; best = pop[ranked[0].second]; }
            std::printf("  G%d 冠军 #%d 训练=%+.2f 验证=%+.2f (历史最佳·验证 %+.2f)\n",
                        gen, ranked[0].second, ranked[0].first, valFit, bestVal);
            std::vector<Genome> next;
            next.push_back(pop[ranked[0].second]);
            next.push_back(pop[ranked[1].second]);
            double sigma = 1.0 * std::pow(0.7, gen);
            while ((int)next.size() < POP)
                next.push_back(next[grng.uni(0, 1) < 0.5 ? 0 : 1].mutated(grng, sigma));
            pop = next;
        }
        // 决赛: 专家 vs 基线, 只打该风格(6局×180s)
        std::printf("\n════ 决赛 vs %s(各 6 局×180s) ════\n", kLeague[K].name);
        auto verifyVs = [&](const Genome& gm, const char* name) {
            gm.apply(); applyLeagueStyle(K);
            int gf = 0, ga = 0; double fit = 0;
            for (int side = 0; side <= 1; ++side)
                for (int m = 0; m < 3; ++m) {
                    MatchStats s = runMatch(engine, 900 + m, side, FRAMES, false);
                    gf += s.goalsNew; ga += s.goalsOld; fit += fitness(s);
                }
            std::printf("%-8s 进球 %d:%d  fit=%+.2f\n", name, gf, ga, fit);
            return fit;
        };
        double fb = verifyVs(Genome::faithful(), "基线");
        double fc = verifyVs(best, "专家");
        applyLeagueStyle(0);
        char pf[64]; std::snprintf(pf, sizeof pf, "tests/match_sim/profile_style%d.ini", K);
        FILE* bf = std::fopen(pf, "w");
        if (bf) {
            std::fprintf(bf, "endVXishu=%.4f\nwindupFrames=%.0f\nshootLoops=%.0f\n"
                             "approachGain=%.4f\nfullbackSpeed=%.2f\ngoalieSpeed=%.2f\n"
                             "goalieMoveSpeed=%.2f\nvsStyle=%d\nfinalsGain=%.2f\n",
                best.g[0], best.g[1], best.g[2], best.g[3], best.g[4], best.g[5],
                best.g[6], K, fc - fb);
            std::fclose(bf);
            std::printf("专家档已写 %s (决赛净增益 %+.2f%s)\n", pf, fc - fb,
                        fc > fb ? " ✓专家有效" : " ✗未胜过基线,勿入库");
        }
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "evolve-league") == 0) {
        // evolve-league [代数=5] [种群=8] —— maximin 进化: 适应度=对全联赛的【最差】
        // 风格成绩(每风格 2种子×2边×90s=4局, 5风格=20局/候选)。冠军必须无短板。
        int GEN = (argc > 2) ? std::atoi(argv[2]) : 5;
        int POP = (argc > 3) ? std::atoi(argv[3]) : 8;
        auto evalMaximin = [&](const Genome& gm, int seed0) {
            gm.apply();
            double worst = 1e18; int worstK = 0;
            for (int k = 0; k < kLeagueN; ++k) {
                applyLeagueStyle(k);
                double fit = 0;
                for (int side = 0; side <= 1; ++side)
                    for (int m = 0; m < 2; ++m)
                        fit += fitness(runMatch(engine, seed0 + m, side, 2250, false));
                if (fit < worst) { worst = fit; worstK = k; }
            }
            applyLeagueStyle(0);
            return std::pair<double, int>(worst, worstK);
        };
        std::printf("════ 联赛 maximin 进化: %d 代 × %d 种群 × 5 风格(20局/候选) ════\n", GEN, POP);
        Rng grng(4242);
        std::vector<Genome> pop;
        pop.push_back(Genome::faithful());
        for (int i = 1; i < POP; ++i) pop.push_back(Genome::faithful().mutated(grng, 1.0));
        Genome best = pop[0]; double bestVal = -1e18;
        for (int gen = 0; gen < GEN; ++gen) {
            std::vector<std::pair<double, int>> ranked;
            for (int i = 0; i < POP; ++i) {
                auto [worst, wk] = evalMaximin(pop[i], 500);
                ranked.push_back({worst, i});
                std::printf("  G%d #%d maximin=%+8.2f (短板=vs%s) [蓄%.2f 帧%.0f 环%.0f 近%.2f 卫%.0f 门%.0f/%.0f]\n",
                    gen, i, worst, kLeague[wk].name,
                    pop[i].g[0], pop[i].g[1], pop[i].g[2], pop[i].g[3],
                    pop[i].g[4], pop[i].g[5], pop[i].g[6]);
            }
            std::sort(ranked.begin(), ranked.end(),
                      [](auto& a, auto& b){ return a.first > b.first; });
            auto [valW, valK] = evalMaximin(pop[ranked[0].second], 700);   // 验证池
            if (valW > bestVal) { bestVal = valW; best = pop[ranked[0].second]; }
            std::printf("  ── G%d 冠军 #%d 训练maximin=%+.2f 验证=%+.2f(短板vs%s) 历史最佳=%+.2f ──\n",
                        gen, ranked[0].second, ranked[0].first, valW, kLeague[valK].name, bestVal);
            std::vector<Genome> next;
            next.push_back(pop[ranked[0].second]);
            next.push_back(pop[ranked[1].second]);
            double sigma = 1.0 * std::pow(0.7, gen);
            while ((int)next.size() < POP)
                next.push_back(next[grng.uni(0, 1) < 0.5 ? 0 : 1].mutated(grng, sigma));
            pop = next;
        }
        // 决赛: 基线 vs 联赛冠军 —— 全风格矩阵(每风格 3种子×2边×180s)
        std::printf("\n════ 决赛·全联赛矩阵(每风格 6 局×180s) ════\n");
        auto matrix = [&](const Genome& gm, const char* name) {
            gm.apply();
            double minFit = 1e18; int minK = 0; int TG = 0, TA = 0;
            std::printf("%-10s", name);
            for (int k = 0; k < kLeagueN; ++k) {
                applyLeagueStyle(k);
                int gf = 0, ga = 0; double fit = 0;
                for (int side = 0; side <= 1; ++side)
                    for (int m = 0; m < 3; ++m) {
                        MatchStats s = runMatch(engine, 900 + m, side, FRAMES, false);
                        gf += s.goalsNew; ga += s.goalsOld; fit += fitness(s);
                    }
                TG += gf; TA += ga;
                std::printf("  vs%s %d:%d", kLeague[k].name, gf, ga);
                if (fit < minFit) { minFit = fit; minK = k; }
            }
            applyLeagueStyle(0);
            std::printf("  | 总 %d:%d 短板=vs%s(%+.1f)\n", TG, TA, kLeague[minK].name, minFit);
        };
        matrix(Genome::faithful(), "基线");
        matrix(best, "联赛冠军");
        FILE* bf = std::fopen("tests/match_sim/league_champion.txt", "w");
        if (bf) {
            std::fprintf(bf, "endVXishu=%.4f\nwindupFrames=%.0f\nshootLoops=%.0f\n"
                             "approachGain=%.4f\nfullbackSpeed=%.2f\ngoalieSpeed=%.2f\n"
                             "goalieMoveSpeed=%.2f\nmaximin=%.3f\n",
                best.g[0], best.g[1], best.g[2], best.g[3], best.g[4], best.g[5],
                best.g[6], bestVal);
            std::fclose(bf);
            std::printf("联赛冠军已写 tests/match_sim/league_champion.txt\n");
        }
        return 0;
    }

    if (evolve) {
        // evolve [代数=5] [种群=6]  —— 每候选 4 场(2种子×2边×90s) 评估
        int GEN = (argc > 2) ? std::atoi(argv[2]) : 5;
        int POP = (argc > 3) ? std::atoi(argv[3]) : 6;
        const int EF = 2250;                       // 90s/场, 提速
        // ★train/val 分池★ 实验教训(run2): 只用固定 6 局训练池选历史最佳 → 背题
        // 过拟合(训练分+38, 独立决赛 8:26 惨败基线 15:19)。现: 选择用训练池(500..),
        // 但"历史最佳"由每代冠军在【验证池】(700..)上的成绩决定——背题的冠军过不了验证。
        auto evalPool = [&](const Genome& gm, int seed0) {
            gm.apply();
            double fit = 0; MatchStats agg{};
            for (int side = 0; side <= 1; ++side)
                for (int m = 0; m < 10; ++m) {   // ★20局/评估(10种子×2边): 实测噪声±30需此量级压制
                    MatchStats s = runMatch(engine, seed0 + m, side, EF, false);
                    fit += fitness(s);
                    agg.goalsNew += s.goalsNew; agg.goalsOld += s.goalsOld;
                    agg.ownThirdNew += s.ownThirdNew; agg.frames += s.frames;
                }
            return std::pair<double, MatchStats>(fit, agg);
        };
        auto eval = [&](const Genome& gm, int) { return evalPool(gm, 500); };   // 训练池

        std::printf("════ 进化自博弈: %d 代 × 种群 %d (陪练=旧版, 基因=Tunables 7维) ════\n", GEN, POP);
        Rng grng(777);
        std::vector<Genome> pop;
        pop.push_back(Genome::faithful());                    // 精英0: 忠实基线
        for (int i = 1; i < POP; ++i) pop.push_back(Genome::faithful().mutated(grng, 1.0));

        Genome best = pop[0]; double bestFit = -1e18;
        for (int gen = 0; gen < GEN; ++gen) {
            std::vector<std::pair<double, int>> ranked;
            for (int i = 0; i < POP; ++i) {
                auto [fit, agg] = eval(pop[i], gen);
                ranked.push_back({fit, i});
                std::printf("  G%d #%d fit=%+7.2f  进球 %d:%d  滞留%4.1f%%  [蓄%.2f 帧%.0f 环%.0f 近%.2f 卫%.0f 门%.0f/%.0f]\n",
                    gen, i, fit, agg.goalsNew, agg.goalsOld,
                    100.0 * agg.ownThirdNew / std::max(1, agg.frames),
                    pop[i].g[0], pop[i].g[1], pop[i].g[2], pop[i].g[3], pop[i].g[4], pop[i].g[5], pop[i].g[6]);
            }
            std::sort(ranked.begin(), ranked.end(),
                      [](auto& a, auto& b){ return a.first > b.first; });
            // 代冠军过【验证池】(独立种子)——历史最佳按验证分记, 防背题
            auto [valFit, valAgg] = evalPool(pop[ranked[0].second], 700);
            if (valFit > bestFit) { bestFit = valFit; best = pop[ranked[0].second]; }
            std::printf("  ── G%d 冠军 #%d 训练=%+.2f 验证=%+.2f (历史最佳·验证 %+.2f) ──\n",
                        gen, ranked[0].second, ranked[0].first, valFit, bestFit);
            // (μ+λ): 保留前2, 其余由前2变异生成(σ 逐代退火)
            std::vector<Genome> next;
            next.push_back(pop[ranked[0].second]);
            next.push_back(pop[ranked[1].second]);
            double sigma = 1.0 * std::pow(0.7, gen);
            while ((int)next.size() < POP)
                next.push_back(next[grng.uni(0, 1) < 0.5 ? 0 : 1].mutated(grng, sigma));
            pop = next;
        }
        // 决赛: 历史最佳 vs 忠实基线, 各 20 场正式赛制复验
        std::printf("\n════ 决赛复验(各 10 场×2 边×180s) ════\n");
        auto verify = [&](const Genome& gm, const char* name) {
            gm.apply();
            MatchStats t{};
            for (int side = 0; side <= 1; ++side)
                for (int m = 0; m < 10; ++m) {
                    MatchStats s = runMatch(engine, 900 + m, side, FRAMES, false);
                    t.goalsNew += s.goalsNew; t.goalsOld += s.goalsOld;
                    t.ownGoalsNew += s.ownGoalsNew;
                    t.mouthNew += s.mouthNew; t.mouthOld += s.mouthOld;
                    t.ownThirdNew += s.ownThirdNew; t.thrashNew += s.thrashNew;
                    t.stuckNew += s.stuckNew; t.frames += s.frames;
                }
            std::printf("%-8s 进球 %d:%d  乌龙%d  门口带 %d/%d  滞留%4.1f%%  抖动%d 卡死%d\n",
                name, t.goalsNew, t.goalsOld, t.ownGoalsNew, t.mouthNew, t.mouthOld,
                100.0 * t.ownThirdNew / std::max(1, t.frames), t.thrashNew, t.stuckNew);
        };
        verify(Genome::faithful(), "基线");
        verify(best, "进化最佳");
        FILE* bf = std::fopen("tests/match_sim/best_params.txt", "w");
        if (bf) {
            std::fprintf(bf, "endVXishu=%.4f\nwindupFrames=%.0f\nshootLoops=%.0f\n"
                             "approachGain=%.4f\nfullbackSpeed=%.2f\ngoalieSpeed=%.2f\n"
                             "goalieMoveSpeed=%.2f\nfitness=%.3f\n",
                best.g[0], best.g[1], best.g[2], best.g[3], best.g[4], best.g[5],
                best.g[6], bestFit);
            std::fclose(bf);
            std::printf("最佳参数已写 tests/match_sim/best_params.txt (上真车前须实测复验!)\n");
        }
        return 0;
    }

    if (argc > 1 && std::strcmp(argv[1], "setpiece") == 0) {
        // 定位球演示: match_sim.exe setpiece <0-4> [seed] [frames]
        // 0=普通 1=点球 2=门球 3=任意球 4=争球。新队(左)执行进攻, 旧队防守;
        // 打完出球权后自动转普通开球。回放写 replay_data.js。
        int m    = (argc > 2) ? std::atoi(argv[2]) : 1;
        int seed = (argc > 3) ? std::atoi(argv[3]) : 7;
        int fr   = (argc > 4) ? std::atoi(argv[4]) : 1125;   // 45s
        if (m < 0 || m > 4) { std::printf("BAD_MODE\n"); return 1; }
        static const char* MN[] = {"普通", "点球", "门球", "任意球", "争球"};
        cfg.startMode  = static_cast<StartMode>(m);
        cfg.startState = StartState::Attack;
        if (argc > 5 && std::strcmp(argv[5], "faithful") != 0) {   // 可选参数档(测champion点球)
            int pm = loadParamFile(argv[5]);
            if (!pm) { std::printf("BAD_PARAMS %s\n", argv[5]); return 1; }
            if (pm == 2) cfg.policyMatrix = true;
            std::printf("※ 参数档 %s 已加载%s\n", argv[5], pm == 2 ? "(矩阵)" : "");
        }
        engine.initialize(cfg);
        oldframe::setStartConfig(m, 1);          // 旧队进入同模式防守
        MatchStats s = runMatch(engine, seed, 0, fr,
                                /*writeReplay*/true, /*spMode*/m, &cfg);
        std::printf("定位球演示[%s·我攻]: 新 %d : %d 旧 | 控球 %.0f%% | 回放已写\n",
            MN[m], s.goalsNew, s.goalsOld,
            100.0 * s.possNew / std::max(1L, s.possNew + s.possOld));
        return 0;
    }

    if (!batch) {
        // 单场回放: match_sim.exe [single [adaptive|faithful|<参数档>] [seed] [风格k]]
        // adaptive = 世界模型档位表链路; <参数档> = Tunables 或策略矩阵档(policy=1,
        // 2026-07-16: 冠军演示用——矩阵模式回放, HUD 照常显示感知原型);
        // 默认 faithful。规则裁判默认在场。
        bool adap = false; int seed = 1;
        const char* pfile = nullptr;
        if (argc > 1 && std::strcmp(argv[1], "single") == 0) {
            adap   = (argc > 2 && std::strcmp(argv[2], "adaptive") == 0);
            if (argc > 2 && !adap && std::strcmp(argv[2], "faithful") != 0)
                pfile = argv[2];
            if (argc > 3) seed = std::atoi(argv[3]);
            if (argc > 4) applyLeagueStyle(std::atoi(argv[4]));
        }
        if (pfile) {
            int m = loadParamFile(pfile);
            if (!m) { std::printf("BAD_PARAMS %s\n", pfile); return 1; }
            if (m == 2) { cfg.policyMatrix = true; engine.initialize(cfg); }
        }
        if (adap) {
            if (!loadParamFile("tests/match_sim/profile_turtle.ini")) {
                std::printf("NO_TURTLE_PROFILE\n"); return 1;
            }
            Tunables turtle = tun();
            resetTunables();
            engine.setArchetypeProfile(OppArchetype::Turtle, turtle);
            cfg.adaptiveProfiles = true;
            engine.initialize(cfg);
        }
        MatchStats s = runMatch(engine, seed, 0, FRAMES, true);
        std::printf("单场(新左·%s): 新 %d : %d 旧 | 控球 %.0f%% | 领地 %.0f%% | "
                    "判罚 PK%d:%d GK%d:%d FB%d | 回放已写\n",
            pfile ? pfile : (adap ? "世界模型" : "原版"),
            s.goalsNew, s.goalsOld,
            100.0 * s.possNew / std::max(1L, s.possNew + s.possOld),
            100.0 * s.terrNew / s.frames,
            s.pkFor, s.pkAg, s.gkFor, s.gkAg, s.fbCnt);
        std::printf("回放: tests/match_sim/replay.html\n");
        return 0;
    }

    FILE* csv = std::fopen("tests/match_sim/stats.csv", "w");
    std::fprintf(csv, "seed,newSide,goalsNew,goalsOld,ownGoalsNew,ownGoalsOld,"
        "possNew,possOld,terrNew,mouthNew,mouthOld,ownThirdNew,ownThirdOld,"
        "maxOwnSpanNew,maxOwnSpanOld,koWonNew,koWonOld,stuckNew,thrashNew,deadlock,badWheel\n");

    MatchStats tot{}; int totKO = 0;
    std::vector<MatchStats> all;
    for (int side = 0; side <= 1; ++side)
        for (int m = 0; m < nMatch; ++m) {
            MatchStats s = runMatch(engine, 100 + m, side, FRAMES,
                                    side == 0 && m == 0);
            all.push_back(s);
            std::fprintf(csv, "%d,%d,%d,%d,%d,%d,%ld,%ld,%ld,%d,%d,%ld,%ld,%d,%d,%d,%d,%d,%d,%d,%d\n",
                s.seed, s.newSide, s.goalsNew, s.goalsOld, s.ownGoalsNew, s.ownGoalsOld,
                s.possNew, s.possOld, s.terrNew, s.mouthNew, s.mouthOld,
                s.ownThirdNew, s.ownThirdOld, s.maxOwnSpanNew, s.maxOwnSpanOld,
                s.koWonNew, s.koWonOld, s.stuckNew, s.thrashNew, s.deadlock, s.badWheel);
            tot.goalsNew += s.goalsNew; tot.goalsOld += s.goalsOld;
            tot.ownGoalsNew += s.ownGoalsNew; tot.ownGoalsOld += s.ownGoalsOld;
            tot.possNew += s.possNew; tot.possOld += s.possOld;
            tot.terrNew += s.terrNew;
            tot.mouthNew += s.mouthNew; tot.mouthOld += s.mouthOld;
            tot.ownThirdNew += s.ownThirdNew; tot.ownThirdOld += s.ownThirdOld;
            tot.maxOwnSpanNew = std::max(tot.maxOwnSpanNew, s.maxOwnSpanNew);
            tot.maxOwnSpanOld = std::max(tot.maxOwnSpanOld, s.maxOwnSpanOld);
            tot.koWonNew += s.koWonNew; tot.koWonOld += s.koWonOld; totKO += s.koWonNew + s.koWonOld;
            tot.stuckNew += s.stuckNew; tot.thrashNew += s.thrashNew;
            tot.deadlock += s.deadlock; tot.badWheel += s.badWheel;
            std::printf("[side=%d seed=%d] 新 %d:%d 旧  控球%.0f%%  领地%.0f%%  后场滞留 新%.0fs(峰%.1fs)/旧%.0fs(峰%.1fs)  卡死%d 抖动%d\n",
                side, s.seed, s.goalsNew, s.goalsOld,
                100.0 * s.possNew / std::max(1L, s.possNew + s.possOld),
                100.0 * s.terrNew / s.frames,
                s.ownThirdNew * DT, s.maxOwnSpanNew * DT,
                s.ownThirdOld * DT, s.maxOwnSpanOld * DT,
                s.stuckNew, s.thrashNew);
        }
    std::fclose(csv);

    long totalFrames = static_cast<long>(FRAMES) * nMatch * 2;
    std::printf("\n════════ 批量汇总 (%d 场 × 180s, 新队左右各半) ════════\n", nMatch * 2);
    std::printf("总比分       新 %d : %d 旧   (乌龙: 新送%d 旧送%d)\n",
        tot.goalsNew, tot.goalsOld, tot.ownGoalsNew, tot.ownGoalsOld);
    std::printf("控球率       新 %.1f%%  (最后触球时间份额)\n",
        100.0 * tot.possNew / std::max(1L, tot.possNew + tot.possOld));
    std::printf("领地率       新 %.1f%%  (球在对方半场时间)\n", 100.0 * tot.terrNew / totalFrames);
    std::printf("门口带进入   新 %d 次  vs 旧 %d 次 (进攻威胁)\n", tot.mouthNew, tot.mouthOld);
    std::printf("后场滞留     新 %.1f%% (峰 %.1fs)  vs 旧 %.1f%% (峰 %.1fs)  ← 解围能力\n",
        100.0 * tot.ownThirdNew / totalFrames, tot.maxOwnSpanNew * DT,
        100.0 * tot.ownThirdOld / totalFrames, tot.maxOwnSpanOld * DT);
    std::printf("开球首触     新 %d / 旧 %d (共 %d 次开球)\n", tot.koWonNew, tot.koWonOld, totKO);
    std::printf("异常         卡死 %d  角色抖动 %d  死锁 %d  坏轮速 %d\n",
        tot.stuckNew, tot.thrashNew, tot.deadlock, tot.badWheel);
    std::printf("明细: tests/match_sim/stats.csv   首场回放: replay.html\n");
    return 0;
}
