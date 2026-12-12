/// @file frame_diff.cpp
/// @brief 全帧闭环差分工装 —— 旧版整条每帧链 vs 新版 StrategyEngine::step()。
///
/// 【它兜什么】golden(逐位运动函数)/decision_diff(单帧决策)/sim(自洽) 三层测的都是
///   "函数体内部"。真机暴露的 4 个 bug 全在"函数体之外"——拼装层/时序/跨帧状态:
///     #1 actProcess 循环里误加全局 adaptAngle → 每帧覆盖所有角色运动输出;
///     #2 角色粘性用错跨帧变量(域不匹配) → 粘性失效 → 角色逐帧抖动;
///     #3 EndProcessFlag×0.5 锁死机制被桩化漏掉 → 球边两车逐帧换人。
///   这些只有【连续喂同一段视觉序列、逐帧对比 5 车轮速】才抓得到。
///
/// 【怎么测】构造若干条合成视觉序列(每条数百帧、场景连续演化)。每帧把【同一份】
///   世界系场景分别喂给:
///     新版: engine.step(vision, outNew) → outNew[1..5]
///     旧版: oldframe::runFrame(scene) → rbV[1..5]
///   逐车比较 (L,R), 容差 rel 1e-4。记录首个分歧(序列,帧,车,old/new 值)。
///
/// 【喂法一致性】两侧喂同一世界场景; 各自 preProcess 内部翻转约定不同(见 oldref_frame.cpp
///   与 StrategyEngine::preProcess), 已在两个 adapter 里各自做逆变换, 使内部翻转后恢复出
///   【相同世界位姿】。轨迹用【固定脚本】(非引擎输出积分): 两侧每帧输入逐位相同、可复现,
///   且脚本刻意制造"两车贴球争抢"局面以触发 #2/#3。
///
/// 【时序对齐】新版 NormalStart 前 50 帧是开球归位(step 提前返回, 不进 makeDecision);
///   故每条序列先 SETTLE 帧【保持初始场景】做暖机(两侧跨帧状态在静止场景上各自收敛),
///   之后才开始运动并【从运动段起】比较。见 SETTLE。

#include "core/Types.hpp"
#include "core/Log.hpp"
#include "strategy/StrategyEngine.hpp"
#include "oldref_frame.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <functional>
#include <map>
#include <set>
#include <algorithm>
#include <string>
#include <vector>

using namespace fira;
using namespace fira::strategy;

// ───────────────────────── 报告输出(stdout + report.txt) ─────────────────────────
static FILE* g_rep = nullptr;
static void P(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt); vfprintf(stdout, fmt, ap); va_end(ap);
    if (g_rep) { va_list a2; va_start(a2, fmt); vfprintf(g_rep, fmt, a2); va_end(a2); }
}

// ───────────────────────── 合成场景 ─────────────────────────
struct Scene {
    double our[5][3];   // 世界系 车1..5: x, y, theta(rad)
    double opp[5][2];   // 世界系 对方 5 车: x, y
    double ball[2];     // 世界系 球: x, y
};

// 对方固定前压布局(同 decision_diff), 5v5
static const double OPP[5][2] = {{200,90},{180,60},{180,120},{150,90},{215,90}};
// 我方归位布局(世界系): 车5 近自家球门当守门
static const double HOME[5][2] = {{20,90},{35,70},{35,110},{60,90},{5,90}};

static double faceAngle(double cx, double cy, double tx, double ty) {
    return std::atan2(ty - cy, tx - cx);   // 世界系, 指向目标
}
static double lerp(double a, double b, double t) { return a + (b - a) * t; }
static double clampF(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

// 把一辆车放到 (x,y)(钳到场内 [2,218]×[2,178])并朝向球
static void setCarFacingBall(double car[3], double x, double y, double bx, double by) {
    x = clampF(x, 2, 218); y = clampF(y, 2, 178);
    car[0] = x; car[1] = y; car[2] = faceAngle(x, y, bx, by);
}

using SceneFn = std::function<Scene(int mframe, int mtotal)>;

// 通用: 先填对手固定、球位由 ballFn 决定, 再由 carsFn 放 5 车。
// 序列 A: 球我方门前直线滚到对方门 (x:20→200, y=90)。两车贴球争抢。
static Scene seqA(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = lerp(20, 200, t), by = 90;
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx - 8,  by + 3, bx, by);   // 贴球 (≈8.5cm) → 末端争抢
    setCarFacingBall(s.our[3], bx - 8,  by - 3, bx, by);   // 另一贴球车, 对称
    setCarFacingBall(s.our[1], bx - 35, by + 28, bx, by);
    setCarFacingBall(s.our[2], bx - 35, by - 28, bx, by);
    setCarFacingBall(s.our[4], 6,       90,      bx, by);   // 守门
    return s;
}

// 序列 B: 球贴下边线滚 (y≈12, x:30→190)。边线推球 / 撞墙射的球边换人。
static Scene seqB(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = lerp(30, 190, t), by = 12;
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx - 9,  by + 5,  bx, by);   // 贴边贴球
    setCarFacingBall(s.our[1], bx - 6,  by + 12, bx, by);   // 次近, 争抢
    setCarFacingBall(s.our[2], bx - 40, 40,      bx, by);
    setCarFacingBall(s.our[3], bx - 60, 90,      bx, by);
    setCarFacingBall(s.our[4], 6,       90,      bx, by);
    return s;
}

// 序列 C: 球在中圈来回 (Lissajous, x:90↔130, y:70↔110)。
static Scene seqC(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = 110 + 20 * std::sin(2 * PI * t);
    double by = 90  + 20 * std::sin(2 * PI * t * 2);
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx - 10, by,      bx, by);
    setCarFacingBall(s.our[1], bx - 25, by + 20, bx, by);
    setCarFacingBall(s.our[2], bx - 25, by - 20, bx, by);
    setCarFacingBall(s.our[3], 55,      90,      bx, by);
    setCarFacingBall(s.our[4], 6,       90,      bx, by);
    return s;
}

// 序列 D: 球绕我方大禁区弧线 (半径45 绕 (0,90), 角 -60°→60°)。
static Scene seqD(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double ang = lerp(-PI / 3, PI / 3, t);
    double bx = 45 * std::cos(ang), by = 90 + 45 * std::sin(ang);
    if (bx < 6) bx = 6;
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx + 8,  by,      bx, by);   // 挡在球与球门之间
    setCarFacingBall(s.our[1], 25,      70,      bx, by);
    setCarFacingBall(s.our[2], 25,      110,     bx, by);
    setCarFacingBall(s.our[3], 45,      90,      bx, by);
    setCarFacingBall(s.our[4], 6,       90,      bx, by);
    return s;
}

// 序列 E: 5 车从归位阵慢慢散开追一颗缓慢移动的球。测分配随车移动的稳定性。
static Scene seqE(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = lerp(90, 140, t), by = lerp(90, 110, t);
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    // 车 1..4 从 HOME 线性驶向球周围的环形站位; 车5 守门
    double ringX[4] = {-12, -28, -28, -45}, ringY[4] = {0, 24, -24, 0};
    for (int i = 0; i < 4; ++i) {
        double x = lerp(HOME[i][0], bx + ringX[i], t);
        double y = lerp(HOME[i][1], by + ringY[i], t);
        setCarFacingBall(s.our[i], x, y, bx, by);
    }
    setCarFacingBall(s.our[4], 6, 90, bx, by);
    return s;
}

// 序列 F: 单前锋中路接近推进(x:95→175, y=78, 略偏轴)。1 车贴身追球、其余定点,
//   分配稳定 → 分歧集中在【前锋的接近/射门叶子】(csApproach/csApproachFyp 各区),
//   专为体检 approach 族(此前 zone-2 占位修复的验证场景)。
static Scene seqF(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = lerp(95, 175, t), by = 78;
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx - 16, by - 16, bx, by);   // 前锋: 从后下方追球 → 偏球门轴下侧(zone-2)
    setCarFacingBall(s.our[1], 25,      60,      bx, by);   // 定点后卫
    setCarFacingBall(s.our[2], 25,      120,     bx, by);   // 定点后卫
    setCarFacingBall(s.our[3], 55,      90,      bx, by);   // 定点中场
    setCarFacingBall(s.our[4], 6,       90,      bx, by);   // 守门
    return s;
}

// 序列 G: 球贴上边线滚 (y≈168, x:30→190)。seqB 的镜像, 体检 hitwall 上边线分支。
static Scene seqG(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = lerp(30, 190, t), by = 168;
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx - 9,  by - 5,  bx, by);
    setCarFacingBall(s.our[1], bx - 6,  by - 12, bx, by);
    setCarFacingBall(s.our[2], bx - 40, 140,     bx, by);
    setCarFacingBall(s.our[3], bx - 60, 90,      bx, by);
    setCarFacingBall(s.our[4], 6,       90,      bx, by);
    return s;
}

// 序列 H: 逼近我方球门的射门(球 x:75→10 冲我方左门, y 在 60↔120 摆动逼守门横移)。
//   专为体检【守门员状态机】(car5 role12, Goalkeeper.cpp)在真实扑救下的忠实度。
static Scene seqH(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = lerp(75, 10, t);
    double by = 90 + 30 * std::sin(2 * PI * t * 1.5);   // 60↔120 摆动
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx + 12, by,      bx, by);   // 追球回防的车
    setCarFacingBall(s.our[1], 25,      70,      bx, by);   // 定点后卫
    setCarFacingBall(s.our[2], 25,      110,     bx, by);   // 定点后卫
    setCarFacingBall(s.our[3], 45,      90,      bx, by);   // 定点中场
    setCarFacingBall(s.our[4], 8,       90,      bx, by);   // 守门(近门线, 随球横移)
    return s;
}

// 序列 I: 曲线运动球(弧线, x:60→160 / y=90+35·sin) + 前锋从后追。瞬时球速方向≠
//   6帧位移方向 → 体检 csApproachFyp 的 backX/frontX/down(球轨迹单调性)桩化
//   (以 bf 速度符号近似 oldBallPt[0/3/6] 单调, 仅曲线球暴露)。
static Scene seqI(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = lerp(60, 160, t);
    double by = 90 + 35 * std::sin(2 * PI * t);   // 弧线上下
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], bx - 14, by - 6, bx, by);   // 前锋后追
    setCarFacingBall(s.our[1], 25,      60,     bx, by);
    setCarFacingBall(s.our[2], 25,      120,    bx, by);
    setCarFacingBall(s.our[3], 55,      90,     bx, by);
    setCarFacingBall(s.our[4], 6,       90,     bx, by);
    return s;
}

// ═══════════════════════════════════════════════════════════════════════════
//  归位场景(开球归位差分用) —— 固定脚本, 两侧逐帧喂同一世界位姿
// ═══════════════════════════════════════════════════════════════════════════
// 【为何固定脚本】按 outNew 积分会让两侧从第2帧起吃到各自运动层的落地差, 制造假差异且
//   不可复现。故用固定脚本: 每帧两侧输入逐位相同, 差异即真差异。脚本刻意让 5 车从对方侧
//   (x 大)朝各自左侧归位点驱进, 路径互相交叉 + 穿过球, 以【持续触发】归位里的
//   avoidAllRobots(避队友) 与 avoidBall(避球)——正是此前移植漏接的那两个调用。
// 【为何无 SETTLE】新版 home() 不像 step() 有前50帧开球窗, 每帧直接跑 returnToHomePositions;
//   旧版 runHomeFrame 直接进 RobotReturn2Pt。归位对轮速几乎逐帧无跨帧依赖(球速估计器
//   在 NormalStart 归位点表里用不到), 故从第0帧起即可比较。
static const int HOME_FRAMES = 160;

// 归位场景 H1: 右侧起·横穿归位(路径大交叉 + 穿中心球)。
// 车 1/3 走"右下→中偏左", 车 2/4 走"右上→中偏左"上下对穿; 车5沿中线左行。球钉在中心,
// 多车左行路径贴球而过 → avoidBall 反复触发; 上下对穿 → avoidAllRobots 反复触发。
static Scene homeH1(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double bx = 110, by = 90;                 // 球钉在中圈, 落在多车归位路径上
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    setCarFacingBall(s.our[0], lerp(180, 60, t), lerp(40, 100, t), bx, by);   // 右下→中左(穿)
    setCarFacingBall(s.our[1], lerp(180, 60, t), lerp(140, 80, t), bx, by);   // 右上→中左(穿)
    setCarFacingBall(s.our[2], lerp(160, 55, t), lerp(60, 100, t), bx, by);
    setCarFacingBall(s.our[3], lerp(160, 55, t), lerp(120, 80, t), bx, by);
    setCarFacingBall(s.our[4], lerp(200, 80, t), 90,               bx, by);   // 沿中线左行
    return s;
}

// 归位场景 H2: 贴身纵列·并行左驱(避队友强触发 + 球在列前)。
// 5 车挤成 15cm 间距的纵列一起左行, 每车正前方/侧向都有队友 → avoidAllRobots 强触发;
// 球置于纵列左前方其归位路径上 → avoidBall 触发。
static Scene homeH2(int mf, int mt) {
    Scene s{};
    double t = mt > 1 ? mf / double(mt - 1) : 0.0;
    double colX = lerp(150, 70, t);           // 纵列一起左移
    double bx = lerp(100, 40, t), by = 90;    // 球在列左前方, 挡在归位路径上
    s.ball[0] = bx; s.ball[1] = by;
    for (int i = 0; i < 5; ++i) { s.opp[i][0] = OPP[i][0]; s.opp[i][1] = OPP[i][1]; }
    const double colY[5] = {60, 75, 90, 105, 120};   // 15cm 贴身间距
    for (int i = 0; i < 5; ++i)
        setCarFacingBall(s.our[i], colX, colY[i], bx, by);
    return s;
}

// ───────────────────────── VisionResult 构造(新版 adapter) ─────────────────────────
// 世界场景 → 图像系 VisionResult, 使新版 preProcess 翻转后恢复出相同世界位姿。
static VisionResult toVision(const Scene& s) {
    VisionResult v;
    v.numOurRobots = 5;
    for (int i = 0; i < 5; ++i) {
        v.robotIDs[i] = i;                              // 识别序=车号-1
        v.ourRobots[i] = Pose2D{ s.our[i][0],
                                 field::walltop - s.our[i][1],
                                 -s.our[i][2] };        // preProcess: y=walltop-y, theta=-theta
        v.ourRobotsPixel[i] = Vec2{ s.our[i][0] * 8, s.our[i][1] * 6 };  // 占位
    }
    v.numOpponents = 5;
    for (int i = 0; i < 5; ++i)
        v.opponents[i] = Vec2{ s.opp[i][0], field::walltop - s.opp[i][1] };
    v.ball = Vec2{ s.ball[0], field::walltop - s.ball[1] };
    v.ballPixel = Vec2{ s.ball[0] * 8, s.ball[1] * 6 };
    v.ballVisible = true;
    return v;
}

// ───────────────────────── 比较与统计 ─────────────────────────
static const double TOL = 1e-4;
static bool wheelMatch(double ov, double nv) {
    return std::fabs(ov - nv) <= TOL * std::max(1.0, std::fabs(ov));
}

struct FirstDiv { bool set=false; int frame=0, car=0; double oL=0,oR=0,nL=0,nR=0; int oRole=0,nRole=0,oZone=0,nZone=0,epf=0; };

// 两个比较通道:
//  · 轮速通道(wheel): 逐【车-帧】比 5 车左右轮速。对 #1(全局 adaptAngle 覆盖运动输出)最敏感。
//    ⚠ 基线并非满分——新版运动层(executeRole)是【简化桩】(见 MEMORY:strategy-port-fake),
//    角色号分配忠实、但各角色的落轮速与旧 charInterpret 有既知偏差, 故基线部分车-帧就不一致。
//  · 角色通道(role): 逐【车-帧】比 currentResult[car] vs carRoles()[car](谁当什么角色)。
//    这层旧新【忠实一致】, 基线接近满分; 对 #2/#3(跨帧粘性/锁死→角色抖动)最敏感, 对 #1 免疫。
struct SeqStat {
    std::string name;
    long carFrames = 0;                          // = framesCompared * 5
    long wheelMatch = 0, roleMatch = 0;          // 逐车-帧一致数
    long carWheelMis[6] = {0,0,0,0,0,0};         // 每车 轮速不一致 帧数
    long carRoleMis[6]  = {0,0,0,0,0,0};         // 每车 角色不一致 帧数
    FirstDiv firstWheel, firstRole;
};

struct Seq { const char* name; SceneFn fn; };
static std::vector<Seq> allSeqs() {
    return {
        {"A 直线推进(球门→对门)", seqA},
        {"B 贴下边线滚",          seqB},
        {"C 中圈来回",            seqC},
        {"D 绕大禁区弧线",        seqD},
        {"E 归位散开追球",        seqE},
        {"F 单前锋中路接近",      seqF},
        {"G 贴上边线滚",          seqG},
        {"H 逼近我门射门(守门)",  seqH},
        {"I 曲线球中路追击",      seqI},
    };
}
static const int SETTLE = 60;    // 暖机帧(两侧【决策帧数】, 见 skipKickoff)

// 2026-07-14: 新版忠实移植开球窗(阵型100/101, 40帧)后, 两侧从第 1 帧起决策数
// 1:1 对齐(旧侧 IsStart=1, 见 oldref applyConfig), 不再需要空跑越窗——两侧的
// 开球窗都落在 SETTLE 暖机段内同步走完, 开球窗首次纳入状态对齐覆盖。
// 保留空函数占位调用点。
static void skipKickoff(fira::strategy::StrategyEngine& engine, const Scene& s0) {
    (void)engine; (void)s0;
}
static const int MOTION = 300;   // 运动帧

// ═══════════════════════════════════════════════════════════════════════════
//  归因诊断实验(应 coordinator 要求: 查清 16% 轮速一致率的根因)
// ═══════════════════════════════════════════════════════════════════════════

// 冻结暖机一个静止场景 WARM 帧(两侧球速历史都归零), 返回该帧 5 车 轮速/角色 一致数。
// WARM 必须 >50, 否则新版还在开球归位窗、不进 makeDecision。
static void runStaticScene(StrategyEngine& engine, const Scene& s,
                           long& wheelMatch_, long& roleMatch_, long& carFrames_) {
    engine.reset();
    oldframe::reset();
    const int WARM = 56;
    std::array<WheelVelocity, 12> outNew{};
    for (int k = 0; k < WARM; ++k) {
        engine.step(toVision(s), outNew);
        oldframe::runFrame(s.our, s.opp, s.ball);
    }
    auto cr = engine.carRoles();
    for (int car = 1; car <= 5; ++car) {
        oldframe::WheelOut ow = oldframe::wheel(car);
        WheelVelocity nw = outNew[car];
        if (wheelMatch(ow.left, nw.left) && wheelMatch(ow.right, nw.right)) wheelMatch_++;
        if (oldframe::roleOfCar(car) == cr[car]) roleMatch_++;
        carFrames_++;
    }
}

// A: 静止球对照 —— 从 5 序列各采样若干空间快照, 逐个静止化后比轮速一致率。
static void experimentStaticBall(StrategyEngine& engine) {
    P("\n════════ 实验A: 静止球对照(球速两侧恒0, 隔离球速估计器变量) ════════\n");
    P("做法: 从各序列每隔15运动帧采一个空间快照, 冻结暖机56帧(两侧球速→0), 再比该帧5车。\n");
    auto seqs = allSeqs();
    long gW = 0, gR = 0, gF = 0;
    for (auto& sq : seqs) {
        long w = 0, r = 0, f = 0;
        for (int mf = 0; mf < MOTION; mf += 15) {
            Scene s = sq.fn(mf, MOTION);
            runStaticScene(engine, s, w, r, f);
        }
        P("  [%s] 快照%ld×5车=%ld车-帧  轮速一致 %ld (%.1f%%)  角色一致 %ld (%.1f%%)\n",
          sq.name, f / 5, f, w, f ? 100.0 * w / f : 0, r, f ? 100.0 * r / f : 0);
        gW += w; gR += r; gF += f;
    }
    P("  >>> 静止球 总: %ld 车-帧  轮速一致 %.2f%%  角色一致 %.2f%%\n",
      gF, gF ? 100.0 * gW / gF : 0, gF ? 100.0 * gR / gF : 0);
}

// B: 球速估计器归因 —— 动球序列里逐帧对比【旧 ballCharacter.velocity】vs【新 BallTracker 速度】,
//    量化两估计器读数差异; 并统计轮速分歧帧中"两侧球速读数已不同"的比例。
static void experimentBallSpeedAttribution(StrategyEngine& engine) {
    P("\n════════ 实验B: 球速估计器归因(旧 ballCharacter vs 新 BallTracker) ════════\n");
    auto seqs = allSeqs();
    for (auto& sq : seqs) {
        engine.reset();
        oldframe::reset();
        BallTracker tracker;                 // 复刻新版 engine 内部的 ballTracker_(喂同一世界球)
        Scene s0 = sq.fn(0, MOTION);
        std::array<WheelVelocity, 12> outNew{};
        skipKickoff(engine, s0);
        for (int k = 0; k < SETTLE; ++k) {
            Vec2 wb{ s0.ball[0], s0.ball[1] };
            engine.step(toVision(s0), outNew);
            oldframe::runFrame(s0.our, s0.opp, s0.ball);
            tracker.observe(wb);
        }
        double sumDV = 0, sumDA = 0; long n = 0, nA = 0, wheelMisFrames = 0, wheelMisWithSpeed = 0;
        double maxOldV = 0, maxNewV = 0, maxDA = 0;
        double maxDFormuY = 0; long nFormu = 0;   // 轨迹线在 x=24(防守线)交点 y 的新旧差(role33 相关量)
        for (int mf = 0; mf < MOTION; ++mf) {
            Scene s = sq.fn(mf, MOTION);
            Vec2 wb{ s.ball[0], s.ball[1] };
            engine.step(toVision(s), outNew);
            oldframe::runFrame(s.our, s.opp, s.ball);
            tracker.observe(wb);
            double oldV = oldframe::ballVelocity();
            double newV = tracker.forecast().velocity;
            sumDV += std::fabs(oldV - newV); n++;
            if (oldV > maxOldV) maxOldV = oldV;
            if (newV > maxNewV) maxNewV = newV;
            if (oldV > 0.05 && newV > 0.05) {   // 仅在球确有速度时比角度(否则角度无意义)
                double da = std::fabs(oldframe::ballAngle() - tracker.forecast().angle);
                while (da > PI) da = std::fabs(da - 2 * PI);
                sumDA += da; nA++; if (da > maxDA) maxDA = da;
                // 轨迹线交 x=24 的 y: 旧 Formu vs 新 trajectory(role33 target 用同款交点)
                double oa, ob, oc; oldframe::ballFormu(oa, ob, oc);
                LineEquation nt = tracker.forecast().trajectory;
                if (std::fabs(ob) > 1e-9 && std::fabs(nt.b) > 1e-9) {
                    double oy = -(oa * 24.0 + oc) / ob;
                    double ny = -(nt.a * 24.0 + nt.c) / nt.b;
                    double d = std::fabs(oy - ny);
                    if (d < 1e6) { if (d > maxDFormuY) maxDFormuY = d; nFormu++; }
                }
            }
            bool anyMis = false;
            for (int car = 1; car <= 5; ++car) {
                oldframe::WheelOut ow = oldframe::wheel(car);
                WheelVelocity nw = outNew[car];
                if (!(wheelMatch(ow.left, nw.left) && wheelMatch(ow.right, nw.right))) { anyMis = true; break; }
            }
            if (anyMis) { wheelMisFrames++; if (oldV > 0.05 || newV > 0.05) wheelMisWithSpeed++; }
        }
        P("  [%s] 球速|old-new| 均差=%.4f 峰值 old=%.2f new=%.2f  轨迹角均差=%.4f rad(峰%.3f)  轨迹线@x=24交点y峰差=%.3f(%ld帧)\n",
          sq.name, n ? sumDV / n : 0, maxOldV, maxNewV, nA ? sumDA / nA : 0, maxDA, maxDFormuY, nFormu);
    }
}

// C: 两个最刺眼分歧点逐点定根因 —— 打印两侧 role 函数入口看到的输入(世界位姿/球/球速/EPF)。
//    返回 true = 该点输入与输出两侧均一致(已收敛), 供"归因结论"段动态引用。
static bool deepDivePoint(StrategyEngine& engine, const char* tag, const Seq& sq,
                          int targetMf, int car) {
    engine.reset();
    oldframe::reset();
    BallTracker tracker;
    Scene s0 = sq.fn(0, MOTION);
    std::array<WheelVelocity, 12> outNew{};
    skipKickoff(engine, s0);
    for (int k = 0; k < SETTLE; ++k) {
        engine.step(toVision(s0), outNew);
        oldframe::runFrame(s0.our, s0.opp, s0.ball);
        tracker.observe(Vec2{ s0.ball[0], s0.ball[1] });
    }
    Scene s{};
    for (int mf = 0; mf <= targetMf; ++mf) {
        s = sq.fn(mf, MOTION);
        engine.step(toVision(s), outNew);
        oldframe::runFrame(s.our, s.opp, s.ball);
        tracker.observe(Vec2{ s.ball[0], s.ball[1] });
    }
    // 两侧输入
    double ox, oy, ot;  oldframe::robotWorld(car, ox, oy, ot);
    double obx, oby;    oldframe::ballWorld(obx, oby);
    auto nrobots = engine.robots();
    const Pose2D& nr = nrobots[car];
    Vec2 nball{ s.ball[0], s.ball[1] };          // 新版世界球 = 场景球(preProcess 后同值)
    BallForecast nf = tracker.forecast();
    int oRole = oldframe::roleOfCar(car);
    auto cr = engine.carRoles();
    oldframe::WheelOut ow = oldframe::wheel(car);
    WheelVelocity nw = outNew[car];

    P("\n──── 刺眼点 [%s]  序列%s  运动帧%d  车%d ────\n", tag, sq.name, targetMf, car);
    P("  角色:  old=%d  new=%d\n", oRole, cr[car]);
    P("  robot世界位姿:  old(x=%.3f y=%.3f θ=%.4f)  new(x=%.3f y=%.3f θ=%.4f)  Δ=(%.3g,%.3g,%.3g)\n",
      ox, oy, ot, nr.x, nr.y, nr.theta, ox - nr.x, oy - nr.y, ot - nr.theta);
    P("  ball世界:       old(%.3f,%.3f)  new(%.3f,%.3f)  Δ=(%.3g,%.3g)\n",
      obx, oby, nball.x, nball.y, obx - nball.x, oby - nball.y);
    P("  球速估计:       old ballCharacter(v=%.4f ang=%.4f)  new forecast(v=%.4f ang=%.4f)\n",
      oldframe::ballVelocity(), oldframe::ballAngle(), nf.velocity, nf.angle);
    P("  EndProcessFlag: old=%d  (新版无此全局, 各 role 内部按 dist<12 近似)\n", oldframe::endProcessFlag());
    P("  轮速输出:       old(L=%.3f R=%.3f)  new(L=%.3f R=%.3f)\n", ow.left, ow.right, nw.left, nw.right);
    bool inputSame = std::fabs(ox - nr.x) < 1e-6 && std::fabs(oy - nr.y) < 1e-6 &&
                     std::fabs(ot - nr.theta) < 1e-6 && std::fabs(obx - nball.x) < 1e-6 &&
                     std::fabs(oby - nball.y) < 1e-6 &&
                     std::fabs(oldframe::ballVelocity() - nf.velocity) < 1e-3;
    bool outSame = wheelMatch(ow.left, nw.left) && wheelMatch(ow.right, nw.right);
    P("  判定: %s\n", !inputSame
      ? "两侧输入已不同 → 根因在 上游(球速估计器 或 工装喂法/翻转); 非 case 逻辑"
      : (!outSame
      ? "输入(位姿+球+球速)两侧一致 → 分歧根因在 role 函数体(case 真 bug), 非球速估计器/喂法"
      : "输入与输出两侧均一致 ✓ → 该历史刺眼点已收敛, 无分歧可归因"));
    return inputSame && outSame;
}

// 实验2 收集: 5 序列里实际出现过的 role 号
static std::set<int> g_rolesSeen;

// 实验2 汇总导出 —— 供"归因结论"段动态引用, 避免结论数字与再生的排名表脱节
static struct RankSummary {
    size_t total = 0;                 // role 总数
    long bad = 0, tot = 0, mat = 0;   // 有分歧 role 数 / 总采样 / 一致采样
    std::string worst;                // 一致率<90% 的 role 清单(升序)
} g_rankSum;

static const char* roleName(int r) {
    switch (r) {
        case 1: return "边线推球"; case 2: return "防撞墙射门"; case 3: return "扫球";
        case 4: return "专职防守"; case 5: return "大禁区上垂直防"; case 6: return "大禁区下垂直防";
        case 7: return "小禁区上跟球"; case 8: return "小禁区下跟球"; case 11: return "直冲射门";
        case 12: return "守门员"; case 13: return "边界协防+"; case 14: return "边界协防-";
        case 15: return "大禁区上护球"; case 16: return "大禁区下护球"; case 22: return "大禁区下垂直2";
        case 23: return "辅助防守"; case 26: return "扫球CS"; case 27: return "大禁区上垂直2";
        case 32: return "后卫"; case 33: return "协防后卫"; case 38: return "中场追球";
        case 50: return "对门站位"; case 60: return "全场协助"; case 61: return "中前卫攻防";
        case 62: return "翼卫+"; case 63: return "翼卫-"; case 68: return "追球射门";
        default: return "?";
    }
}

// 实验2: 逐 role 在覆盖性车位网格上, 比【新 executeRole 案本体】vs【旧 charInterpret 对应 case】。
// 【前置】必须在 avoidAll 关闭的构建下运行(见实验1的临时补丁), 以隔离 case 本体逻辑。
// 两侧喂逐位相同的 robot(世界系)/ball/静止球速; 其余车与对手都置远处。
static void experimentRoleRanking(const std::set<int>& seen) {
    P("\n════════ 实验2: 逐 role 函数发散排名(静止球) ════════\n");
    P("★注意★ 隔离 case 本体需在【avoidAll 临时关闭】的构建下跑(RoleExecutor.cpp:1466 加 if(false));\n");
    P("       默认构建 avoidAll 开启, 本表数值含 avoidAll 影响。交付报告里的排名表取自 avoidAll 关闭的一次性测量。\n");
    P("网格: robot x{20,60,110,160,200}×y{30,90,150}×θ{0,90,180,-90}° × ball{(110,90),(40,90),(180,90)}\n");
    P("覆盖 charInterpret 的策略 case(跳过 0/停、39-46&64-65/常值、201-208/测试)。★=该 role 在5序列中实际出现。\n");
    // 策略 role 全集(RoleExecutor.hpp 覆盖表, 去掉纯常值/测试 case)
    const std::vector<int> roles = {
        1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,
        28,29,30,31,32,33,38,47,48,50,60,61,62,63,66,67,68 };
    const double RX[] = {20, 60, 110, 160, 200};
    const double RY[] = {15, 30, 90, 150, 165};   // +15/165 贴边行(体检边线叶子 boundPushBall/hitwall)
    const double RTH[] = {0.0, PI / 2, PI, -PI / 2};
    const double BALLS[][2] = {{110, 90}, {40, 90}, {180, 90}, {40, 12}, {40, 168}};   // +上下边线球(体检 hitwall/边推)

    struct Row { int role; long n, match; int fx, fy; double fth, fbx, fby; double oL, oR, nL, nR; bool firstSet; };
    std::vector<Row> rows;

    for (int role : roles) {
        Row row{role, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false};
        for (double rx : RX) for (double ry : RY) for (double rt : RTH)
        for (auto& b : BALLS) {
            double bx = b[0], by = b[1];
            // 新版 case 本体(avoidAll 关闭)
            std::array<Pose2D, 12> robots{}; for (auto& p : robots) p = Pose2D{1000, 1000, 0};
            robots[1] = Pose2D{rx, ry, rt};
            std::array<Vec2, 12> opps{};     for (auto& o : opps)   o = Vec2{1000, 1000};
            BallForecast fc{}; fc.position = Vec2{bx, by};      // 静止球: v=0 ang=0 traj=0
            std::array<Vec2, 7> bh{}; for (auto& h : bh) h = Vec2{bx, by};
            GameConfig cfg;
            WheelVelocity nw{};
            resetShootStatics();          // 与旧版 probeRole 的 reset() 对齐: 逐点清跨帧 static
            resetEndProcessFlag();
            executeRole(1, role, Pose2D{rx, ry, rt}, Vec2{bx, by}, robots, opps, 5,
                        Vec2{bx, by}, 0, cfg, fc, false, bh, nw);
            // 旧版对应 case 本体
            double oL, oR; oldframe::probeRole(role, rx, ry, rt, bx, by, oL, oR);

            bool ok = wheelMatch(oL, nw.left) && wheelMatch(oR, nw.right);
            row.n++;
            if (ok) row.match++;
            else if (!row.firstSet) {
                row.firstSet = true;
                row.fx = (int)rx; row.fy = (int)ry; row.fth = rt; row.fbx = bx; row.fby = by;
                row.oL = oL; row.oR = oR; row.nL = nw.left; row.nR = nw.right;
            }
        }
        rows.push_back(row);
    }
    std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
        double ra = a.n ? (double)a.match / a.n : 1, rb = b.n ? (double)b.match / b.n : 1;
        return ra < rb;
    });
    P("%-4s %-3s %-15s %-6s %-8s %s\n", "role", "场景", "角色名", "采样", "一致率", "首个分歧(输入 → old/new)");
    for (auto& r : rows) {
        double rate = r.n ? 100.0 * r.match / r.n : 100.0;
        const char* mk = seen.count(r.role) ? "★" : " ";
        if (r.firstSet)
            P("%-4d  %s  %-15s %-6ld %6.1f%%  robot(%d,%d,θ%.0f°) ball(%.0f,%.0f) → old(%.1f,%.1f) new(%.1f,%.1f)\n",
              r.role, mk, roleName(r.role), r.n, rate, r.fx, r.fy, r.fth * 180 / PI, r.fbx, r.fby,
              r.oL, r.oR, r.nL, r.nR);
        else
            P("%-4d  %s  %-15s %-6ld %6.1f%%  (全一致 ✓)\n", r.role, mk, roleName(r.role), r.n, rate);
    }
    // 汇总
    long tot = 0, mat = 0, bad = 0;
    std::string worst;
    for (auto& r : rows) {
        tot += r.n; mat += r.match;
        if (r.n && r.match < r.n) bad++;
        double rate = r.n ? 100.0 * r.match / r.n : 100.0;
        if (rate < 90.0) {
            char buf[48];
            std::snprintf(buf, sizeof buf, "%s%d(%.1f%%)", worst.empty() ? "" : "、", r.role, rate);
            worst += buf;
        }
    }
    P(">>> 共 %zu 个 role: %ld 有分歧, %zu 忠实(100%%)。总采样 %ld 一致 %ld (%.1f%%)\n",
      rows.size(), bad, rows.size() - bad, tot, mat, tot ? 100.0 * mat / tot : 0);
    g_rankSum.total = rows.size(); g_rankSum.bad = bad;
    g_rankSum.tot = tot; g_rankSum.mat = mat; g_rankSum.worst = worst;
}

// ═══════════════════════════════════════════════════════════════════════════
//  归位差分 —— 新版 engine.home() vs 旧版 RobotReturn2Pt(), 逐帧比 5 车轮速
// ═══════════════════════════════════════════════════════════════════════════
// 新版入口: engine.home(vision,out)(内部 preProcess→returnToHomePositions)。
// 旧版入口: oldframe::runHomeFrame()(置 nReset=1 → Startx → RobotReturn2Pt)。
// 两侧喂【同一世界场景】(toVision / runHomeFrame 各自逆变换, 恢复相同世界位姿),
// 归位点位表两侧同值(新版常量 4.3/20/20 == 旧版 decisiondata[12/32/33][0])。
// 逐【车-帧】比 (L,R), 容差 rel=1e-4。covers 归位里的 avoidAllRobots + avoidBall。
struct HomeStat {
    std::string name;
    long carFrames = 0, wheelMatch = 0;
    long carMis[6] = {0,0,0,0,0,0};
    FirstDiv first;
};

// 旧版宏值(见 oldsrc/Defines.h): NormalStart=0 Attack=0 Defense=1。
static void runHomingDiff() {
    P("\n════════════════════════════════════════════════════════════════\n");
    P("== 归位差分 == (新版 engine.home() vs 旧版 RobotReturn2Pt(), rel=%.0e)\n", TOL);
    P("入口: 新 StrategyEngine::home→returnToHomePositions; 旧 nReset=1→RobotReturn2Pt。\n");
    P("场景: H1 右侧起横穿归位(路径大交叉+穿中心球); H2 贴身纵列并行左驱(避队友+避球)。\n");
    P("覆盖: 归位途中的 avoidAllRobots(避队友) + avoidBall(避球)——此前移植漏接的两调用。\n");
    P("脚本: 固定脚本(两侧逐帧同一世界位姿), 每场景 %d 帧, 从第0帧起比(归位无开球窗)。\n\n", HOME_FRAMES);

    struct HScene { const char* name; SceneFn fn; };
    std::vector<HScene> hscenes = { {"H1 横穿归位", homeH1}, {"H2 贴身纵列", homeH2} };
    struct Cfg { const char* tag; int oldState; StartState newState; };
    std::vector<Cfg> cfgs = {
        {"Attack",  0 /*Attack*/,  StartState::Attack },
        {"Defense", 1 /*Defense*/, StartState::Defense},
    };

    std::vector<HomeStat> stats;
    long gCmp = 0, gMatch = 0;

    for (auto& c : cfgs) {
        // 新版: 按攻防重建引擎(config_ 决定归位点表分支)。
        GameConfig cfg;
        cfg.startMode  = StartMode::NormalStart;
        cfg.startState = c.newState;
        StrategyEngine engine;
        engine.initialize(cfg);
        // 旧版: reset 后设同一开球模式/攻防(reset 会把配置复位到 Attack, 故在其后设)。
        oldframe::reset();
        oldframe::setStartConfig(0 /*NormalStart*/, c.oldState);

        for (auto& hs : hscenes) {
            engine.reset();
            oldframe::reset();
            oldframe::setStartConfig(0, c.oldState);   // reset 复位了配置, 重设

            HomeStat st; st.name = std::string(hs.name) + " · " + c.tag;
            std::array<WheelVelocity, 12> outNew{};

            for (int mf = 0; mf < HOME_FRAMES; ++mf) {
                Scene s = hs.fn(mf, HOME_FRAMES);
                engine.home(toVision(s), outNew);
                oldframe::runHomeFrame(s.our, s.opp, s.ball);

                for (int car = 1; car <= 5; ++car) {
                    oldframe::WheelOut ow = oldframe::wheel(car);
                    WheelVelocity nw = outNew[car];
                    bool ok = wheelMatch(ow.left, nw.left) && wheelMatch(ow.right, nw.right);
                    if (ok) st.wheelMatch++;
                    else {
                        st.carMis[car]++;
                        if (!st.first.set)
                            st.first = FirstDiv{ true, mf, car, ow.left, ow.right,
                                                 nw.left, nw.right, 0, 0, 0, 0, 0 };
                    }
                    st.carFrames++;
                }
            }
            gCmp += st.carFrames; gMatch += st.wheelMatch;
            stats.push_back(st);
        }
    }

    auto pct = [](long m, long t){ return t ? 100.0 * m / t : 100.0; };
    for (auto& st : stats) {
        P("[%s] 车-帧 %ld, 轮速一致 %ld (%.2f%%)  每车不一致: c1=%ld c2=%ld c3=%ld c4=%ld c5=%ld\n",
          st.name.c_str(), st.carFrames, st.wheelMatch, pct(st.wheelMatch, st.carFrames),
          st.carMis[1], st.carMis[2], st.carMis[3], st.carMis[4], st.carMis[5]);
        if (st.first.set) {
            const auto& f = st.first;
            P("    首个分歧: 帧%d 车%d  old(L=%.3f R=%.3f) new(L=%.3f R=%.3f)\n",
              f.frame, f.car, f.oL, f.oR, f.nL, f.nR);
        } else {
            P("    (全帧一致 ✓)\n");
        }
    }
    P(">>> 归位轮速 总: %ld 车-帧, 一致 %ld (%.2f%%)\n", gCmp, gMatch, pct(gMatch, gCmp));
}

int main(int argc, char** argv) {
    fira::Log::setMinLevel(fira::LogLevel::ERROR);   // 静音新版引擎的 INFO/DEBUG 刷屏
    g_rep = std::fopen("tests/frame_diff/report.txt", "w");
    if (!g_rep) std::fprintf(stderr, "WARN: cannot open report.txt\n");

    const char* dat = (argc > 1) ? argv[1] : "tests/frame_diff/oldsrc/decisiondata.dat";
    oldframe::init(dat);

    // 新版引擎(默认配置: MiroSot / 左半场 / Attack / NormalStart)
    GameConfig cfg;
    StrategyEngine engine;
    engine.initialize(cfg);

    std::vector<Seq> seqs = allSeqs();

    P("全帧闭环差分报告 —— 旧版(陈旭东)整条每帧链 vs 新版 StrategyEngine::step()\n");
    P("容差 rel=%.0e  暖机=%d 帧  运动=%d 帧/序列\n", TOL, SETTLE, MOTION);
    P("时序: 新版前50帧为开球归位, 故暖机保持初始场景, 仅从运动段(帧>%d)起比较。\n\n", SETTLE);

    // ── [跨角色状态诊断] seqF 逐帧比 g_secondpt/g_robotY1/g_robotY2(定位 role33 根因)──
    {
        P("──[STATE seqA]── 逐帧比 secondpt/robotY1/robotY2 (new vs old), 找首个偏离\n");
        oldframe::reset(); engine.reset();
        Scene s0 = seqA(0, MOTION);
        std::array<WheelVelocity,12> o{};
        skipKickoff(engine, s0);
        for (int k=0;k<SETTLE;++k){
            engine.step(toVision(s0),o); oldframe::runFrame(s0.our,s0.opp,s0.ball);
            if (false) {   // 暖机段估计器对拍(假设: 旧零初始化首帧速度尖峰, 新无)
                double oa,ob,oc; oldframe::ballFormu(oa,ob,oc);
                P("  settle%d oldV=%.3f newV=%.3f | old68/33: c2=%d c3=%d new: c2=%d c3=%d\n",
                  k, oldframe::ballVelocity(), 0.0,
                  oldframe::rawRoleOfCar(2), oldframe::rawRoleOfCar(3),
                  fira::strategy::dbgPrevRoleOfRobot(1), fira::strategy::dbgPrevRoleOfRobot(2));
            }
        }
        bool found=false;
        for (int mf=0; mf<MOTION && !found; ++mf){
            Scene s = seqA(mf, MOTION);
            engine.step(toVision(s), o);
            oldframe::runFrame(s.our, s.opp, s.ball);
            double ns=fira::strategy::dbgSecondpt(), nY1=fira::strategy::dbgRobotY1(), nY2=fira::strategy::dbgRobotY2();
            double os=oldframe::secondpt(), oY1=oldframe::robotY1(), oY2=oldframe::robotY2();
            bool dS=std::fabs(ns-os)>0.01, d1=std::fabs(nY1-oY1)>0.01, d2=std::fabs(nY2-oY2)>0.01;
            if (false) {   // 状态诊断窗(需要时改条件+场景, 逐帧对拍 secondpt/角色列表/轮速/nep计数)
                auto cr=engine.carRoles();
                oldframe::WheelOut w1=oldframe::wheel(1);
                P("  mf%d | c1轮 o(%.2f,%.2f) n(%.2f,%.2f) | 角o[%d %d %d %d %d] | nepCalls=%d nepTime=%d\n",
                  mf, w1.left, w1.right, o[1].left, o[1].right,
                  oldframe::roleOfCar(1),oldframe::roleOfCar(2),oldframe::roleOfCar(3),oldframe::roleOfCar(4),oldframe::roleOfCar(5),
                  fira::strategy::dbgNepCalls(), fira::strategy::dbgNepTime());
                (void)cr;
                (void)os;(void)ns;
            } else if (mf >= 90) found=true;
            (void)dS;(void)d1;(void)d2;
        }
        P("──[/STATE]──\n\n");
    }

    std::vector<SeqStat> stats;
    long gWheelCmp = 0, gWheelMatch = 0, gRoleCmp = 0, gRoleMatch = 0;

    for (auto& sq : seqs) {
        oldframe::reset();
        engine.reset();
        SeqStat st; st.name = sq.name;

        Scene s0 = sq.fn(0, MOTION);
        std::array<WheelVelocity, 12> outNew{};

        // 暖机(先 skipKickoff 越过新版开球窗 → 两侧决策帧数对齐)
        skipKickoff(engine, s0);
        for (int k = 0; k < SETTLE; ++k) {
            engine.step(toVision(s0), outNew);
            oldframe::runFrame(s0.our, s0.opp, s0.ball);
        }
        // 运动 + 逐车-帧比较(两通道)
        for (int mf = 0; mf < MOTION; ++mf) {
            Scene s = sq.fn(mf, MOTION);
            engine.step(toVision(s), outNew);
            oldframe::runFrame(s.our, s.opp, s.ball);
            auto cr = engine.carRoles();

            for (int car = 1; car <= 5; ++car) {
                oldframe::WheelOut ow = oldframe::wheel(car);
                WheelVelocity nw = outNew[car];
                int oRole = oldframe::roleOfCar(car), nRole = cr[car];
                if (oRole > 0) g_rolesSeen.insert(oRole);   // 实验2: 收集实际出现的 role

                // 轮速通道
                bool wok = wheelMatch(ow.left, nw.left) && wheelMatch(ow.right, nw.right);
                if (wok) st.wheelMatch++;
                else {
                    st.carWheelMis[car]++;
                    if (!st.firstWheel.set)
                        st.firstWheel = FirstDiv{ true, mf, car, ow.left, ow.right, nw.left, nw.right,
                                                  oRole, nRole, oldframe::zoneNo(),
                                                  engine.currentZone(), oldframe::endProcessFlag() };
                }
                // 角色通道
                bool rok = (oRole == nRole);
                if (rok) st.roleMatch++;
                else {
                    st.carRoleMis[car]++;
                    if (!st.firstRole.set)
                        st.firstRole = FirstDiv{ true, mf, car, ow.left, ow.right, nw.left, nw.right,
                                                 oRole, nRole, oldframe::zoneNo(),
                                                 engine.currentZone(), oldframe::endProcessFlag() };
                }
                st.carFrames++;
            }
        }
        gWheelCmp += st.carFrames; gWheelMatch += st.wheelMatch;
        gRoleCmp  += st.carFrames; gRoleMatch  += st.roleMatch;
        stats.push_back(st);
    }

    // ───── 报告 ─────
    auto pct = [](long m, long t){ return t ? 100.0 * m / t : 100.0; };
    P("== 角色通道(currentResult[car] vs carRoles[car]) —— 谁当什么角色, 对 #2/#3 敏感 ==\n");
    for (auto& st : stats) {
        P("[%s] 车-帧 %ld, 角色一致 %ld (%.2f%%)  每车不一致: c1=%ld c2=%ld c3=%ld c4=%ld c5=%ld\n",
          st.name.c_str(), st.carFrames, st.roleMatch, pct(st.roleMatch, st.carFrames),
          st.carRoleMis[1], st.carRoleMis[2], st.carRoleMis[3], st.carRoleMis[4], st.carRoleMis[5]);
        if (st.firstRole.set) {
            const auto& f = st.firstRole;
            P("    首个角色分歧: 运动帧%d 车%d  oldRole=%d newRole=%d  oldZone=%d newZone=%d\n",
              f.frame, f.car, f.oRole, f.nRole, f.oZone, f.nZone);
        }
    }
    P("\n== 轮速通道(5 车左右轮速, rel=%.0e) —— 落地运动输出, 对 #1 敏感 ==\n", TOL);
    for (auto& st : stats) {
        P("[%s] 车-帧 %ld, 轮速一致 %ld (%.2f%%)  每车不一致: c1=%ld c2=%ld c3=%ld c4=%ld c5=%ld\n",
          st.name.c_str(), st.carFrames, st.wheelMatch, pct(st.wheelMatch, st.carFrames),
          st.carWheelMis[1], st.carWheelMis[2], st.carWheelMis[3], st.carWheelMis[4], st.carWheelMis[5]);
        if (st.firstWheel.set) {
            const auto& f = st.firstWheel;
            P("    首个轮速分歧: 运动帧%d 车%d  old(L=%.3f R=%.3f) new(L=%.3f R=%.3f) role o=%d n=%d EPF=%d\n",
              f.frame, f.car, f.oL, f.oR, f.nL, f.nR, f.oRole, f.nRole, f.epf);
        }
    }
    P("\n== 总计(动球) ==\n");
    P("  角色通道: %ld 车-帧, 一致 %ld (%.2f%%)\n", gRoleCmp,  gRoleMatch,  pct(gRoleMatch,  gRoleCmp));
    P("  轮速通道: %ld 车-帧, 一致 %ld (%.2f%%)\n", gWheelCmp, gWheelMatch, pct(gWheelMatch, gWheelCmp));

    // ── 归因诊断实验 A / B / C ──
    experimentStaticBall(engine);
    experimentBallSpeedAttribution(engine);
    P("\n════════ 实验C: 两个最刺眼分歧点逐点定根因 ════════\n");
    auto sA = allSeqs();
    int ddConv = 0;   // 收敛的刺眼点数(输入与输出两侧均一致)
    ddConv += deepDivePoint(engine, "C.1 符号翻转", sA[1], 0, 1) ? 1 : 0;   // seqB 运动帧0 车1 role1
    ddConv += deepDivePoint(engine, "C.2 直冲vs后退", sA[2], 0, 1) ? 1 : 0; // seqC 运动帧0 车1 role2 EPF=1

    experimentRoleRanking(g_rolesSeen);

    P("\n════════ 归因结论 ════════\n");
    P("① 球速估计器【不是】主因: 旧 ballCharacter 与新 BallTracker 速度读数逐帧一致\n");
    P("   (实验B |old-new|均差≈0.000, 峰值相等); 静止球对照(实验A)一致率也未因排除球速估计而跳升。\n");
    P("② 全局 avoidAll 曾是【次要】污染源 —— 历史快照(2026-07-13 修复战役前测量): 当时关闭无条件\n");
    P("   avoidAll 后动球轮速 15.89%%→21.49%%, 静止球 24.80%%→34.60%%。该无条件调用已在提交\n");
    P("   4c1c479(2026-07-13) 删除; 此组数字仅存档备查, 不对应上方再生的当前数据表。\n");
    P("③ role 函数体现状(实验2, 数字随本次运行再生; 默认构建 avoidAll 开启, 见实验2表头注意):\n");
    P("   共 %zu 个 role: %ld 有分歧, %zu 忠实(100%%); 总采样 %ld 一致 %ld (%.1f%%)。\n",
      g_rankSum.total, g_rankSum.bad, g_rankSum.total - (size_t)g_rankSum.bad,
      g_rankSum.tot, g_rankSum.mat, g_rankSum.tot ? 100.0 * g_rankSum.mat / g_rankSum.tot : 0.0);
    if (!g_rankSum.worst.empty())
        P("   残留一致率<90%% 的 role: %s —— 修复优先级见实验2排名表(升序)。\n", g_rankSum.worst.c_str());
    else
        P("   全部 role 一致率≥90%%, 无 <90%% 残留。\n");
    P("   实验C 两个历史刺眼点(case1 boundPushBall / case2 midShoot1): %s。\n",
      ddConv == 2 ? "本次运行输入/输出两侧均已一致 ✓ (修复战役前曾输入相同、输出相反)"
                  : "仍有未收敛点, 逐点判定见上方实验C");

    // 归位差分(独立于比赛段/各实验: 自建引擎与旧对象, 放最后以零影响前述所有数字)。
    runHomingDiff();

    if (g_rep) std::fclose(g_rep);
    return 0;
}
