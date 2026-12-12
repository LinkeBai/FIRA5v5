/// @file oldref_frame.cpp
/// @brief 旧版整条每帧链的黄金参照实现 —— 逐字编译的旧 CDecisionMakingx 之上的薄封装。
///
/// 【唯一】include 旧版头的 TU。旧 DecisionMakingx.cpp / Geometry.cpp 作为独立源逐字
/// 编入(见 build_and_run.sh), 本文件只负责: 定义旧全局 decisiondata、持一个决策对象、
/// 每帧把世界系场景灌进去、调 Startx 全链、读回轮速。
#include "pch.h"
#include "oldsrc/DecisionMakingx.h"
#include "oldref_frame.hpp"
#include <cstdio>

// 旧代码里 `extern double decisiondata[100][10];`(DecisionMakingx.cpp:12)的定义处。
// 运行时从 decisiondata.dat(旧版真身, 8000B = double[100][10] 行主序)载入。
double decisiondata[100][10];

namespace {

// 派生类暴露 protected 的 charInterpret(实验2 单 role 探针用)。派生类可访问基类 protected 成员。
struct DMx : public CDecisionMakingx {
    void callCharInterpret(int r, int c, dbLRWheelVelocity* v) { charInterpret(r, c, v); }
};

DMx* g_dm = nullptr;
const double kWallTop = 180.0;       // = walltop, 与旧版一致
const double kDeg = 180.0 / 3.14159265358979323846;

void loadDecisionData(const char* path) {
    for (int i = 0; i < 100; ++i)
        for (int j = 0; j < 10; ++j) decisiondata[i][j] = 0.0;
    FILE* f = std::fopen(path, "rb");
    if (!f) {
        std::fprintf(stderr, "[oldref_frame] WARN: cannot open %s (decisiondata=0)\n", path);
        return;
    }
    size_t n = std::fread(&decisiondata[0][0], sizeof(double), 1000, f);
    std::fclose(f);
    if (n != 1000)
        std::fprintf(stderr, "[oldref_frame] WARN: read %zu/1000 doubles from %s\n", n, path);
}

// 开球模式/攻防可由 setStartConfig 覆盖(match_sim 定位球演示用);
// 默认 NormalStart/Attack = frame_diff 原语义, 不调 setter 则完全不变。
int g_cfgStartMode  = NormalStart;   // 0
int g_cfgStartState = Attack;        // 0

// 配置旧对象为: 左半场(不镜像) / 可配开球模式 / 开球窗开启。
// 2026-07-14: IsStart 0→1。新版已忠实移植开球窗(阵型100/101, 40帧), 两侧从
// 第 1 帧决策数 1:1 对齐, skipKickoff 不再需要——开球窗首次纳入对拍覆盖。
void applyConfig(CDecisionMakingx* dm) {
    dm->dmDEG.DEGameMode    = MiroSot;      // 决策不依赖, 仅占位
    dm->dmDEG.DEGameGround  = LeftArea;     // 0 → Startx 不做右半场镜像
    dm->dmDEG.DEStartMode   = g_cfgStartMode;
    dm->dmDEG.DEStartState  = g_cfgStartState;
    dm->dmDEG.DEDQDirect    = 0;
    dm->m_decisionparamter.nReset = 0;      // → 走 MiroSot_DecisionMaking(比赛), 非归位
    dm->IsStart = 1;                        // 开球窗开启(旧 Initialize 同款, line 4532)
}

} // namespace

namespace oldframe {

void init(const char* datPath) {
    loadDecisionData(datPath);
    delete g_dm;
    g_dm = new DMx();          // 构造即 Initialize(), 建评分表
    applyConfig(g_dm);
}

void reset() {
    delete g_dm;
    g_dm = new DMx();
    applyConfig(g_dm);
}


void runFrame(const double our[5][3], const double opp[5][2], const double ball[2]) {
    // 旧 Startx(RobotInford dmRobot[11], RobotInford OppRobot[11]):
    //   dmRobot[i](i=0..10) → Robot[i+1]; Robot[11] = 球。
    //   内部做 y=walltop-y、theta=theta_deg*Pi/180、(左半场)不镜像。
    // 我们把【世界系】(y↑, theta 弧度)反变换成 Startx 期望的【图像系 + 角度制】,
    // 使其内部翻转后恢复出与新版 preProcess 完全相同的世界位姿:
    //   dmRobot = { x_w, walltop - y_w, theta_w_rad * 180/Pi }
    RobotInford dm[11], op[11];
    for (int i = 0; i < 11; ++i) { dm[i] = {110.0, 90.0, 0.0}; op[i] = {110.0, 90.0, 0.0}; }
    for (int i = 0; i < 5; ++i) {
        dm[i].x = our[i][0];
        dm[i].y = kWallTop - our[i][1];
        dm[i].theta = our[i][2] * kDeg;
        op[i].x = opp[i][0];
        op[i].y = kWallTop - opp[i][1];
        op[i].theta = 0.0;
    }
    // Robot[11] = 球 → dmRobot[10]
    dm[10].x = ball[0];
    dm[10].y = kWallTop - ball[1];
    dm[10].theta = 0.0;

    g_dm->Startx(dm, op);
}

// 2026-07-14: 改为持久化(写进 g_cfg 全局)——match_sim 的 restart 会调 reset()
// 重建对象, 旧实现只改活对象、一 reset 就回默认。不调 setter 则 frame_diff 语义不变。
void setStartConfig(int startMode, int startState) {
    g_cfgStartMode  = startMode;
    g_cfgStartState = startState;
    if (g_dm) applyConfig(g_dm);
}

void runHomeFrame(const double our[5][3], const double opp[5][2], const double ball[2]) {
    if (!g_dm) return;
    // 归位分支: Startx 内 if(m_decisionparamter.nReset) RobotReturn2Pt()。
    g_dm->m_decisionparamter.nReset = 1;
    // 灌帧: 世界系 → Startx 期望的图像系+角度制(同 runFrame 的反变换)。
    RobotInford dm[11], op[11];
    for (int i = 0; i < 11; ++i) { dm[i] = {110.0, 90.0, 0.0}; op[i] = {110.0, 90.0, 0.0}; }
    for (int i = 0; i < 5; ++i) {
        dm[i].x = our[i][0];
        dm[i].y = kWallTop - our[i][1];
        dm[i].theta = our[i][2] * kDeg;
        op[i].x = opp[i][0];
        op[i].y = kWallTop - opp[i][1];
        op[i].theta = 0.0;
    }
    dm[10].x = ball[0];
    dm[10].y = kWallTop - ball[1];
    dm[10].theta = 0.0;
    g_dm->Startx(dm, op);                    // nReset=1 → 内部走 RobotReturn2Pt()
    g_dm->m_decisionparamter.nReset = 0;     // 复位, 不影响比赛段 runFrame
}

WheelOut wheel(int car) {
    WheelOut w;
    if (g_dm && car >= 1 && car <= 5) {
        w.left  = g_dm->rbV[car].LeftValue;
        w.right = g_dm->rbV[car].RightValue;
    }
    return w;
}

int roleOfCar(int car)     { return (g_dm && car >= 1 && car <= 11) ? g_dm->currentResult[car] : 0; }
int formRole(int slot)     { return (g_dm && slot >= 1 && slot <= 5) ? g_dm->currentForm[slot] : 0; }
int rawRoleOfCar(int car)  { return (g_dm && car >= 1 && car <= 11) ? g_dm->oldResult[car] : 0; }   // 稳定化前 raw 分配(robotManager 快照)
int zoneNo()               { return g_dm ? g_dm->GetAreaNo(g_dm->ball) : 0; }
int formNo()               { return g_dm ? g_dm->dmformNo : 0; }
int endProcessFlag()       { return g_dm ? g_dm->EndProcessFlag : 0; }

void robotWorld(int car, double& x, double& y, double& theta) {
    if (g_dm && car >= 1 && car <= 11) { x = g_dm->Robot[car].x; y = g_dm->Robot[car].y; theta = g_dm->Robot[car].theta; }
    else { x = y = theta = 0; }
}
void ballWorld(double& x, double& y) {
    if (g_dm) { x = g_dm->ball.x; y = g_dm->ball.y; } else { x = y = 0; }
}
double ballVelocity()      { return g_dm ? g_dm->ballCharacter.velocity : 0.0; }
double ballAngle()         { return g_dm ? g_dm->ballCharacter.angle : 0.0; }
void   ballFormu(double& a, double& b, double& c) {
    if (g_dm) { a = g_dm->ballCharacter.Formu.a; b = g_dm->ballCharacter.Formu.b; c = g_dm->ballCharacter.Formu.c; }
    else { a = b = c = 0.0; }
}
// 联赛陪练风格注入: 运行时改旧全局 decisiondata(部分值旧代码每帧读, 如 [33][0] 协防线x,
// [12][2..3] 门将速度)。构造期建的评分表不受影响(那些在 Initialize 已固化)。
void   pokeDecisionData(int r, int c, double v) { if (r>=0&&r<100&&c>=0&&c<10) decisiondata[r][c] = v; }
double peekDecisionData(int r, int c) { return (r>=0&&r<100&&c>=0&&c<10) ? decisiondata[r][c] : 0.0; }

double secondpt() { return g_dm ? g_dm->secondpt : 0.0; }
double robotY1()  { return g_dm ? g_dm->robotY1  : 0.0; }
double robotY2()  { return g_dm ? g_dm->robotY2  : 0.0; }

void probeRole(int role, double rx, double ry, double rt,
               double bx, double by, double& out_l, double& out_r) {
    reset();                                   // 清跨帧 static, 保证各点独立
    // 静止球干净态(世界系, 直接写内部量, 绕过 Startx 的翻转)
    for (int i = 0; i < 12; ++i) { g_dm->Robot[i] = {1000, 1000, 0}; g_dm->OpponentRobot[i] = {1000, 1000, 0}; }
    g_dm->Robot[1] = {rx, ry, rt};             // 被测车
    g_dm->Robot[11] = {bx, by, 0};             // 球位(legacy 槽)
    g_dm->ball = {bx, by};
    g_dm->OpponentGoalKeeper = {150, 0};
    g_dm->ROBOTAMOUNT = 5;
    for (int i = 0; i < 7; ++i)  g_dm->oldBallPt[i]  = {bx, by};
    for (int i = 0; i < 14; ++i) g_dm->oldBallPtv[i] = {bx, by};
    g_dm->ballCharacter.velocity = 0.0;
    g_dm->ballCharacter.angle    = 0.0;
    g_dm->ballCharacter.Formu    = {0, 0, 0};
    g_dm->ballCharacter.proBall  = {bx, by};
    g_dm->EndProcessFlag = 0;
    g_dm->currentResult[1] = role;
    g_dm->rbV[1].LeftValue = g_dm->rbV[1].RightValue = 0;
    g_dm->callCharInterpret(1, role, &g_dm->rbV[1]);
    out_l = g_dm->rbV[1].LeftValue;
    out_r = g_dm->rbV[1].RightValue;
}

} // namespace oldframe
