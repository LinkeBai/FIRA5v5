/// @file avoid_oldref.cpp
/// @brief 旧版避障原语参照实现 —— 逐字编译的旧 CDecisionMakingx 之上的薄封装。
///
/// 唯一 include 旧版头的 TU。旧 DecisionMakingx.cpp / Geometry.cpp 作为独立源逐字
/// 编入(见 build_and_run.sh)。本文件持一个决策对象、每帧灌入世界系场景、直接调用
/// 旧避障方法。不做任何坐标翻转：旧避障方法本身在【世界系】(y 向上)工作(它们读
/// 成员 Robot[]/OpponentRobot[] 而非经 Startx 的图像系量)，与新版原语同系。
#include "pch.h"
#include "oldsrc/DecisionMakingx.h"
#include "avoid_oldref.hpp"
#include <cstdio>

// 旧全局 decisiondata 的定义处(DecisionMakingx.cpp:12 extern)。构造 Initialize()
// 时可能读取；载入旧版真身 decisiondata.dat 以求参数一致。
double decisiondata[100][10];

namespace {

// 派生类暴露避障方法(基类可能声明为 protected/public 均可经派生访问)。
struct DMx : public CDecisionMakingx {
    int cSelfRobots(dbROBOTPOSTURE* r, dbPOINT d, double s, dbLRWheelVelocity* v)  { return AvoidSelfRobots(r, d, s, v); }
    int cSelfRobotsM(dbROBOTPOSTURE* r, dbPOINT d, double s, dbLRWheelVelocity* v) { return AvoidSelfRobotsM(r, d, s, v); }
    int cSelfBump(dbROBOTPOSTURE* r, dbPOINT d, int f, dbLRWheelVelocity* v)       { return AvoidSelfBump(r, d, f, v); }
    int cAvoidBall(dbROBOTPOSTURE* r, dbPOINT b, dbPOINT p, dbLRWheelVelocity* v)  { return AvoidBall(r, b, p, v); }
    int cOpp(dbROBOTPOSTURE* r, dbPOINT d, double s, dbLRWheelVelocity* v)         { return AvoidOpponentRobots(r, d, s, v); }
    int cAll(dbROBOTPOSTURE* r, dbPOINT d, double s, dbLRWheelVelocity* v)         { return AvoidALLRobots(r, d, s, v); }
    int cAllM(dbROBOTPOSTURE* r, dbPOINT d, double s, double e, dbLRWheelVelocity* v) { return AvoidALLRobotsM(r, d, s, e, v); }
};

DMx* g_dm = nullptr;

void loadDecisionData(const char* path) {
    for (int i = 0; i < 100; ++i)
        for (int j = 0; j < 10; ++j) decisiondata[i][j] = 0.0;
    FILE* f = std::fopen(path, "rb");
    if (!f) return;
    std::fread(&decisiondata[0][0], sizeof(double), 1000, f);
    std::fclose(f);
}

// 把 team[5] 灌入 Robot[1..5]，ROBOTAMOUNT=5。
void setTeam(const double team[5][3]) {
    g_dm->ROBOTAMOUNT = 5;
    for (int i = 0; i < 5; ++i) {
        g_dm->Robot[i + 1].x = team[i][0];
        g_dm->Robot[i + 1].y = team[i][1];
        g_dm->Robot[i + 1].theta = team[i][2];
    }
}

// 把 opp[5] 灌入 OpponentRobot[1..5]。
void setOpp(const double opp[5][2]) {
    for (int i = 0; i < 5; ++i) {
        g_dm->OpponentRobot[i + 1].x = opp[i][0];
        g_dm->OpponentRobot[i + 1].y = opp[i][1];
        g_dm->OpponentRobot[i + 1].theta = 0.0;
    }
}

} // namespace

namespace avoidold {

void init() {
    loadDecisionData("tests/frame_diff/oldsrc/decisiondata.dat");
    delete g_dm;
    g_dm = new DMx();
}

W avoidSelfRobots(int selfIdx, const double team[5][3],
                  double dpx, double dpy, double samespeed) {
    setTeam(team);
    dbROBOTPOSTURE r{team[selfIdx][0], team[selfIdx][1], team[selfIdx][2]};
    dbPOINT d{dpx, dpy};
    dbLRWheelVelocity v{0.0, 0.0};
    g_dm->cSelfRobots(&r, d, samespeed, &v);
    return {v.LeftValue, v.RightValue};
}

W avoidSelfRobotsM(int selfIdx, const double team[5][3],
                   double dpx, double dpy, double samespeed) {
    setTeam(team);
    dbROBOTPOSTURE r{team[selfIdx][0], team[selfIdx][1], team[selfIdx][2]};
    dbPOINT d{dpx, dpy};
    dbLRWheelVelocity v{0.0, 0.0};
    g_dm->cSelfRobotsM(&r, d, samespeed, &v);
    return {v.LeftValue, v.RightValue};
}

W avoidSelfBump(int selfIdx, const double team[5][3], int flag,
                double baseL, double baseR) {
    setTeam(team);
    dbROBOTPOSTURE r{team[selfIdx][0], team[selfIdx][1], team[selfIdx][2]};
    dbPOINT d{0.0, 0.0};
    dbLRWheelVelocity v{baseL, baseR};
    g_dm->cSelfBump(&r, d, flag, &v);
    return {v.LeftValue, v.RightValue};
}

W avoidBall(double rx, double ry, double rt,
            double bx, double by, double px, double py,
            double baseL, double baseR) {
    dbROBOTPOSTURE r{rx, ry, rt};
    dbPOINT b{bx, by}, p{px, py};
    dbLRWheelVelocity v{baseL, baseR};
    g_dm->cAvoidBall(&r, b, p, &v);
    return {v.LeftValue, v.RightValue};
}

W avoidOpponents(double rx, double ry, double rt,
                 const double opp[5][2], int numOpp,
                 double dpx, double dpy, double samespeed,
                 double baseL, double baseR) {
    (void)numOpp;
    g_dm->ROBOTAMOUNT = 5;
    setOpp(opp);
    dbROBOTPOSTURE r{rx, ry, rt};
    dbPOINT d{dpx, dpy};
    dbLRWheelVelocity v{baseL, baseR};
    g_dm->cOpp(&r, d, samespeed, &v);
    return {v.LeftValue, v.RightValue};
}

W avoidAllRobots(int selfIdx, const double team[5][3],
                 const double opp[5][2], int numOpp,
                 double dpx, double dpy, double samespeed,
                 double baseL, double baseR) {
    (void)numOpp;
    setTeam(team);
    setOpp(opp);
    dbROBOTPOSTURE r{team[selfIdx][0], team[selfIdx][1], team[selfIdx][2]};
    dbPOINT d{dpx, dpy};
    dbLRWheelVelocity v{baseL, baseR};
    g_dm->cAll(&r, d, samespeed, &v);
    return {v.LeftValue, v.RightValue};
}

W avoidAllRobotsM(int selfIdx, const double team[5][3],
                  const double opp[5][2], int numOpp,
                  double dpx, double dpy, double samespeed, double endspeed,
                  double baseL, double baseR) {
    (void)numOpp;
    setTeam(team);
    setOpp(opp);
    dbROBOTPOSTURE r{team[selfIdx][0], team[selfIdx][1], team[selfIdx][2]};
    dbPOINT d{dpx, dpy};
    dbLRWheelVelocity v{baseL, baseR};
    g_dm->cAllM(&r, d, samespeed, endspeed, &v);
    return {v.LeftValue, v.RightValue};
}

} // namespace avoidold
