/// @file golden_test.cpp
/// @brief Golden Master 对照测试 —— 证明新版运动函数与旧版【逐位一致】
/// @date 2026-07-12
///
/// 原理（2026-07-12 修正）：旧版 Startx 已把视觉(图像系)翻成世界系(walltop-y)后
/// 才进 charInterpret，所以【旧版 charInterpret 和运动函数都在世界系】，与新版一致。
/// 生产两边都喂【世界系】。正确判据：old(世界系) == new(世界系)。每个运动函数须逐字
/// 复现旧版【各自的】内部约定(N/NPTC/M 内部翻 y=180-y/θ=2π-θ；PD族/Move2Pt 直接 cos(θ-π/2))。

#include "oldref.hpp"
#include "core/Types.hpp"
#include "strategy/MotionControl.hpp"

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

using namespace fira;

static constexpr double EPS = 1e-4;   // 真逻辑差异 >>1；浮点噪声 <1e-10

struct Stat { int total = 0, match = 0, mismatch = 0, printed = 0; double maxErr = 0; };

// 两边都喂世界系（=生产真实喂法）。旧版函数各自内部按需翻转，不在这里翻。
static oldref::dbROBOTPOSTURE toImg(Pose2D w) { return { w.x, w.y, w.theta }; }
static oldref::dbPOINT        toImg(Vec2 w)   { return { w.x, w.y }; }

// 通用比对：old/new 各自算出轮速后逐位比较
static void cmp(Stat& s, const char* name, Pose2D rw, Vec2 tw,
                oldref::dbLRWheelVelocity wo, WheelVelocity wn, const std::string& extra) {
    double e = std::fmax(std::fabs(wo.LeftValue - wn.left), std::fabs(wo.RightValue - wn.right));
    s.total++;
    if (e > s.maxErr) s.maxErr = e;
    if (e <= EPS) { s.match++; return; }
    s.mismatch++;
    if (s.printed < 6) {
        s.printed++;
        double d = std::sqrt((tw.x - rw.x) * (tw.x - rw.x) + (tw.y - rw.y) * (tw.y - rw.y));
        std::printf("  [MISMATCH %s] robot(%.0f,%.0f,%.2f) tgt(%.0f,%.0f) dist=%.1f %s\n"
                    "     old=(%.4f,%.4f) new=(%.4f,%.4f) err=%.4f\n",
                    name, rw.x, rw.y, rw.theta, tw.x, tw.y, d, extra.c_str(),
                    wo.LeftValue, wo.RightValue, wn.left, wn.right, e);
    }
}

int main() {
    std::vector<double> rx = {20, 60, 110, 160, 200};
    std::vector<double> ry = {30, 90, 150};
    std::vector<double> rth = {0.0, 0.5, 1.5708, 2.5, 3.14159, 4.0, 5.5};
    std::vector<double> dists = {5, 15, 26, 40, 80};
    std::vector<double> bearings; for (int k = 0; k < 8; ++k) bearings.push_back(k * PI / 4.0);
    std::vector<double> sames = {50, 80};
    std::vector<double> ends  = {0, 15};

    // 每个函数一个 Stat；用 lambda 封装"给定场景跑 old+new 并比对"
    Stat sCircle, sPD, sChamp, sChampN, sGoal, sLimit, sN, sNPTC, sM, sMove0, sMoveS;

    for (double x : rx) for (double y : ry) for (double th : rth)
    for (double d : dists) for (double b : bearings) {
        Pose2D rw{x, y, th};
        Vec2   tw{x + d * std::cos(b), y + d * std::sin(b)};
        auto ri = toImg(rw); auto ti = toImg(tw);

        // 无速度参数的函数（每场景跑一次）
        { oldref::dbLRWheelVelocity o{0,0}; oldref::Move2Pt(&ri, ti, &o);
          WheelVelocity n{0,0}; strategy::moveToPoint(rw, tw, n);
          cmp(sMove0, "moveToPoint", rw, tw, o, n, ""); }
        { oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionN(&ri, ti, 60, &o);
          WheelVelocity n{0,0}; strategy::toPositionN(rw, tw, 60, n);
          cmp(sN, "toPositionN", rw, tw, o, n, "same=60"); }
        { oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionNPTC(&ri, ti, 60, &o);
          WheelVelocity n{0,0}; strategy::toPositionNPTC(rw, tw, 60, n);
          cmp(sNPTC, "toPositionNPTC", rw, tw, o, n, "same=60"); }
        { oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionM(&ri, ti, 60, &o);
          WheelVelocity n{0,0}; strategy::toPositionM(rw, tw, 60, n);
          cmp(sM, "toPositionM", rw, tw, o, n, "same=60"); }

        for (double s : sames) {
          // 带单速度参数
          { oldref::dbLRWheelVelocity o{0,0}; oldref::Move2Pt(&ri, ti, s, &o);
            WheelVelocity n{0,0}; strategy::moveToPoint(rw, tw, s, n);
            cmp(sMoveS, "moveToPoint(s)", rw, tw, o, n, "s=" + std::to_string((int)s)); }
          { oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionPDchampionnew(&ri, ti, s, &o);
            WheelVelocity n{0,0}; strategy::toPositionPDChampionNew(rw, tw, s, n);
            cmp(sChampN, "champNew", rw, tw, o, n, "end=" + std::to_string((int)s)); }

          for (double e : ends) {
            { oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionPD(&ri, ti, s, e, &o);
              WheelVelocity n{0,0}; strategy::toPositionPD(rw, tw, s, e, n);
              cmp(sPD, "toPositionPD", rw, tw, o, n, "s/e"); }
            // champion 近距离分支(distance<=distancelimit，最大35)有【已记录的
            // 主动偏离】：老版 (4/5)整数除法=0(纯转向)，新版已修为0.8。故此处只在
            // 远距离分支(d>36)断言逐位一致；近距离差异是设计内的(见 PORT_DEVIATIONS.md)。
            if (d > 36.0) {
              oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionPDchampion(&ri, ti, s, e, &o);
              WheelVelocity n{0,0}; strategy::toPositionPDChampion(rw, tw, s, e, n);
              cmp(sChamp, "champion(远)", rw, tw, o, n, "s/e");
            }
            { oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionPDGoal(&ri, ti, s, e, &o);
              WheelVelocity n{0,0}; strategy::toPositionPDGoal(rw, tw, s, e, n);
              cmp(sGoal, "goal", rw, tw, o, n, "s/e"); }
            { oldref::dbLRWheelVelocity o{0,0}; oldref::ToPositionPDlimit(&ri, ti, s, e, &o);
              WheelVelocity n{0,0}; strategy::toPositionPDLimit(rw, tw, s, e, n);
              cmp(sLimit, "limit", rw, tw, o, n, "s/e"); }
          }
        }
    }

    // driveCircle: radius,speed→轮速（无位姿，单独网格）
    for (double R : {-40.0,-20.0,0.0,15.0,30.0,60.0}) for (double sp : {-80.0,-50.0,50.0,80.0}) {
        oldref::dbLRWheelVelocity o{0,0}; oldref::Circle(R, sp, &o);
        WheelVelocity n{0,0}; strategy::driveCircle(R, sp, n);
        cmp(sCircle, "driveCircle", Pose2D{0,0,0}, Vec2{R,sp}, o, n, "R/sp");
    }
    struct Row { const char* name; Stat* s; };
    std::vector<Row> rows = {
        {"toPositionPD",            &sPD},   {"toPositionPDChampion",    &sChamp},
        {"toPositionPDChampionNew", &sChampN},{"toPositionPDGoal",       &sGoal},
        {"toPositionPDLimit",       &sLimit},{"toPositionN",             &sN},
        {"toPositionNPTC",          &sNPTC},{"toPositionM",             &sM},
        {"moveToPoint(no-speed)",   &sMove0},{"moveToPoint(speed)",      &sMoveS},{"driveCircle",             &sCircle},
    };
    std::printf("\n=== Golden Master 逐位一致对照 ===\n");
    std::printf("%-26s %8s %8s %8s %12s\n", "函数", "场景", "一致", "不匹配", "最大误差");
    int totalMis = 0;
    for (auto& r : rows) {
        std::printf("%-26s %8d %8d %8d %12.3g  %s\n", r.name, r.s->total, r.s->match,
                    r.s->mismatch, r.s->maxErr, r.s->mismatch == 0 ? "PASS" : "FAIL");
        totalMis += r.s->mismatch;
    }
    std::printf("--------------------------------------------------------------\n");
    std::printf("总判定: %s (eps=%.0e)\n", totalMis == 0 ? "全部逐位一致 ✅" : "有偏差 ❌，见上", EPS);
    return totalMis == 0 ? 0 : 1;
}
