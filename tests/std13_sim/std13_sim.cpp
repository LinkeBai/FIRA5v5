// 13取7 适配层闭环仿真: 按 5V5 VisionResult 的约定(世界 cm, y 向下, 朝向为图像系)
// 生成视觉输入, 经 fira::std13::Runner 得到轮速, 差速车+球物理推进。
// 用途: 验证 Runner 的坐标/朝向转换与旧决策代码接对了(转错会原地打转或跑反)。
// 用法: std13_sim [N=60] [r2=15] [rightHalf=0]
#ifdef STD13_FROZEN_REFERENCE
#include "reference_runner.hpp"
#else
#include "std13/Std13Runner.hpp"
#endif
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace fira;

struct Res { bool goal = false, early = false, stopped = false, fullLaps = true; int circled = 0, hits = 0, visited = 0; double t = 0, crossingY = 0; };

static Res runOnce(const std::array<int, 7>& sel, double r2, bool rightHalf) {
    std13::Params p;
    if(const char* v=std::getenv("STD13_SPEED_LINE")) p.speedLine=std::atof(v);
    if(const char* v=std::getenv("STD13_SPEED_CIRCLE")) p.speedCircle=std::atof(v);
    if(const char* v=std::getenv("STD13_SPEED_SHOOT")) p.speedShoot=std::atof(v);
    p.smallRadius = std::getenv("STD13_BIG_RADIUS")==nullptr;
#ifndef STD13_FROZEN_REFERENCE
    if(std::getenv("STD13_BASELINE_TRANSITIONS")) p.smoothTransitions=false;
#endif
    p.robotNo = 1; p.r2 = r2; p.rightHalf = rightHalf;
    if (const wchar_t* ld = _wgetenv(L"STD13_LOG")) p.logDir = ld;   // 生成轨迹 CSV 供 analyze.py 自测
    for (int k : sel) p.selected[k] = true;
    std13::Runner run;
    run.prepare(p);

    // 物理世界用"我方视角"(左半场, y 向上)建模, 右半场时整体镜像给视觉
    double obsX[7], obsY[7];
    for (int k = 0; k < 7; ++k) { obsX[k] = std13::kPointX[sel[k]]; obsY[k] = std13::kPointY[sel[k]]; }
    double rx = 37.5, ry = 90, rth = 0, bx = 185, by = 90, bvx = 0, bvy = 0;
    auto scenario=[](const char* key,double fallback) {
        const char* value=std::getenv(key);return value?std::atof(value):fallback;
    };
    rx=scenario("STD13_START_X",rx);ry=scenario("STD13_START_Y",ry);rth=scenario("STD13_START_THETA",rth);
    bx=scenario("STD13_BALL_X",bx);by=scenario("STD13_BALL_Y",by);
    const double turnGain=scenario("STD13_TURN_GAIN",1.0);
    const double RR = 4, BR = 2.15, OR = 4, dt = 1.0 / 60;
    // Defaults preserve the recorded baseline. Extra latency is an explicit
    // robustness scenario, not a claimed calibration of the physical robot.
    const int delayFrames = std::getenv("STD13_DELAY_FRAMES") ? std::clamp(std::atoi(std::getenv("STD13_DELAY_FRAMES")),0,30) : 2;
    double qL[31] = {}, qR[31] = {};
    bool reversedLast=false;
    Res r; bool inHit[7] = {}, approached[7] = {};
    double winding[7]={},minWinding[7]={},maxWinding[7]={}; int verified=0;
    for (int f = 0; f < 60 * 90; ++f) {
        if(!reversedLast && run.status().circled==6 && std::getenv("STD13_LAST_REVERSE")) {
            rth+=PI;reversedLast=true;
            std::fill(std::begin(qL),std::end(qL),0);std::fill(std::begin(qR),std::end(qR),0);
        }
        VisionResult v{};v.timestamp=(f+1)*dt;
        // 我方视角(y上) → 真实场地(右半场则镜像) → 图像系(y下, 朝向取反)
        double wx = rx, wy = ry, wth = rth, wbx = bx, wby = by;
        if (rightHalf) { wx = 220 - wx; wy = 180 - wy; wth += PI; wbx = 220 - wbx; wby = 180 - wby; }
        v.numOurRobots = 1;
        v.robotIDs[0] = 0;
        double headingNoise=0;
        if(const char* nv=std::getenv("STD13_HEADING_NOISE")) headingNoise=std::atof(nv)*std::sin(f*.71);
        v.ourRobots[0] = Pose2D(wx, 180 - wy, -(wth+headingNoise));
        v.ball = Vec2(wbx, 180 - wby);
        v.ballVisible = true;
        std::array<WheelVelocity, 12> cmd{};
        run.step(v, cmd);
        double L = std::clamp(cmd[1].left, -125.0, 125.0), R = std::clamp(cmd[1].right, -125.0, 125.0);
        for (int i = delayFrames; i > 0; --i) { qL[i] = qL[i - 1]; qR[i] = qR[i - 1]; }
        qL[0] = L; qR[0] = R;
        const double vl = qL[delayFrames], vr = qR[delayFrames], vv = (vl + vr) / 2, w = turnGain * (vr - vl) / 7.0;
        const double px = rx, py = ry;
        rth += w * dt; rx += vv * std::cos(rth) * dt; ry += vv * std::sin(rth) * dt;
        rx = std::clamp(rx, RR, 220 - RR); ry = std::clamp(ry, RR, 180 - RR);
        for (int k = 0; k < 7; ++k) {
            double dx = rx - obsX[k], dy = ry - obsY[k], d = std::hypot(dx, dy);
            if (d < RR + OR) { if (!inHit[k]) { r.hits++; inHit[k] = true; if (std::getenv("STD13_DIAG")) std::printf("collision obstacle=%c t=%.2f completed=%d shooting=%d x=%.2f y=%.2f\n", char('A'+sel[k]), f*dt, run.status().circled, run.status().shooting, rx, ry); } rx = obsX[k] + dx / d * (RR + OR); ry = obsY[k] + dy / d * (RR + OR); }
            else inHit[k] = false;
        }
        // Independent geometric audit; never trust the controller counter alone.
        for(int k=0;k<7;++k) {
            double before=std::hypot(px-obsX[k],py-obsY[k]);
            double after=std::hypot(rx-obsX[k],ry-obsY[k]);
            approached[k]=approached[k] || after<=r2+2.0;
            if(std::abs(before-r2)<2 && std::abs(after-r2)<2)
                { winding[k]+=std::remainder(std::atan2(ry-obsY[k],rx-obsX[k])-std::atan2(py-obsY[k],px-obsX[k]),2*PI);
            minWinding[k]=std::min(minWinding[k],winding[k]);maxWinding[k]=std::max(maxWinding[k],winding[k]); }
        }
        if(run.status().circled>verified) {
            const auto& order=run.status().order;
            if(verified>=int(order.size())) r.fullLaps=false;
            else for(int k=0;k<7;++k) if(char('A'+sel[k])==order[verified])
                r.fullLaps=r.fullLaps && maxWinding[k]-minWinding[k]>=2*PI-0.05;
            verified=run.status().circled;
        }
        double dx = bx - rx, dy = by - ry, d = std::hypot(dx, dy);
        if (d < RR + BR + 1) {
            if (!run.status().shooting) r.early = true;
            double nx = dx / d, ny = dy / d, vn = ((rx - px) * nx + (ry - py) * ny) / dt, bn = bvx * nx + bvy * ny;
            if (vn > bn) { bvx += (1.6 * vn - bn) * nx; bvy += (1.6 * vn - bn) * ny; }
            bx = rx + nx * (RR + BR + 1); by = ry + ny * (RR + BR + 1);
        }
        bx += bvx * dt; by += bvy * dt; bvx *= 0.985; bvy *= 0.985;
        if (by < BR || by > 180 - BR) { by = std::clamp(by, BR, 180 - BR); bvy = -bvy * 0.6; }
        if (bx < BR) { bx = BR; bvx = -bvx * 0.6; }
        // Fixed central goalkeeper: 8 cm square at (215,90), expanded by ball radius.
        const double nearestX=std::clamp(bx,211.0,219.0);
        const double nearestY=std::clamp(by,86.0,94.0);
        const double kdx=bx-nearestX,kdy=by-nearestY,kdist=std::hypot(kdx,kdy);
        if(kdist<BR) {
            double nx=kdist>1e-8?kdx/kdist:-1,ny=kdist>1e-8?kdy/kdist:0;
            bx=nearestX+nx*BR;by=nearestY+ny*BR;
            double vn=bvx*nx+bvy*ny;
            if(vn<0) {bvx-=1.55*vn*nx;bvy-=1.55*vn*ny;}
        }
        if(bx>220-BR) {
            const bool insidePosts=by>=70+BR && by<=110-BR;
            if(insidePosts) {
                if(bx>=220+BR) {
                    r.goal=true;r.crossingY=by;r.t=(f+1)*dt;
                    // Deliver the actual crossing observation, then verify the production
                    // controller latches Finished and emits zero wheel velocities.
                    double gx=bx,gy=by;
                    if(rightHalf) {gx=220-gx;gy=180-gy;}
                    v.ball=Vec2(gx,180-gy);
                    run.step(v,cmd);
                    r.stopped=run.status().goal && std::abs(cmd[1].left)<1e-9 && std::abs(cmd[1].right)<1e-9;
                    break;
                }
            } else {bx=220-BR;bvx=-std::abs(bvx)*0.6;}
        }
    }
    for(bool seen:approached) r.visited+=seen;
    r.circled = run.status().circled;
    return r;
}

int main(int argc, char** argv) {
    const bool exhaustive=argc>4 && std::atoi(argv[4])!=0;
    const char* fixed=std::getenv("STD13_POINTS");
    if(fixed && exhaustive) {std::fprintf(stderr,"fixed points cannot be exhaustive\n");return 2;}
    const int N = fixed?1:exhaustive?1716:(argc > 1 ? std::atoi(argv[1]) : 60);
    std::vector<std::array<int,7>> combinations;
    if(exhaustive) for(int mask=0;mask<(1<<13);++mask) {
        std::array<int,7> ids{};int n=0;
        for(int i=0;i<13;++i) if(mask&(1<<i)) {if(n<7) ids[n]=i;++n;}
        if(n==7) combinations.push_back(ids);
    }
    FILE* cases = nullptr;
    if(const char* path=std::getenv("STD13_CASE_REPORT")) {
        cases=std::fopen(path,"w");
        if(!cases) {std::perror("case report");return 2;}
        std::fprintf(cases,"points,goal,stopped,circled,early,hits,corner,time_s,strict20,visited\n");
    }
    const double r2 = argc > 2 ? std::atof(argv[2]) : 15;
    const bool right = argc > 3 && std::atoi(argv[3]) != 0;
    std::mt19937 rng(7);
    int ok = 0, clean = 0, corners=0, fullLapRuns=0, strictUnder20=0; double tsum = 0, maxSuccessTime=0;
    for (int t = 0; t < N; ++t) {
        std::array<int, 13> idx; for (int i = 0; i < 13; ++i) idx[i] = i;
        std::shuffle(idx.begin(), idx.end(), rng);
        std::array<int, 7> sel; std::copy(idx.begin(), idx.begin() + 7, sel.begin());
        std::sort(sel.begin(), sel.end());
        if(exhaustive) sel=combinations[t];
        if(fixed) {
            std::string chosen=fixed;
            if(chosen.size()!=7) return 2;
            std::sort(chosen.begin(),chosen.end());
            for(int k=0;k<7;++k) {
                if(chosen[k]<'A'||chosen[k]>'M'||(k && chosen[k]==chosen[k-1])) return 2;
                sel[k]=chosen[k]-'A';
            }
        }
        Res r = runOnce(sel, r2, right);
        const bool good = r.goal && r.stopped && r.fullLaps && r.circled >= 7 && r.visited == 7 && !r.early;
        fullLapRuns += r.fullLaps && r.circled>=7;
        const bool corner=(r.crossingY>=72.15 && r.crossingY<=78)||(r.crossingY>=102 && r.crossingY<=107.85);
        strictUnder20 += good && r.hits==0 && corner && r.t<=20;
        if(cases) {
            for(int k:sel) std::fprintf(cases,"%c",'A'+k);
            std::fprintf(cases,",%d,%d,%d,%d,%d,%d,%.6f,%d,%d\n",r.goal,r.stopped,r.circled,r.early,r.hits,corner,r.t,
                         int(good && r.hits==0 && corner && r.t<=20),r.visited);
        }
        if(good) maxSuccessTime=std::max(maxSuccessTime,r.t);
        corners += good && ((r.crossingY>=72.15 && r.crossingY<=78) || (r.crossingY>=102 && r.crossingY<=107.85));
        ok += good; clean += good && r.hits == 0; if (good) tsum += r.t;
        if (!good) { std::printf("  fail "); for (int k : sel) std::printf("%c", 'A' + k);
                     std::printf(" goal=%d circled=%d early=%d hits=%d\n", r.goal, r.circled, r.early, r.hits); }
    }
    std::printf("std13 Runner 闭环: %s半场 r2=%.0f  成功 %d/%d  零碰撞 %d/%d  平均 %.1fs\n",
                right ? "右" : "左", r2, ok, N, clean, N, ok ? tsum / ok : 0);
    std::printf("Strict corner band hits: %d/%d\n",corners,N);
    std::printf("Full-360 runs (required geometric audit): %d/%d\n",fullLapRuns,N);
    std::printf("Strict clean corner <=20s: %d/%d; slowest successful: %.2fs\n",strictUnder20,N,maxSuccessTime);
    if(cases) std::fclose(cases);
    const bool anyGoal=std::getenv("STD13_ANY_GOAL")!=nullptr;
    const bool require20 = std::getenv("STD13_REQUIRE_20S") != nullptr;
    return ok == N && clean == N && (anyGoal || corners == N) && (!require20 || strictUnder20 == N) ? 0 : 1;
}



