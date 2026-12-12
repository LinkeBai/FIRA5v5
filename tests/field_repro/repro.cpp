/// @file repro.cpp
/// @brief 现场问题离线复现 —— 用 2026-07-14 21:24 现场日志 frame140 的真实盘面
/// 驱动引擎: 球(134.5,58.4)静止于对方半场, 全队龟缩己方半场。
/// 观察: 役2(主攻)车的轮速是否指向球? 各车是否有人去拿球?
/// g++ -std=c++17 -O1 -Isrc src/strategy/*.cpp src/core/Geometry.cpp src/core/Log.cpp \
///     tests/field_repro/repro.cpp -o tests/field_repro/repro.exe
#include "strategy/StrategyEngine.hpp"
#include <cstdio>
#include <cmath>

using namespace fira;
using fira::strategy::StrategyEngine;

static VisionResult vis(const Vec2 our[5], const double th[5],
                        const Vec2 opp[5], Vec2 ball) {
    VisionResult v;
    v.numOurRobots = 5; v.numOpponents = 5;
    for (int i = 0; i < 5; ++i) {
        v.robotIDs[i]  = i;
        v.ourRobots[i] = Pose2D{our[i].x, field::walltop - our[i].y, -th[i]};
        v.ourRobotsPixel[i] = Vec2{our[i].x * 8, our[i].y * 6};
        v.opponents[i] = Vec2{opp[i].x, field::walltop - opp[i].y};
    }
    v.ball = Vec2{ball.x, field::walltop - ball.y};
    v.ballVisible = true;
    return v;
}

int main() {
    // 现场 game_debug.log frame140 盘面(度→弧度)
    const double D = 3.14159265358979 / 180.0;
    Vec2 our[5] = {{13.7, 78.0}, {20.5, 92.3}, {61.2, 45.7}, {20.4, 84.5}, {3.5, 89.8}};
    double th[5] = {-125 * D, -95 * D, 137 * D, 85 * D, -93 * D};
    Vec2 opp[5] = {{160, 40}, {160, 90}, {180, 120}, {200, 60}, {214, 90}};  // 对手未记录, 摆常规防守
    Vec2 ball = {134.5, 58.4};

    // 简易差速运动学(同 match_sim): v=(L+R)/2 cm/s, ω=(R-L)/7.5 rad/s, dt=40ms。
    // 闭环积分我方 5 车位姿(球/对手静止), 看主攻是否真能跑到球边。
    auto run = [&](bool rescue) {
        Vec2 pos[5]; double ang[5];
        for (int i = 0; i < 5; ++i) { pos[i] = our[i]; ang[i] = th[i]; }
        GameConfig cfg;
        cfg.mode = GameMode::MiroSot;
        cfg.startMode = StartMode::NormalStart;
        cfg.startState = StartState::Attack;      // 其余增强全关
        cfg.attackRescue = rescue;
        StrategyEngine e;
        e.initialize(cfg);

        std::array<WheelVelocity, 12> out{};
        std::printf("\n== 主攻远球救援 %s ==\n", rescue ? "开" : "关(纯原版)");
        double minDist = 1e9;
        for (int f = 1; f <= 300; ++f) {
            e.step(vis(pos, ang, opp, ball), out);
            for (int i = 0; i < 5; ++i) {          // 闭环积分
                double v = (out[i+1].left + out[i+1].right) / 2.0;
                double w = (out[i+1].right - out[i+1].left) / 7.5;
                ang[i] += w * 0.04;
                pos[i].x += v * std::cos(ang[i]) * 0.04;
                pos[i].y += v * std::sin(ang[i]) * 0.04;
            }
            auto r = e.carRoles();
            int c2 = -1;
            for (int c = 1; c <= 5; ++c) if (r[c] == 2) c2 = c;
            if (c2 > 0) {
                double d = std::hypot(ball.x - pos[c2-1].x, ball.y - pos[c2-1].y);
                if (f > 40 && d < minDist) minDist = d;
                if (f % 30 == 0)
                    std::printf("F%-3d 役2=车%d pos(%.0f,%.0f) 距球%.0fcm  L%.1f R%.1f\n",
                        f, c2, pos[c2-1].x, pos[c2-1].y, d, out[c2].left, out[c2].right);
            }
        }
        std::printf("役2 距球最近 %.0f cm\n", minDist);
        return minDist;
    };
    double dOff = run(false);
    double dOn  = run(true);
    bool ok = dOn < 35.0;
    std::printf("\n关: 最近%.0fcm | 开: 最近%.0fcm  → %s\n",
                dOff, dOn, ok ? "救援开=主攻真到球边 ✓" : "救援开仍到不了球 ✗");
    return ok ? 0 : 1;
}
