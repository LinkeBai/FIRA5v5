/// @file scenario_check.cpp
/// @brief 策略场景检查器 — 喂固定"球+5车"场景，跑完整 StrategyEngine::step，
///        输出每车角色/目标/轮速，供人核对策略决策是否正确。
/// @date 2026-07-12
///
/// 与 strategy_sim 不同：这里跑 *完整* 决策链 step()（preProcess → 区域 →
/// 阵型 → 角色分配 → actProcess → executeRole），而非单个 executeRole。
///
/// 用法:  scenario_check [logfile]
///   默认 log 落到 tests/scenario_check/scenario_check.log

#include "core/Types.hpp"
#include "strategy/StrategyEngine.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>

using namespace fira;
using fira::strategy::StrategyEngine;



// ── 角色号 → 中文名（照抄 src/ui/FieldViewWidget.cpp 的 roleShortName）──
static const char* roleShortName(int r) {
    switch (r) {
    case 0:  return "静止";
    case 1:  return "边推球";
    case 2:  return "撞墙射";
    case 3:  return "扫球";
    case 4:  return "后卫";
    case 5:  return "上垂防";
    case 6:  return "下垂防";
    case 7:  return "上跟球";
    case 8:  return "下跟球";
    case 9:  return "上挡球";
    case 10: return "下挡球";
    case 11: return "直冲射";
    case 12: return "守门";
    case 13: return "上协助";
    case 14: return "下协助";
    case 15: return "上护球";
    case 16: return "下护球";
    case 17: case 18: case 19: case 25: return "定点防";
    case 20: return "上小垂";
    case 21: return "下小垂";
    case 22: return "下垂防";
    case 23: case 24: return "辅助防";
    case 26: return "扫球";
    case 27: return "上垂防";
    case 28: case 29: return "角球等";
    case 30: return "上斜射";
    case 31: return "下斜射";
    case 32: return "后卫";
    case 33: return "助后卫";
    case 38: return "中场追";
    case 47: return "上区跟";
    case 48: return "下区跟";
    case 50: return "门前站";
    case 60: return "全场助";
    case 61: return "中前卫";
    case 62: case 63: return "协防";
    case 66: return "上协冲";
    case 67: return "下协冲";
    case 68: return "全场射";
    default: return "[?]";
    }
}

// ── 轮速 → 动作提示 ──
static const char* actionHint(double L, double R) {
    if (std::fabs(L) < 3.0 && std::fabs(R) < 3.0) return "停";
    if (std::fabs(L - R) <= 8.0) return (L + R > 0) ? "前进" : "后退";
    return "转向";
}

// ── 场景定义 ──
struct Scenario {
    const char* name;
    double bx, by;   // 球（屏幕系）
    bool   ballVis;
    struct { double x, y, th; } car[5];  // th=度
};

// 固定 5 车布局（所有场景共用）
#define CARS \
    {{15,90,0},{55,130,0},{55,50,0},{100,110,0},{100,70,0}}

static Scenario SCENES[] = {
    {"我方门前",     30,  90, true, CARS},
    {"我方半场中路", 70,  90, true, CARS},
    {"中圈",         110, 90, true, CARS},
    {"对方半场",     160, 90, true, CARS},
    {"对方门前",     200, 90, true, CARS},
    {"贴边线",       110, 160, true, CARS},
    {"对方角球",     205, 160, true, CARS},
};

static int g_checks = 0;
static int g_nonFinite = 0;

int main(int argc, char** argv) {
    std::string logPath = (argc > 1) ? argv[1]
                                      : "tests/scenario_check/scenario_check.log";
    std::ofstream log(logPath);

    auto emit = [&](const std::string& s) {
        std::cout << s;
        log << s;
    };

    const int nScenes = sizeof(SCENES) / sizeof(SCENES[0]);
    const int kWarmupFrames = 80;  // > 50 帧越过开球归位阶段，让跨帧滤波稳定

    for (int si = 0; si < nScenes; ++si) {
        const Scenario& sc = SCENES[si];

        // 每场景一个全新引擎实例
        StrategyEngine engine;
        engine.initialize(GameConfig{});   // 默认：NormalStart / Attack / Left

        // 构造该场景的 VisionResult
        VisionResult vision;
        vision.numOurRobots = 5;
        for (int i = 0; i < 5; ++i) {
            vision.ourRobots[i] = Pose2D(sc.car[i].x, sc.car[i].y,
                                         sc.car[i].th * fira::PI / 180.0);
            vision.robotIDs[i]  = i;
            vision.ourRobotsPixel[i] = Vec2{0, 0};
        }
        vision.numOpponents = 0;
        vision.ball        = Vec2{sc.bx, sc.by};
        vision.ballPixel   = Vec2{0, 0};
        vision.ballVisible = sc.ballVis;

        // 同场景连跑多帧，取最后一帧（越过归位/稳定化过程）
        std::array<WheelVelocity, 12> out{};
        for (int f = 0; f < kWarmupFrames; ++f) {
            out = std::array<WheelVelocity, 12>{};
            engine.step(vision, out);
        }

        auto roles   = engine.carRoles();
        auto targets = engine.carTargets();

        char buf[256];
        std::snprintf(buf, sizeof(buf),
            "\n=== 场景%d: %s  ball(%.0f,%.0f) ===\n",
            si + 1, sc.name, sc.bx, sc.by);
        emit(buf);

        for (int c = 1; c <= 5; ++c) {
            double L = out[c].left, R = out[c].right;
            g_checks++;
            if (!std::isfinite(L) || !std::isfinite(R)) g_nonFinite++;
            int role = roles[c];
            std::snprintf(buf, sizeof(buf),
                "car%d role=%d(%s) 目标(%.1f,%.1f) 动作=%s L=%.1f R=%.1f\n",
                c, role, roleShortName(role),
                targets[c].x, targets[c].y,
                actionHint(L, R), L, R);
            emit(buf);
        }
    }

    char tail[128];
    std::snprintf(tail, sizeof(tail),
        "\nSELF-CHECK: %s  (checks=%d nonFinite=%d)\n",
        (g_nonFinite == 0) ? "PASS" : "FAIL", g_checks, g_nonFinite);
    emit(tail);

    return (g_nonFinite == 0) ? 0 : 1;
}
