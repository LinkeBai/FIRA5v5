/// @file test_unstick.cpp
/// @brief 互撞解锁(config.mutualUnstick)确定性单元验证。
///
/// 场景对应 2026-07-15 真机实锤(game_debug.log 三起):
///   ① 两进攻车贴死(距8cm)争同一球, 双方指令非零但物理锁死(位置喂静止)
///      → 期望: ~20帧内离球远者收到倒车让位指令(双轮均负), 近者不受扰;
///   ② 让位期喂"已分离"盘面 → 期望: 提前释放(指令回归角色输出, 不再倒车);
///   ③ 同盘面 config.mutualUnstick=false → 期望: 全程无倒车接管(逐位原版)。
///
/// g++ -std=c++17 -O1 -Isrc src/strategy/*.cpp src/core/Geometry.cpp src/core/Log.cpp \
///     tests/unstick/test_unstick.cpp -o tests/unstick/test_unstick.exe
#include "strategy/StrategyEngine.hpp"
#include <cstdio>
#include <cmath>

using namespace fira;
using fira::strategy::StrategyEngine;

static int failures = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { std::printf("  FAIL: %s\n", msg); ++failures; } \
    else         { std::printf("  ok:   %s\n", msg); } \
} while (0)

// 盘面: 车1/车2 在对方半场顶角贴死(纵向 8cm), 球在两车前方 12cm; 车3/4/5 后场远离。
// 视觉喂图像系(y 会被 preProcess 翻转): 世界系 y=170 → 图像 y=10。
static VisionResult makeJamVision(double sep, double car1x) {
    VisionResult v{};
    v.numOurRobots = 5;
    auto put = [&](int i, int id, double wx, double wy, double th) {
        v.robotIDs[i] = id;
        v.ourRobots[i] = Pose2D{wx, 180.0 - wy, -th};   // 反向预补偿 preProcess 翻转
    };
    put(0, 0, car1x, 165.0, 0.0);          // 车1 朝 +x
    put(1, 1, car1x, 165.0 - sep, 0.0);    // 车2 在其下方 sep cm, 朝 +x
    put(2, 2, 30.0, 60.0, 0.0);
    put(3, 3, 30.0, 120.0, 0.0);
    put(4, 4, 8.0, 90.0, 0.0);
    v.ball = Vec2{car1x + 12.0, 180.0 - 160.0};        // 球更近车2(y=160): 车1=离球远者
    v.ballVisible = true;
    v.numOpponents = 0;
    return v;
}

static bool isReverse(const WheelVelocity& w) {
    return w.left < -20.0 && w.right < -20.0;
}

int main() {
    GameConfig cfg;
    cfg.mutualUnstick = true;

    // ── ① 触发: 贴死+静止+有指令, ~20帧内车1(离球远)倒车让位 ──
    {
        StrategyEngine eng;
        eng.initialize(cfg);
        std::array<WheelVelocity, 12> out{};
        int trigFrame = -1;
        for (int f = 1; f <= 60 && trigFrame < 0; ++f) {
            eng.step(makeJamVision(8.0, 150.0), out);
            if (isReverse(out[1])) trigFrame = f;
        }
        std::printf("① 触发帧: %d (期望 20~25)\n", trigFrame);
        CHECK(trigFrame >= 20 && trigFrame <= 25, "贴死0.8s后触发让位(不早不晚)");
        CHECK(!isReverse(out[2]), "近球方(车2)不被接管");
        CHECK(eng.unstickCount() >= 1, "触发计数≥1");
    }

    // ── ② 释放: 让位数帧后喂"已分离"盘面 → 倒车接管停止 ──
    {
        StrategyEngine eng;
        eng.initialize(cfg);
        std::array<WheelVelocity, 12> out{};
        for (int f = 1; f <= 22; ++f) eng.step(makeJamVision(8.0, 150.0), out);
        CHECK(isReverse(out[1]), "第22帧处于让位期");
        eng.step(makeJamVision(30.0, 150.0), out);   // 拉开到 30cm
        eng.step(makeJamVision(30.0, 150.0), out);
        CHECK(!isReverse(out[1]), "分离>16cm 即释放(指令回归角色链)");
    }

    // ── ③ 开关关 = 逐位原版: 同盘面 60 帧, 永不出现倒车接管 ──
    {
        GameConfig off = cfg;
        off.mutualUnstick = false;
        StrategyEngine eng;
        eng.initialize(off);
        std::array<WheelVelocity, 12> out{};
        bool everReverse = false;
        for (int f = 1; f <= 60; ++f) {
            eng.step(makeJamVision(8.0, 150.0), out);
            if (isReverse(out[1]) && isReverse(out[2])) everReverse = true;
        }
        CHECK(!everReverse, "开关关: 全程无双负轮接管");
        CHECK(eng.unstickCount() == 0, "开关关: 触发计数=0");
    }

    std::printf(failures ? "\nRESULT FAIL (%d)\n" : "\nRESULT PASS\n", failures);
    return failures ? 1 : 0;
}
