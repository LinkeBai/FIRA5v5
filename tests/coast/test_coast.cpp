/// @file test_coast.cpp
/// @brief 保险·丢失滑行(config.lostCarCoast)确定性单元验证。
///
/// 场景对应 2026-07-16 真机实锤: 阈值边缘识别抖动(5车只认1~3台)→安全规则
/// 当帧零指令→车抽搐/趴窝(空场绕圈不射门的病根之一)。
///   ① 开关开: 主攻车识别闪断 8 帧(≤12帧窗) → 期望: 指令持续非零(按最后
///      已知位姿续行), 恢复识别后照常;
///   ② 开关开: 闪断 30 帧(>12帧窗) → 期望: 第13帧起零指令(长丢防幻影);
///   ③ 开关关(默认): 闪断第 1 帧即零指令 → 逐位原版行为。
///
/// g++ -std=c++17 -O1 -Isrc src/strategy/*.cpp src/core/Geometry.cpp src/core/Log.cpp \
///     tests/coast/test_coast.cpp -o tests/coast/test_coast.exe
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

// 盘面: 车1 在对方半场追球(必得非零指令), 其余车后场散开(不触发互撞逻辑)。
// 视觉喂图像系(y 会被 preProcess 翻转), 同 test_unstick 的反向预补偿写法。
// car1Visible=false 时模拟车1识别闪断: 数组里跳过 id0, numOurRobots=4。
static VisionResult makeVision(bool car1Visible) {
    VisionResult v{};
    int n = 0;
    auto put = [&](int id, double wx, double wy, double th) {
        v.robotIDs[n] = id;
        v.ourRobots[n] = Pose2D{wx, 180.0 - wy, -th};
        ++n;
    };
    if (car1Visible) put(0, 150.0, 90.0, 0.0);   // 车1 朝 +x, 球在正前方
    put(1, 60.0, 150.0, 0.0);
    put(2, 30.0, 60.0, 0.0);
    put(3, 30.0, 120.0, 0.0);
    put(4, 8.0, 90.0, 0.0);
    v.numOurRobots = n;
    v.ball = Vec2{170.0, 180.0 - 90.0};
    v.ballVisible = true;
    v.numOpponents = 0;
    return v;
}

static bool nonZero(const WheelVelocity& w) {
    return std::fabs(w.left) + std::fabs(w.right) > 1.0;
}

// 预热: 过开局<50帧归位窗, 并确认车1在纯常规路径下确实持续拿到非零指令。
static void warmUp(StrategyEngine& eng, std::array<WheelVelocity, 12>& out) {
    for (int f = 0; f < 80; ++f) eng.step(makeVision(true), out);
}

int main() {
    std::printf("== 丢失滑行(lostCarCoast)单元验证 ==\n");

    // ── ① 开关开 + 短闪断(8帧≤12帧窗): 指令续行不清零 ──
    {
        GameConfig cfg;
        cfg.lostCarCoast = true;
        StrategyEngine eng;
        eng.initialize(cfg);
        std::array<WheelVelocity, 12> out{};
        warmUp(eng, out);
        CHECK(nonZero(out[1]), "预热后车1指令非零(前提成立)");
        bool allNonZero = true;
        for (int f = 0; f < 8; ++f) {
            eng.step(makeVision(false), out);
            if (!nonZero(out[1])) allNonZero = false;
        }
        CHECK(allNonZero, "闪断8帧内车1指令持续非零(滑行续命)");
        eng.step(makeVision(true), out);
        CHECK(nonZero(out[1]), "恢复识别后照常出指令");
    }

    // ── ② 开关开 + 长丢(30帧): 第13帧起零指令(防幻影) ──
    {
        GameConfig cfg;
        cfg.lostCarCoast = true;
        StrategyEngine eng;
        eng.initialize(cfg);
        std::array<WheelVelocity, 12> out{};
        warmUp(eng, out);
        bool coastWin = true, zeroAfter = true;
        for (int f = 1; f <= 30; ++f) {
            eng.step(makeVision(false), out);
            if (f <= 12 && !nonZero(out[1])) coastWin = false;
            if (f >= 13 && (out[1].left != 0.0 || out[1].right != 0.0)) zeroAfter = false;
        }
        CHECK(coastWin, "丢失1~12帧续行");
        CHECK(zeroAfter, "丢失13帧起零指令(超时保护)");
    }

    // ── ③ 开关关(默认): 闪断当帧即零指令 = 逐位原版 ──
    {
        GameConfig cfg;   // lostCarCoast 默认 false
        StrategyEngine eng;
        eng.initialize(cfg);
        std::array<WheelVelocity, 12> out{};
        warmUp(eng, out);
        eng.step(makeVision(false), out);
        CHECK(out[1].left == 0.0 && out[1].right == 0.0,
              "开关关: 闪断当帧零指令(原版行为不变)");
    }

    std::printf(failures ? "== FAIL (%d) ==\n" : "== ALL PASS ==\n", failures);
    return failures ? 1 : 0;
}
