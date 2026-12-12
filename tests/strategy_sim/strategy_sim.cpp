/// @file strategy_sim.cpp
/// @brief 策略层独立验证工装 — 自我验证 + 仿真日志输出
/// @date 2026-07-12
///
/// 目的（对应用户要求的"自我验证 + 仿真日志输出验证"）：
///   1. 只编译 src/strategy + src/core（纯 C++，无 OpenCV/Qt/HAL），
///      可用 g++ 秒级构建，作为每次移植后的快速回归工装。
///   2. 直接驱动 fira::strategy::executeRole()（即老版 charInterpret 的
///      switch），跑一批脚本化场景。
///   3. 自我验证：断言每条输出轮速 std::isfinite（无 NaN/Inf）、在物理量程内。
///   4. 仿真日志：以 SimTransmitter 完全一致的格式打印每帧 5 车轮速
///      （HH:MM:SS 换成确定性帧号，方便 diff 回归），落盘到 log 文件。
///
/// 用法:  strategy_sim [logfile]
///   默认 log 落到 tests/strategy_sim/strategy_sim.log

#include "core/Types.hpp"
#include "strategy/RoleExecutor.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace fira;
using fira::strategy::executeRole;

// ── 全局验证统计 ────────────────────────────────────────
static int g_frames      = 0;
static int g_checks      = 0;   // 每辆车每帧一次
static int g_nonFinite   = 0;   // NaN / Inf 计数
static int g_outOfRange  = 0;   // |v| > 500（远超物理量程）计数
static std::ofstream g_log;

// 物理合理量程：老版轮速常量最大 ~gVMAX(60) 到冲刺 ~120，
// 超过 500 视为算法发散/未初始化的信号。
static constexpr double kSaneWheel = 500.0;

static bool checkFinite(const WheelVelocity& w) {
    bool ok = true;
    if (!std::isfinite(w.left) || !std::isfinite(w.right)) { g_nonFinite++; ok = false; }
    if (std::fabs(w.left) > kSaneWheel || std::fabs(w.right) > kSaneWheel) { g_outOfRange++; ok = false; }
    return ok;
}

// ── 构造一帧标准输入 ─────────────────────────────────────
struct Frame {
    std::array<Pose2D, 12> robots{};      // 1-indexed，[1..5] 有效
    std::array<Vec2, 12>   opponents{};   // 1-indexed，[1..5] 有效
    int                    numOpp = 5;
    Vec2                   ball{110, 90};
    std::array<int, 6>     roles{};        // roles[1..5] = 每车角色
    std::array<Vec2, 6>    targets{};      // roleTarget[1..5]
    GameConfig             config{};
    BallForecast           forecast{};
    bool                   ballApproaching = false;
    int                    formation = 0;
    std::array<Vec2, 7>    ballHist{};   // 球最近7帧（默认全=当前球位）
};

// 一个合理的默认阵型：门将 + 两后卫 + 两前锋，对手镜像站位。
static Frame makeDefaultFrame(Vec2 ball) {
    Frame f;
    f.ball = ball;
    f.robots[1] = Pose2D(40.0, 90.0, fira::PI/2);    // 后卫/大范围防守
    f.robots[2] = Pose2D(80.0, 60.0, 0.0);
    f.robots[3] = Pose2D(120.0, 120.0, 0.0);
    f.robots[4] = Pose2D(150.0, 90.0, 0.0);       // 前锋
    f.robots[5] = Pose2D(12.0, 90.0, fira::PI/2);    // 守门员
    for (int i = 1; i <= 5; ++i)
        f.opponents[i] = Vec2(220.0 - f.robots[i].x, 180.0 - f.robots[i].y);
    for (int i = 1; i <= 5; ++i) f.targets[i] = ball;
    for (auto& h : f.ballHist) h = ball;   // 历史默认全填当前球位
    // 一个朝我方球门运动的球轨迹（用于依赖 ballForecast 的 case）
    f.forecast.trajectory = {1.0, 0.5, -100.0};   // a*x+b*y+c=0 占位
    f.forecast.angle = std::atan2(-0.3, -1.0);
    f.forecast.velocity = 2.0;                     // 厘米/40ms帧
    f.forecast.position = {ball.x - 6, ball.y - 2};
    return f;
}

// 运行一帧并记录（仿真日志 + 自我验证）
static void runFrame(Frame& f, const std::string& tag) {
    std::array<WheelVelocity, 6> out{};
    for (int r = 1; r <= 5; ++r) {
        WheelVelocity w{0, 0};
        executeRole(r, f.roles[r], f.robots[r], f.ball, f.robots,
                    f.opponents, f.numOpp, f.targets[r], f.formation,
                    f.config, f.forecast, f.ballApproaching, f.ballHist, w);
        out[r] = w;
        g_checks++;
        if (!checkFinite(w)) {
            std::fprintf(stderr,
                "[NON-FINITE] frame#%d tag=%s R%d role=%d ball=(%.1f,%.1f) -> (%.3f,%.3f)\n",
                g_frames, tag.c_str(), r, f.roles[r], f.ball.x, f.ball.y, w.left, w.right);
        }
    }
    // 仿真日志：与 SimTransmitter 一致的单行格式，时间戳换成确定性帧号
    g_log << "F" << g_frames << " [" << tag << "] |";
    for (int r = 1; r <= 5; ++r)
        g_log << " R" << r << ":(" << out[r].left << "," << out[r].right << ")";
    g_log << "\n";
    g_frames++;
}

int main(int argc, char** argv) {
    std::string logPath = (argc > 1) ? argv[1]
        : "tests/strategy_sim/strategy_sim.log";
    g_log.open(logPath, std::ios::out | std::ios::trunc);
    if (!g_log.is_open()) {
        std::fprintf(stderr, "cannot open log %s\n", logPath.c_str());
        return 2;
    }
    g_log << "# strategy_sim — deterministic per-frame wheel log (SimTransmitter format)\n";

    // ── 场景 A：整队阵型帧，球从我方门前扫到对方门前 ──
    // 复现一次真实比赛里球沿中线推进的过程，5 车各司其职。
    {
        std::array<int, 6> teamRoles = {0, 1, 4, 11, 68, 12}; // R1..R5 角色
        for (double bx = 10; bx <= 210; bx += 20) {
            Frame f = makeDefaultFrame({bx, 90});
            f.roles = teamRoles;
            runFrame(f, "team-advance");
        }
    }

    // ── 场景 B：前沿 case 逐个扫描（2/3/4/11/12 等重点移植目标）──
    // 每个 case 用一组有代表性的球位（门前/边界/中场/角落）压力测试。
    {
        std::vector<int> focusRoles = {1,2,3,4,5,6,7,8,9,10,11,12,
                                       13,14,15,16,30,31,32,33,60,68};
        std::vector<Vec2> balls = {
            {12,90},{25,90},{35,120},{35,45},   // 我方禁区/扫球阈值附近
            {5,5},{5,175},{215,5},{215,175},    // 四角
            {110,90},{110,10},{110,170},        // 中场/边线
            {200,90},{180,120}                  // 对方门前
        };
        for (int role : focusRoles) {
            for (Vec2 b : balls) {
                Frame f = makeDefaultFrame(b);
                // 把被测车(R2)设成该角色，其余置 0，聚焦单 case 行为
                f.roles = {0, 0, role, 0, 0, 0};
                f.robots[2] = Pose2D(b.x + 20, b.y + 10, fira::PI); // 站在球后侧
                f.targets[2] = b;
                runFrame(f, "focus:role" + std::to_string(role));
            }
        }
    }

    // ── 场景 C：全角色遍历（含测试/诊断 case），只做有限性兜底 ──
    {
        std::vector<int> allRoles;
        for (int r = 0; r <= 68; ++r) allRoles.push_back(r);
        for (int r = 201; r <= 208; ++r) allRoles.push_back(r);
        for (int role : allRoles) {
            Frame f = makeDefaultFrame({90, 70});
            f.roles = {0, role, role, role, role, role};
            runFrame(f, "sweep:role" + std::to_string(role));
        }
    }

    g_log.close();

    // ── 验证汇总 ──
    std::printf("=== strategy_sim self-verification ===\n");
    std::printf("frames        : %d\n", g_frames);
    std::printf("wheel checks  : %d\n", g_checks);
    std::printf("non-finite    : %d\n", g_nonFinite);
    std::printf("out-of-range  : %d  (|v|>%.0f)\n", g_outOfRange, kSaneWheel);
    std::printf("sim log       : %s\n", logPath.c_str());
    bool pass = (g_nonFinite == 0 && g_outOfRange == 0);
    std::printf("RESULT        : %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
