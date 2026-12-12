/// @file test_window.cpp
/// @brief 定位球开球窗口端到端验证 —— 驱动完整 StrategyEngine 验证:
///   ① 点球攻: 前11帧弧线开局(dqDirect选108/109), 12帧起直冲102, 35帧窗口关闭转常规
///   ② 点球守: 阵型103 + 门将抽签预站位(timer∈(0,25)按 dqsmDirect 分向), 30帧关窗
///   ③ 任意球: 阵型104/105, 80帧关窗
///   ④ 窗口关闭的永久性(球回中场也不再回定位球阵型)
///   ⑤ NormalStart 完全不受影响(无 41/43/44 罐头角色)
///
/// g++ -std=c++17 -O1 -Isrc src/strategy/*.cpp src/core/Geometry.cpp src/core/Log.cpp \
///     tests/setpiece_window/test_window.cpp -o tests/setpiece_window/test_window.exe
#include "strategy/StrategyEngine.hpp"
#include <cstdio>
#include <cmath>

using namespace fira;
using fira::strategy::StrategyEngine;

static int failures = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { std::printf("  FAIL: %s\n", msg); ++failures; } \
} while (0)

// 世界坐标(我门 x=0) → VisionResult(与 match_sim makeVision side=0 同构: y 翻转喂入)
struct World {
    Vec2 our[5]; double th[5];
    Vec2 opp[5];
    Vec2 ball;
};
static VisionResult vis(const World& w) {
    VisionResult v;
    v.numOurRobots = 5; v.numOpponents = 5;
    for (int i = 0; i < 5; ++i) {
        v.robotIDs[i]  = i;
        v.ourRobots[i] = Pose2D{w.our[i].x, field::walltop - w.our[i].y, -w.th[i]};
        v.ourRobotsPixel[i] = Vec2{w.our[i].x * 8, w.our[i].y * 6};
        v.opponents[i] = Vec2{w.opp[i].x, field::walltop - w.opp[i].y};
    }
    v.ball = Vec2{w.ball.x, field::walltop - w.ball.y};
    v.ballPixel = Vec2{w.ball.x * 8, w.ball.y * 6};
    v.ballVisible = true;
    return v;
}

static bool hasRole(const StrategyEngine& e, int role) {
    auto r = e.carRoles();
    for (int c = 1; c <= 5; ++c) if (r[c] == role) return true;
    return false;
}
static int carOfRole(const StrategyEngine& e, int role) {
    auto r = e.carRoles();
    for (int c = 1; c <= 5; ++c) if (r[c] == role) return c;
    return -1;
}

// 点球攻场景: 球在对方罚球点(185,90), 射手在球后, 其余我车中线我侧, 对手散防
static World pkAttackWorld() {
    World w;
    w.our[0] = {170, 90}; w.th[0] = 0;          // 射手(球后 15cm 朝对门)
    w.our[1] = {95, 60};  w.th[1] = 0;
    w.our[2] = {95, 120}; w.th[2] = 0;
    w.our[3] = {60, 90};  w.th[3] = 0;
    w.our[4] = {8, 90};   w.th[4] = 1.5708;     // 门将
    w.opp[0] = {214, 90}; w.opp[1] = {150, 60}; w.opp[2] = {150, 120};
    w.opp[3] = {130, 40}; w.opp[4] = {130, 140};
    w.ball = {185, 90};
    return w;
}
// 点球守场景: 球在我方罚球点(35,90), 门将贴门线, 对方射手在球后
static World pkDefendWorld() {
    World w;
    w.our[0] = {60, 40};  w.th[0] = 3.14;
    w.our[1] = {60, 140}; w.th[1] = 3.14;
    w.our[2] = {125, 60}; w.th[2] = 3.14;
    w.our[3] = {125, 120};w.th[3] = 3.14;
    w.our[4] = {4.3, 90}; w.th[4] = 1.5708;     // 门将贴门线, 运动轴平行门线
    w.opp[0] = {50, 90};  w.opp[1] = {150, 60}; w.opp[2] = {150, 120};
    w.opp[3] = {170, 40}; w.opp[4] = {170, 140};
    w.ball = {35, 90};
    return w;
}

static GameConfig cfgFor(StartMode m, StartState s, int dqd = 1, int dqsm = 1) {
    GameConfig c;
    c.mode = GameMode::MiroSot;
    c.startMode = m; c.startState = s;
    c.dqDirect = dqd; c.dqsmDirect = dqsm;
    return c;
}

int main() {
    std::array<WheelVelocity, 12> out{};

    // ── ① 点球攻·右拐开局(dqDirect=0): 1-11帧 role43(16,10), 12-34帧 role41(90,90), 35帧起转常规 ──
    {
        StrategyEngine e;
        e.initialize(cfgFor(StartMode::PenaltyKick, StartState::Attack, /*dqd*/0));
        World w = pkAttackWorld();
        bool ok43 = true, ok41 = true, okWheels43 = true, okWheels41 = true, okClose = true;
        for (int f = 1; f <= 60; ++f) {
            e.step(vis(w), out);
            if (f <= 11) {
                if (!hasRole(e, 43)) ok43 = false;
                int c = carOfRole(e, 43);
                if (c > 0 && !(std::fabs(out[c].left - 16) < 1e-9 &&
                               std::fabs(out[c].right - 10) < 1e-9)) okWheels43 = false;
            } else if (f <= 34) {
                if (!hasRole(e, 41)) ok41 = false;
                int c = carOfRole(e, 41);
                if (c > 0 && !(std::fabs(out[c].left - 90) < 1e-9 &&
                               std::fabs(out[c].right - 90) < 1e-9)) okWheels41 = false;
            } else {
                if (hasRole(e, 41) || hasRole(e, 43) || hasRole(e, 44)) okClose = false;
            }
        }
        CHECK(ok43, "点球攻dqd=0: 前11帧应有 role43(右拐)");
        CHECK(okWheels43, "role43 轮速应恒 (16,10)");
        CHECK(ok41, "点球攻: 12-34帧应转 role41(直冲)");
        CHECK(okWheels41, "role41 轮速应恒 (90,90)");
        CHECK(okClose, "35帧起窗口关闭, 罐头角色应消失");
        std::printf("① 点球攻·右拐→直冲→转常规: %s\n", failures ? "见FAIL" : "✓");
    }

    // ── ② 点球攻·左拐(dqDirect=2): 前11帧 role44(10,16) ──
    {
        StrategyEngine e;
        e.initialize(cfgFor(StartMode::PenaltyKick, StartState::Attack, /*dqd*/2));
        World w = pkAttackWorld();
        bool ok = true;
        for (int f = 1; f <= 11; ++f) {
            e.step(vis(w), out);
            int c = carOfRole(e, 44);
            if (c < 0 || !(std::fabs(out[c].left - 10) < 1e-9 &&
                           std::fabs(out[c].right - 16) < 1e-9)) ok = false;
        }
        CHECK(ok, "点球攻dqd=2: 前11帧应 role44 轮速(10,16)");
        std::printf("② 点球攻·左拐开局: %s\n", ok ? "✓" : "FAIL");
    }

    // ── ③ 点球守: 阵型103(役 47/48), 门将预站位分向, 30帧关窗 ──
    {
        // 两次运行只差 dqsmDirect(0=堵下 vs 1=居中), 窗口内门将输出应分歧, 关窗后一致。
        // 顺序跑两遍(策略层文件级全局不容两实例交替 step, 见⑥注释), 对比门将轨迹。
        World w = pkDefendWorld();
        constexpr int NF = 60;
        static WheelVelocity g0[NF + 1], g1[NF + 1];
        bool form103 = true;
        {
            StrategyEngine e0;
            e0.initialize(cfgFor(StartMode::PenaltyKick, StartState::Defense, 1, /*dqsm*/0));
            std::array<WheelVelocity, 12> o{};
            for (int f = 1; f <= NF; ++f) {
                e0.step(vis(w), o);
                g0[f] = o[5];   // 第5车=门将(role 12)
                if (f <= 29 && !(hasRole(e0, 47) && hasRole(e0, 48))) form103 = false;
            }
        }
        {
            StrategyEngine e1;
            e1.initialize(cfgFor(StartMode::PenaltyKick, StartState::Defense, 1, /*dqsm*/1));
            std::array<WheelVelocity, 12> o{};
            for (int f = 1; f <= NF; ++f) { e1.step(vis(w), o); g1[f] = o[5]; }
        }
        bool diverged = false, reconverged = true;
        for (int f = 1; f <= NF; ++f) {
            bool same = std::fabs(g0[f].left - g1[f].left) < 1e-9 &&
                        std::fabs(g0[f].right - g1[f].right) < 1e-9;
            if (f <= 29 && !same) diverged = true;
            if (f >= 40 && !same) reconverged = false;
        }
        CHECK(form103, "点球守: 窗口内应为阵型103(含 role47/48)");
        CHECK(diverged, "点球守: dqsm=0 vs 1 窗口内门将输出应分歧(预站位生效)");
        CHECK(reconverged, "点球守: 关窗后两种 dqsm 门将输出应一致(分支解除)");
        std::printf("③ 点球守·门将抽签预站位: 阵型%s 分歧%s 复敛%s\n",
                    form103 ? "✓" : "✗", diverged ? "✓" : "✗", reconverged ? "✓" : "✗");
    }

    // ── ④ 任意球攻: 阵型104(役 64), 80帧关窗 ──
    {
        StrategyEngine e;
        e.initialize(cfgFor(StartMode::FreeKick, StartState::Attack));
        World w = pkAttackWorld(); w.ball = {140, 60};
        bool ok104 = true, okClose = true;
        for (int f = 1; f <= 100; ++f) {
            e.step(vis(w), out);
            if (f <= 79) { if (!hasRole(e, 64)) ok104 = false; }
            else if (f >= 85) { if (hasRole(e, 64)) okClose = false; }
        }
        CHECK(ok104, "任意球攻: 窗口内应为阵型104(含 role64)");
        CHECK(okClose, "任意球: 80帧后窗口关闭");
        std::printf("④ 任意球攻·窗口80帧: %s\n", (ok104 && okClose) ? "✓" : "FAIL");
    }

    // ── ⑤ 普通开球窗(2026-07-14 忠实化): 攻=阵型100(役39旋转开球+役40冲抢),
    //      守=阵型101(常规防守役), 40帧关窗转常规; 全程无定位球罐头役 ──
    {
        StrategyEngine e;
        e.initialize(cfgFor(StartMode::NormalStart, StartState::Attack));
        World w = pkAttackWorld(); w.ball = {110, 90};
        bool okWin = true, okClose = true, noSetpiece = true;
        for (int f = 1; f <= 120; ++f) {
            e.step(vis(w), out);
            if (f <= 39) {
                if (!(hasRole(e, 39) && hasRole(e, 40))) okWin = false;
            } else if (f >= 45) {
                if (hasRole(e, 39) || hasRole(e, 40)) okClose = false;
            }
            if (hasRole(e, 41) || hasRole(e, 43) || hasRole(e, 44) ||
                hasRole(e, 64) || hasRole(e, 46)) noSetpiece = false;
        }
        CHECK(okWin, "普通开球攻: 前39帧应为阵型100(役39+役40)");
        CHECK(okClose, "普通开球: 40帧后窗口关闭, 开球役消失");
        CHECK(noSetpiece, "普通开球不应出现定位球罐头役(41/43/44/64/46)");
        // 守方: 阵型101 无开球役
        StrategyEngine ed;
        ed.initialize(cfgFor(StartMode::NormalStart, StartState::Defense));
        bool defClean = true;
        for (int f = 1; f <= 45; ++f) {
            ed.step(vis(w), out);
            if (hasRole(ed, 39) || hasRole(ed, 40)) defClean = false;
        }
        CHECK(defClean, "普通开球守(阵型101)不应有开球役39/40");
        std::printf("⑤ 普通开球窗(攻旋转开球/守常规/40帧): %s\n",
                    (okWin && okClose && noSetpiece && defClean) ? "✓" : "FAIL");
    }

    // ── ⑥ 半场镜像不变性: engine(Left, W) ≡ engine(Right, mirror(W)) ──
    // 真比赛一半场次站右半场, preProcess 的镜像变换(x→220-x, y→180-y, θ+π)
    // 此前从未被闭环验证(match_sim 换边是工装自己转世界, 不走引擎 Right 路径)。
    // 差速轮速在世界旋转 180° 下不变 → 两引擎每帧输出应逐位一致。
    {
        auto mirror = [](const World& w) {
            World m;
            for (int i = 0; i < 5; ++i) {
                m.our[i] = {220.0 - w.our[i].x, 180.0 - w.our[i].y};
                m.th[i]  = w.th[i] + 3.14159265358979;
                m.opp[i] = {220.0 - w.opp[i].x, 180.0 - w.opp[i].y};
            }
            m.ball = {220.0 - w.ball.x, 180.0 - w.ball.y};
            return m;
        };
        struct Case { const char* name; StartMode sm; StartState ss; World w; };
        Case cases[] = {   // 5 模式 × 攻守 全矩阵(对方开球+右半场组合尽在其中)
            {"普通·攻",   StartMode::NormalStart, StartState::Attack,  pkAttackWorld()},
            {"普通·守",   StartMode::NormalStart, StartState::Defense, pkDefendWorld()},
            {"点球·攻",   StartMode::PenaltyKick, StartState::Attack,  pkAttackWorld()},
            {"点球·守",   StartMode::PenaltyKick, StartState::Defense, pkDefendWorld()},
            {"任意球·攻", StartMode::FreeKick,    StartState::Attack,  pkAttackWorld()},
            {"任意球·守", StartMode::FreeKick,    StartState::Defense, pkDefendWorld()},
            {"门球·攻",   StartMode::GoalKick,    StartState::Attack,  pkDefendWorld()},
            {"门球·守",   StartMode::GoalKick,    StartState::Defense, pkAttackWorld()},
            {"争球·攻",   StartMode::FreeBall,    StartState::Attack,  pkAttackWorld()},
            {"争球·守",   StartMode::FreeBall,    StartState::Defense, pkDefendWorld()},
        };
        cases[0].w.ball = {80, 70};   // 常规区一个非对称球位
        // ⚠策略层有跨角色文件级全局(g_secondpt/g_robotY1 等, 忠实旧版架构),
        // 两个引擎实例同进程【交替】step 会互相污染(同款"同进程跨场泄漏")。
        // 必须顺序跑: 各自 initialize(触发 FIRA_RESETTABLE/reset*State 复位全局)
        // 后完整跑完记录轨迹, 再对比两条轨迹。
        for (auto& cs : cases) {
            constexpr int N = 100;
            static WheelVelocity trL[N + 1][6], trR[N + 1][6];
            {
                StrategyEngine eL;
                eL.initialize(cfgFor(cs.sm, cs.ss));
                std::array<WheelVelocity, 12> o{};
                for (int f = 1; f <= N; ++f) {
                    eL.step(vis(cs.w), o);
                    for (int c = 1; c <= 5; ++c) trL[f][c] = o[c];
                }
            }
            {
                GameConfig cr = cfgFor(cs.sm, cs.ss);
                cr.fieldHalf = FieldHalf::Right;
                StrategyEngine eR;
                eR.initialize(cr);          // 重新初始化 → 文件级全局复位
                World wm = mirror(cs.w);
                std::array<WheelVelocity, 12> o{};
                for (int f = 1; f <= N; ++f) {
                    eR.step(vis(wm), o);
                    for (int c = 1; c <= 5; ++c) trR[f][c] = o[c];
                }
            }
            int badFrame = -1, badCar = -1;
            for (int f = 1; f <= N && badFrame < 0; ++f)
                for (int c = 1; c <= 5; ++c)
                    if (std::fabs(trL[f][c].left - trR[f][c].left) > 1e-6 ||
                        std::fabs(trL[f][c].right - trR[f][c].right) > 1e-6) {
                        badFrame = f; badCar = c;
                        std::printf("  [诊断] 帧%d 车%d L(%.3f,%.3f) R(%.3f,%.3f)\n",
                            f, c, trL[f][c].left, trL[f][c].right,
                            trR[f][c].left, trR[f][c].right);
                        break;
                    }
            char msg[160];
            std::snprintf(msg, sizeof msg,
                "半场镜像[%s]: 帧%d 车%d 左右半场输出不一致", cs.name, badFrame, badCar);
            CHECK(badFrame < 0, msg);
            std::printf("⑥ 半场镜像不变性[%s]: %s\n", cs.name,
                        badFrame < 0 ? "✓" : "FAIL");
        }
    }

    // ── ⑦ 开球手失联降级(kickerFallback 保险开关) ──
    // 1号车失联的点球: 关=役41仍钉1号(忠实, 输出被安全网清零);
    // 开=役41降级给离球最近的在场车, 且该车执行直冲(90,90)。
    {
        auto visNo1 = [](const World& w) {   // 1号车失联的视觉帧(只报4车, ID 1-4)
            VisionResult v;
            v.numOurRobots = 4; v.numOpponents = 5;
            for (int i = 1; i < 5; ++i) {
                v.robotIDs[i - 1]  = i;
                v.ourRobots[i - 1] = Pose2D{w.our[i].x, field::walltop - w.our[i].y, -w.th[i]};
            }
            for (int i = 0; i < 5; ++i)
                v.opponents[i] = Vec2{w.opp[i].x, field::walltop - w.opp[i].y};
            v.ball = Vec2{w.ball.x, field::walltop - w.ball.y};
            v.ballVisible = true;
            return v;
        };
        World w = pkAttackWorld();
        bool offPinned = true, onFallback = true, onWheels = true;
        {
            StrategyEngine e;                                  // 关: 忠实钉位
            e.initialize(cfgFor(StartMode::PenaltyKick, StartState::Attack));
            for (int f = 1; f <= 20; ++f) {
                e.step(visNo1(w), out);
                if (f >= 12 && carOfRole(e, 41) != 1) offPinned = false;
            }
        }
        {
            StrategyEngine e;                                  // 开: 就近降级
            GameConfig c = cfgFor(StartMode::PenaltyKick, StartState::Attack);
            c.kickerFallback = true;
            e.initialize(c);
            for (int f = 1; f <= 20; ++f) {
                e.step(visNo1(w), out);
                if (f >= 12) {
                    int c41 = carOfRole(e, 41);
                    if (c41 != 2 && c41 != 3) onFallback = false;   // 车2/3 离球最近(等距)
                    else if (!(std::fabs(out[c41].left - 90) < 1e-9 &&
                               std::fabs(out[c41].right - 90) < 1e-9)) onWheels = false;
                }
            }
        }
        CHECK(offPinned, "降级关: 役41应仍钉1号车(忠实)");
        CHECK(onFallback, "降级开: 役41应给离球最近在场车(2/3号)");
        CHECK(onWheels, "降级开: 顶替车应执行直冲(90,90)");
        std::printf("⑦ 开球手失联降级: 关钉位%s 开降级%s 执行%s\n",
                    offPinned ? "✓" : "✗", onFallback ? "✓" : "✗", onWheels ? "✓" : "✗");
    }

    if (failures == 0) std::printf("\n全部通过 (7 组场景)\n");
    else std::printf("\n%d 项失败\n", failures);
    return failures == 0 ? 0 : 1;
}
