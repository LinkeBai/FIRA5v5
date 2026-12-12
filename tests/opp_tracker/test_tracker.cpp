/// @file test_tracker.cpp
/// @brief OppTracker + OpponentModel 抗乱序验证(比赛日"对手只有主色标"场景)。
///
/// g++ -std=c++17 -O2 -I ../../src test_tracker.cpp ../../src/strategy/OpponentModel.cpp -o test_tracker
///
/// 覆盖: ①面积序洗牌下标稳定 ②贴身两车不串道 ③漏检滑行+重捕
///       ④粘连(两车并一 blob 被滤掉)恢复 ⑤远处新目标顶替最陈旧轨迹
///       ⑥下游速度帧差无假尖峰 ⑦OpponentModel peakSpeed 尖峰免疫/真提速有效
#include "vision/OppTracker.hpp"
#include "strategy/OpponentModel.hpp"
#include <cstdio>
#include <cmath>
#include <algorithm>

using fira::Vec2;
using fira::vision::OppTracker;
using fira::strategy::OpponentModel;

static int failures = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { std::printf("  FAIL: %s\n", msg); ++failures; } \
} while (0)

int main() {
    // ── ① 检出顺序洗牌, 槽位必须稳定 ──
    {
        OppTracker tr;
        std::array<Vec2, 5> base{{{20,30},{60,90},{110,60},{160,120},{210,90}}};
        tr.update(base, 5);
        std::array<Vec2, 5> home = tr.positions();
        // 连续 50 帧: 同样 5 个位置(微动 <1cm)但每帧换序喂入
        for (int f = 1; f <= 50; ++f) {
            std::array<Vec2, 5> det{};
            for (int i = 0; i < 5; ++i) {
                int j = (i + f) % 5;           // 轮转洗牌
                det[i] = { base[j].x + 0.3 * std::sin(f * 0.7 + j),
                           base[j].y + 0.3 * std::cos(f * 0.9 + j) };
            }
            tr.update(det, 5);
            for (int s = 0; s < 5; ++s) {
                double d = std::hypot(tr.positions()[s].x - home[s].x,
                                      tr.positions()[s].y - home[s].y);
                CHECK(d < 2.0, "洗牌下标漂移: 槽位没跟住原车");
            }
        }
        CHECK(tr.count() == 5, "洗牌场景轨迹数应恒为 5");
        std::printf("① 面积序洗牌 50 帧: 槽位稳定 ✓\n");
    }

    // ── ② 两车相向贴身(最小间距 6cm)再分开, 不串道 ──
    {
        OppTracker tr;
        auto feed = [&](double xa, double xb, bool swapOrder) {
            std::array<Vec2, 5> det{};
            Vec2 A{xa, 90}, B{xb, 90};
            det[0] = swapOrder ? B : A;
            det[1] = swapOrder ? A : B;
            det[2] = {200, 30}; det[3] = {200, 90}; det[4] = {200, 150};
            tr.update(det, 5);
        };
        feed(60, 120, false);
        // A 向右 B 向左, 每帧 3cm, 交汇最小间距 6cm, 检出顺序随机翻
        double xa = 60, xb = 120;
        for (int f = 0; f < 18; ++f) {
            if (xb - xa > 6.0) { xa += 3; xb -= 3; }
            feed(xa, xb, f % 3 == 0);
        }
        // 分开
        for (int f = 0; f < 15; ++f) { xa -= 3; xb += 3; feed(xa, xb, f % 2 == 0); }
        CHECK(std::fabs(tr.positions()[0].x - xa) < 4.0, "贴身分离后槽0应仍是A(左车)");
        CHECK(std::fabs(tr.positions()[1].x - xb) < 4.0, "贴身分离后槽1应仍是B(右车)");
        std::printf("② 贴身交汇再分离: 不串道 ✓\n");
    }

    // ── ③ 漏检 20 帧滑行 + 门限内重捕 ──
    {
        OppTracker tr;
        std::array<Vec2, 5> det{{{20,30},{60,90},{110,60},{160,120},{210,90}}};
        tr.update(det, 5);
        std::array<Vec2, 4> det4{{{20,30},{110,60},{160,120},{210,90}}}; // 车1(60,90)漏检
        for (int f = 0; f < 20; ++f) {
            std::array<Vec2, 5> d{}; for (int i = 0; i < 4; ++i) d[i] = det4[i];
            tr.update(d, 4);
        }
        CHECK(tr.count() == 5, "漏检期轨迹数保持 5(滑行)");
        CHECK(std::fabs(tr.positions()[1].x - 60) < 0.01 &&
              std::fabs(tr.positions()[1].y - 90) < 0.01, "漏检槽位应滑行保持原位");
        det[1] = {75, 95};   // 门限(30cm)内重现
        tr.update(det, 5);
        CHECK(std::fabs(tr.positions()[1].x - 75) < 0.01, "重现应回到原槽位");
        std::printf("③ 漏检20帧滑行+重捕: ✓\n");
    }

    // ── ④ 粘连: 两车并成一个 blob 被面积门滤掉(两车都消失)再分开 ──
    {
        OppTracker tr;
        std::array<Vec2, 5> det{{{100,88},{100,92},{200,30},{200,90},{200,150}}};
        tr.update(det, 5);
        for (int f = 0; f < 25; ++f) {  // 粘连 1 秒: 只剩 3 个检出
            std::array<Vec2, 5> d{{{200,30},{200,90},{200,150},{},{}}};
            tr.update(d, 3);
        }
        CHECK(tr.count() == 5, "粘连期轨迹保持 5");
        std::array<Vec2, 5> apart{{{95,80},{105,100},{200,30},{200,90},{200,150}}};
        tr.update(apart, 5);
        double d0 = std::hypot(tr.positions()[0].x - 95.0,  tr.positions()[0].y - 80.0);
        double d1 = std::hypot(tr.positions()[1].x - 105.0, tr.positions()[1].y - 100.0);
        CHECK(d0 < 0.01 && d1 < 0.01, "分开后两车各回原槽(就近)");
        std::printf("④ 粘连消失1s再分开: 双车重捕 ✓\n");
    }

    // ── ⑤ 满槽时远处新目标顶替最陈旧轨迹 ──
    {
        OppTracker tr;
        std::array<Vec2, 5> det{{{20,30},{60,90},{110,60},{160,120},{210,90}}};
        tr.update(det, 5);
        std::array<Vec2, 5> d2{{{20,30},{110,60},{160,120},{210,90},{}}};
        for (int f = 0; f < 10; ++f) tr.update(d2, 4);      // 车(60,90)漏检变陈旧
        std::array<Vec2, 5> d3{{{20,30},{110,60},{160,120},{210,90},{140,20}}}; // 远处新目标
        tr.update(d3, 5);
        CHECK(std::fabs(tr.positions()[1].x - 140) < 0.01 &&
              std::fabs(tr.positions()[1].y - 20) < 0.01, "新目标应顶替最陈旧槽位");
        std::printf("⑤ 满槽顶替最陈旧: ✓\n");
    }

    // ── ⑥ 下游关键性质: 洗牌喂入下, 槽位帧差速度 ≈ 真速度, 无假尖峰 ──
    {
        OppTracker tr;
        std::array<Vec2, 5> prevPos{};
        double maxStep = 0;
        for (int f = 0; f <= 100; ++f) {
            std::array<Vec2, 5> truth{};
            for (int i = 0; i < 5; ++i)   // 5 车各自匀速 2cm/帧 兜圈
                truth[i] = { 110.0 + 60.0 * std::cos(0.033 * f + i * 1.26),
                             90.0  + 50.0 * std::sin(0.033 * f + i * 1.26) };
            std::array<Vec2, 5> det{};
            for (int i = 0; i < 5; ++i) det[i] = truth[(i + f * 2) % 5];  // 每帧洗牌
            tr.update(det, 5);
            if (f > 0)
                for (int s = 0; s < 5; ++s)
                    maxStep = std::max(maxStep, std::hypot(
                        tr.positions()[s].x - prevPos[s].x,
                        tr.positions()[s].y - prevPos[s].y));
            prevPos = tr.positions();
        }
        // 真速度 ≈ 2.6cm/帧; 若串道会出现 ~60cm 的假跳
        CHECK(maxStep < 5.0, "洗牌下槽位帧差出现假速度尖峰");
        std::printf("⑥ 槽位帧差最大 %.2f cm/帧(真速度≈2.6, 无假尖峰) ✓\n", maxStep);
    }

    // ── ⑦ OpponentModel: 1帧假尖峰免疫, 持续真提速有效 ──
    {
        OpponentModel om;
        auto still = [](double j) {  // 慢速蠕动阵型(过冻结门, 速度≈2.5cm/s)
            std::array<Vec2, 5> p{{{180,30},{180,60},{180,90},{180,120},{210,90}}};
            for (auto& v : p) v.x += 0.1 * j;
            return p;
        };
        // 300 慢速帧(过成熟门), 其中每 50 帧注入一次"下标互换"假尖峰:
        // 槽 0/1 位置互换一帧再换回 → 帧差 30cm ≈ 750cm/s(被 300 硬门拦) 及
        // 8cm ≈ 200cm/s(硬门拦不住, 靠 5 帧窗口最小值拦)
        double j = 0;
        auto prev = still(j);
        for (int f = 1; f <= 300; ++f) {
            auto cur = still(++j);
            if (f % 50 == 25) std::swap(cur[0].y, cur[1].y);   // 30cm 假跳(下一帧自动跳回)
            if (f % 50 == 40) { cur[0].y += 8; }               // 8cm 假跳(200cm/s, 过硬门)
            om.observe(cur, prev);
            prev = cur;
        }
        CHECK(om.estimate().peakSpeed < 55.0, "假尖峰不应把 peakSpeed 抬过龟缩否决线");
        std::printf("⑦a 假尖峰后 peakSpeed=%.1f (<55 龟缩否决线未污染) ✓\n",
                    om.estimate().peakSpeed);
        // 持续真提速: 3cm/帧 (75cm/s) 跑 50 帧, peakSpeed 必须跟上
        for (int f = 0; f < 50; ++f) {
            auto cur = prev;
            for (auto& v : cur) v.x -= 3.0;
            if (cur[0].x < 30) break;
            om.observe(cur, prev);
            prev = cur;
        }
        CHECK(om.estimate().peakSpeed > 55.0, "持续真提速 75cm/s 应计入 peakSpeed");
        std::printf("⑦b 真提速后 peakSpeed=%.1f (>55 特质有效) ✓\n",
                    om.estimate().peakSpeed);
    }

    // ── ⑧ 编号锚定: 超门限跳变(无号最近邻会丢)带号仍不串/不增槽 (2026-07-24) ──
    // 真机对手解号4-5/5——编号是身份直证, 贴身超快交叉/面积抖动下比30cm位置门可靠。
    {
        OppTracker tr;
        // 建 2 槽: A(号0)@(50,90), B(号1)@(150,90)
        std::array<Vec2, 5> d0{}; d0[0] = {50, 90}; d0[1] = {150, 90};
        std::array<int, 5> id0{{0, 1, -1, -1, -1}};
        tr.update(d0, id0, 2);
        CHECK(tr.count() == 2, "⑧ 建 2 槽");
        // 下一帧: 两车都跳 40cm(>30门限)并交叉逼近(A→90, B→110, 间距仅20)
        // 无号: A检出(90)距槽0(50)=40>门限 → 失配当新车, count 增到 3+, 且串道;
        // 有号: 号0锚定槽0、号1锚定槽1, 无视距离 → count 恒 2, 各跟各号。
        std::array<Vec2, 5> d1{}; d1[0] = {90, 90}; d1[1] = {110, 90};
        std::array<int, 5> id1{{0, 1, -1, -1, -1}};
        tr.update(d1, id1, 2);
        CHECK(tr.count() == 2, "⑧a 超门限跳变: 编号锚定不增槽(无号会当新车)");
        // 槽0须锚在号0的检出(90), 槽1锚在号1的检出(110)——没串道
        int s0 = tr.slotId(0), s1 = tr.slotId(1);
        bool ok = (s0 == 0 && std::fabs(tr.positions()[0].x - 90) < 2.0 &&
                   s1 == 1 && std::fabs(tr.positions()[1].x - 110) < 2.0);
        CHECK(ok, "⑧b 槽位按车号锚定, 位置各跟各号(不串道)");
        std::printf("⑧ 编号锚定: 超门限跳变不串/不增槽 (槽0=号%d@%.0f, 槽1=号%d@%.0f) ✓\n",
                    s0, tr.positions()[0].x, s1, tr.positions()[1].x);
    }

    if (failures == 0) std::printf("\n全部通过 (8 组场景)\n");
    else std::printf("\n%d 项失败\n", failures);
    return failures == 0 ? 0 : 1;
}
