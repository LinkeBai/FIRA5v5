/// @file OpponentModel.cpp
/// @brief 对手感知器实现(见 OpponentModel.hpp)
#include "OpponentModel.hpp"
#include <cmath>
#include <algorithm>

namespace fira::strategy {

void OpponentModel::reset() {
    // ★特质跨复位保留★ 进球后重开球会走 engine.reset → 若把 peakSpeed(能力特质)
    // 清零, 每球后都有一段"特质重学期", 强速对手在窗口内被误判龟缩(20局实测 -69)。
    // 同一场对手不换人, 特质保留; 换对手(新比赛/initialize)调 hardReset。
    double keepPeak = est_.peakSpeed;
    est_ = OpponentEstimate{};
    est_.peakSpeed = keepPeak * 0.9;   // 轻微折旧, 防陈旧
    pending_ = OppArchetype::Balanced;
    pendingCount_ = 0;
    warm_ = 0;
    mature_ = 0;
    spdWin_ = {};
    spdWinN_ = 0;
    velEma_ = {};
}

void OpponentModel::hardReset() {
    est_ = OpponentEstimate{};
    pending_ = OppArchetype::Balanced;
    pendingCount_ = 0;
    warm_ = 0;
    mature_ = 0;
    spdWin_ = {};
    spdWinN_ = 0;
    velEma_ = {};
}

void OpponentModel::observe(const std::array<Vec2, 5>& cur,
                            const std::array<Vec2, 5>& prev,
                            double fps, Vec2 ballPos) {
    // 观测置信度: "本帧有效更新"的 EMA。所有早退路径(未成熟/无对手/画面冻结)
    // 都衰减 → 全盲约2秒衰到<0.15 → 条件化策略的增量随之趋零(契约载体)。
    auto confDecay = [&] { est_.obsConf *= 0.96; };
    // ── 特征提取(排除守门员: 取"最靠近对方门 x=220 的那辆"当门将, 场上车=其余4) ──
    int gk = 0; double gkX = -1;
    for (int i = 0; i < 5; ++i)
        if (cur[i].x > gkX) { gkX = cur[i].x; gk = i; }

    double sx = 0, sy = 0, sy2 = 0, agg = 0, spd = 0, minX = 220.0;
    int n = 0, inHalf = 0;
    for (int i = 0; i < 5; ++i) {
        if (i == gk) continue;
        ++n;
        sx += cur[i].x; sy += cur[i].y; sy2 += cur[i].y * cur[i].y;
        if (cur[i].x < minX) minX = cur[i].x;
        if (cur[i].x < 110.0) ++inHalf;
        if (warm_ >= 2) {
            double vx = (cur[i].x - prev[i].x) * fps;   // cm/s
            double vy = (cur[i].y - prev[i].y) * fps;
            // 视觉跳变护栏: 单帧 >12cm(300cm/s) 视为误检, 不计
            if (std::fabs(vx) < 300 && std::fabs(vy) < 300) {
                agg += -vx;                              // 朝我门(-x)为正
                spd += std::sqrt(vx * vx + vy * vy);
            }
        }
    }
    if (n == 0) { confDecay(); return; }
    if (warm_ < 2) { ++warm_; confDecay(); return; }

    // ── 静止画面护栏 ──
    // 开球暖机/死球期对手整体冻结时: 均速≈0+重心在其半场 ⇒ 会被误判"龟缩"
    // (实测: 自适应档因此在开局对所有风格错套龟缩克星, 全面变差)。
    // 对手当帧总位移 <0.3cm ⇒ 画面冻结 ⇒ 不更新特征/分类(保持现状)。
    double totalDisp = 0;
    for (int i = 0; i < 5; ++i)
        if (i != gk)
            totalDisp += std::fabs(cur[i].x - prev[i].x) + std::fabs(cur[i].y - prev[i].y);
    if (totalDisp < 0.3) {
        // 死球期逐车速度衰减趋零(不衰减会把陈旧速度带进开球, 造成假威胁前瞻)
        for (auto& v : velEma_) { v.x *= 0.8; v.y *= 0.8; }
        est_.vel = velEma_;
        // 冻结期运动学池化量随速度同步衰减(位置类保持现状即可)
        est_.maxApproach *= 0.8;
        est_.nearBallSpeed *= 0.8;
        confDecay();
        return;
    }

    // 逐车速度 EMA(含门将; 跳变护栏同上)——战术反应层的前瞻源
    for (int i = 0; i < 5; ++i) {
        double vx = (cur[i].x - prev[i].x) * fps;
        double vy = (cur[i].y - prev[i].y) * fps;
        if (std::fabs(vx) < 300 && std::fabs(vy) < 300) {
            velEma_[i].x = 0.7 * velEma_[i].x + 0.3 * vx;
            velEma_[i].y = 0.7 * velEma_[i].y + 0.3 * vy;
        }
    }
    est_.vel = velEma_;

    // 指数平滑(抗单帧抖动)
    const double a = 0.15;
    est_.lineX      = (1 - a) * est_.lineX      + a * minX;
    est_.centroidX  = (1 - a) * est_.centroidX  + a * (sx / n);
    est_.centroidY  = (1 - a) * est_.centroidY  + a * (sy / n);
    est_.spreadY    = (1 - a) * est_.spreadY    + a * std::sqrt(std::max(0.0, sy2 / n - (sy / n) * (sy / n)));
    est_.aggression = (1 - a) * est_.aggression + a * (agg / n);
    est_.avgSpeed   = (1 - a) * est_.avgSpeed   + a * (spd / n);
    // peakSpeed 抗乱序: 真机对手是无编号色块, 下标互换会造出单帧 100~300cm/s
    // 假速度(200 级过得了 300 硬门)。视觉层跟踪器(OppTracker)兜底后, 残余尖峰
    // 只持续 1~2 帧(互换当帧+换回帧), 峰值取"最近 3 个活跃帧的最小值"即可免疫,
    // 窗口再大会把真峰值也压低(实测强速队被误看低, 龟缩否决线 55 被架空)。
    spdWin_[spdWinN_ % 3] = spd / n;
    ++spdWinN_;
    if (spdWinN_ >= 3) {
        double winMin = std::min({spdWin_[0], spdWin_[1], spdWin_[2]});
        est_.peakSpeed = std::max(est_.peakSpeed * 0.9998, winMin);  // 半衰期≈全场: 真"特质"而非近况
    }
    est_.inOurHalf  = inHalf;

    // ── 逐对手运动学池化(排列不变, 条件化策略输入; 2026-07-16) ──
    // 数据源=velEma_(平滑逐车速度)与 cur 位置; 门将除外(威胁量只看场上车)。
    {
        double mApp = 0, nGD = 220.0;
        int nApp = 0;
        for (int i = 0; i < 5; ++i) {
            if (i == gk) continue;
            mApp = std::max(mApp, -velEma_[i].x);              // 朝我门速度峰
            if (velEma_[i].x < -15.0) ++nApp;                  // 压来判定线 15cm/s
            nGD = std::min(nGD, std::hypot(cur[i].x, cur[i].y - 90.0));
        }
        est_.maxApproach  = mApp;
        est_.nApproaching = nApp;
        est_.nearGoalDist = nGD;
        if (ballPos.x >= 0) {                                  // 喂了球位才算(含门将)
            int nb = 0; double nd = 1e9;
            for (int i = 0; i < 5; ++i) {
                double d = std::hypot(cur[i].x - ballPos.x, cur[i].y - ballPos.y);
                if (d < nd) { nd = d; nb = i; }
            }
            est_.nearBallSpeed = std::hypot(velEma_[nb].x, velEma_[nb].y);
        }
        // 有效更新: 置信度上攻(时间常数≈1s 到 0.63, ≈3s 到 0.95)
        est_.obsConf = 0.96 * est_.obsConf + 0.04;
    }

    // ── 成熟期门 ──
    // peakSpeed(能力特质)要看过对手真跑动才可信; 开局头几秒就分类会把还没提速的
    // 机动队误判"龟缩"(实测: 只注册龟缩档时 vs 强速队 -47, 本应恒等原版)。
    // 前 250 个活跃帧(10 秒真实跑动画面)只积累特征不切原型。
    if (++mature_ < 250) return;

    // ── 原型分类(优先级: 高压 > 龟缩 > 侧翼 > 均衡) ──
    OppArchetype now = OppArchetype::Balanced;
    // 高压=冲锋型(压人多且朝我门速度高) 或 驻扎型(重心压过 x=85)。
    // 驻扎条款 2026-07-15 补: 阵地紧逼队锚点站桩、净速度≈0, 只看 aggression 恒漏判
    // (高压陪练实测"高压"占比 0%, 被误判侧翼)。centroidX<85 是龟缩判据(>150)的镜像
    // 语义; 安全边际按锚点架构核算: 高压陪练重心≈75, 原版围攻期下限≈117(后卫钉
    // 188+), 莽攻≈150(冲锋不驻扎, 正确不触发)。
    // 注(2026-07-26): 曾试重标定阈值救分类器, 但仿真实测——我方压制太强, 5种风格的可观测
    // 特征全趋同(重心x仅140-153/lineX/peakSpd都重叠, 强速≈莽攻/原版≈弱速≈龟缩), 无任何特征
    // 能干净分开。结论: "观察对手打法→切策略"在碾压弱对手场景先天没信号, 用户裁决弃用自适应、
    // 回纯静态。阈值恢复原验证基线(该分类器输出只喂矩阵慢层, 纯静态部署下不消费)。
    if ((inHalf >= 3 && est_.aggression > 8.0) ||
        est_.centroidX < 85.0)                         now = OppArchetype::AllOut;
    else if (est_.centroidX > 150.0 && est_.avgSpeed < 25.0 && inHalf <= 1 &&
             est_.peakSpeed < 55.0)                    now = OppArchetype::Turtle;
    else if (est_.centroidY > 115.0)                   now = OppArchetype::WingUp;
    else if (est_.centroidY < 65.0)                    now = OppArchetype::WingDown;

    // 滞回: 新原型须连续 75 帧(3 秒)一致才切换(1秒版在中局来回抖, 档位跳变有害)
    if (now == est_.archetype) { pendingCount_ = 0; }
    else if (now == pending_) {
        if (++pendingCount_ >= 75) { est_.archetype = now; pendingCount_ = 0; }
    } else { pending_ = now; pendingCount_ = 1; }
}

} // namespace fira::strategy
