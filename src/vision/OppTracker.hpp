#pragma once
/// @file OppTracker.hpp
/// @brief 对手跨帧跟踪器 —— 无编号色块 → 稳定槽位(最近邻+门限)。
/// @date 2026-07-14
///
/// 【比赛日现实】对手不会贴我方这套子色标, 视觉只能按对手主色(黄↔蓝互补)
/// 检出 ≤5 个无编号质心, 且检出顺序=当帧面积降序 —— 面积一抖帧间就洗牌。
/// 决策几何层(避障/门将识别/最近敌)只吃当帧位置不受影响, 但 OpponentModel
/// 按数组下标做帧差算速度, 下标洗牌会产出 100~300cm/s 假速度污染特征。
///
/// 【方案】贪心全局最近邻匹配(门限 30cm ≈ 4 帧全速位移, 同旧版 TODO 注释):
///  - 门限内配对: 轨迹槽位继承检出位置, 下标跨帧稳定;
///  - 漏检轨迹: 滑行保持上一位置(两车贴身粘连成长条被面积/边长门滤掉时,
///    双方轨迹原地等待, 分开后各自就近重捕 —— 正是用户实测的双后卫粘连场景);
///  - 门限外新检出: 先占空槽, 无空槽顶替最陈旧轨迹(顶替产生的单帧跳变由
///    OpponentModel 的 300cm/s 护栏丢弃)。
/// 无 OpenCV/Qt 依赖, 可用 g++ 单文件独测(tests/opp_tracker/)。
#include "core/Types.hpp"
#include <array>
#include <cmath>

namespace fira::vision {

class OppTracker {
public:
    static constexpr double kGate = 30.0;   ///< 匹配门限 cm

    /// 喂当帧检出(无序, nDet≤5)。活跃轨迹恒为前缀 0..count()-1。
    /// 无编号重载: detId 全 -1, 纯位置最近邻(金标/现有测试走此路, 逐位不变)。
    void update(const std::array<Vec2, 5>& det, int nDet) {
        std::array<int, 5> noId; noId.fill(-1);
        update(det, noId, nDet);
    }

    /// 带编号重载(2026-07-24): detId[d]=检出d的对手车号(0-4, -1=无号)。真机
    /// 对手解号4-5/5台——同号检出直接锚定历史同号槽位(无视距离), 贴身交叉/面积
    /// 抖动也不串道; 无号检出走位置最近邻兜底。全 -1 时退化=纯最近邻(金标不变)。
    void update(const std::array<Vec2, 5>& det, const std::array<int, 5>& detId, int nDet) {
        bool detUsed[5] = {};
        bool trkHit[5] = {};
        // 阶段0: 编号锚定——检出带号且某活跃槽历史同号 → 直接配对(优先于距离)
        for (int d = 0; d < nDet; ++d) {
            if (detId[d] < 0 || detUsed[d]) continue;
            for (int t = 0; t < count_; ++t) {
                if (trkHit[t] || slotId_[t] != detId[d]) continue;
                pos_[t] = det[d]; stale_[t] = 0;
                trkHit[t] = true; detUsed[d] = true; break;
            }
        }
        // 阶段1: 剩余检出/槽位走贪心全局最小距离配对(5×5 规模, 无需匈牙利)
        for (;;) {
            int bt = -1, bd = -1; double best = kGate;
            for (int t = 0; t < count_; ++t) {
                if (trkHit[t]) continue;
                for (int d = 0; d < nDet; ++d) {
                    if (detUsed[d]) continue;
                    double dist = std::hypot(pos_[t].x - det[d].x, pos_[t].y - det[d].y);
                    if (dist < best) { best = dist; bt = t; bd = d; }
                }
            }
            if (bt < 0) break;
            pos_[bt] = det[bd]; stale_[bt] = 0;
            if (detId[bd] >= 0) slotId_[bt] = detId[bd];   // 最近邻配上则刷新号
            trkHit[bt] = true; detUsed[bd] = true;
        }
        for (int t = 0; t < count_; ++t)
            if (!trkHit[t]) ++stale_[t];        // 滑行: 位置保持
        for (int d = 0; d < nDet; ++d) {
            if (detUsed[d]) continue;
            if (count_ < 5) {                    // 占空槽
                pos_[count_] = det[d]; stale_[count_] = 0;
                slotId_[count_] = detId[d]; ++count_;
            } else {                             // 顶替最陈旧轨迹
                int worst = 0;
                for (int t = 1; t < 5; ++t)
                    if (stale_[t] > stale_[worst]) worst = t;
                if (stale_[worst] > 0) {
                    pos_[worst] = det[d]; stale_[worst] = 0; slotId_[worst] = detId[d];
                }
            }
        }
    }

    const std::array<Vec2, 5>& positions() const { return pos_; }
    int count() const { return count_; }
    int slotId(int i) const { return (i >= 0 && i < 5) ? slotId_[i] : -1; }  ///< 槽位车号(诊断)
    void reset() { count_ = 0; stale_ = {}; slotId_.fill(-1); }

private:
    std::array<Vec2, 5> pos_{};
    std::array<int, 5>  stale_{};   ///< 连续未匹配帧数
    std::array<int, 5>  slotId_{-1, -1, -1, -1, -1};   ///< 每槽历史车号(0-4, -1=无号)
    int count_ = 0;
};

} // namespace fira::vision
