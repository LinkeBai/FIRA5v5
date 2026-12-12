/// @file ZoneClassifier.cpp
/// @brief 场地区域分类完整实现 — 移植自 DecisionMakingx.cpp GetAreaNo() (line 15638)
/// @date 2026-07-06
///
/// 将 220×180cm 的场地划分为 23+ 个战术区域。
/// 区域划分基于球的位置，用于阵型选择和角色分配。
///
/// 场地布局（左半场视角，原点左下角）：
///   ┌──────────┬─────────────────────────┬──────────┐
///   │LUpCorner │      UpBound (4,5)      │RUpCorner │
///   │   (13)   │                         │   (14)   │
///   ├──────────┼──────┬─────────┬────────┼──────────┤
///   │          │ Back │  Mid    │ Front  │          │
///   │  LZone   │Field │ Field   │ Field  │  RZone   │
///   │  (20,21) │(1-3) │ (6-8)   │ (9-12) │ (22,23)  │
///   ├──────────┼──────┴─────────┴────────┼──────────┤
///   │LDownCrnr │     DownBound (16,17)   │RDnCorner │
///   │   (15)   │                         │   (18)   │
///   └──────────┴─────────────────────────┴──────────┘
///
/// 禁区定义：
///   小禁区 (XIAOJINGQU) = 21cm 从底线
///   大禁区 (DAJINGQU)   = 41cm 从底线

#include "StrategyCommon.hpp"
#include "ZoneClassifier.hpp"
#include <cmath>

namespace fira::strategy {


// ═══════════════════════════════════════════════════════════════
//  区域分类 — 忠实移植老版 GetAreaNo() (DecisionMakingx.cpp:15638-15816)
// ═══════════════════════════════════════════════════════════════
//
// 老版用「点+斜率」画斜线，再判断球在斜线上/下方来分角区/边区，区号 1-32。
// 这里用内联 tan 公式复现 cn_PointSlopeLine + getValLine：
//   lineYatX(px,py,ang,X) = 过 (px,py) 斜率 tan(ang) 的直线在 x=X 处的 y
//   lineXatY(px,py,ang,Y) = 同一直线在 y=Y 处的 x
// 与老版逐行对应，区号语义、边界、修正回写全部保留。
//
// 注意：调用前 StrategyEngine::preProcess 已把右半场镜像到「我方守 x=0」的规范
// 坐标系，故本函数只实现老版的单一场地逻辑，classifyZone 不再二次镜像。

static double lineYatX(double px, double py, double ang, double X) {
    return py + std::tan(ang) * (X - px);
}
static double lineXatY(double px, double py, double ang, double Y) {
    return px + (Y - py) / std::tan(ang);
}

static int classifyGetAreaNo(Vec2 b) {
    const double x = b.x, y = b.y;
    int number = 0;

    if (x <= LINE3) {
        if (y <= CENTER_Y - GOAL_Y_WIDTH_M / 2.0) {
            double p2y = lineYatX(LINE1, BOUND1, PI - CORNERANGLE, BOUND1);
            if (x >= BOUND1 && y >= BOUND1)          number = 13;
            else if (y <= BOUND1 && x >= LINE1)      number = 14;
            else if (x <= BOUND1 && y >= p2y) {
                number = (y <= CENTER_Y - GOAL_Y_WIDTH_L / 2.0) ? 7 : 6;
            } else                                   number = 8;
            if (number == 13) {
                double yco = lineYatX(LINE1, BOUND1, PI - CORNERANGLE, x);
                if (yco > y) number = 8;
                yco = lineYatX(GOAL_X_WIDTH_M, CENTER_Y - GOAL_Y_WIDTH_M / 2.0,
                               -BACKANGLE, x);
                if (yco < y) number = 16;
            }
        }
        else if (y <= CENTER_Y) {
            number = (x <= GOAL_X_WIDTH_M) ? 5 : 16;
        }
        else if (y <= CENTER_Y + GOAL_Y_WIDTH_M / 2.0) {
            number = (x <= GOAL_X_WIDTH_M) ? 4 : 15;
        }
        else {
            double p2y = lineYatX(LINE1, walltop - BOUND1, CORNERANGLE, BOUND1);
            if (x >= BOUND1 && y <= walltop - BOUND1)     number = 10;
            else if (y >= walltop - BOUND1 && x >= LINE1) number = 9;
            else if (x <= BOUND1 && y <= p2y) {
                number = (y >= CENTER_Y + GOAL_Y_WIDTH_L / 2.0) ? 2 : 3;
            } else                                        number = 1;
            if (number == 10) {
                double yco = lineYatX(LINE1, walltop - BOUND1, CORNERANGLE, x);
                if (yco < y) number = 1;
                yco = lineYatX(GOAL_X_WIDTH_M, CENTER_Y + GOAL_Y_WIDTH_M / 2.0,
                               BACKANGLE, x);
                if (yco > y) number = 15;
            }
        }
        if (number == 15 && x <= LINE2) number = 11;
        if (number == 16 && x <= LINE2) number = 12;
    }
    else {
        const double px = wallright - GOAL_X_WIDTH_M;
        const double py = CENTER_Y - GOAL_Y_WIDTH_M / 2.0;
        double p2x = lineXatY(px, py, FORTHANGLE, BOUND1);
        if (x < p2x) {
            if (y <= BOUND1)                   number = 21;
            else if (y <= walltop - BOUND1)    number = 19;   // 老版 20/19/18 均归 19
            else                               number = 17;
        }
        else {
            if (y <= CENTER_Y - GOAL_Y_WIDTH_M / 2) {
                double yco = lineYatX(px, py, FORTHANGLE, x);
                number = (yco <= y) ? 24 : 25;
                if (number == 25) {
                    double cx = wallright - LINE1, cy = BOUND1;
                    double p2y = lineYatX(cx, cy, CORNERANGLE, wallright - BOUND1);
                    if (y <= BOUND1 && x <= wallright - LINE1)          number = 21;
                    else if (x >= wallright - BOUND1 && y >= p2y)       number = 29;
                    else {
                        double yco2 = lineYatX(cx, cy, CORNERANGLE, x);
                        if (yco2 >= y) number = 30;
                    }
                }
            }
            else if (y <= CENTER_Y + GOAL_Y_WIDTH_M / 2) {
                if (x >= wallright - GOAL_X_WIDTH_M) number = 28;
                else number = (y <= CENTER_Y) ? 24 : 23;
            }
            else {
                const double qx = wallright - GOAL_X_WIDTH_M;
                const double qy = CENTER_Y + GOAL_Y_WIDTH_M / 2;
                double yco = lineYatX(qx, qy, PI - FORTHANGLE, x);
                number = (yco >= y) ? 23 : 22;
                if (number == 22) {
                    double cx = wallright - LINE1, cy = walltop - BOUND1;
                    double p2y = lineYatX(cx, cy, PI - CORNERANGLE, wallright - BOUND1);
                    if (y >= walltop - BOUND1 && x <= wallright - LINE1) number = 17;
                    else if (x >= wallright - BOUND1 && y <= p2y)        number = 27;
                    else {
                        double yco2 = lineYatX(cx, cy, PI - CORNERANGLE, x);
                        if (yco2 <= y) number = 26;
                    }
                }
            }
            if (number == 23 || number == 24) {
                if (y <= BOUND2)                    number = 19;
                else if (x <= LINE4)                number = 19;
                else if (y >= walltop - BOUND2)     number = 19;
            }
        }
    }
    if (number == 17 && x > CENTER_X) number = 31;
    if (number == 21 && x > CENTER_X) number = 32;
    return number;
}

// ═══════════════════════════════════════════════════════════════
//  公有接口
// ═══════════════════════════════════════════════════════════════

int classifyZone(Vec2 ball, FieldHalf /*half*/) {
    // 右半场镜像已在 preProcess 完成，这里直接跑规范系下的 GetAreaNo。
    return classifyGetAreaNo(ball);
}

// ── 边界区域分类 — 忠实移植 GetBoundAreaNo() (DecisionMakingx.cpp:23027-23066) ──
int boundAreaNo(Vec2 pt) {
    int n;
    if (pt.y > walltop / 2) {                 // 上半场
        if      (pt.x < 15)                n = 1;   // 左墙
        else if (pt.y > walltop - 15)      n = 2;   // 上墙
        else if (pt.x > wallright - 15)    n = 3;   // 右墙
        else                               n = 7;   // 中间
    } else {                                  // 下半场
        if      (pt.x < 15)                n = 4;   // 左墙
        else if (pt.y < 15)                n = 5;   // 下墙
        else if (pt.x > wallright - 15)    n = 6;   // 右墙
        else                               n = 8;   // 中间
    }
    return n;
}

const char* zoneName(int zone) {
    switch (zone) {
        case 1:  return "后场中路(BackCenter)";
        case 2:  return "后场左下角(LBCorner)";
        case 3:  return "后场下半区(BackLow)";
        case 4:  return "后场上边线(BackUp)";
        case 5:  return "后场左上角(LUCorner)";
        case 6:  return "中场中心(MidCenter)";
        case 7:  return "中场下边(MidDown)";
        case 8:  return "中场上边(MidUp)";
        case 9:  return "前场中路(FrontCenter)";
        case 10: return "前场下边(FrontDown)";
        case 11: return "前场上边(FrontUp)";
        case 12: return "对方禁区前沿(GoalMouth)";
        case 13: return "后场上角内(UpInner)";
        case 14: return "右上角(RUpCorner)";
        case 15: return "右下角(RDnCorner)";
        case 16: return "后场下边内(LowInner)";
        case 17: return "后场下边外(LowOuter)";
        case 18: return "后场右下角(RBCorner)";
        case 19: return "后场上半区(BackHigh)";
        case 20: return "中场下半区(MidLow)";
        case 21: return "中场上半区(MidHigh)";
        case 22: return "前场下半区(FrontLow)";
        case 23: return "前场上半区(FrontHigh)";
        // 特殊标记
        case 100: return "小禁区(XiaoJinQu)";
        case 101: return "大禁区(DaJinQu)";
        default: return "未知区域";
    }
}

} // namespace fira::strategy
