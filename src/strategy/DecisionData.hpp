#pragma once
/// @file DecisionData.hpp
/// @brief 策略可调参数集中管理 — 对应老版 decisiondata[][] + DecisionData.ini
/// @date 2026-07-11
///
/// 【为什么单独成模块】
/// 老版把大量战术阈值散落成魔数 decisiondata[i][j]，运行时从 DecisionData.ini
/// 加载（i=行号，对应属性页某一组；j=0..3 对应该组四个输入框）。移植时若照抄
/// 成 decisiondata[2][0] 这类下标，既看不懂含义、又无法定位。这里把每一组按
/// 【语义命名】收进具名结构，值取自陈旭东版 DecisionData.ini（ini 存 ×100，
/// 加载时 ×0.01 还原厘米/度，见 CPropDecision.cpp 的 0.01*GetPrivateProfileIntA）。
///
/// 【与 ini 的对应】每个字段都标注 decisiondata[i][j] + ini 段名，便于回溯核对。
/// 需要与现场 ini 一致时，改这里的常量即可（未来可升级为运行时读文件）。

namespace fira::strategy {

/// 老版 decisiondata[][] 的具名镜像。全部为编译期常量（当前不从文件加载）。
namespace decision_data {

// ── decisiondata[1] ← 属性页 index 0，ini 段“基本参数” ──
// 旋转速度/总速度/旋转距离/达到边界距离（÷100）
namespace basic {
    constexpr double turnSpeed      = 70.0;  // [1][0] 旋转速度   (ini 7000)
    constexpr double totalSpeed     = 76.0;  // [1][1] 总的速度   (ini 7600)
    constexpr double turnDist       = 7.0;   // [1][2] 旋转距离   (ini 700)
    constexpr double reachBoundDist = 10.0;  // [1][3] 达到边界距离(ini 1000)
}

// ── decisiondata[2] ← 属性页 index 1，ini 段“过球” ──
// 边界距离/撞球点x/撞球点y/撞墙持续时间（÷100）
namespace pushBall {
    constexpr double boundDist     = 6.0;   // [2][0] 边界距离     (decisiondata.dat=6.0)
    constexpr double hitPointX     = 223.0; // [2][1] 撞球点x坐标  (ini 22300)
    constexpr double hitPointY     = 95.0;  // [2][2] 撞球点y坐标  (ini 9500)
    constexpr double hitWallTime   = 400.0; // [2][3] 撞墙持续时间 (ini 40000)
}

// ── 归位站位 X ── (已在 SetPieces.cpp 使用，这里登记以便统一)
// decisiondata[12/32/33][0]，ini 段“守门/后卫/协防队员”的 X站位（÷100）
namespace station {
    constexpr double goalieX   = 4.3;   // [12][0] 守门 站位位置 (ini 430)
    constexpr double defenderX = 20.0;  // [32][0] 后卫 X站位     (ini 2000)
    constexpr double coverX    = 20.0;  // [33][0] 协防 X站位     (ini 2000)
}

// ── 贴身/甩开判定距离 ──
namespace grab {
    constexpr double touchDist = 7.2;   // [0][0] （code 注释 7.2）
}

// ── 小禁区跟球（case 7/8）── decisiondata[7]/[8]（÷100）。数值取自 code 注释；
//    注：ini[小禁区大上半/下半跟球] 略有出入(yUpper=118/yLower_dn=63/yUpper_dn=107)，
//    此处按 code 注释保守取值（差 ≤2cm，对定位钳位无实质影响）。
namespace smallAreaUp {                 // decisiondata[7] = [小禁区大上半跟球]
    constexpr double stationX = 20.0;   // [7][0]
    constexpr double yUpper   = 118.0;  // [7][1] (decisiondata.dat=118)
    constexpr double yLower   = 72.0;   // [7][2]
    constexpr double yOffset  = 5.0;    // [7][3] 跟球车距
}
namespace smallAreaDn {                 // decisiondata[8] = [小禁区大下半跟球]
    constexpr double stationX = 20.0;   // [8][0]
    constexpr double yLower   = 63.0;   // [8][1] (decisiondata.dat=63)
    constexpr double yUpper   = 107.0;  // [8][2] (decisiondata.dat=107)
}

// ── 小禁区垂直防守（case 20/21）── decisiondata[20]/[21]
namespace smallVertUp {                 // decisiondata[20]
    constexpr double xMin = 2.4;        // [20][0] (decisiondata.dat=2.4)
    constexpr double y    = 122.0;      // [20][1] (decisiondata.dat=122)
}
namespace smallVertDn {                 // decisiondata[21]
    constexpr double xMin = 2.0;        // [21][0] (decisiondata.dat=2.0)
    constexpr double y    = 59.0;       // [21][1] (decisiondata.dat=59)
}

} // namespace decision_data
} // namespace fira::strategy
