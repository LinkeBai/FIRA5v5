#pragma once
/// @file Types.hpp
/// @brief Core data types extracted from Globe.h and Defines.h.
///        Zero MFC/Win32 dependency — pure standard C++17.
/// @date 2026-07-06
///
/// Original sources:
///   - FIRA/Globe.h     (global data structures, constants)
///   - FIRA/Defines.h   (game rules, field dimensions, game modes)

#include <cmath>
#include <cstdint>
#include <array>
#include <string>
#include <vector>

namespace fira {

// ═══════════════════════════════════════════════════════════════
//  Basic Math / Geometry Types
// ═══════════════════════════════════════════════════════════════

/// 2D vector (double precision).
/// Replaces: dbPOINT, BallInformation, CPOINTI, POINT, CPoint
struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2() = default;
    constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

    Vec2 operator+(Vec2 o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(Vec2 o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    Vec2 operator/(double s) const { return {x / s, y / s}; }

    double length() const { return std::sqrt(x * x + y * y); }
    double lengthSq() const { return x * x + y * y; }
    double dot(Vec2 o) const { return x * o.x + y * o.y; }
    double cross(Vec2 o) const { return x * o.y - y * o.x; }

    /// Distance to another point.
    double distTo(Vec2 o) const { return (*this - o).length(); }

    /// Normalize to unit vector. Returns zero vector if length is 0.
    Vec2 normalized() const {
        double len = length();
        return (len > 1e-12) ? Vec2{x / len, y / len} : Vec2{0.0, 0.0};
    }

    bool operator==(Vec2 o) const { return x == o.x && y == o.y; }
    bool operator!=(Vec2 o) const { return !(*this == o); }
};

/// Robot pose: 2D position + orientation.
/// Replaces: RobotInford, dbROBOTPOSTURE
struct Pose2D {
    double x     = 0.0;   ///< World X (cm)
    double y     = 0.0;   ///< World Y (cm)
    double theta = 0.0;   ///< Orientation (radians), 0 = +X, CCW positive

    Pose2D() = default;
    Pose2D(double x_, double y_, double t_) : x(x_), y(y_), theta(t_) {}
    Pose2D(Vec2 pos, double t_) : x(pos.x), y(pos.y), theta(t_) {}

    Vec2 position() const { return {x, y}; }
};

/// Differential-drive wheel velocity command.
/// Replaces: dbLRWheelVelocity, ROBOTCOMMAND
struct WheelVelocity {
    double left  = 0.0;
    double right = 0.0;

    WheelVelocity() = default;
    WheelVelocity(double l, double r) : left(l), right(r) {}
};

/// Line segment (used for obstacles / walls).
/// Replaces: dbOBSTACLE, SEGMENT
struct Segment {
    Vec2 a;
    Vec2 b;

    Segment() = default;
    Segment(Vec2 a_, Vec2 b_) : a(a_), b(b_) {}
};

/// Line equation: a*x + b*y + c = 0
/// Replaces: Formulation, LINEFORMULATION
struct LineEquation {
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
};

/// Circle definition.
/// Replaces: CircleFormulation, CIRCLEFORMULATION
struct Circle {
    double x = 0.0;
    double y = 0.0;
    double r = 0.0;

    Circle() = default;
    Circle(double x_, double y_, double r_) : x(x_), y(y_), r(r_) {}
    Vec2 center() const { return {x, y}; }
};

/// 2D rectangle (integer-aligned, for region / bounding box).
/// Replaces: CRect, RECT
struct Rect {
    int left   = 0;
    int top    = 0;
    int right  = 0;
    int bottom = 0;

    Rect() = default;
    Rect(int l, int t, int r, int b) : left(l), top(t), right(r), bottom(b) {}

    int width()  const { return right - left; }
    int height() const { return bottom - top; }
    bool contains(int px, int py) const {
        return px >= left && px <= right && py >= top && py <= bottom;
    }
};

/// 2D integer point (for pixel coordinates).
/// Replaces: CPoint, POINT (when used as pixel coords)
struct Point2i {
    int x = 0;
    int y = 0;
};

/// 2D integer size.
/// Replaces: CSize
struct Size2i {
    int cx = 0;
    int cy = 0;
};

// ═══════════════════════════════════════════════════════════════
//  Math Constants & Utilities
// ═══════════════════════════════════════════════════════════════

constexpr double PI      = 3.14159265358979323846;
constexpr double TWO_PI  = 2.0 * PI;
constexpr double RAD2DEG = 180.0 / PI;
constexpr double DEG2RAD = PI / 180.0;

/// Wrap angle to [0, 2*PI)
inline double normalizeAngle2PI(double theta) {
    theta = std::fmod(theta, TWO_PI);
    if (theta < 0) theta += TWO_PI;
    return theta;
}

/// Wrap angle to [-PI, PI)
inline double normalizeAnglePI(double theta) {
    theta = std::fmod(theta + PI, TWO_PI);
    if (theta < 0) theta += TWO_PI;
    return theta - PI;
}

/// Square a value.
template<typename T>
constexpr T sqr(T x) { return x * x; }

/// Sign function: returns 1 if x > y, -1 otherwise.
inline int sign(double x, double y) { return x > y ? 1 : -1; }

// ═══════════════════════════════════════════════════════════════
//  Field & Game Constants (from Defines.h)
// ═══════════════════════════════════════════════════════════════

namespace field {

    // Field dimensions (cm)
    constexpr double WALL_LEFT   = 0.0;
    constexpr double WALL_RIGHT  = 220.0;
    constexpr double WALL_BOTTOM = 0.0;
    constexpr double WALL_TOP    = 180.0;
    // Legacy lowercase aliases (compat with original Defines.h)
    constexpr double wallleft   = WALL_LEFT;
    constexpr double wallright  = WALL_RIGHT;
    constexpr double wallbottom = WALL_BOTTOM;
    constexpr double walltop    = WALL_TOP;
    constexpr double CENTER_X    = 110.0;
    constexpr double CENTER_Y    = 90.0;

    // Goal dimensions (cm)
    constexpr double GOAL_Y_WIDTH_M = 50.0;   // goal mouth width (medium)
    constexpr double GOAL_Y_WIDTH_L = 90.0;   // goal mouth width (large)
    constexpr double GOAL_X_WIDTH_M = 15.0;   // goal depth (medium)
    constexpr double GOAL_X_WIDTH_L = 35.0;   // goal depth (large)
    constexpr double GOAL_Y_WIDTH_S = 50.0;   // goal mouth width (small)

    // Gate lines
    constexpr double GATE_UP_LINE  = 110.0;
    constexpr double GATE_DN_LINE  = 70.0;
    constexpr double RGATE_X       = 220.0;   // right gate X
    constexpr double RGATE_Y       = 90.0;    // right gate Y

    // Goal lines (expanded)
    constexpr double GOAL_UP_LINE   = 125.0;
    constexpr double GOAL_DN_LINE   = 55.0;
    constexpr double GOALS_UP_LINE  = 115.0;
    constexpr double GOALS_DN_LINE  = 65.0;
    constexpr double GOALL_UP_LINE  = 135.0;
    constexpr double GOALL_DN_LINE  = 45.0;

    // Legacy aliases (compat)
    constexpr double GOAL_LINE_X = WALL_LEFT;
    constexpr double GOAL_Y_MIN  = GOAL_DN_LINE;
    constexpr double GOAL_Y_MAX  = GOAL_UP_LINE;

    // Key reference lines
    constexpr double LINE1 = 20.0;
    constexpr double LINE2 = 35.0;
    constexpr double LINE3 = 60.0;
    constexpr double LINE4 = 170.0;
    constexpr double BOUND1 = 15.0;
    constexpr double BOUND2 = 25.0;

    // Penalty / Free kick positions
    constexpr double RPKFK_X   = 112.5;
    constexpr double RPKFK_Y   = 65.0;
    constexpr double LUP_FB_X  = 37.5;
    constexpr double LUP_FB_Y1 = 25.0;

    // Small / large penalty areas
    constexpr double XIAOJINGQU = 21.0;
    constexpr double DAJINGQU   = 41.0;

    // Other
    constexpr double G_OFFSET   = 5.0;
    constexpr double UP_LINE    = 145.0;
    constexpr double DN_LINE    = 35.0;
    constexpr double NUMBER2    = 3.0;   // from original Defines.h
    constexpr double gVMAX      = 60.0;
    constexpr double Tperiod    = 0.040;      // 40ms control period (25 Hz)
    constexpr double BoundMinDist = 8.0;
    constexpr double CORNERANGLE = PI / 4.0;
    constexpr double BACKANGLE   = PI / 4.0;
    constexpr double FORTHANGLE  = PI / 3.0;

} // namespace field

// ═══════════════════════════════════════════════════════════════
//  Image / Vision Constants (from Globe.h)
// ═══════════════════════════════════════════════════════════════

namespace vision {

    constexpr int CAPTURE_WIDTH  = 1920;
    constexpr int CAPTURE_HEIGHT = 1200;
    constexpr int DISPLAY_WIDTH  = 800;
    constexpr int DISPLAY_HEIGHT = 500;

    constexpr int GRID_SCAN_STEP = 10;   ///< IdentifyAll grid stride (pixels)

    // Blob size filter thresholds (pixel area)
    constexpr int TEAM_SIZE_MIN = 100;
    constexpr int TEAM_SIZE_MAX = 700;
    constexpr int OPP_SIZE_MIN  = 35;
    constexpr int OPP_SIZE_MAX  = 700;
    constexpr int OPP_SIZE_XY   = 6;
    constexpr int BALL_SIZE_MIN = 40;
    constexpr int BALL_SIZE_MAX = 600;
    constexpr int BALL_SIZE_XY  = 6;

    // Ground bitmap display
    constexpr int GROUND_BITMAP_WIDTH  = 550;
    constexpr int GROUND_BITMAP_HEIGHT = 450;
    constexpr int GROUND_BITMAP_X_OFFSET = 124;
    constexpr int GROUND_BITMAP_Y_OFFSET = 22;

    constexpr int CENTER_NUM = 16;  ///< Number of calibration points

    // Stack size for flood-fill region growing
    constexpr int STACK_SIZE = 200;

} // namespace vision

// ═══════════════════════════════════════════════════════════════
//  Object Type Indices (for color threshold array)
// ═══════════════════════════════════════════════════════════════

enum class ObjectType : int {
    TEAM  = 0,   // Our team color patch (yellow)
    MEMB1 = 1,   // Robot ID color 1 (magenta)
    MEMB2 = 2,   // Robot ID color 2 (cyan)
    MEMB3 = 3,   // Robot ID color 3
    MEMB4 = 4,   // Robot ID color 4
    MEMB5 = 5,   // Robot ID color 5
    BALL  = 6,   // Ball (orange)
    OPP   = 7    // Opponent team color (blue)
};

constexpr int kNumObjectTypes = 8;

// ═══════════════════════════════════════════════════════════════
//  Color Thresholds (HSI color space)
// ═══════════════════════════════════════════════════════════════

/// Per-object HSI color threshold.
/// Replaces: HSIThreshold[8][6]
///
/// H: 0–3600 (tenths of degrees)
/// S: 0–100 (percent)
/// I: 0–255 (raw intensity)
/// 一个独立的 HSI 小盒子（离散采样扇面）。
/// H 支持环绕（h_max < h_min 表示跨 0°/360°）。
struct HsiBox {
    int h_min = 0;
    int h_max = 0;
    int s_min = 0;
    int s_max = 0;
    int i_min = 0;
    int i_max = 0;

    bool matches(int h, int s, int i) const {
        // Quick reject on S and I
        if (s < s_min || s > s_max) return false;
        if (i < i_min || i > i_max) return false;
        // H with wrap-around support
        if (h_max >= h_min) {
            return h >= h_min && h <= h_max;
        } else {
            return h >= h_min || h <= h_max;
        }
    }
};

struct ColorThreshold {
    int h_min = 0;
    int h_max = 3600;
    int s_min = 0;
    int s_max = 100;
    int i_min = 0;
    int i_max = 255;

    /// 离散附加小盒（"累加采样"追加）。匹配 = 主盒或任一附加盒命中，
    /// 盒间空隙不匹配 —— 避免并集把两团色相中间的无关颜色吞进来。
    std::vector<HsiBox> extra;

    /// Check whether an HSI pixel falls within this threshold
    /// (main box or any extra box). Handles hue wrap-around.
    bool matches(int h, int s, int i) const {
        HsiBox main{h_min, h_max, s_min, s_max, i_min, i_max};
        if (main.matches(h, s, i)) return true;
        for (const auto& b : extra)
            if (b.matches(h, s, i)) return true;
        return false;
    }
};

/// Full color threshold table (8 object types × 6 values).
using ColorThresholdTable = std::array<ColorThreshold, kNumObjectTypes>;

// ═══════════════════════════════════════════════════════════════
//  Camera Calibration Parameters (Tsai model)
// ═══════════════════════════════════════════════════════════════

/// 11-parameter Tsai camera model.
/// Replaces: struct cc from Globe.h
struct CameraParams {
    double Rx = 0.0;   // Rotation X (rad)
    double Ry = 0.0;   // Rotation Y (rad)
    double Rz = 0.0;   // Rotation Z (rad)
    double Tx = 0.0;   // Translation X (mm)
    double Ty = 0.0;   // Translation Y (mm)
    double Tz = 0.0;   // Translation Z (mm)
    double f  = 0.0;   // Effective focal length (mm)
    double k1 = 0.0;   // 1st order radial distortion
    double cx = 960.0; // Principal point X (pixels)
    double cy = 600.0; // Principal point Y (pixels)
    double sx = 1.0;   // Pixel aspect ratio / scale factor
};

// ═══════════════════════════════════════════════════════════════
//  Game Configuration
// ═══════════════════════════════════════════════════════════════

/// Game mode.
/// Replaces: DEGameMode constants
enum class GameMode : int {
    Simu5  = 0,   // Simulation 5v5
    NaroSot = 1,  // NaroSot league
    MiroSot = 2,  // MiroSot league
    Simu11 = 3    // Simulation 11v11
};

/// Field half selection.
/// Replaces: DEGameGround constants
enum class FieldHalf : int {
    Left  = 0,
    Right = 1
};

/// Game start state.
/// Replaces: DEStartState constants
enum class StartState : int {
    Defense = 1,
    Attack  = 0
};

/// Set-piece / start mode.
/// Replaces: DEStartMode constants
enum class StartMode : int {
    NormalStart  = 0,
    PenaltyKick  = 1,
    GoalKick     = 2,
    FreeKick     = 3,
    FreeBall     = 4,
    PenaltyOnly  = 5
};

/// Strategy style.
enum class StrategyStyle : int {
    Style1 = 0, Style2 = 1, Style3 = 2, Style4 = 3,
    Style5 = 4, Style6 = 5, Style7 = 6, Style8 = 7
};

/// Complete game configuration.
/// Replaces: DEGame struct
struct GameConfig {
    GameMode      mode        = GameMode::MiroSot;
    FieldHalf     fieldHalf   = FieldHalf::Left;
    StartState    startState  = StartState::Attack;
    StartMode     startMode   = StartMode::NormalStart;
    StrategyStyle strategy    = StrategyStyle::Style1;
    int           kickMode    = 0;  // DEStartKiclMode
    int           kickLR      = 0;  // DESKickLR
    int           goalKickMode = 0; // DEGaolKickMode
    int           dqDirect    = 0;  // DEDQDirect
    int           dqsmDirect  = 0;  // DEDQSMDirect
    Point2i       goalKickPoint;    // DEGoalKickPoint
    // 【主动偏离·增强】后场解围: 球在本方1/3区低速滞留>2s时, 派离球最近的非守门车
    // 临时切 role26(清球)。默认 false=完全忠实旧版(frame_diff/golden 不受影响)。
    bool          clearanceBoost = false;
    // 【世界决策模型】自适应参数档: OpponentModel 感知对手原型后按档切换 Tunables
    // (未注册原型回落忠实默认)。默认 false=纯忠实。
    bool          adaptiveProfiles = false;
    // 【保险·开球手失联降级】主开球手(1/2号车)未被视觉识别时, 定位球钉位役改由
    // 在场车按离球距离竞争。默认 false=忠实钉位(1号车包办, 失联=该定位球废掉)。
    bool          kickerFallback = false;
    // 【保险·主攻远球救援】旧版固有缺陷: 射门役(全场射68/撞墙射2等)在"车在己方
    // 深处+球远在对方半场"的冷盘面会倒车画弧不奔球(2026-07-14 现场日志复现,
    // 新旧引擎逐位相同)。开=背球超1秒接管为奔球后站位, 贴近球交还原链;
    // 默认 false=逐位原版。
    bool          attackRescue = false;
    // 【世界模型v2·条件化策略矩阵】参数=忠实+conf×(W·φ+b) 每帧连续调整
    // (取代离散档位表; 矩阵经 setPolicyMatrix 注入, 全零矩阵/conf=0 ⇒ 逐位忠实)。
    // 默认 false=忠实。与 adaptiveProfiles 同开时矩阵优先(引擎内后写)。
    bool          policyMatrix = false;
    // 【保险·互撞解锁】真机固有缺陷(2026-07-15 现场实锤, 蓝队4车): 我方两车保险杠
    // 咬死互别(role1×role68 顶角争球)或全速怼上趴窝后卫(role68×role32/33), 电机
    // 堵转"死机"——旧版毯式 AvoidSelfDeal 本就是死代码(忠实不接), attackRescue 只救
    // 距球>40cm 的远球场景, 接触死锁无任何解围。仿真 separateCars 每帧弹开重叠,
    // 真车会物理锁死=sim2real 缝隙。开=接触+双静止+指令仍发 0.8s → 低优先方倒车
    // 弧让位 0.6s(分离即释放)。默认 false=逐位原版。
    bool          mutualUnstick = false;
    // 【保险·环境卡死解锁】(2026-07-19, L2部署当日真机实锤: 蓝队2号车顶场边/墙角
    // 持续>1s 指令拉满位移为零, mutualUnstick 只解车-车死锁管不到车-环境死锁)。
    // 检测: 单车连续25帧(1s)自身位移<0.6cm 且 净前进指令|(L+R)/2|>12 → 判定
    // 卡死, 倒车弧15帧(0.6s)按车号奇偶分侧打破对称僵局(无对方车可借力借方向)。
    // (判据用净平移而非|L|+|R|: 原地转向位移为零是正常动作, 2026-07-19 空场
    // 首测车1中央转身被误判×3 实锤修正)
    // 与 mutualUnstick 共享检测节奏但状态独立(各自计时/释放, 互不覆盖指令);
    // envUnstick 开启时若某车已被 mutualUnstick 接管让位, 本机制跳过该车一帧
    // (避免两套倒车指令打架)。默认 false=逐位原版。
    bool          envUnstick = false;
    // 【保险·拉锯断路器】(2026-07-19 空场实锤: 车2/车4 在r54防守窄带互相让行
    // 双方微指令"让死"——与互撞解锁的"顶死"互为镜像; 互撞解锁弹开后策略又派回
    // 原地, 单场拉锯7次)。检测独立且窗口化抗噪: 两车贴近(<12cm)持续2s 且双方
    // 50帧窗位移均<4cm(逐帧位移判据在真机视觉抖动32%帧>0.6cm下永不连续满足,
    // 补真世界0触发实锤) → 离球远者侧移脱离(垂直两车连线靠场中一侧25cm,
    // toPositionPD驱动≤4秒), 换进位几何打断循环。同对10秒冷却。默认false=逐位原版。
    bool          standoffBreaker = false;
    // 【保险·归位摩擦地板】(2026-07-19 真机实锤: 车3归位目标在身后, toPositionN
    // 转身相输出仅±15量级——仿真无摩擦地板转得动, 真车亚静摩擦朝向96↔99°发抖
    // 数分钟不归位; 反解证实全场任意球位皆复现, 非避障所致)。开=归位驱动相输出
    // max(|L|,|R|)<20 且距目标>10cm 时换 minRotSpeed 果断原地转(保持原差动方向)。
    // 默认 false=逐位原版(frame_diff H1/H2 归位金标保护); App 常开。
    bool          homingFrictionFloor = false;
    // 【保险·我方车丢失滑行】(2026-07-17 验收前夜) 真机识别闪断(阈值边缘/遮挡)
    // 时旧行为=当帧零指令→车抽搐/趴窝(2026-07-16 现场 1~3/5 识别实锤)。
    // 开=丢失≤12帧(0.5s)按最后已知位姿继续执行, 超时才零指令(防幻影)。
    // 默认 false=逐位原版; 真机经 syncGameConfig 常开。
    bool          lostCarCoast = false;
    // 【调试日志开关】(2026-07-17 凌晨) game_debug/homing_debug 逐帧追加日志
    // 此前无条件写: 联赛12并行进程×双引擎自博弈一夜灌满 91GB 撑爆 C 盘(实锤)。
    // 默认 false=仿真/工装静默; App 经 syncGameConfig 常开(诊断页/AI分析要读)。
    bool          debugGameLog = false;
    // 【策略节拍倍率】(2026-07-27, strategyHz/25): 我方新增帧常数(修复包/保险层时长)
    // 按此倍率换算, 原版常数不动(原版本就在~90fps下调教)。1.0=25Hz基线(金标/仿真恒1)。
    double        strategyRateScale = 1.0;
};

// ═══════════════════════════════════════════════════════════════
//  Field Zone Classification
// ═══════════════════════════════════════════════════════════════

/// Field zones used by GetAreaNo().
/// From Defines.h lines 144-163.
///
///   |LUpCorner=5 |   UpBound=1     | RUpCorner=3 |
///   |LZone=10    | Back=7 | Mid=8  | Front=9     | RZone=11 |
///   |LDownCorner=6|   DownBound=2   | RDownCorner=4|
///
enum class FieldZone : int {
    UpBound     = 1,
    DownBound   = 2,
    RUpCorner   = 3,
    RDownCorner = 4,
    LUpCorner   = 5,
    LDownCorner = 6,
    BackField   = 7,
    MidField    = 8,
    FrontField  = 9,
    LZone       = 10,
    RZone       = 11
};

// ═══════════════════════════════════════════════════════════════
//  Ball Trajectory Prediction
// ═══════════════════════════════════════════════════════════════

/// Forecast ball information.
/// Replaces: FORCASTBALL
struct BallForecast {
    LineEquation trajectory;   ///< Linear trajectory line
    double angle    = 0.0;     ///< Direction angle (rad)
    double velocity = 0.0;     ///< Speed estimate
    Vec2   position;           ///< Predicted position
};

// ═══════════════════════════════════════════════════════════════
//  Motion / Control Parameters
// ═══════════════════════════════════════════════════════════════

/// PD controller parameters for angle control.
/// Replaces: AngleParameter
struct AngleParams {
    double kp            = 2.5;
    double kd            = 0.1;
    double angleError    = 5.0;    ///< Min distinguishable angle (degrees)
    double maxAngleSpeed = 120.0;  ///< Max rotational speed
    double maxAngle      = 30.0;   ///< Max angle for speed control
    double maxMoveSpeed  = 60.0;
};

/// PD controller parameters for position control.
/// Replaces: MoveParameter, MOVEPARAMETER
struct MoveParams {
    double maxDistance  = 100.0;
    double maxDistanceG = 80.0;
    double vMax         = 60.0;
    double v_max        = 40.0;
    double maxAngle     = 90.0;
    double kp4pospd     = 1.8;
    double kd4pospd     = 0.05;
    double kp4pospdG    = 2.0;
    double kd4pospdG    = 0.08;
};

/// Decision-making parameters (strategy tuning).
/// Replaces: DecisionParamter
struct DecisionParams {
    int    numPara   = 0;
    int    startSW   = 0;
    int    charNo    = 0;
    int    robotNo   = 0;
    bool   nReset    = false;
    Vec2   ball;
    Vec2   oldBall;
    std::array<Vec2, 7> oldBallPts;
    std::array<Pose2D, 7> robots;
    BallForecast pBall;
};

/// Access / obstacle avoidance parameters.
/// Replaces: AccessParameter
struct AccessParams {
    Vec2    obstPt;
    Vec2    targetPt;
    int     x        = 0;
    int     y        = 0;
    int     boundNo  = 0;
    Pose2D  charRobot;
};

// ═══════════════════════════════════════════════════════════════
//  Vision Result (output of vision pipeline)
// ═══════════════════════════════════════════════════════════════

/// Structured vision output — one per frame.
struct VisionResult {
    std::array<Pose2D, 5> ourRobots;       ///< Our 5 robots (world coords)
    std::array<Vec2, 5>   ourRobotsPixel;  ///< 我方 5 车的图像像素坐标（在原图上标车号用）
    std::array<int, 5>    robotIDs;        ///< ID of each robot (0-4)
    int                   numOurRobots = 0;///< How many were actually found

    std::array<Vec2, 5>   opponents;       ///< Opponent positions (world coords)
    int                   numOpponents = 0;
    // 当帧原始对手检出(未过跟踪器, 仅供画面标注)
    std::array<Vec2, 5>   opponentsPixel{};     ///< 像素坐标(画圈)
    std::array<Vec2, 5>   opponentsRawWorld{};  ///< 对应世界坐标 cm(标数)
    int                   numOpponentsRaw = 0;
    // ── 对手编号+朝向解码(2026-07-20): 对手色标与我方同编码方式且车号色点同色系,
    // 解码链(黑条定向+色点读号)直接复用。★独立支线★: 仅供画面叠加与 DataRecorder
    // 录制(逐对手行为库/真机日志回流的原料)——策略消费的 opponents[](跟踪器路径)
    // 原样不动, φ 特征的排列不变设计不受影响。
    std::array<Pose2D, 5> oppIdentWorld{};  ///< 已解码对手位姿(世界系, 含朝向)
    std::array<Vec2, 5>   oppIdentPixel{};  ///< 像素坐标(叠加标注用)
    std::array<int, 5>    oppIdentIDs{};    ///< 对手车号 0-4
    int                   numOppIdent = 0;  ///< 成功解码的对手数

    Vec2   ball;                            ///< Ball position (world coords, cm)
    Vec2   ballPixel{-1, -1};               ///< 球的图像像素坐标（未标定也能画在原图上）
    bool   ballVisible = false;             ///< Was the ball detected?

    // 被场外裁决剔除的我方车(2026-07-23): 只供画面标注("场外"灰显), 不进策略。
    // 此前被剔除的车完全隐身, 现场无法区分"没检出"与"被判场外"——观察盲区。
    std::array<Pose2D, 5> ourExcluded{};
    std::array<Vec2, 5>   ourExcludedPixel{};
    std::array<int, 5>    ourExcludedIDs{};
    int numOurExcluded = 0;

    // ── 调试：所有队标块的中心 + 4 个色标识别点（像素坐标），核对色标几何用 ──
    int numTeamBlobs = 0;
    std::array<Vec2, 8> teamCenterPx{};
    std::array<std::array<Vec2, 4>, 8> teamRefPx{};
    bool visionDenseScan = false;
    // Diagnostic-only: decoded ID (0..4), -1 black-side ambiguity, -2 color code failure.
    std::array<int, 8> teamDecode{};
    std::array<std::array<int, 4>, 8> teamPointColor{}; // -1 unknown, 0 black, 1 purple, 2 green
    std::array<std::array<Vec2, 4>, 8> teamBoxPx{};

    double timestamp = 0.0;                 ///< Frame timestamp (seconds)
    long long hostCaptureUtcMs = 0; // Host receipt before image processing; not camera exposure time.
};

// ═══════════════════════════════════════════════════════════════
//  Robot Command Output (from strategy engine)
// ═══════════════════════════════════════════════════════════════

/// Per-robot command array.
using WheelVelocityArray = std::array<WheelVelocity, 12>;  // indices 1-11 used

} // namespace fira
