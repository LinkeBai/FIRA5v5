/// @file MotionControl.cpp
/// @brief 运动控制模块完整实现 — 移植自 DecisionMakingx.cpp 第 26–34397 行
/// @date 2026-07-06
///
/// 每函数标注了原代码行号以便对照。
/// 机器人为差速驱动模型：左轮正转前进、右轮正转前进。
/// 原地旋转：左轮 -speed, 右轮 +speed → 逆时针。

#include "StrategyCommon.hpp"
#include "MotionControl.hpp"
#include "Tunables.hpp"
#include "Shooting.hpp"   // toPositionNew 结尾调用 endProcess()（老版 ToPositionNew 同款耦合）
#include "Avoidance.hpp"  // csToPosition68 调用 avoidBall()（老版 AvoidBall 同款耦合）
#include "PerformanceTables.hpp"  // csCurveShootFball 用 getCharPerformance/lookupPerformance
#include <cmath>
#include <algorithm>

namespace fira::strategy {

// ═══════════════════════════════════════════════════════════════
//  全局参数
// ═══════════════════════════════════════════════════════════════

static MotionParams g_params;

void setMotionParams(const MotionParams& p) { g_params = p; }
const MotionParams& motionParams() { return g_params; }

// 忠实镜像老版 m_MoveParameter / m_AngleParameter（参数集中，见 .hpp 说明）
static MoveParams  g_move;
static AngleParams g_angle;
const MoveParams&  moveParams()  { return g_move; }
const AngleParams& angleParams() { return g_angle; }

// 上下文注册: 运动参数配置(不在 engine.reset 路径, 双引擎各持 → 必须随上下文换)
bool registerCtxVar(void* p, decltype(sizeof(int)) n);   // 声明见 StrategyContext
void registerMotionCtxVars() {
    registerCtxVar(&g_params, sizeof(g_params));
    registerCtxVar(&g_move, sizeof(g_move));
    registerCtxVar(&g_angle, sizeof(g_angle));
}

// ── 辅助：计算两角度差（返回 [-PI, PI)）──
static double angleDiff(double a, double b) {
    return normalizeAnglePI(a - b);
}

// ═══════════════════════════════════════════════════════════════
//  一、旋转运动原语
// ═══════════════════════════════════════════════════════════════

// 1.1 原地旋转 — 原 Turn() line 390
// speed>0 逆时针(CCW), speed<0 顺时针(CW)
// 左轮负、右轮正 → 机器人逆时针旋转
void turn(double speed, WheelVelocity& out) {
    out.left  = -speed;  // 左轮反转
    out.right =  speed;  // 右轮正转
}

// 1.2 PD 角度旋转到目标角度 — 原 TurnToAnglePD() line 173
// 1.2 PD 角度控制器 — 逐行照搬老版 TurnToAnglePD() (DecisionMakingx.cpp:173-248)
// 2026-07-12 忠实移植（此前是简化占位：kpAngle=2.5/maxAngleSpeed=120/minRotSpeed=40
// floor/度制，与老版 Kp=18[NOCLOCK时18.5]/MaxAngleSpeed=40/无floor/弧度/象限分支 完全
// 不同——Golden Master 测出 toPositionPD 退化分支 1440/16800 不匹配即源于此）。
// 坐标系（2026-07-12 定稿）：旧版与新版都在世界系，本函数无内部翻转，逐字照搬老版
// Difference = robot.theta - dbAngle（原 line 180）。clock：0=NOCLOCK 最短路径(象限逻辑)；
// 1=CLOCKWISE/-1=ANTICLOCK。共享参数走 angleParams()；老版 clock==0 时把 Kp 覆盖为 18.5。
// Golden Master 双喂世界系验证逐位一致。
void turnToAnglePD(const Pose2D& robot, double targetAngle,
                   int clockwise, WheelVelocity& out, bool fixWrapDeadzone) {
    const double AngleError    = angleParams().AngleError;     // 5° — m_AngleParameter.AngleError
    const double MaxAngleSpeed = angleParams().MaxAngleSpeed;  // 40 — m_AngleParameter.MaxAngleSpeed
    double Kp = angleParams().Kp;                              // 18 — m_AngleParameter.Kp

    double Difference = normalizeAngle2PI(robot.theta - targetAngle);   // 原 line 180
    // 死区判定(2026-07-19 归位角度震荡修复, 默认关=逐位老版): 老版直接拿未卷绕的
    // Difference([0,2π))比 AngleError——车转过头一点点(真实误差为负小值)会被卷成
    // 接近2π, 判不出"已到位", 于是永远在小范围反复修正、绝不停(归位实锤震荡)。
    // fixWrapDeadzone=true 时改用最短路径角距离判定, 语义等价"真的够近就停"；
    // 只影响停止判据, 后续转向速度/方向计算不变(仍用原始 Difference 走原逻辑)。
    double deadzoneCheck = fixWrapDeadzone ? std::min(Difference, 2 * PI - Difference)
                                            : Difference;
    if (deadzoneCheck <= AngleError) { out.left = out.right = 0; return; }  // 原 182-187

    int Quadrant = 0;
    if (clockwise == -1) {                       // ANTICLOCK — 原 189-190
        Difference = 2 * PI - Difference;
    } else if (clockwise == 0) {                 // NOCLOCK 象限判定 — 原 191-210
        if (Difference >= 0 && Difference < PI / 2)              Quadrant = 1;
        else if (Difference >= PI / 2 && Difference < PI)      { Quadrant = 2; Difference = PI - Difference; }
        else if (Difference >= PI && Difference < 3 * PI / 2)  { Quadrant = 3; Difference = Difference - PI; }
        else                                                  { Quadrant = 4; Difference = 2 * PI - Difference; }
    }
    if (clockwise == 0) Kp = 18.5;               // 原 213: clock==0 时 Kp 覆盖为 18.5
    double SameSpeed = Kp * Difference;          // 原 214（Kd 微分项老版注释掉）
    if (SameSpeed > MaxAngleSpeed) SameSpeed = MaxAngleSpeed;   // 原 215-216

    if (clockwise == 1) {                        // CLOCKWISE — 原 218-221
        out.left = SameSpeed; out.right = -SameSpeed;
    } else if (clockwise == -1) {                // ANTICLOCK — 原 222-226
        out.left = -SameSpeed; out.right = SameSpeed;
    } else {                                     // NOCLOCK 按象限 — 原 227-246
        if (Quadrant == 1 || Quadrant == 3) { out.left = SameSpeed;  out.right = -SameSpeed; }
        else                                { out.left = -SameSpeed; out.right = SameSpeed; }
    }
}

// 1.3 无方向限制的 PD 角度旋转 — 原 s_TurnToAnglePD() line 249
// 自动选择最短路径旋转
void turnToAnglePD(const Pose2D& robot, double targetAngle,
                   WheelVelocity& out, bool fixWrapDeadzone) {
    turnToAnglePD(robot, targetAngle, 0, out, fixWrapDeadzone);  // clockwise=0 = 最短路径
}

// 1.4 PD 旋转到面向目标点 — 原 TurnToPointPD() line 371
// 计算目标点相对于机器人的方向角，然后旋转到该角度
void turnToPointPD(const Pose2D& robot, Vec2 target,
                   int clockwise, WheelVelocity& out) {
    // atan2(dy, dx) 计算目标方向角
    double desiredAngle = std::atan2(target.y - robot.y,
                                     target.x - robot.x);
    turnToAnglePD(robot, desiredAngle, clockwise, out);
}


// ═══════════════════════════════════════════════════════════════
//  二、平移运动原语
// ═══════════════════════════════════════════════════════════════

// 2.1 沿固定角度移动 — 原 MoveOnAngle() line 412
// 核心原理：speed 控制前后运动，角度误差控制旋转
// 左轮 = speed - rotation    (rotation 使左轮减速 = 左转)
// 右轮 = speed + rotation    (rotation 使右轮加速 = 左转)
void moveOnAngle(const Pose2D& robot, double angle,
                 double speed, WheelVelocity& out) {
    // 计算当前朝向与目标角度的误差
    double err = angleDiff(angle, robot.theta);
    double errDeg = err * RAD2DEG;
    // PD 旋转修正量
    double rot = g_params.kpAngle * errDeg;
    rot = clamp(rot, g_params.maxAngleSpeed);
    // 差速修正：左轮减速、右轮加速 → 机器人向左旋转
    out.left  = speed - rot;
    out.right = speed + rot;
}

// 2.2 简单移向目标点（无速度参数）— 原 Move2Pt() line 479-535
// 2026-07-12 忠实移植（此前为占位：maxSpeed/2 转调带速度版 + moveOnAngle 占位，
// 与老版 V_max 四象限 cos 差速 + 偏角>75° 退化 TurnToPointPD 的行为完全不同）。
//
// 老版把机器人当原点、机器人朝向当 y 轴（旋转 θ-π/2）后，按目标落在的象限
// 用 cos 给内侧轮降速实现转向；|theta-π/2| > MaxAngle(75°) 时退化为
// TurnToPointPD 先原地转向。常量照搬老版初值：V_max=70(line 4555)、
// MaxAngle=75°(line 4567)、k1=1.0(line 483)。
//
// 坐标系：preProcess 已把 robots_ 翻成世界系(Y↑, θ 取负)，而老版这段计算在
// 图像系(Y↓)。与已忠实移植的 toPositionPD/toPositionN 同一约定，函数内先把
// 位姿翻回图像系(ry=180-y, rth=2π-θ, ty=180-target.y) 再套老版公式；theta 由
// 翻转后坐标算出，无需再单独翻。退化分支的 TurnToPointPD 是已忠实的世界系版本，
// 故直接传世界系 robot/target（与 toPositionPD line 227 用法一致），不传翻转值。
void moveToPoint(const Pose2D& robot, Vec2 target,
                 WheelVelocity& out) {
    const double k1       = 1.0;                    // 原 line 483
    const double V_max    = moveParams().V_max;                   // m_MoveParameter.V_max，原 line 4555
    const double MaxAngle = angleParams().MaxAngle;      // m_AngleParameter.MaxAngle，原 line 4567

    // PD 族无内部翻转：旧版直接对世界系用 cos(θ-π/2)（Startx 已翻好世界系）
    double rx  = robot.x;
    double ry  = robot.y;
    double rth = robot.theta;
    double tx  = target.x;
    double ty  = target.y;

    // 坐标变换：以机器人为原点、机器人朝向为 y 轴（旋转 rth-π/2）— 原 line 487-490
    double dx1 = tx - rx;
    double dy1 = ty - ry;
    double dx  =  dx1 * std::cos(rth - PI / 2) + dy1 * std::sin(rth - PI / 2);
    double dy  = -dx1 * std::sin(rth - PI / 2) + dy1 * std::cos(rth - PI / 2);

    double distance = std::sqrt(dx * dx + dy * dy);  // 原 line 492：无速度版只算不用（老版死变量）
    (void)distance;                                  // 保留计算以忠实对照，抑制未使用告警
    double theta = std::atan2(dy, dx);               // 原 line 493

    // 偏角 >75°（与 y 轴夹角过大）：退化为 TurnToPointPD 先原地转向 — 原 line 494-498
    if (std::fabs(std::fabs(theta) - PI / 2) > MaxAngle) {
        turnToPointPD(robot, target, 0 /*NOCLOCK*/, out);
        return;
    }

    // 原 line 499：老版注释掉的死代码 —— // if(theta < Pi/7) theta *= 2.0;

    // 四象限 cos 差速（内侧轮按夹角 cos 降速）— 原 line 500-532
    if (std::fabs(dx) < 1.0) {                        // dx≈0：直线前进/后退，原 line 500-512
        if (dy > 0) { out.left =  k1 * V_max; out.right =  k1 * V_max; }
        else        { out.left = -k1 * V_max; out.right = -k1 * V_max; }
    }
    else if (dx > 1.0 && dy >= 0) {                   // 第一象限，原 line 513-517
        out.left  = k1 * V_max;
        out.right = std::cos(PI / 2 - theta) * k1 * V_max;
    }
    else if (dx < 1.0 && dy >= 0) {                   // 第二象限，原 line 518-522
        out.left  = std::cos(theta - PI / 2) * k1 * V_max;
        out.right = k1 * V_max;
    }
    else if (dx < 1.0 && dy < 0) {                    // 第三象限，原 line 523-527
        out.left  = -std::cos(theta + PI / 2) * k1 * V_max;
        out.right = -k1 * V_max;
    }
    else {                                            // 第四象限，原 line 528-532
        out.left  = -k1 * V_max;
        out.right = -std::cos(theta + PI / 2) * k1 * V_max;
    }
}

// 2.3 移向目标点（指定速度）— 逐行照搬老版 Move2Pt(speed) (DecisionMakingx.cpp:537-595)。
// 2026-07-12 忠实移植（此前是简化占位：atan2 求方向角后直接 moveOnAngle，
// 与老版按象限对慢侧轮乘 cos 做差速 + |偏角|<π/7 翻倍微调完全不同）。
//
// 老版把机器人当原点、机器人朝向当 y 轴（旋转 θ-π/2）后，按目标落在的象限
// 对慢侧轮乘 cos(修正角) 做差速；修正角 <π/7 时翻倍以加快对准。k1=1.0 是
// 老版原始增益，原样保留（k1*speed 恒等于 speed，但为保留老版行文而不化简）。
//
// 坐标系：preProcess 已把 robots_ 翻成世界系(Y↑, θ 取负)，而老版这段计算
// 在图像系(Y↓)。与已忠实移植的 toPositionPD/toPositionN 保持一致，函数内先把
// 位姿翻回图像系(ry=180-y, rth=2π-θ, ty=180-target.y) 再套老版公式。
// 老版 line 550 的 distance=sqrt(dx*dx+dy*dy) 是死变量（算而不用，分支只看
// dx/dy 符号），依本项目惯例（参照 toPositionN 对 theta_e2 的处理）未移植。
void moveToPoint(const Pose2D& robot, Vec2 target,
                 double speed, WheelVelocity& out) {
    const double k1 = 1.0;   // 原 line 541

    // PD 族无内部翻转：旧版直接对世界系用 cos(θ-π/2)（Startx 已翻好世界系）
    double rx  = robot.x;
    double ry  = robot.y;
    double rth = robot.theta;
    double tx  = target.x;
    double ty  = target.y;

    // 坐标变换：以机器人为原点、机器人朝向为 y 轴（旋转 rth-π/2）— 原 line 545-548
    double dx1 = tx - rx;
    double dy1 = ty - ry;
    double dx  =  dx1 * std::cos(rth - PI / 2) + dy1 * std::sin(rth - PI / 2);
    double dy  = -dx1 * std::sin(rth - PI / 2) + dy1 * std::cos(rth - PI / 2);

    // 目标方向角 — 原 line 551（老版直接用 atan2 原始值，不做归一化，原样保留）
    double theta = std::atan2(dy, dx);
    double temp_theta;

    if (std::fabs(dx) < 1.0) {                        // 原 line 553-565：几乎正对 y 轴（±1cm 死区）
        if (dy > 0) {                                 // 目标在正前方，直行
            out.left  =  k1 * speed;
            out.right =  k1 * speed;
        } else {                                      // 目标在正后方，倒退
            out.left  = -k1 * speed;
            out.right = -k1 * speed;
        }
    } else if (dx > 1.0 && dy >= 0) {                 // 原 line 566-572：第一象限
        temp_theta = PI / 2 - theta;
        if (temp_theta < PI / 7) temp_theta *= 2;     // 偏角小则翻倍微调
        out.left  = k1 * speed;
        out.right = std::cos(temp_theta) * k1 * speed;
    } else if (dx < -1.0 && dy >= 0) {                // 原 line 573-579：第二象限
        temp_theta = theta - PI / 2;
        if (std::fabs(temp_theta) < PI / 7) temp_theta *= 2;
        out.left  = std::cos(temp_theta) * k1 * speed;
        out.right = k1 * speed;
    } else if (dx < -1.0 && dy < 0) {                 // 原 line 580-586：第三象限
        temp_theta = theta + PI / 2;
        if (std::fabs(temp_theta) < PI / 7) temp_theta *= 2;
        out.left  = -std::cos(temp_theta) * k1 * speed;
        out.right = -k1 * speed;
    } else {                                          // 原 line 587-593：第四象限
        temp_theta = theta + PI / 2;
        if (std::fabs(temp_theta) < PI / 7) temp_theta *= 2;
        out.left  = -k1 * speed;
        out.right = -std::cos(temp_theta) * k1 * speed;
    }
}

// 2.4 基础 PD 位置控制 — 原 ToPositionPD() line 788-935
// 2026-07-12 忠实移植（此前是简化占位：20cm 线性减速 + moveOnAngle，
// 与老版 4 象限 PD/弧线模式/TurnToPointPD 兜底完全不同）。
//
// 老版把机器人当原点、机器人朝向当 y 轴（旋转 θ-π/2）后按目标落在的象限
// 做差速 PD：kp4pospd=12、max_distance=40 减速斜坡、与 y 轴夹角 <27° 用
// 直接 PD、>27° 用固定半径弧线、距离 ≤25cm 且偏角 >75° 时退化为
// TurnToPointPD 后整体降速 2.2 倍。
//
// 坐标系：preProcess 已把 robots_ 翻成世界系(Y↑, θ 取负)，而老版这段计算
// 在图像系(Y↓)。与已忠实移植的 toPositionN 保持一致，函数内先把位姿翻回
// 图像系(ry=180-y, rth=2π-θ, ty=180-target.y) 再套老版公式。
// same_speed→cruiseSpeed, end_speed→endSpeed。老版 static theta_e2 只写不读
// （注释标注"留作角度微分，未使用"），是死变量，未移植。
void toPositionPD(const Pose2D& robot, Vec2 target,
                  double cruiseSpeed, double endSpeed,
                  WheelVelocity& out) {
    double same_speed = cruiseSpeed;
    double end_speed  = endSpeed;
    if (same_speed > 120.0) same_speed = 120.0;   // 原 line 791-792

    // 参数集中（原则3）：共享 PD 参数从具名结构取，不内联魔数
    const double max_distance = moveParams().max_distance;   // m_MoveParameter.max_distance=40
    const double kp4pospd     = moveParams().kp4pospd;        // m_MoveParameter.kp4pospd=12
    const double MaxAngle     = angleParams().MaxAngle;       // m_AngleParameter.MaxAngle=75°

    // PD 族无内部翻转：旧版直接对世界系用 cos(θ-π/2)（Startx 已翻好世界系）
    double rx  = robot.x;
    double ry  = robot.y;
    double rth = robot.theta;
    double tx  = target.x;
    double ty  = target.y;

    // 坐标变换：以机器人为原点、机器人朝向为 y 轴（旋转 rth-π/2）— 原 line 802-807
    double dx1 = tx - rx;
    double dy1 = ty - ry;
    double dx  =  dx1 * std::cos(rth - PI / 2) + dy1 * std::sin(rth - PI / 2);
    double dy  = -dx1 * std::sin(rth - PI / 2) + dy1 * std::cos(rth - PI / 2);
    double theta    = std::atan2(dy, dx);
    double distance = std::sqrt(dx * dx + dy * dy);

    // 速度调节（远快近慢，保底 end_speed）— 原 line 815-824
    if (end_speed > same_speed) end_speed = same_speed;
    double speed;
    if (distance > max_distance) speed = same_speed;
    else                         speed = distance / max_distance * same_speed;
    if (speed < end_speed) speed = end_speed;

    int clock_sign, move_sign;
    double theta_e1;

    // 四象限直接 PD（与 y 轴夹角小时用）— 原 line 828-857 / 908-933 复用
    auto quadrantPD = [&]() {
        theta = normalizeAngle2PI(theta);
        if (theta <= PI / 2)          { move_sign =  1; clock_sign =  1; theta_e1 = PI / 2 - theta; }
        else if (theta <= PI)         { move_sign =  1; clock_sign = -1; theta_e1 = theta - PI / 2; }
        else if (theta <= 3 * PI / 2) { move_sign = -1; clock_sign =  1; theta_e1 = 3 * PI / 2 - theta; }
        else                          { move_sign = -1; clock_sign = -1; theta_e1 = theta - 3 * PI / 2; }
        out.left  = speed * move_sign + clock_sign * (kp4pospd * theta_e1);
        out.right = speed * move_sign - clock_sign * (kp4pospd * theta_e1);
    };

    if (distance > 25.0) {
        if (std::fabs(std::fabs(theta) - PI / 2) < 0.15 * PI) {   // <27°：直接 PD
            quadrantPD();
        } else {                                                  // >27°：固定半径弧线 — 原 line 859-905
            double sp = 45.0;
            double angle_e = std::fabs(std::fabs(theta) - PI / 2);
            double r = 30.0 / angle_e;
            double d = 7.5;
            double th = normalizeAngle2PI(theta - PI / 2);
            if (th < PI / 2)            { out.left =  sp * (r - d / 2) / r; out.right =  sp * (r + d / 2) / r; }
            else if (th < PI)           { out.left = -sp * (r - d / 2) / r; out.right = -sp * (r + d / 2) / r; }
            else if (th < PI * 1.5)     { out.left = -sp * (r + d / 2) / r; out.right = -sp * (r - d / 2) / r; }
            else                        { out.left =  sp * (r + d / 2) / r; out.right =  sp * (r - d / 2) / r; }
        }
    } else {   // distance <= 25 — 原 line 908-933
        if (std::fabs(std::fabs(theta) - PI / 2) > MaxAngle) {    // 偏角 >75°：先转向再降速
            turnToPointPD(robot, target, 0 /*NOCLOCK*/, out);
            out.left  /= 2.2;
            out.right /= 2.2;
            return;
        }
        quadrantPD();
    }
}

// 2.5 Champion 版 PD — 逐行照搬老版 ToPositionPDchampion() (DecisionMakingx.cpp:596-786)
// 2026-07-12 忠实移植（此前是简化占位：40cm 线性减速 + moveOnAngle，与老版
// 分级速度 + distancelimit + 动态 Kp + 弧线/TurnToPointPD 兜底完全不同）。
//
// 与基础版 toPositionPD 的差异：
//   1. 速度分级 samespeed：distance≥170→100；≥130→0.16d+69.2；否则 0.576d+15.12，
//      再取与 RobotV 的较大者（老版 620-639）。老版此处不像 toPositionPD 那样限到 120。
//   2. distancelimit 随 RobotV 变（老版 640-650），distance≤distancelimit 时减速。
//   3. Kp 动态：Kp=(45/π)·theta_e1+5.5（老版 699/776），不再是固定 kp4pospd=12。
//   4. 27° 弧线模式 sp=45、r=30/angle_e、d=7.5（老版 710-738），与基础版一致。
//
// 坐标系：preProcess 已把 robots_ 翻成世界系(Y↑, θ 取负)，老版这段在图像系(Y↓)。
// 与 toPositionPD / toPositionN 同一约定：函数内先翻回图像系
// (ry=180-y, rth=2π-θ, ty=180-target.y) 再套老版公式。
// RobotV→robotSpeed，end_speed→endSpeed。老版返回 int(恒 0)，这里改 void；
// 老版 kd4pospd*(theta_e1-theta_e1) 恒为 0，与 toPositionPD 一样省略；
// 老版死行 theta_e1=theta_e1;(707/783) 及注释掉的 end_speed 钳位亦省略。
void toPositionPDChampion(const Pose2D& robot, Vec2 target,
                          double robotSpeed, double endSpeed,
                          WheelVelocity& out) {
    const double RobotV    = robotSpeed;              // 巡航速度
    const double end_speed = endSpeed;                // 末端速度
    const double MaxAngle  = angleParams().MaxAngle;       // m_AngleParameter.MaxAngle

    // PD 族无内部翻转：旧版直接对世界系用 cos(θ-π/2)（Startx 已翻好世界系）
    double rx  = robot.x;
    double ry  = robot.y;
    double rth = robot.theta;
    double tx  = target.x;
    double ty  = target.y;

    // 坐标变换：以机器人为原点、朝向为 y 轴（旋转 rth-π/2）— 原 line 611-615
    double dx1 = tx - rx;
    double dy1 = ty - ry;
    double dx  =  dx1 * std::cos(rth - PI / 2) + dy1 * std::sin(rth - PI / 2);
    double dy  = -dx1 * std::sin(rth - PI / 2) + dy1 * std::cos(rth - PI / 2);
    double theta    = std::atan2(dy, dx);             // 目标方向角 — 原 615
    double distance = std::sqrt(dx * dx + dy * dy);   // 原 619

    // ---- 速度分级 —— 原 line 620-631 ----
    double samespeed;
    if (distance >= 170.0)      samespeed = 100.0;
    else if (distance >= 130.0) samespeed = 0.16 * distance + 69.2;
    else                        samespeed = 0.576 * distance + 15.12;

    // 取巡航与分级速度较大者 —— 原 line 632-639
    double same_speed = (RobotV <= samespeed) ? samespeed : RobotV;

    // distancelimit —— 原 line 640-650
    double distancelimit;
    if (RobotV <= 60.0) {
        distancelimit = 0.332675 * RobotV - 1.13025;
        if (RobotV < 10.0) distancelimit = 2.0;
    } else {
        distancelimit = RobotV - 45.0;
    }

    // 远/近速度选择 —— 原 line 656-660
    // [偏离旧版·修正明显bug] 老版写 RobotV*(4/5)*distance/distancelimit，(4/5) 是
    // int/int=0，导致 distance<=distancelimit(接近目标)时 speed 恒为 0 → 只原地转、
    // 不往前挪。作者本意应为 0.8（近距离按比例减速接近，distance→distancelimit 时
    // ≈0.8*RobotV）。已改为 0.8。⚠ 此改动会改变近距离接近行为，务必上真车验证；
    // 如需回退忠实行为改回 (4/5)。分母 distancelimit 在此分支恒 ≥2，无除零。
    double speed;
    if (distance > distancelimit)
        speed = same_speed;
    else
        speed = RobotV * 0.8 * distance / distancelimit;   // 原 (4/5)==0

    // 补速 —— 原 line 663-664（老版比较用 RobotV 而非 speed）
    if (RobotV < end_speed) speed = end_speed;

    int clock_sign, move_sign;
    double theta_e1;
    double Kp;

    // 四象限动态 Kp 差速 PD —— 原 line 674-707 / 751-783 复用（cn_AngleTrim2PI 归一）
    auto quadrantPD = [&]() {
        theta = normalizeAngle2PI(theta);
        if (theta <= PI / 2)          { move_sign =  1; clock_sign =  1; theta_e1 = PI / 2 - theta; }
        else if (theta <= PI)         { move_sign =  1; clock_sign = -1; theta_e1 = theta - PI / 2; }
        else if (theta <= 3 * PI / 2) { move_sign = -1; clock_sign =  1; theta_e1 = 3 * PI / 2 - theta; }
        else                          { move_sign = -1; clock_sign = -1; theta_e1 = theta - 3 * PI / 2; }
        Kp = (45.0 / PI) * theta_e1 + 5.5;            // 原 699 / 776
        // 老版 kd4pospd*(theta_e1-theta_e1) 恒为 0，省略（与 toPositionPD 同）
        out.left  = speed * move_sign + clock_sign * (Kp * theta_e1);
        out.right = speed * move_sign - clock_sign * (Kp * theta_e1);
    };

    if (distance > 25.0) {                                        // 原 line 669
        if (std::fabs(std::fabs(theta) - PI / 2) < 0.15 * PI) {   // <27°：直接 PD — 原 672
            quadrantPD();
        } else {                                                  // >27°：固定半径弧线 — 原 710-738
            double sp = 45.0;
            double angle_e = std::fabs(std::fabs(theta) - PI / 2);
            double r = 30.0 / angle_e;                            // angle_e≥0.15π>0，无除零
            double d = 7.5;
            double th = normalizeAngle2PI(theta - PI / 2);        // cn_AngleTrim2PI — 原 716
            if (th < PI / 2)        { out.left =  sp * (r - d / 2) / r; out.right =  sp * (r + d / 2) / r; }
            else if (th < PI)       { out.left = -sp * (r - d / 2) / r; out.right = -sp * (r + d / 2) / r; }
            else if (th < PI * 1.5) { out.left = -sp * (r + d / 2) / r; out.right = -sp * (r - d / 2) / r; }
            else                    { out.left =  sp * (r + d / 2) / r; out.right =  sp * (r - d / 2) / r; }
        }
    } else {                                                      // distance <= 25 — 原 741-784
        if (std::fabs(std::fabs(theta) - PI / 2) > MaxAngle) {    // 偏角 >75°：先转向再降速 — 原 743-750
            turnToPointPD(robot, target, 0 /*NOCLOCK*/, out);
            out.left  /= 2.2;
            out.right /= 2.2;
            return;
        }
        quadrantPD();                                             // 原 751-783
    }
}

// 2.6 Champion New 版 — 逐行照搬老版 ToPositionPDchampionnew() (DecisionMakingx.cpp:34214-34396)。
// 与基础 toPositionPD 的区别：
//   1. 速度分段用 170/130 阈值 + samespeed 分段公式（原 34235-34246）；
//   2. 象限 PD 的增益可变 Kp=min(12,(45/π)θ_e+5.5)（原 34293-34294），非固定 kp4pospd；
//   3. 防打滑：Kp*θ_e 超过 vx/speed 时钳到 vx/speed（vx=385，原成员变量 line 4517）。
// 坐标系：preProcess 已把 robots_ 翻成世界系，这里与 toPositionN/toPositionPD 一致，
// 先翻回图像系 (ry=180-y, rth=2π-θ, ty=180-target.y) 再套老版公式。
// 老版返回 int(恒 0) 且 static theta_e2 只写不读（留作角度微分，未使用），均未移植。
void toPositionPDChampionNew(const Pose2D& robot, Vec2 target,
                             double endSpeed, WheelVelocity& out) {
    double end_speed      = endSpeed;
    const double vx       = 385.0;                   // 原成员变量 vx (line 4517)，防打滑限速
    const double MaxAngle = angleParams().MaxAngle;       // m_AngleParameter.MaxAngle

    // PD 族无内部翻转：旧版直接对世界系用 cos(θ-π/2)（Startx 已翻好世界系）
    double rx  = robot.x;
    double ry  = robot.y;
    double rth = robot.theta;
    double tx  = target.x;
    double ty  = target.y;

    // 坐标变换：以机器人为原点、机器人朝向为 y 轴（旋转 rth-π/2）— 原 34226-34230
    double dx1 = tx - rx;
    double dy1 = ty - ry;
    double dx  =  dx1 * std::cos(rth - PI / 2) + dy1 * std::sin(rth - PI / 2);
    double dy  = -dx1 * std::sin(rth - PI / 2) + dy1 * std::cos(rth - PI / 2);
    double theta    = std::atan2(dy, dx);            // 目标方位角 — 原 34230
    double distance = std::sqrt(dx * dx + dy * dy);  // 原 34234

    // 速度分段（170/130 阈值）— 原 34235-34246
    double samespeed;
    if (distance >= 170.0)      samespeed = 100.0;
    else if (distance >= 130.0) samespeed = 0.16 * distance + 69.2;
    else                        samespeed = 0.576 * distance + 15.12;

    // 近距离线性缩放（阈值 15）— 原 34252-34256
    double speed;
    if (distance > 15.0) speed = samespeed;
    else                 speed = samespeed * distance / 15.0;

    // 保底 end_speed（注意：老版此处不把 end_speed 钳到 samespeed）— 原 34259-34262
    if (speed < end_speed) speed = end_speed;

    int clock_sign, move_sign;
    double theta_e1;

    // 四象限可变增益 PD + 防打滑（distance>25 小角 与 distance<=25 复用）
    //   — 原 34266-34310 / 34353-34393
    auto quadrantPD = [&]() {
        theta = normalizeAngle2PI(theta);
        if (theta <= PI / 2)          { move_sign =  1; clock_sign =  1; theta_e1 = PI / 2 - theta; }
        else if (theta <= PI)         { move_sign =  1; clock_sign = -1; theta_e1 = theta - PI / 2; }
        else if (theta <= 3 * PI / 2) { move_sign = -1; clock_sign =  1; theta_e1 = 3 * PI / 2 - theta; }
        else                          { move_sign = -1; clock_sign = -1; theta_e1 = theta - 3 * PI / 2; }
        double Kp = (45.0 / PI) * theta_e1 + 5.5;    // 原 34293
        Kp = std::min(12.0, Kp);                     // 原 34294（min(12,Kp)）
        // 防打滑：Kp*θ_e 超过 vx/speed 则钳到 vx/speed（speed 加 max 防零）— 原 34299-34308
        double vxOverSpeed = vx / std::max(speed, 1e-6);
        double gain = (Kp * theta_e1 > vxOverSpeed) ? vxOverSpeed : (Kp * theta_e1);
        out.left  = speed * move_sign + clock_sign * gain;
        out.right = speed * move_sign - clock_sign * gain;
    };

    if (distance > 25.0) {   // 原 34264
        if (std::fabs(std::fabs(theta) - PI / 2) < 0.15 * PI) {   // <27°：可变增益 PD — 原 34266
            quadrantPD();
        } else {                                                  // >27°：固定半径弧线 — 原 34313-34339
            double sp = 45.0;
            double angle_e = std::fabs(std::fabs(theta) - PI / 2);
            double r = 30.0 / angle_e;
            double d = 7.5;
            double th = normalizeAngle2PI(theta - PI / 2);
            if (th < PI / 2)        { out.left =  sp * (r - d / 2) / r; out.right =  sp * (r + d / 2) / r; }
            else if (th < PI)       { out.left = -sp * (r - d / 2) / r; out.right = -sp * (r + d / 2) / r; }
            else if (th < PI * 1.5) { out.left = -sp * (r + d / 2) / r; out.right = -sp * (r - d / 2) / r; }
            else                    { out.left =  sp * (r + d / 2) / r; out.right =  sp * (r - d / 2) / r; }
        }
    } else {   // distance <= 25 — 原 34343-34394
        if (std::fabs(std::fabs(theta) - PI / 2) > MaxAngle) {    // 偏角 >75°：先转向再降速 — 原 34345-34352
            turnToPointPD(robot, target, 0 /*NOCLOCK*/, out);
            out.left  /= 2.2;
            out.right /= 2.2;
            return;
        }
        quadrantPD();
    }
}

// 2.7 速度限制版 PD — 原 ToPositionPDlimit() line 937-1101
// 2026-07-12 忠实移植（此前是简化占位：min(cruiseSpeed,maxSpeed) 后直接转调
// toPositionPD，丢失了老版的 vx/speed 防打滑限幅，且用错了 same_speed 上限）。
//
// 与 toPositionPD 结构完全一致（4 象限直接 PD + 固定半径弧线 + 近距
// TurnToPointPD 兜底），唯一区别：在两处「四象限直接 PD」里对差速转向分量
// kp4pospd*theta_e1 施加防打滑上限 vx/speed（vx=385，见老版 line 4517，注释
// 说明用于 ToPositionPDlimit 等函数的防打滑）。弧线分支(>27°)与近距
// TurnToPointPD 兜底(/2.2)与 toPositionPD 逐行相同。
//
// 坐标系：同 toPositionPD——preProcess 已把位姿翻成世界系(Y↑,θ 取负)，本段
// 计算在图像系(Y↓)，故函数内先翻回图像系(ry=180-y, rth=2π-θ, ty=180-target.y)
// 再套老版公式。same_speed→cruiseSpeed, end_speed→endSpeed。
// 老版结尾的 static theta_e2 只写不读（死变量），与 toPositionPD 一致，未移植。
void toPositionPDLimit(const Pose2D& robot, Vec2 target,
                       double cruiseSpeed, double endSpeed,
                       WheelVelocity& out) {
    double same_speed = cruiseSpeed;
    double end_speed  = endSpeed;
    if (same_speed > 120.0) same_speed = 120.0;   // 原 line 940-941

    const double max_distance = moveParams().max_distance;   // m_MoveParameter.max_distance（老版 line 4556）
    const double kp4pospd     = moveParams().kp4pospd;   // m_MoveParameter.kp4pospd（老版 line 4557）
    const double MaxAngle     = angleParams().MaxAngle;  // m_AngleParameter.MaxAngle（老版 line 4567）
    const double vx           = 385.0;  // 防打滑限速常量（老版 line 4517: vx=385）

    // PD 族无内部翻转：旧版直接对世界系用 cos(θ-π/2)（Startx 已翻好世界系）
    double rx  = robot.x;
    double ry  = robot.y;
    double rth = robot.theta;
    double tx  = target.x;
    double ty  = target.y;

    // 坐标变换：以机器人为原点、机器人朝向为 y 轴（旋转 rth-π/2）— 原 line 949-953
    double dx1 = tx - rx;
    double dy1 = ty - ry;
    double dx  =  dx1 * std::cos(rth - PI / 2) + dy1 * std::sin(rth - PI / 2);
    double dy  = -dx1 * std::sin(rth - PI / 2) + dy1 * std::cos(rth - PI / 2);
    double theta    = std::atan2(dy, dx);            // 目标方向角 — 原 line 954
    double distance = std::sqrt(dx * dx + dy * dy);  // 原 line 957

    // 速度调节（远快近慢，保底 end_speed）— 原 line 960-969
    if (end_speed > same_speed) end_speed = same_speed;
    double speed;
    if (distance > max_distance) speed = same_speed;
    else                         speed = distance / max_distance * same_speed;
    if (speed < end_speed) speed = end_speed;

    // 防打滑上限 vx/speed（原 line 1005 / 1086）。
    // 偏离：speed 可能为 0（distance→0 且 end_speed=0）导致除零 → 分母加
    // std::max(speed,1e-9) 保护，避免 inf/NaN；老版无此保护（本项目既定做法）。
    double vxLimit = vx / std::max(speed, 1e-9);

    int clock_sign, move_sign;
    double theta_e1;

    // 四象限直接 PD + vx/speed 防打滑限幅 — 原 line 975-1016 / 1058-1097
    auto quadrantPDlimit = [&]() {
        theta = normalizeAngle2PI(theta);   // cn_AngleTrim2PI
        if (theta <= PI / 2)          { move_sign =  1; clock_sign =  1; theta_e1 = PI / 2 - theta; }        // 第一象限
        else if (theta <= PI)         { move_sign =  1; clock_sign = -1; theta_e1 = theta - PI / 2; }        // 第二象限
        else if (theta <= 3 * PI / 2) { move_sign = -1; clock_sign =  1; theta_e1 = 3 * PI / 2 - theta; }    // 第三象限
        else                          { move_sign = -1; clock_sign = -1; theta_e1 = theta - 3 * PI / 2; }    // 第四象限
        // 转向分量封顶 vx/speed（原 line 1005-1014 / 1086-1095）
        double turnTerm = (kp4pospd * theta_e1 > vxLimit) ? vxLimit : (kp4pospd * theta_e1);
        out.left  = speed * move_sign + clock_sign * turnTerm;
        out.right = speed * move_sign - clock_sign * turnTerm;
    };

    if (distance > 25.0) {   // 原 line 971
        if (std::fabs(std::fabs(theta) - PI / 2) < 0.15 * PI) {   // <27°：直接 PD（限幅）— 原 line 973
            quadrantPDlimit();
        } else {                                                  // >27°：固定半径弧线 — 原 line 1019-1047
            double sp = 45.0;
            double angle_e = std::fabs(std::fabs(theta) - PI / 2);  // 恒 >=0.15π，无除零
            double r = 30.0 / angle_e;
            double d = 7.5;
            double th = normalizeAngle2PI(theta - PI / 2);
            if (th < PI / 2)            { out.left =  sp * (r - d / 2) / r; out.right =  sp * (r + d / 2) / r; }
            else if (th < PI)           { out.left = -sp * (r - d / 2) / r; out.right = -sp * (r + d / 2) / r; }
            else if (th < PI * 1.5)     { out.left = -sp * (r + d / 2) / r; out.right = -sp * (r - d / 2) / r; }
            else                        { out.left =  sp * (r + d / 2) / r; out.right =  sp * (r - d / 2) / r; }
        }
    } else {   // distance <= 25 — 原 line 1049-1099
        if (std::fabs(std::fabs(theta) - PI / 2) > MaxAngle) {    // 偏角 >75°：先转向再整体降速 — 原 line 1051-1057
            turnToPointPD(robot, target, 0 /*NOCLOCK*/, out);
            out.left  /= 2.2;
            out.right /= 2.2;
            return;
        }
        quadrantPDlimit();   // 原 line 1058-1097
    }
}

// 2.8 Goal 版 — 守门员专用位置控制，逐行照搬老版 ToPositionPDGoal() (DecisionMakingx.cpp:1543-1617)。
// 2026-07-12 忠实移植（此前是简化占位：dist<15cm 线性减速 + moveOnAngle，
// 与老版 max_distanceG=25 减速斜坡 / 4 象限 PD / same_speed*(1-θ/(π/2)) 衰减 /
// 近目标 kp*0.3 / 大偏角 TurnToPointPD 兜底完全不同）。
//
// 老版流程：把机器人当原点、机器人朝向当 y 轴（旋转 θ-π/2）后按目标落在的象限
// 做差速 PD。守门员专用常量：max_distanceG=25 减速斜坡、kp4pospdG=18.5、
// 与 y 轴夹角 >75°(MaxAngle) 时退化为 TurnToPointPD 后整体降速 3 倍、
// same_speed 随偏角线性衰减 (1-θe1/(π/2))、距离<20cm 且偏角<30° 时 kp 降到 0.3 倍。
//
// 坐标系：preProcess 已把 robots_ 翻成世界系(Y↑, θ 取负)，而老版这段计算
// 在图像系(Y↓)。与已忠实移植的 toPositionPD/toPositionN 保持一致，函数内先把
// 位姿翻回图像系(ry=180-y, rth=2π-θ, ty=180-target.y) 再套老版公式。
// startspeed→startSpeed, endspeed→endSpeed。
// 老版 kd4pospdG(=0) 与 static theta_e2 只写不读，是死变量，未移植
//（与 toPositionPD 丢弃死变量 theta_e2 的做法一致）。
void toPositionPDGoal(const Pose2D& robot, Vec2 target,
                      double startSpeed, double endSpeed,
                      WheelVelocity& out) {
    const double max_distanceG = moveParams().max_distanceG;              // m_MoveParameter.max_distanceG（原 4559）
    const double kp4pospdG     = moveParams().kp4pospdG;              // m_MoveParameter.kp4pospdG（原 4560）
    const double MaxAngle      = angleParams().MaxAngle; // m_AngleParameter.MaxAngle

    // PD 族无内部翻转：旧版直接对世界系用 cos(θ-π/2)（Startx 已翻好世界系）
    double rx  = robot.x;
    double ry  = robot.y;
    double rth = robot.theta;
    double tx  = target.x;
    double ty  = target.y;

    // 坐标变换：以机器人为原点、机器人朝向为 y 轴（旋转 rth-π/2）— 原 line 1552-1557
    double dx1 = tx - rx;
    double dy1 = ty - ry;
    double dx  =  dx1 * std::cos(rth - PI / 2) + dy1 * std::sin(rth - PI / 2);
    double dy  = -dx1 * std::sin(rth - PI / 2) + dy1 * std::cos(rth - PI / 2);
    double distance = std::sqrt(dx * dx + dy * dy);
    double theta    = std::atan2(dy, dx);

    // 速度调节（远快近慢，保底 endSpeed）— 原 line 1560-1565
    double same_speed;
    if (distance > max_distanceG) same_speed = startSpeed;
    else                          same_speed = distance / max_distanceG * startSpeed;
    if (same_speed < endSpeed) same_speed = endSpeed;

    // 偏角 >75°：退化为 TurnToPointPD 后整体降速 3 倍 — 原 line 1567-1573
    // 注意 turnToPointPD 用世界系 robot/target（与 toPositionPD 同）。
    if (std::fabs(std::fabs(theta) - PI / 2) > MaxAngle) {
        turnToPointPD(robot, target, 0 /*NOCLOCK*/, out);
        out.left  /= 3.0;
        out.right /= 3.0;
        return;
    }

    // 四象限分类 — 原 line 1575-1599
    theta = normalizeAngle2PI(theta);
    int move_sign, clock_sign;
    double theta_e1;
    if (theta <= PI / 2)          { move_sign =  1; clock_sign =  1; theta_e1 = PI / 2 - theta; }        // 第一象限
    else if (theta <= PI)         { move_sign =  1; clock_sign = -1; theta_e1 = theta - PI / 2; }        // 第二象限
    else if (theta <= 3 * PI / 2) { move_sign = -1; clock_sign =  1; theta_e1 = 3 * PI / 2 - theta; }   // 第三象限
    else                          { move_sign = -1; clock_sign = -1; theta_e1 = theta - 3 * PI / 2; }   // 第四象限

    // same_speed 随偏角线性衰减 — 原 line 1602
    same_speed = same_speed * (1 - theta_e1 / (PI / 2));

    // 近目标且偏角小：kp 降到 0.3 倍（kd 同样降但 kd=0 未使用）— 原 line 1603-1610
    double kp = kp4pospdG;
    if (distance < 20.0 && std::fabs(theta_e1) < PI / 6) {
        kp *= 0.3;
    }

    // 差速轮速 — 原 line 1611-1612
    out.left  = same_speed * move_sign + clock_sign * (kp * theta_e1);
    out.right = same_speed * move_sign - clock_sign * (kp * theta_e1);
}


// 2.10 New 版接近 — 原 ToPositionNew() line 1114-1285
// 2026-07-12 逐行忠实移植（此前是简化占位：只用 toPositionPD 绕球后方 15cm，
// 与老版的 TNpara 曲线接近 + 球速×24 混合 + 四象限差速 + vemax=120 限幅 +
// 结尾 EndProcess 完全不同）。
//
// 控制律：先算机器人→球方向 Anglerb2ball 与球→目标方向 Angleball2dpt，用
// 二者夹角(±sign)经 TNpara 生成一个"提前偏转"的期望航向 disiredAngle
// （距球越近、偏角越大，偏转越强，最大偏 π/2；距球>50cm 不偏），再按航向
// 误差 Angle_e 分四象限做差速：speed_e=kp4new*误差 转向，samespeed 随误差在
// [0,la] 内线性衰减；la=π*0.5，贴墙(距墙<7cm)收窄到 π*0.27。vemax=120 限幅。
// 结尾无条件调用 endProcess() 叠加末端精细对齐。
//
// 坐标系：preProcess 已把 robots_ 翻成世界系(Y↑, θ 取负)，老版这段计算在
// 图像系(Y↓)。与 toPositionN/toPositionPD 同一约定，函数内先把位姿/球/目标点
// 翻回图像系(ry=180-y, rth=2π-θ, by=180-ball.y, dpy=180-directionPt.y)再套
// 老版公式；robot 为 const& 故用局部翻转量，原始世界系值原样传给 endProcess
// （老版结尾 line 1276-1282 把坐标翻回世界系后才调 EndProcess，等价）。
void toPositionNew(const Pose2D& robot, Vec2 ball,
                   Vec2 directionPt, double sameSpeed,
                   int ifEndProcess, WheelVelocity& out) {
    double samespeed = sameSpeed;
    if (samespeed >= 75.0) samespeed = 75.0;          // 原 line 1118-1121
    const double vemax  = 120.0;                       // 原 line 1123-1124
    const double kp4new = 15.0;                        // 原 line 1130
    // 原 line 1131 delta=6.5 / line 1133 angletemp 仅出现在被注释掉的
    // line 1134-1135，是死代码，未移植。

    // 世界系 → 图像系（原 line 1138-1142）
    double rx  = robot.x;
    double ry  = 180.0 - robot.y;
    double rth = normalizeAngle2PI(2.0 * PI - robot.theta);
    double bx  = ball.x;
    double by  = 180.0 - ball.y;
    double dpx = directionPt.x;
    double dpy = 180.0 - directionPt.y;

    // 机器人→球 的距离与角度（原 line 1145-1149）
    double Dx = bx - rx;
    double Dy = by - ry;
    double dist = std::sqrt(Dx * Dx + Dy * Dy);
    double Anglerb2ball = normalizeAngle2PI(std::atan2(Dy, Dx));

    // 球→directionPt 的角度（原 line 1152-1156）
    Dx = dpx - bx;
    Dy = dpy - by;
    double Angleball2dpt = normalizeAngle2PI(std::atan2(Dy, Dx));

    // 两条方向线的夹角，归一到 (-π, π]，取符号（原 line 1159-1168）
    double angle = normalizeAngle2PI(Angleball2dpt - Anglerb2ball);
    if (angle > PI) angle -= 2.0 * PI;
    double sign = (angle > 0.0) ? 1.0 : -1.0;

    // 内联 TNpara（原 CDecisionMakingx::TNpara line 23192-23260）：距球越近、
    // 与目标出球方向夹角越大，返回的提前偏转量越大；夹角<0.06π 或距球>50cm
    // 返回 0。老版里 thetat2b/thetab2r/deltheta 算了但没进返回值，是死代码，
    // 已剔除。入参 dist 即 distRobot2Pt(robot,ball)，与上面的 dist 同值（y 翻转
    // 是等距变换）。分母 40 / (0.54π) 恒非零，无 NaN 风险。
    auto TNpara = [](double dist_r2b, double angleAbs) -> double {
        const double anglelimit1 = PI * 0.6;           // 原 line 23228
        const double anglelimit2 = PI * 0.06;          // 原 line 23232
        const double distlimit1  = 50.0;               // 原 line 23235
        const double distlimit2  = 10.0;               // 原 line 23236
        double ktheta = (distlimit1 - dist_r2b) / (distlimit1 - distlimit2);
        if (ktheta > 1.0) ktheta = 1.0;                // 原 line 23245-23248
        if (ktheta < 0.0) ktheta = 0.0;
        double tempp = 0.0;
        if (dist_r2b <= distlimit1) {                  // 原 line 23250-23258
            tempp = (angleAbs - anglelimit2) / (anglelimit1 - anglelimit2) * PI / 2.0;
            if (tempp > PI / 2.0) tempp = PI / 2.0;
            if (tempp < 0.0)      tempp = 0.0;
            tempp = ktheta * tempp;
        }
        return tempp;
    };

    // 期望航向 = 机器人→球方向 减去(带号)提前偏转（原 line 1172-1174）
    double disiredAngle = Anglerb2ball
        - sign * TNpara(dist, std::fabs(angle));
    disiredAngle = normalizeAngle2PI(disiredAngle);

    // 航向误差（原 line 1176-1179）
    double Angle_e = normalizeAngle2PI(disiredAngle - rth);

    // 衰减角窗 la：靠墙时收窄（原 line 1182-1185）
    double la = PI * 0.5;
    if (rx < 7.0 || rx > wallright - 7.0 || ry < 7.0 || ry > walltop - 7.0)
        la = PI * 0.27;

    double ka = samespeed;                             // 原 line 1187

    // 迎球运动补偿（原 line 1189-1201）：把球速矢量(×24)与期望速度矢量相加，
    // 用合矢量的模更新 ka（合角 disiredAngle 老版此后并未被引用，Angle_e 早已
    // 用旧 disiredAngle 算好——故该块唯一"活"效果是改 ka）。
    // 忠实性缺口：老版取自类成员 ballCharacter.velocity/angle；本函数签名固定
    // (调用点已在用)且无 BallForecast 形参、全项目该调用链也无球速源，故此处以
    // 局部 0 值代入 —— 与 endProcess/newEndProcess 缺省 BallForecast{} 一致，
    // 等价于球静止：ballVelocity<=0.5，该块恒不执行，ka 保持 = samespeed。
    // 一旦有球速源，把下面两个局部量接上即可恢复老版行为。详见 deviations。
    double ballVelocity = 0.0;   // ← ballCharacter.velocity（暂无源）
    double ballAngle    = 0.0;   // ← ballCharacter.angle（暂无源）
    if (ballVelocity > 0.5) {
        double d_BallVelAngle = normalizeAngle2PI(ballAngle);
        double k1 = ballVelocity * 24.0 * std::cos(d_BallVelAngle) + ka * std::cos(disiredAngle);
        double k2 = ballVelocity * 24.0 * std::sin(d_BallVelAngle) + ka * std::sin(disiredAngle);
        disiredAngle = normalizeAngle2PI(std::atan2(k2, k1));
        // sqrt 前 max(0,·) 防负护栏（本项目既定做法）：k1²+k2² 数学上恒>=0，
        // 仅防浮点异常，不改变正常数值。
        ka = std::sqrt(std::max(0.0, k1 * k1 + k2 * k2));
        if (ka > 90.0) ka = 90.0;
    }

    // 四象限差速（原 line 1204-1253）：speed_e 无 Limit 钳制，照搬直乘。
    // la 恒为 π*0.5 或 π*0.27，作分母非零，无 NaN 风险。
    double speed_e = 0.0, L = 0.0, R = 0.0;
    if (Angle_e <= PI / 2.0) {                          // 原 line 1205-1216
        speed_e = kp4new * Angle_e;
        if (std::fabs(Angle_e) > la) samespeed = 0.0;
        else samespeed = ka * (la - std::fabs(Angle_e)) / la;
        L = samespeed + speed_e / 2.0;
        R = samespeed - speed_e / 2.0;
    } else if (Angle_e <= PI) {                         // 原 line 1217-1229
        speed_e = kp4new * (PI - Angle_e);
        if (std::fabs(PI - Angle_e) > la) samespeed = 0.0;
        else samespeed = ka * (la - std::fabs(PI - Angle_e)) / la;
        L = samespeed + speed_e / 2.0;
        R = samespeed - speed_e / 2.0;
        L = -L;                                        // 原 line 1227-1228
        R = -R;
    } else if (Angle_e < 3.0 * PI / 2.0) {              // 原 line 1230-1242
        speed_e = kp4new * (Angle_e - PI);
        if (std::fabs(Angle_e - PI) > la) samespeed = 0.0;
        else samespeed = ka * (la - std::fabs(Angle_e - PI)) / la;
        L = samespeed - speed_e / 2.0;
        R = samespeed + speed_e / 2.0;
        L = -L;                                        // 原 line 1240-1241
        R = -R;
    } else {                                            // 原 line 1243-1253
        speed_e = kp4new * (2.0 * PI - Angle_e);
        if (std::fabs(2.0 * PI - Angle_e) > la) samespeed = 0.0;
        else samespeed = ka * (la - std::fabs(2.0 * PI - Angle_e)) / la;
        L = samespeed - speed_e / 2.0;
        R = samespeed + speed_e / 2.0;
    }

    // vemax 限幅，超限保持差速 |speed_e|（原 line 1255-1274，顺序 if 非 else-if）
    if (L >  vemax) { L =  vemax; R = L - std::fabs(speed_e); }
    if (L < -vemax) { L = -vemax; R = L + std::fabs(speed_e); }
    if (R < -vemax) { R = -vemax; L = R + std::fabs(speed_e); }
    if (R >  vemax) { R =  vemax; L = R - std::fabs(speed_e); }

    out.left  = L;
    out.right = R;

    // 结尾末端处理（原 line 1276-1283）：老版把坐标翻回世界系后调
    // EndProcess(IfEndprocess, robot, directionpt, ball, pSpeed)。这里 robot 是
    // const& 未被改动，ball/directionPt 也是世界系原值，直接原样传入已忠实移植的
    // endProcess()（shoot_target←directionPt, ballPt←ball, i←ifEndProcess）。
    endProcess(robot, directionPt, ball, out, ifEndProcess);
}

// 2.11 N 版 — 逐行照搬老版 ToPositionN() (DecisionMakingx.cpp:1288-1410)。
// 边走边转的弧线控制：按角度误差 Angle_e 分四象限，speed_e=kp4new*误差 做差速，
// samespeed 随误差衰减，vemax=110 差速限幅。绝不原地空转。
// 老版内部先做坐标变换 (y=180-y, theta=2Pi-theta, target.y=180-target.y)，
// 这里原样保留（本项目 robots_ 在世界系，套用同一变换即回到老版计算所在的
// 图像系，轮速映射与硬件手性一致）。
void toPositionN(const Pose2D& robotIn, Vec2 directionIn,
                 double sameSpeed, WheelVelocity& out) {
    if (sameSpeed >= 90.0) sameSpeed = 90.0;   // 原 line 1290-1293
    const double vemax = 110.0;

    // 坐标系（2026-07-12 定稿）：旧版 charInterpret 与运动函数都在【世界系】
    // (Startx 已 walltop-y 翻好)。N 系列(N/NPTC/M/New)自身内部还要对世界系输入
    // 再做 y=180-y、θ=2π-θ 变换——这是它们各自的内部约定，新版逐字复现即可。
    // （PD 族/Move2Pt 无此内部翻转，直接 cos(θ-π/2)。）Golden Master 双喂世界系验证逐位一致。
    double rx  = robotIn.x;
    double ry  = 180.0 - robotIn.y;
    double rth = normalizeAngle2PI(2.0 * PI - robotIn.theta);
    double tx  = directionIn.x;
    double ty  = 180.0 - directionIn.y;

    double Dx = tx - rx;
    double Dy = ty - ry;
    double dist = std::sqrt(Dx * Dx + Dy * Dy);

    double desiredAngle = normalizeAngle2PI(std::atan2(Dy, Dx));
    double Angle_e = normalizeAngle2PI(desiredAngle - rth);   // [0,2Pi)

    // 近目标减速 — 原 line 1326-1327
    if (dist < 30.0) sameSpeed = 60.0 * dist / 30.0;

    const double a = PI * 0.4;         // 原 a = Pi*0.4
    const double limitation = 100.0;
    const double ka = sameSpeed;
    const double kp4new = 15.0;
    auto Limit = [](double v, double lim) {
        return v > lim ? lim : (v < -lim ? -lim : v);
    };

    double speed_e = 0.0, L = 0.0, R = 0.0;
    if (Angle_e <= PI / 2) {                       // 第一象限
        speed_e = Limit(kp4new * Angle_e, limitation);
        sameSpeed = (a - std::fabs(Angle_e) > 0) ? ka * (a - std::fabs(Angle_e)) / a : 0.0;
        L = sameSpeed + speed_e / 2;
        R = sameSpeed - speed_e / 2;
    } else if (Angle_e <= PI) {                    // 第二象限
        speed_e = Limit(kp4new * (PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(PI - Angle_e) > 0) ? ka * (a - std::fabs(PI - Angle_e)) / a : 0.0;
        L = -(sameSpeed + speed_e / 2);
        R = -(sameSpeed - speed_e / 2);
    } else if (Angle_e < 3 * PI / 2) {             // 第三象限
        speed_e = Limit(kp4new * (Angle_e - PI), limitation);
        sameSpeed = (a - std::fabs(Angle_e - PI) > 0) ? ka * (a - std::fabs(Angle_e - PI)) / a : 0.0;
        L = -(sameSpeed - speed_e / 2);
        R = -(sameSpeed + speed_e / 2);
    } else {                                       // 第四象限
        speed_e = Limit(kp4new * (2 * PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(2 * PI - Angle_e) > 0) ? ka * (a - std::fabs(2 * PI - Angle_e)) / a : 0.0;
        L = sameSpeed - speed_e / 2;
        R = sameSpeed + speed_e / 2;
    }

    // 轮速上限 vemax，超限时保持差速 — 原 line 1386-1405
    if (L >  vemax) { L =  vemax; R = L - std::fabs(speed_e); }
    if (L < -vemax) { L = -vemax; R = L + std::fabs(speed_e); }
    if (R < -vemax) { R = -vemax; L = R + std::fabs(speed_e); }
    if (R >  vemax) { R =  vemax; L = R - std::fabs(speed_e); }

    out.left  = L;
    out.right = R;
}

// 2.12 NPTC 版 — 逐行照搬老版 ToPositionNPTC() (DecisionMakingx.cpp:1415-1542)
// 2026-07-12 忠实移植（此前是 aliases toPositionN 但常量不对）。结构与 toPositionN
// 完全一致，仅 3 个常量不同：速度上限 75(N=90)、kp4new=10(N=15)、a=π*0.3(N=0.4)。
// 坐标同 toPositionN 手性修正：老版内部翻转，新版输入已是世界系→不再翻转直接算。
void toPositionNPTC(const Pose2D& robotIn, Vec2 directionIn,
                    double sameSpeed, WheelVelocity& out) {
    if (sameSpeed >= 75.0) sameSpeed = 75.0;   // NPTC 原 1418-1421（N 是 90）
    const double vemax = 110.0;

    double rx = robotIn.x, ry = 180.0 - robotIn.y;
    double rth = normalizeAngle2PI(2.0 * PI - robotIn.theta);
    double tx = directionIn.x, ty = 180.0 - directionIn.y;

    double Dx = tx - rx, Dy = ty - ry;
    double dist = std::sqrt(Dx * Dx + Dy * Dy);
    double desiredAngle = normalizeAngle2PI(std::atan2(Dy, Dx));
    double Angle_e = normalizeAngle2PI(desiredAngle - rth);

    if (dist < 30.0) sameSpeed = 60.0 * dist / 30.0;   // 原 1437-1438

    const double a = PI * 0.3;         // NPTC 原 1464（N 是 0.4）
    const double limitation = 100.0;
    const double ka = sameSpeed;
    const double kp4new = 10.0;        // NPTC 原 1449（N 是 15）
    auto Limit = [](double v, double lim) { return v > lim ? lim : (v < -lim ? -lim : v); };

    double speed_e = 0.0, L = 0.0, R = 0.0;
    if (Angle_e <= PI / 2) {
        speed_e = Limit(kp4new * Angle_e, limitation);
        sameSpeed = (a - std::fabs(Angle_e) > 0) ? ka * (a - std::fabs(Angle_e)) / a : 0.0;
        L = sameSpeed + speed_e / 2;  R = sameSpeed - speed_e / 2;
    } else if (Angle_e <= PI) {
        speed_e = Limit(kp4new * (PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(PI - Angle_e) > 0) ? ka * (a - std::fabs(PI - Angle_e)) / a : 0.0;
        L = -(sameSpeed + speed_e / 2);  R = -(sameSpeed - speed_e / 2);
    } else if (Angle_e < 3 * PI / 2) {
        speed_e = Limit(kp4new * (Angle_e - PI), limitation);
        sameSpeed = (a - std::fabs(Angle_e - PI) > 0) ? ka * (a - std::fabs(Angle_e - PI)) / a : 0.0;
        L = -(sameSpeed - speed_e / 2);  R = -(sameSpeed + speed_e / 2);
    } else {
        speed_e = Limit(kp4new * (2 * PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(2 * PI - Angle_e) > 0) ? ka * (a - std::fabs(2 * PI - Angle_e)) / a : 0.0;
        L = sameSpeed - speed_e / 2;  R = sameSpeed + speed_e / 2;
    }

    if (L >  vemax) { L =  vemax; R = L - std::fabs(speed_e); }
    if (L < -vemax) { L = -vemax; R = L + std::fabs(speed_e); }
    if (R < -vemax) { R = -vemax; L = R + std::fabs(speed_e); }
    if (R >  vemax) { R =  vemax; L = R - std::fabs(speed_e); }

    out.left = L;  out.right = R;
}

// 2.13 M 版 — 逐行照搬老版 ToPositionM() (DecisionMakingx.cpp:30663-30792)
// 2026-07-12 忠实移植（此前 aliases toPositionN）。与 N 差两处：① 近距斜坡用
// samespeed*dist/30（N 是 60*dist/30）；② 多一个球速下限。坐标同 N 手性修正。
// 球速下限依赖 ballCharacter.velocity，本签名无 BallForecast → 按 0 桩化（同
// toPositionNew 做法），此时下限 = 0*qiusubi+10 = 10；待接入球速再放开。
void toPositionM(const Pose2D& robotIn, Vec2 directionIn,
                 double sameSpeed, WheelVelocity& out) {
    if (sameSpeed >= 90.0) sameSpeed = 90.0;   // 原 30668-30671
    const double vemax = 110.0;

    double rx = robotIn.x, ry = 180.0 - robotIn.y;
    double rth = normalizeAngle2PI(2.0 * PI - robotIn.theta);
    double tx = directionIn.x, ty = 180.0 - directionIn.y;

    double Dx = tx - rx, Dy = ty - ry;
    double dist = std::sqrt(Dx * Dx + Dy * Dy);
    double desiredAngle = normalizeAngle2PI(std::atan2(Dy, Dx));
    double Angle_e = normalizeAngle2PI(desiredAngle - rth);

    if (dist < 30.0) sameSpeed = sameSpeed * dist / 30.0;   // 原 30686-30687（M 用 samespeed 非 60）
    const double ballVelocity = 0.0, qiusubi = 42.0;        // 球速桩化，见函数头
    if (sameSpeed < ballVelocity * qiusubi + 10.0)          // 原 30689-30690
        sameSpeed = ballVelocity * qiusubi + 10.0;

    const double a = PI * 0.4;
    const double limitation = 100.0;
    const double ka = sameSpeed;
    const double kp4new = 15.0;
    auto Limit = [](double v, double lim) { return v > lim ? lim : (v < -lim ? -lim : v); };

    double speed_e = 0.0, L = 0.0, R = 0.0;
    if (Angle_e <= PI / 2) {
        speed_e = Limit(kp4new * Angle_e, limitation);
        sameSpeed = (a - std::fabs(Angle_e) > 0) ? ka * (a - std::fabs(Angle_e)) / a : 0.0;
        L = sameSpeed + speed_e / 2;  R = sameSpeed - speed_e / 2;
    } else if (Angle_e <= PI) {
        speed_e = Limit(kp4new * (PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(PI - Angle_e) > 0) ? ka * (a - std::fabs(PI - Angle_e)) / a : 0.0;
        L = -(sameSpeed + speed_e / 2);  R = -(sameSpeed - speed_e / 2);
    } else if (Angle_e < 3 * PI / 2) {
        speed_e = Limit(kp4new * (Angle_e - PI), limitation);
        sameSpeed = (a - std::fabs(Angle_e - PI) > 0) ? ka * (a - std::fabs(Angle_e - PI)) / a : 0.0;
        L = -(sameSpeed - speed_e / 2);  R = -(sameSpeed + speed_e / 2);
    } else {
        speed_e = Limit(kp4new * (2 * PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(2 * PI - Angle_e) > 0) ? ka * (a - std::fabs(2 * PI - Angle_e)) / a : 0.0;
        L = sameSpeed - speed_e / 2;  R = sameSpeed + speed_e / 2;
    }

    if (L >  vemax) { L =  vemax; R = L - std::fabs(speed_e); }
    if (L < -vemax) { L = -vemax; R = L + std::fabs(speed_e); }
    if (R < -vemax) { R = -vemax; L = R + std::fabs(speed_e); }
    if (R >  vemax) { R =  vemax; L = R - std::fabs(speed_e); }

    out.left = L;  out.right = R;
}


// ═══════════════════════════════════════════════════════════════
//  三、圆弧运动原语
// ═══════════════════════════════════════════════════════════════

// 3.1 沿圆弧运动 — 原 Circle() line 26
// 差速驱动圆弧公式：
//   左轮速度 = (R - wb) / R * speed
//   右轮速度 = (R + wb) / R * speed
// R>0 右转, R<0 左转, R=0 原地转
void driveCircle(double radius, double speed, WheelVelocity& out) {
    if (std::abs(radius) < 1e-6) {
        turn(speed, out);  // 半径为0 = 原地旋转
        return;
    }
    const double wb = 3.75;  // 【2026-07-12 修正】老版 Circle 用 3.75（半轮距），
                             // 此前误用 7.5（wheelBase 被当成全轮距翻倍）→差速翻倍
    if (speed > 0) {
        // 前进圆弧：左轮慢、右轮快 = 右转
        out.left  = ((radius - wb) / radius) * speed;
        out.right = ((radius + wb) / radius) * speed;
    } else {
        // 后退圆弧：左轮快、右轮慢
        out.left  = ((radius + wb) / radius) * speed;
        out.right = ((radius - wb) / radius) * speed;
    }
}


// 3.3 圆弧经过目标点 — 原 CirclePassTarget() line 126
// 核心算法：
//   1. 坐标变换：将机器人和目标点变换到机器人坐标系
//   2. 在机器人坐标系中求解圆弧半径
//   3. 根据半径和速度计算左右轮速
void driveCirclePassTarget(const Pose2D& robot, Vec2 target,
                           double sameSpeed, int clockwise,
                           WheelVelocity& out) {
    double ct = std::cos(robot.theta);
    double st = std::sin(robot.theta);

    // 将目标点变换到机器人坐标系（机器人位置为原点，朝向为 +Y）
    double dx = target.x - robot.x;
    double dy = target.y - robot.y;
    double tx =  dx * ct + dy * st;   // 机器人坐标系 X
    double ty = -dx * st + dy * ct;   // 机器人坐标系 Y

    // 如果目标在机器人正前方（X≈0），直线前进
    if (std::abs(tx) <= 0.001) {
        out.left = out.right = (ty > 0) ? sameSpeed : -sameSpeed;
        return;
    }

    // 圆弧半径 = (X² + Y²) / (2*X)
    // 这是通过几何关系推导的：从机器人当前位置沿圆弧到达目标点
    double radius = (tx * tx + ty * ty) / (2.0 * tx);

    // 根据旋转方向调整半径符号
    if (clockwise == -1) radius = -std::abs(radius);  // 逆时针
    else if (clockwise == 1) radius = std::abs(radius); // 顺时针

    driveCircle(radius, sameSpeed, out);
}


// ═══════════════════════════════════════════════════════════════
//  四、曲线射门接近运动
// ═══════════════════════════════════════════════════════════════

// 4.0 曲线射门 fball 版 — 忠实移植旧版 CS_CurveShootfball()
//     (DecisionMakingx.cpp:27653-27867)。CS_ToPositionNew 三号区(dist<=60,hitwall==0)
//     的收尾运动函数。此前新版此处用 toPositionNew 占位(导致 role1 边线推球分歧)，
//     现替换为忠实移植。
// 【桩化】ballVelocity/ballAngle 与 csApproach 一致取 0 → velocity>0.1 的球向预测分支
//     恒不触发；结尾 New_QuickCurve/New_EndProcess 用已忠实移植的 newQuickCurve/
//     newEndProcess 复现(oppRobots 无源→传空数组,同 toCatchBall 既有约定)。
static void csCurveShootFball(int ifEndProcess, const Pose2D& robot, Vec2 ball,
                             Vec2 fball, Vec2 directionPt, int /*hitwall*/,
                             WheelVelocity& out, Vec2 oppGoalie = {0.0, 0.0},
                             const BallForecast& bf = BallForecast{}) {
    const double vXishu = tun().approachGain;   // 旧 v_xishu=1.2(可调参数层)
    constexpr double qiusubi = 42.0;   // qiusubi
    constexpr double vx      = 385.0;  // 防打滑限速(老版成员 vx line 4517)
    const double ballVelocity = bf.velocity;   // 原 ballCharacter.velocity — 接真实球速,去桩
                                               // (动球时才做前置量预测+末端球速补偿,静止球=旧行为)
    (void)qiusubi;

    double kp4new, samespeed;
    double AngleE, disiredAngle, robotangle;
    double dist = geo::distance(robot.position(), fball);   // dist=distRobot2Pt(robot,fball)
    if (dist <= 35) samespeed = 68;
    else            samespeed = 0.5 * dist + 50.5;
    samespeed = samespeed * vXishu;

    kp4new = 15;

    // ── fixCurve 近球收敛几何(2026-07-28 用户令"根治墙边绕圈晃动") ──
    // 病根(全链审计F系确认): cs_circlePt=车球中垂线∩球门线是**自引用目标**(车动它跟着
    // 滑), 叠加速度地板38+转向限幅 → 最小转弯半径大于车球距20-34cm, 车物理绕不进,
    // 开阔地带靠空间画弧能收敛, 墙边被挡死=原地画圈"晃动"。
    // 根治: 近球段换固定几何——驻点=球后13cm沿射门线(相对球固定!), 未上线先进驻点
    // (PD允许减速/倒车, 无地板), 上线(线后3cm内且横偏<10)即穿球直驱 directionPt。
    // 尾部 newQuickCurve+newEndProcess 与原版同款调用=出脚脉冲/贴身微调分毫不动。
    // 远球段(≥34)原弧线不动。gate-off 逐位原版。
    const double fcWallD = std::min(std::min(ball.x, 220.0 - ball.x),
                                    std::min(ball.y, 180.0 - ball.y));
    // 只在墙带(球距墙<20)接管——开阔地的原弧线+蓄力窗是调校过的得分机器
    // (仿真实测: 全域接管把"打门"变"推球", seed1100 进球2:9), 病灶只在墙边。
    if (tun().fixCurve > 0.5 && dist < 34.0 && fcWallD < 20.0) {
        double fux = directionPt.x - fball.x, fuy = directionPt.y - fball.y;
        double fun = std::hypot(fux, fuy);
        if (fun > 1e-6) {
            fux /= fun; fuy /= fun;
            const double fproj = (robot.x - fball.x) * fux + (robot.y - fball.y) * fuy;
            const double flat  = std::fabs(-(robot.x - fball.x) * fuy +
                                            (robot.y - fball.y) * fux);
            const double flatS = -(robot.x - fball.x) * fuy + (robot.y - fball.y) * fux;
            // v2(2026-07-28 同解围v5教训): 穿球条件不设proj下界——上线即冲, 冲到穿过球
            // (fproj>+4)才退出(边界翻转=车冲到-3就掉头回驻点=差3cm永碰不到球)。
            // 球前/侧前时驻点加横向偏置绕行, 不怼穿球。
            if (flat < 10.0 && fproj < 4.0) {
                toPositionForShoot(robot, directionPt, ifEndProcess, 100, out);  // 上线: 穿球直驱
            } else {
                Vec2 fstage{fball.x - fux * 13.0, fball.y - fuy * 13.0};
                if (fproj > -2.0) {
                    const double fside = (flatS >= 0) ? 1.0 : -1.0;
                    fstage.x += -fuy * fside * 14.0; fstage.y += fux * fside * 14.0;
                }
                fstage.x = std::clamp(fstage.x, 4.0, 216.0);
                fstage.y = std::clamp(fstage.y, 4.0, 176.0);
                toPositionPDLimit(robot, fstage, 70.0, 20.0, out);   // 进驻点(无速度地板)
            }
            newQuickCurve(robot, ball, out, bf);
            if (ifEndProcess != 0)
                newEndProcess(robot, directionPt, ball, ifEndProcess, {}, 0, out,
                              bf, oppGoalie);
            return;
        }
    }

    Vec2 cs_robot{robot.x, robot.y};
    Vec2 cs_middlePt{(cs_robot.x + ball.x) / 2, (cs_robot.y + ball.y) / 2};

    Vec2 cs_tempt3, cs_circlePt;
    LineEquation line_b2d = geo::lineFromTwoPoints(ball, directionPt);
    LineEquation line_b2r = geo::lineFromTwoPoints(ball, cs_robot);
    LineEquation line_m2c = geo::perpendicularLine(cs_middlePt, line_b2r, cs_tempt3);
    geo::lineLineIntersection(line_m2c, line_b2d, cs_circlePt);

    disiredAngle = std::atan2(cs_circlePt.y - robot.y, cs_circlePt.x - robot.x);

    double d1 = geo::distance(robot.position(), ball);
    double d2 = std::fabs(d1 * std::sin(robot.theta - geo::lineAngle(cs_robot, ball)));
    double angle_limit = 0.2 * PI;
    double angle = normalizeAngle2PI(robot.theta - geo::lineAngle(cs_robot, directionPt));
    if (angle > PI) angle = PI * 2 - angle;
    if (angle < angle_limit) {
        if (d1 < 12 && d2 < 3.5) disiredAngle = geo::lineAngle(cs_robot, directionPt);
    }

    double speed_e, la, ka;
    la = 0.5 * PI;
    ka = samespeed;

    // 离球近时的限速
    if (ifEndProcess >= 0) {
        if (geo::distance(robot.position(), fball) < 35) {
            ka = ka * (geo::distance(robot.position(), fball) / 40) + 10;
            ka = std::max(38.0, ka);
        } else {
            ka = samespeed;
        }
        if (ka < ballVelocity * qiusubi + 10 && geo::distance(robot.position(), fball) < 10) {
            ka = ballVelocity * qiusubi + 10;
            ka = std::min(38.0, ka);
        }
    }

    // 球运动方向预测(桩化 velocity=0 → 恒不触发)
    if (ballVelocity > 0.1) {
        double d_BallVelAngle = normalizeAngle2PI(bf.angle /*原 ballCharacter.angle*/);
        double k1 = ballVelocity * 25 * std::cos(d_BallVelAngle) + ka * std::cos(disiredAngle);
        double k2 = ballVelocity * 25 * std::sin(d_BallVelAngle) + ka * std::sin(disiredAngle);
        disiredAngle = normalizeAngle2PI(std::atan2(k2, k1));
        ka = std::sqrt(k1 * k1 + k2 * k2);
        if (ka > 72) ka = 72;
    }

    robotangle = normalizeAngle2PI(robot.theta);
    AngleE = normalizeAngle2PI(robotangle - disiredAngle);

    // kp4new 分档
    if (AngleE <= PI / 2) {
        if (std::fabs(AngleE) < PI / 6) { kp4new = (90 / PI) * std::fabs(AngleE); kp4new = std::max(10.0, kp4new); }
    } else if (AngleE <= PI) {
        if (std::fabs(PI - AngleE) < PI / 6) { kp4new = (90 / PI) * std::fabs(PI - AngleE); kp4new = std::max(10.0, kp4new); }
    } else if (AngleE < 3 * PI / 2) {
        if (std::fabs(AngleE - PI) < PI / 6) { kp4new = (90 / PI) * std::fabs(AngleE - PI); kp4new = std::max(10.0, kp4new); }
    } else {
        if (std::fabs(2 * PI - AngleE) < PI / 6) { kp4new = (90 / PI) * std::fabs(2 * PI - AngleE); kp4new = std::max(10.0, kp4new); }
    }

    // 赋左右轮速
    if (AngleE <= PI / 2) {
        speed_e = kp4new * AngleE;
        if (std::fabs(AngleE) > la) samespeed = 0;
        else                        samespeed = ka * (la - std::fabs(AngleE)) / la;
        if (samespeed * speed_e / 2 > vx) speed_e = (vx / samespeed) * 2;
        out.left  = samespeed + speed_e / 2;
        out.right = samespeed - speed_e / 2;
    } else if (AngleE <= PI) {
        speed_e = kp4new * (PI - AngleE);
        if (std::fabs(PI - AngleE) > la) samespeed = 0;
        else                             samespeed = ka * (la - std::fabs(PI - AngleE)) / la;
        if (samespeed * speed_e / 2 > vx) speed_e = (vx / samespeed) * 2;
        out.left  = samespeed + speed_e / 2;
        out.right = samespeed - speed_e / 2;
        out.left  = -out.left;
        out.right = -out.right;
    } else if (AngleE < 3 * PI / 2) {
        speed_e = kp4new * (AngleE - PI);
        if (std::fabs(AngleE - PI) > la) samespeed = 0;
        else                             samespeed = ka * (la - std::fabs(AngleE - PI)) / la;
        if (samespeed * speed_e / 2 > vx) speed_e = (vx / samespeed) * 2;
        out.left  = samespeed - speed_e / 2;
        out.right = samespeed + speed_e / 2;
        out.left  = -out.left;
        out.right = -out.right;
    } else {
        speed_e = kp4new * (2 * PI - AngleE);
        if (std::fabs(2 * PI - AngleE) > la) samespeed = 0;
        else                                 samespeed = ka * (la - std::fabs(2 * PI - AngleE)) / la;
        if (samespeed * speed_e / 2 > vx) speed_e = (vx / samespeed) * 2;
        out.left  = samespeed - speed_e / 2;
        out.right = samespeed + speed_e / 2;
    }

    // 直接射门收尾
    newQuickCurve(robot, ball, out, bf);   // ★传真球速(此前丢, 球动时贴身微调不忠实)
    if (ifEndProcess != 0) {
        newEndProcess(robot, directionPt, ball, ifEndProcess, {}, 0, out,
                      bf, oppGoalie);   // 传真实球速: 末端 endprocessV 补偿生效(原恒0)
    }
}

// 4.1 CS 版接近 — 逐行照搬旧版 CS_ToPositionNew() (DecisionMakingx.cpp:25592-26340)。
// 世界系→世界系，旧版本身无内部翻转(与 N 族不同)。三区曲线接近射门。
// 【桩化】球速/球历史/GetCharPerformance/角色性能查表 均无源→球静止桩化(ballVelocity=0)，
// 使多数 velocity>阈值 分支恒不触发、走静止/正常几何路径；待接入 BallForecast/ballHist/
// PerformanceTables 后恢复。sameSpeed 参数旧版无、内部速度自算，故忽略(保留形参匹配签名)。
void csApproach(const Pose2D& robot, Vec2 ball, Vec2 directionPt,
                double /*sameSpeed 忽略,见函数头*/, int ifEndProcess, WheelVelocity& out,
                Vec2 oppGoalie, const BallForecast& bf) {
    // 接入真实球速估计（原 ballCharacter.velocity/.angle）。数据源: BallForecast。
    // frame_diff 实验B 已证新旧球速/轨迹角逐位一致，故可直接代入。
    const double ballVelocity = bf.velocity;
    const double ballAngle    = bf.angle;
    constexpr double yanchi   = 0.0;      // 原 yanchi=0
    const double vXishu = tun().approachGain;     // 旧 v_xishu=1.2(可调参数层)
    constexpr double qiusubi  = 42.0;     // 原 qiusubi=42
    Vec2 realdirectionpt = directionPt;

    auto oneZoneHitBall = [&](const Pose2D& pRobot, Vec2 ballPt) {   // 原 onezonehitball 32528
        double dist = geo::distance(pRobot.position(), ballPt);
        Vec2 rbPt{pRobot.x, pRobot.y};
        double angle3 = normalizeAngle2PI(normalizeAngle2PI(pRobot.theta) - geo::lineAngle(rbPt, ballPt));
        double distE = std::fabs(dist * std::sin(angle3));
        if (dist <= 12.0 && distE <= 4.5) {
            if (ballVelocity > 0.3) { out.left = 0; out.right = 0; }
            else if (ball.y < 90.0) {
                if (ball.y > pRobot.y) { out.left = 70;  out.right = -70; }
                else                   { out.left = -70; out.right = 70;  }
            } else {
                if (ball.y < pRobot.y) { out.left = -70; out.right = 70;  }
                else                   { out.left = 70;  out.right = -70; }
            }
        }
    };
    auto perfScore = [](int, int) -> int { return 0; };   // 桩：charPerformancescore 查表

    int down = 0; (void)down;                             // 桩：oldBallPt 趋势
    int hitwall = 0;
    double bvangle = normalizeAngle2PI(ballAngle);
    Vec2 fball{ballVelocity * std::cos(bvangle) * yanchi + ball.x,
               ballVelocity * std::sin(bvangle) * yanchi + ball.y};
    Vec2 cs_tempt, cs_pt1, cs_pt2;
    Circle cs_circle1;
    LineEquation line_b2d, line_b2c;
    line_b2d = geo::lineFromTwoPoints(fball, directionPt);

    // fixApproachPick·C1(2026-07-28): 原桩 dist/50 相对真表欠估约50×(dist=50 给1.0,
    // 真表 charPerformancescore00[50]=53.5) → 撞墙预判视界被压掉两个数量级, 边线球
    // 永远走不到 hitwallCurveShoot。改用 csApproachFyp:1643 同款真表。
    double shoottime = (tun().fixApproachPick > 0.5)
                           ? getCharPerformance(0, robot, ball, directionPt)
                           : geo::distance(robot.position(), ball) / 50.0;   // 原桩
    if (ballVelocity > 0.2) shoottime = shoottime * 0.8;
    fball.x = ballVelocity*std::cos(bvangle)*shoottime + ball.x + ballVelocity*std::cos(bvangle)*yanchi;
    fball.y = ballVelocity*std::sin(bvangle)*shoottime + ball.y + ballVelocity*std::sin(bvangle)*yanchi;

    auto setHitwall = [&](double sgn) {                   // 撞墙判定(上/下边线)
        Vec2 pt{ball.x, ball.y + sgn * 8};
        if (geo::distance(robot.position(), ball) >= 20) pt.y = ball.y + sgn * 10;
        directionPt = {223, pt.y};
        line_b2d = geo::lineFromTwoPoints(pt, directionPt);
        hitwall = 1;
    };
    double fyForWall = (ballVelocity > 0.2) ? fball.y : ball.y;
    if (fyForWall > 165 && ball.x > 35 && ball.x < 185) setHitwall(-1);
    if (fyForWall < 15  && ball.x > 35 && ball.x < 185) setHitwall(+1);

    fball = {ball.x + ballVelocity*std::cos(bvangle)*yanchi, ball.y + ballVelocity*std::sin(bvangle)*yanchi};
    line_b2c = geo::perpendicularLine(fball, line_b2d, cs_tempt);
    cs_circle1 = {fball.x, fball.y, 15};
    geo::lineCircleIntersection(line_b2c, cs_circle1, cs_pt1, cs_pt2);
    if (cs_pt1.y < cs_pt2.y) std::swap(cs_pt1, cs_pt2);

    double theta = normalizeAngle2PI(std::atan2(ball.y - directionPt.y, ball.x - directionPt.x));
    double dx = robot.x - fball.x, dy = robot.y - fball.y;
    double dx1 =  dx*std::cos(theta - PI/2) + dy*std::sin(theta - PI/2);
    double dy1 = -dx*std::sin(theta - PI/2) + dy*std::cos(theta - PI/2);

    double ztbd = geo::lineAngle(line_b2d);
    LineEquation ztup, ztdown;
    if (cs_pt1.y > cs_pt2.y) { ztup = geo::lineFromPointAngle(cs_pt1, ztbd - PI/9); ztdown = geo::lineFromPointAngle(cs_pt2, ztbd + PI/9); }
    else                     { ztdown = geo::lineFromPointAngle(cs_pt1, ztbd + PI/9); ztup = geo::lineFromPointAngle(cs_pt2, ztbd - PI/9); }
    int ztflag = 0;
    if (ztup.b != 0.0 && ztdown.b != 0.0 &&           // NaN护栏：b!=0
        robot.y < (-ztup.a*robot.x - ztup.c)/ztup.b && robot.y > (-ztdown.a*robot.x - ztdown.c)/ztdown.b) {
        cs_circle1 = {fball.x, fball.y, 12};
        geo::lineCircleIntersection(line_b2c, cs_circle1, cs_pt1, cs_pt2);
        ztflag = 1;
    }

    auto driveTo = [&](Vec2 p) {                       // 90*/80*vXishu 按距离选
        if (geo::distance(robot.position(), p) > 20) toPositionPDChampionNew(robot, p, 90*vXishu, out);
        else                                          toPositionPDChampionNew(robot, p, 80*vXishu, out);
    };

    if (dy1 <= 0.57735*dx1 && dy1 <= -0.57735*dx1) {   // ═══ 一号区 ═══
        (void)perfScore; (void)ztflag;
        // 桩化后 perfScore 恒 0、球速分支关闭 → 走正常几何：按 cs_pt 出界与否选点
        int n1 = (cs_pt1.y > 157 || cs_pt1.y < 23) ? 1 : 0;
        int n2 = (cs_pt2.y > 157 || cs_pt2.y < 23) ? 1 : 0;
        if (n1 && n2) {                                // allout：选更靠内的
            double d1 = (cs_pt1.y > 90) ? cs_pt1.y - 165 : 15 - cs_pt1.y;
            double d2 = (cs_pt2.y > 90) ? cs_pt2.y - 165 : 15 - cs_pt2.y;
            driveTo(d1 < d2 ? cs_pt1 : cs_pt2);
        } else if (n1) driveTo(cs_pt2);
        else if (n2)   driveTo(cs_pt1);
        else if (tun().fixApproachPick > 0.5) {
            // fixApproachPick·C2(2026-07-28 真机"贴上去却把球拨飞"): 原桩恒选下交点
            // cs_pt2 → 车在球 +y 侧时被派往 -y 侧接近点=必须横穿球的路线, 半路把球拨离
            // 射线。照 csApproachFyp:1699-1706 的原版写法, 按"车头到两交点的夹角"取近者
            // (原版 DecisionMakingx.cpp:25966 用夹角+距离查表, 静止球下表项经 velocity
            // 乘零无影响 ⇒ 夹角项即判据)。
            Vec2 rpt{robot.x, robot.y};
            double a0 = normalizeAngle2PI(robot.theta);
            double a1 = normalizeAngle2PI(geo::lineAngle(rpt, cs_pt1) - a0);
            double a2 = normalizeAngle2PI(geo::lineAngle(rpt, cs_pt2) - a0);
            if (a1 > PI)   a1 = 2*PI - a1;
            if (a1 > PI/2) a1 = PI - a1;
            if (a2 > PI)   a2 = 2*PI - a2;
            if (a2 > PI/2) a2 = PI - a2;
            driveTo(a1 <= a2 ? cs_pt1 : cs_pt2);
        }
        else           driveTo(cs_pt2);               // tiebreaker 桩化后恒选 cs_pt2
        oneZoneHitBall(robot, ball);
    } else if (dy1 < 0.57735*dx1 || dy1 < -0.57735*dx1) {   // ═══ 二号区 ═══
        double r = (dy1 < 0 || geo::distance(robot.position(), fball) > 15) ? 30 : 15;
        cs_circle1 = {fball.x, fball.y, r};
        geo::lineCircleIntersection(line_b2d, cs_circle1, cs_pt1, cs_pt2);
        Vec2 tgt = (cs_pt1.x < cs_pt2.x) ? cs_pt1 : cs_pt2;
        // ★忠实旧 CS_ToPositionNew 二号区(DecisionMakingx.cpp:26205-26264)★
        // 速度 velocity>0.4 用 70 否则 60(此前恒 60, 快球偏慢); 收尾 ToPositionPDchampionnew
        // 之后接 New_QuickCurve + New_EndProcess(1,...)——二者早已忠实移植(newQuickCurve/
        // newEndProcess), 此前误用 toPositionNew 占位【无条件覆写】了 champion 驱动 →
        // role1(边线推球)/role3(扫球) 单帧 57.8%(micro-table 隔离预言机暴露)。
        toPositionPDChampionNew(robot, tgt, (ballVelocity > 0.4 ? 70.0 : 60.0)*vXishu, out);
        newQuickCurve(robot, ball, out, bf);
        newEndProcess(robot, realdirectionpt, ball, 1, {}, 0, out, bf, oppGoalie);
    } else {                                           // ═══ 三号区 ═══
        Vec2 cs_robot{robot.x, robot.y};
        fball = ball;
        Vec2 midpt{(cs_robot.x + ball.x)/2, (cs_robot.y + ball.y)/2}, cs_tempt3;
        LineEquation line1 = geo::lineFromTwoPoints(ball, cs_robot);
        LineEquation line2 = geo::perpendicularLine(midpt, line1, cs_tempt3);
        line1 = geo::lineFromTwoPoints(ball, directionPt);
        geo::lineLineIntersection(line1, line2, cs_tempt3);
        cs_tempt3 = {(cs_tempt3.x + ball.x)/2, (cs_tempt3.y + ball.y)/2};
        if (geo::distance(fball, cs_robot) > 60) {     // 桩化→88*vXishu
            toPositionPDLimit(robot, cs_tempt3, 88*vXishu, 20 + qiusubi*ballVelocity, out);
        } else {
            // 旧版: hitwall==1 走 hitwallCS_CurveShoot / hitwall==0 走 CS_CurveShootfball。
            // 二者现均已忠实移植(hitwallCurveShoot/csCurveShootFball); 此前 hitwall==1 误用
            // toPositionNew 占位(注释"新版尚无"已过时)→ 边线球(hitwall)分支不忠实。
            // 抄 csApproachFyp:1825 同款忠实调用。此处 fball=ball(见上)。
            if (hitwall == 1) hitwallCurveShoot(robot, ball, directionPt, ifEndProcess, out, bf, hitwall);
            else              csCurveShootFball(ifEndProcess, robot, ball, ball, directionPt, hitwall, out, oppGoalie, bf);
        }
    }
}

// 4.2 CS 版变体 1 — 原 CS_ToPositionNew1() line 30058
void csApproach1(const Pose2D& robot, Vec2 ball,
                 Vec2 directionPt, double sameSpeed,
                 int ifEndProcess, WheelVelocity& out) {
    // ── 忠实移植 CS_ToPositionN1 (DecisionMakingx.cpp line 28356) ──
    // 签名映射（保持既有 csApproach1 签名不变）：
    //   directionpt → directionPt (目标点)
    //   Obstacle    → ball        (绕行障碍点)
    //   samespeed   → sameSpeed
    // 老版 TurnFlag / TurnRadius 无对应入参 → TurnFlag=0(就近转)、
    // TurnRadius 取具名常量；ifEndProcess 老版无此参，未用。
    (void)ifEndProcess;
    constexpr int    kTurnFlag   = 0;     // 就近转（老版 TurnFlag==0 分支）
    constexpr double kTurnRadius = 20.0;  // 老版调用点实传20(DecisionMakingx 19994/20014,
                                          // 2026-07-27 对原版源码核实; 曾误桩15=转弯半径
                                          // 偏紧, 接近时弧线更转——"照原版调"修正)

    double samespeed = sameSpeed;
    if (samespeed >= 65) samespeed = 65;                     // line 28358

    const int vemax = 110;                                   // line 28366

    double Dx = directionPt.x - robot.x;                     // line 28372
    double Dy = directionPt.y - robot.y;

    if (geo::distance(robot.position(), directionPt) < 40)   // line 28376
        samespeed = 50 * geo::distance(robot.position(), directionPt) / 40;

    double kp4new = 10.0;                                    // line 28381

    double Anglerb2target = std::atan2(Dy, Dx);              // line 28384
    Anglerb2target = normalizeAngle2PI(Anglerb2target);

    double disiredAngle = Anglerb2target;                    // line 28389
    disiredAngle = normalizeAngle2PI(disiredAngle);

    double robotTheta = robot.theta;   // 老版会改写 robot->theta，此处用局部量
    double Angle_e = disiredAngle - robotTheta;             // line 28395
    Angle_e = normalizeAngle2PI(Angle_e);

    // ── 绕开障碍物 (line 28399) ──
    double trantheta = std::atan2(directionPt.y - robot.y, directionPt.x - robot.x);
    trantheta = normalizeAngle2PI(trantheta);
    double dxo = ball.x - robot.x;
    double dyo = ball.y - robot.y;
    Vec2 Obpoint;
    Obpoint.x =  dxo*std::cos(trantheta - PI/2) + dyo*std::sin(trantheta - PI/2);
    Obpoint.y = -dxo*std::sin(trantheta - PI/2) + dyo*std::cos(trantheta - PI/2);
    if (std::fabs(Obpoint.x) < kTurnRadius && Obpoint.y > 0 &&
        Obpoint.y < kTurnRadius + 10) {
        samespeed = 55;
        if (kTurnFlag == 1) {              // 右转
            disiredAngle = std::atan2(Obpoint.x, -Obpoint.y);
            if (disiredAngle < 0)      disiredAngle += PI;
            if (disiredAngle > PI/2)   disiredAngle = 0;
        } else if (kTurnFlag == -1) {      // 左转
            disiredAngle = std::atan2(Obpoint.x, -Obpoint.y);
            if (disiredAngle < 0)      disiredAngle += PI;
            if (disiredAngle < PI/2)   disiredAngle = PI;
        } else {                           // 就近转
            disiredAngle = std::atan2(Obpoint.x, -Obpoint.y);
            if (disiredAngle < 0)      disiredAngle += PI;
        }
        robotTheta = normalizeAngle2PI(robotTheta) - trantheta + PI/2;
        Angle_e = disiredAngle - normalizeAngle2PI(robotTheta);
        Angle_e = normalizeAngle2PI(Angle_e);
        if (Angle_e <= 0.5*PI) {
            if (Angle_e > 0.25*PI) Angle_e = 0.25*PI;
        } else if (Angle_e <= PI) {
            if (Angle_e < 0.75*PI) Angle_e = 0.75*PI;
        } else if (Angle_e <= 1.5*PI) {
            if (Angle_e > 1.25*PI) Angle_e = 1.25*PI;
        } else {
            if (Angle_e < 1.75*PI) Angle_e = 1.75*PI;
        }
    }

    // ── 四象限速度计算 (line 28470) ──
    double a = PI*0.4;
    double limitation = 100;
    double ka = samespeed;
    double speed_e;
    if (Angle_e <= PI/2) {                                   // 第一象限
        speed_e = kp4new*Angle_e;
        speed_e = clamp(speed_e, limitation);
        if (a - std::fabs(Angle_e) > 0) samespeed = ka*(a - std::fabs(Angle_e))/a;
        else samespeed = 0;
        out.left  = samespeed - speed_e/2;
        out.right = samespeed + speed_e/2;
    } else if (Angle_e <= PI) {
        speed_e = kp4new*(PI - Angle_e);
        speed_e = clamp(speed_e, limitation);
        if (a - std::fabs(PI - Angle_e) > 0) samespeed = ka*(a - std::fabs(PI - Angle_e))/a;
        else samespeed = 0;
        out.left  = samespeed - speed_e/2;
        out.right = samespeed + speed_e/2;
        out.left  = -out.left;
        out.right = -out.right;
    } else if (Angle_e < 3*PI/2) {
        speed_e = kp4new*(Angle_e - PI);
        speed_e = clamp(speed_e, limitation);
        if (a - std::fabs(Angle_e - PI) > 0) samespeed = ka*(a - std::fabs(Angle_e - PI))/a;
        else samespeed = 0;
        out.left  = samespeed + speed_e/2;
        out.right = samespeed - speed_e/2;
        out.left  = -out.left;
        out.right = -out.right;
    } else {
        speed_e = kp4new*(2*PI - Angle_e);
        speed_e = clamp(speed_e, limitation);
        if (a - std::fabs(2*PI - Angle_e) > 0) samespeed = ka*(a - std::fabs(2*PI - Angle_e))/a;
        else samespeed = 0;
        out.left  = samespeed + speed_e/2;
        out.right = samespeed - speed_e/2;
    }

    if (out.left > vemax)  { out.left  = vemax;  out.right = out.left  - std::fabs(speed_e); }
    if (out.left < -vemax) { out.left  = -vemax; out.right = out.left  + std::fabs(speed_e); }
    if (out.right < -vemax){ out.right = -vemax; out.left  = out.right + std::fabs(speed_e); }
    if (out.right > vemax) { out.right = vemax;  out.left  = out.right - std::fabs(speed_e); }
}


// onezonehitballfyp — 忠实移植 CDecisionMakingx::onezonehitballfyp (DecisionMakingx.cpp:32581)。
// 一号区贴球末端微调。唯一调用点 onezonehitballfyp(robot,ball,pSpeed,cs_pt) 里 ballPt 与全局
// ball 同值，合一为 ball。球速用真值(ballVelocity/ballAngle)。老版 ball.y>pRobot.y 与 else 两
// 分支逐字相同 → 合并为按 cs_pt.y 与 ball.y 关系的两个 quad 调用(逐位等价)。
static void onezonehitballfyp(const Pose2D& pRobot, Vec2 ball, Vec2 cs_pt,
                              double ballVelocity, double ballAngle,
                              WheelVelocity& out) {
    constexpr double qiusubi = 42.0;
    double ballangle1 = normalizeAngle2PI(ballAngle);
    if (ballangle1 > PI) ballangle1 -= 2 * PI;
    ballangle1 = std::fabs(ballangle1);
    double ball_vx = ballVelocity * std::cos(ballangle1);
    const double maxd = 25.0, maxe = 6.0;
    double dist = geo::distance(pRobot.position(), ball);
    Vec2 rbPt{pRobot.x, pRobot.y};
    double anglerb2ball = geo::lineAngle(rbPt, ball);
    double angle2 = normalizeAngle2PI(pRobot.theta);
    double a3 = normalizeAngle2PI(angle2 - anglerb2ball);   // distE 用折叠副本
    if (a3 > PI)   a3 = 2 * PI - a3;
    if (a3 > PI/2) a3 = PI - a3;
    double distE = std::fabs(dist * std::sin(a3));
    double angle3 = normalizeAngle2PI(angle2 - anglerb2ball);   // 老版重算(未折叠)
    double k3 = 1.0 + std::fabs(ball_vx);
    if (k3 > 1.2) k3 = 1.2;

    // flip=false → L=-2.5k3 系；flip=true → L=+2.5k3 系。四象限顺序照老版。
    auto quad = [&](double s) {
        if (angle3 >= 1.5*PI && angle3 <= 2*PI)  { out.left = s*2.5*k3 - (qiusubi+3)*ball_vx - dist/2; out.right = -s*2.5*k3 - (qiusubi+3)*ball_vx - dist/2; }
        if (angle3 >= 0.5*PI && angle3 <= PI)    { out.left = s*2.5*k3 + (qiusubi+3)*ball_vx + dist/2; out.right = -s*2.5*k3 + (qiusubi+3)*ball_vx + dist/2; }
        if (angle3 >= 0.0    && angle3 <= 0.5*PI){ out.left = s*2.5*k3 - (qiusubi+3)*ball_vx - dist/2; out.right = -s*2.5*k3 - (qiusubi+3)*ball_vx - dist/2; }
        if (angle3 >= PI     && angle3 <= 1.5*PI){ out.left = s*2.5*k3 + (qiusubi+3)*ball_vx + dist/2; out.right = -s*2.5*k3 + (qiusubi+3)*ball_vx + dist/2; }
    };
    if (dist <= maxd && distE <= maxe && dist > 9.0) {
        if (cs_pt.y <= ball.y) quad(-1.0);
        if (cs_pt.y >= ball.y) quad(+1.0);
    }
    if (dist <= 11.0 && distE <= maxe) {
        bool q14 = (angle3>=0 && angle3<=PI/2) || (angle3<=2*PI && angle3>=1.5*PI);
        if (cs_pt.y >= ball.y) {
            if (q14) { out.left = -2 - qiusubi*ball_vx; out.right = -8 - qiusubi*ball_vx; }
            else     { out.left =  8 + qiusubi*ball_vx; out.right =  2 + qiusubi*ball_vx; }
        }
        if (cs_pt.y <= ball.y) {
            if (q14) { out.left = -8 - qiusubi*ball_vx; out.right = -2 - qiusubi*ball_vx; }
            else     { out.left =  2 + qiusubi*ball_vx; out.right =  8 + qiusubi*ball_vx; }
        }
    }
}

// 4.4 fyp 变体 — 忠实移植 CDecisionMakingx::CS_ToPositionNewfyp() (DecisionMakingx.cpp:26358-27652)。
// 世界系→世界系(旧版本身无内部翻转，同 CS_ToPositionNew)。三区曲线接近射门。
// 【球速】用真值 bf(velocity/angle) —— 实验B 已证新旧球速逐位相同；静止球下 velocity=0，
//   所有 velocity>阈值 分支恒关，多数球速乘积项归零(逐位=老版静止行为)。
// 【球位历史 oldBallPt 趋势】新版无位置历史入参 → 由 bf 速度向量符号近似：
//   backX(x 增)=vx>0、frontX(x 减)=vx<0、down(±1)=vy 符号；均只在 velocity>0.2/0.4 分支生效，
//   静止球恒 0/false(与老版静止一致)。flag_1 老版设而未用，略去。
// 【查表】pt1score/pt2score 原查 charPerformancescore0X0[dist]，仅经 velocity 乘入预测点，
//   静止球被乘零；新版该表未导出可链接符号，故 v=0 桩 0(精确)、v>0 近似。shoottime 用 getCharPerformance。
// 【OpponentGoalKeeper】本函数体不直接用，仅经 zone3 的 csCurveShootFball/hitwallCurveShoot→
//   newEndProcess 透传 oppGoalie(沿用既有 {0,0}=未识别 缺省，与老版全局缺省一致)。
void csApproachFyp(const Pose2D& robot, Vec2 ball,
                   Vec2 directionPt, int ifEndProcess,
                   WheelVelocity& out, Vec2 oppGoalie,
                   const BallForecast& bf,
                   const std::array<Vec2, 7>& ballHist) {
    const double ballVelocity = bf.velocity;
    const double ballAngle    = bf.angle;
    constexpr double yanchi  = 0.0;
    const double vXishu = tun().approachGain;   // 旧 v_xishu=1.2(可调参数层)
    constexpr double qiusubi = 42.0;
    const double maxe = 7.0;
    Vec2 realdirectionpt = directionPt;

    double bvangle = normalizeAngle2PI(ballAngle);
    double vx = ballVelocity * std::cos(bvangle);
    double vy = ballVelocity * std::sin(bvangle);
    // ★忠实旧版 oldBallPt 单调判定★ 旧 [0]=最旧([6]-[0]外推证); 新 ballHist[0]=最新:
    //   backX (旧[0].x>[3].x>[6].x, 球向我门/x减)  = h[6].x>h[3].x>h[0].x
    //   frontX(旧[0].x<[3].x<[6].x, 球向对门/x增)  = h[6].x<h[3].x<h[0].x
    //   down=1(旧[0].y>[3].y>[6].y, y减/向下)      = h[6].y>h[3].y>h[0].y
    // 此前用瞬时速度符号近似且方向全反(vx>0 判成 backX)——曲线球(seqI c3=254)暴露。
    // 全零 hist(默认) → 全 false/0 = 旧冷启动等价。
    bool backX  = (ballHist[6].x > ballHist[3].x && ballHist[3].x > ballHist[0].x);
    bool frontX = (ballHist[6].x < ballHist[3].x && ballHist[3].x < ballHist[0].x);
    int down = 0;
    if      (ballHist[6].y > ballHist[3].y && ballHist[3].y > ballHist[0].y) down = 1;
    else if (ballHist[6].y < ballHist[3].y && ballHist[3].y < ballHist[0].y) down = -1;
    (void)vy;

    double dist6 = geo::distance(robot.position(), ball);
    double anglerb2ball = geo::lineAngle(Vec2{robot.x, robot.y}, ball);
    double angle8 = normalizeAngle2PI(normalizeAngle2PI(robot.theta) - anglerb2ball);
    if (angle8 > PI)   angle8 = 2*PI - angle8;
    if (angle8 > PI/2) angle8 = PI - angle8;
    double distE = std::fabs(dist6 * std::sin(angle8));

    int hitwall = 0;
    Vec2 fball{ballVelocity*std::cos(bvangle)*yanchi + ball.x,
               ballVelocity*std::sin(bvangle)*yanchi + ball.y};
    LineEquation line_b2d = geo::lineFromTwoPoints(fball, directionPt);

    double shoottime = getCharPerformance(0, robot, ball, directionPt);
    if (ballVelocity > 0.2) shoottime = backX ? shoottime*(1.0+ballVelocity) : shoottime*0.8;
    fball.x = ballVelocity*std::cos(bvangle)*shoottime + ball.x + ballVelocity*std::cos(bvangle)*yanchi;
    fball.y = ballVelocity*std::sin(bvangle)*shoottime + ball.y + ballVelocity*std::sin(bvangle)*yanchi;

    auto setHitwall = [&](double sgn) {
        Vec2 pt{ball.x, ball.y + sgn*8};
        if (geo::distance(robot.position(), ball) >= 20) pt.y = ball.y + sgn*10;
        directionPt = {223, pt.y};
        line_b2d = geo::lineFromTwoPoints(pt, directionPt);
        hitwall = 1;
    };
    double fyForWall = (ballVelocity > 0.2) ? fball.y : ball.y;
    if (fyForWall > 165 && ball.x > 35 && ball.x < 185) setHitwall(-1);
    if (fyForWall < 15  && ball.x > 35 && ball.x < 185) setHitwall(+1);

    fball = {ball.x + ballVelocity*std::cos(bvangle)*yanchi, ball.y + ballVelocity*std::sin(bvangle)*yanchi};
    Vec2 cs_tempt, cs_pt1, cs_pt2;
    LineEquation line_b2c = geo::perpendicularLine(fball, line_b2d, cs_tempt);

    // cs_circle1.r 由 ball_vy 分档(静止球 ball_vy=0 → r=40)
    double ballangle1 = normalizeAngle2PI(ballAngle);
    if (ballangle1 > PI) ballangle1 -= 2*PI;
    ballangle1 = std::fabs(ballangle1);
    double ball_vy = ballVelocity * std::sin(ballangle1);
    double r0;
    if      (ball_vy < 0.2) r0 = 40;
    else if (ball_vy < 0.6) r0 = 14;
    else if (ball_vy < 1.0) r0 = 16;
    else                    r0 = 18;
    Circle cs_circle1{fball.x, fball.y, r0};
    geo::lineCircleIntersection(line_b2c, cs_circle1, cs_pt1, cs_pt2);
    if (cs_pt1.y < cs_pt2.y) std::swap(cs_pt1, cs_pt2);   // cs_pt1=上, cs_pt2=下

    double theta = normalizeAngle2PI(std::atan2(ball.y - directionPt.y, ball.x - directionPt.x));
    double dx = robot.x - fball.x, dy = robot.y - fball.y;
    double dx1 =  dx*std::cos(theta - PI/2) + dy*std::sin(theta - PI/2);
    double dy1 = -dx*std::sin(theta - PI/2) + dy*std::cos(theta - PI/2);

    double minspeed = 0.0;   // 老版函数级变量，初值 0(某分支复用其陈值)
    auto minspeedFor = [&](Vec2 pt, double capGE30) -> double {
        double d = geo::distance(robot.position(), pt);
        double ms = 0.0;
        if (d > 50) ms = 100;
        if (d <= 50) {
            if (distE > maxe || d >= 10) {
                if (d >= 30) ms = capGE30;
                else { ms = 65 + d + qiusubi*ballVelocity; if (ms >= 90) ms = 90; if (ms < 80) ms = 80; }
            } else ms = d + qiusubi*ballVelocity;
        }
        return ms;
    };
    auto driveChampion = [&](Vec2 pt) { toPositionPDChampionNew(robot, pt, minspeed*vXishu, out); };

    if (dy1 <= 0.57735*dx1 && dy1 <= -0.57735*dx1) {
        // ═══ 一号区 ═══
        Vec2 rpt{robot.x, robot.y};
        double angle2loc = normalizeAngle2PI(robot.theta);
        double pt1angle2 = normalizeAngle2PI(geo::lineAngle(rpt, cs_pt1) - angle2loc);
        double pt2angle2 = normalizeAngle2PI(geo::lineAngle(rpt, cs_pt2) - angle2loc);
        if (pt1angle2 > PI)   pt1angle2 = 2*PI - pt1angle2;
        if (pt1angle2 > PI/2) pt1angle2 = PI - pt1angle2;
        if (pt2angle2 > PI)   pt2angle2 = 2*PI - pt2angle2;
        if (pt2angle2 > PI/2) pt2angle2 = PI - pt2angle2;
        int dist = (int)geo::distance(robot.position(), ball);
        (void)pt1angle2; (void)pt2angle2;
        // pt1score/pt2score 原查 charPerformancescore0X0[dist]。新版该表在 PerformanceTables.cpp
        // 为文件静态、未导出(lookupPerformance 仅声明未定义)，且其值仅经 ballVelocity 乘入
        // fpt*ball → 静止球(velocity=0)恒被乘零、逐位无影响。桩化为 0(v=0 精确, v>0 近似)。
        double pt1score = 0.0;
        double pt2score = 0.0;
        if (dist < 15) {
            if (dist < 8) { pt1score = 0; pt2score = 0; }
            else {
                pt1score = pt1score + (15 - dist);
                pt2score = pt2score + (15 - dist);
                pt1score = pt1score * (dist - 8) / 7.0;
                pt2score = pt2score * (dist - 8) / 7.0;
            }
        }
        if (ballVelocity > 0.2) {
            if (backX) { pt1score *= (1.0 + ballVelocity); pt2score *= (1.0 + ballVelocity); }
            else       { pt1score *= 0.8; pt2score *= 0.8; }
        }
        Vec2 fpt1ball{ballVelocity*std::cos(bvangle)*pt1score + ball.x, ballVelocity*std::sin(bvangle)*pt1score + ball.y};
        Vec2 fpt2ball{ballVelocity*std::cos(bvangle)*pt2score + ball.x, ballVelocity*std::sin(bvangle)*pt2score + ball.y};
        Vec2 cpt;
        LineEquation pt1b2d = geo::lineFromTwoPoints(fpt1ball, directionPt);
        LineEquation pt2b2d = geo::lineFromTwoPoints(fpt2ball, directionPt);
        LineEquation pt1b2c = geo::perpendicularLine(fpt1ball, pt1b2d, cpt);
        LineEquation pt2b2c = geo::perpendicularLine(fpt2ball, pt2b2d, cpt);
        Circle fcirclept1{fpt1ball.x, fpt1ball.y, r0};
        Circle fcirclept2{fpt2ball.x, fpt2ball.y, r0};
        Vec2 ffpt1pt1, ffpt1pt2, ffpt2pt1, ffpt2pt2, fpt1, fpt2;
        geo::lineCircleIntersection(pt1b2c, fcirclept1, ffpt1pt1, ffpt1pt2);
        if (ffpt1pt1.y < ffpt1pt2.y) std::swap(ffpt1pt1, ffpt1pt2);
        if      (cs_pt1.y > cs_pt2.y && ffpt1pt1.y > ffpt1pt2.y) fpt1 = ffpt1pt1;
        else if (cs_pt1.y < cs_pt2.y && ffpt1pt1.y < ffpt1pt2.y) fpt1 = ffpt1pt1;
        else                                                     fpt1 = ffpt1pt2;
        geo::lineCircleIntersection(pt2b2c, fcirclept2, ffpt2pt1, ffpt2pt2);
        if (ffpt2pt1.y < ffpt2pt2.y) std::swap(ffpt2pt1, ffpt2pt2);
        if      (cs_pt1.y > cs_pt2.y && ffpt2pt1.y > ffpt2pt2.y) fpt2 = ffpt2pt2;
        else if (cs_pt1.y < cs_pt2.y && ffpt2pt1.y < ffpt2pt2.y) fpt2 = ffpt2pt2;
        else                                                     fpt2 = ffpt2pt1;

        int notcspt1 = 0, notcspt2 = 0, allout = 0;
        if (fpt1.y > 165 || fpt1.y < 15) notcspt1 = 1;
        if (fpt2.y > 165 || fpt2.y < 15) notcspt2 = 1;
        if (cs_pt1.y > 165 || cs_pt1.y < 15) notcspt1 = 1;
        if (cs_pt2.y > 165 || cs_pt2.y < 15) notcspt2 = 1;
        if (notcspt1 == 1 && notcspt2 == 1) allout = 1;

        Vec2 cs_pt{0, 0};
        if (std::fabs(ballVelocity) > 0.4 && (notcspt1==1||notcspt2==1) && ball.y<=150 && ball.y>=30) {
            if (allout == 1) {
                double distfpt1 = (down==-1) ? cs_pt1.y-165 : 15-cs_pt1.y;
                double distfpt2 = (down==-1) ? cs_pt2.y-165 : 15-cs_pt2.y;
                if (distfpt1 <= distfpt2) { minspeed = minspeedFor(cs_pt1, 90); driveChampion(cs_pt1); cs_pt = cs_pt1; }
                else                      { minspeed = minspeedFor(cs_pt2, 90); driveChampion(cs_pt2); cs_pt = cs_pt2; }
            } else {
                if (notcspt1 == 1) { minspeed = minspeedFor(cs_pt2, 90); driveChampion(cs_pt2); cs_pt = cs_pt2; }
                if (notcspt2 == 1) { minspeed = minspeedFor(cs_pt1, 90); driveChampion(cs_pt1); cs_pt = cs_pt1; }
            }
        } else {   // 正常模式
            notcspt1 = 0; notcspt2 = 0; allout = 0;
            if (cs_pt1.y > 165 || cs_pt1.y < 15) notcspt1 = 1;
            if (cs_pt2.y > 165 || cs_pt2.y < 15) notcspt2 = 1;
            if (notcspt1 == 1 && notcspt2 == 1) allout = 1;
            if (allout == 1) {
                double distcspt1 = (cs_pt1.y > 90) ? fpt1.y-165 : 15-fpt1.y;
                double distcspt2 = (cs_pt2.y > 90) ? fpt2.y-165 : 15-fpt2.y;
                if (distcspt1 < distcspt2) { minspeed = minspeedFor(cs_pt1, 90); driveChampion(cs_pt1); cs_pt = cs_pt1; }
                else                       { minspeed = minspeedFor(cs_pt2, 90); driveChampion(cs_pt2); cs_pt = cs_pt2; }
            } else {
                bool robotBelow = false;   // 直线下？b==0(垂直线)时护栏取"直线上"分支，避免除零 NaN
                if (line_b2d.b != 0.0) robotBelow = robot.y < (-line_b2d.a*robot.x - line_b2d.c)/line_b2d.b;
                if (robotBelow) {   // 直线下
                    if (cs_pt1.y < cs_pt2.y) {
                        if (notcspt1 == 1) { minspeed = minspeedFor(cs_pt2, 90); driveChampion(cs_pt2); cs_pt = cs_pt2; }
                        else               { minspeed = minspeedFor(cs_pt1, 90); driveChampion(cs_pt1); cs_pt = cs_pt1; }
                    } else {
                        if (notcspt2 == 1) { minspeed = minspeedFor(cs_pt1, 90); driveChampion(cs_pt1); cs_pt = cs_pt1; }
                        else               { minspeed = minspeedFor(cs_pt2, 90); driveChampion(cs_pt2); cs_pt = cs_pt2; }
                    }
                } else {            // 直线上
                    if (cs_pt1.y > cs_pt2.y) {
                        if (notcspt1 == 1) { minspeed = minspeedFor(cs_pt2, 100); driveChampion(cs_pt2); cs_pt = cs_pt2; }  // 唯一 >=30→100 例外
                        else               { minspeed = minspeedFor(cs_pt1, 90);  driveChampion(cs_pt1); cs_pt = cs_pt1; }
                    } else {
                        if (notcspt2 == 1) { driveChampion(cs_pt1); cs_pt = cs_pt1; }   // 老版此处 minspeed 未重算，用陈值(初始 0)
                        else               { minspeed = minspeedFor(cs_pt2, 90); driveChampion(cs_pt2); cs_pt = cs_pt2; }
                    }
                }
            }
        }
        onezonehitballfyp(robot, ball, cs_pt, ballVelocity, ballAngle, out);
    } else if (dy1 < 0.57735*dx1 || dy1 < -0.57735*dx1) {
        // ═══ 二号区 ═══
        cs_circle1 = {fball.x, fball.y, r0};   // 老版不重置 r → 沿用 ball_vy 档 r0
        if (backX) {   // oldBallPt 向 +x：按 ball_vx 重设半径
            double ba = normalizeAngle2PI(ballAngle);
            if (ba > PI) ba -= 2*PI;
            ba = PI - std::fabs(ba);
            double ball_vxx = ballVelocity * std::cos(ba);
            if (dy1 < 0 || geo::distance(robot.position(), fball) > 15) {
                if      (ball_vxx <= 0.2) cs_circle1.r = 14;
                else if (ball_vxx <= 0.6) cs_circle1.r = 20;
                else if (ball_vxx <= 1.5) cs_circle1.r = 24;
                else                      cs_circle1.r = 26;
            } else {
                if      (ball_vxx <= 0.2) cs_circle1.r = 11;
                else if (ball_vxx <= 0.6) cs_circle1.r = 13;
                else if (ball_vxx <= 1.5) cs_circle1.r = 18;
                else if (ball_vxx <= 2.0) cs_circle1.r = 20;
                else                      cs_circle1.r = 21;
            }
        }
        geo::lineCircleIntersection(line_b2d, cs_circle1, cs_pt1, cs_pt2);
        if (cs_pt1.x > cs_pt2.x) std::swap(cs_pt1, cs_pt2);   // 左=cs_pt1
        double d = geo::distance(robot.position(), cs_pt1);
        if (d > 50) minspeed = 100;
        if (d <= 50) {
            if (d >= 30) minspeed = 80;
            else { minspeed = 20 + 0.3*d + qiusubi*ballVelocity; if (minspeed <= 65) minspeed = 65; if (minspeed >= 80) minspeed = 80; }
        }
        toPositionPDChampionNew(robot, cs_pt1, minspeed*vXishu, out);
        newQuickCurve(robot, ball, out, bf);
        newEndProcess(robot, realdirectionpt, ball, 1, {}, 0, out, bf, oppGoalie);
    } else {
        // ═══ 三号区 ═══
        Vec2 cs_robot{robot.x, robot.y};
        fball = ball;
        Vec2 midpt{(cs_robot.x+ball.x)/2, (cs_robot.y+ball.y)/2}, cs_tempt3;
        LineEquation line1 = geo::lineFromTwoPoints(ball, cs_robot);
        LineEquation line2 = geo::perpendicularLine(midpt, line1, cs_tempt3);
        line1 = geo::lineFromTwoPoints(ball, directionPt);
        geo::lineLineIntersection(line1, line2, cs_tempt3);
        cs_tempt3 = {(cs_tempt3.x+ball.x)/2, (cs_tempt3.y+ball.y)/2};
        if (geo::distance(fball, cs_robot) > 60) {
            if (frontX) {   // oldBallPt 向 -x：按距离升速
                double d = geo::distance(fball, cs_robot);
                double v = 0.576*(d-60) + 95;
                if (v >= 120) v = 120;
                toPositionPDLimit(robot, cs_tempt3, v*vXishu, (20 + qiusubi*ballVelocity)*vXishu, out);
            } else {
                toPositionPDLimit(robot, cs_tempt3, 88*vXishu, (20 + qiusubi*ballVelocity)*vXishu, out);
            }
        } else {
            if (hitwall == 1) hitwallCurveShoot(robot, ball, directionPt, ifEndProcess, out, bf, hitwall);
            else              csCurveShootFball(ifEndProcess, robot, ball, ball, directionPt, hitwall, out, oppGoalie, bf);
        }
    }
}



// 4.7 射门专用位置控制 — 原 ToPositionForShoot() line 28634
// 4.7 射门专用位置控制 — 忠实移植 CDecisionMakingx::ToPositionForShoot() line 28634
// 结构与 toPositionN 同（四象限差速），常量不同：sameSpeed 上限 100(N=90)；无 N 的
// dist<30 减速，改为 dist<20 时按球移动方向缩放。坐标系：新版收世界系；老版内部自做
// y=180-y/θ=2π-θ 翻转(其自身约定，已确认)，逐字复现(同 toPositionN)。
// 【桩化】球速补偿(ballCharacter.velocity)与球位历史(oldBallPt)无源→球静止桩化，
// 前两个特殊分支恒不触发，恒走 else(下限35)；待接入 BallForecast/ballHist 恢复。
void toPositionForShoot(const Pose2D& robot, Vec2 directionPt,
                        int flag, double sameSpeed,
                        WheelVelocity& out) {
    if (sameSpeed >= 100.0) sameSpeed = 100.0;   // 原 28638-28641
    const double vemax = 110.0;                  // 原 28644

    double rx  = robot.x;
    double ry  = 180.0 - robot.y;
    double rth = normalizeAngle2PI(2.0 * PI - robot.theta);   // 原 28649-28653
    double tx  = directionPt.x;
    double ty  = 180.0 - directionPt.y;

    double Dx = tx - rx;
    double Dy = ty - ry;
    double dist = std::sqrt(Dx * Dx + Dy * Dy);              // 原 28655-28658

    if (dist < 20.0) {                                       // 原 28660
        const double ballVelocity = 0.0;                     // 桩：ballCharacter.velocity
        const double qiusubi = 42.0;                         // 原 4443
        const bool ballMovingRight = false;                  // 桩：oldBallPt
        const bool ballMovingLeft  = false;                  // 桩：oldBallPt
        if (flag == 1 && ballMovingRight) {                  // 原 28663-28668
            sameSpeed = sameSpeed * dist / 20.0;
            if (sameSpeed < 30.0 + ballVelocity * qiusubi)
                sameSpeed = 30.0 + ballVelocity * qiusubi;
        } else if (flag == 0 && ballMovingLeft) {            // 原 28669-28674
            sameSpeed = sameSpeed * dist / 20.0 + ballVelocity * qiusubi;
        } else {                                             // 原 28675-28680
            sameSpeed = sameSpeed * dist / 20.0;
            if (sameSpeed < 35.0) sameSpeed = 35.0;
        }
    }

    const double kp4new = 15.0;                              // 原 28683
    double Anglerb2target = normalizeAngle2PI(std::atan2(Dy, Dx));
    double disiredAngle = normalizeAngle2PI(Anglerb2target);
    double Angle_e = normalizeAngle2PI(disiredAngle - rth);
    const double a = PI * 0.4;
    const double limitation = 100.0;
    const double ka = sameSpeed;
    auto Limit = [](double v, double lim) { return v > lim ? lim : (v < -lim ? -lim : v); };

    double speed_e = 0.0, L = 0.0, R = 0.0;
    if (Angle_e <= PI / 2) {
        speed_e = Limit(kp4new * Angle_e, limitation);
        sameSpeed = (a - std::fabs(Angle_e) > 0) ? ka * (a - std::fabs(Angle_e)) / a : 0.0;
        L = sameSpeed + speed_e / 2;  R = sameSpeed - speed_e / 2;
    } else if (Angle_e <= PI) {
        speed_e = Limit(kp4new * (PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(PI - Angle_e) > 0) ? ka * (a - std::fabs(PI - Angle_e)) / a : 0.0;
        L = -(sameSpeed + speed_e / 2);  R = -(sameSpeed - speed_e / 2);
    } else if (Angle_e < 3 * PI / 2) {
        speed_e = Limit(kp4new * (Angle_e - PI), limitation);
        sameSpeed = (a - std::fabs(Angle_e - PI) > 0) ? ka * (a - std::fabs(Angle_e - PI)) / a : 0.0;
        L = -(sameSpeed - speed_e / 2);  R = -(sameSpeed + speed_e / 2);
    } else {
        speed_e = Limit(kp4new * (2 * PI - Angle_e), limitation);
        sameSpeed = (a - std::fabs(2 * PI - Angle_e) > 0) ? ka * (a - std::fabs(2 * PI - Angle_e)) / a : 0.0;
        L = sameSpeed - speed_e / 2;  R = sameSpeed + speed_e / 2;
    }
    if (L >  vemax) { L =  vemax; R = L - std::fabs(speed_e); }
    if (L < -vemax) { L = -vemax; R = L + std::fabs(speed_e); }
    if (R < -vemax) { R = -vemax; L = R + std::fabs(speed_e); }
    if (R >  vemax) { R =  vemax; L = R - std::fabs(speed_e); }
    out.left = L;  out.right = R;
}

// ═══════════════════════════════════════════════════════════════
//  动作后朝向修正 — 移植自 CDecisionMakingx::AdaptAngle() (line 24969)
// ═══════════════════════════════════════════════════════════════
///
/// 原版在 20+ 处 charInterpret case 的尾部调用，确保射门/传球后
/// 机器人朝向合理（方便后续移动和视觉识别）。
///
/// 逻辑极简：
///   angleFlag==0 → 对齐到最近的垂直方向 (Pi/2 或 3Pi/2)
///   angleFlag!=0 → 对齐到最近的水平方向 (0 或 Pi)
///
/// 依赖 turnToAnglePD 的最短路径旋转能力。

void adaptAngle(const Pose2D& robot, int angleFlag, WheelVelocity& out) {
    double theta = normalizeAngle2PI(robot.theta);

    if (angleFlag == 0) {
        // ── 垂直对齐 ──
        if (theta < PI)
            turnToAnglePD(robot, PI / 2.0, out);      // 上半圆 → Pi/2
        else
            turnToAnglePD(robot, 3.0 * PI / 2.0, out); // 下半圆 → 3Pi/2
    } else {
        // ── 水平对齐 ──
        if (theta < 3.0 * PI / 2.0 && theta > PI / 2.0)
            turnToAnglePD(robot, PI, out);  // 左侧半圆 → Pi
        else
            turnToAnglePD(robot, 0.0, out);   // 右侧半圆 → 0
    }
}

// ═══════════════════════════════════════════════════════════════
//  CS 版曲线接近扩展（本批次移植）
// ═══════════════════════════════════════════════════════════════

namespace {
// 忠实移植 CS_ToptAngle (DecisionMakingx.cpp line 30865)。
// 仅被 csToPositionToAngle 三号区近端调用，作为 file-local 静态辅助。
// 桩化：ballVelocity(球速)、qiusubi 取具名常量；ball 由调用方传入。
void csToptAngle(const Pose2D& robot, Vec2 target, Vec2 directionPt,
                 double /*samespeed 老版进函数即被覆盖*/, Vec2 ball,
                 double ballVelocity, WheelVelocity& out) {
    constexpr double qiusubi = 42.0;   // 老版 qiusubi=42
    double samespeed = 50;             // line 30873 老版无条件置 50
    double kp4new = 15.0;
    double vemax  = 110;

    Vec2 cs_robot{robot.x, robot.y};
    Vec2 cs_middlePt{(robot.x + target.x)/2, (robot.y + target.y)/2};
    Vec2 cs_tempt, cs_circlePt;

    LineEquation line_b2d = geo::lineFromTwoPoints(target, directionPt);
    LineEquation line_b2r = geo::lineFromTwoPoints(target, cs_robot);
    LineEquation line_m2c = geo::perpendicularLine(cs_middlePt, line_b2r, cs_tempt);
    LineEquation line_b2c = geo::perpendicularLine(target, line_b2d, cs_tempt);

    double disiredAngle;
    if (!geo::lineLineIntersection(line_m2c, line_b2c, cs_circlePt)) {  // 老版 ==-1
        disiredAngle = std::atan2(target.y - robot.y, target.x - robot.x);
        disiredAngle = normalizeAngle2PI(disiredAngle);
    } else {
        if (robot.y != cs_circlePt.y)
            disiredAngle = std::atan((cs_circlePt.x - robot.x)/(robot.y - cs_circlePt.y));
        else
            disiredAngle = PI/2;
        if (disiredAngle < 0) disiredAngle += PI;   // 转换成 [0,Pi]
        if (line_b2d.b != 0.0) {                     // NaN 护栏
            if (robot.y > (-line_b2d.a*robot.x - line_b2d.c)/line_b2d.b) {
                if (robot.x < cs_circlePt.x) disiredAngle += PI;
            } else {
                if (robot.x > cs_circlePt.x) disiredAngle += PI;
            }
        }
    }

    double speed_e, la = 0.5*PI, ka = samespeed;
    if (geo::distance(robot.position(), target) < 30 && target.x - robot.x > 5)
        ka = ka*geo::distance(robot.position(), target)/30;
    else
        ka = samespeed;

    if (ka < ballVelocity*qiusubi + 5) ka = ballVelocity*qiusubi + 5;

    // 加上对球运动方向的预测（桩化后 ballVelocity=0 → 该分支不进入）
    if (ballVelocity > 0.4) {
        double d_BallVelAngle = normalizeAngle2PI(0.0);   // 桩：ballCharacter.angle
        double k1 = ballVelocity*24*std::cos(d_BallVelAngle) + ka*std::cos(disiredAngle);
        double k2 = ballVelocity*24*std::sin(d_BallVelAngle) + ka*std::sin(disiredAngle);
        disiredAngle = normalizeAngle2PI(std::atan2(k2, k1));
        ka = std::sqrt(k1*k1 + k2*k2);
        if (ka > 90) ka = 90;
    }

    double robotangle = normalizeAngle2PI(robot.theta);
    double Angle_e = normalizeAngle2PI(robotangle - disiredAngle);

    if (Angle_e <= PI/2) {
        speed_e = kp4new*Angle_e;
        samespeed = (std::fabs(Angle_e) > la) ? 0 : ka*(la - std::fabs(Angle_e))/la;
        out.left  = samespeed + speed_e/2;
        out.right = samespeed - speed_e/2;
    } else if (Angle_e <= PI) {
        speed_e = kp4new*(PI - Angle_e);
        samespeed = (std::fabs(PI - Angle_e) > la) ? 0 : ka*(la - std::fabs(PI - Angle_e))/la;
        out.left  = samespeed + speed_e/2;
        out.right = samespeed - speed_e/2;
        out.left  = -out.left;
        out.right = -out.right;
    } else if (Angle_e < 3*PI/2) {
        speed_e = kp4new*(Angle_e - PI);
        samespeed = (std::fabs(Angle_e - PI) > la) ? 0 : ka*(la - std::fabs(Angle_e - PI))/la;
        out.left  = samespeed - speed_e/2;
        out.right = samespeed + speed_e/2;
        out.left  = -out.left;
        out.right = -out.right;
    } else {
        speed_e = kp4new*(2*PI - Angle_e);
        samespeed = (std::fabs(2*PI - Angle_e) > la) ? 0 : ka*(la - std::fabs(2*PI - Angle_e))/la;
        out.left  = samespeed - speed_e/2;
        out.right = samespeed + speed_e/2;
    }

    if (out.left > vemax)  { out.left  = vemax;  out.right = out.left  - std::fabs(speed_e); }
    if (out.left < -vemax) { out.left  = -vemax; out.right = out.left  + std::fabs(speed_e); }
    if (out.right < -vemax){ out.right = -vemax; out.left  = out.right + std::fabs(speed_e); }
    if (out.right > vemax) { out.right = vemax;  out.left  = out.right - std::fabs(speed_e); }
}
} // anonymous namespace

// 忠实移植 CS_ToPositiontoAngle (DecisionMakingx.cpp line 30824)。
// 签名映射：robot* → const Pose2D&, dbPOINT → Vec2；老版体内用全局 ball，
// 此处提为入参 ball；返回 int 照旧。
// 桩化：
//   * ballVelocity(球速) 恒 0（老版 15+qiusubi*ballCharacter.velocity → 15）。
//   * AvoidALLRobots(...) 全部桩化：需 teammates/opponents 上下文，
//     叶子运动签名不含，暂略——待接入（不改变前一步 ToPositionPD 的位控）。
int csToPositionToAngle(const Pose2D& robot, Vec2 target, Vec2 directionPt,
                        double sameSpeed, Vec2 ball, WheelVelocity& out) {
    constexpr double qiusubi = 42.0;
    const double ballVelocity = 0.0;   // 桩：ballCharacter.velocity，待接入
    double samespeed = sameSpeed;
    if (samespeed >= 90) samespeed = 90;                     // line 30828

    Vec2 cs_tempt, cs_pt1, cs_pt2;
    Circle cs_circle1;
    LineEquation line_b2d = geo::lineFromTwoPoints(target, directionPt);
    LineEquation line_b2c = geo::perpendicularLine(target, line_b2d, cs_tempt);
    cs_circle1 = {target.x, target.y, 18};
    geo::lineCircleIntersection(line_b2c, cs_circle1, cs_pt1, cs_pt2);

    double theta = normalizeAngle2PI(std::atan2(target.y - directionPt.y, target.x - directionPt.x));
    double dx = robot.x - target.x, dy = robot.y - target.y;
    double dx1 =  dx*std::cos(theta - PI/2) + dy*std::sin(theta - PI/2);
    double dy1 = -dx*std::sin(theta - PI/2) + dy*std::cos(theta - PI/2);

    const double endSp = 15 + qiusubi*ballVelocity;   // 桩化后 = 15

    if (dy1 <= 0.57735*dx1 && dy1 <= -0.57735*dx1) {        // ═══ 一号区 ═══
        if (line_b2d.b == 0.0) return 1;                    // NaN 护栏
        if (robot.y < (-line_b2d.a*robot.x - line_b2d.c)/line_b2d.b) {  // 直线下
            if (cs_pt1.y < cs_pt2.y) {
                if (geo::distance(robot.position(), cs_pt1) > 35)
                    toPositionPD(robot, cs_pt1, 75, endSp, out);
                else
                    toPositionPD(robot, cs_pt1, 60, endSp, out);
                // AvoidALLRobots(cs_pt1,50) 桩化——待接入
            } else {
                toPositionPD(robot, cs_pt2, 60, endSp, out);
                // AvoidALLRobots(cs_pt2,60) 桩化——待接入
            }
        } else {                                            // 直线上
            if (cs_pt1.y > cs_pt2.y) {
                if (geo::distance(robot.position(), cs_pt1) > 35)
                    toPositionPD(robot, cs_pt1, 75, endSp, out);
                else
                    toPositionPD(robot, cs_pt1, 60, endSp, out);
                // AvoidALLRobots(cs_pt1,60) 桩化——待接入
            } else {
                if (geo::distance(robot.position(), cs_pt2) > 35)
                    toPositionPD(robot, cs_pt2, 75, endSp, out);
                else
                    toPositionPD(robot, cs_pt2, 60, endSp, out);
                // AvoidALLRobots(cs_pt2,60) 桩化——待接入
            }
        }
    } else if (dy1 <= 0.57735*dx1 || dy1 <= -0.57735*dx1) { // ═══ 二号区 ═══
        cs_circle1 = {ball.x, ball.y, 12};
        geo::lineCircleIntersection(line_b2d, cs_circle1, cs_pt1, cs_pt2);
        if (cs_pt1.x < cs_pt2.x) {
            toPositionPD(robot, cs_pt1, 60, endSp, out);
            // AvoidALLRobots(cs_pt1,50) 桩化——待接入
        } else {
            toPositionPD(robot, cs_pt2, 60, endSp, out);
            // AvoidALLRobots(cs_pt2,50) 桩化——待接入
        }
    } else {                                                // ═══ 三号区 ═══
        Vec2 cs_robot{robot.x, robot.y};
        if (geo::distance(target, cs_robot) > 35) {         // 远端跑圆切点
            Circle cs_circle2, cs_circle3;
            Vec2 temptargetPt1, temptargetPt2;
            cs_circle3.x = robot.x;
            cs_circle3.y = robot.y;
            const Vec2* pick = nullptr;
            if (line_b2d.b != 0.0 &&
                robot.y < (-line_b2d.a*robot.x - line_b2d.c)/line_b2d.b) {
                pick = (cs_pt1.y < cs_pt2.y) ? &cs_pt1 : &cs_pt2;
            } else {
                pick = (cs_pt1.y > cs_pt2.y) ? &cs_pt1 : &cs_pt2;
            }
            cs_circle2 = {pick->x, pick->y, 12};
            double d2 = geo::distance(*pick, cs_robot);
            double under = d2*d2 - cs_circle2.r*cs_circle2.r;
            cs_circle3.r = (under > 0) ? std::sqrt(under) : 0;   // NaN 护栏
            geo::circleCircleIntersection(cs_circle2, cs_circle3,
                                          temptargetPt1, temptargetPt2);
            if (temptargetPt1.x < temptargetPt2.x) {
                if (geo::distance(robot.position(), temptargetPt1) > 35)
                    toPositionPD(robot, temptargetPt1, 75, endSp, out);
                else
                    toPositionM(robot, temptargetPt1, 60, out);
                // AvoidALLRobots 桩化——待接入
            } else {
                if (geo::distance(robot.position(), temptargetPt2) > 35)
                    toPositionPD(robot, temptargetPt2, 75, endSp, out);
                else
                    toPositionM(robot, temptargetPt2, 60, out);
                // AvoidALLRobots 桩化——待接入
            }
        } else {
            csToptAngle(robot, target, directionPt, 50, ball, ballVelocity, out);
        }
    }
    return 1;
}

// 忠实移植 CS_ToPosition68 (DecisionMakingx.cpp line 34600)。
// 签名映射：robot* → const Pose2D&, ball/directionpt → Vec2；返回 int 照旧。
int csToPosition68(const Pose2D& robot, Vec2 ball, Vec2 directionPt,
                   double sameSpeed, int ifEndProcess, WheelVelocity& out) {
    (void)ifEndProcess;   // 老版 IfEndprocess 入参在函数体内未使用
    double samespeed = sameSpeed;
    if (samespeed >= 80) samespeed = 80;                     // line 34603

    Vec2 cs_tempt, cs_pt1, cs_pt2;
    Circle cs_circle1;
    LineEquation line_b2d = geo::lineFromTwoPoints(directionPt, ball);
    Vec2 midpt{(directionPt.x + ball.x)/2, (directionPt.y + ball.y)/2};
    LineEquation line_b2c = geo::perpendicularLine(midpt, line_b2d, cs_tempt);
    cs_circle1 = {midpt.x, midpt.y, 20};
    geo::lineCircleIntersection(line_b2c, cs_circle1, cs_pt1, cs_pt2);

    double theta = normalizeAngle2PI(std::atan2(directionPt.y - ball.y, directionPt.x - ball.x));
    double dx = robot.x - midpt.x, dy = robot.y - midpt.y;
    double dx1 =  dx*std::cos(theta - PI/2) + dy*std::sin(theta - PI/2);
    double dy1 = -dx*std::sin(theta - PI/2) + dy*std::cos(theta - PI/2);

    if (dy1 <= 0.57735*dx1 && dy1 <= -0.57735*dx1) {        // 一号区
        if (line_b2d.b == 0.0) { toPositionPD(robot, directionPt, 70, 0, out); return 1; }
        if (robot.y < (-line_b2d.a*robot.x - line_b2d.c)/line_b2d.b) {
            if (cs_pt1.y < cs_pt2.y) {
                toPositionPDChampionNew(robot, cs_pt1, 60, out);
                avoidBall(robot, ball, cs_pt1, out);
            } else {
                toPositionPDChampionNew(robot, cs_pt2, 60, out);
                avoidBall(robot, ball, cs_pt2, out);
            }
        } else {
            if (cs_pt1.y > cs_pt2.y) {
                toPositionPDChampionNew(robot, cs_pt1, 60, out);
                avoidBall(robot, ball, cs_pt1, out);
            } else {
                toPositionPDChampionNew(robot, cs_pt2, 60, out);
                avoidBall(robot, ball, cs_pt1, out);   // 照搬老版：此处传 cs_pt1
            }
        }
    } else {
        toPositionPD(robot, directionPt, 70, 0, out);
    }
    return 1;
}

} // namespace fira::strategy
