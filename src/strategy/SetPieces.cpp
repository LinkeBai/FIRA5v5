/// @file SetPieces.cpp
/// @brief 定位球执行 — 点球/任意球/门球/争球处理
/// @date 2026-07-08
///
/// 移植自老版 DecisionMakingx.cpp 的定位球相关函数。
/// 原版函数名：PeneltyOrFreeKick, ReturnToHomePositions, FreeBall,
///           GoalKick, PeneltyOnly。

#include "SetPieces.hpp"
#include "StrategyCommon.hpp"
#include "MotionControl.hpp"
#include "Shooting.hpp"
#include "Avoidance.hpp"
#include "core/Log.hpp"
#include <cmath>
#include <cstdio>

namespace fira::strategy {

// ═══════════════════════════════════════════════════════════════
//  点球 / 任意球
// ═══════════════════════════════════════════════════════════════

void executePenaltyOrFreeKick(const Pose2D& robot, Vec2 ball,
                              StartMode startMode, FieldHalf fieldHalf,
                              WheelVelocity& out) {
    // Position behind the ball, facing the goal
    Vec2 goalCenter = (fieldHalf == FieldHalf::Right)
        ? Vec2{0, CENTER_Y}
        : Vec2{wallright, CENTER_Y};

    Vec2 approachPos = ball;
    // Stand 8 cm behind the ball
    Vec2 ballToGoal = goalCenter - ball;
    if (ballToGoal.length() > 1e-6) {
        approachPos = ball - ballToGoal.normalized() * 8.0;
    }

    double dist = robot.position().distTo(approachPos);
    if (dist > 5.0) {
        toPositionPD(robot, approachPos, 30.0, 10.0, out);
    } else {
        // Align and shoot
        double shootAngle = std::atan2(goalCenter.y - ball.y,
                                       goalCenter.x - ball.x);
        turnToAnglePD(robot, shootAngle, 0, out);
    }
}

// ═══════════════════════════════════════════════════════════════
//  回位（防守阵型）
// ═══════════════════════════════════════════════════════════════

// 老版本 decisiondata[12/32/33][0] 是运行时从 DecisionData.ini 读的可调站位 X。
// 已从陈旭东版 DecisionData.ini 取到实测值（ini 存 ×100，加载时 ×0.01 还原厘米）：
//   [12] = 守门 站位位置 430 → 4.3   (CPropDecision.cpp:345, 段"守门")
//   [32] = 后卫 X站位   2000 → 20.0  (CPropDecision.cpp:471, 段"后卫")
//   [33] = 协防 X站位   2000 → 20.0  (CPropDecision.cpp:489, 段"协防队员")
static constexpr double GK_STATION_X       = 4.3;   // decisiondata[12][0]
static constexpr double DEFENDER_STATION_X = 20.0;  // decisiondata[32][0]
static constexpr double COVER_STATION_X    = 20.0;  // decisiondata[33][0]

// 到位判定：忠实老版 RobotReturn2Pt distError=2.0（DecisionMakingx.cpp:4535）。
// 早前放宽到 5.0 会让车提前 3cm 停下，而老版仍在小幅驱近 → frame_diff 归位段
// car1 分歧 8-10 帧(old 仍驱动/new 已停)。到位后的 s_TurnToAnglePD 死区兜住打转。
static constexpr double HOME_DIST_ERROR = 2.0;

void returnToHomePositions(const std::array<Pose2D, 5>& robots,
                           StartMode startMode, StartState startState,
                           Vec2 ball,
                           const std::array<Vec2, 5>& opponents,
                           std::array<WheelVelocity, 5>& outputs,
                           bool frictionFloor,
                           std::array<bool, 5>* arrivedOut) {
    // 目标点表：pt[i] = (x, y)，theta[i] = 目标朝向（rad）。1-5 号车用 0-4 下标。
    // 逐条对照老版 RobotReturn2Pt() (DecisionMakingx.cpp:4018-4343)。
    Vec2   pt[5];
    double theta[5];
    const bool atk = (startState == StartState::Attack);

    switch (startMode) {
    case StartMode::NormalStart:  // 正常开球 — 原 case NormalStart (4024)
        if (atk) {                // 我方开球 (4027-4048)
            // 开球手站中圈圆心旁(原版 110, 94, 朝向 5.4), 开球时原地转一下把球拨向本方。
            // (2026-07-24 曾左移 10cm 防越线, 结果碰不到球、拨球失效; 2026-09-22 用户令还原)
            pt[0] = {CENTER_X, CENTER_Y + 4.0};  theta[0] = 5.4;
            pt[1] = {CENTER_X - 14.0, CENTER_Y - 5.0};  theta[1] = 0.0;
            pt[2] = {DEFENDER_STATION_X, CENTER_Y + 10.0}; theta[2] = PI / 2;
            pt[3] = {COVER_STATION_X,    CENTER_Y - 10.0}; theta[3] = PI / 2;
            pt[4] = {GK_STATION_X,       CENTER_Y};        theta[4] = PI / 2;
        } else {                  // 对方开球 (4050-4071)
            pt[0] = {80.0, CENTER_Y};  theta[0] = 0.0;
            pt[1] = {50.0, CENTER_Y};  theta[1] = 0.0;
            pt[2] = {DEFENDER_STATION_X, CENTER_Y + 10.0}; theta[2] = PI / 2;
            pt[3] = {COVER_STATION_X,    CENTER_Y - 10.0}; theta[3] = PI / 2;
            pt[4] = {GK_STATION_X,       CENTER_Y};        theta[4] = PI / 2;
        }
        break;

    case StartMode::PenaltyKick:  // 点球 — 原 case PenaltyKick (4074)
        if (!atk) {               // 对方罚点球 (4076-4096)
            pt[0] = {114.0,  50.0};  theta[0] = PI;
            pt[1] = {114.0,  80.0};  theta[1] = PI;
            pt[2] = {114.0, 100.0};  theta[2] = PI;
            pt[3] = {114.0, 130.0};  theta[3] = PI;
            pt[4] = {5.0,   CENTER_Y}; theta[4] = PI / 2;
        } else {                  // 我方罚点球 (4098-4118)
            pt[0] = {175.0, 90.0};   theta[0] = 0.0;
            pt[1] = {100.0, 65.0};   theta[1] = 0.0;
            pt[2] = {100.0, 115.0};  theta[2] = 0.0;
            pt[3] = {20.0,  85.0};   theta[3] = PI / 2;
            pt[4] = {5.0,   CENTER_Y + 5.0}; theta[4] = PI / 2;
        }
        break;

    case StartMode::GoalKick:     // 门球 — 原 case 2 (4122)
        if (!atk) {               // 对方门球 (4124-4144)
            pt[0] = {100.0, 140.0};  theta[0] = 0.0;
            pt[1] = {100.0,  40.0};  theta[1] = 0.0;
            pt[2] = {DEFENDER_STATION_X, 98.0}; theta[2] = PI / 2;
            pt[3] = {COVER_STATION_X,    82.0}; theta[3] = PI / 2;
            pt[4] = {GK_STATION_X,   CENTER_Y}; theta[4] = PI / 2;
        } else {                  // 我方门球 (4146-4167)
            pt[0] = {10.0, 110.0};  theta[0] = PI / 12;
            pt[1] = {10.0, 150.0};  theta[1] = 0.0;
            pt[2] = {20.0,  70.0};  theta[2] = PI / 2;
            pt[3] = {60.0,  75.0};  theta[3] = PI / 2;
            pt[4] = {GK_STATION_X, 60.0}; theta[4] = PI / 2;
        }
        break;

    case StartMode::FreeKick:     // 任意球 — 原 case 3 (4172)，依赖实时球位
        if (!atk) {               // 对方任意球 (4173-4197)
            pt[0] = {ball.x - 22.0, ball.y};  theta[0] = 0.0;
            pt[1] = {ball.x - 22.0, ball.y > 90.0 ? ball.y - 12.0 : ball.y + 12.0}; theta[1] = 0.0;
            pt[2] = {20.0, 100.0};  theta[2] = PI / 2;
            pt[3] = {20.0,  80.0};  theta[3] = PI / 2;
            pt[4] = {5.0,  CENTER_Y}; theta[4] = PI / 2;
        } else {                  // 我方任意球 (4199-4224)
            pt[0] = {ball.x - 15.0, ball.y};  theta[0] = 0.0;
            pt[1] = {ball.x - 22.0, ball.y > 90.0 ? ball.y - 12.0 : ball.y + 12.0}; theta[1] = 0.0;
            pt[2] = {20.0, 100.0};  theta[2] = PI / 2;
            pt[3] = {20.0,  80.0};  theta[3] = PI / 2;
            pt[4] = {5.0,  CENTER_Y}; theta[4] = PI / 2;
        }
        break;

    case StartMode::FreeBall:     // 争球 — 原 case 4 (4229)，按球所在象限分四支
        if (ball.x < CENTER_X && ball.y < CENTER_Y) {          // 左下 (4229-4250)
            pt[0] = {30.0, 30.0};  theta[0] = 0.0;
            pt[1] = {45.0, CENTER_Y};  theta[1] = 3 * PI / 2;
            pt[2] = {DEFENDER_STATION_X, CENTER_Y};        theta[2] = PI / 2;
            pt[3] = {COVER_STATION_X,    CENTER_Y + 12.0}; theta[3] = PI / 2;
            pt[4] = {GK_STATION_X,       CENTER_Y};        theta[4] = PI / 2;
        } else if (ball.x < CENTER_X && ball.y > CENTER_Y) {   // 左上 (4251-4272)
            pt[0] = {30.0, 150.0};  theta[0] = 0.0;
            pt[1] = {45.0, CENTER_Y};  theta[1] = 3 * PI / 2;
            pt[2] = {DEFENDER_STATION_X, CENTER_Y - 12.0}; theta[2] = PI / 2;
            pt[3] = {COVER_STATION_X,    CENTER_Y};        theta[3] = PI / 2;
            pt[4] = {GK_STATION_X,       CENTER_Y};        theta[4] = PI / 2;
        } else if (ball.x > CENTER_X && ball.y < CENTER_Y) {   // 右下 (4273-4294)
            pt[0] = {140.0, 30.0};  theta[0] = 0.0;
            pt[1] = {100.0, CENTER_Y - 30.0};  theta[1] = 0.0;
            pt[2] = {DEFENDER_STATION_X, 75.0}; theta[2] = PI / 2;
            pt[3] = {COVER_STATION_X,    85.0}; theta[3] = PI / 2;
            pt[4] = {GK_STATION_X,   CENTER_Y}; theta[4] = PI / 2;
        } else {                                               // 右上 (4295-4316)
            pt[0] = {140.0, 150.0};  theta[0] = 0.0;
            pt[1] = {100.0, CENTER_Y + 30.0};  theta[1] = 0.0;
            pt[2] = {DEFENDER_STATION_X,  95.0}; theta[2] = PI / 2;
            pt[3] = {COVER_STATION_X,    105.0}; theta[3] = PI / 2;
            pt[4] = {GK_STATION_X,   CENTER_Y};  theta[4] = PI / 2;
        }
        break;

    case StartMode::PenaltyOnly:  // 纯点球走廊阵型 — 原 case 5 (4319-4343)
    default:
        for (int i = 0; i < 5; ++i) {
            pt[i]    = {atk ? 10.0 : 210.0, 110.0 + 12.0 * (i + 1)};
            theta[i] = 0.0;
        }
        break;
    }

    // 导航：忠实旧版 RobotReturn2Pt(DecisionMakingx.cpp:4350-4363) 的比赛用循环——
    //   dist>distError: ToPositionN(60)+AvoidALLRobots(40)+AvoidBall;
    //   else:           s_TurnToAnglePD(到目标朝向)。
    // s_TurnToAnglePD 有角度死区(|err|<AngleError→输出0,0)，到位转到朝向即停，
    // 不会原地打转(此前担忧的"停不下来"被死区兜住)；沿用旧版此分支才能与之逐位一致。
    // 【用户令 2026-07-24·老版完整还原】归位=陈旭东原链路逐字: ToPositionN(60)
    // + AvoidALLRobots(40) + AvoidBall, 到位转向。家点被占改判等新逻辑全部撤除。
    for (int i = 0; i < 5; ++i) {
        if (robots[i].position().distTo(pt[i]) > HOME_DIST_ERROR) {
            toPositionN(robots[i], pt[i], 60.0, outputs[i]);  // 原 ToPositionN(...,60,...)
            // 障碍表须含对方 5 车：老版 AvoidALLRobots 恒读 OpponentRobot[1..5]，
            // 归位路径若被对手挡住(如守门员沿中线左行、对手压在(200,90)/(150,90))
            // 会绕行；此前传 numOpp=0 丢了对手 → car5 直冲不绕(frame_diff 归位段暴露)。
            avoidAllRobots(robots[i], robots, i, opponents, 5, pt[i], 40.0, outputs[i]);
            avoidBall(robots[i], ball, pt[i], outputs[i]);
            // 归位摩擦地板(2026-07-19, 开关见 .hpp): 目标在身后的转身相输出
            // 仅±15量级——真车亚静摩擦原地发抖(实锤车3朝向96↔99°抖数分钟不归位,
            // 反解证实全场任意球位皆复现, 非避障所致)。远未到位却输出羸弱 →
            // 换 minRotSpeed 幅度果断原地转, 保持原差动方向; 对齐后 toPositionN
            // 自然给出大指令驱动相, 地板不再介入。
            if (frictionFloor) {
                double mx = std::max(std::fabs(outputs[i].left), std::fabs(outputs[i].right));
                double dHome = robots[i].position().distTo(pt[i]);
                if (mx <= 1e-6 && dHome > 2.2) {
                    // 精确零输出空窗(2026-07-20 真机实锤: 车3停在距目标3.9cm处
                    // 输出(0,-0), 永远够不到2cm到位线)——toPositionN 近场分支
                    // 存在零输出区。直接 PD 驱动补位, 到位后交回原有转向分支。
                    toPositionPD(robots[i], pt[i], 40.0, 20.0, outputs[i]);
                } else if (mx < 28.0 && mx > 1e-6 && dHome > 2.2) {   // 2.2: 略高于到位阈2.0, 全程护送
                    // 阈值 20→28 / 幅度 24→30(2026-07-24 真机实锤: 归位起步指令
                    // 落在 20-28 亚静摩擦带, 车不动要上手扰动——静摩擦线比
                    // 07-19 标定时更高, 电池/场地垫状态相关)。
                    double net = (outputs[i].left + outputs[i].right) * 0.5;
                    if (std::fabs(net) < 0.5 * mx) {           // 差动占主=转身相(按占比分类)
                        // 旋转主导(转身相): 果断原地转, 保持原差动方向
                        double s = (outputs[i].right >= outputs[i].left) ? 1.0 : -1.0;
                        double w = motionParams().minRotSpeed;   // 40: "克服原地旋转静摩擦"
                        outputs[i].left  = -s * w;
                        outputs[i].right =  s * w;
                    } else {
                        // 平移主导(末端接近相): 保持方向比例整体放大过摩擦线
                        // (闭环实锤: 只救转身不救末端, 车会冻在离目标10cm处)
                        double k = 30.0 / mx;
                        outputs[i].left  *= k;
                        outputs[i].right *= k;
                    }
                }
            }
        } else {
            // 到位：转到归位朝向 theta[i]（原 s_TurnToAnglePD(Robot_pt[i].theta)）。
            // fixWrapDeadzone=true(2026-07-24 复启): "完整还原"曾回落 false, 真机
            // 立即复现老版固有病——死区卷绕误判"没到位", 车2到位后永久小幅左右
            // 摇摆。本修复性质是【让车更早停】(转过头也正确判停), 不发明动作,
            // 符合"宁停不动"原则, 经用户摇摆实锤后单独恢复。
            turnToAnglePD(robots[i], theta[i], outputs[i], true);
        }
    }

    if (arrivedOut)
        for (int i = 0; i < 5; ++i)
            (*arrivedOut)[i] = robots[i].position().distTo(pt[i]) <= HOME_DIST_ERROR;

    // 【已删除·用户令 2026-07-24】归位互让(两车<18cm 远者停车让行): 让行车
    // 干等+移动车被近距避障减速 = "要扰动才动"冻结源头之一。老版(陈旭东)
    // 无此层, 全靠 AvoidALLRobots 绕行, 现场表现更好——归位回归老版链路,
    // 仅保留两个被动修正: 摩擦地板(只放大既有指令过静摩擦线, 不发明动作)、
    // 家点被占就地到位(只提前停车, 不发明动作)。

    // ── 调试日志（每 15 帧写一次）：定位"只有某车动"的根因 ──
    static int dbgFrame = 0;
    if ((dbgFrame++ % 15) == 0) {
        FILE* f = std::fopen("homing_debug.log", "a");
        if (f) {
            std::fprintf(f, "==== frame %d ====\n", dbgFrame);
            for (int i = 0; i < 5; ++i) {
                double d = robots[i].position().distTo(pt[i]);
                std::fprintf(f,
                    "car%d pos(%.1f,%.1f) th=%.0f  target(%.1f,%.1f) dist=%.1f  ->  L=%.1f R=%.1f\n",
                    i + 1, robots[i].x, robots[i].y, robots[i].theta * 57.2958,
                    pt[i].x, pt[i].y, d, outputs[i].left, outputs[i].right);
            }
            std::fclose(f);
        }
        LOGI("STRATEGY", "setpiece homing tick");
    }
}

// ═══════════════════════════════════════════════════════════════
//  争球 / 门球 / 纯点球
// ═══════════════════════════════════════════════════════════════

void executeFreeBall(const Pose2D& robot, Vec2 ball,
                     FieldHalf fieldHalf, WheelVelocity& out) {
    executePenaltyOrFreeKick(robot, ball, StartMode::FreeBall, fieldHalf, out);
}

void executeGoalKick(const Pose2D& robot, Vec2 ball,
                     FieldHalf fieldHalf, WheelVelocity& out) {
    // Kick ball out of goal area
    Vec2 kickTarget = {ball.x + 30.0, ball.y};
    curveShoot(robot, ball, kickTarget, false, out);
}

void executePenaltyOnly(const Pose2D& robot, Vec2 ball,
                        FieldHalf fieldHalf, WheelVelocity& out) {
    // Direct charge at ball with shooting power
    Vec2 goalTarget = selectShootTarget(ball, fieldHalf);
    curveShoot(robot, ball, goalTarget, true, out);
}

} // namespace fira::strategy
