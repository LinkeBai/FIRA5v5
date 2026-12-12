/// @file oldref_decision.cpp
/// @brief 旧版决策函数黄金参照 — 手写桩 prelude + 自动抽取函数体
/// 抽取行号见 extract.sh。成员变量全部改为文件级变量, 由 setState() 写入。
#include "oldref_decision.hpp"
#include <cmath>
#include <cstddef>

namespace olddec {

// ───── 旧版宏/类型桩 (Defines.h / Globe.h) ─────
#define Pi 3.14159265358979323846
#define wallright 220.0
#define walltop   180.0
#define NUMBER2   3
#define NUMBERLAX 35
#define NUMBERLAY 35
typedef int BOOL;
#ifndef TRUE
#define TRUE 1
#define FALSE 0
#endif
typedef dbPOINT BallInformation;
struct FORCASTBALL { Formulation Formu; double angle; double velocity; dbPOINT proBall; };
struct DEGame { int DEGameMode, DEStartMode, DEStartState, DEDQDirect; };
#define NormalStart 0
#define PenaltyKick 1
#define GoalKick    2
#define FreeKick    3
#define FreeBall    4
#define Attack      0

// ───── 旧版成员 → 文件级变量 ─────
static dbPOINT     ball;
static dbPOINT     oldBallPt[16];
static RobotInford Robot[12];
static RobotInford OpponentRobot[12];
static int         oldResult[12];
static int         EndProcessFlag = 0;
static float       secondpt1 = 0;
static FORCASTBALL ballCharacter{};
static int         iWarningFlag = 1;
static int         defendmount = 1;
static int         m_chgCharacter = 0;
static int         ROBOTAMOUNT = 5;
static int         currentForm[12], currentOrder[12], currentResult[12];
static double      perfRecord[12];
static int         dmformNo = 0;
static int         IsStart = 0, timer = 0, starttimer = 0, startflag_1 = 0;
static DEGame      dmDEG{};
static int         pfmi;      // 打分表初始化循环变量(旧版成员)
static double      pfmj;

// ───── 旧版 Geometry.cpp 帮手(逐字对应) ─────
static double cn_AngleTrim2PI(double theta)
{
    double cn_pi = acos(-1);
    if (theta < -100000000000 || theta > 1000000) theta = 0;
    while (theta >= 2 * cn_pi) theta -= 2 * Pi;
    while (theta < 0) theta += 2 * Pi;
    return theta;
}
static double distRobot2Pt(RobotInford robot, dbPOINT point)
{
    return sqrt((robot.x - point.x) * (robot.x - point.x) + (robot.y - point.y) * (robot.y - point.y));
}
static int StdLineForm(dbPOINT P1, dbPOINT P2, Formulation* FormuParam)
{
    FormuParam->a = P2.y - P1.y;
    FormuParam->b = P1.x - P2.x;
    FormuParam->c = P2.x * P1.y - P1.x * P2.y;
    return 0;
}
static int cn_2LinesCrossPoint(Formulation* Line1, Formulation* Line2, dbPOINT* Result)
{
    double dt = Line1->a * Line2->b - Line2->a * Line1->b;
    if (dt == 0) return -1;
    if (Result != NULL) {
        Result->x = (Line1->b * Line2->c - Line2->b * Line1->c) / dt;
        Result->y = (Line1->c * Line2->a - Line2->c * Line1->a) / dt;
    }
    return 1;
}
static double cn_LineAngle(dbPOINT A, dbPOINT B)
{
    double cn_pi = acos(-1.0);
    double angle = atan2(B.y - A.y, B.x - A.x);
    if (angle < 0) angle += 2 * cn_pi;
    return angle;
}

// ───── 抽取函数前向声明 ─────
void   initPerfTables();
int    taskDecompose(int areaNo);
void   formInterpret(int formNo);
void   charAllot();
double charPerformance(int charNo, RobotInford* pRobot, int robotNO);
int    GetBestRobot(double Performance[12], int charNo);
int    GetBoundAreaNo(dbPOINT pt);
double Getpt2ptAngle(dbPOINT pt1, dbPOINT pt2);
double GetCharPerformance(int no, RobotInford myRobot, dbPOINT ball, dbPOINT dpt);
int    GetChgCharacter(BallInformation ball, int curCharacter);

// ───── 自动抽取的旧版函数体(勿手改) ─────
#include "oldref_decision_extracted.inc"

// ───── 对外包装 ─────
void init() { initPerfTables(); }

void setState(const State& s)
{
    ball = s.ball;
    for (int i = 0; i < 16; ++i) oldBallPt[i] = s.oldBallPt[i];
    for (int i = 0; i < 12; ++i) { Robot[i] = {0,0,0}; OpponentRobot[i] = {0,0,0}; }
    for (int i = 1; i <= 5; ++i) { Robot[i] = s.Robot[i]; OpponentRobot[i] = s.OpponentRobot[i]; }
    for (int i = 0; i < 12; ++i) oldResult[i] = s.oldResult[i];
    EndProcessFlag = s.EndProcessFlag;
    secondpt1 = s.secondpt1;
    ballCharacter.Formu = s.ballFormu;
    ballCharacter.velocity = s.ballVelocity;
    iWarningFlag = s.iWarningFlag;
    defendmount = s.defendmount;
    m_chgCharacter = s.m_chgCharacter;
    IsStart = s.IsStart; timer = s.timer; starttimer = s.starttimer; startflag_1 = s.startflag_1;
    dmDEG.DEGameMode = s.DEGameMode; dmDEG.DEStartMode = s.DEStartMode;
    dmDEG.DEStartState = s.DEStartState; dmDEG.DEDQDirect = s.DEDQDirect;
    for (int i = 0; i < 12; ++i) { currentForm[i] = 0; currentOrder[i] = 0; currentResult[i] = 0; perfRecord[i] = 0; }
    dmformNo = 0;
}

int run_taskDecompose(int areaNo)
{
    taskDecompose(areaNo);
    return dmformNo;
}
void run_formInterpret(int formNo, int out_currentForm[6])
{
    formInterpret(formNo);
    for (int i = 1; i <= 5; ++i) out_currentForm[i] = currentForm[i];
}
void run_charAllot(int currentForm_in[6], int out_currentOrder[6])
{
    for (int i = 1; i <= 5; ++i) currentForm[i] = currentForm_in[i];
    charAllot();
    for (int i = 1; i <= 5; ++i) out_currentOrder[i] = currentOrder[i];
}
double run_charPerformance(int charNo, RobotInford* pRobot, int robotNO)
{
    return charPerformance(charNo, pRobot, robotNO);
}

} // namespace olddec
