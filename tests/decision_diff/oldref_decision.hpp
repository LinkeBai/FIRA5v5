#pragma once
/// @file oldref_decision.hpp
/// @brief 旧版(陈旭东)决策层函数的"黄金参照"接口。
/// 实现 = 手写桩 prelude + 自动抽取函数体(oldref_decision_extracted.inc)。
/// 所有原成员变量改为文件级可设变量, 通过下面的 setter/state 结构暴露。

namespace olddec {

struct dbPOINT { double x, y; };
struct RobotInford { double x, y, theta; };
struct Formulation { double a, b, c; };

/// 一次性初始化打分表(必须在任何 charPerformance 调用前调用一次)
void init();

/// 可设状态(对应旧版 CDecisionMakingx 成员)
struct State {
    dbPOINT     ball{0, 0};
    dbPOINT     oldBallPt[16]{};         // 旧版球历史, [0]最新
    RobotInford Robot[12]{};             // 我方车, 1..5
    RobotInford OpponentRobot[12]{};     // 对方车, 1..5
    int         oldResult[12]{};         // 上帧各车角色(0=无)
    int         EndProcessFlag = 0;
    float       secondpt1 = 0;
    Formulation ballFormu{0, 0, 0};      // ballCharacter.Formu
    double      ballVelocity = 0;        // ballCharacter.velocity
    int         iWarningFlag = 1;
    int         defendmount = 1;
    int         m_chgCharacter = 0;
    // taskDecompose 用
    int         IsStart = 0, timer = 0, starttimer = 0, startflag_1 = 0;
    int         DEGameMode = 0, DEStartMode = 0, DEStartState = 0, DEDQDirect = 1;
};

void setState(const State& s);   // 写入全部文件级变量

// —— 抽取的旧函数(签名同旧版, 去掉了类前缀) ——
int    run_taskDecompose(int areaNo);        // 返回 dmformNo
void   run_formInterpret(int formNo, int out_currentForm[6]);   // out[1..5]
void   run_charAllot(int currentForm_in[6], int out_currentOrder[6]); // in[1..5], out[1..5]
double run_charPerformance(int charNo, RobotInford* pRobot, int robotNO);

} // namespace olddec
