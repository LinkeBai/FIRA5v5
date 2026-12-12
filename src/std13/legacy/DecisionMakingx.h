#pragma once
// DecisionMakingx.h: interface for the CDecisionMakingx class.
//
//////////////////////////////////////////////////////////////////////

#if !defined(AFX_DECISIONMAKINGX_H__E1F060A5_484F_4338_B877_7B533844419F__INCLUDED_)
#define AFX_DECISIONMAKINGX_H__E1F060A5_484F_4338_B877_7B533844419F__INCLUDED_

#if _MSC_VER > 1000
#pragma once
#endif // _MSC_VER > 1000

#include "../ShotApproach.hpp"
#include "../TransitionGuide.hpp"
#include "globe.h"
#include "geometry.h"
#include "defines.h"
#include <iostream>
#include <cmath>
#include <vector>
#include <algorithm>
#include <limits>
#include <chrono>
#include <thread>
#include <map>
using namespace std;

class CDecisionMakingx
{
public:
    std::map<std::string,double> m_audit;
    std::string m_auditReason;
    bool m_controlFixes=false;
    bool m_isolatedPositionHistory=true;
    bool m_original1425Shot=false;
    int choosebestpt_1425(dbROBOTPOSTURE robot, BallInformation& ball, dbPOINT* goal, dbPOINT* prep);
    int Vect_MidShoot1_1425(dbROBOTPOSTURE robot, BallInformation& ball, dbLRWheelVelocity* speed);
    int CS_ToPositionNew_1425(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double speed, int end, dbLRWheelVelocity* wheels, dbPOINT pt);

	CDecisionMakingx();
	virtual ~CDecisionMakingx();

	DecisionParamter m_decisionparamter;


	//预测球的位置
	BallInformation ForcastBall(BallInformation ball, int step);
	//预测球的运动直线、方向和速度
	int forcastball(dbPOINT* pPoint, FORCASTBALL* pBall);
	int forcastball14(dbPOINT* pPoint, FORCASTBALL* pBall);
	//计算两点之间的欧式距离
	double calculateDistance(const dbPOINT& p1, const dbPOINT& p2);
	//TSP 求解最短路径
	vector<int> findOptimalOrder(const dbPOINT points[], int n);

	//基本动作函数类
	double m_Front;
	AngleParameter m_AngleParameter;
	int ToPositionN(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	

protected:
	int CirclePassTarget(dbROBOTPOSTURE* pROBOTPOSTURE, dbPOINT Target, double SameSpeed, int clockwise, dbLRWheelVelocity* pLRWheelVelocity);
	
	int TurnToAnglePD(dbROBOTPOSTURE* pRobot, double dbAngle, int clock, dbLRWheelVelocity* pSpeed);//3#
	//int MoveOnAngle(dbROBOTPOSTURE* pRobot, double Angle, double speed, dbLRWheelVelocity* pSpeed);//4#
	int TurnToPointPD(dbROBOTPOSTURE* pRobot, dbPOINT Point, int clock, dbLRWheelVelocity* pSpeed);//2#	
	//void CDecisionMakingx::Position(dbROBOTPOSTURE* robot, double x, double y, dbLRWheelVelocity* pLRWheelVelocity);
	int s_TurnToAnglePD(dbROBOTPOSTURE* pRobot, double dbAngle, dbLRWheelVelocity* pSpeed);//3#


	MoveParameter m_MoveParameter;
	//以余弦曲线到定点
	//int Move2Pt(dbROBOTPOSTURE* pRobot, dbPOINT Target, dbLRWheelVelocity* pWheelVelocity);//5#
	//以余弦曲线且按给定的速度到定点
	//int Move2Pt(dbROBOTPOSTURE* pRobot, dbPOINT Target, double speed, dbLRWheelVelocity* pLRWheelVelocity);//7#
	int ToPositionPD(dbROBOTPOSTURE* pRobot, dbPOINT Target, double same_speed, double end_speed, dbLRWheelVelocity* pLRWheelVelocity);//8#
	//int position(dbROBOTPOSTURE* pRobot, dbPOINT Target, dbLRWheelVelocity* pLRWheelVelocity);//8#
	//int ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed);
	//技术动作集合
	//避开给定障碍点
	//int CS_ToPositionN1(dbROBOTPOSTURE* robot, dbPOINT directionpt, dbPOINT Obstacle, int TurnFlag, double TurnRadius, double samespeed, dbLRWheelVelocity* pSpeed);
	//避开球
	int AvoidBall(dbROBOTPOSTURE* robot, dbPOINT ball, dbPOINT pt, dbLRWheelVelocity* pSpeed);
	//避开对方球员
	//int CS_ToPositionN(dbROBOTPOSTURE* robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	//曲线射门
	int CS_CurveShoot(int IfEndprocess, dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	//追球射门
	int CS_ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed, dbPOINT pt);
	int CS_ToPositionNew_M2(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed, dbPOINT pt, dbPOINT goal);

	//防止自己队员相撞
	//int AvoidSelfBump(dbROBOTPOSTURE* robot, dbPOINT directionpt, int flag, dbLRWheelVelocity* pSpeed);
	//防止碰撞边界
	//int AvoidBound(dbROBOTPOSTURE* pRobot, dbLRWheelVelocity* pSpeed);

	//射门
	//int Vect_MidShoot2(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbPOINT shoot_target, int endP, dbLRWheelVelocity* pSpeed);
	//末端处理
	int EndProcess(int i, dbROBOTPOSTURE* pRobot, dbPOINT shoot_target, dbPOINT ballPt, dbLRWheelVelocity* pSpeed);

	//dbPOINT GetAvoidPoint(dbROBOTPOSTURE robot, dbPOINT DirectionPt/*,  RobotInford* pOpponentRobots*/);

	//组合动作集合	
	void RobotReturn2Pt();//归位	

////////////////////////////////////////////////////xue/////////
public:

	int celue1;
	int celue2;
	int shem1;
	int shem2;
	int shem3;
	int tt;
	int calculate_flag;
	int ObjectNo;
	bool IsReady;
	bool IsShootFinished;
	int jss;
	int jss1;
	int bjm;
	int jmm;
	int selectpoint[13] = {0,0,0,0,0,0,0,0,0,0,0,0,0};
	dbPOINT Obstacles_tsp[9];
	int nTspPts = 7;
	int m_flagCircle = 0;
	int m_shootSide = 0;
	double m_positionError = 0; // Per-run PD history, never shared across robots/runs.
	// BEGIN TRANSITION STATE
	bool m_enableTransitions = false;
	bool m_prepareFinalShot = false;
	bool m_rollingShot = false;
	int CS_ToPositionNew_1442(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed, dbPOINT pt);
	double m_controlDt = 1.0/60;
	double m_releaseWindow = 0;
	fira::std13::TransitionGuide m_transition;
	// END TRANSITION STATE
	fira::std13::ShotApproach m_shotApproach;
	int m_cornerWait = 0;
	int m_cornerStable = 0;
	double m_cornerLastHeading = 0;
	bool m_cornerCommitted = false;
	double m_cornerHeading = 0;
	double m_cornerGoalY = 0; // Locked inner-corner target; reset for each run.
	int m_startTurnFrames = 0;
	void PlanRoute13();
	bool TurnFrontToAngle(dbROBOTPOSTURE* pRobot, double dbAngle, dbLRWheelVelocity* pSpeed);
	bool SteerAroundPoint(dbROBOTPOSTURE* robot, dbPOINT c, double r, dbPOINT goal, double speed, dbLRWheelVelocity* pSpeed, bool always = false);
	dbPOINT Anglecalculter[2];
	int clock_line[8] = { 0,0,0,0,0,0,0,0 };
	int clock_line_m3[9] = { 0,0,0,0,0,0,0,0,0 };	// 界面手填的绕向(0=自动)
	int clock_used[9] = { 0,0,0,0,0,0,0,0,0 };	// 实际使用的绕向
	///////
	int Method = 3;
	double SpeedLine = 70;
	double SpeedCircle = 50;
	double SpeedShoot = 70;
	double Changenumber = 1;
	double r2 = 20;
	bool isArriveFlag;
	bool iSCircleFlag;
	bool isFinishShootFlag;
	int FinishNum;
	int chufabanchang;
	int bestOrder1[9]= { 0,0,0,0,0,0,0,0,0 };
	//

	int                 cs_x;//鼠标点击响应点
	int					cs_y;//鼠标点击响应点
	int					g_timeflag;
	int					g_GoalKeeper;
	int					iWarningFlag;//用于判断禁区内小车是否超标
	int					iWarningFlag2;
	int					ForbinCount;
	double				curverecord;
	int					defendmount;
	int					EndProcessFlag;
	int					defendflag;
	int                 charsign;
	int					ROBOTAMOUNT;
	int					timer;
	BOOL				IsStart, randomNo;
	dbPOINT             ballrecord[7];

	int                 showballad;
	float               secondpt;
	float               secondpt1;

	float               showballx;
	float               showbally;
	int                 charrobot;
	int                 charrobotm;
	float               robotY1;

	float               showtarget;
	float               showtarget1;
	float               showtarget2;
	double              distError;

	DEGame				dmDEG;

	int					currentResult[12], oldResult[12];//按照机器人顺序排列时对应的角色排列
	int					currentOrder[12], oldOrder[12];//按照角色顺序排列时对应的机器人排列
	int					robotCharacter[12];
	int					currentForm[12], oldForm[12];//队形	尚未初始化
	int					dmformNo, dmbfNo;
	AccessParameter		chartarget[12];
	RobotInford			Robot[12];
	RobotInford			oldRobot[12];
	RobotInford			OpponentRobot[12];
	RobotInford			oldOpponentRobot[12];
	RobotInford			OpponentGoalKeeper;
	FORCASTBALL         ballCharacter;
	BallInformation		oldBallPt[7];
	BallInformation		oldBallPtv[14];
	BallInformation		oldBallPzq[20];
	BallInformation		ball;
	dbLRWheelVelocity	rbV[12];
	dbLRWheelVelocity	oldrbV[12];
	double	perfRecord[12], oldperfRecord[12];
	int	effecChar[100];
	double sudu;
	int     width;
	int     Pdistance;

	int    m_chgCharacter;
	///////////////////////	
		//开球标志
	int		startflag_1;
	int		startflag_2;
	int		starttimer;
	//界面显示角色内容
//	CString	charac[200];
	BOOL	chartest;
	int		chartestNo;
protected:
	//double TNpara(int i, RobotInford myrobot, dbPOINT ball, dbPOINT goal, double dist, double angle);
	int swL;
public:
	//int		GetBoundDefenceNo(dbPOINT ballPt);
	int		GetAreaNo(BallInformation ball);

	//dbPOINT PredictBall(int x);

protected:
	double Limit(double value, double limitation);
	//void AdaptAngle(dbROBOTPOSTURE* pRobotInford, dbLRWheelVelocity* pSpeed, int angleFlag);
	int  GetChgCharacter(BallInformation ball, int curCharacter);
	//void avoidball(int robotNo,dbLRWheelVelocity *rbV)
	//int GoalKeeperx(RobotInford myRobot, dbPOINT ballPt, dbLRWheelVelocity* pSpeed);
	double GetCharPerformance(int no, RobotInford myRobot, dbPOINT ball, dbPOINT dpt);
	int		taskDecompose(int areaNo);
	void	formInterpret(int formNo);
	void	charAllot();
	double	charPerformance(int charNo, RobotInford* pRobot);
	int		GetBestRobot(double Performance[12], int charNo);
	void	robotManager();
	void	actProcess();
	void    bestManager();
	//角色解释函数
	void	charInterpret(int robotNo, int charNo, dbLRWheelVelocity* rbV);

	//角色函数集合
	//守门
	//int GoalieAction1(dbROBOTPOSTURE* pRobotInford, BallInformation ball, dbLRWheelVelocity* pSpeed);//12
	//避障到定点
	int AvoidPt2Pt(dbROBOTPOSTURE* pRobotInford, dbPOINT& obsPt, dbPOINT& target, dbLRWheelVelocity* pSpeed);//10
	//射门
	int Vect_MidShoot1(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbLRWheelVelocity* pSpeed);
	int Vect_MidShoot1_M2(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbLRWheelVelocity* pSpeed);
	//int		PushBallofBound(RobotInford charRobot, dbPOINT ball, dbLRWheelVelocity& rbV);

	double	Getpt2ptAngle(dbPOINT pt1, dbPOINT pt2);
	int		GetBoundAreaNo(dbPOINT pt);
	//int		BoundPushBall(RobotInford charRobot, dbPOINT ballPt, dbLRWheelVelocity& rbV);
	//////////////////////xue//////////////////////
	/////////////////////////////////////////////////
	//初始化函数
public:

	//int ToPositionNlbj(dbROBOTPOSTURE* robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	int Stoplbj(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed);
	//int final_Shootlbj(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbLRWheelVelocity* pSpeed);
	int Movelbj_2024update(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed);
	int Movelbj_2024(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed);
	int Movelbj(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed);
	int Movelbj_M2(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed);
	int Movelbj_M3(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed);

	bool CirclePassTargetlbj(dbROBOTPOSTURE* robot, dbPOINT Object, dbPOINT Object_Next, int clock, dbLRWheelVelocity* pSpeed);
	bool CirclePassTargetlbj_M2(dbROBOTPOSTURE* robot, dbPOINT Object, dbPOINT Object_Next, int clock, dbLRWheelVelocity* pSpeed);

	int Flag_Bound;
	//int TurnToAnglePD1(dbROBOTPOSTURE* pRobot, double dbAngle, int clock, dbLRWheelVelocity* pSpeed);
	//int TurnToPointPD1(dbROBOTPOSTURE* pRobot, dbPOINT Point, int clock, dbLRWheelVelocity* pSpeed);
	int New_QuickCurve(dbROBOTPOSTURE* robot, ballInformation ball, dbLRWheelVelocity* pSpeed);
	
	int AvoidALLRobotsM(dbROBOTPOSTURE* robot, dbPOINT directionpt, double samespeed, double endspeed, dbLRWheelVelocity* pSpeed);
	int AvoidALLRobots(dbROBOTPOSTURE* robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);


	int ToPositionPD1(dbROBOTPOSTURE* pROBOTPOSTURE, dbPOINT Target, double same_speed, double end_speed, dbLRWheelVelocity* pLRWheelVelocity);
	double cn_2Points_a_equalPoint(dbPOINT A, dbPOINT B, double a, dbPOINT C);
	double cn_2PointPerpendLine(dbPOINT A, dbPOINT B, LINEFORMULATION* pResult, dbPOINT* pPointCross);
	//int QuickCurve(dbROBOTPOSTURE* robot, ballInformation ball, dbLRWheelVelocity* pSpeed);
	int New_toPosition(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed);
	double cn_PointToLineDistance(dbPOINT A, LINEFORMULATION* Line, double d);
	int new_style_r;
	int New_EndProcess(int	i, dbROBOTPOSTURE* pRobot, dbPOINT	shoot_target, dbPOINT ballPt, dbLRWheelVelocity* pSpeed);
	int Flag_run;
	int ToCatchBall(dbROBOTPOSTURE* robot, ballInformation ball, int IfEndprocess, dbLRWheelVelocity* pSpeed);
	int choosebestpt(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbPOINT* pt, dbPOINT* target);
	int choosebestpt_M2(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbPOINT* pt, dbPOINT* target);
	int standard_shoot (dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbPOINT* pt, dbPOINT* target);

	double vv;
	//int forcaseball_zq(dbPOINT* pPoint, FORCASTBALL* pBall);
	//int CS_ToPositionNew2(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed);
	//int CS_ToptAngle(dbROBOTPOSTURE* robot, dbPOINT target, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	//int CS_ToPositiontoAngle(dbROBOTPOSTURE* robot, dbPOINT target, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);

	//int forcastball_14(dbPOINT* pPoint, FORCASTBALL* pBall);
	//int GetWarInformation(CRect rect, dbPOINT* car, int& num, bool kind);
	//int CS_ToPositionNew1(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed);


	//int CS_ClearBall(dbROBOTPOSTURE* pRobot, ballInformation ball, dbLRWheelVelocity* pSpeed);
	//int ToPositionForShoot(dbROBOTPOSTURE* robot, dbPOINT directionpt, int Flag, double samespeed, dbLRWheelVelocity* pSpeed);
	void InitDEG(DEGame DEG);
	void Initialize();
	//决策入口
	void Startx(RobotInford dmRobot[11], RobotInford OppRobot[11]);
	//各项赛事
	//MIROSOT
	void MiroSot_DecisionMaking();
	//正常开球
	//void LefNormalDecision(int nFlag);
	//信息预处理
	void preProcess();
	void preProcess14();
};
#endif // !defined(AFX_DECISIONMAKINGX_H__E1F060A5_484F_4338_B877_7B533844419F__INCLUDED_)
