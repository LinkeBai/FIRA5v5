// DecisionMakingx.h: interface for the CDecisionMakingx class.
//
//////////////////////////////////////////////////////////////////////

#if !defined(AFX_DECISIONMAKINGX_H__E1F060A5_484F_4338_B877_7B533844419F__INCLUDED_)
#define AFX_DECISIONMAKINGX_H__E1F060A5_484F_4338_B877_7B533844419F__INCLUDED_

#pragma once

#include "globe.h"
#include "geometry.h"
#include "defines.h"
#include <vector>
class CDecisionMakingx  
{
public:

	CDecisionMakingx();
	virtual ~CDecisionMakingx();

	DecisionParamter m_decisionparamter;
	double  SolveRadius(dbPOINT Target);
	//计算直线和球门的交点
	double GetCrossPtWithGLLine( );
	double GetCrossPtWithGLLine(double x);
	int CS_CurveShootfball(int	IfEndprocess, dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT fball,dbPOINT	directionpt, /*double	samespeed,*/ dbLRWheelVelocity	*pSpeed,int hitwall);
	int New_QuickCurve2zone(dbROBOTPOSTURE *robot, ballInformation ball, dbLRWheelVelocity *pSpeed);
	//预测球的位置
	int ToPositionPDchampionnew(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double end_speed,dbLRWheelVelocity* pLRWheelVelocity);
	BallInformation ForcastBall(BallInformation ball, int step);
	//预测球的运动直线、方向和速度
	int forcastball(dbPOINT *pPoint,FORCASTBALL *pBall);
	int forcastball14(dbPOINT *pPoint,FORCASTBALL *pBall);
	int forcastball_long(FORCASTBALL* pBall);
	int forcastball_long(FORCASTBALL* pBall,char mode, int time);
	int forcastball_long2(FORCASTBALL* pBall, char mode, int time, std::vector<dbPOINT> *p);
	std::vector<dbPOINT> bezier1(dbPOINT p0, dbPOINT p1, int num);
	std::vector<dbPOINT> bezier2(dbPOINT p0, dbPOINT p1, dbPOINT p2, int num);
	std::vector<dbPOINT> bezier3(dbPOINT p0, dbPOINT p1, dbPOINT p2, dbPOINT p3, int num);
	std::vector<dbPOINT> bezier(dbPOINT p0, std::vector<dbPOINT>* p, dbPOINT p1, int num);
	int hitwallCS_CurveShoot(int	IfEndprocess, dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT fball,dbPOINT	directionpt,dbPOINT  realdirectionpt, /*double	samespeed,*/ dbLRWheelVelocity	*pSpeed,int hitwall);

	//计算中分点
	dbPOINT GetMidPoint(dbROBOTPOSTURE* pRobotInford, BallInformation ball,double deta_y);
	dbPOINT GetMidPoint(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbPOINT shoot_target,double deta_y);

//基本动作函数类
	double m_Front;
	AngleParameter m_AngleParameter;
	int ToPositionN(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	int ToPositionM(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	int CS_Endshoot(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed);
    int CS_ToPosition68(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed);
    int ToPositionPDlimit(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double same_speed, double end_speed,dbLRWheelVelocity* pLRWheelVelocity);
protected:
	int Circle(double CircleRadius, double RefVelocity, dbLRWheelVelocity* pWheelVelocity);
	int Circle2point(dbROBOTPOSTURE* pRobot, dbPOINT Center, double Radius, double SameSpeed, dbLRWheelVelocity* pLRWheelVelocity);
	int CirclePassTarget(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double SameSpeed,int clockwise,dbLRWheelVelocity* pLRWheelVelocity);
	int Turn(double dbVelocity,int clock,dbLRWheelVelocity *pSpeed);//1#
	int TurnTo(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT target,/*int wNo,*/int Vbase,dbLRWheelVelocity *pSpeed);
	int TurnToPointPD(dbROBOTPOSTURE *pRobot,dbPOINT Point,int clock,dbLRWheelVelocity *pSpeed);//2#	
	int TurnToAnglePD(dbROBOTPOSTURE *pRobot,double dbAngle,int clock,dbLRWheelVelocity *pSpeed);//3#
	int s_TurnToAnglePD(dbROBOTPOSTURE *pRobot,double dbAngle,dbLRWheelVelocity *pSpeed);//3#
	int MoveOnAngle(dbROBOTPOSTURE *pRobot,double Angle,double speed,dbLRWheelVelocity *pSpeed);//4#
	int s_MoveOnAngle(dbROBOTPOSTURE *pRobot,double Angle,double speed,dbLRWheelVelocity *pSpeed);//4#

void Position( dbROBOTPOSTURE *robot, double x, double y,dbLRWheelVelocity* pLRWheelVelocity );

	MoveParameter m_MoveParameter;
	//以余弦曲线到定点
	int Move2Pt(dbROBOTPOSTURE* pRobot,dbPOINT Target,dbLRWheelVelocity* pWheelVelocity);//5#
	//以余弦曲线且按给定的速度到定点
	int Move2Pt(dbROBOTPOSTURE* pRobot,dbPOINT Target,double speed,dbLRWheelVelocity* pLRWheelVelocity);//7#
	int ToPositionPD(dbROBOTPOSTURE* pRobot,dbPOINT Target,double same_speed,double end_speed,dbLRWheelVelocity* pLRWheelVelocity);//8#
	int position(dbROBOTPOSTURE* pRobot,dbPOINT Target,dbLRWheelVelocity* pLRWheelVelocity);//8#
	int ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball,dbPOINT directionpt, double samespeed, int IfEndprocess,dbLRWheelVelocity* pSpeed);
    int ToPositionNPTC(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed);
	int ToPositionPDGoal(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double startspeed,double endspeed,dbLRWheelVelocity* pLRWheelVelocity);
    int ToPositionPDGoal1(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double startspeed,double endspeed,dbLRWheelVelocity* pLRWheelVelocity);
	//技术动作集合
	//避开给定障碍点
	int CS_ToPositionN1(dbROBOTPOSTURE *robot, dbPOINT directionpt, dbPOINT Obstacle, int TurnFlag, double TurnRadius, double samespeed, dbLRWheelVelocity *pSpeed);
	//避开球
	int AvoidBall(dbROBOTPOSTURE* robot,dbPOINT ball, dbPOINT pt, dbLRWheelVelocity* pSpeed);
	int pro_AvoidBall(dbROBOTPOSTURE* robot, dbPOINT ball, dbPOINT pt, dbLRWheelVelocity* pSpeed);
	//避开对方球员
	int CS_ToPositionN(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed);
	//曲线射门
	int CS_CurveShoot(int IfEndprocess,dbROBOTPOSTURE* robot, ballInformation ball,dbPOINT directionpt, double samespeed,dbLRWheelVelocity* pSpeed);
	//追球射门
	int CS_ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball,dbPOINT directionpt, /*double samespeed,*/ int IfEndprocess,dbLRWheelVelocity* pSpeed);
	int CS_ToPositionNewfyp(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, /*double samespeed,*/ int IfEndprocess, dbLRWheelVelocity *pSpeed);

	int FG_ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball,dbPOINT directionpt, double samespeed, int IfEndprocess,dbLRWheelVelocity* pSpeed);
    double oldGetCharPerformance(int no,
											RobotInford myRobot, 
											dbPOINT ball, 
											dbPOINT dpt);
	//防止撞射手
	int AvoidSelfShooter(dbROBOTPOSTURE *robot,ballInformation ball, dbLRWheelVelocity *pSpeed);
	//防止自己队员相撞
	int AvoidSelfBump(dbROBOTPOSTURE *robot,dbPOINT directionpt,int flag, dbLRWheelVelocity *pSpeed);
	//防止碰撞边界
	int AvoidBound(dbROBOTPOSTURE *pRobot,dbLRWheelVelocity *pSpeed);
	//边界球处理
	int BoundProcess(dbROBOTPOSTURE *pRobot, BallInformation Ball,int field,dbLRWheelVelocity *pSpeed);
	//防守
	int Defence(dbROBOTPOSTURE *pRobot,BallInformation ball,dbLRWheelVelocity *pSpeed);
	int AttackAction(dbROBOTPOSTURE *pRobot,BallInformation ball,dbLRWheelVelocity *pSpeed);
	//射门
	int Vect_MidShootts(dbROBOTPOSTURE pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed);
	int Vect_MidShoot2(dbROBOTPOSTURE pRobotInford, BallInformation &ball,dbPOINT shoot_target,int endP,dbLRWheelVelocity *pSpeed);
	//末端处理
	int EndProcess(int i,dbROBOTPOSTURE *pRobot,dbPOINT shoot_target,dbPOINT ballPt,dbLRWheelVelocity *pSpeed);
	int FG_EndProcess(int i,dbROBOTPOSTURE *pRobot,dbPOINT shoot_target,dbPOINT ballPt,dbLRWheelVelocity *pSpeed);
	int EndProcessN(int i,dbROBOTPOSTURE *pRobot,dbPOINT shoot_target,dbPOINT ballPt,dbLRWheelVelocity *pSpeed);

	dbPOINT GetAvoidPoint(dbROBOTPOSTURE robot, dbPOINT DirectionPt/*,  RobotInford* pOpponentRobots*/);
    //防止1区碰球
	int onezonehitball(dbROBOTPOSTURE *pRobot,dbPOINT	ballPt,dbLRWheelVelocity *pSpeed);
	int onezonehitballfyp(dbROBOTPOSTURE *pRobot,dbPOINT	ballPt,dbLRWheelVelocity *pSpeed,dbPOINT cs_pt);

//组合动作集合	
	void RobotReturn2Pt();//归位	
	void LefPenaltyOnly();//点球大战
	void FreeBallKick();//争球	
	void PenaltyOrFree_Kick(int nFlag);//点球或者任意球	
	void LefGoalKick();//门球



////////////////////////////////////////////////////xue/////////
public:
//	int					cstime;
	int					char18No;
	int					char19No;
	int					zsg_time;
	int					step;
	double              moca,moca1;
	double				 mocadizeng[100],disdizeng[100],mc[100];
	int                 shootsign3;
	int					readyflag;
	int                 zhuangqiangshijian;
	int                 cs_x;//鼠标点击响应点
	int                 cs_y;//鼠标点击响应点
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
	BOOL				IsStart,randomNo;
	dbPOINT             ballrecord[7];
    double              endprocessV;
    int                 showballad;
    float             secondpt;
    float             secondpt1;

    int                 charrobot;
    float               robotY1;
    
	float               showtarget;
	float               showtarget1;
	float               showtarget2;
    
	DEGame				dmDEG;
	int                  pfmi;
	double               pfmj;
	double				dizeng;
	double				zhichong[50];
    double               charPerformancescore00[285];//评分资料
	double               charPerformancescore010[285];//评分资料
	double               charPerformancescore020[285];//评分资料
	double               charPerformancescore030[285];//评分资料
	double               charPerformancescore040[285];//评分资料
	double               charPerformancescore050[285];//评分资料
	double               charPerformancescore060[285];//评分资料
	double               charPerformancescore070[285];//评分资料
	double               charPerformancescore080[285];//评分资料
	double               charPerformancescore090[285];//评分资料
	double               charPerformancescore100[285];//评分资料
	double               charPerformancescore1010[285];//评分资料
	double               charPerformancescore1020[285];//评分资料
	double               charPerformancescore1030[285];//评分资料
	double               charPerformancescore1040[285];//评分资料
	double               charPerformancescore1050[285];//评分资料
	double               charPerformancescore1060[285];//评分资料
	double               charPerformancescore1070[285];//评分资料
	double               charPerformancescore1080[285];//评分资料
	double               charPerformancescore1090[285];//评分资料
	double               charPerformancescore200[285];//评分资料
	double               charPerformancescore2010[285];//评分资料
	double               charPerformancescore2020[285];//评分资料
	double               charPerformancescore2030[285];//评分资料
	double               charPerformancescore2040[285];//评分资料
	double               charPerformancescore2050[285];//评分资料
	double               charPerformancescore2060[285];//评分资料
	double               charPerformancescore2070[285];//评分资料
	double               charPerformancescore2080[285];//评分资料
	double               charPerformancescore2090[285];//评分资料
	double               charPerformancescore300[285];//评分资料
	double               charPerformancescore3010[285];//评分资料
	double               charPerformancescore3020[285];//评分资料
	double               charPerformancescore3030[285];//评分资料
	double               charPerformancescore3040[285];//评分资料
	double               charPerformancescore3050[285];//评分资料
	double               charPerformancescore3060[285];//评分资料
	double               charPerformancescore3070[285];//评分资料
	double               charPerformancescore3080[285];//评分资料
	double               charPerformancescore3090[285];//评分资料
	double               charPerformancescore400[285];//评分资料
	double               charPerformancescore4010[285];//评分资料
	double               charPerformancescore4020[285];//评分资料
	double               charPerformancescore4030[285];//评分资料
	double               charPerformancescore4040[285];//评分资料
	double               charPerformancescore4050[285];//评分资料
	double               charPerformancescore4060[285];//评分资料
	double               charPerformancescore4070[285];//评分资料
	double               charPerformancescore4080[285];//评分资料
	double               charPerformancescore4090[285];//评分资料
	double               charPerformancescore500[285];//评分资料
	double               charPerformancescore5010[285];//评分资料
	double               charPerformancescore5020[285];//评分资料
	double               charPerformancescore5030[285];//评分资料
	double               charPerformancescore5040[285];//评分资料
	double               charPerformancescore5050[285];//评分资料
	double               charPerformancescore5060[285];//评分资料
	double               charPerformancescore5070[285];//评分资料
	double               charPerformancescore5080[285];//评分资料
	double               charPerformancescore5090[285];//评分资料
	double               charPerformancescore600[285];//评分资料
	double               charPerformancescore6010[285];//评分资料
	double               charPerformancescore6020[285];//评分资料
	double               charPerformancescore6030[285];//评分资料
	double               charPerformancescore6040[285];//评分资料
	double               charPerformancescore6050[285];//评分资料
	double               charPerformancescore6060[285];//评分资料
	double               charPerformancescore6070[285];//评分资料
	double               charPerformancescore6080[285];//评分资料
	double               charPerformancescore6090[285];//评分资料
	double               charPerformancescore700[285];//评分资料
	double               charPerformancescore7010[285];//评分资料
	double               charPerformancescore7020[285];//评分资料
	double               charPerformancescore7030[285];//评分资料
	double               charPerformancescore7040[285];//评分资料
	double               charPerformancescore7050[285];//评分资料
	double               charPerformancescore7060[285];//评分资料
	double               charPerformancescore7070[285];//评分资料
	double               charPerformancescore7080[285];//评分资料
	double               charPerformancescore7090[285];//评分资料
	double               charPerformancescore800[285];//评分资料
	double               charPerformancescore8010[285];//评分资料
	double               charPerformancescore8020[285];//评分资料
	double               charPerformancescore8030[285];//评分资料
	double               charPerformancescore8040[285];//评分资料
	double               charPerformancescore8050[285];//评分资料
	double               charPerformancescore8060[285];//评分资料
	double               charPerformancescore8070[285];//评分资料
	double               charPerformancescore8080[285];//评分资料
	double               charPerformancescore8090[285];//评分资料
	double               charPerformancescore900[285];//评分资料
	double               charPerformancescore9010[285];//评分资料
	double               charPerformancescore9020[285];//评分资料
	double               charPerformancescore9030[285];//评分资料
	double               charPerformancescore9040[285];//评分资料
	double               charPerformancescore9050[285];//评分资料
	double               charPerformancescore9060[285];//评分资料
	double               charPerformancescore9070[285];//评分资料
	double               charPerformancescore9080[285];//评分资料
	double               charPerformancescore9090[285];//评分资料
	double               charPerformancescore1000[285];//评分资料
	double               charPerformancescore10010[285];//评分资料
	double               charPerformancescore10020[285];//评分资料
	double               charPerformancescore10030[285];//评分资料
	double               charPerformancescore10040[285];//评分资料
	double               charPerformancescore10050[285];//评分资料
	double               charPerformancescore10060[285];//评分资料
	double               charPerformancescore10070[285];//评分资料
	double               charPerformancescore10080[285];//评分资料
	double               charPerformancescore10090[285];//评分资料
	double               charPerformancescore1100[285];//评分资料
	double               charPerformancescore11010[285];//评分资料
	double               charPerformancescore11020[285];//评分资料
	double               charPerformancescore11030[285];//评分资料
	double               charPerformancescore11040[285];//评分资料
	double               charPerformancescore11050[285];//评分资料
	double               charPerformancescore11060[285];//评分资料
	double               charPerformancescore11070[285];//评分资料
	double               charPerformancescore11080[285];//评分资料
	double               charPerformancescore11090[285];//评分资料
	double               charPerformancescore1200[285];//评分资料
	double               charPerformancescore12010[285];//评分资料
	double               charPerformancescore12020[285];//评分资料
	double               charPerformancescore12030[285];//评分资料
	double               charPerformancescore12040[285];//评分资料
	double               charPerformancescore12050[285];//评分资料
	double               charPerformancescore12060[285];//评分资料
	double               charPerformancescore12070[285];//评分资料
	double               charPerformancescore12080[285];//评分资料
	double               charPerformancescore12090[285];//评分资料
	double               charPerformancescore1300[285];//评分资料
	double               charPerformancescore13010[285];//评分资料
	double               charPerformancescore13020[285];//评分资料
	double               charPerformancescore13030[285];//评分资料
	double               charPerformancescore13040[285];//评分资料
	double               charPerformancescore13050[285];//评分资料
	double               charPerformancescore13060[285];//评分资料
	double               charPerformancescore13070[285];//评分资料
	double               charPerformancescore13080[285];//评分资料
	double               charPerformancescore13090[285];//评分资料
	double               charPerformancescore1400[285];//评分资料
	double               charPerformancescore14010[285];//评分资料
	double               charPerformancescore14020[285];//评分资料
	double               charPerformancescore14030[285];//评分资料
	double               charPerformancescore14040[285];//评分资料
	double               charPerformancescore14050[285];//评分资料
	double               charPerformancescore14060[285];//评分资料
	double               charPerformancescore14070[285];//评分资料
	double               charPerformancescore14080[285];//评分资料
	double               charPerformancescore14090[285];//评分资料
	double               charPerformancescore1500[285];//评分资料
	double               charPerformancescore15010[285];//评分资料
	double               charPerformancescore15020[285];//评分资料
	double               charPerformancescore15030[285];//评分资料
	double               charPerformancescore15040[285];//评分资料
	double               charPerformancescore15050[285];//评分资料
	double               charPerformancescore15060[285];//评分资料
	double               charPerformancescore15070[285];//评分资料
	double               charPerformancescore15080[285];//评分资料
	double               charPerformancescore15090[285];//评分资料
	double               charPerformancescore1600[285];//评分资料
	double               charPerformancescore16010[285];//评分资料
	double               charPerformancescore16020[285];//评分资料
	double               charPerformancescore16030[285];//评分资料
	double               charPerformancescore16040[285];//评分资料
	double               charPerformancescore16050[285];//评分资料
	double               charPerformancescore16060[285];//评分资料
	double               charPerformancescore16070[285];//评分资料
	double               charPerformancescore16080[285];//评分资料
	double               charPerformancescore16090[285];//评分资料
	double               charPerformancescore1700[285];//评分资料
	double               charPerformancescore17010[285];//评分资料
	double               charPerformancescore17020[285];//评分资料
	double               charPerformancescore17030[285];//评分资料
	double               charPerformancescore17040[285];//评分资料
	double               charPerformancescore17050[285];//评分资料
	double               charPerformancescore17060[285];//评分资料
	double               charPerformancescore17070[285];//评分资料
	double               charPerformancescore17080[285];//评分资料
	double               charPerformancescore17090[285];//评分资料
	int					currentResult[12],oldResult[12];//按照机器人顺序排列时对应的角色排列
	int					currentOrder[12],oldOrder[12];//按照角色顺序排列时对应的机器人排列
	int					robotCharacter[12];
	int					currentForm[12],oldForm[12];//队形	尚未初始化
	int					dmformNo,dmbfNo;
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
	dbPOINT endprocessrobot;
	
	//各种系数
	int  yanchi;
	double anglexishuA;
	double anglexishuC;
	double v_xishu;
	double End_vxishu;
	double qiusubi;
	dbLRWheelVelocity	rbV[12];
	dbLRWheelVelocity	oldrbV[12];
	double	perfRecord[12],oldperfRecord[12];
	int	effecChar[100];
	double sudu;
	int     width;
	int     Pdistance;
	double     vx;

	int		robot2,robot68;
	int		flag68to2;
	
	int     m_chgCharacter;
////////////////调试变量////
	char	isLorQ;
	dbPOINT	Robo_p0;
	int		flag_pro;
	int		flag_pro_ok;
	FORCASTBALL pro_ball0, pro_ball1;
	int		repro_count;//修正次数极限
	int		repro_ok;//是否允许修正
	BOOL	isXknock, isYknock;
	int		knock_num;
	int		z_time;
	int		jilunum;
	int		timelimit;
	std::vector<dbPOINT> P_line;//记录碰撞点
	std::vector<dbPOINT> B_line;//记录规划曲线
	dbPOINT pro_Pwall[3] = { {0, 0}, {0, 0}, {0, 0} };//进行预测碰撞点<最多预测三个,实际使用上只考虑两个>

	int     kl;
	int		cstime;
	dbPOINT xishupt1;
	dbPOINT xishupt2;
	int		testmark;
	int     singlecarno;
	int     choosecharno;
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
	double TNpara(int i,RobotInford myrobot,dbPOINT ball,dbPOINT goal,double dist,double angle);
	int swL;
public:	
	int		GetBoundDefenceNo(dbPOINT ballPt);
	int		GetAreaNo(BallInformation ball);
	void    fullback(dbROBOTPOSTURE* pROBOTPOSTURE,dbLRWheelVelocity* pLRWheelVelocity);
	dbPOINT PredictBall(int x);
	dbPOINT filter(dbPOINT ball,int i);
	double  filter(double ball,int i);
protected:
	double Limit(double value,double limitation);
	int	GoalieAction2(dbROBOTPOSTURE* pRobotInford,int x, BallInformation ball,dbLRWheelVelocity *pSpeed);
	int GoalieAction(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed);
	int GoaliePtc(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed);
	int GoaliePtc1(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed);
	int GoaliePtc2(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed);
	void MidActAndDefend(dbROBOTPOSTURE* pRobotInford,BallInformation ball,dbLRWheelVelocity *pSpeed);
    void AdaptAngle(dbROBOTPOSTURE* pRobotInford,dbLRWheelVelocity *pSpeed,int angleFlag);
    int  GetChgCharacter(BallInformation ball,int curCharacter);
	//void avoidball(int robotNo,dbLRWheelVelocity *rbV)
	int GoalKeeperx(RobotInford myRobot,dbPOINT ballPt,dbLRWheelVelocity* pSpeed);
	double GetCharPerformance(int no,RobotInford myRobot,dbPOINT ball,dbPOINT dpt);
	int		taskDecompose(int areaNo);
	void	formInterpret(int formNo);
	void	charAllot();
	double	charPerformance(int charNo, RobotInford* pRobot,int robotNO);
	int		GetBestRobot(double Performance[12], int charNo);
	void	robotManager();
	void	actProcess();
    void    bestManager();
	//角色解释函数
	void	charInterpret(int robotNo,int charNo, dbLRWheelVelocity* rbV);

	//角色函数集合
	//守门
	int GoalieAction1(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed);//12
	//避障到定点
	int AvoidPt2Pt(dbROBOTPOSTURE* pRobotInford, dbPOINT &obsPt, dbPOINT &target,dbLRWheelVelocity *pSpeed);//10
	//射门
	int Vect_MidShoot(dbROBOTPOSTURE* pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed);//11
	int Vect_MidShoot1(dbROBOTPOSTURE pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed);
	//扫球
	int ClearBall(dbROBOTPOSTURE *pRobot,ballInformation ball ,dbLRWheelVelocity *pSpeed);//8
	//带球至对方球门
	int		DribleBall(dbROBOTPOSTURE *pRobot,ballInformation ball ,dbLRWheelVelocity *pSpeed);
	int		ptWait(RobotInford charRobot,dbPOINT pt,dbPOINT ball,dbLRWheelVelocity &rbV);
	int		ParallelDefence(RobotInford charRobot,dbPOINT ball,double x,double y,dbLRWheelVelocity &rbV);
	int		PushBallofBound(RobotInford charRobot,dbPOINT ball,dbLRWheelVelocity &rbV);
	BOOL	IsAcute(RobotInford rb,dbPOINT ball,dbPOINT directPt);
	double	Getpt2ptAngle(dbPOINT pt1,dbPOINT pt2);
	int		GetBoundAreaNo(dbPOINT pt);
	int		BoundPushBall(RobotInford charRobot,dbPOINT ballPt,dbLRWheelVelocity &rbV);
	int		BoundDefence(RobotInford charRobot,dbPOINT ballPt,int boundNo,double x,double y,dbLRWheelVelocity &rbV);
	int		AvoidHitWall(dbROBOTPOSTURE *pRobot, dbPOINT ball, int wallNo, dbLRWheelVelocity &pSpeed);
	//////////////////////xue//////////////////////
	/////////////////////////////////////////////////
	//初始化函数
public:	
	int AvoidShooter(dbROBOTPOSTURE *pRobot,dbPOINT *tempt);
	int Flag_Bound;
	int EndProcess_Forhit_mid(int i, dbROBOTPOSTURE *pRobot, dbPOINT shoot_target, dbPOINT ballPt, dbLRWheelVelocity *pSpeed);
	int ToPositionPDchampion(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double RobotV, double end_speed,dbLRWheelVelocity* pLRWheelVelocity);
	int New_QuickCurve(dbROBOTPOSTURE *robot, ballInformation ball, dbLRWheelVelocity *pSpeed);
	int AvoidALLRobotsM(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, double endspeed, dbLRWheelVelocity *pSpeed);
	double distError;
	float robotY2;
	int ToPositionPD1(dbROBOTPOSTURE *pROBOTPOSTURE, dbPOINT Target, double same_speed, double end_speed, dbLRWheelVelocity *pLRWheelVelocity);
	double cn_2Points_a_equalPoint(dbPOINT A, dbPOINT B, double a, dbPOINT C);
	double cn_2PointPerpendLine(dbPOINT A, dbPOINT B, LINEFORMULATION *pResult, dbPOINT *pPointCross);
	int QuickCurve(dbROBOTPOSTURE *robot, ballInformation ball, dbLRWheelVelocity *pSpeed);
	int New_toPosition(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed);
	double cn_PointToLineDistance(dbPOINT A, LINEFORMULATION *Line, double d);
	int new_style_r;

	int New_EndProcess(int	i,dbROBOTPOSTURE *pRobot,dbPOINT	shoot_target,dbPOINT ballPt,dbLRWheelVelocity  *pSpeed);
	int New_EndProcessLC(int	i,dbROBOTPOSTURE *pRobot,dbPOINT	shoot_target,dbPOINT ballPt,dbLRWheelVelocity  *pSpeed);
	int New_EndProcess68(dbROBOTPOSTURE *pRobot,dbPOINT	shoot_target,dbPOINT ballPt,dbLRWheelVelocity  *pSpeed);

	int Flag_run;
	int ToCatchBall(dbROBOTPOSTURE *robot, ballInformation ball, int IfEndprocess, dbLRWheelVelocity *pSpeed);
	int choosebestpt(dbROBOTPOSTURE pRobotInford,BallInformation  &ball, dbPOINT  *pt);
	int Aoidenterbiddenzone(dbPOINT robotpt,CRect rect,int i,dbPOINT *pt);
	int AoidenterbiddenzoneLC(dbPOINT robotpt,CRect rect,int i,dbPOINT *pt);
	int Outofforbiddenzonezq(dbPOINT robotpt,CRect rect,int i,int sign,dbPOINT target,int *j,dbPOINT *pt);	
	int AvoidSelfDeal(dbROBOTPOSTURE *robot, double samespeed, dbLRWheelVelocity *pSpeed);
	double vv;
	int forcaseball_zq(dbPOINT *pPoint,FORCASTBALL *pBall);
	int CS_ToPositionNew2(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed);
	int CS_ToptAngle(dbROBOTPOSTURE *robot, dbPOINT target, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed);
	int CS_ToPositiontoAngle(dbROBOTPOSTURE *robot, dbPOINT target, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed);

	int forcastball_14(dbPOINT *pPoint,FORCASTBALL *pBall);
	int GetWarInformation(CRect rect,dbPOINT *car,int &num,bool kind);
	int CS_ToPositionNew1(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed);
	int AvoidALLRobots(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed);
	int AvoidSelfRobots(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed);
	int AvoidSelfRobotsM(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed);

	int AvoidOpponentRobots(dbROBOTPOSTURE *robot, dbPOINT directionpt,double samespeed, dbLRWheelVelocity *pSpeed);
	int OutOfForbbidenZone(RobotInford robot, dbPOINT &pt);
	
	int CS_ClearBall(dbROBOTPOSTURE *pRobot,ballInformation ball ,dbLRWheelVelocity *pSpeed);
	int ToPositionForShoot(dbROBOTPOSTURE* robot,dbPOINT directionpt, int Flag, double samespeed, dbLRWheelVelocity* pSpeed);
	void InitDEG(DEGame DEG);
	void Initialize();
	//决策入口
	void Startx(RobotInford dmRobot[11],RobotInford OppRobot[11]);
	//各项赛事
	//MIROSOT
	void MiroSot_DecisionMaking();
	//信息预处理
	void preProcess();
	void preProcess14();
    void preProcesszq();
};
#endif // !defined(AFX_DECISIONMAKINGX_H__E1F060A5_484F_4338_B877_7B533844419F__INCLUDED_)
