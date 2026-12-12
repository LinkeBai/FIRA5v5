// DecisionMakingx.cpp: implementation of the CDecisionMakingx class.
//
//在球场上5个顶点摆上对方小车，对方球门前放球,小车依次绕过五个点射门
//可能更改：绕点的顺序与绕点的轨迹（半径）
//////////////////////////////////////////////////////////////////////

#include "pch.h"
#include "stdafx.h"
#include "DecisionMakingx.h"
#include "FIRADlg.h"

#include <iostream>
#include <cstdio>
//////////////////////////////////////////////////////////////////////
// Construction/Destruction
//////////////////////////////////////////////////////////////////////

CDecisionMakingx::CDecisionMakingx()
{
	randomNo = FALSE; // Initialize toggles this flag; initialize before the first read.
	Initialize();//初始化函数
}
CDecisionMakingx::~CDecisionMakingx()
{

}

void CDecisionMakingx::InitDEG(DEGame DEG)
{
	//把控制信息传给决策类
	dmDEG = DEG;
}
void CDecisionMakingx::Startx(RobotInford dmRobot[11], RobotInford OppRobot[11])
{
	OpponentGoalKeeper.x = 150;
	OpponentGoalKeeper.y = 0;
	//把视觉数据传到决策类
	for (int i = 0; i < 11; i++)
	{
		Robot[i + 1].x = dmRobot[i].x;
		Robot[i + 1].y = walltop - dmRobot[i].y;
		Robot[i + 1].theta = dmRobot[i].theta * pi / 180;
		OpponentRobot[i + 1].x = OppRobot[i].x;
		OpponentRobot[i + 1].y = walltop - OppRobot[i].y;
		if (OpponentRobot[i + 1].x > 205 && OpponentRobot[i + 1].x < 225 && OpponentRobot[i + 1].y < 115 && OpponentRobot[i + 1].y>65)
		{
			OpponentGoalKeeper.x = OpponentRobot[i + 1].x;
			OpponentGoalKeeper.y = OpponentRobot[i + 1].y;
		}
	}

	//左右半场转换
	if (dmDEG.DEGameGround == RightArea)
	{
		for (int i = 1; i <= 11; i++)
		{
			Robot[i].x = wallright - Robot[i].x;
			Robot[i].y = walltop - Robot[i].y;
			Robot[i].theta = Robot[i].theta + pi;
			if (Robot[i].theta > 2 * pi) Robot[i].theta -= 2 * pi;
			OpponentRobot[i].x = wallright - OpponentRobot[i].x;
			OpponentRobot[i].y = walltop - OpponentRobot[i].y;
			if (OpponentRobot[i].x > 205 && OpponentRobot[i].x < 225 && OpponentRobot[i].y < 115 && OpponentRobot[i].y>65)
			{
				OpponentGoalKeeper.x = OpponentRobot[i].x;
				OpponentGoalKeeper.y = OpponentRobot[i].y;
			}
		}
	}
	ROBOTAMOUNT = 5;

	/////////////////	
	//int count = 0;
	//for (int i = 1; i <= ROBOTAMOUNT; i++)
	//{
	//	if (Robot[i].x < 30 && Robot[i].y < 125 && Robot[i].y>55)
	//		count += 1;
	//}
	//if (count > 3)
	//	defendmount = 2;
	//else if (count > 2)
	//	defendmount = 1;
	//else
	//	defendmount = 0;

	//if (defendmount == 2)
	//{
	//	iWarningFlag--;
	//	if (iWarningFlag < 0)
	//		iWarningFlag = 0;
	//}
	//else
	//	iWarningFlag = 100;
	///////////////////////////////////////////////////////
	//int count2 = 0;

	//for (int i = 1; i <= ROBOTAMOUNT; i++)
	//{
	//	if (Robot[i].x < 15 && Robot[i].y < 115 && Robot[i].y>65)
	//		count2 += 1;
	//	//if(Robot[i].x<20 && Robot[i].y<115 && Robot[i].y>65)
	//		//count4 += 1;
	//}
	////两
	//if (count2 > 3)
	//	ForbinCount = 2;
	////单
	//else if (count2 > 2)
	//	ForbinCount = 1;
	//else
	//	ForbinCount = 0;

	//if (ForbinCount == 1)
	//{
	//	iWarningFlag2--;
	//	if (iWarningFlag2 < 0)
	//		iWarningFlag2 = 0;
	//}
	//else
	//	iWarningFlag2 = 100;

	/////////////////////////////////////////////////////
	//int count3;
	//count3 = 0;
	//for (int i = 1; i < ROBOTAMOUNT; i++)
	//{
	//	if (Robot[i].x < 30 && Robot[i].x>10 && Robot[i].y < 125 && Robot[i].y>55)
	//		count3 += 1;
	//}
	//if (count3 < 2)
	//{
	//	charrobot = 0;
	//}
	//else
	//{
	//	charrobot = 1;
	//}
	/*	if(count3<=2)
		{
			charrobotm=0;
		}
		else
		{
			charrobotm=1;
		}*/
		//////////////////////////////////////////////////////
	if (m_decisionparamter.nReset)
		RobotReturn2Pt();//归位
	else
		MiroSot_DecisionMaking();//比赛入口
	return;
}

/************************************************************************************
函数名	：MiroSot_DecisionMaking()
创建日期：19/4/2001
作者	：
功能	：MIROSOT比赛入口
***********************************************************************************/
void CDecisionMakingx::MiroSot_DecisionMaking()
{
	int areaNo;
	preProcess14();//信息预处理
	areaNo = GetAreaNo(ball);//得到区域号码
	taskDecompose(areaNo);//把任务分解各个子任务
	formInterpret(dmformNo);//队形解释
	charAllot();//角色分配
	robotManager();//机器人管理
	bestManager(); //优化机器人管理
	actProcess();//动作执行
	return;
}

//归位函数
void CDecisionMakingx::RobotReturn2Pt()
{
	preProcess();//信息预处理
	RobotInford  Robot_pt[6];//表示小车目标位置（期望的位置）
	switch (dmDEG.DEStartMode)
	{
	case NormalStart:	//正常开球
	{

		if (dmDEG.DEStartState == Attack)//我方开球
		{

			Robot_pt[tt].x = 37.5;	//+8;
			Robot_pt[tt].y = CENTER_Y;	//+5;
			Robot_pt[tt].theta = 0;//6*pi/7;	//6/4*pi;

		}
		else			//对方开球
		{
			MessageBox(NULL, "请选择我方开球！", "警告", MB_ICONWARNING);
		}
	}
	break;
	default:
		break;
	}

	for (int i = 1; i <= ROBOTAMOUNT; i++)
	{
		dbPOINT pt[6];
		pt[i].x = Robot_pt[i].x;
		pt[i].y = Robot_pt[i].y;
		if (distRobot2Pt(Robot[i], pt[i]) > distError)
		{
			ToPositionN(&Robot[i], pt[i], 60, &rbV[i]);
			AvoidALLRobots(&Robot[i], pt[i], 40, &rbV[i]);

			AvoidBall(&Robot[i], ball, pt[i], &rbV[i]);
		}
		else
			s_TurnToAnglePD(&Robot[i], Robot_pt[i].theta, &rbV[i]);//Robot[i]为当前小车位置；Robot_pt[i].theta为期望小车在坐标系中的位姿角度

	}
}
//信息预处理（原始：处理7帧数据）
void CDecisionMakingx::preProcess()
{

	int i;
	static int ii = 0;
	ii++;
	for (i = 1; i <= 11; i++)
	{
		if (Robot[i].x == 0 && Robot[i].y == 180.0)
			Robot[i] = oldRobot[i];
	}
	ball.x = Robot[11].x;
	ball.y = Robot[11].y;

	if (ii > 7)ii = 7;
	//记录球的信息
	if (ii == 1)
	{
		for (i = 0; i < 7; i++)    // ???? palce where
		{
			oldBallPt[i].x = ball.x;
			oldBallPt[i].y = ball.y;
		}
	}
	else
	{
		for (i = 0; i < 6; i++)    // ???? palce where
		{
			oldBallPt[i].x = oldBallPt[i + 1].x;
			oldBallPt[i].y = oldBallPt[i + 1].y;
		}
		oldBallPt[i].x = ball.x;
		oldBallPt[i].y = ball.y;
	}
	for (i = 1; i <= 11; i++)
	{
		oldRobot[i] = Robot[i];
	}
	forcastball(oldBallPt, &ballCharacter);
}

//信息预处理函数（处理14帧数据）
void CDecisionMakingx::preProcess14()
{

	int i;
	static int ii = 0;
	ii++;
	for (i = 1; i <= 11; i++)
	{
		if (Robot[i].x == 0 && Robot[i].y == 180.0)
			Robot[i] = oldRobot[i];
	}
	ball.x = Robot[11].x;
	ball.y = Robot[11].y;

	if (ii > 7)ii = 7;
	//记录球的信息
	if (ii == 1)
	{
		for (i = 0; i < 7; i++)    // ???? palce where初始化球的位置和速度
		{
			oldBallPt[i].x = ball.x;
			oldBallPt[i].y = ball.y;
		}
		///////////////////value ball speed///////////////
		for (i = 0; i < 14; i++)
		{
			oldBallPtv[i].x = ball.x;
			oldBallPtv[i].y = ball.y;
		}
		////////////////////////////////
	}
	else//记录球的位置信息
	{
		for (i = 0; i < 6; i++)    // ???? palce where
		{
			oldBallPt[i].x = oldBallPt[i + 1].x;
			oldBallPt[i].y = oldBallPt[i + 1].y;
		}
		oldBallPt[i].x = ball.x;
		oldBallPt[i].y = ball.y;
		///////////value ball speed//////
		for (i = 0; i < 13; i++)
		{
			oldBallPtv[i].x = oldBallPtv[i + 1].x;
			oldBallPtv[i].y = oldBallPtv[i + 1].y;
		}
		oldBallPtv[i].x = ball.x;
		oldBallPtv[i].y = ball.y;
		/////////////////////////////////
	}
	for (i = 1; i <= 11; i++)//记录10帧机器人小车的位置
	{
		oldRobot[i] = Robot[i];
	}
	showballx = (float)ball.x;
	showbally = (float)ball.y;
	forcastball14(oldBallPtv, &ballCharacter);//预测球的轨迹的直线方程  以及  基于得到的直线方程求出的14帧后球的位置
	//forcastball_14(oldBallPtv,&ballCharacter);

////////////////////////////////////////////////////////////////////////
}

//预测球的轨迹的直线方程  以及  基于得到的直线方程求出的14帧后球的位置
int CDecisionMakingx::forcastball14(dbPOINT* pPoint, FORCASTBALL* pBall)
{
	double	aver_x, aver_y;
	double  aver_xy, aver_xx;
	dbPOINT point1, point2;
	Formulation formu1, formu2;
	aver_x = 0; aver_y = 0; aver_xy = 0; aver_xx = 0;

	for (int i = 0; i < m_decisionparamter.numPara; i++)
	{
		aver_x += oldBallPtv[i].x;
		aver_y += oldBallPtv[i].y;
		aver_xy += oldBallPtv[i].x * oldBallPtv[i].y;
		aver_xx += oldBallPtv[i].x * oldBallPtv[i].x;
	}

	aver_x = aver_x / m_decisionparamter.numPara;    aver_y = aver_y / m_decisionparamter.numPara;
	aver_xy = aver_xy / m_decisionparamter.numPara;	aver_xx = aver_xx / m_decisionparamter.numPara;

	double temp;
	temp = aver_xx - aver_x * aver_x;

	pBall->velocity = (double(82.0) / double(51.0)) * (cn_2PointsDist(oldBallPtv[4], oldBallPtv[6]) +
		cn_2PointsDist(oldBallPtv[3], oldBallPtv[5]) +
		cn_2PointsDist(oldBallPtv[2], oldBallPtv[4]) +
		cn_2PointsDist(oldBallPtv[1], oldBallPtv[3]) +
		cn_2PointsDist(oldBallPtv[5], oldBallPtv[7]) +
		cn_2PointsDist(oldBallPtv[7], oldBallPtv[9]) +
		cn_2PointsDist(oldBallPtv[9], oldBallPtv[11]) +
		cn_2PointsDist(oldBallPtv[11], oldBallPtv[13]) +
		cn_2PointsDist(oldBallPtv[6], oldBallPtv[8]) +
		cn_2PointsDist(oldBallPtv[8], oldBallPtv[10]) +
		cn_2PointsDist(oldBallPtv[10], oldBallPtv[12])) / 22;
	//vv=pBall->velocity;
	if (temp == 0)
	{
		pBall->Formu.a = 0.0;
		pBall->Formu.b = 0.0;
		pBall->Formu.c = 0.0;
		return 1;
	}
	pBall->Formu.a = (aver_xy - aver_x * aver_y) / temp;
	pBall->Formu.c = aver_y - pBall->Formu.a * aver_x;
	pBall->Formu.b = -1;
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(*(pPoint + m_decisionparamter.numPara - 1), &(pBall->Formu), &formu1, &point1);
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(*(pPoint), &(pBall->Formu), &formu2, &point2);
	pBall->angle = cn_LineAngle(point2, point1);

	double dx = oldBallPtv[13].x - oldBallPtv[0].x;
	double dy = oldBallPtv[13].y - oldBallPtv[0].y;
	pBall->proBall.x = oldBallPtv[13].x + dx;
	pBall->proBall.y = oldBallPtv[13].y + dy;
	return 1;

}

//预测球的轨迹的直线方程  以及  基于得到的直线方程求出的7帧后球的位置
int CDecisionMakingx::forcastball(dbPOINT* pPoint, FORCASTBALL* pBall)
{
	double	aver_x, aver_y;
	double  aver_xy, aver_xx;
	dbPOINT point1, point2;
	Formulation formu1, formu2;
	aver_x = 0; aver_y = 0; aver_xy = 0; aver_xx = 0;

	for (int i = 0; i < m_decisionparamter.numPara; i++)
	{
		aver_x += oldBallPt[i].x;
		aver_y += oldBallPt[i].y;
		aver_xy += oldBallPt[i].x * oldBallPt[i].y;
		aver_xx += oldBallPt[i].x * oldBallPt[i].x;
	}

	aver_x = aver_x / m_decisionparamter.numPara;    aver_y = aver_y / m_decisionparamter.numPara;
	aver_xy = aver_xy / m_decisionparamter.numPara;	aver_xx = aver_xx / m_decisionparamter.numPara;

	double temp;
	temp = aver_xx - aver_x * aver_x;

	pBall->velocity = (cn_2PointsDist(oldBallPt[4], oldBallPt[6]) + cn_2PointsDist(oldBallPt[3], oldBallPt[5]) + cn_2PointsDist(oldBallPt[2], oldBallPt[4]) + cn_2PointsDist(oldBallPt[1], oldBallPt[3])) / 8;

	if (temp == 0)
	{
		pBall->Formu.a = 0.0;
		pBall->Formu.b = 0.0;
		pBall->Formu.c = 0.0;
		return 1;
	}
	pBall->Formu.a = (aver_xy - aver_x * aver_y) / temp;
	pBall->Formu.c = aver_y - pBall->Formu.a * aver_x;
	pBall->Formu.b = -1;
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(*(pPoint + m_decisionparamter.numPara - 1), &(pBall->Formu), &formu1, &point1);
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(*(pPoint), &(pBall->Formu), &formu2, &point2);
	pBall->angle = cn_LineAngle(point2, point1);

	double dx = oldBallPt[6].x - oldBallPt[0].x;
	double dy = oldBallPt[6].y - oldBallPt[0].y;
	pBall->proBall.x = oldBallPt[6].x + dx;
	pBall->proBall.y = oldBallPt[6].y + dy;
	return 1;
}

//基于球的位置的分区法得到区域号码(32个分区)
int CDecisionMakingx::GetAreaNo(BallInformation ball)
{
	int number;
	double y_co, angle;
	dbPOINT point1, point2;
	Formulation line;
	if (ball.x <= LINE3)
	{
		if (ball.y <= CENTER_Y - goal_y_widthM / 2)
		{
			point1.x = LINE1; point1.y = BOUND1;
			angle = pi - CORNERANGLE;
			cn_PointSlopeLine(point1, angle, &line);//点斜式
			point2.x = BOUND1;
			point2.y = -(line.a * point2.x + line.c) / line.b;
			if (ball.x >= BOUND1 && ball.y >= BOUND1)
				number = 13;
			else if (ball.y <= BOUND1 && ball.x >= LINE1)
				number = 14;
			else if (ball.x <= BOUND1 && ball.y >= point2.y)
			{
				if (ball.y <= CENTER_Y - goal_y_widthL / 2) number = 7;
				else number = 6;
			}
			else number = 8;
			if (number == 13)
			{
				y_co = -(line.c + line.a * ball.x) / line.b;
				if (y_co > ball.y) number = 8;
				point1.x = goal_x_widthM; point1.y = CENTER_Y - goal_y_widthM / 2;
				angle = -BACKANGLE;
				cn_PointSlopeLine(point1, angle, &line);
				y_co = -(line.c + line.a * ball.x) / line.b;
				if (y_co < ball.y) number = 16;
			}
		}
		else if (ball.y <= CENTER_Y)
		{
			if (ball.x <= goal_x_widthM) number = 5;
			else number = 16;
		}
		else if (ball.y <= CENTER_Y + goal_y_widthM / 2)
		{
			if (ball.x <= goal_x_widthM) number = 4;
			else number = 15;
		}
		else
		{
			point1.x = LINE1; point1.y = walltop - BOUND1;
			angle = CORNERANGLE;
			cn_PointSlopeLine(point1, angle, &line);
			point2.x = BOUND1;
			point2.y = -(line.a * point2.x + line.c) / line.b;
			if (ball.x >= BOUND1 && ball.y <= walltop - BOUND1)
				number = 10;
			else if (ball.y >= walltop - BOUND1 && ball.x >= LINE1)
				number = 9;
			else if (ball.x <= BOUND1 && ball.y <= point2.y)
			{
				if (ball.y >= CENTER_Y + goal_y_widthL / 2) number = 2;
				else number = 3;
			}
			else number = 1;
			if (number == 10)
			{
				y_co = -(line.c + line.a * ball.x) / line.b;
				if (y_co < ball.y) number = 1;
				point1.x = goal_x_widthM; point1.y = CENTER_Y + goal_y_widthM / 2;
				angle = BACKANGLE;
				cn_PointSlopeLine(point1, angle, &line);
				y_co = -(line.c + line.a * ball.x) / line.b;
				if (y_co > ball.y) number = 15;
			}
		}
		if (number == 15 && ball.x <= LINE2) number = 11;
		if (number == 16 && ball.x <= LINE2) number = 12;
	}
	else
	{
		point1.x = wallright - goal_x_widthM; point1.y = CENTER_Y - goal_y_widthM / 2;
		angle = FORTHANGLE;
		cn_PointSlopeLine(point1, angle, &line);
		point2.y = BOUND1;
		point2.x = -(line.b * point2.y + line.c) / line.a;
		if (ball.x < point2.x)
		{
			if (ball.y <= BOUND1) number = 21;
			else if (ball.y <= BOUND2) number = 19;//20
			else if (ball.y <= walltop - BOUND2) number = 19;
			else if (ball.y <= walltop - BOUND1) number = 19;//18
			else number = 17;
		}
		else
		{
			if (ball.y <= CENTER_Y - goal_y_widthM / 2)
			{
				y_co = -(line.c + line.a * ball.x) / line.b;
				if (y_co <= ball.y) number = 24;
				else number = 25;
				if (number == 25)
				{
					point1.x = wallright - LINE1; point1.y = BOUND1;
					angle = CORNERANGLE;
					cn_PointSlopeLine(point1, angle, &line);
					point2.x = wallright - BOUND1;
					point2.y = -(line.a * point2.x + line.c) / line.b;
					if (ball.y <= BOUND1 && ball.x <= wallright - LINE1) number = 21;
					else if (ball.x >= wallright - BOUND1 && ball.y >= point2.y) number = 29;
					else
					{
						y_co = -(line.c + line.a * ball.x) / line.b;
						if (y_co >= ball.y) number = 30;
					}
				}
			}
			else if (ball.y <= CENTER_Y + goal_y_widthM / 2)
			{
				if (ball.x >= wallright - goal_x_widthM) number = 28;
				else
				{
					if (ball.y <= CENTER_Y) number = 24;
					else number = 23;
				}
			}
			else
			{
				point1.x = wallright - goal_x_widthM; point1.y = CENTER_Y + goal_y_widthM / 2;
				angle = pi - FORTHANGLE;
				cn_PointSlopeLine(point1, angle, &line);
				point2.y = BOUND1;
				point2.x = -(line.b * point2.y + line.c) / line.a;
				y_co = -(line.c + line.a * ball.x) / line.b;
				if (y_co >= ball.y) number = 23;
				else number = 22;
				if (number == 22)
				{
					point1.x = wallright - LINE1; point1.y = walltop - BOUND1;
					angle = pi - CORNERANGLE;
					cn_PointSlopeLine(point1, angle, &line);
					point2.x = wallright - BOUND1;
					point2.y = -(line.a * point2.x + line.c) / line.b;
					if (ball.y >= walltop - BOUND1 && ball.x <= wallright - LINE1) number = 17;
					else if (ball.x >= wallright - BOUND1 && ball.y <= point2.y) number = 27;
					else
					{
						y_co = -(line.c + line.a * ball.x) / line.b;
						if (y_co <= ball.y) number = 26;
					}
				}
			}
			if (number == 23 || number == 24)
			{
				if (ball.y <= BOUND2) number = 19;//20
				else if (ball.x <= LINE4) number = 19;
				else if (ball.y >= walltop - BOUND2) number = 19;//18
			}
		}
	}
	if (number == 17 && ball.x > CENTER_X)
		number = 31;
	if (number == 21 && ball.x > CENTER_X)
		number = 32;
	showballad = number;
	return number;
}


//任务分解得到队形号码
int CDecisionMakingx::taskDecompose(int areaNo)
{
	dmformNo = areaNo;

	//特殊状态：开球
	int timelimit;
	//（IsStart初始值为1，刚开始进入时肯定是开球状态，经过timelimit贞后才变为非开球状态）
	if (!IsStart)//不是开球则退出任务分解函数
	{
		dmDEG.DEGameMode = NormalStart;
		return 1;
	}
	else
	{
		timer++;
		starttimer++;
	}

	if (dmDEG.DEStartMode == NormalStart)
	{
		timelimit = 30;	//30
		startflag_1 = 100;	//2.0second
	}
	else if (dmDEG.DEStartMode == PenaltyKick && dmDEG.DEStartState != Attack)
		timelimit = 30;
	else if (dmDEG.DEStartMode == PenaltyKick)
		timelimit = 35;//25
	else if (dmDEG.DEStartMode == GoalKick)
		timelimit = 80;
	else
		timelimit = 20;//20

	if (starttimer >= startflag_1)
		starttimer = 0;

	if (timer >= timelimit)
	{
		timer = 0;
		IsStart = 0;
		return 1;
	}
	switch (dmDEG.DEStartMode)
	{
	case NormalStart://正常
	{
		if (dmDEG.DEStartState == Attack)
			dmformNo = 100;//我方
		else
			dmformNo = 101;//对方开球
	}
	break;
	case PenaltyKick://点球
	{
		if (dmDEG.DEStartState == Attack)
			if (timer > 11)//10
				dmformNo = 102;//我方射门直线
			else
			{
				if (dmDEG.DEDQDirect == 0)
					dmformNo = 108;//我方射门右拐弯
				else if (dmDEG.DEDQDirect == 2)
					dmformNo = 109;//我方射门左拐弯
				else
					dmformNo = 102;//我方射门直线
			}
		else
			dmformNo = 103;//对方开球
	}
	break;
	case FreeKick://任意球
	{
		if (dmDEG.DEStartState == Attack)
			dmformNo = 104;//我方
		else
			dmformNo = 105;//对方开球
	}
	break;
	case FreeBall://争球
		dmformNo = 106;
		break;
	case GoalKick://门球
		dmformNo = 107;
		break;
	default:
		dmformNo = 101;
		break;
	}
	//dmformNo = areaNo;
	return 1;
}


//队形解释函数,返回每辆车的队形号
void CDecisionMakingx::formInterpret(int formNo)
{
	BOOL flag_1 = 0;//球向我方运动
	BOOL down = 0;//球在一段运动轨迹中y值降低
	int tempForm[12];

	if (oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
		flag_1 = 1;
	if (oldBallPt[0].y > oldBallPt[3].y && oldBallPt[0].y > oldBallPt[6].y)
		down = 1;
	else if (oldBallPt[0].y < oldBallPt[3].y && oldBallPt[0].y < oldBallPt[6].y)
		down = -1;

	switch (formNo)
	{
	case 1:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 1;
			tempForm[2] = 27;
			tempForm[3] = 20;
			tempForm[4] = 8;
		}
		else//iWarningFlag==1:大禁区内我方小车数量超标（num>3）
		{
			tempForm[1] = 20;//小禁区上垂直挡球
			tempForm[2] = 8;//小禁区下半跟球
			tempForm[4] = 27;//大禁区上垂直挡球
			tempForm[3] = 1;
		}
	}
	break;

	case 2:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 27;
			if (ball.y > 144)
				tempForm[2] = 1;
			else
				tempForm[2] = 29;
			tempForm[3] = 20;
			tempForm[4] = 8;
		}
		else
		{
			tempForm[1] = 20;
			tempForm[2] = 8;
			tempForm[3] = 27;
			if (ball.y > 144)
				tempForm[4] = 1;
			else
				tempForm[4] = 29;


		}
	}
	break;
	case 3:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 27;
			tempForm[2] = 15;
			tempForm[3] = 20;
			tempForm[4] = 8;
		}
		else
		{
			tempForm[1] = 20;
			tempForm[2] = 8;
			tempForm[3] = 27;
			tempForm[4] = 15;
		}
	}
	break;
	case 4:
	{
		if (down == 1)
		{
			tempForm[1] = 8;
			tempForm[2] = 7;
			tempForm[3] = 16;
			tempForm[4] = 15;
		}
		else
		{
			tempForm[1] = 7;
			tempForm[2] = 8;
			tempForm[3] = 15;
			tempForm[4] = 16;
		}
	}
	break;
	case 5:
	{
		if (down == 1)
		{
			tempForm[1] = 8;
			tempForm[2] = 7;
			tempForm[3] = 16;
			tempForm[4] = 15;
		}
		else
		{
			tempForm[1] = 7;
			tempForm[2] = 8;
			tempForm[3] = 15;
			tempForm[4] = 16;
		}
	}
	break;
	case 6:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 16;
			tempForm[2] = 22;
			tempForm[3] = 21;
			tempForm[4] = 7;
		}
		else
		{
			tempForm[1] = 21;
			tempForm[2] = 7;
			tempForm[3] = 16;
			tempForm[4] = 22;
		}
	}
	break;
	case 7:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 22;
			if (ball.y < 36)
				tempForm[2] = 1;
			else
				tempForm[2] = 28;
			tempForm[3] = 21;
			tempForm[4] = 7;
		}
		else
		{
			tempForm[1] = 21;
			tempForm[2] = 7;
			tempForm[3] = 22;
			if (ball.y < 36)
				tempForm[4] = 1;
			else
				tempForm[4] = 28;

		}
	}
	break;
	case 8:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 1;
			tempForm[2] = 22;
			tempForm[3] = 21;
			tempForm[4] = 7;
		}
		else
		{
			tempForm[1] = 21;
			tempForm[2] = 7;
			tempForm[3] = 1;
			tempForm[4] = 22;
		}
	}
	break;
	case 9:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 1;
			tempForm[2] = 27;
			tempForm[3] = 20;
			tempForm[4] = 8;
		}
		else
		{
			tempForm[1] = 20;
			tempForm[2] = 8;
			tempForm[3] = 1;
			tempForm[4] = 27;
		}
	}
	break;
	case 10:
	{
		if (iWarningFlag == 0)
		{
			if (ball.y >= 145)
			{
				tempForm[1] = 3;
				tempForm[2] = 27;
			}
			else
			{
				if (down == 1)
				{
					tempForm[1] = 15;
					tempForm[2] = 27;
				}
				else
				{
					tempForm[1] = 27;
					tempForm[2] = 15;
				}
			}
			tempForm[3] = 20;
			tempForm[4] = 8;
		}
		else//iWarningFlag!=0
		{
			tempForm[1] = 20;
			tempForm[2] = 8;
			if (ball.y >= 145)
			{
				tempForm[3] = 3;
				tempForm[4] = 27;
			}
			else
			{
				if (down == 1)
				{
					tempForm[3] = 15;
					tempForm[4] = 27;
				}
				else
				{
					tempForm[3] = 27;
					tempForm[4] = 15;
				}
			}
		}
	}
	break;
	case 11:
	{
		if (iWarningFlag == 0)
		{
			if (down == 1)
			{
				tempForm[1] = 16;
				tempForm[2] = 15;
				tempForm[3] = 32;
				tempForm[4] = 33;
			}
			else
			{
				tempForm[1] = 15;
				tempForm[2] = 16;
				tempForm[3] = 32;
				tempForm[4] = 33;
			}
		}
		else//iWarningFlag!=0
		{
			if (down == 1)
			{
				tempForm[1] = 32;
				tempForm[2] = 33;
				tempForm[3] = 16;
				tempForm[4] = 15;
			}
			else
			{
				tempForm[1] = 32;
				tempForm[2] = 33;
				tempForm[3] = 15;
				tempForm[4] = 16;
			}
		}
	}
	break;
	case 12:
	{
		if (iWarningFlag == 0)
		{
			if (down == 1)
			{
				tempForm[1] = 16;
				tempForm[2] = 15;
				tempForm[3] = 32;
				tempForm[4] = 33;
			}
			else
			{
				tempForm[1] = 15;
				tempForm[2] = 16;
				tempForm[3] = 32;
				tempForm[4] = 33;
			}
		}
		else//iWarningFlag!=0
		{
			if (down == 1)
			{
				tempForm[1] = 32;
				tempForm[2] = 33;
				tempForm[3] = 16;
				tempForm[4] = 15;
			}
			else
			{
				tempForm[1] = 32;
				tempForm[2] = 33;
				tempForm[3] = 15;
				tempForm[4] = 16;
			}
		}
	}
	break;
	case 13:
	{
		if (iWarningFlag == 0)
		{
			if (ball.y < 35)
			{
				tempForm[1] = 3;
				tempForm[2] = 22;
			}
			else
			{
				if (down == -1)
				{
					tempForm[1] = 16;
					tempForm[2] = 22;
				}
				else
				{
					tempForm[1] = 22;
					tempForm[2] = 16;
				}
			}
			tempForm[3] = 21;
			tempForm[4] = 7;
		}
		else//iWarningFlag!=0
		{
			tempForm[1] = 21;
			tempForm[2] = 7;
			if (ball.y < 35)
			{
				tempForm[3] = 3;
				tempForm[4] = 22;
			}
			else
			{
				if (down == -1)
				{
					tempForm[3] = 16;
					tempForm[4] = 22;
				}
				else
				{
					tempForm[3] = 22;
					tempForm[4] = 16;
				}
			}
		}
	}
	break;
	case 14:
	{
		if (iWarningFlag == 0)
		{
			tempForm[1] = 1;
			tempForm[2] = 22;
			tempForm[3] = 21;
			tempForm[4] = 7;
		}
		else
		{
			tempForm[1] = 21;
			tempForm[2] = 7;
			tempForm[3] = 1;
			tempForm[4] = 22;
		}
	}
	break;
	case 15:
	{
		if (ball.y >= 140)
		{
			tempForm[1] = 20;
			tempForm[2] = 8;
			tempForm[3] = 3;
			tempForm[4] = 5;
		}
		else
		{
			tempForm[1] = 32;
			tempForm[2] = 33;
			if (ball.x < 53)//////??????不知有没有必要这样分
			{
				if (down == 1)
				{
					tempForm[3] = 16;
					tempForm[4] = 15;
				}
				else
				{
					tempForm[3] = 15;
					tempForm[4] = 16;
				}
			}
			else
			{
				tempForm[3] = 3;
				tempForm[4] = 60;
			}
		}
	}
	break;
	case 16:
	{
		if (ball.y <= 40)
		{
			tempForm[1] = 21;
			tempForm[2] = 7;
			tempForm[3] = 3;
			tempForm[4] = 6;//(40,45)45度
		}
		else
		{
			tempForm[1] = 32;
			tempForm[2] = 33;
			if (ball.x < 53)
			{
				if (down == -1)
				{
					tempForm[3] = 15;
					tempForm[4] = 16;
				}
				else
				{
					tempForm[3] = 16;
					tempForm[4] = 15;
				}
			}
			else
			{
				tempForm[3] = 3;
				tempForm[4] = 60;
			}
		}
	}
	break;
	case 17:
	{
		tempForm[1] = 32;
		tempForm[2] = 33;
		tempForm[3] = 1;
		tempForm[4] = 68;
	}
	break;
	case 19:
	{
		if (ball.x < 110)
		{
			tempForm[1] = 32;
			tempForm[2] = 33;
			tempForm[3] = 2;
			tempForm[4] = 68;
		}
		else if (ball.x < 140)
		{
			if (flag_1 == 1)
			{
				tempForm[1] = 32;
				tempForm[2] = 2;
				tempForm[3] = 33;
				tempForm[4] = 68;
			}
			else
			{
				tempForm[1] = 2;
				tempForm[2] = 32;
				tempForm[3] = 68;
				tempForm[4] = 33;
			}
		}
		else //>140
		{
			tempForm[1] = 32;
			tempForm[2] = 2;
			tempForm[3] = 68;
			tempForm[4] = 33;
		}
	}
	break;
	case 21:
	{
		tempForm[1] = 32;
		tempForm[2] = 33;
		tempForm[3] = 1;
		tempForm[4] = 68;
	}
	break;
	case 22:
	{
		tempForm[1] = 2;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 23:
	{
		tempForm[1] = 2;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 24:
	{
		tempForm[1] = 2;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 25:
	{
		tempForm[1] = 2;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 26:
	{
		tempForm[1] = 1;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 27:
	{
		tempForm[1] = 1;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 28:
	{
		tempForm[1] = 2;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 29:
	{
		tempForm[1] = 1;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 30:
	{
		tempForm[1] = 1;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 31:
	{
		tempForm[1] = 32;
		tempForm[2] = 1;
		tempForm[3] = 68;
		tempForm[4] = 33;
	}
	break;
	case 32:
	{
		tempForm[1] = 32;
		tempForm[2] = 1;
		tempForm[3] = 68;
		tempForm[4] = 33;
	}
	break;
	case 100://正常开球我方发球
	{
		/*	tempForm[1] = 39;
		tempForm[2] = 40;
		tempForm[3] = 46;
		tempForm[4] = 32;*/
		tempForm[1] = 39;
		tempForm[2] = 40;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 101://正常开球对方发球
	{
		/*	tempForm[1] = 2;
		tempForm[2] = 40;
		tempForm[3] = 46;
		tempForm[4] = 32;*/
		tempForm[1] = 41;//2;
		tempForm[2] = 68;
		tempForm[3] = 32;
		tempForm[4] = 33;
	}
	break;
	case 102://点球我方发球
	{
		tempForm[1] = 41;
		tempForm[2] = 2;
		tempForm[3] = 11;
		tempForm[4] = 32;
	}
	break;
	case 103://点球对方发球
	{
		tempForm[1] = 8;
		tempForm[2] = 7;
		tempForm[3] = 47;
		tempForm[4] = 48;
	}
	break;
	case 104://任意球我方发球
	{
		tempForm[1] = 2;
		tempForm[2] = 64;
		tempForm[3] = 4;
		tempForm[4] = 23;
	}
	break;
	case 105://任意球对方发球
	{
		tempForm[1] = 4;
		tempForm[2] = 64;
		tempForm[3] = 4;
		tempForm[4] = 23;
	}
	break;
	case 106://争球
	{

		tempForm[1] = 65;
		tempForm[2] = 32;
		if (ball.x > 90)
			tempForm[3] = 68;
		else
			tempForm[3] = 33;
		tempForm[4] = 0;
	}
	break;
	case 107://门球
	{
		if (dmDEG.DEStartState == Attack)
		{
			tempForm[1] = 42;
			tempForm[2] = 4;
			tempForm[3] = 60;
			tempForm[4] = 0;
		}
		else
		{
			tempForm[1] = 2;
			tempForm[2] = 2;
			tempForm[3] = 32;
			tempForm[4] = 33;
		}
	}
	break;
	case 108://点球我方发球右拐弯
	{
		tempForm[1] = 43;
		tempForm[2] = 4;
		tempForm[3] = 60;
		tempForm[4] = 11;
	}
	break;
	case 109://点球我方发球左拐弯
	{
		tempForm[1] = 44;
		tempForm[2] = 4;
		tempForm[3] = 60;
		tempForm[4] = 11;
	}
	break;
	default:
	{
		tempForm[1] = 2;
		tempForm[2] = 4;
		tempForm[3] = 15;
		tempForm[4] = 16;
	}
	break;
	}
	tempForm[ROBOTAMOUNT] = 12;
	int i = 0;
	for (i = 1; i < 6; i++)
	{
		if (tempForm[i] == 30 || tempForm[i] == 31)
		{
			tempForm[i] = GetChgCharacter(ball, tempForm[i]);//根据球的位置，决定上/下斜冲射门角色（30/31号角色）
			break;
		}
	}
	if (i == 6) m_chgCharacter = 0;  //如果阵形中没有30/31号角色，将清零；

	//把得到的最终tempForm赋给成员变量currentForm
//	for(int j=1;j<=5;j++) tempForm[j] = 2;
/*	tempForm[1] = 4;
	tempForm[2] = 23;
	tempForm[3] = 0;
	tempForm[4] = 0;*/
	for (int tempi = 1; tempi <= ROBOTAMOUNT; tempi++)
		currentForm[tempi] = tempForm[tempi];
}


//角色分配（任务分配）得到各个机器人应该得到的角色号码
//每个车分别执行该角色，取得分最小的车确定为该角色的执行者，最终返回 按照角色顺序 排列的机器人车号数组
void CDecisionMakingx::charAllot()
{
	double temp[12] = { 0 };

	for (int i = 1; i <= ROBOTAMOUNT; i++)
		currentOrder[i] = 0;
	//计算角色分配指标,tempj为角色号码，tempi为机器人
	for (int tempj = 1; tempj < ROBOTAMOUNT; tempj++)
	{
		for (int tempi = 1; tempi < ROBOTAMOUNT; tempi++)
		{
			temp[tempi] = charPerformance(currentForm[tempj], &Robot[tempi]);  //依次得到每个车对应不同角色时的分数，tempj为角色序号，tempi为车号
		}
		for (int i = 1; i <= tempj; i++)
			temp[currentOrder[i]] = 10000;

		currentOrder[tempj] = GetBestRobot(temp, currentForm[tempj]);  //将每个角色的得分最小的机器人车号存入数组，即得到 按照角色顺序 排列的机器人车号数组

	}
	currentOrder[ROBOTAMOUNT] = ROBOTAMOUNT;
}


//角色指标判断函数（得到每个车对应不同角色时的分数，直接距离赋值或调用GetCharPerformance函数打分）
double CDecisionMakingx::charPerformance(int charNo, RobotInford* pRobot)
{
	float	result;
	int flag_1 = 0, down = 0;
	if (oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
		down = 1;
	if (oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
		flag_1 = 1;
	//static float secondpt11;
	switch (charNo)
	{
	case 1://边线推球
	{
		int boundAreaNo, errord;
		dbPOINT	ballPt, tempPt;
		errord = 5;
		ballPt = ball;
		if (ballPt.x < errord)
			ballPt.x = errord;
		if (ballPt.y < errord)
			ballPt.y = errord;
		if (ballPt.x > wallright - errord)
			ballPt.x = wallright - errord;
		if (ballPt.y > walltop - errord)
			ballPt.y = walltop - errord;
		boundAreaNo = GetBoundAreaNo(ballPt);
		switch (boundAreaNo)
		{
		case	1:
		{
			tempPt.x = NUMBER2;
			tempPt.y = walltop + NUMBER2;

		}
		break;
		case	2:
		{
			tempPt.x = wallright;
			tempPt.y = walltop - NUMBER2;
		}
		break;
		case	3:
		{
			tempPt.x = wallright;
			tempPt.y = walltop / 2;
		}
		break;
		case	4:
		{
			tempPt.x = NUMBER2;
			tempPt.y = NUMBER2;
		}
		break;
		case	5:
		{
			tempPt.x = wallright;
			tempPt.y = NUMBER2;
		}
		break;
		case	6:
		{
			tempPt.x = wallright;
			tempPt.y = walltop / 2;
		}
		break;
		default:
		{
			tempPt.x = wallright;
			tempPt.y = walltop / 2;
		}
		break;
		}
		result = float(GetCharPerformance(1, *pRobot, ballPt, tempPt));
	}
	break;
	case 2://射门
	{
		dbPOINT	dpt;
		dpt.x = wallright + 3;
		dpt.y = walltop / 2;
		double deltax;
		deltax = 5;
		result = (float)GetCharPerformance(2, *pRobot, ball, dpt);
	}
	break;
	case 3://扫球
		result = float(distRobot2Pt(*pRobot, ball));
		break;
	case 4://专职后卫
	{
		dbPOINT target;
		target.x = 20;
		if (ball.x < 35)
		{
			target.y = ball.y;
		}
		else if (ball.x < 60 && flag_1 == 1)
		{
			dbPOINT goal;
			Formulation formu;
			formu.a = 1;
			formu.b = 0;
			formu.c = 0;
			if (cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal) != -1 && goal.y < 115 && goal.y>65)
			{
				formu.c = -23;
				cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal);
				target.y = goal.y;
			}
			else//球来线与防线无交点 或 交点在球门区外
			{
				target.y = (ball.y - 90) * target.x / ball.x + 90;
			}
		}
		else//ball.x>110||球停或球去
		{
			//target.y = 90;	
			target.y = (ball.y - 90) * target.x / ball.x + 90;
		}
		if (target.y < 60)
			target.y = 60;
		if (target.y > 120)
			target.y = 120;
		result = float(distRobot2Pt(*pRobot, target));
	}
	break;
	case 5://大禁区上垂直防守
	{
		dbPOINT pt, goal;
		pt.y = 135;
		Formulation formu;
		formu.a = 0;
		formu.b = 1;
		formu.c = -135;
		if (cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal) != -1 && goal.x < 40 && goal.x>5)
			pt.x = goal.x;
		else
		{
			pt.x = ball.x * 45 / fabs(ball.y - 90);
			if (pt.x > 40)
				pt.x = 40;
			if (pt.x < 5)
				pt.x = 5;
		}
		if (ball.y < 135)
			pt.x = 20;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 6://大禁区下垂直防守
	{
		dbPOINT pt, goal;
		pt.y = 45;
		Formulation formu;
		formu.a = 0;
		formu.b = 1;
		formu.c = -45;
		if (cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal) != -1 && goal.x < 40 && goal.x>5)
			pt.x = goal.x;
		else
		{
			pt.x = ball.x * 45 / fabs(90 - ball.y);
			if (pt.x > 40)
				pt.x = 40;
			if (pt.x < 5)
				pt.x = 5;
		}
		if (ball.y > 45)
			pt.x = 20;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 7://小禁区上半跟球

	{
		dbPOINT pt;
		pt.x = 20;
		if (ball.x < 25)
			pt.y = ball.y;
		else
		{
			pt.y = 20 * (ball.y - 90) / ball.x + 90 + 5;
		}
		if (ball.x < 13 && ball.y <= 105 && ball.y>65)
			pt.y = ball.y + 4;
		if (pt.y > 120)
			pt.y = 120;
		if (pt.y < 72)
			pt.y = 72;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 8://小禁区下半跟球
	{
		dbPOINT pt;
		pt.x = 20;
		if (ball.x < 25)
			pt.y = ball.y;
		else
		{
			pt.y = 20 * (ball.y - 90) / ball.x + 90 - 5;
		}
		if (ball.x < 13 && ball.y <= 105 && ball.y>65)
			pt.y = ball.y - 4;
		if (pt.y > 108)
			pt.y = 108;
		if (pt.y < 60)
			pt.y = 60;

		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 9://小禁区上垂直挡球
	{
		dbPOINT pt;
		pt.y = 120;
		pt.x = ball.x * 30 / fabs(ball.y - 90);
		if (pt.x < 9)
			pt.x = 9;
		if (pt.x > 15)
			pt.x = 15;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 10://小禁区下垂直挡球
	{
		dbPOINT pt;
		pt.y = 60;
		pt.x = ball.x * 30 / fabs(90 - ball.y);
		if (pt.x < 9)
			pt.x = 9;
		if (pt.x > 20)
			pt.x = 15;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 11://直冲射门
	{
		dbPOINT pt;
		pt.x = 130;
		pt.y = 90;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 12://角色12守门
		result = 100;//守门员
		break;
	case 13://边界上协助
	{
		dbPOINT	pt;
		pt.x = ball.x - 30;
		pt.y = ball.y + 30;
		if (pt.x < 40)
			pt.x = 40;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 14://边界下协助
	{
		dbPOINT	pt;
		pt.x = ball.x - 30;
		pt.y = ball.y - 30;
		if (pt.x < 40)
			pt.x = 40;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 15://大禁区上护球
	{
		dbPOINT	pt;
		pt.x = 40;//45
		pt.y = ball.y;
		if (pt.y < 95)
			pt.y = 95;
		else if (pt.y > 125)
			pt.y = 125;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 16://大禁区下护球
	{
		dbPOINT	pt;
		pt.x = 40;//45
		pt.y = ball.y;
		if (pt.y > 85)
			pt.y = 85;
		else if (pt.y < 55)
			pt.y = 55;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 17://(30,140)-45度
	{
		dbPOINT	pt;
		pt.x = 30;
		pt.y = 140;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 18://(45,90)定点等球90度
	{
		dbPOINT	pt;
		pt.x = 45;
		pt.y = 90;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 19://(30,40)45度
	{
		dbPOINT	pt;
		pt.x = 30;
		pt.y = 40;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 20:
	{

		dbPOINT pt, target;
		pt.y = 120;
		pt.x = ball.x * 30 / fabs(ball.y - 90);
		target.x = pt.x;
		///////////////////////////////////////////////////////////
		if (target.x >= 15 && target.x <= 24)
			pt.x = 20;
		/*	if(target.x>24)
			{
				pt.y=20*(ball.y -90)/ball.x + 90;
				pt.x=20;
			}*/
			///////////////////////////////////////////////////////////
		if (pt.x < 4)
			pt.x = 4;
		if (pt.x >= 20)
			pt.x = 20;

		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;

	case 21:
	{
		dbPOINT pt, target;
		pt.y = 60;
		pt.x = ball.x * 30 / fabs(ball.y - 90);
		target.x = pt.x;
		///////////////////////////////////////////////////////////
		if (target.x >= 15 && target.x <= 24)
			pt.x = 20;
		/*if(target.x>24)
		{
			pt.y=20*(ball.y -90)/ball.x + 90;
			pt.x=20;
		}*/
		///////////////////////////////////////////////////////////
		if (pt.x < 4)
			pt.x = 4;
		if (pt.x >= 20)
			pt.x = 20;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 22://大禁区上下垂直定点防守

	{
		dbPOINT pt, target;
		pt.y = 45;

		pt.x = ball.x * 35 / fabs(ball.y - 80);
		target.x = pt.x;
		if (target.x <= 9)
			pt.x = 5.5;
		else if (target.x >= 35)
			pt.x = 35;
		if (ball.y > 48)
			pt.x = 30;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 23://辅助专职后卫
	{
		dbPOINT target;
		target.x = 20;
		if (ball.x < 35)
		{
			target.y = ball.y;
		}
		else if (ball.x < 60 && flag_1 == 1)
		{
			dbPOINT goal;
			Formulation formu;
			formu.a = 1;
			formu.b = 0;
			formu.c = 0;
			if (cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal) != -1 && goal.y < 115 && goal.y>65)
			{
				formu.c = -23;
				cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal);
				target.y = goal.y;
			}
			else//球来线与防线无交点 或 交点在球门区外
			{
				target.y = (ball.y - 90) * target.x / ball.x + 90;
			}
		}
		else//ball.x>110||球停或球去
		{
			//target.y = 90;	
			target.y = (ball.y - 90) * target.x / ball.x + 90;
		}
		if (target.y < 60)
			target.y = 60;
		if (target.y > 120)
			target.y = 120;
		if (target.y > 90)
			target.y = target.y - 13;
		else
			target.y = target.y + 13;
		result = float(distRobot2Pt(*pRobot, target));
	}
	break;
	case 24://发球回传
	{
		dbPOINT pt;
		pt.x = 20;
		pt.y = (ball.y - 90) * pt.x / ball.x + 90;
		if (pt.y < 70)
			pt.y = 70;
		if (pt.y > 110)
			pt.y = 110;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 25://大禁区外定点
	{
		dbPOINT pt;
		pt.x = 50;
		pt.y = 90;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 26://特殊扫球
		result = float(distRobot2Pt(*pRobot, ball));
		break;
	case 27://大禁区上下垂直定点防守
	{
		dbPOINT pt, target;

		pt.y = 135;
		pt.x = ball.x * 35 / fabs(ball.y - 100);
		target.x = pt.x;
		if (target.x <= 9)
			pt.x = 5.5;
		else if (target.x >= 35)
			pt.x = 35;
		if (ball.y < 132)
			pt.x = 30;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 28://大禁区角上定点等球（40，45）
	{
		dbPOINT pt;
		pt.x = 40;
		pt.y = 45;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 29://大禁区角上定点等球（40，135）
	{
		dbPOINT pt;
		pt.x = 40;
		pt.y = 135;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 30://上斜冲射门
	{
		dbPOINT pt;
		pt.x = 150;
		pt.y = 120;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 31://下斜冲射门
	{
		dbPOINT pt;
		pt.x = 150;
		pt.y = 60;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 32://后卫
	{

		dbPOINT target;
		target.x = 20;
		if (ball.x < 35)
		{
			target.y = ball.y;
		}
		else if (ball.x < 60 && flag_1 == 1)
		{
			dbPOINT goal;
			Formulation formu;
			formu.a = 1;
			formu.b = 0;
			formu.c = 0;
			if (cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal) != -1 && goal.y < 115 && goal.y>65)
			{
				formu.c = -23;
				cn_2LinesCrossPoint(&ballCharacter.Formu, &formu, &goal);
				target.y = goal.y;
			}
			else//球来线与防线无交点 或 交点在球门区外
			{
				target.y = (ball.y - 90) * target.x / ball.x + 90;
			}
		}
		else//ball.x>110||球停或球去
		{

			target.y = (ball.y - 90) * target.x / ball.x + 90;
		}

		if (target.y < 60)
			target.y = 60;
		if (target.y > 120)
			target.y = 120;
		if (target.y >= 90)
			secondpt1 = (float)target.y - 13;
		else
			secondpt1 = (float)target.y + 13;
		//	bool DONE=TRUE;
			// secondpt11=secondpt1;
		result = float(distRobot2Pt(*pRobot, target));
	}
	break;
	case 33://帮助后卫
	{


		dbPOINT target;
		target.x = 20;
		target.y = secondpt1;
		result = float(distRobot2Pt(*pRobot, target));
	}
	break;
	case 38://中间等球
	{
		dbPOINT pt;
		pt.x = ball.x - 70;
		if (pt.x < 50)
			pt.x = 50;
		pt.y = 90;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 39://
	{
		if (pRobot->x == Robot[1].x && pRobot->y == Robot[1].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 40://
	{
		if (pRobot->x == Robot[2].x && pRobot->y == Robot[2].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 41://
	{
		if (pRobot->x == Robot[1].x && pRobot->y == Robot[1].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 42://
	{
		if (pRobot->x == Robot[1].x && pRobot->y == Robot[1].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 43://
	{
		if (pRobot->x == Robot[1].x && pRobot->y == Robot[1].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 44://
	{
		if (pRobot->x == Robot[1].x && pRobot->y == Robot[1].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 45:
	{
		dbPOINT pt;
		if (ball.y >= 160)
		{
			pt.x = int(wallright * .75);
			pt.y = int(walltop * .75);
		}
		else if (ball.y >= 130 && ball.y < 160)
		{
			pt.x = 180;
			pt.y = 90;
		}
		else if (ball.y >= 110 && ball.y < 130)
		{
			pt.x = 185;
			pt.y = 90;
		}
		else
		{
			pt.x = 190;
			pt.y = 90;
		}
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 46://
	{
		if (pRobot->x == Robot[3].x && pRobot->y == Robot[3].y)
			result = 0;
		else
			result = 10000;
	}
	break;

	case 47://大禁区上跟球x=40
	{
		dbPOINT pt;
		pt.x = 40;
		pt.y = ball.y;
		if (ball.y > 120)
			pt.y = 135;
		if (ball.y < 60)
			pt.y = 45;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 48://大禁区上跟球x=55
	{
		dbPOINT pt;
		pt.x = 55;
		pt.y = ball.y;
		if (ball.y > 135)
			pt.y = 155;
		if (ball.y < 45)
			pt.y = 45;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 50:
	{
		dbPOINT pt = { 200,90 };

		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;

	case 60://全场协助
	{
		dbPOINT pt;
		if (flag_1 == 1)
			pt.x = ball.x - 30 - ballCharacter.velocity * 7;
		else
			pt.x = ball.x - 30;
		if (ball.x > 200)
			pt.x = ball.x - 40;
		if (pt.x < 0)
			pt.x = 0;
		pt.y = 90 + (ball.y - 90) * pt.x / ball.x;
		if (pt.x > 120)
		{
			if (pt.y > 90 && pt.y < 105)
				pt.y = 105;
			else if (pt.y < 90 && pt.y>75)
				pt.y = 75;
		}
		if (pt.x < 50)
			pt.x = 50;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;

	case 61:
	{
		dbPOINT pt;
		pt.x = 125;
		pt.y = ball.y;
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;

	case 62:
	{
		dbPOINT	pt;
		pt.x = ball.x - NUMBERLAX;
		pt.y = ball.y + NUMBERLAY;

		if (pt.x < 40 && pt.y>45)
		{
			pt.x = 40;
			pt.y = 45;
		}
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;

	case 63:
	{
		dbPOINT	pt;
		pt.x = ball.x - NUMBERLAX;
		pt.y = ball.y - NUMBERLAY;
		//		if(pRobot->y<ball.y+10)
		//			pt.x = ball.x;
		if (pt.x < 40 && ball.y < 135)
		{
			pt.x = 40;
			pt.y = 135;
		}
		if (pt.y < 5)
			pt.y = 5;

		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 64:
	{
		if (pRobot->x == Robot[2].x && pRobot->y == Robot[2].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 65:
	{
		if (pRobot->x == Robot[1].x && pRobot->y == Robot[1].y)
			result = 0;
		else
			result = 10000;
	}
	break;
	case 66:
	{
		dbPOINT	pt;
		pt.x = ball.x - NUMBERLAX;
		pt.y = ball.y + NUMBERLAY;

		if (pt.x < 40 && pt.y>45)
		{
			pt.x = 40;
			pt.y = 45;
		}
		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 67:
	{
		dbPOINT	pt;
		pt.x = ball.x - NUMBERLAX;
		pt.y = ball.y - NUMBERLAY;
		//		if(pRobot->y<ball.y+10)
		//			pt.x = ball.x;
		if (pt.x < 40 && ball.y < 135)
		{
			pt.x = 40;
			pt.y = 135;
		}
		if (pt.y < 5)
			pt.y = 5;

		result = float(distRobot2Pt(*pRobot, pt));
	}
	break;
	case 68:
	{

		dbPOINT Target, homept, homept1, targetball;//,pt
		double theta;
		homept.x = 220;
		homept.y = 90;
		if (ball.y > 100)
			homept.y = 100;
		if (ball.y < 80)
			homept.y = 80;
		homept1.x = 0;
		homept1.y = 90;
		if (ball.y >= 110)
			homept1.y = 105;
		if (ball.y <= 70)
			homept1.y = 75;
		//确定协助点
		targetball.x = ball.x;
		targetball.y = ball.y;
		if (ball.x > 200)
		{
			Target.x = 160;
			if (ball.y >= 115)
			{
				Target.y = 135;
				if (ball.y >= 150)
					Target.y = 150;
			}

			if (ball.y <= 65)
			{
				Target.y = 45;
				if (ball.y <= 30)
					Target.y = 30;
			}
		}

		else if (ball.x > 140)
		{
			theta = cn_LineAngle(targetball, homept);
			Target.x = ball.x - 35;
			Target.y = ball.y + tan(theta) * 20 * (260 - ball.x) / 220;
			if (ball.y > 90 && ball.y < 110)
				Target.y = 110;
			if (ball.y < 90 && ball.y>70)
				Target.y = 70;
			if (ball.x > 175 && ball.y > 115 && ball.y < 135)
			{

				Target.y = 135;
				Target.x = 160;
			}
			if (ball.x > 175 && ball.y > 45 && ball.y < 65)
			{

				Target.y = 45;
				Target.x = 160;
			}


		}
		else if (ball.x > 110)
		{

			theta = cn_LineAngle(homept1, targetball);
			Target.x = ball.x - 32;
			Target.y = ball.y - tan(theta) * 32;
			if (Target.x < 45)
				Target.x = 55;
		}
		else
		{

			theta = cn_LineAngle(homept1, targetball);
			Target.x = ball.x - 32;
			Target.y = ball.y - tan(theta) * 32;
			if (Target.x <= 45)
			{
				Target.x = 55;
				if (ball.y > 135)
				{
					Target.x = ball.x - 15;
					Target.y = ball.y - 15;
					if (Target.y < 135)
						Target.y = 135;
				}
				if (ball.y < 45)
				{
					Target.x = ball.x - 15;
					Target.y = ball.y + 15;
					if (Target.y < 45)
						Target.y = 45;
				}
			}

		}
		if (ball.x > 185 && 65 < ball.y && ball.y <= 90)
		{

			Target.x = 160;
			Target.y = 65;

		}
		if (ball.x > 185 && 90 <= ball.y && ball.y <= 115)
		{

			Target.x = 160;
			Target.y = 115;

		}
		if (Target.y < 7)
			Target.y = 7;
		if (Target.y > 173)
			Target.y = 173;
		result = float(distRobot2Pt(*pRobot, Target));
	}
	break;
	default:
		result = float(distRobot2Pt(*pRobot, ball));
		break;
	}

	return result;
}

//机器人管理器
void CDecisionMakingx::robotManager()
{
	//把上层决策决定的角色分配结果传递给各个机器人
	for (int tempi = 1; tempi <= ROBOTAMOUNT; tempi++)
	{
		currentResult[currentOrder[tempi]] = currentForm[tempi];
	}
	//把上个周期的队形和角色分配结果存储起来
	for (int tempi = 1; tempi <= ROBOTAMOUNT; tempi++)
	{
		oldForm[tempi] = currentForm[tempi];  ////队形中每个机器人对应的角色号数组，tempi为角色号
		oldResult[tempi] = currentResult[tempi];  //按照机器人（车号）顺序排列时的角色号排列，即数组中存入每个机器人的角色号，tempi为车号
		oldOrder[tempi] = currentOrder[tempi];  //按照角色顺序 排列时对应的机器人车号排列，tempi为角色号
		oldperfRecord[tempi] = perfRecord[tempi]; //存入每个小车的最优得分
	}
}


//优化机器人管理/////////////////固化后卫，确保执行后卫角色的小车的case值正确，能够正确执行后卫、大禁区上下垂直防守
void CDecisionMakingx::bestManager()
{

	static  int ii = 0, i27 = 0, i22 = 0;
	//变量robotchar32、robotchar33、robotchar27、robotchar22分别表示执行后卫、帮助后卫、大禁区上垂直防守、大禁区下垂直防守的小车的车号
	static  int  robotchar32 = 0, robotchar33 = 0, robotchar27 = 0, robotchar22 = 0;
	int i, k, count, count27, count22;
	int  bestResult[5];//优化结果
	//////////////////固定后卫的处理//////////////////
	for (i = 0; i < ROBOTAMOUNT; i++)
	{
		bestResult[i] = 0; //bestResult[i]存入5辆小车优化后的角色状态
	}
	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		bestResult[i] = currentResult[i];//currentResult[i]存入5辆小车当前的角色打分值
	}
	//查出是否有两车执行后卫
	count = 0;
	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		if (currentForm[i] == 32)//currentForm[i]数组中存入5个小车的当前角色号
			count++;
		if (currentForm[i] == 33)
			count++;
	}
	/*///////考虑特殊情况下////////////////////////////////////
		int countm;
		 countm=0;
		for(i=1;i<ROBOTAMOUNT;i++)
		{
			if(Robot[i].x<30&&Robot[i].x>10&&Robot[i].y<125&&Robot[i].y>55)
				countm += 1;
		}

		if(countm<=2)
		{
			charrobotm=0;
		}
		else
		{
			charrobotm=1;
		}
	/////////////////////////////////////////////////////*/

	if (charrobot == 1 && count == 2/*&&charrobotm!=1*/ && ForbinCount == 0)
	{
		//查出两后卫的车号/////////////////////
		if (ii == 0)
		{
			for (k = 1; k < ROBOTAMOUNT; k++)
			{
				if (bestResult[k] == 32)
				{
					robotchar32 = k;
				}
				if (bestResult[k] == 33)
				{
					robotchar33 = k;
				}
			}
			ii++;
		}
		else
		{
			//查出32号角色是否被替换//
			for (i = 1; i < ROBOTAMOUNT; i++)
			{
				if (i == robotchar32)
					continue;
				else
				{
					if (bestResult[i] == 32)
					{
						bestResult[i] = bestResult[robotchar32];
						bestResult[robotchar32] = 32;
					}

				}
			}
			//查出33号角色是否被替换//
			for (i = 1; i < ROBOTAMOUNT; i++)
			{
				if (i == robotchar33)
					continue;
				else
				{
					if (bestResult[i] == 33)
					{
						bestResult[i] = bestResult[robotchar33];
						bestResult[robotchar33] = 33;
					}

				}
			}
			ii++;
		}
		bestResult[robotchar32] = 32;
		bestResult[robotchar33] = 33;
		for (i = 1; i < ROBOTAMOUNT; i++)
		{
			currentResult[i] = bestResult[i];
		}

	}
	else
	{
		robotchar32 = 0;
		robotchar33 = 0;
		ii = 0;
		for (i = 0; i < ROBOTAMOUNT; i++)
			currentResult[i] = bestResult[i];
	}

	////////////27角色的处理/////////////////////////////////
	for (i = 0; i < ROBOTAMOUNT; i++)
	{
		bestResult[i] = 0;
	}
	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		bestResult[i] = currentResult[i];
	}
	//查出是否有车执行27
	count27 = 0;

	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		if (currentForm[i] == 27)
			count27++;
	}
	int j = 0;
	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		if (130 < Robot[i].y && Robot[i].y < 140 && Robot[i].x < 40)
		{
			j = 1;
		}
	}
	if (count27 == 1 && j == 1 && ForbinCount == 0)//
	{
		if (i27 == 0)
		{
			for (k = 1; k < ROBOTAMOUNT; k++)
			{
				if (bestResult[k] == 27)
				{
					robotchar27 = k;
				}

			}
			i27++;
		}
		else
		{
			//查出27号角色是否被替换//
			for (i = 1; i < ROBOTAMOUNT; i++)
			{
				if (i == robotchar27)
					continue;
				else
				{
					if (bestResult[i] == 27)
					{
						bestResult[i] = bestResult[robotchar27];
						bestResult[robotchar27] = 27;
					}

				}
			}
			i27++;
		}
		bestResult[robotchar27] = 27;
		for (i = 1; i < ROBOTAMOUNT; i++)
		{
			currentResult[i] = bestResult[i];
		}
	}
	else
	{
		robotchar27 = 0;
		i27 = 0;
		for (i = 0; i < ROBOTAMOUNT; i++)
			currentResult[i] = bestResult[i];
	}
	////////////22角色的处理/////////////////////////////////
	for (i = 0; i < ROBOTAMOUNT; i++)
	{
		bestResult[i] = 0;
	}
	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		bestResult[i] = currentResult[i];
	}
	//查出是否有车执行22
	count22 = 0;

	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		if (currentForm[i] == 22)
			count22++;
	}
	int m = 0;
	for (i = 1; i < ROBOTAMOUNT; i++)
	{
		if (40 < Robot[i].y && Robot[i].y < 50 && Robot[i].x < 40)
		{
			m = 1;
		}
	}
	if (count22 == 1 && m == 1 && ForbinCount == 0)
	{
		if (i22 == 0)
		{
			for (k = 1; k < ROBOTAMOUNT; k++)
			{
				if (bestResult[k] == 22)
				{
					robotchar22 = k;
				}

			}
			i22++;
		}
		else
		{
			//查出27号角色是否被替换//
			for (i = 1; i < ROBOTAMOUNT; i++)
			{
				if (i == robotchar22)
					continue;
				else
				{
					if (bestResult[i] == 22)
					{
						bestResult[i] = bestResult[robotchar22];
						bestResult[robotchar22] = 22;
					}

				}
			}
			i22++;
		}
		bestResult[robotchar22] = 22;
		for (i = 1; i < ROBOTAMOUNT; i++)
		{
			currentResult[i] = bestResult[i];
		}
	}
	else
	{
		robotchar22 = 0;
		i22 = 0;
		for (i = 0; i < ROBOTAMOUNT; i++)
			currentResult[i] = bestResult[i];
	}

}

//动作执行
void CDecisionMakingx::actProcess()
{
	tt = (int)Changenumber;
	if (tt < 1 || tt > 5) tt = 1;
	for (int i = 1; i <= 5; i++) rbV[i].LeftValue = rbV[i].RightValue = 0;
	//currentResult[1] = 12;

	charInterpret(tt, 100, &rbV[tt]);//选择车号，执行case100
	if (!IsStart)
		return;
}


//角色解释函数	
void CDecisionMakingx::charInterpret(int robotNo, int charNo, dbLRWheelVelocity* rbV)
{
	int flag_1 = 0, down = 0;
	if (oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
		down = 1;
	else if (oldBallPt[0].y < oldBallPt[3].y && oldBallPt[3].y < oldBallPt[6].y)
		down = -1;
	if (oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
		flag_1 = 1;


	switch (charNo)
	{
	case 100://调试专用(标准动作)
	{
		if (Method == 1)
		{
			if (jss1 == 24)//判定15帧之后，开始执行标准动作
			{
				Movelbj(&Robot[robotNo], rbV);//执行标准动作

			}
			else
			{

				TurnToAnglePD(&Robot[robotNo], -pi / 7.0, 0, rbV);//比赛时，可能会修改角度大小；
				jss1++;
			}
		}

		if(Method == 2)
		{
			if (jss1 == 24)//判定15帧之后，开始执行标准动作
			{
				Movelbj_2024(&Robot[robotNo], rbV);//执行标准动作

			}
			else
			{

				TurnToAnglePD(&Robot[robotNo], pi /6.0, 0, rbV);//比赛时，可能会修改角度大小；
				jss1++;
			}
		}
		if (Method == 3)
		{
			if (jss1 == 24)//起步转向完成后，开始执行标准动作
			{
				Movelbj_2024update(&Robot[robotNo], rbV);//执行标准动作

			}
			else
			{
				// 起步: 只用车头对准第一个障碍, 对准才出发(最多约 300 帧兜底)。
				// 原为固定转 24 帧且车头/车尾都算对准: 控制环 ~90Hz 时只有 0.27s, 车转一半
				// 就出发, 车尾更近 → 双向绕障逻辑全程倒车(真机实锤)
				PlanRoute13();
				dbPOINT first = Obstacles_tsp[1];
				double ang = atan2(first.y - Robot[robotNo].y, first.x - Robot[robotNo].x);
				m_startTurnFrames++;
				if (TurnFrontToAngle(&Robot[robotNo], ang, rbV) || m_startTurnFrames > 300)
					jss1 = 24;
			}
		}
		

	}
	break;
	default:
	{
		rbV->LeftValue = 0;
		rbV->RightValue = 0;
	}
	break;
	}
}

/*
     以下为2024标准动作新增代码
*/

// 计算两点之间的欧氏距离
double CDecisionMakingx::calculateDistance(const dbPOINT& p1, const dbPOINT& p2)
{
	return sqrt(pow(p1.x - p2.x, 2) + pow(p1.y - p2.y, 2));
}

// 寻找最优访问顺序 (TSP) - 固定起点和终点
vector<int> CDecisionMakingx::findOptimalOrder(const dbPOINT points[], int n) {
	vector<int> bestOrder;
	double bestDist = numeric_limits<double>::infinity();

	// 生成1到n-2的全排列（起点固定0，终点固定n-1）
	vector<int> permsArray;
	for (int i = 1; i < n - 1; ++i) { // 从点1到n-2进行全排列 (跳过起点0和终点n-1)
		permsArray.push_back(i);
	}

	do {
		// 构建当前的访问顺序，从固定起点到固定终点
		vector<int> currentOrder = { 0 };  // 起点固定为第一个点
		currentOrder.insert(currentOrder.end(), permsArray.begin(), permsArray.end());
		currentOrder.push_back(n - 1);  // 终点固定为最后一个点

		// 计算当前路径的总距离
		double currentDist = 0;
		for (int j = 0; j < currentOrder.size() - 1; ++j) {
			currentDist += calculateDistance(points[currentOrder[j]], points[currentOrder[j + 1]]);
		}

		// 更新最优路径
		if (currentDist < bestDist) {
			bestDist = currentDist;
			bestOrder = currentOrder;
		}
	} while (next_permutation(permsArray.begin(), permsArray.end()));
	
	return bestOrder;
}

// 把点 c 当作半径 r 的障碍: 车进入范围时沿切向往 goal 一侧让开, 返回 true 表示已接管轮速
bool CDecisionMakingx::SteerAroundPoint(dbROBOTPOSTURE* robot, dbPOINT c, double r, dbPOINT goal, double speed, dbLRWheelVelocity* pSpeed, bool always)
{
	double dx = robot->x - c.x, dy = robot->y - c.y;
	double d = sqrt(dx * dx + dy * dy);
	if (d >= r)
		return false;
	if (d < 1e-6) { dx = -1; dy = 0; d = 1; }
	dx /= d; dy /= d;
	double tx = goal.x - robot->x, ty = goal.y - robot->y;
	if (!always && tx * dx + ty * dy > 0)	// 目标在远离障碍的方向, 本来就在离开, 不用管
		return false;
	double px = -dy, py = dx;
	if (px * tx + py * ty < 0) { px = -px; py = -py; }
	dbPOINT via;
	via.x = robot->x + px * 12 + dx * 8;
	via.y = robot->y + py * 12 + dy * 8;
	ToPositionPD(robot, via, speed, speed, pSpeed);
	return true;
}

double theta_1;
double theta_2;
// 13取7 路线规划: 读选中的 7 点 + 起点 + 球 → TSP 最短顺序 + 自动绕向(只算一次)
void CDecisionMakingx::PlanRoute13()
{
	// 输出最优路径顺序到 Obstacles_tsp 数组
	//dbPOINT Obstacles_tsp[9] = {0};
	//13个点的位置表
	dbPOINT All_Obstacles[13] = {
		{ 55, 150},		// A
		{ 55, 120},		// B
		{ 55, 60},		// C
		{ 55, 30},		// D
		{ 110, 150},	// E
		{ 110, 120},	// F
		{ 110, 90 },	// G
		{ 110, 60},		// H
		{ 110, 30},		// I
		{ 165, 150},	// J
		{ 165, 120},	// K
		{ 165, 60},		// L
		{ 165, 30},		// M
	};

	dbPOINT Obstacles_selected[9] = { 0 }; //存储待规划的点的坐标 从起点到终点一共9个
	int index = 1;
	//遍历控件数组,读出13个障碍物中被选出的7个
	for (int i = 0; i < 13; i++)
	{
		if (selectpoint[i] != 0 && index < 8)
		{
			Obstacles_selected[index] = All_Obstacles[i];
			index++;
		}
	}
	
	Obstacles_selected[0].x = 37.5;
	Obstacles_selected[0].y = 90;
	int nPts = index + 1; // 起点 + 选中的障碍(7个) + 球
	if (nPts > 9) nPts = 9;
	Obstacles_selected[nPts - 1].x = ball.x;
	Obstacles_selected[nPts - 1].y = ball.y;

	//TSP求解最短路径  只求解一次! 计算时间较长
	if (calculate_flag == 0)
	{
		vector<int> bestOrder = findOptimalOrder(Obstacles_selected, nPts);
		for (int i = 0; i < nPts; ++i) {
			Obstacles_tsp[i] = Obstacles_selected[bestOrder[i]];
		}
		nTspPts = nPts;
		// 界面未填绕向(0)的障碍,按路径转弯方向自动算: 左转=逆时针(1), 右转=顺时针(-1)
		for (int n = 1; n <= nPts - 2; n++)
		{
			if (clock_line_m3[n] == 1 || clock_line_m3[n] == -1)
			{
				clock_used[n] = clock_line_m3[n];	// 界面手填的优先
				continue;
			}
			double ax = Obstacles_tsp[n].x - Obstacles_tsp[n - 1].x, ay = Obstacles_tsp[n].y - Obstacles_tsp[n - 1].y;
			double bx = Obstacles_tsp[n + 1].x - Obstacles_tsp[n].x, by = Obstacles_tsp[n + 1].y - Obstacles_tsp[n].y;
			double cross = ax * by - ay * bx;
			if (cross > 0) clock_used[n] = 1;
			else if (cross < 0) clock_used[n] = -1;
			else clock_used[n] = (n > 1) ? -clock_used[n - 1] : 1;
		}
		calculate_flag++;
	}
	

}

// 只用车头对准目标角(不接受车尾对准); 已对准返回 true
bool CDecisionMakingx::TurnFrontToAngle(dbROBOTPOSTURE* pRobot, double dbAngle, dbLRWheelVelocity* pSpeed)
{
	double d = cn_AngleTrim2PI(pRobot->theta - dbAngle);
	if (d <= m_AngleParameter.AngleError || 2 * pi - d <= m_AngleParameter.AngleError)
	{
		pSpeed->LeftValue = 0;
		pSpeed->RightValue = 0;
		return true;
	}
	TurnToAnglePD(pRobot, dbAngle, d < pi ? CLOCKWISE : ANTICLOCK, pSpeed);
	return false;
}

int CDecisionMakingx::Movelbj_2024update(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed)
{
	PlanRoute13();

	if(Obstacles_tsp[0].x != 0)
	{
		// 开始绕圈!!(疯狂)
		if (ObjectNo <= nTspPts - 2)
		{
            dbPOINT next=Obstacles_tsp[ObjectNo+1];
            if(m_prepareFinalShot && ObjectNo==nTspPts-2) {
                // Choose the shot side before the final lap exits; its outgoing
                // reference is behind the ball rather than the ball centre.
                dbPOINT goal{},prep{};auto exitPose=*robot;
                exitPose.x=Obstacles_tsp[ObjectNo].x;exitPose.y=Obstacles_tsp[ObjectNo].y;
                choosebestpt(exitPose,ball,&goal,&prep);
                const double dx=goal.x-ball.x,dy=goal.y-ball.y,d=std::hypot(dx,dy);
                next={ball.x-25*dx/(std::max)(d,1e-6),ball.y-25*dy/(std::max)(d,1e-6)};
                const auto centre=Obstacles_tsp[ObjectNo];
                const double tx=next.x-centre.x,ty=next.y-centre.y,td=std::hypot(tx,ty);
                const double radius=celue1==1?12:r2;
                if(td>radius+2) {
                    // The original exit sector uses a centre-to-next bearing.
                    // Rotate that reference so its exit tangent actually reaches
                    // the shot preparation line, accounting for circle radius.
                    const double ref=atan2(ty,tx)-clock_used[ObjectNo]*asin(radius/td);
                    next={centre.x+td*cos(ref),centre.y+td*sin(ref)};
                }
            }
            if (CirclePassTargetlbj_M2(robot, Obstacles_tsp[ObjectNo], next, clock_used[ObjectNo], pSpeed)) {
                ++ObjectNo;
                if(m_enableTransitions) {
                    // No blank stop frame at a segment boundary.
                    if(ObjectNo<=nTspPts-2)
                        CirclePassTargetlbj_M2(robot,Obstacles_tsp[ObjectNo],Obstacles_tsp[ObjectNo+1],clock_used[ObjectNo],pSpeed);
                    else {
                        m_shotApproach.plan(robot->x,robot->y,robot->theta,ball.x,ball.y,m_cornerGoalY);
                        Vect_MidShoot1(*robot,ball,pSpeed);
                    }
                }
            }
			// 绕障途中把球也当障碍: 最后一段常从球旁边经过, 不让开会把球提前碰走
			if (ObjectNo <= nTspPts - 2)
				SteerAroundPoint(robot, ball, 16, Obstacles_tsp[ObjectNo], SpeedCircle, pSpeed, true);
		}
		else//绕过小球时
		{
			if (ball.x > 220 && (ball.y < 110 && ball.y>70))//当球进入球门
				IsShootFinished = 1;
			if (!IsShootFinished)//没有进球门时
			{
				Vect_MidShoot1(*robot, ball, pSpeed);//间接射门<调好角度再射门！>
				// 射门走位时也要避开障碍车(球被碰到障碍旁边时, 射门点可能就在障碍上)
				if (!isArriveFlag)
					for (int k = 1; k <= nTspPts - 2; k++)
						if (SteerAroundPoint(robot, Obstacles_tsp[k], 13, ball, SpeedShoot, pSpeed))
							break;
			}
			else
				if (robot->x > (220 - 15 - 2))//球进球门之后，当车在小禁区
				{
					Stoplbj(robot, pSpeed);//小车停止
				}


		}
	}
	

    if(m_enableTransitions && !IsShootFinished)
        m_transition.wheels(pSpeed->LeftValue,pSpeed->RightValue,m_controlDt);
	return 0;
}

int CDecisionMakingx::Movelbj_2024(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed)
{
	// 输出最优路径顺序到 Obstacles_tsp 数组
	//dbPOINT Obstacles_tsp[9] = {0};
	//13个点的位置表
	dbPOINT All_Obstacles[13] = {
		{ 55, 150},		// A0
		{ 55, 120},		// B
		{ 55, 60},		// C
		{ 55, 30},		// D03
		{ 110, 150},	// E
		{ 110, 120},	// F
		{ 110, 90 },	// G06
		{ 110, 60},		// H
		{ 110, 30},		// I
		{ 165, 150},	// J09
		{ 165, 120},	// K
		{ 165, 60},		// L
		{ 165, 30},		// M012
	};

	dbPOINT Obstacles_selected[9] = { 0 }; //存储待规划的点的坐标 从起点到终点一共9个
	int index = 1;
	//遍历控件数组,读出13个障碍物中被选出的5个
	for (int i = 0; i < 13; i++)
	{
		if (selectpoint[i] != 0 && index < 8)
		{
			Obstacles_selected[index] = All_Obstacles[i];//i=1,3,6,9,12  Obstacles_selected[1]=A
			index++;
		}
	}
	
	Obstacles_selected[0].x = 37.5;
	Obstacles_selected[0].y = 90;
	Obstacles_selected[6].x = ball.x;
	Obstacles_selected[6].y = ball.y;
	//TSP求解最短路径  只求解一次! 计算时间较长
	if (calculate_flag == 0)
	{
		vector<int> bestOrder = findOptimalOrder(Obstacles_selected, 7);
		for (int i = 0; i < 7; ++i) {
			Obstacles_tsp[i] = Obstacles_selected[bestOrder[i]];
		}
		
		//for (int n = 1; n <= 5; n++)//计算最佳顺逆时针—向量法
		//{

		//	Anglecalculter[0].x = Obstacles_tsp[n].x - Obstacles_tsp[n - 1].x;
		//	Anglecalculter[0].y = Obstacles_tsp[n].y - Obstacles_tsp[n - 1].y;
		//	Anglecalculter[1].x = Obstacles_tsp[n + 1].x - Obstacles_tsp[n].x;
		//	Anglecalculter[1].y = Obstacles_tsp[n + 1].y - Obstacles_tsp[n].y;
		//	theta_1 = atan2(Anglecalculter[0].y, Anglecalculter[0].x);
		//	theta_2 = atan2(Anglecalculter[1].y, Anglecalculter[1].x);
		//	if (theta_2 - theta_1 > 0)
		//	{
		//		clock_line[n] = 1;
		//	}
		//	if (theta_2 - theta_1 < 0)
		//	{
		//		clock_line[n] = -1;
		//	}
		//	if (theta_2 - theta_1 == 0)
		//	{
		//		clock_line[n] = -clock_line[n - 1];
		//	}
		//}
		calculate_flag++;
	}

	int i ;
	int pass_line[9 - 2] = { 0,1,4,3,5,2,6 };
	int clock_line[9 - 2] = { 0,1,-1,1,-1,1,0 };
	int pass_lineunder[9 - 2] = { 0,4,1,3,2,5,6 };
	int clock_lineunder[9 - 2] = { 0,-1,1,-1,1,-1,0 };
	for (i = 0;i < 7;i++)
	{
		if (Obstacles_tsp[1].y < 90)
		{
			pass_line[i] = pass_lineunder[i];
			clock_line[i] = clock_lineunder[i];

		}
	}

	if (Obstacles_tsp[0].x != 0)
	{
		// 开始绕圈!!(疯狂)
		if (ObjectNo <= 7 - 2)
		{
			

			if (CirclePassTargetlbj_M2(robot, Obstacles_tsp[pass_line[ObjectNo]], Obstacles_tsp[pass_line[ObjectNo + 1]], clock_line[ObjectNo], pSpeed))//绕过小车（障碍物）
				ObjectNo++;//0--1左下--4左上--3中间--5右上--2右下--6
		}
		else//绕过小球时
		{
			if (ball.x > 220 && (ball.y < 110 && ball.y>70))//当球进入球门
				IsShootFinished = 1;
			if (!IsShootFinished)//没有进球门时
			{
				Vect_MidShoot1(*robot, ball, pSpeed);//间接射门<调好角度再射门！>
			}
			else
				if (robot->x > (220 - 15 - 2))//球进球门之后，当车在小禁区
				{
					Stoplbj(robot, pSpeed);//小车停止
				}


		}
	}


	return 0;
}


//执行标准动作 2023
int CDecisionMakingx::Movelbj(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed)
{
	dbPOINT Obstacle[11 - 2];
	CFIRADlg* pMain = (CFIRADlg*)(AfxGetApp()->m_pMainWnd);  //指向对话框实例
	if (pMain->m_collectdot)//执行取点操作
	{
		pMain->c_dot[pMain->c_i].x = pMain->ground.groundInfo[pMain->c_point.x - 4][pMain->c_point.y - 1].x;//图像上的点映射到实际场地的坐标
		pMain->c_dot[pMain->c_i].y = 180 - pMain->ground.groundInfo[pMain->c_point.x - 4][pMain->c_point.y - 1].y;
		pMain->c_i++;

		pMain->test_x = pMain->c_point.x - 4;
		pMain->test_y = pMain->c_point.y - 1;
		//UpdateData(false);

		if (pMain->c_i < 5)
		{
			MessageBox(NULL, "ok,go on!", "提示", MB_OK);
		}
		else
		{
			MessageBox(NULL, "取点完成!", "提示", MB_OK);
			for (int i = 0; i < 5; i++)
			{
				Obstacle[i + 1].x = pMain->c_dot[i].x;//所取得点为障碍物坐标
				Obstacle[i + 1].y = pMain->c_dot[i].y;
			}
		}
	}
	else//若不取点，障碍物的点为固定值（小车摆在这些固定点）
	{

		Obstacle[1].x = 55;//Robot[1].x;
		Obstacle[1].y = 30;//Robot[1].y;

		Obstacle[2].x = 220 - 55;
		Obstacle[2].y = 30;

		Obstacle[3].x = 220 / 2.0;
		Obstacle[3].y = 180 / 2.0;

		Obstacle[4].x = 55;
		Obstacle[4].y = 180 - 30;//4个点

		Obstacle[5].x = 220 - 55;
		Obstacle[5].y = 180 - 30;//调试时，须根据比赛场地修改点的坐标值；


		Obstacle[6].x = 110;
		Obstacle[6].y = 30;

		Obstacle[7].x = 110;
		Obstacle[7].y = 180 - 30;
	}


	Obstacle[10 - 2].x = ball.x;//第六个障碍物为小球
	Obstacle[10 - 2].y = ball.y;


	int pass_line[11 - 2] = { 0,1,6,2,3,4,7,5,8 };// 通过标志。############################数组中可以改变数字的顺序，以此改变绕过障碍物的顺序##########
	int clock_line[10 - 2] = { 0,1,-1,1,-1,-1,1,-1 };//旋转的顺时针

	if (ObjectNo <= 9 - 2)
	{
		if (CirclePassTargetlbj(robot, Obstacle[pass_line[ObjectNo]], Obstacle[pass_line[ObjectNo + 1]], clock_line[ObjectNo], pSpeed))//绕过小车（障碍物）
			ObjectNo++;
	}
	else//绕过小球时
	{
		if (ball.x > 220 && (ball.y < 110 && ball.y>70))//当球进入球门
			IsShootFinished = 1;
		if (!IsShootFinished)//没有进球门时
		{
			Vect_MidShoot1(*robot, ball, pSpeed);//间接射门<调好角度再射门！>
		}
		else
			if (robot->x > (220 - 15 - 2))//球进球门之后，当车在小禁区
			{
				Stoplbj(robot, pSpeed);//小车停止
			}


	}
	return 1;
}

int CDecisionMakingx::Movelbj_M2(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed)
{

	dbPOINT Obstacle[11 - 2];
	CFIRADlg* pMain = (CFIRADlg*)(AfxGetApp()->m_pMainWnd);  //指向对话框实例
	if (pMain->m_collectdot)//执行取点操作
	{
		pMain->c_dot[pMain->c_i].x = pMain->ground.groundInfo[pMain->c_point.x - 4][pMain->c_point.y - 1].x;//图像上的点映射到实际场地的坐标
		pMain->c_dot[pMain->c_i].y = 180 - pMain->ground.groundInfo[pMain->c_point.x - 4][pMain->c_point.y - 1].y;
		pMain->c_i++;

		pMain->test_x = pMain->c_point.x - 4;
		pMain->test_y = pMain->c_point.y - 1;
		//UpdateData(false);

		if (pMain->c_i < 5)
		{
			MessageBox(NULL, "ok,go on!", "提示", MB_OK);
		}
		else
		{
			MessageBox(NULL, "取点完成!", "提示", MB_OK);
			for (int i = 0; i < 5; i++)
			{
				Obstacle[i + 1].x = pMain->c_dot[i].x;//所取得点为障碍物坐标
				Obstacle[i + 1].y = pMain->c_dot[i].y;
			}
		}
	}
	else//若不取点，障碍物的点为固定值（小车摆在这些固定点）
	{
		Obstacle[1].x = 55;//Robot[1].x;
		Obstacle[1].y = 30;//Robot[1].y;

		Obstacle[2].x = 220 - 55;
		Obstacle[2].y = 30;

		Obstacle[3].x = 220 / 2.0;
		Obstacle[3].y = 180 / 2.0;

		Obstacle[4].x = 55;
		Obstacle[4].y = 180 - 30;//4个点

		Obstacle[5].x = 220 - 55;
		Obstacle[5].y = 180 - 30;//调试时，须根据比赛场地修改点的坐标值；


		Obstacle[6].x = 110;
		Obstacle[6].y = 30;

		Obstacle[7].x = 110;
		Obstacle[7].y = 180 - 30;


	}


	Obstacle[10 - 2].x = ball.x;//第六个障碍物为小球
	Obstacle[10 - 2].y = ball.y;


	int pass_line[11 - 2] = { 0,1,6,2,3,4,7,5,8 };// 通过标志。############################数组中可以改变数字的顺序，以此改变绕过障碍物的顺序##########
	int clock_line[10 - 2] = { 0,1,1,1,1,-1,-1,-1 };//旋转的顺时针
	//int clock_line[10 - 4] = { 0,-1,1,1,-1,-1 };//旋转的顺时针逆时针方向。注意不同绕点顺序要注意绕行方向；################根据比赛会改：绕过障碍物的方向##########


	if (ObjectNo <= 9 - 2)
	{
		if (CirclePassTargetlbj_M2(robot, Obstacle[pass_line[ObjectNo]], Obstacle[pass_line[ObjectNo + 1]], clock_line[ObjectNo], pSpeed))//绕过小车（障碍物）
			ObjectNo++;
	}
	else//绕过小球时
	{
		if (ball.x > 220 && (ball.y < 110 && ball.y>70))//当球进入球门
			IsShootFinished = 1;
		if (!IsShootFinished && isArriveFlag == 0)//没有进球门时
		{
			Vect_MidShoot1_M2(*robot, ball, pSpeed);//间接射门<调好角度再射门！>
		}
		else
			//if (robot->x > (220 - 15))//球进球门之后，当车在小禁区
		{
			Stoplbj(robot, pSpeed);//小车停止
		}


	}
	return 1;
}





/************************************************************************************
函数名	：Vect_MidShoot1(dbROBOTPOSTURE* pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed)
创建日期：19/4/2001
作者	：
功能	：射门
①球在禁区内时，开始选择最佳射门点（choosebestpt），当球与车还有一定距离时，车追球射门（CS_ToPositionNew）
②追球过程中，若球与对方小车距离很近并且不断靠近时，我方小车去抓球（ToCatchBall）
③车靠近球（距离<7.5），车原地自转，向球门方向扫球
参数	：	robot		机器人位姿
			ball		球
**************************************************************************/
int CDecisionMakingx::Vect_MidShoot1(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbLRWheelVelocity* pSpeed)
{
    if(m_original1425Shot) return Vect_MidShoot1_1425(pRobotInford,ball,pSpeed);
	dbPOINT	goal, ballPt, shootpt, pt;
	static int k = 0;
	double delta, angletemp;
	delta = 10;
	ballPt = ball;

	goal.x = wallright ;
	goal.y = walltop / 2+8;


	choosebestpt(pRobotInford, ball, &goal, &shootpt);//车选择最佳射门点goal

	dbPOINT robot;
	robot.x = pRobotInford.x;
	robot.y = pRobotInford.y;
	//shootpt(155,87)
	pt.x = (ball.x + shootpt.x) / 2;//160
	pt.y = (ball.y + shootpt.y) / 2;//88.5
	
	CS_ToPositionNew(&pRobotInford, ballPt, shootpt, 50, 0, pSpeed, pt);

	return 1;
}

int CDecisionMakingx::Vect_MidShoot1_M2(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbLRWheelVelocity* pSpeed)
{
	dbPOINT	goal, ballPt, shootpt, pt;
	static int k = 0;
	double delta, angletemp;
	delta = 10;
	ballPt = ball;

	goal.x = wallright + 3;
	goal.y = walltop / 2+8;
	/*choosebestpt_M2(pRobotInford, ball, &goal, &shootpt);//车选择最佳射门点goal*/
	choosebestpt(pRobotInford, ball, &goal, &shootpt);
	dbPOINT robot;
	robot.x = pRobotInford.x;
	robot.y = pRobotInford.y;

	pt.x = (ball.x + shootpt.x) / 2;
	pt.y = (ball.y + shootpt.y) / 2;

	
	CS_ToPositionNew_M2(&pRobotInford, ballPt, shootpt, 50, pSpeed, pt, goal);
	

	return 1;
}


//抓球
int CDecisionMakingx::ToCatchBall(dbROBOTPOSTURE* robot, ballInformation ball, int IfEndprocess, dbLRWheelVelocity* pSpeed)
{
	dbPOINT target, shoot_target;
	shoot_target.x = 225;
	shoot_target.y = 90;
	target.x = (robot->x + ball.x) / 2;//车的目标位置是车球连线的中点
	target.y = (robot->y + ball.y) / 2;
	if (ballCharacter.velocity > 0.5)//球速大，车速也大
		ToPositionPD(robot, target, 100, 30 + 25 * ballCharacter.velocity, pSpeed);//车到达车球连线的中点，不断靠近球（抓球）
	else
		ToPositionPD(robot, target, 100, 50 + 25 * ballCharacter.velocity, pSpeed);
	//	AvoidALLRobots(robot,target,70,pSpeed);
	if (IfEndprocess == 1)
	{
		New_EndProcess(1, robot, shoot_target, ball, pSpeed);//进行末端处理
	}
	return 1;
}

//测试跑点函数
/*
int CDecisionMakingx::CS_ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt,
	double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed, dbPOINT pt)
{
	static int i = 0, p = 0;
	dbPOINT robotpt;
	robotpt.x = robot->x;
	robotpt.y = robot->y;

	double Error_theta = Getpt2ptAngle(robotpt, ball) - Robot->theta;
	if (Error_theta < 0)
		Error_theta = -Error_theta;
	if (Error_theta > Pi)
		Error_theta -= Pi;
	if (Error_theta > Pi / 2)
		Error_theta = Pi - Error_theta;

	double k = (ball.y - robotpt.y) / (ball.x - robotpt.x);
	double k_robot = tan(robot->theta);

	if (cn_2PointsDist(directionpt, robotpt) < 1 && isArriveFlag == 0)
	{
		isArriveFlag = 1;
	}

	if (isArriveFlag)
	{
		if (fabs(k - k_robot) < 0.3)//Error_theta <= 0.05 * Pi
		{
			//pSpeed->LeftValue = 30;
			//pSpeed->RightValue = 30;
			if (robot->x < 190)
			{
				//ToPositionPD(robot, ball, 40, 40, pSpeed);
				ToPositionPD(robot, ball, SpeedShoot, SpeedShoot, pSpeed);
			}
			else
			{
				//isArriveFlag = 0;
				Stoplbj(robot, pSpeed);
			}
		}
		else
		{
			TurnToPointPD(robot, ball, 0, pSpeed);
			/*if (robot->x < 195)
			{
				ToPositionPD(robot, ball, 30, 30, pSpeed);
			}
		}
	}
	else
	{
		//ToPositionPD(robot, directionpt, 33, 33, pSpeed);
		ToPositionPD(robot, directionpt, SpeedShoot, SpeedShoot, pSpeed);
	}

	return 1;
}
*/

int CDecisionMakingx::CS_ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt,
    double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed, dbPOINT pt)
{
    if(!m_rollingShot) return CS_ToPositionNew_1442(robot,ball,directionpt,samespeed,IfEndprocess,pSpeed,pt);
    const double change=fabs(std::remainder(robot->theta-m_cornerLastHeading,2*pi));
    m_cornerStable=change<0.03?m_cornerStable+1:0;
    m_cornerLastHeading=robot->theta;
    if(m_cornerCommitted) {
        const double along=(ball.x-robot->x)*cos(m_cornerHeading)+(ball.y-robot->y)*sin(m_cornerHeading);
        const double cross=-(ball.x-robot->x)*sin(m_cornerHeading)+(ball.y-robot->y)*cos(m_cornerHeading);
        if(along < -3 || fabs(cross)>8 || robot->x>215) {
            m_cornerCommitted=false;isArriveFlag=0;m_shotApproach.planned=false;
        } else {
            const double turn=(std::max)(-7.0,(std::min)(7.0,7*std::remainder(m_cornerHeading-robot->theta,2*pi)));
            pSpeed->LeftValue=SpeedShoot-turn;pSpeed->RightValue=SpeedShoot+turn;
            return 1;
        }
    }
    if(!m_shotApproach.planned || std::hypot(ball.x-m_shotApproach.bx,ball.y-m_shotApproach.by)>3)
        m_shotApproach.plan(robot->x,robot->y,robot->theta,ball.x,ball.y,m_cornerGoalY);
    const double ux=m_shotApproach.ux,uy=m_shotApproach.uy;
    const double along=(robot->x-ball.x)*ux+(robot->y-ball.y)*uy;
    const double bearing=atan2(ball.y-robot->y,ball.x-robot->x);
    const double offset=-(ball.x-robot->x)*sin(robot->theta)+(ball.y-robot->y)*cos(robot->theta);
    const double impact=robot->theta+asin((std::max)(-1.0,(std::min)(1.0,offset/7.15)));
    const double goal=ball.y+(222.15-ball.x)*tan(impact);
    const double centreGoal=ball.y+(222.15-ball.x)*tan(bearing);
    const auto inside=[&](double y){return m_cornerGoalY<90 ? y>=73&&y<=82 : y>=98&&y<=107;};
    // Evaluate throughout the approach. No arrival-point latch or stop-and-turn
    // stage is required: a valid rolling shot releases immediately.
    const bool ready=along>=-40 && along<-6 && fabs(offset)<0.7 && cos(impact)>0.2 &&
       inside(goal) && inside(centreGoal) && fabs(std::remainder(bearing-robot->theta,2*pi))<0.1 && m_cornerStable>=2 && fabs(m_shotApproach.angularRate)<0.5 && fabs(m_shotApproach.lastTurn)<0.4 &&
       (!m_enableTransitions || fabs(m_transition.right-m_transition.left)<1.4);
    m_releaseWindow=ready?m_releaseWindow+m_controlDt:0;
    if(ready && (!m_enableTransitions || m_releaseWindow>=.05)) {
        m_cornerCommitted=true;isArriveFlag=1;m_cornerHeading=bearing;
        pSpeed->LeftValue=pSpeed->RightValue=SpeedShoot;
        return 1;
    }
    isArriveFlag=0;
    m_shotApproach.command(robot->x,robot->y,robot->theta,SpeedShoot,pSpeed->LeftValue,pSpeed->RightValue);
    // Last-resort contact guard if a disturbance prevents alignment before the
    // ball. Normal operation aligns farther back along the terminal tangent.
    if(std::hypot(ball.x-robot->x,ball.y-robot->y)<9) {
        if(!inside(centreGoal) || cos(bearing)<=0.2) {
            // Rotation cannot fix a misplaced ball-to-goal ray. Back out using
            // the legacy position controller and build a fresh approach instead
            // of waiting forever behind the ball. This is disturbance recovery.
            dbPOINT recovery{ball.x-25*ux,ball.y-25*uy};
            ToPositionPD(robot,recovery,(std::min)(SpeedShoot,25.0),12,pSpeed);
            m_shotApproach.planned=false;
        } else {
            const double turn=(std::max)(-10.0,(std::min)(10.0,12*std::remainder(bearing-robot->theta,2*pi)));
            pSpeed->LeftValue=-turn;pSpeed->RightValue=turn;
        }
    }
    return 1;
}

int CDecisionMakingx::CS_ToPositionNew_M2(dbROBOTPOSTURE* robot, ballInformation ball,
	dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed, dbPOINT pt, dbPOINT goal)
{
	dbPOINT robotpt, crosspt, shootpt, ball2;
	robotpt.x = robot->x;
	robotpt.y = robot->y;
	ball2.x = directionpt.x;
	ball2.y = directionpt.y;



	double Error_theta = Getpt2ptAngle(robotpt, ball) - Robot->theta;
	if (Error_theta < 0)
		Error_theta = -Error_theta;
	if (Error_theta > Pi)
		Error_theta -= Pi;
	if (Error_theta > Pi / 2)
		Error_theta = Pi - Error_theta;

	double k = (ball.y - robotpt.y) / (ball.x - robotpt.x);
	double k_robot = tan(robot->theta);

	/*if (cn_2PointsDist(directionpt, robotpt) < 1 && isArriveFlag == 0)
	{
		isArriveFlag = 1;
	}*/

	double dist = 0.0;
	Formulation midv_line, shootline;
	StdLineForm(goal, ball, &shootline);//目标点和球的连线
	//cn_PointToLineDistance(robotpt, &shootline, dist);

	if (fabs(k - k_robot) < 0.2 && cn_2PointsDist(robotpt, ball) < 20)//dist < 5
	{
		isFinishShootFlag = 1;
		
	}
	else
	{
		
		cn_2PointPerpendLine(robotpt, ball2, &midv_line, &crosspt);//求球与车的中垂线
		StdLineForm(goal, ball, &shootline);//目标点和球的连线
		cn_2LinesCrossPoint(&midv_line, &shootline, &shootpt);

		ToPositionPD(robot, shootpt, SpeedShoot, SpeedShoot, pSpeed);


	
	}
	if (isFinishShootFlag == 1)
	{
		if (robot->x < 188)
		{
			ToPositionPD(robot, ball, SpeedShoot, SpeedShoot, pSpeed);
		}
		else
		{
			isArriveFlag = 1;
			Stoplbj(robot, pSpeed);
		}
	}

	return 1;
}


//避开球
int CDecisionMakingx::AvoidBall(dbROBOTPOSTURE* robot, dbPOINT ball, dbPOINT pt, dbLRWheelVelocity* pSpeed)
{
	//避开球
	dbPOINT pt1;
	int det1, det2, det3, det4;
	det1 = 20;
	det2 = 40;
	det3 = 25;
	det4 = 30;
	if (fabs(robot->y - ball.y) < det1 && robot->x > ball.x && robot->x < ball.x + det2 && pt.x < ball.x)
	{
		if (ball.y < det3)
		{
			pt1.x = ball.x - 3;
			pt1.y = ball.y + det4;
			if (pt.y < pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
		else if (ball.y > walltop - det3)
		{
			pt1.x = ball.x - 3;
			pt1.y = ball.y - det4;
			if (pt.y > pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
		else if (robot->y >= ball.y)
		{
			pt1.x = ball.x - 3;
			pt1.y = ball.y + det4;
			if (pt.y < pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
		else
		{
			pt1.x = ball.x - 3;
			pt1.y = ball.y - det4;
			if (pt.y > pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
	}
	return 1;
}


//避免小车碰撞
int CDecisionMakingx::AvoidALLRobots(dbROBOTPOSTURE* robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed)
{
	if (samespeed >= 60)
	{
		samespeed = 60;
	}
	//障碍物划分
	dbPOINT Obstacle[24];
	int i;
	for (i = 1; i <= ROBOTAMOUNT; i++)
	{
		Obstacle[i].x = OpponentRobot[i].x;
		Obstacle[i].y = OpponentRobot[i].y;
	}
	for (int j = 1; j <= ROBOTAMOUNT; j++)
	{
		if (Robot[j].x == robot->x && Robot[j].y == robot->y)
			continue;
		else
		{
			Obstacle[i].x = Robot[j].x;
			Obstacle[i].y = Robot[j].y;
			i++;
		}
	}
	int count = 0, flag[10] = { 0 };
	double d_Dist;
	for (i = 1; i < 9; i++)
	{
		for (int j = i + 1; j <= 9; j++)
		{
			//两障碍物间距离
			d_Dist = sqrt((Obstacle[i].x - Obstacle[j].x) * (Obstacle[i].x - Obstacle[j].x)
				+ (Obstacle[i].y - Obstacle[j].y) * (Obstacle[i].y - Obstacle[j].y));
			if (d_Dist < 16)
			{
				//标记连接在一起的障碍物
				if (flag[i] == 0 && flag[j] == 0)
				{
					flag[i] = flag[j] = count + 1;
					count++;
				}
				else if (flag[i] != 0 && flag[j] != 0)
				{
					if (flag[i] > flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else
				{
					if (flag[i] == 0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}

	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[6] = { 12,12,12,12,12,12 };//为11：11备用，5V5只需3个
	dbPOINT CenterPt[6] = { 0 };
	int i_Count[6] = { 0 }, i_ORobotInformation[6] = { 0 };
	for (i = 1; i <= 9; i++)
	{
		switch (flag[i])
		{
			//默认值为0
			//5:5中最多只有2组，11:11中最多则有5组，即需case至5
		case 1:
		{
			CenterPt[1].x += Obstacle[i].x;
			CenterPt[1].y += Obstacle[i].y;
			i_Count[1]++;
			i_ORobotInformation[1] = i;
		}
		break;
		case 2:
		{
			CenterPt[2].x += Obstacle[i].x;
			CenterPt[2].y += Obstacle[i].y;
			i_Count[2]++;
			i_ORobotInformation[2] = i;
		}
		break;
		case 3:
		{
			CenterPt[3].x += Obstacle[i].x;
			CenterPt[3].y += Obstacle[i].y;
			i_Count[3]++;
			i_ORobotInformation[3] = i;
		}
		break;
		case 4:
		{
			CenterPt[4].x += Obstacle[i].x;
			CenterPt[4].y += Obstacle[i].y;
			i_Count[4]++;
			i_ORobotInformation[4] = i;
		}
		break;
		default:
			break;
		}
	}
	//5:5中最多只有2组，11:11中最多则有5组，即需case至5
	//i的循环终点即为所有障碍物数除以2后取整的值
	for (i = 1; i <= 4; i++)
	{
		CenterPt[i].x = CenterPt[i].x / i_Count[i];
		CenterPt[i].y = CenterPt[i].y / i_Count[i];
		radius[i] = 0;
		for (int j = 1; j <= 9; j++)
		{
			if (flag[j] == i && radius[i] < cn_2PointsDist(Obstacle[j], CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j], CenterPt[i]);
			}
		}
		radius[i] = radius[i] + 12;
	}
	//绕开障碍物
	double trantheta, dx, dy, temp = 200;
	int k = 100;//用来记录障碍物
	dbPOINT Robot, ORobot[11];

	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y - robot->y, directionpt.x - robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - pi / 2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for (i = 1; i <= 9; i++)
	{
		if (flag[i] != 0)
		{
			dx = CenterPt[flag[i]].x - robot->x;
			dy = CenterPt[flag[i]].y - robot->y;
		}
		else
		{
			dx = Obstacle[i].x - robot->x;
			dy = Obstacle[i].y - robot->y;
		}
		ORobot[i].x = dx * cos(trantheta) + dy * sin(trantheta);
		ORobot[i].y = -dx * sin(trantheta) + dy * cos(trantheta);
		if (fabs(ORobot[i].x) < radius[flag[i]] && ORobot[i].y > 0 && ORobot[i].y < temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	/////////////////////////避障办法//////////////////////////////////////////
	if (k <= 9 && temp > 0 && temp + 5 < distRobot2Pt(*robot, directionpt))
	{
		dbPOINT pt1, pt2, tranPt1, tranPt2, TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x * cos(trantheta) - pt1.y * sin(trantheta) + robot->x;
		tranPt1.y = pt1.x * sin(trantheta) + pt1.y * cos(trantheta) + robot->y;
		tranPt2.x = pt2.x * cos(trantheta) - pt2.y * sin(trantheta) + robot->x;
		tranPt2.y = pt2.x * sin(trantheta) + pt2.y * cos(trantheta) + robot->y;
		if (ORobot[k].x >= 0)
		{
			TargetPt.x = tranPt1.x;
			TargetPt.y = tranPt1.y;
			bWhitchPt = 1;
		}
		else
		{
			TargetPt.x = tranPt2.x;
			TargetPt.y = tranPt2.y;
			bWhitchPt = 0;
		}
		//出边界处理
		if (TargetPt.x < 8 || TargetPt.x>212 || TargetPt.y < 8 || TargetPt.y>172)
		{
			if (bWhitchPt)
			{
				TargetPt.x = tranPt2.x;
				TargetPt.y = tranPt2.y;
				bWhitchPt = 0;
			}
			else
			{
				TargetPt.x = tranPt1.x;
				TargetPt.y = tranPt1.y;
				bWhitchPt = 1;
			}
		}
		if (ORobot[k].y < 30)
		{
			//两点法
			dbPOINT TempPt1, TempPt2, TranTempPt1, TranTempPt2;
			if (bWhitchPt)
			{
				TempPt1.x = pt1.x;
				TempPt1.y = pt1.y - radius[flag[k]] / 2;
				TempPt2.x = pt1.x;
				TempPt2.y = pt1.y + radius[flag[k]] / 2;
				TranTempPt1.x = TempPt1.x * cos(trantheta) - TempPt1.y * sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x * sin(trantheta) + TempPt1.y * cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x * cos(trantheta) - TempPt2.y * sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x * sin(trantheta) + TempPt2.y * cos(trantheta) + robot->y;
			}
			else
			{
				TempPt1.x = pt2.x;
				TempPt1.y = pt2.y - radius[flag[k]] / 2;
				TempPt2.x = pt2.x;
				TempPt2.y = pt2.y + radius[flag[k]] / 2;
				TranTempPt1.x = TempPt1.x * cos(trantheta) - TempPt1.y * sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x * sin(trantheta) + TempPt1.y * cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x * cos(trantheta) - TempPt2.y * sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x * sin(trantheta) + TempPt2.y * cos(trantheta) + robot->y;
			}
			if (distRobot2Pt(*robot, TranTempPt1) < 10)
				ToPositionPD(robot, TranTempPt2, samespeed, 35, pSpeed);
			else
				ToPositionPD(robot, TranTempPt1, samespeed, 35, pSpeed);
			return 1;
		}
		else//单点法
		{
			ToPositionPD(robot, TargetPt, samespeed, 35, pSpeed);
		}
	}
	else
		//ToPositionPD(robot,directionpt,50,0,pSpeed);
		return 0;
	return 1;
}



//避免小车相撞
int CDecisionMakingx::AvoidALLRobotsM(dbROBOTPOSTURE* robot, dbPOINT directionpt, double samespeed, double endspeed, dbLRWheelVelocity* pSpeed)
{
	if (samespeed >= 100)
	{
		samespeed = 100;	//55
	}

	//障碍物划分
	dbPOINT Obstacle[24];
	int i;
	for (i = 1; i <= ROBOTAMOUNT; i++)
	{
		Obstacle[i].x = OpponentRobot[i].x;
		Obstacle[i].y = OpponentRobot[i].y;
	}
	for (int j = 1; j <= ROBOTAMOUNT; j++)
	{
		if (Robot[j].x == robot->x && Robot[j].y == robot->y)
			continue;
		else
		{
			Obstacle[i].x = Robot[j].x;
			Obstacle[i].y = Robot[j].y;
			i++;
		}
	}
	int count = 0, flag[10] = { 0 };
	double d_Dist;
	for (i = 1; i < 9; i++)
	{
		for (int j = i + 1; j <= 9; j++)
		{
			//两障碍物间距离
			d_Dist = sqrt((Obstacle[i].x - Obstacle[j].x) * (Obstacle[i].x - Obstacle[j].x)
				+ (Obstacle[i].y - Obstacle[j].y) * (Obstacle[i].y - Obstacle[j].y));
			if (d_Dist < 16)
			{
				//标记连接在一起的障碍物
				if (flag[i] == 0 && flag[j] == 0)
				{
					flag[i] = flag[j] = count + 1;
					count++;
				}
				else if (flag[i] != 0 && flag[j] != 0)
				{
					if (flag[i] > flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else
				{
					if (flag[i] == 0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}

	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[6] = { 15,15,15,15,15,15 };//为11：11备用，5V5只需3个	12
	dbPOINT CenterPt[6] = { 0 };
	int i_Count[6] = { 0 }, i_ORobotInformation[6] = { 0 };
	for (i = 1; i <= 9; i++)
	{
		switch (flag[i])
		{
			//默认值为0
			//5:5中最多只有2组，11:11中最多则有5组，即需case至5
		case 1:
		{
			CenterPt[1].x += Obstacle[i].x;
			CenterPt[1].y += Obstacle[i].y;
			i_Count[1]++;
			i_ORobotInformation[1] = i;
		}
		break;
		case 2:
		{
			CenterPt[2].x += Obstacle[i].x;
			CenterPt[2].y += Obstacle[i].y;
			i_Count[2]++;
			i_ORobotInformation[2] = i;
		}
		break;
		case 3:
		{
			CenterPt[3].x += Obstacle[i].x;
			CenterPt[3].y += Obstacle[i].y;
			i_Count[3]++;
			i_ORobotInformation[3] = i;
		}
		break;
		case 4:
		{
			CenterPt[4].x += Obstacle[i].x;
			CenterPt[4].y += Obstacle[i].y;
			i_Count[4]++;
			i_ORobotInformation[4] = i;
		}
		break;
		default:
			break;
		}
	}
	//5:5中最多只有2组，11:11中最多则有5组，即需case至5
	//i的循环终点即为所有障碍物数除以2后取整的值
	for (i = 1; i <= 4; i++)
	{
		CenterPt[i].x = CenterPt[i].x / i_Count[i];
		CenterPt[i].y = CenterPt[i].y / i_Count[i];
		radius[i] = 0;
		for (int j = 1; j <= 9; j++)
		{
			if (flag[j] == i && radius[i] < cn_2PointsDist(Obstacle[j], CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j], CenterPt[i]);
			}
		}
		radius[i] = radius[i] + 12;
	}
	//绕开障碍物
	double trantheta, dx, dy, temp = 200;
	int k = 100;	//用来记录障碍物
	dbPOINT Robot, ORobot[11];

	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y - robot->y, directionpt.x - robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - pi / 2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for (i = 1; i <= 9; i++)
	{
		if (flag[i] != 0)
		{
			dx = CenterPt[flag[i]].x - robot->x;
			dy = CenterPt[flag[i]].y - robot->y;
		}
		else
		{
			dx = Obstacle[i].x - robot->x;
			dy = Obstacle[i].y - robot->y;
		}
		ORobot[i].x = dx * cos(trantheta) + dy * sin(trantheta);
		ORobot[i].y = -dx * sin(trantheta) + dy * cos(trantheta);
		if (fabs(ORobot[i].x) < radius[flag[i]] && ORobot[i].y > 0 && ORobot[i].y < temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	/////////////////////////避障办法//////////////////////////////////////////
	if (k <= 9 && temp > 0 && temp + 5 < distRobot2Pt(*robot, directionpt))
	{
		dbPOINT pt1, pt2, tranPt1, tranPt2, TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x * cos(trantheta) - pt1.y * sin(trantheta) + robot->x;
		tranPt1.y = pt1.x * sin(trantheta) + pt1.y * cos(trantheta) + robot->y;
		tranPt2.x = pt2.x * cos(trantheta) - pt2.y * sin(trantheta) + robot->x;
		tranPt2.y = pt2.x * sin(trantheta) + pt2.y * cos(trantheta) + robot->y;
		if (ORobot[k].x >= 0)
		{
			TargetPt.x = tranPt1.x;
			TargetPt.y = tranPt1.y;
			bWhitchPt = 1;
		}
		else
		{
			TargetPt.x = tranPt2.x;
			TargetPt.y = tranPt2.y;
			bWhitchPt = 0;
		}
		//出边界处理
		if (TargetPt.x < 8 || TargetPt.x>212 || TargetPt.y < 8 || TargetPt.y>172)
		{
			if (bWhitchPt)
			{
				TargetPt.x = tranPt2.x;
				TargetPt.y = tranPt2.y;
				bWhitchPt = 0;
			}
			else
			{
				TargetPt.x = tranPt1.x;
				TargetPt.y = tranPt1.y;
				bWhitchPt = 1;
			}
		}
		if (ORobot[k].y < 20)
		{
			//两点法
			dbPOINT TempPt1, TempPt2, TranTempPt1, TranTempPt2;
			if (bWhitchPt)
			{
				TempPt1.x = pt1.x;
				TempPt1.y = pt1.y - radius[flag[k]] / 2;
				TempPt2.x = pt1.x;
				TempPt2.y = pt1.y + radius[flag[k]] / 2;
				TranTempPt1.x = TempPt1.x * cos(trantheta) - TempPt1.y * sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x * sin(trantheta) + TempPt1.y * cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x * cos(trantheta) - TempPt2.y * sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x * sin(trantheta) + TempPt2.y * cos(trantheta) + robot->y;
			}
			else
			{
				TempPt1.x = pt2.x;
				TempPt1.y = pt2.y - radius[flag[k]] / 2;
				TempPt2.x = pt2.x;
				TempPt2.y = pt2.y + radius[flag[k]] / 2;
				TranTempPt1.x = TempPt1.x * cos(trantheta) - TempPt1.y * sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x * sin(trantheta) + TempPt1.y * cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x * cos(trantheta) - TempPt2.y * sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x * sin(trantheta) + TempPt2.y * cos(trantheta) + robot->y;
			}


			if (distRobot2Pt(*robot, TranTempPt1) < 20)	//10
				//	ToPositionPD(robot,TranTempPt2,samespeed,30,pSpeed);
				ToPositionPD(robot, TranTempPt2, 70, 30, pSpeed);
			else
				//	ToPositionPD(robot,TranTempPt1,samespeed,30,pSpeed);
				ToPositionPD(robot, TranTempPt2, 70, 30, pSpeed);
			return 1;
		}
		else//单点法
		{
			//	ToPositionPD(robot,TargetPt,samespeed,30,pSpeed);
			ToPositionPD(robot, TargetPt, 70, 30, pSpeed);
		}
	}
	else
		ToPositionPD(robot, directionpt, samespeed + 20, endspeed, pSpeed);
	//ToPositionN(robot,directionpt,50,pSpeed);
	return 0;
	return 1;
}


int CDecisionMakingx::New_toPosition(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed)
{
	Formulation up_Line, down_Line, mid_Line;
	dbPOINT Perpendpoint;
	dbPOINT cs_tempt, Pt, w_tempt;
	dbPOINT cs_pt1, cs_pt2;
	CIRCLEFORMULATION cs_circle;
	double ball_tar_dis;
	Pt.x = robot->x;
	Pt.y = robot->y;
	dbPOINT mid_oppgoalpoint;
	dbPOINT up_oppgoalpoint;
	dbPOINT dowm_oppgoalpoint;
	dbPOINT goal;
	goal.x = 230;
	goal.y = 90;

	up_oppgoalpoint.x = 220;
	up_oppgoalpoint.y = 110;
	dowm_oppgoalpoint.x = 220;
	dowm_oppgoalpoint.y = 70;
	mid_oppgoalpoint.x = 230;
	mid_oppgoalpoint.y = 90;

	//下界点与球的连线的垂线
	cn_PointPerpendLine(ball, ball, dowm_oppgoalpoint, &down_Line, &Perpendpoint);
	//上界点与球的连线垂线
	cn_PointPerpendLine(ball, ball, up_oppgoalpoint, &up_Line, &Perpendpoint);
	//门点与球的连线的垂线
	cn_PointPerpendLine(ball, ball, mid_oppgoalpoint, &mid_Line, &Perpendpoint);


	//坐标变换
	double theta, dx, dy, dx1, dy1;
	theta = atan2(ball.y - mid_oppgoalpoint.y, ball.x - mid_oppgoalpoint.x);
	theta = cn_AngleTrim2PI(theta);
	dx = Pt.x - ball.x;
	dy = Pt.y - ball.y;
	dy1 = dx * cos(theta - pi / 2) + dy * sin(theta - pi / 2);
	dx1 = dx * sin(theta - pi / 2) - dy * cos(theta - pi / 2);
	if (dx1 > 0)
	{
		Formulation line_car, targetline;
		dbPOINT target, target1, virtual_ball, cs_tempt1, cs_tempt2;
		cs_circle.x = ball.x;
		cs_circle.y = ball.y;
		cs_circle.r = 20;
		if (new_style_r == 1)
			cs_circle.r = 35;
		if (new_style_r == 2)
			cs_circle.r = 30;
		cn_LineCircleCross(&up_Line, &cs_circle, &cs_pt1, &cs_pt2);

		dx = cs_pt1.x - ball.x;
		dy = cs_pt1.y - ball.y;
		dy1 = dx * cos(theta - pi / 2) + dy * sin(theta - pi / 2);
		dx1 = dx * sin(theta - pi / 2) - dy * cos(theta - pi / 2);
		if (dx1 < 0)
		{
			cs_tempt1.x = cs_pt1.x - 12;
			cs_tempt1.y = cs_pt1.y;
		}
		else
		{
			cs_tempt1.x = cs_pt2.x - 12;
			cs_tempt1.y = cs_pt2.y;
		}

		cn_LineCircleCross(&down_Line, &cs_circle, &cs_pt1, &cs_pt2);
		dx = cs_pt1.x - ball.x;
		dy = cs_pt1.y - ball.y;
		dy1 = dx * cos(theta - pi / 2) + dy * sin(theta - pi / 2);
		dx1 = dx * sin(theta - pi / 2) - dy * cos(theta - pi / 2);
		if (dx1 < 0)
		{
			cs_tempt2.x = cs_pt1.x - 12;
			cs_tempt2.y = cs_pt1.y;
		}
		else
		{
			cs_tempt2.x = cs_pt2.x - 12;
			cs_tempt2.y = cs_pt2.y;
		}


		cn_2PointPerpendLine(Pt, ball, &targetline, &target1);//求球与车的中垂线

		cn_2LinesCrossPoint(&targetline, &mid_Line, &target);//求中垂线与中线垂线的交点

		if (cn_2PointsDist(target, cs_tempt1) < cn_2PointsDist(target, cs_tempt2))
		{
			virtual_ball = cs_tempt1;
		}
		else
		{
			virtual_ball = cs_tempt2;
		}
		cs_tempt = virtual_ball;
		//   cn_2PointPerpendLine(target,virtual_ball,&targetline,&target1);
		//   cn_2PointPerpendLine(target1,virtual_ball,&targetline,&cs_tempt);
	}
	else
	{
		dbPOINT target1, target2;

		Formulation Line1, Line2, targetline;
		double ball_robot_dis;
		cn_2PointPerpendLine(Pt, ball, &targetline, &cs_tempt);///球与车的连线的中垂线targetline

		StdLineForm(ball, dowm_oppgoalpoint, &Line1);     //下门点与球的连线
		StdLineForm(ball, up_oppgoalpoint, &Line2);       //上门点与球的连线
		cn_2LinesCrossPoint(&targetline, &Line1, &target1);//中垂线与Line1的交点
		cn_2LinesCrossPoint(&targetline, &Line2, &target2);//中垂线与Line2的交点
		//目标点矫正

		if (target1.x > ball.x)
		{
			ball_tar_dis = cn_2PointsDist(ball, target1);
			cs_circle.x = ball.x;
			cs_circle.y = ball.y;
			cs_circle.r = ball_tar_dis;
			cn_LineCircleCross(&Line1, &cs_circle, &cs_pt1, &cs_pt2);
			if (cn_2PointsDist(cs_pt1, target1) > cn_2PointsDist(cs_pt2, target1))
			{
				target1 = cs_pt1;
			}
			else
			{
				target1 = cs_pt2;
			}
		}
		if (target2.x > ball.x)
		{
			ball_tar_dis = cn_2PointsDist(ball, target2);
			cs_circle.x = ball.x;
			cs_circle.y = ball.y;
			cs_circle.r = ball_tar_dis;
			cn_LineCircleCross(&Line2, &cs_circle, &cs_pt1, &cs_pt2);
			if (cn_2PointsDist(cs_pt1, target2) > cn_2PointsDist(cs_pt2, target2))
			{
				target2 = cs_pt1;
			}
			else
			{
				target2 = cs_pt2;
			}
		}
		cn_2PointPerpendLine(target2, target1, &targetline, &w_tempt);//Line2与Line1的中点cs_tempt
		cn_2Points_a_equalPoint(w_tempt, ball, 1.33, cs_tempt);	//取等份点
		//限位处理
		if (cn_2PointsDist(ball, cs_tempt) > 50)
		{
			Formulation b2rline;
			StdLineForm(ball, cs_tempt, &b2rline);
			ball_tar_dis = 45;
			//求中点
			cs_circle.x = ball.x;
			cs_circle.y = ball.y;
			cs_circle.r = ball_tar_dis;
			cn_LineCircleCross(&b2rline, &cs_circle, &cs_pt1, &cs_pt2);
			if (cn_2PointsDist(cs_tempt, cs_pt1) < cn_2PointsDist(cs_tempt, cs_pt2))
			{
				cs_tempt = cs_pt1;
			}
			else
			{
				cs_tempt = cs_pt2;
			}
		}
		if (cn_2PointsDist(ball, Pt) < 20/*&&Flag_run != 1*/)//处理球横向跑时的情况
		{
			CS_CurveShoot(1, robot, ball, mid_oppgoalpoint, 50, pSpeed);
			return 1;
		}
		/*		   if(Flag_run == 1)//处理3区角度较好时的情况
				   {
						ToPositionPD1(robot,cs_tempt,60, 10+25*ballCharacter.velocity,pSpeed);//跟着球减速
						New_EndProcess(1,robot,goal,ball,pSpeed);
						return 1;
				   }*/
		ToPositionPD1(robot, cs_tempt, 70, 15 + 25 * ballCharacter.velocity, pSpeed);//跟着球减速
		return 1;
	}
	if (cs_tempt.x < 6)
		cs_tempt.x = 6;
	else if (cs_tempt.x > 214)
		cs_tempt.x = 214;
	if (cs_tempt.y < 6)
		cs_tempt.y = 6;
	else if (cs_tempt.y > 174)
		cs_tempt.y = 174;
	//  ToPositionN(robot,cs_tempt,60,pSpeed);
	ToPositionPD(robot, cs_tempt, 95, 15 + 25 * ballCharacter.velocity, pSpeed);

	return 1;
}


////////////////////////////////////////////////////////////////////////////////////////////////////////////
//********************************************底层函数***************************************************//
///////////////////////////////////////////////////////////////////////////////////////////////////////////

//根据球的位置，决定上/下斜冲射门角色（30/31号角色）
int  CDecisionMakingx::GetChgCharacter(BallInformation ball, int curCharacter)
{
	if (m_chgCharacter == 0) m_chgCharacter = curCharacter;
	else
	{
		if (m_chgCharacter == 30)
		{
			if (ball.y > 125) m_chgCharacter = 31;

		}
		else  //==31
		{
			if (ball.y < 55) m_chgCharacter = 30;
		}
	}
	return   m_chgCharacter;
}

//得到用于跑点决策的区域号（8个分区）
int CDecisionMakingx::GetBoundAreaNo(dbPOINT pt)
{
	int	boundAreaNO1;
	if (pt.y > walltop / 2)
	{
		if (pt.x < 15)//pt.y<walltop-7&&
			boundAreaNO1 = 1;
		else if (pt.y > walltop - 15)
			boundAreaNO1 = 2;
		else if (pt.x > wallright - 15)
			boundAreaNO1 = 3;
		else
			boundAreaNO1 = 7;
	}
	else
	{
		if (pt.x < 15)//pt.y>7&&
			boundAreaNO1 = 4;
		else if (pt.y < 15)//
			boundAreaNO1 = 5;
		else if (pt.x > wallright - 15)
			boundAreaNO1 = 6;
		else
			boundAreaNO1 = 8;
	}
	return boundAreaNO1;
}

//射门和类似角色判断函数(打分与 到目标点的距离和角度偏差 有关)
double CDecisionMakingx::GetCharPerformance(int no, RobotInford myRobot, dbPOINT ball, dbPOINT dpt)
{
	double	k, dist, angle1, angle, angle2, result, k1;
	dbPOINT rpt;
	angle2 = cn_AngleTrim2PI(myRobot.theta);
	rpt.x = myRobot.x;
	rpt.y = myRobot.y;

	angle = Getpt2ptAngle(ball, dpt);
	angle1 = Getpt2ptAngle(rpt, ball);
	angle = angle - angle1;
	angle2 = angle1 - angle2;
	angle2 = cn_AngleTrim2PI(angle2);

	if (angle2 > pi)
		angle2 = 2 * pi - angle2;
	if (angle2 > pi / 2)
		angle2 = pi - angle2;

	angle = cn_AngleTrim2PI(angle);

	if (angle > pi)
		angle = 2 * pi - angle;

	k = 20;
	if (no == 5)
		k = 10;
	k1 = 2;

	dist = distRobot2Pt(myRobot, ball);

	result = float(k * angle + dist);
	result += k1 * angle2;

	return result;
}

//得到（执行某一动作的最优）机器人号码
int CDecisionMakingx::GetBestRobot(double Performance[12], int charNo)
{
	double	temp;
	temp = 100000;
	int BestRobotNo;
	BestRobotNo = 0;
	for (int tempi = 1; tempi < ROBOTAMOUNT; tempi++)
	{

		/*if(oldResult[tempi] == charNo)
		{
			if(perfRecord[tempi]<=Performance[tempi]&&Performance[tempi]>5)
				effecChar[charNo]++;
			else effecChar[charNo] = 0;
			if(effecChar[charNo]<20)
				Performance[tempi] *= .95;//用5%作为裕量
			else
			{
				Performance[tempi] *= 200.0;//如果连续多次角色判断函数增大，取消优先权
				effecChar[charNo] = 0;
			}
		}*/
		//求最小值
		if (temp > Performance[tempi])
		{
			temp = Performance[tempi];
			BestRobotNo = tempi;
		}
	}
	perfRecord[BestRobotNo] = Performance[BestRobotNo];
	return BestRobotNo;
}

//本函数用于使小车的方向以给定的时钟方向快速转到所（指向）要求的角度方向
//Robot为小车的位置信息，Angle为目标角度，Speed为返回的左右轮速
//pPD为比例、微分调节参数结构
int CDecisionMakingx::TurnToAnglePD(dbROBOTPOSTURE* pRobot, double dbAngle, int clock, dbLRWheelVelocity* pSpeed)
{
	double Difference, SameSpeed;
	int Quadrant;
	Difference = pRobot->theta - dbAngle;
	Difference = cn_AngleTrim2PI(Difference);
	double deadzone = Difference;
	if (2 * pi - Difference < deadzone) deadzone = 2 * pi - Difference;	// 转过头一点也算到位
	if (clock == NOCLOCK && fabs(pi - Difference) < deadzone) deadzone = fabs(pi - Difference);	// 不限方向时车尾对准也算到位
	if (deadzone <= m_AngleParameter.AngleError)//判断是否在角度误差限之内
	{
		pSpeed->LeftValue = 0.;
		pSpeed->RightValue = 0.;
		return 1;
	}
	if (clock == ANTICLOCK)
		Difference = 2 * pi - Difference;
	else if (clock == NOCLOCK)
	{
		if (Difference >= 0 && Difference < pi / 2)//判断角度差所在象限
			Quadrant = 1;
		else if (Difference >= pi / 2 && Difference < pi)
		{
			Quadrant = 2;
			Difference = pi - Difference;
		}
		else if (Difference >= pi && Difference < 3 * pi / 2)
		{
			Quadrant = 3;
			Difference = Difference - pi;
		}
		else
		{
			Quadrant = 4;
			Difference = 2 * pi - Difference;
		}
	}
	//此处进行PD调节
	if (clock == 0)
		m_AngleParameter.Kp = 18.5;
	SameSpeed = m_AngleParameter.Kp * Difference + m_AngleParameter.Kd * (Difference - m_Front);//车速的调节与指向目标位置的角度偏差有关
	if (SameSpeed > m_AngleParameter.MaxAngleSpeed)
		SameSpeed = m_AngleParameter.MaxAngleSpeed;
	m_Front = Difference;
	if (clock == CLOCKWISE)
	{
		pSpeed->LeftValue = SameSpeed;
		pSpeed->RightValue = -SameSpeed;
	}
	else if (clock == ANTICLOCK)
	{
		pSpeed->LeftValue = -SameSpeed;
		pSpeed->RightValue = SameSpeed;
	}
	else
	{
		switch (Quadrant)
		{
		case 1://顺时针旋转 
		case 3:
		{
			pSpeed->LeftValue = SameSpeed;
			pSpeed->RightValue = -SameSpeed;
			break;
		}
		case 2://逆时针旋转
		case 4:
		{
			pSpeed->LeftValue = -SameSpeed;
			pSpeed->RightValue = SameSpeed;
			break;
		}
		}
	}
	return 1;
}

//圆弧运动绕过障碍物
bool CDecisionMakingx::CirclePassTargetlbj(dbROBOTPOSTURE* robot, dbPOINT Object, dbPOINT Object_Next,
	int clock, dbLRWheelVelocity* pSpeed)
{
	int& flag_circle = m_flagCircle;
	double dist = distRobot2Pt(*robot, Object);//机器人与障碍的距离。
	double circle_r;
	if (celue2 == 2)/////半径改完后，必须修改对应的速度！
		circle_r = r2;//20//22(稳定)//23                              ##########################修改半径(策略2)###############################
	//策略2是重点；这里的半径可能要修改；


	if (celue1 == 1)/////策略1：半径改完后，必须修改对应的速度！
		circle_r = r2;                                             // ##########################修改半径（策略1）###############################


	dbPOINT robotpt;
	robotpt.x = robot->x;
	robotpt.y = robot->y;
	double anglerobot = robot->theta;
	double disireangle = 0;
	if (clock == 1)//车逆时针绕过障碍物
	{
		if (dist > circle_r)//机器人与障碍物的距离大于圆的半径
		{
			CircleFormulation circle1, circle2;//以障碍物为圆心，自定义的circle_r为半径作圆
			circle1.x = Object.x;
			circle1.y = Object.y;
			circle1.r = circle_r;

			circle2.x = (Object.x + robot->x) / 2;//以机器人与障碍物的中点为圆心，距离为直径作圆（与圆1的交点为圆轨迹的切点，进入/离开圆弧）
			circle2.y = (Object.y + robot->y) / 2;
			circle2.r = cn_2PointsDist(Object, robotpt) / 2;
			dbPOINT point1, point2;
			cn_2CirclesCross(&circle1, &circle2, &point1, &point2);
			dbPOINT targetpt;
			double angle = cn_LineAngle(robotpt, point1);
			angle = cn_AngleTrim2PI(angle);
			double angler2t = cn_LineAngle(robotpt, Object);
			angle = cn_AngleTrim2PI(angle - angler2t);//车、障碍物连线  与 车、POINT1连线的夹角
			if (angle < pi)
				targetpt = point1;
			else
				targetpt = point2;
			disireangle = cn_LineAngle(robotpt, targetpt);
		}
		else
		{
			double angle_1 = cn_LineAngle(Object, robotpt);
			double angle_2 = cn_LineAngle(Object, robotpt) - 0.5 * pi;
			if (dist < 8)//8
				disireangle = angle_1;
			else
			{
				double k;
				k = (circle_r - dist) / 14;//14
				disireangle = 0.05 * k * pi + angle_2;//0.05*k*pi  // 角度偏差与距离成正比，随时间变化而变化的曲线的形成
			}
		}
		double angle_O2r = cn_LineAngle(Object, robotpt);
		double angle_O2O_N = cn_LineAngle(Object, Object_Next);
		double angle_ee = cn_AngleTrim2PI(angle_O2r - angle_O2O_N);
		if (angle_ee > 1.8 * pi)
			flag_circle = 1;
		if (angle_ee < 0.5 * pi && flag_circle == 1)
		{
			flag_circle = 0;
			return true;
		}
	}
	else if (clock == -1)//车顺时针绕过障碍物
	{
		if (dist > circle_r)
		{
			CircleFormulation circle1, circle2;
			circle1.x = Object.x;
			circle1.y = Object.y;
			circle1.r = circle_r;

			circle2.x = (Object.x + robot->x) / 2;
			circle2.y = (Object.y + robot->y) / 2;
			circle2.r = cn_2PointsDist(Object, robotpt) / 2;
			dbPOINT point1, point2;
			cn_2CirclesCross(&circle1, &circle2, &point1, &point2);
			dbPOINT targetpt;
			double angle = cn_LineAngle(robotpt, point1);
			angle = cn_AngleTrim2PI(angle);
			double angler2t = cn_LineAngle(robotpt, Object);
			angle = cn_AngleTrim2PI(angle - angler2t);
			if (angle > pi)
				targetpt = point1;
			else
				targetpt = point2;
			disireangle = cn_LineAngle(robotpt, targetpt);
		}
		else
		{
			double angle_1 = cn_LineAngle(Object, robotpt);
			double angle_2 = cn_LineAngle(Object, robotpt) + 0.5 * pi;//与逆时针避障（-0.5*pi）的区别//车的速度方向垂直于车、障碍物的连线
			if (dist < 8)
				disireangle = angle_1;
			else
			{
				double k;
				k = (circle_r - dist) / 14;//14
				disireangle = angle_2 - 0.05 * pi * k;//0.05*pi*k
			}
		}
		double angle_O2r = cn_LineAngle(Object, robotpt);//车与障碍物的连线L1
		double angle_O2O_N = cn_LineAngle(Object, Object_Next);//当前障碍物与下一个障碍物的连线L2
		double angle_ee = cn_AngleTrim2PI(angle_O2r - angle_O2O_N);
		if (angle_ee < 0.2 * pi)
			flag_circle = 1;
		if (angle_ee > 1.5 * pi && flag_circle == 1)//angle_ee>1.5*pi用L1与L2的夹角判断表示小车已经完成绕障
		{
			flag_circle = 0;
			return true;
		}
	}
	double samespeed;
	double kp4new;
	if (celue2 == 2)//策略2比策略1要快，转弯半径小
	{
		samespeed = SpeedLine;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		;//70/55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！  // ##########################修改速度（策略2）###############################
		//策略2的速度是重点；比赛时可能要修改；
		kp4new = 25;//20;//25//16//这是调整的比例系数；比赛时可能要修改；
		if (dist < (samespeed / 2))
			samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		if (samespeed < SpeedCircle)
			samespeed = SpeedCircle;//40这是绕圆的速度，比赛时可能要修改；

		//samespeed = SpeedLine;//70/55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！  // ##########################修改速度（策略2）###############################
		////策略2的速度是重点；比赛时可能要修改；
		//kp4new = 25;//20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//if (dist < (samespeed / 2))
		//	samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//if (samespeed < SpeedCircle)
		//	samespeed = 40;//40这是绕圆的速度，比赛时可能要修改；

	}



	if (celue1 == 1)
	{
		//samespeed = 76;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		//kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//if (dist < (samespeed / 2))
		//	samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//if (samespeed < 56)
		//	samespeed = 56;//40 这是绕圆的速度，比赛时可能要修改；50 12.3

		//if (ObjectNo == 2 || ObjectNo == 5)
		//{
		//	samespeed = SpeedLine;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		//	kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//	if (dist < (samespeed / 2))
		//		samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//	if (samespeed < 50)
		//		samespeed = 50;//40 这是绕圆的速度，比赛时可能要修改；50 12.3
		//}
		//else
		//{
		samespeed = SpeedLine;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		if (dist < (samespeed / 2))
			samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		if (samespeed < SpeedCircle)
			samespeed = SpeedCircle;//40 这是绕圆的速度，比赛时可能要修改；50 12.3
		//}

	}




	double Angle_e, speed_e;
	double la = 0.5 * pi;///0.5*pi//0.8*pi//1.2
	double LA = 1.2 * pi;
	double ka = samespeed;


	Angle_e = anglerobot - disireangle;//车与目标点的连线 与 车身角度 的夹角
	Angle_e = cn_AngleTrim2PI(Angle_e);

	if (Angle_e <= pi / 2)			//角度偏差小于90°，顺时针正向曲线运动
	{
		speed_e = kp4new * Angle_e;   //kp4new=20（策略1）或25（策略2）
		if (fabs(Angle_e) > la)
			samespeed = 0;//角度过大停下来调整
		else
			samespeed = ka * (LA - fabs(Angle_e)) / LA;//随角度偏差的减小，车速增大至ka

		pSpeed->LeftValue = samespeed + speed_e / 2;//顺时针曲线
		pSpeed->RightValue = samespeed - speed_e / 2;
	}
	else if (Angle_e <= pi)  //角度偏差大于90°小于180°，逆时针曲线负向运动
	{
		speed_e = kp4new * (pi - Angle_e);
		if (fabs(pi - Angle_e) > la)
			samespeed = 0;
		else
			samespeed = ka * (LA - fabs(pi - Angle_e)) / LA;

		pSpeed->LeftValue = samespeed + speed_e / 2;
		pSpeed->RightValue = samespeed - speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else if (Angle_e < 3 * pi / 2)  //角度偏差大于180°小于270°，顺时针曲线负向运动
	{
		speed_e = kp4new * (Angle_e - pi);
		if (fabs(Angle_e - pi) > la)
			samespeed = 0;
		else
			samespeed = ka * (LA - fabs(Angle_e - pi)) / LA;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else           //角度偏差大于270°小于360°，逆时针曲线正向运动
	{
		speed_e = kp4new * (2 * pi - Angle_e);
		if (fabs(2 * pi - Angle_e) > la)
			samespeed = 0;
		else
			samespeed = ka * (LA - fabs(2 * pi - Angle_e)) / LA;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
	}
	return false;
}

bool CDecisionMakingx::CirclePassTargetlbj_M2(dbROBOTPOSTURE* robot, dbPOINT Object, dbPOINT Object_Next,
	int clock, dbLRWheelVelocity* pSpeed)
{
	int& flag_circle = m_flagCircle;
	double dist = distRobot2Pt(*robot, Object);//机器人与障碍的距离。
	double circle_r;
	if (celue2 == 2)/////半径改完后，必须修改对应的速度！
		circle_r = r2;//20//22(稳定)//23                              ##########################修改半径(策略2)###############################
	//策略2是重点；这里的半径可能要修改；


	if (celue1 == 1)/////策略1：半径改完后，必须修改对应的速度！
		circle_r = 12;                                             // ##########################修改半径（策略1）###############################


	m_auditReason=dist>circle_r?"circle_tangent":dist<8?"circle_escape":"circle_radial";
	m_audit["object_before"]=ObjectNo; m_audit["center_x"]=Object.x;m_audit["center_y"]=Object.y;
	m_audit["next_x"]=Object_Next.x;m_audit["next_y"]=Object_Next.y;m_audit["distance_cm"]=dist;
	m_audit["radius_cm"]=circle_r;m_audit["radial_error_cm"]=dist-circle_r;m_audit["direction"]=clock;
	m_audit["exit_flag_before"]=flag_circle;
	dbPOINT robotpt;
	robotpt.x = robot->x;
	robotpt.y = robot->y;
	double anglerobot = robot->theta;
	double disireangle;
	if (clock == 1)//车逆时针绕过障碍物
	{
		if (dist > circle_r)//机器人与障碍物的距离大于圆的半径
		{
			CircleFormulation circle1, circle2;//以障碍物为圆心，自定义的circle_r为半径作圆
			circle1.x = Object.x;
			circle1.y = Object.y;
			circle1.r = circle_r;

			circle2.x = (Object.x + robot->x) / 2;//以机器人与障碍物的中点为圆心，距离为直径作圆（与圆1的交点为圆轨迹的切点，进入/离开圆弧）
			circle2.y = (Object.y + robot->y) / 2;
			circle2.r = cn_2PointsDist(Object, robotpt) / 2;
			dbPOINT point1, point2;
			cn_2CirclesCross(&circle1, &circle2, &point1, &point2);
			dbPOINT targetpt;
			double angle = cn_LineAngle(robotpt, point1);
			angle = cn_AngleTrim2PI(angle);
			double angler2t = cn_LineAngle(robotpt, Object);
			angle = cn_AngleTrim2PI(angle - angler2t);//车、障碍物连线  与 车、POINT1连线的夹角
			if (angle < pi)
				targetpt = point1;
			else
				targetpt = point2;
			disireangle = cn_LineAngle(robotpt, targetpt);
			//pt = targetpt;
		}
		else
		{
			double angle_1 = cn_LineAngle(Object, robotpt);
			double angle_2 = cn_LineAngle(Object, robotpt) - 0.5 * pi;
			if (dist < 8)//8
				disireangle = angle_1;
			else
			{
				double k;
				k = (circle_r - dist) / 14;//14
				disireangle = 0.05 * k * pi + angle_2;//0.05*k*pi  // 角度偏差与距离成正比，随时间变化而变化的曲线的形成
			}
		}
        if(m_controlFixes && dist<=circle_r) {
            const double radial=cn_LineAngle(Object,robotpt);
            const double tangent=radial-clock*.5*pi;
            const double correction=clock*.05*pi*(circle_r-dist)/14;
            const double orbit=tangent+correction;
            double escape=std::clamp((8.0-dist)/4.0,0.0,1.0);
            escape=escape*escape*(3-2*escape);
            disireangle=orbit+escape*std::remainder(radial-orbit,2*pi);
            m_audit["escape_blend"]=escape;
            m_auditReason="circle_continuous_recovery";
        }
		double angle_O2r = cn_LineAngle(Object, robotpt);
		double angle_O2O_N = cn_LineAngle(Object, Object_Next);
		double angle_ee = cn_AngleTrim2PI(angle_O2r - angle_O2O_N);
		if (angle_ee > 1.8 * pi)
			flag_circle = 1;
		if (angle_ee < 0.5 * pi && flag_circle == 1)
		{
			flag_circle = 0;
			m_auditReason="circle_exit_sector";m_audit["exit_sector_angle"]=angle_ee;
			return true;
		}
	}
	else if (clock == -1)//车顺时针绕过障碍物
	{
		if (dist > circle_r)
		{
			CircleFormulation circle1, circle2;
			circle1.x = Object.x;
			circle1.y = Object.y;
			circle1.r = circle_r;

			circle2.x = (Object.x + robot->x) / 2;
			circle2.y = (Object.y + robot->y) / 2;
			circle2.r = cn_2PointsDist(Object, robotpt) / 2;
			dbPOINT point1, point2;
			cn_2CirclesCross(&circle1, &circle2, &point1, &point2);
			dbPOINT targetpt;
			double angle = cn_LineAngle(robotpt, point1);
			angle = cn_AngleTrim2PI(angle);
			double angler2t = cn_LineAngle(robotpt, Object);
			angle = cn_AngleTrim2PI(angle - angler2t);
			if (angle > pi)
				targetpt = point1;
			else
				targetpt = point2;
			disireangle = cn_LineAngle(robotpt, targetpt);
		}
		else
		{
			double angle_1 = cn_LineAngle(Object, robotpt);
			double angle_2 = cn_LineAngle(Object, robotpt) + 0.5 * pi;//与逆时针避障（-0.5*pi）的区别//车的速度方向垂直于车、障碍物的连线
			if (dist < 8)
				disireangle = angle_1;
			else
			{
				double k;
				k = (circle_r - dist) / 14;//14
				disireangle = angle_2 - 0.05 * pi * k;//0.05*pi*k
			}
		}
        if(m_controlFixes && dist<=circle_r) {
            const double radial=cn_LineAngle(Object,robotpt);
            const double tangent=radial-clock*.5*pi;
            const double correction=clock*.05*pi*(circle_r-dist)/14;
            const double orbit=tangent+correction;
            double escape=std::clamp((8.0-dist)/4.0,0.0,1.0);
            escape=escape*escape*(3-2*escape);
            disireangle=orbit+escape*std::remainder(radial-orbit,2*pi);
            m_audit["escape_blend"]=escape;
            m_auditReason="circle_continuous_recovery";
        }
		double angle_O2r = cn_LineAngle(Object, robotpt);//车与障碍物的连线L1
		double angle_O2O_N = cn_LineAngle(Object, Object_Next);//当前障碍物与下一个障碍物的连线L2
		double angle_ee = cn_AngleTrim2PI(angle_O2r - angle_O2O_N);
		if (angle_ee < 0.2 * pi)
			flag_circle = 1;
		if (angle_ee > 1.5 * pi && flag_circle == 1)//angle_ee>1.5*pi用L1与L2的夹角判断表示小车已经完成绕障
		{
			flag_circle = 0;
			m_auditReason="circle_exit_sector";m_audit["exit_sector_angle"]=angle_ee;
			return true;
		}
	}
	double samespeed;
	double kp4new;
	if (celue2 == 2)//策略2比策略1要快，转弯半径小
	{
		samespeed = SpeedLine;//70/55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！  // ##########################修改速度（策略2）###############################
		//策略2的速度是重点；比赛时可能要修改；
		kp4new = 25;//20;//25//16//这是调整的比例系数；比赛时可能要修改；
		if (dist < (samespeed / 2))
			samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		if (samespeed < SpeedCircle)
			samespeed = SpeedCircle;//40这是绕圆的速度，比赛时可能要修改；

	}



	if (celue1 == 1)
	{
		//samespeed = 80;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		//kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//if (dist < (samespeed / 2))
		//	samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//if (samespeed < 56)
		//	samespeed = 56;//40 这是绕圆的速度，比赛时可能要修改；50 12.3

		//samespeed = SpeedLine;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		//kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//if (dist < (samespeed / 2))
		//	samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//if (samespeed < SpeedCircle)
		//	samespeed = SpeedCircle;//40 这是绕圆的速度，比赛时可能要修改；50 12.3

		//if (ObjectNo == 5)
		//{
		//	samespeed = SpeedLine;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		//	kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//	if (dist < (samespeed / 2))
		//		samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//	if (samespeed < 56)
		//		samespeed = 56;//40 这是绕圆的速度，比赛时可能要修改；50 12.3
		//}
		//else 
		//if (ObjectNo == 5)
		//{
		//	samespeed = 75;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		//	kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//	if (dist < (samespeed / 2))
		//		samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//	if (samespeed < 50)
		//		samespeed = 50;//40 这是绕圆的速度，比赛时可能要修改；50 12.3
		//}
		//else if (ObjectNo == 2 || ObjectNo == 3)
		//{
		//	samespeed = SpeedLine;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		//	kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		//	if (dist < (samespeed / 2))
		//		samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		//	if (samespeed < 58)
		//		samespeed = 58;//40 这是绕圆的速度，比赛时可能要修改；50 12.3
		//}
		//else
		//{
		/*if(ObjectNo == 5)
		{
			circle_r = 17;
		}*/
		samespeed = SpeedLine;//70  55(稳定)//50(最初)/////半径改完后，必须修改对应的速度！// ##########################修改速度（策略1）###############################
		kp4new = 20;//25//16//这是调整的比例系数；比赛时可能要修改；
		if (dist < (samespeed / 2))
			samespeed = samespeed * 5 / 7 * dist / (samespeed / 2);
		if (samespeed < SpeedCircle)
			samespeed = SpeedCircle;//40 这是绕圆的速度，比赛时可能要修改；50 12.3
		//}


	}




	double Angle_e, speed_e;
	double la = 0.5 * pi;///0.5*pi//0.8*pi//1.2
	double LA = 1.2 * pi;
	double ka = samespeed;


    if(m_enableTransitions || m_prepareFinalShot) {
        // Anticipate the following tangent in the final exit sector, then carry
        // the heading continuously across the object-number transition.
        const double rel=cn_AngleTrim2PI(cn_LineAngle(Object,robotpt)-cn_LineAngle(Object,Object_Next));
        const double remain=clock==1 ? rel-.5*pi : 1.5*pi-rel;
        if(m_enableTransitions && flag_circle && remain>=0 && remain<.35 && ObjectNo<nTspPts-2) {
            const double dx=Object_Next.x-robot->x,dy=Object_Next.y-robot->y,d=std::hypot(dx,dy);
            if(d>circle_r+2) {
                double nextHeading=atan2(dy,dx)+clock_used[ObjectNo+1]*asin(circle_r/d);
                disireangle+=.2*(1-remain/.35)*std::remainder(nextHeading-disireangle,2*pi);
            }
        }
        if(m_enableTransitions) disireangle=m_transition.steer(disireangle,ObjectNo,m_controlDt);
        if(m_prepareFinalShot && ObjectNo==nTspPts-2) {
            // On the FINAL obstacle only, rotate into a forward exit while still
            // moving. Signed cosine speed crosses zero smoothly; no >90deg
            // stop-and-turn branch and no ban on reversing the earlier circles.
            const double error=std::remainder(disireangle-anglerobot,2*pi);
            // Slow translation during the reverse-to-forward manoeuvre so
            // turning cannot cut deeply through the obstacle. Keep moving and
            // restore the original speed smoothly as the nose comes around.
            const double scale=1-.8*std::clamp((fabs(error)-.5),0.0,1.0);
            double v=ka*cos(error)*scale;
            const double turn=(std::max)(-30.0,(std::min)(30.0,kp4new*error/2));
            pSpeed->LeftValue=v-turn;pSpeed->RightValue=v+turn;
            return false;
        }
    }
	Angle_e = anglerobot - disireangle;//车与目标点的连线 与 车身角度 的夹角
	Angle_e = cn_AngleTrim2PI(Angle_e);
	m_audit["target_heading_rad"]=disireangle;m_audit["robot_heading_rad"]=anglerobot;
	m_audit["heading_error_wrapped_rad"]=Angle_e;m_audit["reverse_selected"]=Angle_e>pi/2 && Angle_e<3*pi/2;
	m_audit["speed_before_angle_limit"]=samespeed;m_audit["turn_gain"]=kp4new;m_audit["exit_flag_after"]=flag_circle;


	dbPOINT robot0;
	robot0.x = robot->x;
	robot0.y = robot->y;

	/*if (iSCircleFlag == 0)
	{
		if (cn_2PointsDist(robot0, pt) > 2)
		{
			ToPositionPD(robot, pt, SpeedLine, SpeedLine, pSpeed);
		}
		else
		{
			iSCircleFlag = 1;
		}

	}
	else
	{*/
	if (Angle_e <= pi / 2)			//角度偏差小于90°，顺时针正向曲线运动
	{
		speed_e = kp4new * Angle_e;   //kp4new=20（策略1）或25（策略2）
		if (fabs(Angle_e) > la)
			samespeed = 0;//角度过大停下来调整
		else
			samespeed = ka * (LA - fabs(Angle_e)) / LA;//随角度偏差的减小，车速增大至ka

		pSpeed->LeftValue = samespeed + speed_e / 2;//顺时针曲线
		pSpeed->RightValue = samespeed - speed_e / 2;
	}
	else if (Angle_e <= pi)  //角度偏差大于90°小于180°，逆时针曲线负向运动
	{
		speed_e = kp4new * (pi - Angle_e);
		if (fabs(pi - Angle_e) > la)
			samespeed = 0;
		else
			samespeed = ka * (LA - fabs(pi - Angle_e)) / LA;

		pSpeed->LeftValue = samespeed + speed_e / 2;
		pSpeed->RightValue = samespeed - speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else if (Angle_e < 3 * pi / 2)  //角度偏差大于180°小于270°，顺时针曲线负向运动
	{
		speed_e = kp4new * (Angle_e - pi);
		if (fabs(Angle_e - pi) > la)
			samespeed = 0;
		else
			samespeed = ka * (LA - fabs(Angle_e - pi)) / LA;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else           //角度偏差大于270°小于360°，逆时针曲线正向运动
	{
		speed_e = kp4new * (2 * pi - Angle_e);
		if (fabs(2 * pi - Angle_e) > la)
			samespeed = 0;
		else
			samespeed = ka * (LA - fabs(2 * pi - Angle_e)) / LA;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
	}
	//}


	return false;
}




//选择最佳射门点
//int CDecisionMakingx::choosebestpt(dbROBOTPOSTURE pRobotInford,
//	BallInformation& ball, dbPOINT* pt)
//{
//	//OpponentGoalKeeper
//	//OpponentRobot[i]
//	int i;
//	dbPOINT robotpt, targetpt, targetpt1, targetpt2, directpt;
//	robotpt.x = pRobotInford.x;
//	robotpt.y = pRobotInford.y;
//	targetpt.x = 220;//球门中心
//	targetpt.y = 90;
//	targetpt1.x = 220;//球门上边界
//	targetpt1.y = 110;
//	targetpt2.x = 220;//球门下边界
//	targetpt2.y = 70;
//	Formulation line, line1, line2;
//	////////////////////////////////////////////////////////////
//	StdLineForm(robotpt, targetpt, &line);
//	StdLineForm(robotpt, targetpt1, &line1);//车与球门上边界连线
//	StdLineForm(robotpt, targetpt2, &line2);
//	///////////////////////////////////////////////////////////
//	int sign1 = 0, sign2 = 0;
//	for (i = 1; i <= 5; i++)
//	{
//		if (OpponentRobot[i].x < 180)
//			continue;
//		else//对方小车在对方小禁区守门
//		{
//			if (((line1.a * OpponentRobot[i].x + line1.b * OpponentRobot[i].y) < -line1.c) &&   //对方小车在上边界连线与球场中线中间
//				((line.a * OpponentRobot[i].x + line.b * OpponentRobot[i].y) >= -line.c))
//			{
//				sign1++;
//			}
//			if (((line2.a * OpponentRobot[i].x + line2.b * OpponentRobot[i].y) > -line2.c) &&   //对方小车在下边界连线与球场中线中间
//				((line.a * OpponentRobot[i].x + line.b * OpponentRobot[i].y) <= -line.c))
//			{
//				sign2++;
//			}
//		}
//	}
//	/////////////////////////////////////////////////////////////
//	directpt.x = 224;
//	if (sign1 < sign2)//球门下半区域对方小车较多，我方小车的目标位置在球门上半部分（便于进球）
//	{
//		directpt.y = 100;
//	}
//	else if (sign1 > sign2)//球门上半区域对方小车较多，我方小车的目标位置在球门下半部分（便于进球）
//	{
//		directpt.y = 80;
//	}
//	else//若上下区域对方小车数量相同，则目标点避开对方守门员
//	{
//		if (OpponentGoalKeeper.y >= 90)
//			directpt.y = 80;
//		else
//			directpt.y = 100;
//	}
//	*pt = directpt;
//	return 1;
//}

/*
int CDecisionMakingx::choosebestpt(dbROBOTPOSTURE pRobotInford,
	BallInformation& ball, dbPOINT* pt, dbPOINT* target)
{
	///*OpponentGoalKeeper
	//OpponentRobot[i]
	//int i;
	dbPOINT ballpt, targetpt1, targetpt2;

	targetpt1.x = 225;//球门上边界
	targetpt1.y = 109;
	targetpt2.x = 225;//球门下边界
	targetpt2.y = 71;

	ballpt.x = ball.x;
	ballpt.y = ball.y;

	dbPOINT robot;
	robot.x = pRobotInford.x;
	robot.y = pRobotInford.y;

	if (robot.y > ball.y)
	{
		*pt = targetpt2;
	}
	else
	{
		*pt = targetpt1;
	}

	target->x = ball.x - (pt->x - ball.x) / cn_2PointsDist(*pt, ballpt) * 10;
	target->y = ball.y - (pt->y - ball.y) / cn_2PointsDist(*pt, ballpt) * 10 + 3;

	return 1;
}
*/
int CDecisionMakingx::choosebestpt(dbROBOTPOSTURE pRobotInford,
    BallInformation& ball, dbPOINT* pt, dbPOINT* target)
{
    // Canonical coordinates: attack +x. Aim the whole ball inside the post,
    // not at the post itself. Choose once to avoid switching sides near y=ball.y.
    if (m_cornerGoalY == 0)
        m_cornerGoalY = pRobotInford.y > ball.y ? 76.0 : 104.0;
    pt->x = 222.15;
    pt->y = m_cornerGoalY;
    const double dx=pt->x-ball.x,dy=pt->y-ball.y;
    const double distance=(std::max)(std::hypot(dx,dy),1e-6);
    target->x=ball.x-10*dx/distance;
    target->y=ball.y-10*dy/distance;
    return 1;
}

int CDecisionMakingx::choosebestpt_M2(dbROBOTPOSTURE pRobotInford,
	BallInformation& ball, dbPOINT* pt, dbPOINT* target)
{

	dbPOINT ballpt, targetpt1, targetpt2;

	targetpt1.x = 220;//球门上边界
	targetpt1.y = 110;
	targetpt2.x = 220;//球门下边界
	targetpt2.y = 70;

	ballpt.x = ball.x;
	ballpt.y = ball.y;

	if (ball.y > 90)
	{
		*pt = targetpt2;
	}
	else
	{
		*pt = targetpt2;
	}

	target->x = ball.x - (pt->x - ball.x) / cn_2PointsDist(*pt, ballpt) * 10;
	target->y = ball.y - (pt->y - ball.y) / cn_2PointsDist(*pt, ballpt) * 10 + 3;

	return 1;
}


int CDecisionMakingx::standard_shoot(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbPOINT* pt, dbPOINT* target)
{
	dbPOINT robot;
	robot.x = pRobotInford.x;
	robot.y = pRobotInford.y;
	ToPositionN(&pRobotInford, *target, 80, rbV);
	if (cn_2PointsDist(*target, robot) < 1)
	{
		for (int t = 0; t < 10; t++)
		{
			ToPositionN(&pRobotInford, ball, 80, rbV);
		}
	}
	return 0;
}

//两点连线的角度
double CDecisionMakingx::Getpt2ptAngle(dbPOINT pt1, dbPOINT pt2)
{
	double angle;
	double	dx, dy;
	dx = pt2.x - pt1.x;
	dy = pt2.y - pt1.y;
	angle = atan2(dy, dx);
	angle = cn_AngleTrim2PI(angle);
	return	angle;
}

//末端处理函数
int CDecisionMakingx::New_EndProcess(int i, dbROBOTPOSTURE* pRobot, dbPOINT shoot_target, dbPOINT	ballPt, dbLRWheelVelocity* pSpeed)
{
	static int time = 0;
	static int endtimes = 10;
	double	r, dist, distE, anglerb2ball, anglerb2target, angle1, angle2, angle3, angleball2target, maxe, maxd, maxspeed;
	dbPOINT rbPt, EGoal;
	maxspeed = 180;//120
	EGoal.x = wallright + 3;
	EGoal.y = walltop / 2+10;

	maxd = 10;//9
	maxe = 3.2;	//2.8;3.2
	//	if(Flag_run == 1)//特殊处理
	//	maxd = 50;
	r = 3.7;
	dist = distRobot2Pt(*pRobot, ballPt);//求出球和小车的距离
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	anglerb2ball = Getpt2ptAngle(rbPt, ballPt);//小车指向球的方向
	anglerb2target = Getpt2ptAngle(rbPt, EGoal);//小车指向目标的方向
	angleball2target = Getpt2ptAngle(ballPt, shoot_target);//球到目标方向

	angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);

	if (angle1 > pi && angle1 <= 2 * pi)
		angle1 = angle1 - 2 * pi;

	angle2 = cn_AngleTrim2PI(pRobot->theta);
	angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	///////////////////////////////////////////

	EndProcessFlag = 0;
	//     double kp=16;

	distE = fabs(dist * sin(angle3));
	//球和车距离很近，车在对方门区附近，车在球后，车和球的连线与右边界的交点在对方球门附近
/*	if(dist<=maxd&&pRobot->x>CENTER_X+wallright/4&&pRobot->x<ballPt.x&&fabs(angle1)<pi*0.45)
		TurnTo(pRobot,ball,EGoal,124,pSpeed);*/
		//球和车距离很近，球在车的轨迹范围内,射门角度不是很大
	if ((i > 0 && dist <= maxd && distE <= maxe) || (endtimes < 10))//&&i>0
	{

		double anglelimit, anglet1, anglet2, anglet3, kk;
		kk = 0.95;
		if (pRobot->x > 150 && (pRobot->y < 70 || pRobot->y>110))//射门角度不好；
			kk = 2.0;
		anglelimit = (150 - pRobot->x) / 150 * pi * .15 + pi * .2 + time * 0.006 * pi;
		if (anglelimit > pi * .4)
			anglelimit = pi * .4;
		dbPOINT pt1, pt2;
		pt1.x = pt2.x = wallright;

		if (OpponentGoalKeeper.y != 0)
		{
			if (OpponentGoalKeeper.y > 90)
			{
				pt1.y = CENTER_Y;
				pt2.y = CENTER_Y - 20;
			}
			else
			{
				pt1.y = CENTER_Y + 20;
				pt2.y = CENTER_Y;
			}
		}
		else
		{
			pt1.y = CENTER_Y + 20;
			pt2.y = CENTER_Y - 20;
		}

		//正面向球.
		if (angle3<pi * 0.2 && angle3 >= 0 || angle3>pi * 1.8 && angle3 < 2 * pi)
		{
			if (time < 55)
				time++;
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt, pt1));
			if (anglet1 > pi)
				anglet1 -= 2 * pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt, pt2));
			if (anglet2 > pi)
				anglet2 -= 2 * pi;
			if (fabs(anglet1) > fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);
			if (anglek > pi)
				anglek -= 2 * pi;

			if (anglet3 < anglelimit || anglet1 * anglet2 < 0)//当小车位于区域内，或者角度在允许范围时；
			{
				if (anglek > 0)
				{
					if (anglek < pi / 2)
						pSpeed->LeftValue = 2 * time + 20;
					else
						pSpeed->LeftValue = 100;
					pSpeed->RightValue = pSpeed->LeftValue * (pi / 2 - kk * fabs(anglek)) / (pi / 2);//*fabs(cos(anglek))*kk;
				}
				else
				{
					if (anglek < pi / 2)
						pSpeed->RightValue = 2 * time + 20;
					else
						pSpeed->RightValue = 100;
					pSpeed->LeftValue = pSpeed->RightValue * (pi / 2 - kk * fabs(anglek)) / (pi / 2);//*fabs(cos(anglek))*kk;    
				}
				EndProcessFlag = 1;
			}
		}
		//后面向球
		else if (angle3 > 0.8 * pi && angle3 < 1.2 * pi)//&&i>0
		{
			if (time < 55)
				time++;
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target + pi);
			//xue
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt, pt1) + pi);
			if (anglet1 > pi)
				anglet1 -= 2 * pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt, pt2) + pi);
			if (anglet2 > pi)
				anglet2 -= 2 * pi;
			if (fabs(anglet1) > fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);
			if (anglek > pi)
				anglek -= 2 * pi;
			if (anglet3 < anglelimit || (anglet1 * anglet2 < 0))
			{
				if (anglek > 0)
				{
					if (anglek < pi / 2)

						pSpeed->RightValue = 2 * time + 20;
					else
						pSpeed->RightValue = 100;//+time*0.6;

					pSpeed->RightValue = -pSpeed->RightValue;
					pSpeed->LeftValue = pSpeed->RightValue * (pi / 2 - kk * fabs(anglek)) / (pi / 2);
				}
				else
				{
					if (anglek < pi / 2)
						pSpeed->LeftValue = 2 * time + 20;
					else
						pSpeed->LeftValue = 100;
					pSpeed->LeftValue = -pSpeed->LeftValue;

					pSpeed->RightValue = pSpeed->LeftValue * (pi / 2 - kk * fabs(anglek)) / (pi / 2);//*fabs(cos(anglek))*kk;
				}
				EndProcessFlag = 1;
			}
		}
		//	EndProcessFlag = 1;	
		if (i > 0 && dist <= maxd && distE <= maxe)
			endtimes = 0;
		if (endtimes < 10)
			endtimes++;
	}
	//////////////////////////////////////////////////////////////////
	//////////////////////////////////////////////////////////////////
	else
	{
		if (endtimes == 10)
			time = 0;
	}

	//角度特别好的处理
	//正面向球(ball.x<100||ball.x>140)&&
	///////////////////////////////////////////////////////////////

	if ((angle3<pi * 0.2 && angle3 >= 0 || angle3>pi * 1.8 && angle3 < 2 * pi) && fabs(angle1) < pi * 0.45 &&
		distE <= maxe && dist <= maxd && (angle2 >= 0 && angle2 <= pi * 0.45 || angle2 >= pi * 1.55 && angle2 <= 2 * pi))
	{
		double temp;
		temp = pRobot->y + (wallright - pRobot->x) * tan(angle2);
		if (OpponentGoalKeeper.y != 0)
		{
			if ((OpponentGoalKeeper.y > 90 && temp >= 70 + 4 && temp <= OpponentGoalKeeper.y - 8) ||
				(OpponentGoalKeeper.y <= 90 && temp >= OpponentGoalKeeper.y + 8 && temp <= 110 - 4))
			{
				if (ball.x > 150)
					pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				else
				{
					pSpeed->LeftValue = pSpeed->RightValue = 180 - (150 - ball.x) * 0.6;
				}
				EndProcessFlag = 1;
			}
		}
		else
		{
			if (temp >= 71 && temp <= 109)
			{
				pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				EndProcessFlag = 1;
			}
		}
		//			EndProcessFlag = 1;
	}
	//后面向球(ball.x<100||ball.x>140)&&
	else if ((angle3 > pi - pi * 0.2 && angle3 < pi + pi * 0.2) && fabs(angle1) < pi * 0.45 &&
		distE <= maxe && dist <= maxd && (angle2 >= 0 && angle2 <= pi * 0.45 || angle2 >= pi * 1.55 && angle2 <= 2 * pi))
	{
		double temp;
		temp = pRobot->y + (wallright - pRobot->x) * tan(angle2);
		if (OpponentGoalKeeper.y != 0)
		{
			if ((OpponentGoalKeeper.y > 90 && temp >= 70 + 4 && temp <= OpponentGoalKeeper.y - 8) ||
				(OpponentGoalKeeper.y <= 90 && temp >= OpponentGoalKeeper.y + 8 && temp <= 110 - 4))
			{
				if (ball.x > 150)
					pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				else
				{
					pSpeed->LeftValue = pSpeed->RightValue = -(180 - (150 - ball.x) * 0.6);

				}
				EndProcessFlag = 1;
			}
		}
		else
		{
			if (temp >= 71 && temp <= 109)
			{
				pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				EndProcessFlag = 1;
			}
		}
	}

	return 1;
}


//本函数用于使小车快速转指向目标角度
//Robot为小车位置信息，dbAngle为目标角度，pSpeed为返回的左右轮速
//Kp、Kd为比例、微分调节参数
int CDecisionMakingx::s_TurnToAnglePD(dbROBOTPOSTURE* pRobot, double dbAngle, dbLRWheelVelocity* pSpeed)
{
	double theta, theta1;
	double SameSpeed;
	dbAngle = cn_AngleTrim2PI(dbAngle);
	pRobot->theta = cn_AngleTrim2PI(pRobot->theta);//车身在坐标系下的角度位姿
	theta = pRobot->theta - dbAngle;//转向目标角度需要转动的夹角
	if (theta < -pi)
		theta = 2 * pi + theta;
	else if (theta > pi)
		theta = theta - 2 * pi;
	theta1 = fabs(theta);
	if (theta1 < m_AngleParameter.AngleError)//判断是否在角度误差限之内
	{
		pSpeed->LeftValue = 0;
		pSpeed->RightValue = 0;
		return 1;
	}
	//需要转动的角度在角度误差限之外
	SameSpeed = m_AngleParameter.Kp * theta1 + m_AngleParameter.Kd * (theta1 - m_Front);
	if (SameSpeed > m_AngleParameter.MaxAngleSpeed)
		SameSpeed = m_AngleParameter.MaxAngleSpeed;
	m_Front = theta1;
	if (theta < 0)
	{
		pSpeed->LeftValue = -SameSpeed;
		pSpeed->RightValue = SameSpeed;

	}
	else
	{
		pSpeed->LeftValue = SameSpeed;
		pSpeed->RightValue = -SameSpeed;
	}
	return 1;
}



//到定点,PD算法
int CDecisionMakingx::ToPositionPD(dbROBOTPOSTURE* pROBOTPOSTURE, dbPOINT Target, double same_speed, double end_speed, dbLRWheelVelocity* pLRWheelVelocity)
{                      
	//ToPositionPD(robot, ball, SpeedShoot, SpeedShoot, pSpeed)
	//vBase是使小车到达定点时保持一定的速度
	if (same_speed > 120)	//70 
		same_speed = 120;

	//vBase是使小车到达定点时保持一定的速度
	int clock_sign, move_sign;
	double theta, theta_e1;			//e1为当前角度误差
	static double legacyPositionError=0;
	double& theta_e2 = m_isolatedPositionHistory ? m_positionError : legacyPositionError;		//e2为上一周期角度误差
	double dx, dy, dx1, dy1, distance;
	double speed;

	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1 = Target.x - pROBOTPOSTURE->x;
	dy1 = Target.y - pROBOTPOSTURE->y;
	dx = dx1 * cos(pROBOTPOSTURE->theta - pi / 2) + dy1 * sin(pROBOTPOSTURE->theta - pi / 2);
	dy = -dx1 * sin(pROBOTPOSTURE->theta - pi / 2) + dy1 * cos(pROBOTPOSTURE->theta - pi / 2);
	theta = atan2(dy, dx);				//目标点的方向角
	
	/////////////////////////////////////
	/////////速度调节
	distance = sqrt(dx * dx + dy * dy);
	//远程高速
	//为了使到定点时保持一定的速度,用增大距离的方法
	if (end_speed > same_speed)
		end_speed = same_speed;
	if (distance > m_MoveParameter.max_distance)	//	75.0*pi/180.0
		speed = same_speed;
	else //近程线性减速
		speed = distance / m_MoveParameter.max_distance * same_speed;

	//低速不低
	if (speed < end_speed)
		speed = end_speed;
	/////////////////////////////////////


	m_audit["pd_target_x"]=Target.x;m_audit["pd_target_y"]=Target.y;m_audit["pd_distance"]=distance;
	m_audit["pd_relative_theta"]=theta;m_audit["pd_previous_error"]=theta_e2;m_audit["pd_speed"]=speed;
	m_audit["pd_kp"]=m_MoveParameter.kp4pospd;m_audit["pd_kd"]=m_MoveParameter.kd4pospd;
	m_audit["pd_max_angle"]=m_AngleParameter.MaxAngle;
	if (distance > 25)
	{

		if (fabs(fabs(theta) - pi / 2) < 0.15 * pi)
		{
			theta = cn_AngleTrim2PI(theta);
			if (theta <= pi / 2)//第一象限
			{
				move_sign = 1;
				clock_sign = 1;
				theta_e1 = pi / 2 - theta;
			}
			else if (theta <= pi)//第二象限
			{
				move_sign = 1;
				clock_sign = -1;
				theta_e1 = theta - pi / 2;
			}
			else if (theta <= 3 * pi / 2)//第三象限
			{
				move_sign = -1;
				clock_sign = 1;
				theta_e1 = 3 * pi / 2 - theta;
			}
			else//第四象限
			{
				move_sign = -1;
				clock_sign = -1;
				theta_e1 = theta - 3 * pi / 2;
			}

			m_audit["pd_move_sign"]=move_sign;m_audit["pd_turn_sign"]=clock_sign;m_audit["pd_error"]=theta_e1;
		pLRWheelVelocity->LeftValue = speed * move_sign + clock_sign * (m_MoveParameter.kp4pospd * theta_e1 + m_MoveParameter.kd4pospd * (theta_e1 - theta_e2));
			pLRWheelVelocity->RightValue = speed * move_sign - clock_sign * (m_MoveParameter.kp4pospd * theta_e1 + m_MoveParameter.kd4pospd * (theta_e1 - theta_e2));

			//保存本周期角度误差，下一周期作微分用	
			theta_e2 = theta_e1;

		}
		else
		{
			double sp = 45;
			double angle_e = fabs(fabs(theta) - pi / 2);
			double r = 30 / angle_e;
			double d = 7.5;
			theta = cn_AngleTrim2PI(theta - pi / 2);
			if (theta < pi / 2)
			{
				pLRWheelVelocity->LeftValue = sp * (r - d / 2) / r;
				pLRWheelVelocity->RightValue = sp * (r + d / 2) / r;
			}
			else if (theta < pi)
			{
				pLRWheelVelocity->LeftValue = -sp * (r - d / 2) / r;
				pLRWheelVelocity->RightValue = -sp * (r + d / 2) / r;
			}
			else if (theta < pi * 1.5)
			{
				pLRWheelVelocity->LeftValue = -sp * (r + d / 2) / r;
				pLRWheelVelocity->RightValue = -sp * (r - d / 2) / r;
			}
			else
			{
				pLRWheelVelocity->LeftValue = sp * (r + d / 2) / r;
				pLRWheelVelocity->RightValue = sp * (r - d / 2) / r;
			}

		}

	}
	else
	{
		if (fabs(fabs(theta) - pi / 2) > m_AngleParameter.MaxAngle)
		{
			m_audit["pd_inplace_turn"]=1;
			TurnToPointPD(pROBOTPOSTURE, Target, NOCLOCK, pLRWheelVelocity);
			pLRWheelVelocity->LeftValue /= 2.2;		//2
			pLRWheelVelocity->RightValue /= 2.2;
			return 0;
		}
		theta = cn_AngleTrim2PI(theta);
		if (theta <= pi / 2)//第一象限
		{
			move_sign = 1;
			clock_sign = 1;
			theta_e1 = pi / 2 - theta;
		}
		else if (theta <= pi)//第二象限
		{
			move_sign = 1;
			clock_sign = -1;
			theta_e1 = theta - pi / 2;
		}
		else if (theta <= 3 * pi / 2)//第三象限
		{
			move_sign = -1;
			clock_sign = 1;
			theta_e1 = 3 * pi / 2 - theta;
		}
		else//第四象限
		{
			move_sign = -1;
			clock_sign = -1;
			theta_e1 = theta - 3 * pi / 2;
		}

		m_audit["pd_move_sign"]=move_sign;m_audit["pd_turn_sign"]=clock_sign;m_audit["pd_error"]=theta_e1;
		pLRWheelVelocity->LeftValue = speed * move_sign + clock_sign * (m_MoveParameter.kp4pospd * theta_e1 + m_MoveParameter.kd4pospd * (theta_e1 - theta_e2));
		pLRWheelVelocity->RightValue = speed * move_sign - clock_sign * (m_MoveParameter.kp4pospd * theta_e1 + m_MoveParameter.kd4pospd * (theta_e1 - theta_e2));

		//保存本周期角度误差，下一周期作微分用	
		theta_e2 = theta_e1;

	}
	return 0;
}

int CDecisionMakingx::ToPositionPD1(dbROBOTPOSTURE* pROBOTPOSTURE, dbPOINT Target, double same_speed, double end_speed, dbLRWheelVelocity* pLRWheelVelocity)
{
	if (same_speed >= 120)//90
	{
		same_speed = 120;
	}
	int clock_sign, move_sign;
	double theta, theta_e1;//e1为当前角度误差
	static double theta_e2 = 0;//e2为上一周期角度误差
	double dx, dy, dx1, dy1, distance;
	double speed;

	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1 = Target.x - pROBOTPOSTURE->x;
	dy1 = Target.y - pROBOTPOSTURE->y;
	dx = dx1 * cos(pROBOTPOSTURE->theta - pi / 2) + dy1 * sin(pROBOTPOSTURE->theta - pi / 2);
	dy = -dx1 * sin(pROBOTPOSTURE->theta - pi / 2) + dy1 * cos(pROBOTPOSTURE->theta - pi / 2);

	dbPOINT robot;
	robot.x = pROBOTPOSTURE->x;
	robot.y = pROBOTPOSTURE->y;
	distance = cn_2PointsDist(robot, ball);
	if (distance > m_MoveParameter.max_distance)
		speed = same_speed;
	else if (ballCharacter.velocity > 0.4)
	{
		speed = sqrt(distance / m_MoveParameter.max_distance) * same_speed / 0.8;
	}
	else
		speed = sqrt(distance / m_MoveParameter.max_distance) * same_speed / 1.1;
	if (speed < end_speed) speed = end_speed;
	theta = atan2(dy, dx);
	if (fabs(fabs(theta) - pi / 2) > m_AngleParameter.MaxAngle)
	{
		TurnToPointPD(pROBOTPOSTURE, Target, NOCLOCK, pLRWheelVelocity);
		pLRWheelVelocity->LeftValue /= 2.0;
		pLRWheelVelocity->RightValue /= 2.0;
		return 0;
	}
	///////////////////////加上对球运动方向的预测///////////////////////////////
	double disiredAngle;
	if (ballCharacter.velocity > 0.4)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
		double k1, k2;
		k1 = ballCharacter.velocity * 24 * cos(d_BallVelAngle) + speed * cos(theta);
		k2 = ballCharacter.velocity * 24 * sin(d_BallVelAngle) + speed * sin(theta);
		disiredAngle = atan2(k2, k1);
		disiredAngle = cn_AngleTrim2PI(disiredAngle);

		speed = sqrt(k1 * k1 + k2 * k2);

		if (speed > 100)
			speed = 100;
	}
	////////////////////////////////////////////////////////////////////////////////

	theta = cn_AngleTrim2PI(theta);
	if (theta <= pi / 2)//第一象限
	{
		move_sign = 1;
		clock_sign = 1;
		theta_e1 = pi / 2 - theta;
	}
	else if (theta <= pi)//第二象限
	{
		move_sign = 1;
		clock_sign = -1;
		theta_e1 = theta - pi / 2;
	}
	else if (theta <= 3 * pi / 2)//第三象限
	{
		move_sign = -1;
		clock_sign = 1;
		theta_e1 = 3 * pi / 2 - theta;
	}
	else//第四象限
	{
		move_sign = -1;
		clock_sign = -1;
		theta_e1 = theta - 3 * pi / 2;
	}

	pLRWheelVelocity->LeftValue = speed * move_sign + clock_sign * (m_MoveParameter.kp4pospd * theta_e1 + m_MoveParameter.kd4pospd * (theta_e1 - theta_e2));
	pLRWheelVelocity->RightValue = speed * move_sign - clock_sign * (m_MoveParameter.kp4pospd * theta_e1 + m_MoveParameter.kd4pospd * (theta_e1 - theta_e2));


	//保存本周期角度误差，下一周期作微分用
	theta_e2 = theta_e1;
	return 0;
}


//到达指定点
int CDecisionMakingx::ToPositionN(dbROBOTPOSTURE* robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed)
{
	//--------------------------------------------------------
	if (samespeed >= 90)//70
	{
		samespeed = 90;
	}
	//--------------------------------------------------------

	int vemax;
	vemax = 110;
	double dist;
	double Dx, Dy;
	double Anglerb2target;
	robot->y = 180 - robot->y;
	robot->theta = 2 * pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	//计算机器人到目标点的角度
	Dx = directionpt.x - robot->x; Dy = directionpt.y - robot->y;
	dist = sqrt(Dx * Dx + Dy * Dy);

	if (distRobot2Pt(*robot, directionpt) < 30)
		samespeed = 60 * distRobot2Pt(*robot, directionpt) / 30;
	//samespeed = samespeed*distRobot2Pt(*robot,directionpt)/20;

	double kp4new;

	kp4new = 15.0;//15.0

	//计算targetpt到directionpt的角度
	Anglerb2target = atan2(Dy, Dx);
	Anglerb2target = cn_AngleTrim2PI(Anglerb2target);

	//计算下个周期的目标角度
	double disiredAngle;
	disiredAngle = Anglerb2target;
	disiredAngle = cn_AngleTrim2PI(disiredAngle);
	//计算角度偏差
	double Angle_e;
	Angle_e = disiredAngle - robot->theta;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	//计算左右轮速度差并计算出左右轮速度

	double ka, limitation, a;
	a = pi * 0.4;
	limitation = 100;
	ka = samespeed;
	double speed_e;
	if (Angle_e <= pi / 2)//角度偏差在第一象限
	{
		speed_e = kp4new * Angle_e;
		speed_e = Limit(speed_e, limitation);
		if (a - fabs(Angle_e) > 0)
			samespeed = ka * (a - fabs(Angle_e)) / a;
		else samespeed = 0;

		pSpeed->LeftValue = samespeed + speed_e / 2;
		pSpeed->RightValue = samespeed - speed_e / 2;
	}
	else if (Angle_e <= pi)
	{
		speed_e = kp4new * (pi - Angle_e);
		speed_e = Limit(speed_e, limitation);
		if (a - fabs(pi - Angle_e) > 0)
			samespeed = ka * (a - fabs(pi - Angle_e)) / a;
		else samespeed = 0;

		pSpeed->LeftValue = samespeed + speed_e / 2;
		pSpeed->RightValue = samespeed - speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else if (Angle_e < 3 * pi / 2)
	{
		speed_e = kp4new * (Angle_e - pi);
		speed_e = Limit(speed_e, limitation);
		if (a - fabs(Angle_e - pi) > 0)
			samespeed = ka * (a - fabs(Angle_e - pi)) / a;
		else samespeed = 0;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new * (2 * pi - Angle_e);
		speed_e = Limit(speed_e, limitation);
		if (a - fabs(2 * pi - Angle_e) > 0)
			samespeed = ka * (a - fabs(2 * pi - Angle_e)) / a;
		else samespeed = 0;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
	}

	if (pSpeed->LeftValue > vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if (pSpeed->LeftValue < -vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if (pSpeed->RightValue < -vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if (pSpeed->RightValue > vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}
	robot->y = 180 - robot->y;
	robot->theta = 2 * pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	return 1;
}

//本函数用于使小车快速转向指定点
//Robot为小车位置信息，Point为转向的点，pSpeed为返回的左右轮速
//Kp、Kd为比例、微分调节参数
int CDecisionMakingx::TurnToPointPD(dbROBOTPOSTURE* pRobot, dbPOINT Point, int clock, dbLRWheelVelocity* pSpeed)
{
	double Angle;
	int Result;
	dbPOINT Point1;
	Point1.x = pRobot->x;
	Point1.y = pRobot->y;
	Result = PointToPointDirectionAngle(Point1, Point, &Angle);
	if (Result == 0)
		return 0;
	Result = TurnToAnglePD(pRobot, Angle, clock, pSpeed);
	return (Result);
}

//求中垂线
double CDecisionMakingx::cn_2PointPerpendLine(dbPOINT A, dbPOINT B, LINEFORMULATION* pResult, dbPOINT* pPointCross)
{
	dbPOINT Pt;
	Formulation b2rline, targetline;
	double ball_robot_dis;
	StdLineForm(A, B, &b2rline);
	ball_robot_dis = cn_2PointsDist(A, B);
	//求中点
	dbPOINT temppt, cs_pt1, cs_pt2;
	CIRCLEFORMULATION cs_circle;
	cs_circle.x = A.x;
	cs_circle.y = A.y;
	cs_circle.r = ball_robot_dis / 2;		//12
	cn_LineCircleCross(&b2rline, &cs_circle, &cs_pt1, &cs_pt2);
	if (cn_2PointsDist(B, cs_pt1) > 2.5 * cn_2PointsDist(A, cs_pt1))
	{
		temppt = cs_pt2;
	}
	else
	{
		temppt = cs_pt1;
	}
	return cn_PointPerpendLine(temppt, &b2rline, pResult, pPointCross);
}

//取等分点
double CDecisionMakingx::cn_2Points_a_equalPoint(dbPOINT A, dbPOINT B, double a, dbPOINT C)
{
	C.x = (B.x + a * A.x) / (1 + a);
	C.y = (B.y + a * A.y) / (1 + a);
	return 1;
}

//曲线运动
int CDecisionMakingx::CS_CurveShoot(int	IfEndprocess, dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT	directionpt, double	samespeed, dbLRWheelVelocity* pSpeed)
{
	dbPOINT	cs_robot, cs_middlePt, cs_circlePt, cs_tempt;//,cs_ball,cs_ball1,cs_ball2;
	double kp4new, vemax;//k1,k2,
	double Angle_e, disiredAngle, robotangle;

	samespeed = 60;//50
	kp4new = 15.0;//
	vemax = 140;


	cs_robot.x = robot->x;
	cs_robot.y = robot->y;

	cs_middlePt.x = (cs_robot.x + ball.x) / 2;
	cs_middlePt.y = (cs_robot.y + ball.y) / 2;

	LINEFORMULATION  line_b2d, line_b2r, line_m2c;
	StdLineForm(ball, directionpt, &line_b2d);
	StdLineForm(ball, cs_robot, &line_b2r);

	cn_PointPerpendLine(cs_middlePt, &line_b2r, &line_m2c, &cs_tempt);
	cn_2LinesCrossPoint(&line_m2c, &line_b2d, &cs_circlePt);

	disiredAngle = atan2(cs_circlePt.y - robot->y, cs_circlePt.x - robot->x);

	double d1 = distRobot2Pt(*robot, ball);
	double d2 = fabs(distRobot2Pt(*robot, ball) * sin(robot->theta - cn_LineAngle(cs_robot, ball)));
	double angle_limit = 0.2 * pi;
	double angle;
	angle = cn_AngleTrim2PI(robot->theta - cn_LineAngle(cs_robot, directionpt));
	if (angle > pi)
		angle = pi * 2 - angle;
	if (angle < angle_limit)
	{
		if (d1 < 9 && d2 < 3.2)
			disiredAngle = cn_LineAngle(cs_robot, directionpt);
	}


	double speed_e, la, ka;
	la = 0.5 * pi;
	ka = samespeed;

	//////////////离球近时的限速////////////////////
	if (IfEndprocess >= 0)
	{
		double cs_x1, cs_y1, cs_x2, cs_y2, af_b2c, af_r2c, delta;
		cs_x1 = ball.x - cs_circlePt.x;
		cs_y1 = ball.y - cs_circlePt.y;
		cs_x2 = cs_robot.x - cs_circlePt.x;
		cs_y2 = cs_robot.y - cs_circlePt.y;
		af_b2c = atan2(cs_x1, cs_y1);
		af_b2c = cn_AngleTrim2PI(af_b2c);
		af_r2c = atan2(cs_x2, cs_y2);
		af_r2c = cn_AngleTrim2PI(af_r2c);

		if (cs_circlePt.y > ball.y)
			delta = af_b2c - af_r2c;
		else
			delta = af_r2c - af_b2c;


		///////////////////////////////////////////////////////////////////////////////
		if (distRobot2Pt(*robot, ball) < 35)//
		{

			ka = ka * (distRobot2Pt(*robot, ball) / 40) + 8;

		}
		else
		{
			ka = samespeed;
		}

		if (ka < ballCharacter.velocity * 25 + 10 && distRobot2Pt(*robot, ball) < 10)
			//if(ka<ballCharacter.velocity *25+5)
			ka = ballCharacter.velocity * 25 + 10;

	}

	//////////////////////////////////////////////////////////////////////

	///////////////////加上对球运动方向的预测///////////////////////////////
	if (ballCharacter.velocity > 0.1)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);

		double k1, k2;
		k1 = ballCharacter.velocity * 25 * cos(d_BallVelAngle) + ka * cos(disiredAngle);//24
		k2 = ballCharacter.velocity * 25 * sin(d_BallVelAngle) + ka * sin(disiredAngle);
		disiredAngle = atan2(k2, k1);

		disiredAngle = cn_AngleTrim2PI(disiredAngle);//新目标角度


		ka = sqrt(k1 * k1 + k2 * k2);
		if (ka > 140)
			ka = 140;
	}
	////////////////////////////////////////////////////////////////////////////////

	robotangle = cn_AngleTrim2PI(robot->theta);
	//计算角度偏差
	Angle_e = robotangle - disiredAngle;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	//计算左右轮速度差并计算出左右轮速度


	if (Angle_e <= pi / 2)//角度偏差在第一象限
	{
		speed_e = kp4new * Angle_e;
		if (fabs(Angle_e) > la)
			samespeed = 0;
		else
			samespeed = ka * (la - fabs(Angle_e)) / la;
		pSpeed->LeftValue = samespeed + speed_e / 2;
		pSpeed->RightValue = samespeed - speed_e / 2;

	}
	else if (Angle_e <= pi)
	{
		speed_e = kp4new * (pi - Angle_e);
		if (fabs(pi - Angle_e) > la)
			samespeed = 0;
		else
			samespeed = ka * (la - fabs(pi - Angle_e)) / la;

		pSpeed->LeftValue = samespeed + speed_e / 2;
		pSpeed->RightValue = samespeed - speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else if (Angle_e < 3 * pi / 2)
	{
		speed_e = kp4new * (Angle_e - pi);
		if (fabs(Angle_e - pi) > la)
			samespeed = 0;
		else
			samespeed = ka * (la - fabs(Angle_e - pi)) / la;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
		pSpeed->LeftValue = -pSpeed->LeftValue;
		pSpeed->RightValue = -pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new * (2 * pi - Angle_e);
		if (fabs(2 * pi - Angle_e) > la)
			samespeed = 0;
		else
			samespeed = ka * (la - fabs(2 * pi - Angle_e)) / la;

		pSpeed->LeftValue = samespeed - speed_e / 2;
		pSpeed->RightValue = samespeed + speed_e / 2;
	}
	//直接射门
//   hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);
	New_QuickCurve(robot, ball, pSpeed);
	if (IfEndprocess != 0)
		New_EndProcess(IfEndprocess, robot, directionpt, ball, pSpeed);

	return 1;
}

//快速曲线，射门
int CDecisionMakingx::New_QuickCurve(dbROBOTPOSTURE* robot, ballInformation ball, dbLRWheelVelocity* pSpeed)
{
	double dx, dy, dx1, dy1, dist;
	dx1 = ball.x - robot->x;
	dy1 = ball.y - robot->y;
	dx = dx1 * cos(robot->theta - pi / 2) + dy1 * sin(robot->theta - pi / 2);
	dy = -dx1 * sin(robot->theta - pi / 2) + dy1 * cos(robot->theta - pi / 2);
	dist = distRobot2Pt(*robot, ball);
	double R, V, V1, V2, V3, t, t1, angle;
	R = 3.75 * 3.0;//

	if (ballCharacter.velocity <= 0.8)
		V = 25 * ballCharacter.velocity + 4;//
	else
		V = 25 * ballCharacter.velocity * 1.1;
	V1 = 15 + 25 * ballCharacter.velocity;//20
	V2 = 0;//
	V3 = 25 * ballCharacter.velocity + 10;
	//	t = 0.5;
	//	t1 = 0.5;
	angle = cn_AngleTrim2PI(ballCharacter.angle);

	int clock = -1;
	dbPOINT directionpt;
	directionpt.x = 220;
	directionpt.y = 90;
	double angle1, angle2, angle3;
	angle1 = cn_LineAngle(directionpt, oldBallPt[0]);
	angle2 = cn_LineAngle(directionpt, oldBallPt[3]);
	angle3 = cn_LineAngle(directionpt, oldBallPt[6]);
	if (angle3 > angle2 && angle2 > angle1)
		clock = 1;
	else if (angle1 > angle2 && angle2 > angle3)
		clock = -1;

	if (dist < 10 && fabs(dx) < (3.75 + 2 + 4) && fabs(dy) < 3.75 + 8 && ballCharacter.velocity < 2.0 && ballCharacter.velocity>0.6)
	{
		if (dist < 9 && fabs(dx) < 8.0 && fabs(dy) < 3.75 + 2 && ballCharacter.velocity < 2.0 && ballCharacter.velocity>0.6)
		{
			if (dist < 9 && fabs(dx)>3.75 + 1.5 && fabs(dx) < 8.0 && fabs(dy) < 3.75 + 1 && ballCharacter.velocity > 0.6)//可调
			{
				//		if(angle>=pi/2&&angle<=pi)
				if (clock == -1)
				{
					if (dx > 0)
					{
						pSpeed->LeftValue = V / R * (R + 3.75);
						pSpeed->RightValue = V / R * (R - 3.75);
					}
					else
					{
						pSpeed->LeftValue = -V / R * (R - 3.75);
						pSpeed->RightValue = -V / R * (R + 3.75);
					}
				}
				//	if(angle>pi&&angle<=3*pi/2)
				if (clock == 1)
				{
					if (dx > 0)
					{
						pSpeed->LeftValue = -V / R * (R + 3.75);
						pSpeed->RightValue = -V / R * (R - 3.75);
					}
					else
					{
						pSpeed->LeftValue = V / R * (R - 3.75);
						pSpeed->RightValue = V / R * (R + 3.75);
					}
				}
			}
			else if (fabs(dx) > 3.75 + 1 && fabs(dx) < 7.2 && fabs(dy) <= 3.75 + 1 && ballCharacter.velocity > 0.4 && ballCharacter.velocity <= 0.6)
			{
				if (dx > 0 && dy > 0)
				{
					pSpeed->LeftValue = -V3;
					pSpeed->RightValue = -V3;
				}
				else if (dx > 0 && dy < 0)
				{
					pSpeed->LeftValue = V3;
					pSpeed->RightValue = V3;
				}
				else if (dx < 0 && dy>0)
				{
					pSpeed->LeftValue = -V3;
					pSpeed->RightValue = -V3;
				}
				else if (dx < 0 && dy < 0)
				{
					pSpeed->LeftValue = V3;
					pSpeed->RightValue = V3;
				}
				else
				{
					if (dx > 0 && ball.y < 90)
					{
						pSpeed->LeftValue = -V3;
						pSpeed->RightValue = -V3;
					}
					else if (dx > 0 && ball.y > 90)
					{
						pSpeed->LeftValue = V3;
						pSpeed->RightValue = V3;
					}
					else if (dx < 0 && ball.y < 90)
					{
						pSpeed->LeftValue = V3;
						pSpeed->RightValue = V3;
					}
					else
					{
						pSpeed->LeftValue = -V3;
						pSpeed->RightValue = -V3;
					}
				}
			}
		}
		if (dist < 10 && fabs(dx)>1 && fabs(dx) <= (3.75 + 2 + 3.5) && fabs(dy) > (3.75 + 1) && fabs(dy) < (3.75 + 2 + 6) && ballCharacter.velocity < 0.6)
		{
			if (dx >= (1) && dx <= (3.75 + 2 + 3.5) && dy >= (3.75) && dy <= (3.75 + 8))
			{
				pSpeed->LeftValue = V1;
				//		 pSpeed->RightValue = 0;
				pSpeed->RightValue = V2;
			}
			if (dx >= (1) && dx <= (3.75 + 2 + 3.5) && dy <= -(3.75) && dy >= -(3.75 + 8))
			{
				pSpeed->LeftValue = -V1;
				//		 pSpeed->RightValue = 0;
				pSpeed->RightValue = -V2;
			}
			if (dx <= -(1) && dx >= -(3.75 + 2 + 3.5) && dy >= (3.75) && dy <= (3.75 + 8))
			{
				pSpeed->LeftValue = V2;
				//		 pSpeed->LeftValue = 0;
				pSpeed->RightValue = V1;
			}
			if (dx >= (1) && dx <= (3.75 + 2 + 3.5) && dy <= -(3.75) && dy >= -(3.75 + 8))
			{
				pSpeed->LeftValue = -V2;
				//		pSpeed->LeftValue = 0;
				pSpeed->RightValue = -V1;
			}
		}
	}
	return 1;
}

//	初始化函数
/************************************************************************************
函数名	：Initialize()
创建日期：19/4/2001
作者	：
功能	：初始化各个成员变量
备注	；有待补充
***********************************************************************************/
void CDecisionMakingx::Initialize()
{
	//	 celue1=1;//慢的1；
	//	 celue2=0;//快的2;

	tt = Changenumber;//1  ####################修改车号；比赛时注意选用的车号；

	//	 bjm=0;//1
	//	 jmm=2;//2
	shem1 = 1;//shem1=1时，执行：直冲；
	shem2 = 0;//shem2=2时，执行：碰一下球；
	shem3 = 0;//shem3=3时，执行：射门；
	ObjectNo = 1;
	IsReady = 0;
	IsShootFinished = 0;
	jss = 1;
	jss1 = 1;

	m_flagCircle = 0;
	m_startTurnFrames = 0;
	m_shootSide = 0;
	m_positionError = 0;
	m_cornerGoalY = 0;
	m_shotApproach = {};
	m_transition = {};
	m_releaseWindow = 0;
	m_cornerCommitted = false;
	m_cornerHeading = 0;
	m_cornerWait = m_cornerStable = 0;
	m_cornerLastHeading = 0;
	calculate_flag = 0; //是否完成最优路径计算的标志
	dbPOINT Obstacles_tsp[9] = { 0 };
	isArriveFlag = 0;
	isFinishShootFlag = 0;
	//ObjectNo = 1;
	FinishNum = 0;

	timer = 0;
	IsStart = 1;
	randomNo = !randomNo;
	swL = 1;
	distError = 2.0;
	Flag_Bound = 0;

	m_chgCharacter = 0;  //在进攻中角色的转换；
	EndProcessFlag = 0;//末端加速判断
	defendflag = 0;

	charsign = 0;  //角色标记
	charrobot = 0;
	showtarget = 0;
	showtarget1 = 0;
	showtarget2 = 0;

	iWarningFlag = 100;
	g_GoalKeeper = 0;
	g_timeflag = 0;
	//curveflag = 0;

	m_Front = 0.0;
	m_MoveParameter.V_MAX = 70.0;
	m_MoveParameter.V_max = 70.0;
	m_MoveParameter.max_distance = 40.0;
	m_MoveParameter.kp4pospd = 12;	//12//ToPositionPD和ToPositionPD1调用
	m_MoveParameter.kd4pospd = 1.5;// 0.50;
	m_MoveParameter.max_distanceG = 25.0;//没有被调用
	m_MoveParameter.kp4pospdG = 18.5;//18.50;//15.5//没有被调用
	m_MoveParameter.kd4pospdG = 0;// 1.90;//没有被调用

	m_AngleParameter.Kp = 18.0;
	m_AngleParameter.Kd = 2;//7.0;
	m_AngleParameter.AngleError = 5.0 / 180.0 * pi;
	m_AngleParameter.MaxAngleSpeed = 100.0 / 2;
	m_AngleParameter.MaxAngle = 75.0 * pi / 180.0;
	m_decisionparamter.StartSW = 1;

	m_decisionparamter.oldball.x = 0;
	m_decisionparamter.oldball.y = 0;
	m_decisionparamter.numPara = 7;
	for (int i = 0; i < m_decisionparamter.numPara; i++)
	{
		oldBallPt[i].x = 0;
		oldBallPt[i].y = 0;
	}
	for (int i = 0; i <= 11; i++)
		oldrbV[i].LeftValue = oldrbV[i].RightValue = 0;
	for (int i = 1; i <= 11; i++)
	{
		oldRobot[i].x = oldRobot[i].y = oldRobot[i].theta = 0;
	}

	chartest = FALSE;
	for (int i = 0; i < 100; i++)
		effecChar[i] = 0;
}

//小车停止
int CDecisionMakingx::Stoplbj(dbROBOTPOSTURE* robot, dbLRWheelVelocity* pSpeed)
{
	pSpeed->LeftValue = 0;
	pSpeed->RightValue = 0;
	return 1;
}

//点到线的距离
double CDecisionMakingx::cn_PointToLineDistance(dbPOINT A, LINEFORMULATION* Line, double d)
{
	d = fabs(Line->a * A.x + Line->b * A.y + Line->c) / sqrt(Line->a * Line->a + Line->b * Line->b);
	return 1;
}


//限制数值函数
double CDecisionMakingx::Limit(double value, double limitation)
{
	double tempv;
	tempv = value;
	if (tempv > limitation)
		tempv = limitation;
	if (tempv < -limitation)
		tempv = -limitation;
	return tempv;
}
#include "Baseline1442Shots.inc"

#include "Original1425Shots.inc"
