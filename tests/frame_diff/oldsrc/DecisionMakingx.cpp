
// DecisionMakingx.cpp: implementation of the CDecisionMakingx class.
//
//////////////////////////////////////////////////////////////////////
#include "pch.h"
#include "stdafx.h"
#include "DecisionMakingx.h"

//////////////////////////////////////////////////////////////////////
///////////////////////////////////////////// Construction/Destruction
//////////////////////////////////////////////////////////////////////
extern double decisiondata[100][10];
int shishishow1=0,shishishow2=0;
//创建对象时首先执行的初始化函数  <1>
CDecisionMakingx::CDecisionMakingx()
{
	Initialize();//初始化函数
}

CDecisionMakingx::~CDecisionMakingx()
{
	
}

//根据给定的半径和同步速度得到左右轮速，radius以运动方向的法线方向为正,且不能溢出
int  CDecisionMakingx::Circle(double Radius,double SameSpeed,dbLRWheelVelocity* pLRWheelVelocity)
{
	if(Radius == 0)
	{
		pLRWheelVelocity->LeftValue = -SameSpeed;
		pLRWheelVelocity->RightValue = SameSpeed;
	}
	else
	{	
		if(SameSpeed>0)
		{	
			//半径为正时左轮小，为负左轮大		
			pLRWheelVelocity->LeftValue = ((Radius-3.75)/Radius)*SameSpeed; //4
			pLRWheelVelocity->RightValue = ((Radius+3.75)/Radius)*SameSpeed;			
		}
		else
		{
			//半径为正时左轮负大，为负左轮负小		
			pLRWheelVelocity->LeftValue =  (Radius+3.75)/Radius*SameSpeed;
			pLRWheelVelocity->RightValue =  (Radius-3.75)/Radius*SameSpeed;			
		}
	}
	return 0;
}
//
//                                          &Robot[robotNo]
//                                                V  pRobot->x
int  CDecisionMakingx::Circle2point(dbROBOTPOSTURE* pRobot, dbPOINT Center, double Radius, double SameSpeed, dbLRWheelVelocity* pLRWheelVelocity)
{
	static int fmk = 0;
	RobotInford Roboti;
	Roboti.x = pRobot->x;
	Roboti.y = pRobot->y;
	Roboti.theta = pRobot->theta;
	if (Radius == 0)
	{
		pLRWheelVelocity->LeftValue = -SameSpeed;
		pLRWheelVelocity->RightValue = SameSpeed;
	}
	else
	{
		//if (fmk == 0)
		//{
		//	pLRWheelVelocity->LeftValue = ((Radius - 3.5) / Radius) * SameSpeed;
		//	pLRWheelVelocity->RightValue = ((Radius + 3.5) / Radius) * SameSpeed;
		//	fmk = 1;
		//}
		//if (distRobot2Pt(Roboti, Center) < Radius + 1.0 && distRobot2Pt(Roboti, Center) > Radius - 1.0)
		//{
		//	//半径为正时左轮小，为负左轮大	
		//	pLRWheelVelocity->LeftValue = ((Radius - 3.5) / Radius) * SameSpeed;
		//	pLRWheelVelocity->RightValue = ((Radius + 3.5) / Radius) * SameSpeed;
		//}
		if (SameSpeed > 0)
		{
			pLRWheelVelocity->LeftValue = ((Radius - 3.5) / Radius) * SameSpeed;
			pLRWheelVelocity->RightValue = ((Radius + 3.5) / Radius) * SameSpeed;
			//if (Radius > 0 && distRobot2Pt(Roboti, Center) > Radius + 1.0)
			//{
			//	//pLRWheelVelocity->RightValue++;
			//	pLRWheelVelocity->LeftValue--;
			//}
			//if (Radius > 0 && distRobot2Pt(Roboti, Center) < Radius - 1.0)
			//{
			//	//pLRWheelVelocity->LeftValue++;
			//	pLRWheelVelocity->RightValue--;
			//}
			//if (Radius < 0 && distRobot2Pt(Roboti, Center) > -Radius + 1.0)
			//{
			//	//pLRWheelVelocity->LeftValue++;
			//	pLRWheelVelocity->RightValue--;
			//}
			//if (Radius < 0 && distRobot2Pt(Roboti, Center) < -Radius - 1.0)
			//{
			//	//pLRWheelVelocity->RightValue++;
			//	pLRWheelVelocity->LeftValue--;
			//}

			//if (pLRWheelVelocity->LeftValue < ((Radius - 3.5) / Radius) * SameSpeed - 8)
			//{
			//	pLRWheelVelocity->LeftValue = ((Radius - 3.5) / Radius) * SameSpeed - 8;
			//}
			//if (pLRWheelVelocity->RightValue < ((Radius + 3.5) / Radius) * SameSpeed - 8)
			//{
			//	pLRWheelVelocity->RightValue = ((Radius + 3.5) / Radius) * SameSpeed - 8;
		    //}
		}
		else
		{
			//半径为正时左轮负大，为负左轮负小		
			pLRWheelVelocity->LeftValue = (Radius + 3.5) / Radius * SameSpeed;
			pLRWheelVelocity->RightValue = (Radius - 3.5) / Radius * SameSpeed;
		}
	}
	return 0;
}
/*******************************
注释目的：测试函数有无用到
注释时间：2021-8-7
//给定车和目标点，求出车以给定的速度以一定的时针方向经过该点的圆的轨迹,clockwise=1顺时针，=-1逆时针
int  CDecisionMakingx::CirclePassTarget(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double SameSpeed,int Clockwise,dbLRWheelVelocity* pLRWheelVelocity)
{
	double radius;
	double speed;
	double dx,dy;
	dbPOINT temp;
	
	//坐标变换，以小车中新为原点，小车朝向为y轴
	dx = Target.x - pROBOTPOSTURE->x;
	dy = Target.y - pROBOTPOSTURE->y;
	temp.x = dx*cos(pROBOTPOSTURE->theta - Pi/2) + dy*sin(pROBOTPOSTURE->theta - Pi/2);
	temp.y = -dx*sin(pROBOTPOSTURE->theta - Pi/2) + dy*cos(pROBOTPOSTURE->theta - Pi/2);
	
	if(fabs(temp.x) <= 0.001)//在新坐标系的y轴上
	{
		if(temp.y>0)//上半轴
		{
			pLRWheelVelocity->LeftValue = SameSpeed;
			pLRWheelVelocity->RightValue = SameSpeed;
		}
		else//下半轴
		{
			pLRWheelVelocity->LeftValue = -SameSpeed;
			pLRWheelVelocity->RightValue = -SameSpeed;
		}
		return 0;
	}
	if(Clockwise == CLOCKWISE)//顺时针
	{	
		speed = SameSpeed;		
		if(temp.x > 0)//在新坐标系的第一、四象限
			radius = -SolveRadius(temp);
		else //在新坐标系的第二、三象限
			radius = SolveRadius(temp);
	}
	else if(Clockwise == ANTICLOCK)//逆时针
	{
		speed = -SameSpeed;		
		if(temp.x > 0)//在新坐标系的第一、四象限
			radius = SolveRadius(temp);
		else //在新坐标系的第二、三象限
			radius = -SolveRadius(temp);
	}
	Circle(radius,speed,pLRWheelVelocity);
	return 1;
}
*******************************/
int CDecisionMakingx::TurnToAnglePD(dbROBOTPOSTURE *pRobot,double dbAngle,int clock,dbLRWheelVelocity *pSpeed)
//本函数用于使小车的方向以给定的时钟方向快速转到所要求的角度方向
//Robot为小车的位置信息，Angle为需要转向的角度，pSpeed为返回的左右轮速
//pPD为比例、微分调节参数结构
{
	double Difference,SameSpeed;
	int Quadrant = 0;
	Difference=pRobot->theta-dbAngle;
    Difference = cn_AngleTrim2PI(Difference);
	if (Difference <= m_AngleParameter.AngleError)//判断是否在角度误差限之内
	{
		pSpeed->LeftValue=0.;
		pSpeed->RightValue=0.;
		return 1;
	}
	if (clock==ANTICLOCK)
		Difference=2*Pi-Difference;
	else if (clock == NOCLOCK)
	{
		if (Difference >= 0 &&  Difference < Pi/2)//判断角度差所在象限
			Quadrant=1;
		else if (Difference >= Pi/2 &&  Difference < Pi)
		{
			Quadrant=2;
			Difference=Pi-Difference;
		}
		else if (Difference >= Pi && Difference < 3*Pi/2) 
		{
			Quadrant=3;
			Difference=Difference-Pi;
		}
		else
		{
			Quadrant=4;
			Difference=2*Pi-Difference;
		}
	}
	//此处进行PD调节
	if(clock==0)
		m_AngleParameter.Kp = 18.5;
    SameSpeed=m_AngleParameter.Kp*Difference/*+m_AngleParameter.Kd*(Difference-m_Front)*/;
	if (SameSpeed>m_AngleParameter.MaxAngleSpeed)
		SameSpeed=m_AngleParameter.MaxAngleSpeed;
	//m_Front=Difference;
	if (clock==CLOCKWISE)
	{
		pSpeed->LeftValue=SameSpeed;
		pSpeed->RightValue=-SameSpeed;
	}
	else if (clock == ANTICLOCK)
	{
		pSpeed->LeftValue=-SameSpeed;
		pSpeed->RightValue=SameSpeed;
	}
	else 
	{
		switch(Quadrant)
		{
		case 1://顺时针旋转 
		case 3:
			{
				pSpeed->LeftValue=SameSpeed;
				pSpeed->RightValue=-SameSpeed;
				break;                     
			}
		case 2://逆时针旋转
		case 4:
			{
				pSpeed->LeftValue=-SameSpeed;
				pSpeed->RightValue=SameSpeed;
				break;
			}
		}
	}	
	return 1;
}
int CDecisionMakingx::s_TurnToAnglePD(dbROBOTPOSTURE *pRobot,double dbAngle,dbLRWheelVelocity *pSpeed)
//本函数用于使小车快速转向指定点
//Robot为小车位置信息，Point为转向的点，pSpeed为返回的左右轮速
//Kp、Kd为比例、微分调节参数
{
	double theta,theta1;
	double SameSpeed;
	dbAngle = cn_AngleTrim2PI(dbAngle);
	pRobot->theta = cn_AngleTrim2PI(pRobot->theta);
	theta = pRobot->theta - dbAngle;
	if(theta < -Pi) 
		theta = 2*Pi + theta;
	else if(theta > Pi) 
		theta =  theta - 2*Pi;
	theta1 = fabs(theta);
	if (theta1 < m_AngleParameter.AngleError)//判断是否在角度误差限之内
	{
		pSpeed->LeftValue = 0;
		pSpeed->RightValue = 0;
		return 1;
	}
    SameSpeed = m_AngleParameter.Kp*theta1 + m_AngleParameter.Kd*(theta1 - m_Front);
	if (SameSpeed > m_AngleParameter.MaxAngleSpeed)
		SameSpeed = m_AngleParameter.MaxAngleSpeed;
	m_Front = theta1;
	if(theta < 0)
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
/************************************************************************************
函数名	：TurnTo(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT target,int wNo,int Vbase,dbLRWheelVelocity *pSpeed)
创建日期：19/4/2001
作者	：
功能	：转身拨球
参数	：	robot				机器人位姿
target				目标点
ball				球的位置
wNo					拨球方式
Vbase				基准速度
************************************************************************/
/**************************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::TurnTo(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT target,int Vbase,dbLRWheelVelocity *pSpeed)//int wNo,从括号内移出来的被注释化的
{
	double	robotL = 7.5;
	double theta;
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	ball.y = 180 - ball.y;
	target.y = 180 - target.y;
	theta = cn_AngleTrim2PI(robot->theta);
	dbPOINT pt[5];
	//求机器人的四个顶点
	pt[1].x = robot->x + (sqrt(2)*cos(theta - Pi/4)/2)*robotL;
	pt[1].y = robot->y + (sqrt(2)*sin(theta - Pi/4)/2)*robotL;
	pt[2].x = robot->x + (sqrt(2)*cos(theta + Pi/4)/2)*robotL;
	pt[2].y = robot->y + (sqrt(2)*sin(theta + Pi/4)/2)*robotL;
	pt[3].x = robot->x + (sqrt(2)*cos(theta + 3*Pi/4)/2)*robotL;
	pt[3].y = robot->y + (sqrt(2)*sin(theta + 3*Pi/4)/2)*robotL;
	pt[4].x = robot->x + (sqrt(2)*cos(theta - 3*Pi/4)/2)*robotL;
	pt[4].y = robot->y + (sqrt(2)*sin(theta - 3*Pi/4)/2)*robotL;
	//四个顶点和球的距离
	double distpt2ball[5];
	distpt2ball[1] = (pt[1].x-ball.x)*(pt[1].x-ball.x) + (pt[1].y-ball.y)*(pt[1].y-ball.y);
	distpt2ball[2] = (pt[2].x-ball.x)*(pt[2].x-ball.x) + (pt[2].y-ball.y)*(pt[2].y-ball.y);
	distpt2ball[3] = (pt[3].x-ball.x)*(pt[3].x-ball.x) + (pt[3].y-ball.y)*(pt[3].y-ball.y);
	distpt2ball[4] = (pt[4].x-ball.x)*(pt[4].x-ball.x) + (pt[4].y-ball.y)*(pt[4].y-ball.y);
	//找到距离球最近的两个顶点
	int ptNo[5];
	for(int i=0;i<=5;i++)
		ptNo[i]=i;
	double temp;
	int tempi;
	for(int i=0;i<3;i++)
	{
		for(int j=1;j<=3-i;j++)
		{
			if(distpt2ball[j] < distpt2ball[j+1])
			{
				temp = distpt2ball[j];
				tempi = ptNo[j];
				distpt2ball[j] = distpt2ball[j+1];
				ptNo[j] = ptNo[j+1];
				distpt2ball[j+1] = temp;
				ptNo[j+1] = tempi;
			}
		}
	}
	//找到离球近的两个点中距离目标点远的那个点
	double distpt2target1,distpt2target2;
	distpt2target1 = (pt[ptNo[3]].x-target.x)*(pt[ptNo[3]].x-target.x) + (pt[ptNo[3]].y-target.y)*(pt[ptNo[3]].y-target.y);
	distpt2target2 = (pt[ptNo[4]].x-target.x)*(pt[ptNo[4]].x-target.x) + (pt[ptNo[4]].y-target.y)*(pt[ptNo[4]].y-target.y);
	if(distpt2target1 > distpt2target2)
	{
		tempi = ptNo[3];
		ptNo[3] = ptNo[4];
		ptNo[4] = tempi;
	}
	if(ptNo[3] < ptNo[4] && ptNo[3] != 4 && ptNo[4] != 1 || ptNo[3]==1 && ptNo[4] == 4)
	{
		pSpeed->LeftValue =- Vbase;
		pSpeed->RightValue = Vbase;
	}
	else
	{
		pSpeed->LeftValue = Vbase;
		pSpeed->RightValue =- Vbase;
	}
	return 1;
}
**************************************************************/

int CDecisionMakingx::TurnToPointPD(dbROBOTPOSTURE *pRobot,dbPOINT Point,int clock,dbLRWheelVelocity *pSpeed)	
//本函数用于使小车快速转向指定点, clock==1顺 -1逆 0自动最快方式
//pRobot为当前车号小车的位置信息，Point为要转向的点即目标点Target，pSpeed为返回的小车左右轮速
//Kp、Kd为比例、微分调节参数
{
	double Angle;//用于存放从点point1到点point的方向角
	int Result;  //作为一个判断标志位，标志PointToPointDirectionAngle求解成功与否
	dbPOINT Point1;
	Point1.x=pRobot->x;//将当前小车的位置坐标赋值给Point1
	Point1.y=pRobot->y;
	Result=PointToPointDirectionAngle(Point1,Point,&Angle);//求解从点point1到点point的方向角，成功返回1，否则，返回0//求得（0—2pi)之间的弧度方向角存于Angle, 返回Angle
	if (Result==0)
		return 0;
	Result=TurnToAnglePD(pRobot,Angle,clock,pSpeed);
	return (Result);
}
/*****************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::Turn(double dbVelocity,int clock,dbLRWheelVelocity *pSpeed)
//本函数用于定点旋转，成功返回1，
//Velocity为要求旋转的角速度，Velocity为正，按逆时针方向旋转，为负，
//按顺时针方向旋转，pSpeed为返回的左右轮速
{
	if (clock == CLOCKWISE)
	{
		pSpeed->LeftValue=dbVelocity;
		pSpeed->RightValue=-dbVelocity;
	}
	else 
	{
		pSpeed->LeftValue=-dbVelocity;
		pSpeed->RightValue=dbVelocity;
	}
	return 1;
}
*****************************************/
/*****************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::MoveOnAngle(dbROBOTPOSTURE *pRobot,double Angle,double speed,dbLRWheelVelocity *pSpeed)
//本函数用于小车沿某一角度方向移动,
//
{
	double Difference;
	Difference=pRobot->theta-Angle;
	Difference = cn_AngleTrim2PI(Difference);
	if (Difference >= 0 && Difference < Pi/2)
	{
		pSpeed->LeftValue=speed;
		pSpeed->RightValue=pSpeed->LeftValue*cos(Difference);
	}
	else
		if (Difference >= Pi/2 && Difference < Pi)
		{
			pSpeed->LeftValue=-speed;
			pSpeed->RightValue=pSpeed->LeftValue*cos(Pi-Difference);
		}
		else
			if (Difference >= Pi && Difference < Pi*3/2)
			{
				pSpeed->RightValue=-speed;
				pSpeed->LeftValue=pSpeed->RightValue*cos(Difference-Pi);
			}
			else
			{
				pSpeed->RightValue=speed;
				pSpeed->LeftValue=pSpeed->RightValue*cos(2*Pi-Difference);
			}
			return 1;
}
*****************************************/
/***********************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::s_MoveOnAngle(dbROBOTPOSTURE *pRobot,double Angle,double speed,dbLRWheelVelocity *pSpeed)
//本函数用于小车沿某一角度方向移动,
//
{
	double Difference;
	Angle = cn_AngleTrim2PI(Angle);
	pRobot->theta = cn_AngleTrim2PI(pRobot->theta);
	Difference = pRobot->theta - Angle;
	if(Difference < -Pi) 
		Difference = 2*Pi + Difference;
	else if(Difference > Pi) 
		Difference = Difference - 2*Pi;
	if (fabs(Difference) < m_AngleParameter.AngleError)
	{
		pSpeed->LeftValue = speed;
		pSpeed->RightValue = speed;
	}
	else if(Difference > 0)
	{
		pSpeed->LeftValue = speed;
		pSpeed->RightValue = pSpeed->LeftValue*cos(Difference);
	}
	else if(Difference < 0 )
	{
		pSpeed->RightValue = speed;
		pSpeed->LeftValue = pSpeed->RightValue*cos(Difference);
	}
	return 1;
}
*******************************************/
//以优余弦曲线到定点
int CDecisionMakingx::Move2Pt(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,dbLRWheelVelocity* pLRWheelVelocity)
{
	double theta;
	double dx,dy,dx1,dy1;
	double k1 = 1.0;
	double distance;
	
	//坐标变换，先平移后转角，以小车中心为原点，小车朝向为y轴
	dx1 = Target.x - pROBOTPOSTURE->x;
	dy1 = Target.y - pROBOTPOSTURE->y;
	dx = dx1*cos(pROBOTPOSTURE->theta-Pi/2) + dy1*sin(pROBOTPOSTURE->theta-Pi/2);
	dy = -dx1*sin(pROBOTPOSTURE->theta-Pi/2) + dy1*cos(pROBOTPOSTURE->theta-Pi/2);
	
	distance = sqrt(dx*dx+dy*dy);
	theta = atan2(dy,dx);	
	if(fabs(fabs(theta) - Pi/2) > m_AngleParameter.MaxAngle)
	{
		TurnToPointPD(pROBOTPOSTURE,Target,0,pLRWheelVelocity);
		return 0;
	}
	//	if(theta < Pi/7) theta *= 2.0;
	if(fabs(dx) < 1.0)
	{
		if(dy > 0)
		{
			pLRWheelVelocity->LeftValue = k1*m_MoveParameter.V_max;
			pLRWheelVelocity->RightValue = k1*m_MoveParameter.V_max;
		}
		else
		{
			pLRWheelVelocity->LeftValue = -k1*m_MoveParameter.V_max;
			pLRWheelVelocity->RightValue = -k1*m_MoveParameter.V_max;
		}
	}
	else if(dx > 1.0 && dy >= 0)//第一象限
	{
		pLRWheelVelocity->LeftValue = k1*m_MoveParameter.V_max;
		pLRWheelVelocity->RightValue = cos(Pi/2 - theta)*k1*m_MoveParameter.V_max;
	}
	else if(dx < 1.0 && dy >= 0)//第二象限
	{
		pLRWheelVelocity->LeftValue = cos(theta - Pi/2)*k1*m_MoveParameter.V_max;
		pLRWheelVelocity->RightValue = k1*m_MoveParameter.V_max;
	}
	else if(dx < 1.0 && dy < 0)//第三象限
	{
		pLRWheelVelocity->LeftValue = -cos(theta + Pi/2)*k1*m_MoveParameter.V_max;
		pLRWheelVelocity->RightValue = -k1*m_MoveParameter.V_max;
	}
	else//第四象限
	{	
		pLRWheelVelocity->LeftValue = -k1*m_MoveParameter.V_max;
		pLRWheelVelocity->RightValue = -cos(theta + Pi/2)*k1*m_MoveParameter.V_max;
	}
	
	return 0;
}
//以余弦曲线且按给定的速度到定点
int CDecisionMakingx::Move2Pt(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double speed,dbLRWheelVelocity* pLRWheelVelocity)
{
	double theta,temp_theta;
	double dx,dy,dx1,dy1;
	double k1 = 1.0;
	double distance;
	
	//坐标变换，先平移后转角，以小车中心为原点，小车朝向为y轴
	dx1 = Target.x - pROBOTPOSTURE->x;
	dy1 = Target.y - pROBOTPOSTURE->y;
	dx = dx1*cos(pROBOTPOSTURE->theta-Pi/2) + dy1*sin(pROBOTPOSTURE->theta-Pi/2);
	dy = -dx1*sin(pROBOTPOSTURE->theta-Pi/2) + dy1*cos(pROBOTPOSTURE->theta-Pi/2);
	
	distance = sqrt(dx*dx+dy*dy);
	theta = atan2(dy,dx);	
	
	if(fabs(dx) < 1)
	{
		if(dy > 0)
		{
			pLRWheelVelocity->LeftValue = k1*speed;
			pLRWheelVelocity->RightValue = k1*speed;
		}
		else
		{
			pLRWheelVelocity->LeftValue = -k1*speed;
			pLRWheelVelocity->RightValue = -k1*speed;
		}
	}
	else if(dx > 1 && dy >= 0)//第一象限
	{
		temp_theta = Pi/2 - theta;
		if(temp_theta < Pi/7) temp_theta *= 2;
		pLRWheelVelocity->LeftValue = k1*speed;
		pLRWheelVelocity->RightValue = cos(temp_theta)*k1*speed;
	}
	else if(dx < -1 && dy >= 0)//第二象限
	{
		temp_theta = theta - Pi/2;
		if(fabs(temp_theta) < Pi/7) temp_theta *= 2;
		pLRWheelVelocity->LeftValue = cos(temp_theta)*k1*speed;
		pLRWheelVelocity->RightValue = k1*speed;
	}
	else if(dx < -1 && dy < 0)//第三象限
	{
		temp_theta = theta + Pi/2;
		if(fabs(temp_theta) < Pi/7) temp_theta *= 2;
		pLRWheelVelocity->LeftValue = -cos(temp_theta)*k1*speed;
		pLRWheelVelocity->RightValue = -k1*speed;
	}
	else//第四象限
	{	
		temp_theta = theta + Pi/2;
		if(fabs(temp_theta) < Pi/7) temp_theta *= 2;
		pLRWheelVelocity->LeftValue = -k1*speed;
		pLRWheelVelocity->RightValue = -cos(temp_theta)*k1*speed;
	}
	return 0;
}
int CDecisionMakingx::ToPositionPDchampion(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double RobotV, double end_speed,dbLRWheelVelocity* pLRWheelVelocity)
{                                                                             //vBase是使小车到达定点时保持一定的速度
    //if (same_speed > 120)	//70 
		//same_speed = 120;

	//vBase是使小车到达定点时保持一定的速度
	double same_speed;
	double samespeed;
	int clock_sign,move_sign;
	double theta,theta_e1;			//e1为当前角度误差
	double dx,dy,dx1,dy1,distance;
	double speed;
	double Kp;

	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1=Target.x-pROBOTPOSTURE->x;
	dy1=Target.y-pROBOTPOSTURE->y;
	dx=dx1*cos(pROBOTPOSTURE->theta-Pi/2)+dy1*sin(pROBOTPOSTURE->theta-Pi/2);
	dy=-dx1*sin(pROBOTPOSTURE->theta-Pi/2)+dy1*cos(pROBOTPOSTURE->theta-Pi/2);
	theta=atan2(dy,dx);				//目标点的方向角

	/////////////////////////////////////
	/////////速度调节
	distance = sqrt(dx*dx+dy*dy);
	if(distance>=170)
	{
		samespeed=100;
	}
	else if(distance>=130)
	{
        samespeed = 0.16*distance+69.2;
	}
	else
	{
        samespeed = 0.576*distance+15.12;
	}
	if(RobotV<=samespeed)
	{
		same_speed = samespeed;
	}
	else
	{
		same_speed = RobotV;
	}
	double distancelimit;
	if(RobotV<=60)
	{
		distancelimit = 0.332675*RobotV-1.13025;
		if(RobotV<10)
			distancelimit = 2;
	}
	else
	{
        distancelimit = RobotV - 45;
	}
	//远程高速
	//为了使到定点时保持一定的速度,用增大距离的方法
    //if(end_speed>same_speed)
	   //end_speed=same_speed;
	//if(distance > m_MoveParameter.max_distance)	//	75.0*Pi/180.0
	if(distance>distancelimit)
		speed = same_speed;		
	else //近程线性减速
		//speed = distance/m_MoveParameter.max_distance*same_speed;
		speed = RobotV*(4/5)*distance/distancelimit;
	
	//低速不低
	if(RobotV < end_speed) 
		speed = end_speed;
		
	/////////////////////////////////////

    
    if(distance>25)
	{
	
			if(fabs(fabs(theta)-Pi/2)<0.15*Pi)
			{
				theta = cn_AngleTrim2PI(theta);
				if(theta <= Pi/2)//第一象限
				{
					move_sign = 1;
					clock_sign = 1;
					theta_e1 = Pi/2 - theta;
				}
				else if(theta <= Pi)//第二象限
				{
					move_sign = 1;
					clock_sign = -1;
					theta_e1 = theta - Pi/2;
				}
				else if(theta <= 3*Pi/2)//第三象限
				{
					move_sign = -1;
					clock_sign = 1;
					theta_e1 = 3*Pi/2 - theta;
				}
				else//第四象限
				{
					move_sign = -1;
					clock_sign = -1;
					theta_e1 = theta - 3*Pi/2;
				}
				Kp=(45/Pi)*theta_e1+5.5;

				//pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
				//pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
				pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(Kp*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
				pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(Kp*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
                
				//保存本周期角度误差，下一周期作微分用	
				theta_e1=theta_e1;
				
			}
			else
			{
				double sp=45;
				double angle_e=fabs(fabs(theta)-Pi/2);
				double r=30/angle_e;
				double d=7.5;
				theta = cn_AngleTrim2PI(theta-Pi/2);
				if(theta<Pi/2)
				{
					pLRWheelVelocity->LeftValue = sp*(r-d/2)/r;
	     			pLRWheelVelocity->RightValue = sp*(r+d/2)/r;
				}
				else if(theta<Pi)
				{
					pLRWheelVelocity->LeftValue = -sp*(r-d/2)/r;
	     			pLRWheelVelocity->RightValue = -sp*(r+d/2)/r;
				}
				else if(theta<Pi*1.5)
				{
					pLRWheelVelocity->LeftValue = -sp*(r+d/2)/r;
	     			pLRWheelVelocity->RightValue = -sp*(r-d/2)/r;
				}
				else
				{
					pLRWheelVelocity->LeftValue = sp*(r+d/2)/r;
	     			pLRWheelVelocity->RightValue = sp*(r-d/2)/r;
				}
				
			}
		
	}
	else
	{
		if(fabs(fabs(theta)-Pi/2)>m_AngleParameter.MaxAngle)
		{
		    TurnToPointPD(pROBOTPOSTURE,Target,NOCLOCK,pLRWheelVelocity);
		    pLRWheelVelocity->LeftValue /= 2.2;		//2
		    pLRWheelVelocity->RightValue /= 2.2;
			
		  return 0;
		}
             theta = cn_AngleTrim2PI(theta);
				if(theta <= Pi/2)//第一象限
				{
					move_sign = 1;
					clock_sign = 1;
					theta_e1 = Pi/2 - theta;
				}
				else if(theta <= Pi)//第二象限
				{
					move_sign = 1;
					clock_sign = -1;
					theta_e1 = theta - Pi/2;
				}
				else if(theta <= 3*Pi/2)//第三象限
				{
					move_sign = -1;
					clock_sign = 1;
					theta_e1 = 3*Pi/2 - theta;
				}
				else//第四象限
				{
					move_sign = -1;
					clock_sign = -1;
					theta_e1 = theta - 3*Pi/2;
				}
                Kp=(45/Pi)*theta_e1+5.5;
				//pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
				//pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
                pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(Kp*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
				pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(Kp*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e1));
				
				//保存本周期角度误差，下一周期作微分用	
				theta_e1=theta_e1;			
	}
  return 0;
}
//到定点,PD算法(只用了Kp没用Kd)
int CDecisionMakingx::ToPositionPD(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double same_speed, // pROBOTPOSTURE 是对应车号小车的场地物体浮点位姿信息  //Target小车和球中点位置//same_speed 小车总速度（左右轮速相同）
								   double end_speed,dbLRWheelVelocity* pLRWheelVelocity)           // end_speed 最终小车速度//dbLRWheelVelocity* pLRWheelVelocity 小车左右轮速
{ 
    if (same_speed > 120)	//70 
		same_speed = 120;   //现定最高档速为120，限定车速。
	
	//vBase 是使小车到达定点时保持一定的速度
	int clock_sign,move_sign;
	double theta,theta_e1;			//e1为当前角度误差
	static double theta_e2 = 0;		//e2为上一周期角度误差
	double dx,dy,dx1,dy1,distance;
	double speed;
	
	//坐标变换，以小车中心为原点，小车朝向为y轴   （原理：矩阵的旋转变换）
	dx1=Target.x-pROBOTPOSTURE->x;
	dy1=Target.y-pROBOTPOSTURE->y;
	dx=dx1*cos(pROBOTPOSTURE->theta-Pi/2)+dy1*sin(pROBOTPOSTURE->theta-Pi/2);
	dy=-dx1*sin(pROBOTPOSTURE->theta-Pi/2)+dy1*cos(pROBOTPOSTURE->theta-Pi/2);
	theta=atan2(dy,dx);				//求目标点在坐标变换后的方向角（-Pi~Pi），目标点仍是Target点
	distance = sqrt(dx*dx+dy*dy);   //求车与目标点Target之间距离,Target为车与球中点
	
	
	/////////速度调节
	//远程高速
	//为了使到定点时保持一定的速度,用增大距离的方法
    if(end_speed>same_speed)
		end_speed=same_speed;
	if(distance > m_MoveParameter.max_distance)	//75.0*Pi/180.0  m_MoveParameter.max_distance=40
		speed = same_speed;		
	else //近程线性减速
		speed = distance/m_MoveParameter.max_distance*same_speed;
	if(speed < end_speed) //低速不低
		speed = end_speed;
	/////////////////////////////////////
	
	//distance = sqrt(dx*dx+dy*dy); 求车与目标点Target之间距离,Target为车与球中点，“跑点”即小车是跑向这个点。
    if(distance>25)
	{
		if(fabs(fabs(theta)-Pi/2)<0.15*Pi)//0.15*Pi=27度
		{
			theta = cn_AngleTrim2PI(theta);//trim theta to between 0 and 2pi
			if(theta <= Pi/2)//第一象限
			{
				move_sign = 1;
				clock_sign = 1;
				theta_e1 = Pi/2 - theta;//本周期角度误差
			}
			else if(theta <= Pi)//第二象限
			{
				move_sign = 1;
				clock_sign = -1;
				theta_e1 = theta - Pi/2;//角度误差
			}
			else if(theta <= 3*Pi/2)//第三象限
			{
				move_sign = -1;
				clock_sign = 1;
				theta_e1 = 3*Pi/2 - theta;//角度误差
			}
			else//第四象限
			{
				move_sign = -1;
				clock_sign = -1;
				theta_e1 = theta - 3*Pi/2;//角度误差
			}
			
			pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1);//m_MoveParameter.kp4pospd=12
			pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
			//保存本周期角度误差，下一周期作微分用	
			theta_e2=theta_e1;//直接赋值可能调用会出错，会用到其他车号的数据	
		}
		
		else//>0.15*Pi=27度
		{
			double sp=45;
			double angle_e=fabs(fabs(theta)-Pi/2);
			double r=30/angle_e;//为什么这么赋值???
			double d=7.5;
			theta = cn_AngleTrim2PI(theta-Pi/2);//trim theta to between 0 and 2pi
			if(theta<Pi/2)//第一项限
			{
				pLRWheelVelocity->LeftValue = sp*(r-d/2)/r;
				pLRWheelVelocity->RightValue = sp*(r+d/2)/r;
			}
			else if(theta<Pi)//第二项限
			{
				pLRWheelVelocity->LeftValue = -sp*(r-d/2)/r;
				pLRWheelVelocity->RightValue = -sp*(r+d/2)/r;
			}
			else if(theta<Pi*1.5)//第三项限
			{
				pLRWheelVelocity->LeftValue = -sp*(r+d/2)/r;
				pLRWheelVelocity->RightValue = -sp*(r-d/2)/r;
			}
			else//第四项限
			{
				pLRWheelVelocity->LeftValue = sp*(r+d/2)/r;
				pLRWheelVelocity->RightValue = sp*(r-d/2)/r;
			}
			
		}
		
	}
	
	else//distance<=25
	{
		if(fabs(fabs(theta)-Pi/2)>m_AngleParameter.MaxAngle)  //m_AngleParameter.MaxAngle = 75.0*Pi/180.0（75度）
		{
			TurnToPointPD(pROBOTPOSTURE,Target,NOCLOCK,pLRWheelVelocity);
			pLRWheelVelocity->LeftValue /= 2.2;		//2
			pLRWheelVelocity->RightValue /= 2.2;
			return 0;
		}
		
		theta = cn_AngleTrim2PI(theta);
		if(theta <= Pi/2)//第一象限
		{
			move_sign = 1;
			clock_sign = 1;
			theta_e1 = Pi/2 - theta;//角度误差
		}
		else if(theta <= Pi)//第二象限
		{
			move_sign = 1;
			clock_sign = -1;
			theta_e1 = theta - Pi/2;//角度误差
		}
		else if(theta <= 3*Pi/2)//第三象限
		{
			move_sign = -1;
			clock_sign = 1;
			theta_e1 = 3*Pi/2 - theta;//角度误差
		}
		else//第四象限
		{
			move_sign = -1;
			clock_sign = -1;
			theta_e1 = theta - 3*Pi/2;//角度误差
		}
		
		pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
		pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
		//保存本周期角度误差，下一周期作微分用	
		theta_e2=theta_e1;	
	}
	return 0;
}

//ToPositionPD+防打滑
int CDecisionMakingx::ToPositionPDlimit(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double same_speed,
										double end_speed,dbLRWheelVelocity* pLRWheelVelocity)
{
    if (same_speed > 120)	//70 
		same_speed = 120;
	
	int clock_sign,move_sign;
	double theta,theta_e1;			//e1为当前角度误差
	static double theta_e2 = 0;		//e2为上一周期角度误差
	double dx,dy,dx1,dy1,distance;
	double speed;
	
	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1=Target.x-pROBOTPOSTURE->x;
	dy1=Target.y-pROBOTPOSTURE->y;
	dx=dx1*cos(pROBOTPOSTURE->theta-Pi/2)+dy1*sin(pROBOTPOSTURE->theta-Pi/2);
	dy=-dx1*sin(pROBOTPOSTURE->theta-Pi/2)+dy1*cos(pROBOTPOSTURE->theta-Pi/2);
	theta=atan2(dy,dx);				//目标点的方向角
	
	/////////速度调节
	distance = sqrt(dx*dx+dy*dy);
	//远程高速
	//为了使到定点时保持一定的速度,用增大距离的方法
    if(end_speed>same_speed)
		end_speed=same_speed;
	if(distance > m_MoveParameter.max_distance)//75.0*Pi/180.0
		speed = same_speed;
	else //近程线性加速
		speed = distance/m_MoveParameter.max_distance*same_speed;
	
	//低速不低
	if(speed < end_speed)
		speed = end_speed;
	
    if(distance>25)
	{
		if(fabs(fabs(theta)-Pi/2)<0.15*Pi)
		{
			theta = cn_AngleTrim2PI(theta);
			if(theta <= Pi/2)//第一象限
			{
				move_sign = 1;
				clock_sign = 1;
				theta_e1 = Pi/2 - theta;
			}
			else if(theta <= Pi)//第二象限
			{
				move_sign = 1;
				clock_sign = -1;
				theta_e1 = theta - Pi/2;
			}
			else if(theta <= 3*Pi/2)//第三象限
			{
				move_sign = -1;
				clock_sign = 1;
				theta_e1 = 3*Pi/2 - theta;
			}
			else//第四象限
			{
				move_sign = -1;
				clock_sign = -1;
				theta_e1 = theta - 3*Pi/2;
			}
			
			//pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
			//pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
		
			//防止打滑，与CS_Curveshootfball里的防止打滑类似
			if(m_MoveParameter.kp4pospd*theta_e1>vx/speed)
			{
				pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(vx/speed);
				pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(vx/speed);
			}
			else
			{
				pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
				pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
			}
			//保存本周期角度误差，下一周期作微分用	
			theta_e2=theta_e1;	
		}
		
		else
		{
			double sp=45;
			double angle_e=fabs(fabs(theta)-Pi/2);
			double r=30/angle_e;
			double d=7.5;
			theta = cn_AngleTrim2PI(theta-Pi/2);
			if(theta<Pi/2)
			{
				pLRWheelVelocity->LeftValue = sp*(r-d/2)/r;
				pLRWheelVelocity->RightValue = sp*(r+d/2)/r;
			}
			else if(theta<Pi)
			{
				pLRWheelVelocity->LeftValue = -sp*(r-d/2)/r;
				pLRWheelVelocity->RightValue = -sp*(r+d/2)/r;
			}
			else if(theta<Pi*1.5)
			{
				pLRWheelVelocity->LeftValue = -sp*(r+d/2)/r;
				pLRWheelVelocity->RightValue = -sp*(r-d/2)/r;
			}
			else
			{
				pLRWheelVelocity->LeftValue = sp*(r+d/2)/r;
				pLRWheelVelocity->RightValue = sp*(r-d/2)/r;
			}
			
		}	
	}
	else
	{
		if(fabs(fabs(theta)-Pi/2)>m_AngleParameter.MaxAngle)
		{
			TurnToPointPD(pROBOTPOSTURE,Target,NOCLOCK,pLRWheelVelocity);
			pLRWheelVelocity->LeftValue /= 2.2;		//2
			pLRWheelVelocity->RightValue /= 2.2;
			return 0;
		}
		theta = cn_AngleTrim2PI(theta);
		if(theta <= Pi/2)//第一象限
		{
			move_sign = 1;
			clock_sign = 1;
			theta_e1 = Pi/2 - theta;
		}
		else if(theta <= Pi)//第二象限
		{
			move_sign = 1;
			clock_sign = -1;
			theta_e1 = theta - Pi/2;
		}
		else if(theta <= 3*Pi/2)//第三象限
		{
			move_sign = -1;
			clock_sign = 1;
			theta_e1 = 3*Pi/2 - theta;
		}
		else//第四象限
		{
			move_sign = -1;
			clock_sign = -1;
			theta_e1 = theta - 3*Pi/2;
		}
		
		//pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
		//pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
		if(m_MoveParameter.kp4pospd*theta_e1>vx/speed)
		{
			pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(vx/speed);
			pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(vx/speed);
		}
		else
		{
			pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
			pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
		}
		//保存本周期角度误差，下一周期作微分用	
		theta_e2=theta_e1;
		
	}
	return 0;
}

/************************************************************************************
函数名	：ToPositionNew(robotInformation &robot, point targetpt, ballInformation &ball, float samespeed, BOOL IfEndprocess)
创建日期：19/4/2001
作者	：
功能	：到下个位姿
参数	：	robot					机器人位姿
targetpt				目标点
ball					球
samespeed				同向速度
************************************************************************/

int CDecisionMakingx::ToPositionNew(dbROBOTPOSTURE* robot, ballInformation ball,dbPOINT directionpt, double samespeed, 
									int IfEndprocess,dbLRWheelVelocity* pSpeed)
{
	//-----------------------------------------
	if (samespeed>=75)//65
	{
		samespeed=75;
	}
	//-----------------------------------------
	int vemax;
	vemax = 120;
	double dist;
	double Dx,Dy;
	double Anglerb2ball;
	dbPOINT	ballPt;
	double delta,angletemp;
	double kp4new = 15.0;
	delta = 6.5;
	ballPt = ball;
	angletemp = Getpt2ptAngle(ballPt,directionpt);
	//ball.x = ball.x - delta*sin(angletemp);
	//ball.y = ball.y + delta*cos(angletemp);
	
	//转换坐标原点	
	ball.y = 180 - ball.y;
	directionpt.y = 180 - directionpt.y;
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	
	//计算机器人到球的距离与角度
	Dx = ball.x - robot->x;
	Dy = ball.y - robot->y;
	dist = sqrt(Dx*Dx+Dy*Dy);
	Anglerb2ball = atan2(Dy ,Dx);
	Anglerb2ball = cn_AngleTrim2PI(Anglerb2ball);
	
	//计算ball到directionpt的角度
	double Angleball2dpt;
	Dx = directionpt.x - ball.x;
	Dy = directionpt.y - ball.y;
	Angleball2dpt = atan2(Dy ,Dx);
	Angleball2dpt = cn_AngleTrim2PI(Angleball2dpt);
	
	//计算两者的差值
	double angle;
	angle = Angleball2dpt - Anglerb2ball;
	angle = cn_AngleTrim2PI(angle);
	if(angle >Pi)//(-Pi~Pi)
		angle -=2*Pi;
	double sign;
	if(angle>0)
		sign =1;
	else 
		sign =-1;
	
	//计算下个周期的目标角度
	//TNpara表示若车球连线与球目标点连线的夹角小于0.06pi（11度左右），或车与球的距离大于50，则返回0。
	double disiredAngle;
	disiredAngle = Anglerb2ball - sign*TNpara(IfEndprocess,*robot,ball,directionpt,distRobot2Pt(*robot,ball),fabs(angle));
	disiredAngle = cn_AngleTrim2PI(disiredAngle);
	
	//计算角度偏差
	double Angle_e;
	Angle_e = disiredAngle - robot->theta;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	
	//计算左右轮速度差并计算出左右轮速度	
	double ka,la;
	la = Pi*0.5;
	if(robot->x<7||robot->x>wallright-7.0||robot->y<7||robot->y>walltop-7.0)
		la = Pi*0.27;
	
	ka=samespeed;
	
	///////////////////加上对球运动方向的预测///////////////////////////////
	if(ballCharacter.velocity>0.5)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
		double k1,k2;
		k1 = ballCharacter.velocity*24*cos(d_BallVelAngle)+ka*cos(disiredAngle);
		k2 = ballCharacter.velocity*24*sin(d_BallVelAngle)+ka*sin(disiredAngle);
		disiredAngle = atan2(k2,k1);
		disiredAngle = cn_AngleTrim2PI(disiredAngle);
		ka = sqrt(k1*k1+k2*k2);
		if(ka>90) ka = 90;
	}
	////////////////////////////////////////////////////////////////////////////////
	
	double speed_e;//左右轮速度差
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		if(fabs(Angle_e)>la)
			samespeed = 0;
		else
			//samespeed = ka*(Pi/2-fabs(Angle_e))/la;
			samespeed = ka*(la-fabs(Angle_e))/la;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		if(fabs(Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Pi-Angle_e))/la;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		if(fabs(Angle_e - Pi)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e - Pi))/la;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		if(fabs(2*Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(2*Pi - Angle_e))/la;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	
	if(pSpeed->LeftValue>vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if(pSpeed->LeftValue<-vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if(pSpeed->RightValue<-vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if(pSpeed->RightValue>vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}

	//修改成自然坐标系
	ball = ballPt;
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	//ball.y = 180 - ball.y;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	EndProcess(IfEndprocess,robot,directionpt,ball,pSpeed);	
	return 1;
}


int CDecisionMakingx::ToPositionN(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed)
{
    if (samespeed >= 90)//70
	{
		samespeed=90;
	}
	int vemax;
	vemax = 110;
	double dist;
	double Dx,Dy;
	double Anglerb2target;
	
	//变换坐标系
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	
	//计算机器人到目标点的距离
	Dx = directionpt.x - robot->x;
	Dy = directionpt.y - robot->y;
	dist = sqrt(Dx*Dx+Dy*Dy);
	
	//计算robot到directionpt的角度
	Anglerb2target = atan2(Dy ,Dx);
	Anglerb2target = cn_AngleTrim2PI(Anglerb2target);
	
	//计算下个周期的目标角度
	double disiredAngle;
	disiredAngle = Anglerb2target;
	//disiredAngle = cn_AngleTrim2PI(disiredAngle);
	
	//计算角度偏差,即机器人角度与车目标点连线之间的夹角（0~2pi）
	double Angle_e;
	Angle_e = disiredAngle - robot->theta;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	
	//计算左右轮速度差并计算出左右轮速度
	if(distRobot2Pt(*robot,directionpt)<30)
		samespeed = 60*distRobot2Pt(*robot,directionpt)/30;
	//samespeed = samespeed*distRobot2Pt(*robot,directionpt)/30;
	
	double ka,limitation,a,kp4new;;
	a = Pi*0.4;
	limitation = 100;
	ka=samespeed;
	kp4new = 15.0;
	
	double speed_e;
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e)>0)
			samespeed = ka*(a-fabs(Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}
	else if(Angle_e <= Pi)//角度偏差在第二象限
	{
		speed_e = kp4new*(Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Pi-Angle_e)>0)
			samespeed = ka*(a-fabs(Pi-Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)//角度偏差在第三象限
	{
		speed_e = kp4new*(Angle_e - Pi);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e - Pi)>0)
			samespeed = ka*(a-fabs(Angle_e - Pi))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else//角度偏差在第四象限
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(2*Pi - Angle_e)>0)
			samespeed = ka*(a-fabs(2*Pi - Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	
	if(pSpeed->LeftValue>vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if(pSpeed->LeftValue<-vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if(pSpeed->RightValue<-vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if(pSpeed->RightValue>vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}
	
	//换回原坐标
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	return 1;
}

int CDecisionMakingx::ToPositionNPTC(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed)
{
	//--------------------------------------------------------
    if (samespeed >= 75)
	{
		samespeed=75;
	}
	//--------------------------------------------------------
	int vemax;
	vemax = 110;
	double dist;
	double Dx,Dy;
	double Anglerb2target;
	
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	
	//计算机器人到目标点的角度
	Dx = directionpt.x - robot->x;Dy = directionpt.y - robot->y;
	dist = sqrt(Dx*Dx+Dy*Dy);
	
	if(distRobot2Pt(*robot,directionpt)<30)
		samespeed = 60*distRobot2Pt(*robot,directionpt)/30;
	//   samespeed = 40+distRobot2Pt(*robot,directionpt)/2;
	
	double kp4new;
	
	
	kp4new = 10.0;//15.0
	
	//计算targetpt到directionpt的角度
	Anglerb2target = atan2(Dy ,Dx);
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
	
	double ka,limitation,a;
	a = Pi*0.3;//0.4
	limitation = 100;
	ka=samespeed;
	double speed_e;
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e)>0)
			samespeed = ka*(a-fabs(Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Pi-Angle_e)>0)
			samespeed = ka*(a-fabs(Pi-Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e - Pi)>0)
			samespeed = ka*(a-fabs(Angle_e - Pi))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(2*Pi - Angle_e)>0)
			samespeed = ka*(a-fabs(2*Pi - Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	
	if(pSpeed->LeftValue>vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if(pSpeed->LeftValue<-vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if(pSpeed->RightValue<-vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if(pSpeed->RightValue>vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}
	//换回原坐标
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	return 1;
}
//守门员用
int CDecisionMakingx::ToPositionPDGoal(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double startspeed,double endspeed,dbLRWheelVelocity* pLRWheelVelocity)
{
	int clock_sign,move_sign;
	double theta,theta_e1;//e1为当前角度误差
	static double theta_e2 = 0;//e2为上一周期角度误差
	double dx,dy,dx1,dy1,distance;
	double same_speed;
	
	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1 = Target.x - pROBOTPOSTURE->x;
	dy1 = Target.y - pROBOTPOSTURE->y;
	dx = dx1*cos(pROBOTPOSTURE->theta - Pi/2) + dy1*sin(pROBOTPOSTURE->theta - Pi/2);
	dy = -dx1*sin(pROBOTPOSTURE->theta - Pi/2) + dy1*cos(pROBOTPOSTURE->theta - Pi/2);
	distance = sqrt(dx*dx + dy*dy);
	theta = atan2(dy,dx);
	
	//速度调节
	if(distance > m_MoveParameter.max_distanceG)//m_MoveParameter.max_distanceG = 25.0
		same_speed = startspeed;
	else
		same_speed =  distance/m_MoveParameter.max_distanceG*startspeed;
	if(same_speed < endspeed) 
		same_speed = endspeed;
	
	if(fabs(fabs(theta) - Pi/2) > m_AngleParameter.MaxAngle)//m_AngleParameter.MaxAngle = 75.0*Pi/180.0;
	{
		TurnToPointPD(pROBOTPOSTURE,Target,NOCLOCK,pLRWheelVelocity);
		pLRWheelVelocity->LeftValue /= 3;
		pLRWheelVelocity->RightValue /= 3;
		return 0;
	}
	
	theta = cn_AngleTrim2PI(theta);
	if(theta <= Pi/2)//第一象限
	{
		move_sign = 1;
		clock_sign = 1;
		theta_e1 = Pi/2 - theta;
	}
	else if(theta <= Pi)//第二象限
	{
		move_sign = 1;
		clock_sign = -1;
		theta_e1 = theta - Pi/2;
	}
	else if(theta <= 3*Pi/2)//第三象限
	{
		move_sign = -1;
		clock_sign = 1;
		theta_e1 = 3*Pi/2 - theta;
	}
	else//第四象限
	{
		move_sign = -1;
		clock_sign = -1;
		theta_e1 = theta - 3*Pi/2;
	}
	
	//	if(theta_e1 > 20.0/180.0*Pi)
	same_speed = same_speed*(1-theta_e1/(Pi/2));
	double kp,kd;
	kp = m_MoveParameter.kp4pospdG;
	kd = m_MoveParameter.kd4pospdG;
	if(distance < 20 && fabs(theta_e1) < Pi/6)
	{
		kp *= 0.3;
		kd *= 0.3;
	}
	pLRWheelVelocity->LeftValue = same_speed*move_sign + clock_sign*(kp*theta_e1);
	pLRWheelVelocity->RightValue = same_speed*move_sign - clock_sign*(kp*theta_e1);
	
	//保存本周期角度误差，下一周期作微分用	
	theta_e2 = theta_e1;//不能直接用，应该改为数组，将每辆车对应的theta_e2分开
	return 0;
}
//基本动作函数结束
//////////////////////////////////////////////////////////////
//                 技术动作函数                             //
//////////////////////////////////////////////////////////////
/************************************************************************************
函数名	：BoundProcess(int which, ballInformation &ball)
创建日期：19/4/2001
作者	：
功能	：边界处理
参数	：	which		机器人号码
ball		球
**************************************************************************/
int CDecisionMakingx::BoundProcess(dbROBOTPOSTURE *pRobot, BallInformation Ball,int field,dbLRWheelVelocity *pSpeed)
//本函数用于处理边界球，成功返回1
//pRobot为小车的位置信息，pBall为球的位置信息，field为球所在的边界区号，pSpeed为返回的左右轮速
//     |--------------|-------------------------------------------|-------------|
//     |LUpCorner=5   |                  UpBound=1                |RUpCorner=3  |
// |---|--------------|--------------|---------------|------------|-------------|---|
// |   |LZone=10      |BackField=7   |MidField=8     |FrontField=9| RZone=11    |   |
// |   |              |              |               |            |             |   |
// |---|--------------|--------------|---------------|------------|-------------|---|
//     |LDownCorner=6 |                  DownBound=2              |RDownCorner=4|
//     |--------------|-------------------------------------------|-------------|
{
/*	dbPOINT point,point1,point2;
point.x=Ball.x;
point.y=Ball.y;
point2.x=pRobot->x;
point2.y=pRobot->y;
switch (field)
{
case LUpCorner:
{
dbPOINT temp;
temp.x = Ball.x;temp.y = Ball.y - 10;
pRobot->theta = cn_AngleTrim2PI(pRobot->theta);
if(cn_2PointsDist(point2,temp) < 4.0)				
{
if(pRobot->theta > Pi) 
pRobot->theta = 2*Pi - pRobot->theta;
if(fabs(pRobot->theta - Pi/2) < 20.0/180.0*Pi && cn_2PointsDist(point2,point) > 4.0)
Move2Pt(pRobot,point,pSpeed);
else if(fabs(pRobot->theta - Pi/2) > 20.0/180.0*Pi)
TurnToAnglePD(pRobot,Pi/2,NOCLOCK,pSpeed);
else if(cn_2PointsDist(point2,point) < 4.0)
Turn(m_AngleParameter.MaxAngleSpeed,CLOCKWISE,pSpeed);
}
else
ToPositionPD(pRobot,temp,5.0,pSpeed);
break;
}
case LDownCorner:
{	
dbPOINT temp;
temp.x = Ball.x;temp.y = Ball.y + 10;
pRobot->theta = cn_AngleTrim2PI(pRobot->theta);
if(cn_2PointsDist(point2,temp) < 4.0)				
{	
if(pRobot->theta > Pi) 
pRobot->theta = 2*Pi - pRobot->theta;
if(fabs(pRobot->theta - Pi/2) < 20.0/180.0*Pi && cn_2PointsDist(point2,point) > 4.0)
Move2Pt(pRobot,point,pSpeed);
else if(fabs(pRobot->theta - Pi/2) > 20.0/180.0*Pi)
TurnToAnglePD(pRobot,Pi/2,NOCLOCK,pSpeed);
else if(cn_2PointsDist(point2,point) < 4.0)
Turn(m_AngleParameter.MaxAngleSpeed,ANTICLOCK,pSpeed);
}
else
ToPositionPD(pRobot,temp,5.0,pSpeed);
break;
}
case UpBound:
{		
point1.y = Ball.y ;
point1.x = Ball.x - BoundMinDist+1;
if(pRobot->x < Ball.x - 15.0 && pRobot->y < Ball.y - 15.0)
ToPositionPD(pRobot,point1,20.0,pSpeed);
else
ToPositionPD(pRobot,Ball,5.0,pSpeed);
break;
}
case DownBound:
{
point1.y = Ball.y ;
point1.x = Ball.x - BoundMinDist+1;
if(pRobot->x < Ball.x - 15.0 && pRobot->y < Ball.y + 15.0)
ToPositionPD(pRobot,point1,10.0,pSpeed);
else
ToPositionPD(pRobot,Ball,5.0,pSpeed);
break;
}
case RUpCorner:
{
m_decisionparamter.MRtarget.x = 100;
m_decisionparamter.MRtarget.y = 110;
pRobot->theta = cn_AngleTrim2PI(pRobot->theta);
if(cn_2PointsDist(point2, m_decisionparamter.MRtarget) < 3.0)
if(pRobot->theta < Pi/2 || pRobot->theta > 3*Pi/2)
TurnToAnglePD(pRobot,0.0,NOCLOCK,pSpeed);
else
TurnToAnglePD(pRobot,Pi,NOCLOCK,pSpeed);
else
ToPositionPD(pRobot,m_decisionparamter.MRtarget,5.0,pSpeed);

  break;
		}
		case RDownCorner:
		{
		m_decisionparamter.MRtarget.x = 100;
		m_decisionparamter.MRtarget.y = 20;
		pRobot->theta = cn_AngleTrim2PI(pRobot->theta);
		if(cn_2PointsDist(point2, m_decisionparamter.MRtarget) < 3.0)
		if(pRobot->theta < Pi/2 || pRobot->theta > 3*Pi/2)
		TurnToAnglePD(pRobot,0.0,NOCLOCK,pSpeed);
		else
		TurnToAnglePD(pRobot,Pi,NOCLOCK,pSpeed);	
		else
		ToPositionPD(pRobot,m_decisionparamter.MRtarget,5.0,pSpeed);
		
		  break;
		  }
		  default:
		  return 0;
}*/
return 1;
}
/************************************************************************************
函数名	：GoalieAction(robotInformation &robot, ballInformation &ball, dbPOINT &proball)
创建日期：19/4/2001
作者	：
功能	：守门
参数	：	robot		机器人位姿
ball		球
**************************************************************************/
/************************************************************************** 
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::GoalieAction1(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed)
{	
	int		gtError = 4, glError = 4;			// gate corner and goal corner +-
	dbPOINT	target,joinPt;
	dbPOINT	homePt,tempPt;
	double	dx,dy,SM_offset;
	int		goToken=0;	// go first then turn;
	BOOL    IsGate = 0,IsFore = 0;
	double  speed,endspeed;//gVMAX;// 100.0;
	speed = 60;
	homePt.x = 6;
	homePt.y = CENTER_Y;//G_OFFSET=6, 	CENTER_Y=65
	target = homePt;
	SM_offset = 2.0;
	bool ifturnpd = 0;
	static int count=0;
	pRobotInford->theta = cn_AngleTrim2PI(pRobotInford->theta);
	if((oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x) && ballCharacter.velocity > 0)//判断小球是否向球门运动	// GG new add
	{
		//小球向球门运动
		IsFore = 1;//IsFore标识球向自己半场方向运动
		//target.y = GetCrossPtWithGLLine();
		target.y = GetCrossPtWithGLLine(0);//x = 0
		joinPt.y = GetCrossPtWithGLLine(8);
	}
	else//小球没向球门运动
		target.y = ball.y;
	
	if(target.y < (GATE_UP_LINE) && target.y > (GATE_DN_LINE) && IsFore==1 )//交点在门区 
	{
		//GATE_UP_LINE=85 ,GATE_DN_LINE=45
		IsGate = 1;//IsGate标识符表示球正向球门区域运动
	}
	if(ball.x < 15)//球在禁区里
	{			
		if(IsGate)
		{
			goToken = 3;
			target.y = joinPt.y;
			if(ball.x < pRobotInford->x+2)
			{
				if (ball.y < 30 )
				{
					target.y = 37;//40
					goToken = 1;
				}
				else if(ball.y > 100 )
				{
					target.y = 93;//90
					goToken = 1;
				}
				else//100 >= ball.y >= 30
				{
					if(ball.x > pRobotInford->x - 2)
					{
						goToken = 2;//向两侧推球
					}
					else
					{
						if(fabs(pRobotInford->y - ball.y) < 7 && distRobot2Pt(*pRobotInford,ball) < 15
							&&ballCharacter.velocity<0.4)
						{
							pSpeed->LeftValue = pSpeed->RightValue = 0;
							return 1;
						}
						else
						{
							target.x = ball.x+5;
							if(pRobotInford->y<ball.y)
								target.y = ball.y+8;
							else
								target.y = ball.y-8;
							goToken = 3;
						}
					}
				}
			}
			else//ball.x >= pRobotInford->x
			{
				target.y = ball.y;
				goToken = 1;
			}
		}
		else//IsGate==0
		{
			if(ball.y <= 40) //GOALL_DN_LINE=25
			{
				target.y = 37;//40
				goToken = 1;
				if(ball.y>30&&ball.y<pRobotInford->y&&ball.x < pRobotInford->x+3&&ball.x > pRobotInford->x - 4)
				{
					goToken = 2;
				}
			}
			else if(ball.y >= 90) //GOALL_UP_LINE=105
			{
				target.y = 93;//90
				goToken = 1;
				if(ball.y<100&&ball.y>pRobotInford->y&&ball.x < pRobotInford->x+3&&ball.x > pRobotInford->x - 4)
				{
					goToken = 2;
				}
			}
			else//30<ball.y<100
			{
				target.y = ball.y;
				if(ball.x < pRobotInford->x+3)
				{
					if(ball.x > pRobotInford->x - 2)
					{
						goToken = 2;//向两侧推球
					}
					else
					{
						if(fabs(pRobotInford->y - ball.y) < 7 && distRobot2Pt(*pRobotInford,ball) < 15
							&&ballCharacter.velocity<0.4)
						{
							pSpeed->LeftValue = pSpeed->RightValue = 0;
							return 1;
						}
						else
						{
							target.x = ball.x+5;
							if(pRobotInford->y<ball.y)
								target.y = ball.y+8;
							else
								target.y = ball.y-8;
							goToken = 3;
						}
					}
				}
				else
				{
					if((oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y))
						target.y = ball.y-2;
					else if((oldBallPt[0].y < oldBallPt[3].y && oldBallPt[3].y < oldBallPt[6].y))
						target.y=ball.y+2;
					else
						target.y=ball.y;
					goToken = 6;
					//25为速度转换参数
					endspeed = qiusubi*ballCharacter.velocity;
				}
			}
		}
	}
	else if(ball.x < 40)//离门<40厘米
	{
		if(IsGate)
		{
			target.y = joinPt.y;
			goToken = 1;
		}
		else
		{
			goToken = 4;//角平分线交点
		}
	}
	else if(ball.x < 110)//离门<110厘米
	{
		if(IsGate)
		{
			target.y = joinPt.y;
			goToken = 1;
		}
		else
		{
			goToken = 4;//角平分线交点
		}
	}
	else //离门>110厘米
	{
		goToken = 4;
	}
	
	if ((dmDEG.DEStartMode == PenaltyKick) && (dmDEG.DEStartState != Attack) && (timer>0) && (timer<50))
	{
		if (dmDEG.DEDQSMDirect == 0)
		{
			target.y = 54;
			goToken = 1;
		}
		else if (dmDEG.DEDQSMDirect == 2) 
		{
			target.y = 76;
			goToken = 1;
		}
	}
	
	switch(goToken)
	{
	case	0://一般处理
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		if(dx*dx + dy*dy < 2*2)//拨球
			TurnToAnglePD(pRobotInford,Pi/2,0,pSpeed);
		else
			ToPositionPDGoal(pRobotInford,target,speed,0.0,pSpeed);
		break;
	case	1://跑点
		if(defendmount==0)
		{
			target.y = target.y-3;
		}
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		if(dx*dx + dy*dy < 2*2)//拨球
			TurnToAnglePD(pRobotInford,Pi/2,0,pSpeed);
		else
		{
			if(dx*dx + dy*dy <6*6)
				ToPositionPDGoal(pRobotInford, target,speed,0.0,pSpeed);
			else
				ToPositionPDGoal(pRobotInford, target,speed,20,pSpeed);//0.0 is 20.0	
		}
		break;
	case	2://推球
		tempPt.x = 4;
		if(ball.y < pRobotInford->y)
			tempPt.y = 20;//可放小
		else
			tempPt.y = 110;
		ToPositionNew(pRobotInford,ball,tempPt,50.0,0,pSpeed);
		break;
	case	3://危险出球
		CS_ToPositionNew(pRobotInford,ball,target,0,pSpeed);
		break;
	case	4://跑角平分线
		{
			dbPOINT UpPt,DownPt,BallPt;
			double dZeroY1,dZeroY2;
			BallPt.x = ball.x;
			BallPt.y = ball.y;
			UpPt.x = DownPt.x = 0;
			UpPt.y = 85;
			DownPt.y = 45;
			LINEFORMULATION UpLine,DownLine,AngleBisector1,AngleBisector2;
			StdLineForm(BallPt,UpPt,&UpLine);
			StdLineForm(BallPt,DownPt,&DownLine);
			//AngleBisector1,AngleBisector2为两条角平分线
			AngleBisector1.a = UpLine.a/sqrt(UpLine.a*UpLine.a+UpLine.b*UpLine.b)
				+DownLine.a/sqrt(DownLine.a*DownLine.a+DownLine.b*DownLine.b);
			AngleBisector1.b = UpLine.b/sqrt(UpLine.a*UpLine.a+UpLine.b*UpLine.b)
				+DownLine.b/sqrt(DownLine.a*DownLine.a+DownLine.b*DownLine.b);
			AngleBisector1.c = UpLine.c/sqrt(UpLine.a*UpLine.a+UpLine.b*UpLine.b)
				+DownLine.c/sqrt(DownLine.a*DownLine.a+DownLine.b*DownLine.b);
			AngleBisector2.a = UpLine.a/sqrt(UpLine.a*UpLine.a+UpLine.b*UpLine.b)
				-DownLine.a/sqrt(DownLine.a*DownLine.a+DownLine.b*DownLine.b);
			AngleBisector2.b = UpLine.b/sqrt(UpLine.a*UpLine.a+UpLine.b*UpLine.b)
				-DownLine.b/sqrt(DownLine.a*DownLine.a+DownLine.b*DownLine.b);
			AngleBisector2.c = UpLine.c/sqrt(UpLine.a*UpLine.a+UpLine.b*UpLine.b)
				-DownLine.c/sqrt(DownLine.a*DownLine.a+DownLine.b*DownLine.b);
			//只取与门线相交的那一条
			dZeroY1 = -AngleBisector1.c/AngleBisector1.b;
			dZeroY2 = -AngleBisector2.c/AngleBisector2.b;
			if(dZeroY1<=UpPt.y && dZeroY1>=DownPt.y)
			{
				target.y = -(AngleBisector1.a*(target.x+3) + AngleBisector1.c)/AngleBisector1.b;
			}
			else if(dZeroY2<=UpPt.y && dZeroY2>=DownPt.y)
			{
				target.y = -(AngleBisector2.a*(target.x+3) + AngleBisector2.c)/AngleBisector2.b;
			}
			else
			{
				target.y = ball.y;
			}
			if(target.y>90)
				target.y = 90;
			if(target.y<40)
				target.y = 40;
			dx = pRobotInford->x - target.x;
			dy = pRobotInford->y - target.y;
			if(dx*dx + dy*dy < 2*2)//拨球
				TurnToAnglePD(pRobotInford,Pi/2,0,pSpeed);
			else
			{
				if(dx*dx + dy*dy <6*6)
					ToPositionPDGoal(pRobotInford, target,speed,0.0,pSpeed);
				else
					ToPositionPDGoal(pRobotInford, target,speed,20,pSpeed);
			}
		}
		break;
	case	5:
		tempPt.x = 4;
		if(ball.y < pRobotInford->y)
			tempPt.y = 20;//可放小
		else
			tempPt.y = 110;
		ToPositionNew(pRobotInford,target,tempPt,55.0,0,pSpeed);
		break;
	case 6://有末速度的处理
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		if(dx*dx + dy*dy < 3*3)//拨球
			TurnToAnglePD(pRobotInford,Pi/2,0,pSpeed);
		else
			ToPositionPDGoal(pRobotInford,target,speed,endspeed,pSpeed);		
	default:
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		if(dx*dx + dy*dy < 2*2)//拨球
			TurnToAnglePD(pRobotInford,Pi/2,0,pSpeed);
		else
			ToPositionPDGoal(pRobotInford,target,speed,0.0,pSpeed);
		break;
		}
		////////////////     撞墙处理     /////////////////////////////
		if(pRobotInford->y > GATE_UP_LINE || pRobotInford->y < GATE_DN_LINE)
		{//GATE_UP_LINE=85    GATE_DN_LINE=45
			double theta = cn_AngleTrim2PI(pRobotInford->theta);
			if(theta < Pi/6 || (theta > Pi && theta - Pi < Pi/6))
				TurnToAnglePD(pRobotInford,Pi/2,ANTICLOCK,pSpeed);
			else if((2*Pi - theta) < Pi/6 || (theta < Pi && Pi - theta < Pi/6))
				TurnToAnglePD(pRobotInford,Pi/2,CLOCKWISE,pSpeed);
		}
		////////////////////////////球近时加转/////////////////////////////////////////////////////////
		if(ballCharacter.velocity<0.3&&ball.x>10&&ball.x<15&&ball.y>40&&ball.y<90)
			g_GoalKeeper++;
		else
			g_GoalKeeper = 0;
		if(g_GoalKeeper>200)
			g_timeflag = 10;
		if(g_timeflag>0)
		{
			dbPOINT tempPt;
			tempPt.x = ball.x;
			if(ball.y>pRobotInford->y)
			{
				pSpeed->LeftValue = -10;
				pSpeed->RightValue = 10;
			}
			else
			{
				pSpeed->LeftValue = 10;
				pSpeed->RightValue = -10;
			}
			g_timeflag--;
		}
		////////////////////  正面球处理   ////////////////////////////////
		/*	if(distRobot2Pt(*pRobotInford,ball) <= 8)
		{
		count++;
		if(ball.x > pRobotInford->x && fabs(ball.y - pRobotInford->y) < 8 && ballCharacter.velocity < 2)//&& ballCharacter.velocity < 2)
		{
		if(pRobotInford->theta > Pi)
		if(ball.y > pRobotInford->y)
		TurnToAnglePD(pRobotInford,Pi/2,CLOCKWISE,pSpeed);
		else
		TurnToAnglePD(pRobotInford,Pi/2,ANTICLOCK,pSpeed);
		else
		if(ball.y > pRobotInford->y)
		TurnToAnglePD(pRobotInford,3*Pi/2,CLOCKWISE,pSpeed);
		else
		TurnToAnglePD(pRobotInford,3*Pi/2,ANTICLOCK,pSpeed);
		}
		}
		else 
		count=0;
		if(count>=6)
		{
		target.x=4;
		target.y=ball.y;	
		ToPositionPDGoal(pRobotInford, target,speed,40,pSpeed);
	}  /**
		
		return 1;
}
**************************************************************************/
/************************************************************************************
函数名	：AvoidPt2Pt(robotInformation &robot, dbPOINT &obsPt, dbPOINT &target)
创建日期：19/4/2001
作者	：
功能	：避障到定点
参数	：	robot		机器人位姿
obsPt		障碍点
targer		目标点
**************************************************************************/
/*********************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::AvoidPt2Pt(dbROBOTPOSTURE* pRobotInford, dbPOINT &obsPt, dbPOINT &target,dbLRWheelVelocity *pSpeed)
{
	double		dx,dy;
	double		theta_ro;
	double		theta_rt;
	double		moveTheta;
	int			IsClockWise;
	double		speed;
	double		dist;
	double		k; 
	
	dy = obsPt.y - pRobotInford->y;
	dx = obsPt.x - pRobotInford->x;
	dist = sqrt(dx*dx + dy*dy);
	if(dist < 5.0) dist = 5.0;
	
	//	if(dist > 50)
	speed = m_MoveParameter.V_max;
	//*	else if(dist > 30)
	//speed = m_MoveParameter.V_max-25;
	//else 
	//speed = m_MoveParameter.V_max/2;
	//
	theta_ro = atan2(dy,dx);	 
	theta_ro= cn_AngleTrim2PI(theta_ro);
	
	dy = target.y - pRobotInford->y;
	dx = target.x - pRobotInford->x;
	
	theta_rt = atan2(dy,dx);	 
	theta_rt= cn_AngleTrim2PI(theta_rt);
	
	double thetaBase = theta_rt + Pi;
	double theta_RO = theta_ro - thetaBase;
	theta_RO =  cn_AngleTrim2PI(theta_RO);
	
	if( Pi/2 < theta_RO && theta_RO < 3*Pi/2 )
	{
		if(theta_RO < Pi)
			IsClockWise = 1;
		else 
			IsClockWise = -1;
		if(dist > 50)
			k = 1;
		else if(dist > 30)
			k = 15;
		else if(150.0*Pi/180 < theta_RO && theta_RO < 210.0*Pi/180)
			k = 16;
		else 
			k = 4;
		
		moveTheta = theta_ro + k*IsClockWise/dist*(Pi/2);	
		
		theta_RO = moveTheta - thetaBase;
		theta_RO = cn_AngleTrim2PI(theta_RO);
		
		if(IsClockWise == 1)
		{
			if(theta_RO < Pi)
			{
				moveTheta = theta_rt;
				speed = m_MoveParameter.V_max;
			}
		}
		else
		{
			if(theta_RO > Pi)
			{
				moveTheta = theta_rt;
				speed = m_MoveParameter.V_max;
			}
		}
	}
	else
		moveTheta = theta_rt;
	
	MoveOnAngle(pRobotInford, moveTheta,speed,pSpeed);
	
	return 1;
}
**************************************/
/************************************************************************************
函数名	：Vect_MidShoot1(dbROBOTPOSTURE* pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed)
创建日期：19/4/2001
作者	：
功能	：射门
参数	：robot		机器人位姿
ball		球
**************************************************************************************/
int CDecisionMakingx::Vect_MidShoot1(dbROBOTPOSTURE pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed)//pRobotInford对应车号小车的场地物体浮点位姿信息  //ball球坐标位置信息  //pSpeed是对应车号的小车左右轮速
{
	dbPOINT	goal,ballPt;//
	static int k=0;
	static int hitwalltime=0;//(No use in this function)
	double delta,angletemp;
	delta = 10;
	ballPt = ball;
	
	//确定目标点
	goal.x = decisiondata[2][1];//  wallright的值 +3;
	goal.y =decisiondata[2][2];// walltop的值/2 +5;
	
	if(ball.x>185)
		k=1;
	else
		k=k+1;
	if(k>50||ball.x<=185)
		k=0;
	if(k==1)//当球在大禁区内时，根据分区内的敌方小车数量，选择合适的goal点
		choosebestpt(pRobotInford, ball, &goal);
	
	angletemp = Getpt2ptAngle(ballPt,goal);//球与目标点连线与x轴正方向夹角
	double deltax;
	deltax = 10;
	
	for(int t=1;t<=5;t++)
	{
		//当敌方车带着球快速向我方运动
		if(distRobot2Pt(OpponentRobot[t],ballPt)<9/*敌方车带球*/ && oldBallPt[0].x>oldBallPt[3].x &&
			oldBallPt[3].x>oldBallPt[6].x/*球向我方运动*/ && ballCharacter.velocity>1.5)
		{
			ToCatchBall(&pRobotInford,ballPt,1,pSpeed);
			break;
		}
		else
			CS_ToPositionNewfyp(&pRobotInford,ballPt,goal,2,pSpeed);	
	}
	
	//如果条件特殊，则执行旋转踢球
	if(EndProcessFlag==0 && pRobotInford.x>185 && distRobot2Pt(pRobotInford,ballPt)<decisiondata[0][0] && pRobotInford.x<ball.x)
	{
		if(ball.y<90 && ball.y>72)
		{
			if(ball.y>pRobotInford.y)
			{
				pSpeed->LeftValue = 70;
				pSpeed->RightValue = -70;
			}
			else
			{
				pSpeed->LeftValue = -70;
				pSpeed->RightValue = 70;
			}
		}
		else if(ball.y>90 && ball.y<108)
		{
			if(ball.y<pRobotInford.y)
			{
				pSpeed->LeftValue = -70;
				pSpeed->RightValue = 70;
			}
			else
			{
				pSpeed->LeftValue = 70;
				pSpeed->RightValue = -70;
			}
		}
		else
		{
			if(ball.y<90)
			{
				pSpeed->LeftValue = -70;
				pSpeed->RightValue = 70;
			}
			else if(ball.y>90)
			{
				pSpeed->LeftValue = 70;
				pSpeed->RightValue = -70;
			}
		}
	}	
	//////////////////////////////////////////////////////////////////////////////////////
	return 1;
}
////////////////////////////////////////////////
//函数名：防撞墙射门函数//
/////
// int CDecisionMakingx::Vect_MidShootts(dbROBOTPOSTURE* pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed)
// {
// 	double dx,dy,angle;
// 	dx = pRobotInford->x-ball.x;
// 	dy = pRobotInford->y-ball.y;
// 	angle=atan2(dy,dx);
// 	Vect_MidShoot1(Robot[robotNo],ball,rbV);
// 	if ((Robot[robotNo].x<wallleft+5)||(Robot[robotNo].x>wallright-5)||(Robot[robotNo].y>walltop-5)||(Robot[robotNo].y<wallbottom+5))
// 	{
//  		zhuangqiangshijian++;
//  		if (zhuangqiangshijian>40)
// 		{
// 			TurnToAnglePD(&Robot[robotNo],angle,0,rbV);
// 		}
// 		if (zhuangqiangshijian>50)
// 		{
// 			Vect_MidShoot1(Robot[robotNo],ball,rbV);
// 		}					
//   		if (zhuangqiangshijian>60)
// 		{
// 			zhuangqiangshijian=0;
// 		}									 	
// 	}
// }



/************************************************************************************
函数名	：Vect_MidShoot(robotInformation &robot, ballInformation &ball)
创建日期：19/4/2004
作者	：
功能	：射门
参数	：	robot		机器人位姿
ball		球
**************************************************************************/
/*************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::Vect_MidShoot(dbROBOTPOSTURE* pRobotInford, BallInformation &ball,dbLRWheelVelocity *pSpeed)
{
	double		dx,dy;
	double		theta;
	dbPOINT		goal, midPoint, target;
	dbPOINT		top_goalcorner,down_goalcorner;	
	double		thetaR2Ball,thetaR2goal1,thetaR2goal2;
	
	goal.x =	RGATE_X+1;
	goal.y =	RGATE_Y;
	////////////////////////////////////////////////////
	top_goalcorner.x  =	wallright;
	top_goalcorner.y  =	GATE_UP_LINE;
	down_goalcorner.x =	wallright;
	down_goalcorner.y =	GATE_DN_LINE;
	///////////////////////////////////////////////////
	
	// modify in hrb
	if(pRobotInford->x < ball.x - 5 && pRobotInford->x < wallright - 3)	// -3 add 5.1
	{	
		dx = ball.x - pRobotInford->x;
		dy = ball.y - pRobotInford->y;
		thetaR2Ball = atan2(dy,dx);
		thetaR2Ball = cn_AngleTrim2PI(thetaR2Ball);
		thetaR2Ball -= Pi;					
		if(thetaR2Ball < 0)  thetaR2Ball += 2*Pi;
		// rotate change: 180 degree as the compared line; from -<- to ->-
		// compare the angle(Rb to Ball) with theta(Rb to GateupLine and GateDownLine)
		dx = top_goalcorner.x - pRobotInford->x;
		dy = top_goalcorner.y - pRobotInford->y;
		thetaR2goal1 = atan2(dy,dx);
		thetaR2goal1 = cn_AngleTrim2PI(thetaR2goal1);
		thetaR2goal1 -= Pi;
		if(thetaR2goal1 < 0) thetaR2goal1 += 2*Pi;
		// with the point of gate down line.
		dx = down_goalcorner.x - pRobotInford->x;
		dy = down_goalcorner.y - pRobotInford->y;	
		thetaR2goal2 = atan2(dy,dx);
		thetaR2goal2 = cn_AngleTrim2PI(thetaR2goal2);
		thetaR2goal2 -= Pi;
		if(thetaR2goal2 < 0) thetaR2goal2 += 2*Pi;
		
		//////////////-----------------------------/
		if( thetaR2Ball > thetaR2goal2 && thetaR2Ball < thetaR2goal1)
		{
			target.x = ball.x;target.y = ball.y;
			////////// the follow is add on 5.1
			theta =  pRobotInford->theta;
			theta =  cn_AngleTrim2PI(theta);
			theta -= thetaR2Ball;
			if(theta > Pi/2)  theta -= Pi;
			if(theta < -Pi/2) theta += Pi;
			if(fabs(theta) > 50.0*Pi/180.0) //20)
			{
				TurnToPointPD(pRobotInford,target,NOCLOCK,pSpeed);		// mmm 					
				return 1;
			}
			else if(fabs(theta) < 20.0*Pi/180.0)//15)			
			{
				Move2Pt(pRobotInford,target,m_MoveParameter.V_MAX,pSpeed);		// mmmm 80
				return 1;	
			}				
		}	
	}
	
	// -----have need to modi DEB  k, dist deta_y ------//
	double deta_y = 0;
	if(ball.x < wallright - 20)
	{
		if(pRobotInford->y > CENTER_Y)
		{
			if(pRobotInford->y > ball.y + 2)
				deta_y = 10;
		}		
		else
			if( pRobotInford->y < ball.y - 2)
				deta_y = -10;
			if(pRobotInford->y < CENTER_Y)
				deta_y = 20;
	}
	if(pRobotInford->x > wallright - 15)
	{
		if((pRobotInford->y > CENTER_Y - 15)&&(pRobotInford->y < CENTER_Y + 15))
		{
			deta_y = ball.y - RGATE_Y;
		}
	}
	
	BallInformation mball;
	mball.x=ball.x - 4*(wallright - ball.x)/sqrt((wallright - ball.x)*(wallright - ball.x) + (ball.y - CENTER_Y)*(ball.y - CENTER_Y) + 0.0001);
	mball.y=ball.y - 4*(ball.y - CENTER_Y)/sqrt((wallright - ball.x)*(wallright - ball.x) + (ball.y - CENTER_Y)*(ball.y - CENTER_Y) + 0.0001);
	midPoint = GetMidPoint(pRobotInford,mball,deta_y);
	if(midPoint.x == -1)
	{	
		dbPOINT target,obsPt,goal;
		obsPt.x = ball.x; obsPt.y = ball.y;
		goal.x = wallright;goal.y = CENTER_Y;
		Formulation bg_line;
		StdLineForm(ball, goal, &bg_line);//aX+bY+c=0		
		target.x = ball.x - 20;
		if(bg_line.b != 0)
			target.y = -(bg_line.a*target.x + bg_line.c)/bg_line.b;
		else
			target.y = ball.y;
		if(target.y > walltop - BOUND1)	target.y = walltop - BOUND1;
		else if(target.y < wallbottom + BOUND1) target.y = wallbottom +BOUND1;
		//		if(ball.y < CENTER_Y)
		if(pRobotInford->y < ball.y)
			target.y = ball.y - 10;
		else
			target.y = ball.y + 10;
		AvoidPt2Pt(pRobotInford, obsPt, target,pSpeed);
		//		ToPositionPD(pRobotInford,target,10.0,pSpeed);
	}
	
	else
		//			ToPositionPD(pRobotInford,midPoint,m_MoveParameter.V_max,10.0,pSpeed);
		Move2Pt(pRobotInford,midPoint,pSpeed);
	return 1;
}
*************************************************/
///////////////////////////////////////////////////////
//函数   Attack()
//函数名 进攻
///////////////////////////////////////////////////////
/*******************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::AttackAction(dbROBOTPOSTURE *pRobotInford,BallInformation ball ,dbLRWheelVelocity *pSpeed)
{
	double		dx,dy;
	double		theta;
	dbPOINT		target,top_goalcorner,down_goalcorner;	
	double		thetaR2Ball,thetaR2goal1,thetaR2goal2;
	
	////////////////////////////////////////////////////
	top_goalcorner.x  =	wallright;
	top_goalcorner.y  =	GATE_UP_LINE;
	down_goalcorner.x =	wallright;
	down_goalcorner.y =	GATE_DN_LINE;
	///////////////////////////////////////////////////
	
	// modify in hrb	
	dx = ball.x - pRobotInford->x;
	dy = ball.y - pRobotInford->y;
	thetaR2Ball = atan2(dy,dx);
	thetaR2Ball = cn_AngleTrim2PI(thetaR2Ball);
	thetaR2Ball -= Pi;					
	if(thetaR2Ball < 0)  thetaR2Ball += 2*Pi;
	// rotate change: 180 degree as the compared line; from -<- to ->-
	// compare the angle(Rb to Ball) with theta(Rb to GateupLine and GateDownLine)
	dx = top_goalcorner.x - pRobotInford->x;
	dy = top_goalcorner.y - pRobotInford->y;
	thetaR2goal1 = atan2(dy,dx);
	thetaR2goal1 = cn_AngleTrim2PI(thetaR2goal1);
	thetaR2goal1 -= Pi;
	if(thetaR2goal1 < 0) thetaR2goal1 += 2*Pi;
	// with the point of gate down line.
	dx = down_goalcorner.x - pRobotInford->x;
	dy = down_goalcorner.y - pRobotInford->y;	
	thetaR2goal2 = atan2(dy,dx);
	thetaR2goal2 = cn_AngleTrim2PI(thetaR2goal2);
	thetaR2goal2 -= Pi;
	if(thetaR2goal2 < 0) thetaR2goal2 += 2*Pi;
	target.x = ball.x;target.y = ball.y;
	
	if( thetaR2Ball > thetaR2goal2 && thetaR2Ball < thetaR2goal1)
	{
		////////// the follow is add on 5.1
		theta =  pRobotInford->theta;
		theta =  cn_AngleTrim2PI(theta);
		theta -= thetaR2Ball;
		if(theta > Pi/2)  theta -= Pi;
		if(theta < -Pi/2) theta += Pi;
		if(fabs(theta) > 40.0*Pi/180.0) //20)
		{
			TurnToPointPD(pRobotInford,target,NOCLOCK,pSpeed);						
			return 1;
		}
		else if(fabs(theta) < 40.0*Pi/180.0)		
		{
			Move2Pt(pRobotInford,target,m_MoveParameter.V_MAX,pSpeed);	
			return 1;	
		}				
		
	}
	else
		Move2Pt(pRobotInford,target,pSpeed);
	return 1;
}
********************************************/
///////////////////////////////////////////////////////
//函数   ClearBall()
//函数名 扫球
///////////////////////////////////////////////////////
int CDecisionMakingx::ClearBall(dbROBOTPOSTURE *pRobot,
								ballInformation ball ,
								dbLRWheelVelocity *pSpeed)
{
	dbPOINT goal;
	goal.x = wallright;
	goal.y = walltop/2;
	
	CS_ToPositionNew(pRobot,ball,goal,2,pSpeed);
	
	if(pRobot->x>ball.x)
	{
		dbPOINT pt;
		double det;
		det = 30;
		pt.x =ball.x +100;
		
		pt.y = 2*ball.y-pRobot->y;
		if(pt.y>ball.y)
			pt.y = ball.y + 5;
		else
			pt.y = ball.y - 5;
		if(ball.y<det)
			pt.y = ball.y - 5;
		else if(ball.y>walltop-det)
			pt.y = ball.y + 5;
		
		CS_ToPositionNew(pRobot,ball,pt,0,pSpeed);	
	}
	return 1;
}

///////////////////////////////////////////////////////
//函数   DribleBall()
//函数名 带球至对方球门
///////////////////////////////////////////////////////
int CDecisionMakingx::DribleBall(dbROBOTPOSTURE *pRobot,ballInformation ball ,dbLRWheelVelocity *pSpeed)
{
	return 1;
}
///////////////////////////////////////////////////////
//函数   Defence()
//函数名 防守
///////////////////////////////////////////////////////
/*****************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::Defence(dbROBOTPOSTURE *pRobot,ballInformation ball ,dbLRWheelVelocity *pSpeed)
{
	double		theta_rb;		
	double		dx,dy;
	double		dist;
	int			IsClockWise = 0;
	dbPOINT		target;
	double		moveTheta,theta_e;
	double		k = 1.0; 
	///////////////////////////////////////////
	dx = ball.x - pRobot->x;
	dy = ball.y - pRobot->y;
	dist = sqrt(dx*dx + dy*dy);
	
	target.x = ball.x;
	target.y = ball.y;
	
	theta_rb = atan2(dy,dx);	 
	theta_rb = cn_AngleTrim2PI(theta_rb);
	pRobot->theta = cn_AngleTrim2PI(pRobot->theta);
	///////////////////////////////////////////
	if(ball.x > pRobot->x + 5)
	{
		if((theta_rb < 65.0/180*Pi && theta_rb >= 0 ) || (theta_rb < 2*Pi && theta_rb > 300.0/180*Pi)) // 55-- 305 
		{
			theta_e = theta_rb - pRobot->theta;
			theta_e = cn_AngleTrim2PI(theta_e);
			if(theta_e > Pi) theta_e -= Pi;
			if(theta_e > Pi/2)	theta_e = Pi - theta_e;
			
			if(theta_e < Pi/6)						// Deb %%% modify 30
			{
				Move2Pt(pRobot,target,m_MoveParameter.V_max,pSpeed);
				return  0;
			}
		}
		
		double tempC = 0.5*dist/cos(theta_rb);
		if( tempC < 0 ) tempC =0;	// should +		
		target.x = ball.x - tempC;
		if(target.y < wallbottom + BOUND1) 
			target.y= wallbottom + BOUND1;
		else if(target.y > walltop - BOUND1)
			target.y= walltop - BOUND1;
		else if(target.y < GOAL_UP_LINE + 2 && target.y > GOAL_DN_LINE - 2)
		{
			if(target.x < goal_x_widthM + 4) 
				target.x = goal_x_widthM + 4;//2
			if(pRobot->x < goal_x_widthM + 5) 
			{  
				theta_e = pRobot->theta;			
				if(theta_e > Pi) theta_e -= Pi;
				theta_e -= Pi/2;
				if(fabs(theta_e) > Pi/6)
				{ 
					TurnToAnglePD(pRobot,Pi/2,NOCLOCK,pSpeed);
					return 0;
				}
				else			
					target.x = ball.x;	// ????	
			}
		}
		else 
		{	
			if(target.x < wallleft + BOUND1) 
				target.x = wallleft + BOUND1;
		}		
		ToPositionPD(pRobot,target,m_MoveParameter.V_max,10.0,pSpeed);	// Vbase pt
		return 0;
	}
	else
	{
		if(pRobot->x < goal_x_widthM + 4) 
			if( pRobot->y < GOAL_UP_LINE + 2 && pRobot->y > GOAL_DN_LINE - 2)
			{
				theta_e = pRobot->theta;
				if(theta_e > Pi) theta_e -= Pi;
				theta_e -= Pi/2;
				if(fabs(theta_e) > Pi/6)			
					TurnToAnglePD(pRobot,Pi/2,NOCLOCK,pSpeed);
				else
				{
					target.x = goal_x_widthM;//+2
					if(ball.y > GOAL_UP_LINE + 2)
						target.y = GOAL_UP_LINE + 8;
					else if(ball.y < GOAL_DN_LINE - 2)
						target.y = GOAL_DN_LINE - 8;
					else
						target.y = ball.y;
					//					ToPositionPD(pRobot,target,m_MoveParameter.V_max,10.0,pSpeed);	// Vbase pt
					Move2Pt(pRobot,target,pSpeed);
				}
				return 0;
			}
			else if( ball.x < goal_x_widthM)
			{
				target.y = 0;
				if(ball.y > GOAL_UP_LINE + 6)
					target.y = GOAL_UP_LINE + 8;
				else if(ball.y < GOAL_DN_LINE - 6)
					target.y = GOAL_DN_LINE - 8;
				//else						//	????
				//	target.y= ball.y;			
				if(target.y != 0)
				{
					ToPositionPD(pRobot,target,m_MoveParameter.V_max,10.0,pSpeed);	// Vbase pt
					return 0;
				}
			} 
			
			if(dist > 40) k = 0;
			else k = 15;//12
			// according to the position of ball compared with robot;
			if(ball.y > UP_LINE)
				IsClockWise = 1;		
			else if(ball.y < DN_LINE)		
				IsClockWise = -1;	
			else
			{
				if(pRobot->y < ball.y ) 
					IsClockWise = 1;
				else
					IsClockWise = -1;
			}
			moveTheta = theta_rb + k*IsClockWise/dist*(Pi/2);
			if(dist > 50)
				MoveOnAngle(pRobot,moveTheta,m_MoveParameter.V_max,pSpeed);
			else
				MoveOnAngle(pRobot,moveTheta,m_MoveParameter.V_max/2,pSpeed);
	}
	return 0;
}
***************************************/
int CDecisionMakingx::EndProcess_Forhit_mid(int i, dbROBOTPOSTURE *pRobot, dbPOINT shoot_target, dbPOINT ballPt, dbLRWheelVelocity *pSpeed)
{
	static int time = 0;
	   static int endtimes=15;
	   double	r,dist,distE,anglerb2ball,anglerb2target,angle1,angle2,angle3,angleball2target,maxe,maxd,maxspeed;
	   dbPOINT rbPt,EGoal;
	   maxspeed = 160;//120
	   EGoal.x = wallright + 3.0;
	   EGoal.y = walltop/2;
	   
	   maxd = 11;//12
	   maxe = 3.8;	//2.8;3.2
	   r = 3.4;
	   dist = distRobot2Pt(*pRobot,ballPt);//求出球和小车的距离
	   rbPt.x = pRobot->x;
	   rbPt.y = pRobot->y;
	   anglerb2ball = Getpt2ptAngle(rbPt,ballPt);//小车指向球的方向
	   anglerb2target = Getpt2ptAngle(rbPt,shoot_target);//小车指向目标的方向
	   angleball2target = Getpt2ptAngle(ballPt,shoot_target);//球到目标方向
	   
	   angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);
	   
	   if(angle1>Pi&&angle1<=2*Pi)
		   angle1 =angle1 - 2*Pi;
	   
	   angle2 = cn_AngleTrim2PI(pRobot->theta);
	   angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	   ///////////////////////////////////////////
	   
	   EndProcessFlag = 0;
	   double kp=16;
	   
	   distE = fabs(dist*sin(angle3));
	   //球和车距离很近，车在对方门区附近，车在球后，车和球的连线与右边界的交点在对方球门附近
	   /*	if(dist<=maxd&&pRobot->x>CENTER_X+wallright/4&&pRobot->x<ballPt.x&&fabs(angle1)<Pi*0.45)
	   TurnTo(pRobot,ball,EGoal,124,pSpeed);*/
	   //球和车距离很近，球在车的轨迹范围内,射门角度不是很大
	   if(i==1 &&((dist<=maxd && distE<=maxe)||(endtimes<10)))//&&i>0
	   {
		   
		   double anglelimit,anglet1,anglet2,anglet3,kk;
		   //kk=0.75+time*0.01;
           // kk=0.92; 
		   kk=1;
		   //if(kk>1)
		   //	kk=1;
           // if(time>10)
		   //	anglelimit = (280-pRobot->x )/280*Pi*.15 + Pi*.18+(time-10)*0.015*Pi;
		   //	else
		   anglelimit = (200-pRobot->x )/200*Pi*.1 + Pi*.18+time*0.006*Pi;
		   if(anglelimit>Pi*.5)
			   anglelimit = Pi*.5;
		   dbPOINT pt1,pt2;
		   pt1.x = pt2.x = wallright;
		   
		   if(OpponentGoalKeeper.y!=0)
		   {
			   if(OpponentGoalKeeper.y>90)
			   {
				   pt1.y = CENTER_Y;
				   pt2.y = CENTER_Y-20.0;
			   }
			   else
			   {
				   pt1.y = CENTER_Y+20.0;
				   pt2.y = CENTER_Y;
			   }
		   }
		   else
		   {
			   pt1.y = CENTER_Y+20.0;
			   pt2.y = CENTER_Y-20.0;
		   }
		   
		   //正面向球，
		   if(angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)
		   {
			   if(time<25)
				   time++;
			   double anglek;
			   anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
			   //xue
			   anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1));
			   if(anglet1>Pi)
				   anglet1 -=2*Pi;
			   anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2));
			   if(anglet2>Pi)
				   anglet2 -=2*Pi;
			   if(fabs(anglet1)>fabs(anglet2))
				   anglet3 = fabs(anglet2);
			   else
				   anglet3 = fabs(anglet1);
			   if(anglek>Pi)
				   anglek -=2*Pi;
			   
			   if(anglet3<anglelimit||anglet1*anglet2<0)
			   {
				   if(anglek>0)
				   {
					   if(anglek<Pi/2)
                           pSpeed->LeftValue =4.0*time+60.0;
					   
					   else
						   pSpeed->LeftValue = 100;
					   
					   pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
				   }
				   else 
				   {
					   if(anglek<Pi/2)
						   pSpeed->RightValue =4.0*time+60.0;
					   else
						   pSpeed->RightValue = 100;
					   pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
				   }
				   EndProcessFlag = 1;	
			   }
		   }
		   //后面向球
		   else if(angle3>0.8*Pi&&angle3<1.2*Pi)//&&i>0
		   {
			   if(time<25)
				   time++;
			   double anglek;
			   anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target+Pi);
			   //xue
			   anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1)+Pi);
			   if(anglet1>Pi)
				   anglet1 -=2*Pi;
			   anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2)+Pi);
			   if(anglet2>Pi)
				   anglet2 -=2*Pi;
			   if(fabs(anglet1)>fabs(anglet2))
				   anglet3 = fabs(anglet2);
              	else
					anglet3 = fabs(anglet1);	
               	if(anglek>Pi)
					anglek -=2*Pi;
				if(anglet3<anglelimit||(anglet1*anglet2<0))
				{
					if(anglek>0)
					{
						if(anglek<Pi/2)
                            pSpeed->RightValue =4.0*time+60.0;
						else
							pSpeed->RightValue = 100;//+time*0.6;
						
						pSpeed->RightValue = -pSpeed->RightValue;
                        pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);
					}
					else
					{
						if(anglek<Pi/2)
							pSpeed->LeftValue =4.0*time+60.0;
						else
							pSpeed->LeftValue = 100;
						pSpeed->LeftValue = -pSpeed->LeftValue;
                        pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
						
					} 
					EndProcessFlag = 1;	
				}
		   }
		   
		   if(i>0 && dist<=maxd && distE<=maxe) endtimes=0;
		   if(endtimes<10) endtimes++;
		   step=5;
		   
		}
		else
		{		
			if(endtimes==10&&(ball.x>115||ball.x<105))
				time=0;
			
		}	
		
        if(i==2&&(( dist<=maxd && distE<=maxe)||(endtimes<10)))//&&i>0
		{
			
			double anglelimit,kk;
			kk=1;
			anglelimit = (200-pRobot->x )/200*Pi*.1 + Pi*.18+time*0.006*Pi;
			if(anglelimit>Pi*.5)
				anglelimit = Pi*.5;
			
			//正面向球，
			if(angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)
			{
				if(time<30)
					time++;
				double anglek;
				anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
				//xue
				if(anglek>Pi)
					anglek -=2*Pi;
				
				if(anglek<anglelimit)
				{
					if(anglek>0)
					{
						if(anglek<Pi/2)
							pSpeed->LeftValue =3.0*time+20.0;
						
						else
							pSpeed->LeftValue = 100;
						
						pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
					}
					else 
					{
						if(anglek<Pi/2)
							pSpeed->RightValue =3.0*time+20.0;
						else
							pSpeed->RightValue = 100;
						pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
					}
					EndProcessFlag = 1;	
				}
			}
			//后面向球
			else if(angle3>0.8*Pi&&angle3<1.2*Pi)//&&i>0
			{
				if(time<30)
					time++;
				double anglek;
				anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target+Pi);
				if(anglek>Pi)
					anglek -=2*Pi;
				if(anglek<anglelimit)
				{
					if(anglek>0)
					{
						if(anglek<Pi/2)
                            pSpeed->RightValue =3.0*time+20.0;
						else
							pSpeed->RightValue = 100;//+time*0.6;
						
						pSpeed->RightValue = -pSpeed->RightValue;
                        pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);
					}
					else
					{
						if(anglek<Pi/2)
							pSpeed->LeftValue =3.0*time+20.0;
						else
							pSpeed->LeftValue = 100;
						pSpeed->LeftValue = -pSpeed->LeftValue;
                        pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
						
					} 
					EndProcessFlag = 1;	
				}
			}
			
			if(i>0 && dist<=maxd && distE<=maxe) endtimes=0;
			if(endtimes<10) endtimes++;
			step=5;
			
		}
		else
		{		
			if(endtimes==10&&(ball.x>115||ball.x<105))
				time=0;
			
		}	
		
		
		//角度特别好的处理
		//正面向球(ball.x<100||ball.x>140)&&
		
		if((angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)&&fabs(angle1)<Pi*0.45&&
			distE<=maxe&& dist<=maxd &&(angle2>=0&&angle2<=Pi*0.45||angle2>=Pi*1.55&&angle2<=2*Pi))
		{
			double temp;
			temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
			if(OpponentGoalKeeper.y!=0)
			{
				if((OpponentGoalKeeper.y>140 && temp>=110.0+4 && temp<=OpponentGoalKeeper.y-8)||
					(OpponentGoalKeeper.y<=140 && temp>=OpponentGoalKeeper.y+8&&temp<=170.0-4))
				{
					if(ball.x>280)
						pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
					else
					{
                        pSpeed->LeftValue = pSpeed->RightValue = (120 - (154-ball.x)*0.5);
					}
				}
			}
			else
			{
				if(temp>=113&&temp<=176)
				{
					pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				}
			}
			EndProcessFlag = 1;
		}
		//后面向球(ball.x<100||ball.x>140)&&
		else if((angle3>Pi - Pi*0.2&&angle3<Pi+Pi*0.2)&&fabs(angle1)<Pi*0.45&&
			distE<=maxe&& dist<=maxd &&(angle2>=0&&angle2<=Pi*0.45||angle2>=Pi*1.55&&angle2<=2*Pi))
		{
			
		/* pSpeed->LeftValue = 0;
		pSpeed->RightValue =0;
			return 1;*/
			double temp;
			temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
			if(OpponentGoalKeeper.y!=0)
			{
				if((OpponentGoalKeeper.y>140 && temp>=110.0+4&&temp<=OpponentGoalKeeper.y-8)||
					(OpponentGoalKeeper.y<=140 && temp>=OpponentGoalKeeper.y+8&&temp<=170.0-4))
				{
					if(ball.x>280)
						pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
					else
					{
						pSpeed->LeftValue = pSpeed->RightValue = -(120 - (280-ball.x)*0.5);
						//	if(fabs(pSpeed->LeftValue)<=100)
						//	pSpeed->LeftValue = pSpeed->RightValue = -80;
					}
					//	if(time<2)
					//		pSpeed->LeftValue = pSpeed->RightValue = -(time/2*(fabs(pSpeed->LeftValue)-50)+50);
				}	
			}
			else
			{
				if(temp>=113 && temp<=167)
				{
					pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				}
			}
			EndProcessFlag = 1;
		}
		zsg_time=time;	
		return 1;
}


//末端处理(不能应用到球在车后的情况)
int CDecisionMakingx::EndProcess(int i,
								 dbROBOTPOSTURE		*pRobot,
								 dbPOINT			shoot_target,
								 dbPOINT			ballPt,
								 dbLRWheelVelocity *pSpeed)
{
	static int time = 0;
	double	r,dist,distE,anglerb2ball,anglerb2target,angle1,angle2,angle3,angleball2target,maxe,maxd,maxspeed;
	dbPOINT rbPt,EGoal;
	maxspeed = 150;//130
	EGoal.x = wallright + 3.0;
	EGoal.y = walltop/2;
	
	if(ball.x>195)
		EGoal.x=226;
	
	if(OpponentGoalKeeper.y!=0)
	{
		if(ball.x>110)
		{
			if(OpponentGoalKeeper.y>90)
				EGoal.y = 80;
			else
				EGoal.y = 100;
		}
	}
	
	
	maxd = 15;
	maxe = 3.2;//2.8;
	r = 3.7;
	dist = distRobot2Pt(*pRobot,ballPt);//求出球和小车的距离
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	anglerb2ball = Getpt2ptAngle(rbPt,ballPt);//小车指向球的方向
	anglerb2target = Getpt2ptAngle(rbPt,EGoal);//小车指向目标的方向
	angleball2target = Getpt2ptAngle(ballPt,shoot_target);//球到目标方向
	
	angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);
	
	if(angle1>Pi&&angle1<=2*Pi)
		angle1 =angle1 - 2*Pi;
	
	angle2 = cn_AngleTrim2PI(pRobot->theta);
	angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	///////////////////////////////////////////
	EndProcessFlag = 0;
	
	distE = fabs(dist*sin(angle3));
	//球和车距离很近，车在对方门区附近，车在球后，车和球的连线与右边界的交点在对方球门附近
	/*	if(dist<=maxd&&pRobot->x>CENTER_X+wallright/4&&pRobot->x<ballPt.x&&fabs(angle1)<Pi*0.45)
	TurnTo(pRobot,ball,EGoal,124,pSpeed);*/

	//球和车距离很近，球在车的轨迹范围内,射门角度不是很大
	if(i>0&&dist<=maxd&&distE<=maxe)//&&i>0
	{
		if(time<20)
			time++;
		//xue
		double anglelimit,anglet1,anglet2,anglet3,kk;
		kk = .85;//0.8
		anglelimit = (150-pRobot->x -5)/(150.0 - 5)*Pi*.2 + Pi*.2;//参数什么意思，为什么这样算
		if(anglelimit>Pi*.4)
			anglelimit = Pi*.4;
		dbPOINT pt1,pt2;
		pt1.x = pt2.x = wallright;
		
		if(OpponentGoalKeeper.y!=0)//参什么意思
		{
			if(OpponentGoalKeeper.y>90)
			{
				pt1.y = CENTER_Y;//参shenmoyisi
				pt2.y = CENTER_Y;
			}
			else
			{
				pt1.y = CENTER_Y;
				pt2.y = CENTER_Y;
			}
		}
		else
		{
			pt1.y = CENTER_Y;
			pt2.y = CENTER_Y;
		}
		
		
		//正面向球，
		if(angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)
		{
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
			if(anglek>Pi)
				anglek -=2*Pi;
			
			//xue
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1));
			if(anglet1>Pi)
				anglet1 -=2*Pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2));
			if(anglet2>Pi)
				anglet2 -=2*Pi;
			if(fabs(anglet1)>fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);
			//
			if(anglet3<anglelimit||anglet1*anglet2<0)//xue
			{
				if(anglek>0)
				{
					if(anglek<Pi/2)
						pSpeed->LeftValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;
					else
						pSpeed->LeftValue = 80;
					pSpeed->RightValue = pSpeed->LeftValue*fabs(cos(anglek))*kk;
				}
				else 
				{
					if(anglek<Pi/2)
						pSpeed->RightValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;//+time*0.6;
					else
						pSpeed->RightValue = 80;//+time*0.6;
					//pSpeed->RightValue = maxspeed;
					pSpeed->LeftValue = pSpeed->RightValue*fabs(cos(anglek))*kk;
				}
				if(time<=2)
				{
					pSpeed->LeftValue = time/2*(fabs(pSpeed->LeftValue)-20)+20;
					pSpeed->RightValue = time/2*(fabs(pSpeed->RightValue)-20)+20;
				}
			}
		}
		//后面向球
		else if(angle3>Pi - Pi*0.2&&angle3<Pi+Pi*0.2)//&&i>0
		{
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta+Pi - anglerb2target);
			if(anglek>Pi)
				anglek -=2*Pi;
			//xue
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1)+Pi);
			if(anglet1>Pi)
				anglet1 -=2*Pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2)+Pi);
			if(anglet2>Pi)
				anglet2 -=2*Pi;
			if(fabs(anglet1)>fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);
			
			//
			if(anglet3<anglelimit||(anglet1*anglet2<0))
			{
				if(anglek>0)
				{
					//	pSpeed->RightValue = -maxspeed;
					if(anglek<Pi/2)
						pSpeed->RightValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;//+time*0.6;
					else
						pSpeed->RightValue = 80;//+time*0.6;
					pSpeed->RightValue = -pSpeed->RightValue;
					
					pSpeed->LeftValue = pSpeed->RightValue*fabs(cos(anglek))*kk;
				}
				else
				{
					if(anglek<Pi/2)
						pSpeed->LeftValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;//+time*0.6;
					else
						pSpeed->LeftValue = 80;//+time*0.6;
					pSpeed->LeftValue = -pSpeed->LeftValue;
					
					//	pSpeed->LeftValue = -maxspeed;
					pSpeed->RightValue = pSpeed->LeftValue*fabs(cos(anglek))*kk;
				}
				if(time<=2)
				{
					pSpeed->LeftValue = -(time/2*(fabs(pSpeed->LeftValue)-20)+20);
					pSpeed->RightValue = -(time/2*(fabs(pSpeed->RightValue)-20)+20);
				}
			}
		}
		EndProcessFlag = 1;
	    }
		else
			time = 0;
		//角度特别好的处理
		//正面向球(ball.x<100||ball.x>140)&&
		if((angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)&&fabs(angle1)<Pi*0.45&&distE<=maxe&&(angle2>=0&&angle2<=Pi*0.45||angle2>=Pi*1.55&&angle2<=2*Pi))
		{
			double temp;
			temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
			if(OpponentGoalKeeper.y!=0)
			{
				if((OpponentGoalKeeper.y>90 && temp>=70.0+1&&temp<=OpponentGoalKeeper.y-8)||
					(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110.0-1))
				{
					if(ball.x>150)
						pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
					else
					{
						pSpeed->LeftValue = pSpeed->RightValue = 120 - (150-ball.x)/50*40;
						if(fabs(pSpeed->LeftValue)<=100)
							pSpeed->LeftValue = pSpeed->RightValue = 80;
					}
					//		if(time<2)
					//			pSpeed->LeftValue = pSpeed->RightValue = time/2*(pSpeed->LeftValue-50)+50;
				}
			}
			else
			{
				if(temp>=71&&temp<=109)
				{
					pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				}
			}
			EndProcessFlag = 1;
		}
		//后面向球(ball.x<100||ball.x>140)&&
		else if((angle3>Pi - Pi*0.2&&angle3<Pi+Pi*0.2)&&fabs(angle1)<Pi*0.45&&distE<=maxe&&angle2>=Pi*0.55&&angle2<=Pi*1.45)
		{
			double temp;
			temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
			if(OpponentGoalKeeper.y!=0)
			{
				if((OpponentGoalKeeper.y>90 && temp>=70.0+1&&temp<=OpponentGoalKeeper.y-8)||
					(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110.0-1))
				{
					if(ball.x>150)
						pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
					else
					{
						pSpeed->LeftValue = pSpeed->RightValue = -(120 - (150-ball.x)/50*40);
						if(fabs(pSpeed->LeftValue)<=100)
							pSpeed->LeftValue = pSpeed->RightValue = -80;
					}
					//	if(time<2)
					//		pSpeed->LeftValue = pSpeed->RightValue = -(time/2*(fabs(pSpeed->LeftValue)-50)+50);
				}	
			}
			else
			{
				if(temp>=71&&temp<=109)
				{
					pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				}
			}
			EndProcessFlag = 1;
		}
		
		return 1;
		
}



//末端处理(不能应用到球在车后的情况)
//可调目标点
/***********************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::EndProcessN(int i,
								  dbROBOTPOSTURE		*pRobot,
								  dbPOINT			shoot_target,
								  dbPOINT			ballPt,
								  dbLRWheelVelocity *pSpeed)
{
	static int time = 0;
	double	r,dist,distE,anglerb2ball,anglerb2target,angle1,angle2,angle3,angleball2target,maxe,maxd,maxspeed;
	dbPOINT rbPt,EGoal;
	maxspeed = 120;//130
	EGoal=shoot_target;
	
	
	if(OpponentGoalKeeper.y!=0)
	{	
		if(ball.x>110)
		{
			if(OpponentGoalKeeper.y>walltop/2)
				EGoal.y = (OpponentGoalKeeper.y+70)/2.13;
			else
				EGoal.y = (OpponentGoalKeeper.y+110)/1.90;
		}
	}
	
	//限位
	if(EGoal.y>112)
		EGoal.y=110;
	if(EGoal.y<68)
		EGoal.y=70;
	
	maxd = 15;
	maxe = 3.2;//2.8;
	r = 3.7;
	dist = distRobot2Pt(*pRobot,ballPt);		//求出球和小车的距离
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	anglerb2ball = Getpt2ptAngle(rbPt,ballPt);	//小车指向球的方向
	anglerb2target = Getpt2ptAngle(rbPt,EGoal);	//小车指向目标的方向
	angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);
	
	angleball2target = Getpt2ptAngle(ballPt,EGoal);//球到目标方向
	
	
	if(angle1>Pi&&angle1<=2*Pi)
		angle1 =angle1 - 2*Pi;
	
	angle2 = cn_AngleTrim2PI(pRobot->theta);
	angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	
	
	///////////////////////////////////////////
	EndProcessFlag = 0;
	
	distE = fabs(dist*sin(angle3));
	//球和车距离很近，车在对方门区附近，车在球后，车和球的连线与右边界的交点在对方球门附近
	//球和车距离很近，球在车的轨迹范围内,射门角度不是很大
	if(i>0 && dist<=maxd && distE<=maxe)
	{
		if(time<20)
			time++;
		//xue
		double anglelimit,anglet3,kk;
		kk = 0.8;//新车0.85   旧车0.8
		anglelimit = (150-pRobot->x -5)/(150 - 5)*Pi*0.2 + Pi*0.2;
		
		if(anglelimit>Pi*.4)
			anglelimit = Pi*0.4;
		
		//正面向球，
		if(angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)
		{
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
			if(anglek>Pi)
				anglek -=2*Pi;
			
			anglet3 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,EGoal));
			if(anglet3>Pi)
				anglet3 -=2*Pi;
			anglet3=fabs(anglet3);
			
			//
			if(anglet3<anglelimit)
			{
				if(anglek>0)
				{
					if(anglek<Pi/2)
						pSpeed->LeftValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;
					else
						pSpeed->LeftValue = 80;
					pSpeed->RightValue = pSpeed->LeftValue*fabs(cos(anglek))*kk;
				}
				else 
				{
					if(anglek<Pi/2)
						pSpeed->RightValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;//+time*0.6;
					else
						pSpeed->RightValue = 80;//+time*0.6;
					pSpeed->LeftValue = pSpeed->RightValue*fabs(cos(anglek))*kk;
				}
				
				if(time<=2)
				{
					pSpeed->LeftValue = time/2*(fabs(pSpeed->LeftValue)-20)+20;
					pSpeed->RightValue = time/2*(fabs(pSpeed->RightValue)-20)+20;
				}
			}
		}
		//后面向球
		else if(angle3>Pi - Pi*0.2&&angle3<Pi+Pi*0.2)//&&i>0
		{
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta+Pi - anglerb2target);
			if(anglek>Pi)
				anglek -=2*Pi;
			
			
			anglet3 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,EGoal)+Pi);
			if(anglet3>Pi)
				anglet3 -=2*Pi;
			
			anglet3=fabs(anglet3);
			
			//
			if(anglet3<anglelimit)
			{
				if(anglek>0)
				{
					if(anglek<Pi/2)
						pSpeed->RightValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;//+time*0.6;
					else
						pSpeed->RightValue = 80;//+time*0.6;
					pSpeed->RightValue = -pSpeed->RightValue;
					
					pSpeed->LeftValue = pSpeed->RightValue*fabs(cos(anglek))*kk;
				}
				else
				{
					if(anglek<Pi/2)
						pSpeed->LeftValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+80;//+time*0.6;
					else
						pSpeed->LeftValue = 80;//+time*0.6;
					pSpeed->LeftValue = -pSpeed->LeftValue;
					
					pSpeed->RightValue = pSpeed->LeftValue*fabs(cos(anglek))*kk;
				}
				if(time<=2)
				{
					pSpeed->LeftValue = -(time/2*(fabs(pSpeed->LeftValue)-20)+20);
					pSpeed->RightValue = -(time/2*(fabs(pSpeed->RightValue)-20)+20);
				}
				EndProcessFlag = 1;
			}
		}
		//			EndProcessFlag = 1;
	}
	else
		time = 0;
	
	
	//角度特别好的处理
	//正面向球(ball.x<100||ball.x>140)&&
	if((angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)&&fabs(angle1)<Pi*0.45&&distE<=maxe&&(angle2>=0&&angle2<=Pi*0.45||angle2>=Pi*1.55&&angle2<=2*Pi))
	{
		double temp;
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		
		if(OpponentGoalKeeper.y!=0)
		{
			if((OpponentGoalKeeper.y>90 && temp>=70+1&&temp<=OpponentGoalKeeper.y-8)||
				(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110-1))
			{
				if(ball.x>150)
					pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				else
				{
					pSpeed->LeftValue = pSpeed->RightValue = 120 - (150-ball.x)/50*40;
					
					if(fabs(pSpeed->LeftValue)<=100)
						pSpeed->LeftValue = pSpeed->RightValue = 80;
				}
				EndProcessFlag = 1;
			}
		}
		else
		{
			if(temp>=71&&temp<=109)
			{
				pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				EndProcessFlag = 1;
			}
		}
		//			EndProcessFlag = 1;
	}
	//后面向球(ball.x<100||ball.x>140)&&
	else if((angle3>Pi - Pi*0.2&&angle3<Pi+Pi*0.2)&&fabs(angle1)<Pi*0.45&&distE<=maxe&&angle2>=Pi*0.55&&angle2<=Pi*1.45)
	{
		double temp;
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		if(OpponentGoalKeeper.y!=0)
		{
			if((OpponentGoalKeeper.y>90 && temp>=70+1&&temp<=OpponentGoalKeeper.y-8)||
				(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110-1))
			{
				if(ball.x>150)
					pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				else
				{
					pSpeed->LeftValue = pSpeed->RightValue = -(120 - (150-ball.x)/50*40);
					if(fabs(pSpeed->LeftValue)<=100)
						pSpeed->LeftValue = pSpeed->RightValue = -80;
				}
				EndProcessFlag = 1;
			}	
		}
		
		else
		{
			if(temp>=71&&temp<=109)
			{
				pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				EndProcessFlag = 1;
			}
		}
		//			EndProcessFlag = 1;
	}
	
	return 1;
	
}
*****************************/

// 末端处理----避障射门
/***********************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::FG_EndProcess(int					i,
									dbROBOTPOSTURE		*pRobot,
									dbPOINT				shoot_target,
									dbPOINT				ballPt,
									dbLRWheelVelocity	*pSpeed)
{
	double	anglerb2ball,anglerb2target,angleball2target;
	dbPOINT rbPt;
	
	//小车能达到的最大速度
	double maxspeed = 90;		
	
	// 球门坐标
	dbPOINT EGoal = shoot_target;
	
	// 车的坐标
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	
	///////////////////调节量///////////////////////
	double maxd = 18;	//13	车与球的最大距离
	double maxe = 3;	//		车与球的最大偏距
	double r = 3.7;
	/////////////////////////////////
	
	// 小车指向球的方向
	anglerb2ball = Getpt2ptAngle(rbPt,ballPt);
	
	// 小车指向目标的方向
	anglerb2target = Getpt2ptAngle(rbPt,EGoal);
	
	// 球到目标方向
	angleball2target = Getpt2ptAngle(ballPt,EGoal);
	
	/////////判据
	double angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);	//位置偏差角
	double angle2 = cn_AngleTrim2PI(pRobot->theta);					//车的方向角
	double angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);			//车到球的角度偏差角
	double dist = distRobot2Pt(*pRobot,ballPt);	// 求出球和小车的距离
	double distE = fabs(dist*sin(angle3));		// 球与车的轨迹距离	即车沿原方向角直走时的，与目标点的最小偏距
	
	// 限制到-Pi到Pi
	if(angle1>Pi && angle1<=2*Pi)
		angle1 = angle1 - 2*Pi;
	
	
	// 球和车距离很近，球在车的轨迹范围内,有末端请求
	//可作适量速度方向的调整
	if(dist <= maxd && distE <= maxe && i>0)
	{
		double speed1=70;	//最大限速
		double kk = 0.8;	//左右轮速偏差量调节 0.8
		
		if(cn_2PointsDist(rbPt,EGoal)<15)
			kk=1;
		
		//xue
		double anglet3;		// 车到目标点的角度偏差
		
		// 从后场到前场0.4pi到0.2pi线性变化  允许是大射门偏差角
		double anglelimit = (EGoal.x - pRobot-> x-5)/(EGoal.x-5)*Pi*0.2 + Pi*0.2;
		
		// 限制不高于0.4pi
		if(anglelimit > Pi*0.4)
			anglelimit = Pi*0.4;
		
		// 正向面球
		// 车到球的角度偏差间于0~0.2pi or 1.8pi~2pi
		if( angle3 < Pi*0.2 && angle3>=0	||	
			angle3 > Pi*1.8 && angle3<2*Pi)
		{
			// 车到目标点的角度偏差
			double anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
			//限制到-Pi~Pi
			if(anglek>Pi)
				anglek -=2*Pi;
			
			anglet3=anglek;
			
			// 最小射门角偏差在允许范围内
			if(anglet3 < anglelimit) //xue
			{
				if(anglek>0)
				{
					if(anglek<Pi/2)
						pSpeed->LeftValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+speed1;//80;//(maxspeed-80)*(Pi/2-fabs(anglek))/Pi*2+80;
					else
						pSpeed->LeftValue = speed1;
					
					pSpeed->RightValue = pSpeed->LeftValue*fabs(cos(anglek))*kk;	
				}
				else 
				{	
					
					if(anglek<Pi/2)
						pSpeed->RightValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+speed1;
					else
						pSpeed->RightValue = speed1;
					
					pSpeed->LeftValue = pSpeed->RightValue*fabs(cos(anglek))*kk; 
					
				}
			}
		}
		//反向面球
		//车到球的角度偏差间于0.8pi~1.2pi 且有末端请求
		else if(angle3>Pi - Pi*0.2 && angle3<Pi+Pi*0.2 && i>0 ) 
		{
			//车到目标点的角度偏差
			double anglek = cn_AngleTrim2PI(pRobot->theta+Pi - anglerb2target);
			if(anglek>Pi)
				anglek -=2*Pi;
			
			anglet3=anglek;
			
			//最小射门角度在允许角之内
			if(anglet3<anglelimit)
			{
				
				if(anglek>0)
				{
					if(anglek<Pi/2)
						pSpeed->RightValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+speed1;//80;//(maxspeed-80)*(Pi/2-fabs(anglek))/Pi*2+80;
					else
						pSpeed->RightValue = speed1;
					
					pSpeed->RightValue = -pSpeed->RightValue;
					
					pSpeed->LeftValue = pSpeed->RightValue*fabs(cos(anglek))*kk;
				}
				else
				{
					if(anglek<Pi/2)
						pSpeed->LeftValue = 60*(Pi/2-fabs(anglek))/(Pi*2)+speed1;//80;//(maxspeed-80)*(Pi/2-fabs(anglek))/Pi*2+80;
					else
						pSpeed->LeftValue = speed1;
					
					pSpeed->LeftValue = -pSpeed->LeftValue;
					
					pSpeed->RightValue = pSpeed->LeftValue*fabs(cos(anglek))*kk;
					
				}
			}
		}
	}	
	EndProcessFlag = 1;		
	return 1;
}
*******************************/
//技术动作函数结束
//////////////////////////////////////////////////////////////
//                     运算函数                             //
/////////////////////////////////////////////////////////////
//以坐标变换后的目标点为参数求经过原点（车的中心点）和目标点并与y轴相切的圆的半径，半径为正
double  CDecisionMakingx::SolveRadius(dbPOINT Target)
{
	double radius;
	dbPOINT temp;
	Formulation formu;
	temp.x=0;temp.y=0;//原点
	if(fabs(Target.x) <= 0.0000001)//目标点在坐标变换后的y轴上，为无穷大
	{
		radius=-1;
		return radius;
	}
	else if(fabs(Target.y) <= 0.0000001)//目标点在坐标变换后的x轴上
	{
		radius = fabs(Target.x)/2;
		return radius;
	}
	else 
	{
		//求在新坐标系下车和目标点的线段的中垂线方程
		MiddleVerticalLine(temp, Target, &formu);
		//求中垂线在新x轴的截距并得到半径
		radius=fabs(formu.c/formu.a);						
	}
	return(radius);
}
/************************************************************************************
函数名	：GetCrossPtWithGLLine()
创建日期：19/4/2001
作者	：
功能	：预测球的运动曲线与我方球门的交点
**************************************************************************/
double CDecisionMakingx::GetCrossPtWithGLLine()
{
	double detaX,target_y;
	/*	if(ball.x < 30 /*&& (ball.y < DN_LINE || ball.y > UP_LINE)*//*)
																	{
																	target_y = ball.y;
																	return target_y;
}*/
	if(fabs(ballCharacter.Formu.a/ballCharacter.Formu.b) > tan(75.0/180.0*Pi))
	{
		detaX = 7;
		//		target_y = ball.y;
		//		return target_y;
	}
    else if(fabs(ballCharacter.Formu.a/ballCharacter.Formu.b) > tan(50.0/180.0*Pi))
		detaX = 6;
	else if(fabs(ballCharacter.Formu.a/ballCharacter.Formu.b) > tan(35.0/180.0*Pi))
		detaX = 4;
	else if(fabs(ballCharacter.Formu.a/ballCharacter.Formu.b) > tan(20.0/180.0*Pi))
		detaX = 3;
	else
		detaX = 2;
	target_y = -(ballCharacter.Formu.a * (G_OFFSET + detaX) + ballCharacter.Formu.c)/ballCharacter.Formu.b;
	return target_y; 	
}

//球的预测线与直线X=G_OFFSET+X的交点的Y坐标
double CDecisionMakingx::GetCrossPtWithGLLine(double x)
{
	double target_y = -(ballCharacter.Formu.a * (G_OFFSET + x) + ballCharacter.Formu.c)/ballCharacter.Formu.b;
	return target_y; 		
}

/************************************************************************************
函数名	：GetMidPoint(robotInformation &robot, ballInformation &ball, int deta_y)
创建日期：19/4/2001
作者	：
功能	：得到中分点
参数	：robot 机器人位姿, ball 球位姿 	
*************************************************************************************/
/**************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

dbPOINT CDecisionMakingx::GetMidPoint(dbROBOTPOSTURE* pRobotInford,BallInformation ball, double deta_y)
{
	double		dx,dy;
	double	    dist;
	double		theta_br;	
	double		theta_gb;
	double		theta_e;
	double  	theta1,theta2;
	dbPOINT     target;
	///////////////////////////////////////////
	dy = pRobotInford->y - ball.y;
	dx = pRobotInford->x - ball.x;
	//求球与机器人的距离
	dist = sqrt(dx*dx + dy*dy);
	target.x = ball.x; target.y = ball.y;
	//求球到机器人连线的方向角               
	theta_br = atan2(dy,dx);	 
	theta_br = cn_AngleTrim2PI(theta_br);
	
	dy = ball.y - RGATE_Y - deta_y;
	dx = ball.x - RGATE_X;
	//求球到对方大门中点的角度
	theta_gb = atan2(dy,dx);	 
	theta_gb = cn_AngleTrim2PI(theta_gb);
	
	theta1 = theta_gb - 80.0*Pi/180;//90;
	theta2 = theta_gb + 80.0*Pi/180;//90;
	
	if(theta_br > theta1 && theta_br < theta2)
	{
		theta_e = theta_br - theta_gb;
		double tempC = fabs(0.5*dist/cos(theta_e));
		
		target.x = ball.x + tempC * cos(theta_gb);
		target.y = ball.y + tempC * sin(theta_gb);
		
		if(target.x < wallleft + BOUND1) 
			target.x = wallleft + BOUND1;
		if(target.y < wallbottom + BOUND1) 
			target.y = wallbottom + BOUND1;
		else if(target.y > walltop - BOUND1)
			target.y = walltop - BOUND1;
		
		dy = ball.y - target.y;
		dx = ball.x - target.x;
		
		if( dx*dx + dy*dy < 4*4)	// may need to modigy ###
		{
			target.x = RGATE_X;			
			target.y = RGATE_Y;
		}	
	}
	else
		target.x =-1;
	
	return target;
}
**************************************************/
/************************************************************************************
函数名	：GetMidPoint(robotInformation &robot, ballInformation &ball, int deta_y)
创建日期：19/4/2001
作者	：
功能	：得到中分点
参数	：	robot		机器人位姿
ball		球位姿 	
**************************************************************************/
/*****************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

dbPOINT CDecisionMakingx::GetMidPoint(dbROBOTPOSTURE* pRobotInford,BallInformation ball,dbPOINT shoot_target, double deta_y)
{
	double		dx,dy;
	double	    dist;
	double		theta_br;	
	double		theta_gb;
	double		theta_e;
	double  	theta1,theta2;
	dbPOINT     target;
	///////////////////////////////////////////
	dy = pRobotInford->y - ball.y;
	dx = pRobotInford->x - ball.x;
	//求球与机器人的距离
	dist = sqrt(dx*dx + dy*dy);
	target.x = ball.x; target.y = ball.y;
	//求球到机器人连线的方向角               
	theta_br = atan2(dy,dx);	 
	theta_br = cn_AngleTrim2PI(theta_br);
	
	dy = ball.y - shoot_target.y - deta_y;
	dx = ball.x - shoot_target.x;
	//求球到对方大门中点的角度
	theta_gb = atan2(dy,dx);	 
	theta_gb = cn_AngleTrim2PI(theta_gb);
	
	theta1 = theta_gb - 80*Pi/180;//90;
	theta2 = theta_gb + 80*Pi/180;//90;
	
	if(theta_br > theta1 && theta_br < theta2)
	{
		theta_e = theta_br - theta_gb;
		double tempC = fabs(0.5*dist/cos(theta_e));
		
		target.x = ball.x + tempC * cos(theta_gb);
		target.y = ball.y + tempC * sin(theta_gb);
		
		if(target.x < wallleft + BOUND1) 
			target.x = wallleft + BOUND1;
		if(target.y < wallbottom + BOUND1) 
			target.y = wallbottom + BOUND1;
		else if(target.y > walltop - BOUND1)
			target.y = walltop - BOUND1;
		
		dy = ball.y - target.y;
		dx = ball.x - target.x;
		
		if( dx*dx + dy*dy < 4*4)	// may need to modigy ###
		{
			target.x = ball.x;			
			target.y = ball.y;
		}	
	}
	else
		target.x =-1;
	return target;
}
*****************************************************/

int CDecisionMakingx::forcastball(dbPOINT *pPoint,FORCASTBALL *pBall)
{
	double	aver_x,  aver_y;
	double  aver_xy, aver_xx;
    dbPOINT point1,point2;
	Formulation formu1,formu2;
	aver_x=0; aver_y=0;aver_xy=0;aver_xx=0;
	
	for(int i=0; i<m_decisionparamter.numPara; i++)
	{
		aver_x	+= oldBallPt[i].x;
		aver_y	+= oldBallPt[i].y;
		aver_xy += oldBallPt[i].x*oldBallPt[i].y;
		aver_xx	+= oldBallPt[i].x*oldBallPt[i].x;
	}
    
	aver_x = aver_x/m_decisionparamter.numPara;    aver_y = aver_y/m_decisionparamter.numPara;
	aver_xy = aver_xy/m_decisionparamter.numPara;	aver_xx = aver_xx/m_decisionparamter.numPara;
	
	double temp;
	temp = aver_xx - aver_x * aver_x;
	
	pBall->velocity = (cn_2PointsDist(oldBallPt[4],oldBallPt[6])+cn_2PointsDist(oldBallPt[3],oldBallPt[5])
		+cn_2PointsDist(oldBallPt[2],oldBallPt[4])+cn_2PointsDist(oldBallPt[1],oldBallPt[3]))/8;
	
	if(temp == 0) 
	{
		pBall->Formu.a = 0.0;
		pBall->Formu.b = 0.0;
		pBall->Formu.c = 0.0;
		return 1;
	}
	pBall->Formu.a = (aver_xy - aver_x * aver_y)/temp;
	pBall->Formu.c = aver_y - pBall->Formu.a * aver_x;
	pBall->Formu.b = -1;
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(*(pPoint+m_decisionparamter.numPara-1), &(pBall->Formu),&formu1,&point1);
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(*(pPoint), &(pBall->Formu),&formu2,&point2);
    pBall->angle = cn_LineAngle(point2, point1);
	
	double dx = oldBallPt[6].x - oldBallPt[0].x;
	double dy = oldBallPt[6].y - oldBallPt[0].y;
	pBall->proBall.x = oldBallPt[6].x + dx;
	pBall->proBall.y = oldBallPt[6].y + dy;
    return 1;
}
/************************************************************************************
函数名	：ForcastBall(ballInformation &ball, int step, int nFlag)
创建日期：19/4/2001
作者	：
功能	：预测球的位姿
参数	：	step		步长
ball		球位姿
nFlag
**************************************************************************/
/****************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

BallInformation CDecisionMakingx::ForcastBall(BallInformation ball, int step)
{													//=1		
	BallInformation		forball;	
	if(fabs(m_decisionparamter.oldBallPt[m_decisionparamter.numPara - 1].y - m_decisionparamter.oldBallPt[0].y) > 4)	// 3 modi
	{
		double dx;
		dx = m_decisionparamter.oldBallPt[m_decisionparamter.numPara-1].x - m_decisionparamter.oldBallPt[m_decisionparamter.numPara - 1 - step].x;
		forball.x = m_decisionparamter.oldBallPt[m_decisionparamter.numPara - 1].x + dx;
		if(m_decisionparamter.pBall.Formu.b/m_decisionparamter.pBall.Formu.a != 0
			|| m_decisionparamter.pBall.Formu.c/m_decisionparamter.pBall.Formu.a != 0)
			forball.y = m_decisionparamter.pBall.Formu.b/m_decisionparamter.pBall.Formu.a*forball.x + m_decisionparamter.pBall.Formu.c/m_decisionparamter.pBall.Formu.a;
		else
		{
			//  Vertical line
			double dy;
			dy = m_decisionparamter.oldBallPt[m_decisionparamter.numPara - 1].y - m_decisionparamter.oldBallPt[m_decisionparamter.numPara - 1 - step].y;
			forball.y = m_decisionparamter.oldBallPt[m_decisionparamter.numPara - 1].y + dy;
		}
	}
	else
	{
		forball = m_decisionparamter.ball;
	}
	return forball;
}
****************************************************/
//运算函数结束


//////////////////////////////////////////////////
//            组合动作类函数                    //
//////////////////////////////////////////////////
//归位函数
void CDecisionMakingx::RobotReturn2Pt()
{
	preProcess();//信息预处理
	RobotInford  Robot_pt[6]{0};
	switch(dmDEG.DEStartMode)
	{
	case NormalStart:	//正常开球
		{
			
			if(dmDEG.DEStartState == Attack)//我方开球
			{
				
				Robot_pt[1].x = CENTER_X;	//+8;
				Robot_pt[1].y = CENTER_Y+4.0;	//+5;
				Robot_pt[1].theta = 5.4;//6*Pi/7;	//6/4*Pi;
				
				Robot_pt[2].x = CENTER_X-14.0;
				Robot_pt[2].y = CENTER_Y-5.0;//3;
				Robot_pt[2].theta = 0;
				
				Robot_pt[3].x = decisiondata[32][0];//21
				Robot_pt[3].y = CENTER_Y+10.0;//15;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = decisiondata[33][0];//21
				Robot_pt[4].y = CENTER_Y-10.0;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x =  decisiondata[12][0];
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}	
			else			//对方开球
			{
				Robot_pt[1].x = 80;
				Robot_pt[1].y = CENTER_Y;
				Robot_pt[1].theta = 0;
				
				Robot_pt[2].x = 50;
				Robot_pt[2].y = CENTER_Y ;
				Robot_pt[2].theta = 0;
				
				Robot_pt[3].x = decisiondata[32][0];//20
				Robot_pt[3].y = CENTER_Y + 10.0;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = decisiondata[33][0];//20
				Robot_pt[4].y = CENTER_Y - 10.0;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x =  decisiondata[12][0];
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
		}
		break;
	case PenaltyKick://点球
		{
			if(dmDEG.DEStartState == Defense)//对方点球
			{
				Robot_pt[1].x = 114;
				Robot_pt[1].y = 50;
				Robot_pt[1].theta = Pi;
				
				Robot_pt[2].x = 114;
				Robot_pt[2].y = 80;
				Robot_pt[2].theta = Pi;
				
				Robot_pt[3].x = 114;
				Robot_pt[3].y = 100;
				Robot_pt[3].theta = Pi;
				
				Robot_pt[4].x = 114;
				Robot_pt[4].y = 130;
				Robot_pt[4].theta = Pi;
				
				Robot_pt[5].x = 5;
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
			else//我方点球
			{
				Robot_pt[1].x = 175;
				Robot_pt[1].y = 90;
				Robot_pt[1].theta = 0;
				
				Robot_pt[2].x = 100;
				Robot_pt[2].y = 65;
				Robot_pt[2].theta = 0;
				
				Robot_pt[3].x = 100;
				Robot_pt[3].y = 115;
				Robot_pt[3].theta = 0;
				
				Robot_pt[4].x = 20;
				Robot_pt[4].y = 85;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x = 5;
				Robot_pt[5].y = CENTER_Y + 5.0;
				Robot_pt[5].theta = Pi/2;
			}
		}
		break;
	case 2://门球
		{
			if(dmDEG.DEStartState == Defense)//对方发球
			{
				Robot_pt[1].x = 100;
				Robot_pt[1].y = 140;
				Robot_pt[1].theta = 0;
				
				Robot_pt[2].x = 100;
				Robot_pt[2].y = 40;
				Robot_pt[2].theta = 0;
				
				Robot_pt[3].x = decisiondata[32][0];//20
				Robot_pt[3].y = 98;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = decisiondata[33][0];//20
				Robot_pt[4].y = 82;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x =  decisiondata[12][0];//5
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
			else//我方发球
			{
				Robot_pt[1].x = 10;
				Robot_pt[1].y = 110;
				Robot_pt[1].theta =Pi/12;
				
				Robot_pt[2].x = 10;
				Robot_pt[2].y = 150;
				Robot_pt[2].theta = 0;
				
				Robot_pt[3].x = 20;
				Robot_pt[3].y = 70;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = 60;
				Robot_pt[4].y = 75;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x =  decisiondata[12][0];//5
				Robot_pt[5].y = 60;
				Robot_pt[5].theta = Pi/2;
			}
		}
		break;
	case 3://任意球
		{
			//对方开任意球
			if(dmDEG.DEStartState == Defense)
			{
				Robot_pt[1].x = ball.x-22;
				Robot_pt[1].y = ball.y;
				Robot_pt[1].theta = 0;
				
				Robot_pt[2].x = ball.x-22;
				if(ball.y>90)
					Robot_pt[2].y = ball.y-12;
				else 
					Robot_pt[2].y= ball.y+12;
				Robot_pt[2].theta = 0;
				
				Robot_pt[3].x = 20;
				Robot_pt[3].y = 100;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = 20;
				Robot_pt[4].y = 80;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x = 5;
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
			//我方开任意球
			else
			{
				Robot_pt[1].x = ball.x-15;
				Robot_pt[1].y = ball.y;
				Robot_pt[1].theta = 0;
				
				Robot_pt[2].x = ball.x-22;
				if(ball.y>90)
					Robot_pt[2].y = ball.y-12;
				else
					Robot_pt[2].y = ball.y+12;
				
				Robot_pt[2].theta = 0;
				
				Robot_pt[3].x = 20;
				Robot_pt[3].y = 100;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = 20;
				Robot_pt[4].y = 80;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x = 5;
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
		}
		break;
	case 4://争球
		{
			if(ball.x<CENTER_X && ball.y<CENTER_Y)
			{
				Robot_pt[1].x = 30;
				Robot_pt[1].y = 30;
				Robot_pt[1].theta = 0;
								
				Robot_pt[2].x = 45;
				Robot_pt[2].y = CENTER_Y;
				Robot_pt[2].theta = 3*Pi/2;
				
				Robot_pt[3].x = decisiondata[32][0];//20
				Robot_pt[3].y = CENTER_Y;
				Robot_pt[3].theta = Pi/2;
								
				Robot_pt[4].x = decisiondata[33][0];//20
				Robot_pt[4].y = CENTER_Y+12.0;
				Robot_pt[4].theta = Pi/2;

				Robot_pt[5].x =  decisiondata[12][0];//5
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
			else if(ball.x<CENTER_X && ball.y>CENTER_Y)
			{
				Robot_pt[1].x = 30;
				Robot_pt[1].y = 150;
				Robot_pt[1].theta = 0;
					
				Robot_pt[2].x = 45;
				Robot_pt[2].y = CENTER_Y;
				Robot_pt[2].theta = 3*Pi/2;
				
				Robot_pt[3].x = decisiondata[32][0];
				Robot_pt[3].y = CENTER_Y-12.0;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = decisiondata[33][0];
				Robot_pt[4].y = CENTER_Y;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x =  decisiondata[12][0];//5
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
			else if(ball.x>CENTER_X&&ball.y<CENTER_Y)
			{
				Robot_pt[1].x = 140;
				Robot_pt[1].y = 30;
				Robot_pt[1].theta = 0;
				
				Robot_pt[2].x = 100;
				Robot_pt[2].y = CENTER_Y - 30.0;
				Robot_pt[2].theta = 0;
					
				Robot_pt[3].x = decisiondata[32][0];
				Robot_pt[3].y = 75;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = decisiondata[33][0];
				Robot_pt[4].y = 85;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x =  decisiondata[12][0];
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
			else
			{
				Robot_pt[1].x = 140;
				Robot_pt[1].y = 150;
				Robot_pt[1].theta = 0;
				
				Robot_pt[2].x = 100;
				Robot_pt[2].y = CENTER_Y + 30.0;
				Robot_pt[2].theta = 0;
					
				Robot_pt[3].x = decisiondata[32][0];
				Robot_pt[3].y = 95;
				Robot_pt[3].theta = Pi/2;
				
				Robot_pt[4].x = decisiondata[33][0];
				Robot_pt[4].y = 105;
				Robot_pt[4].theta = Pi/2;
				
				Robot_pt[5].x =  decisiondata[12][0];
				Robot_pt[5].y = CENTER_Y;
				Robot_pt[5].theta = Pi/2;
			}
		}
		break;
	case 5://收车
		{
            if(dmDEG.DEStartState == Defense)
			{
                for(int i=1;i<=5;i++)
				{
					Robot_pt[i].x=210;
					Robot_pt[i].theta=0;
					Robot_pt[i].y=110.0+12.0*i;
				}
				
				
			}
			else
			{
                for(int i=1;i<=5;i++)
				{
					Robot_pt[i].x=10;//10
					Robot_pt[i].theta=0;
					Robot_pt[i].y=110.0+12.0*i;
				}
			}
			
		}
		break;
	default:
		break;
	}

	//--比赛用代码段--
	//
	for(int i=1;i<=ROBOTAMOUNT;i++)
	{
		dbPOINT pt[6];
		pt[i].x = Robot_pt[i].x;
		pt[i].y = Robot_pt[i].y;
		if(distRobot2Pt(Robot[i],pt[i])>distError)
		{
			ToPositionN(&Robot[i],pt[i],60,&rbV[i]);
			AvoidALLRobots(&Robot[i],pt[i],40,&rbV[i]);
			
			AvoidBall(&Robot[i],ball,pt[i],&rbV[i]);
		}
		else
			s_TurnToAnglePD(&Robot[i],Robot_pt[i].theta,&rbV[i]);	
	}
	//
	//----------------

	//-----------------------------------------------
	//-------------下面是归位调试代码段----------------
	//-----------------------------------------------

	//--走直线用代码段--
	//
	//dbPOINT pt;
	//pt.x = 20;
	//pt.y = 90;
	//int i = 1;
	//if (distRobot2Pt(Robot[i], pt) > distError)
	//{
	//	ToPositionN(&Robot[i], pt, 60, &rbV[i]);
	//}
	//else
	//	s_TurnToAnglePD(&Robot[i], 0, &rbV[i]);
	//
	//----------------

	//--走8字用代码段--
	//
	//dbPOINT pt;
	//pt.x = 10;
	//pt.y = 90;
	//int i = 1;
	//if (distRobot2Pt(Robot[i], pt) > distError)
	//{
	//	ToPositionN(&Robot[i], pt, 60, &rbV[i]);
	//}
	//else
	//	s_TurnToAnglePD(&Robot[i], 0, &rbV[i]);
	//
	//----------------

	//--拦截调试用代码段--
	//
	//dbPOINT pt;
	//pt.x = 110;//85;// 120;// 105;//40
	//pt.y = 44;//48 90;//45
	//int i = 2;
	//if (distRobot2Pt(Robot[i], pt) > distError)
	//{
	//	ToPositionN(&Robot[i], pt, 60, &rbV[i]);
	//}
	//else
	//	s_TurnToAnglePD(&Robot[i], Pi*315/180, &rbV[i]);
	//
	//----------------
}
//组合动作函数结束

//	初始化函数
/**********************************************************************************
函数名	：Initialize()    <2>
创建日期：19/4/2001
作者	：
功能	：初始化各个成员变量
备注	；有待补充
***********************************************************************************/
void CDecisionMakingx::Initialize()
{
	isLorQ = 'S';
	Robo_p0 = { 0, 0 };
	flag_pro=1;//是否到达长预测点
	flag_pro_ok=0;//是否进行了长预测
	pro_ball0 = { {0, 0, 0}, 0, 0, {0, 0} };
	pro_ball1 = { {0, 0, 0}, 0, 0, {0, 0} };
	z_time = 100;
	repro_count = 0;
	repro_ok = 1;
	isXknock = 0;
	isYknock = 0;
	knock_num = 0;
	jilunum = 0;

	qiusubi = 42;//25//45THE BEST
	timelimit = 48;//40;//39//////////45the best in lab//49

	cstime=0;
	char18No=0;
	char19No=0;
	readyflag=1;
	shootsign3=0;
	//moca=0.001200;//1276
	moca = 0.0025;//0.01
	   for (int df=0;df<=99;df++)
		{
		mocadizeng[df]=0.0;
		disdizeng[df]=0.0;
		mc[df]=0.0;
		 }
		dizeng=2.865236;
		zhichong[1]=0;
		zhichong[2]=0;
		zhichong[3]=0.042082;
		zhichong[4]=0.042082;
		zhichong[5]=0.084163;
		zhichong[6]=0.084163;
		zhichong[7]=0.269753;
		zhichong[8]=0.497298;
		zhichong[9]=0.912934;
		zhichong[10]=1.249995;
		zhichong[11]=1.710257;
		zhichong[12]=2.259753;
		zhichong[13]=2.813427;
		zhichong[14]=3.478908;
		zhichong[15]=4.028876;
		zhichong[16]=4.791662;
		zhichong[17]=5.554403;
		zhichong[18]=6.220986;
		zhichong[19]=6.976735;
		zhichong[20]=7.806225;
		zhichong[21]=8.699473;
		zhichong[22]=9.544229;
		zhichong[23]=10.70727;
		zhichong[24]=11.78994;
		zhichong[25]=12.96350;
		zhichong[26]=14.21360;
		zhichong[27]=15.51326;
		zhichong[28]=16.97170;
		zhichong[29]=18.42579;
		zhichong[30]=19.92817;
		zhichong[31]=21.64443;
		zhichong[32]=23.31292;
		zhichong[33]=25.02341;
		zhichong[34]=26.90341;
		zhichong[35]=28.78175;
		zhichong[36]=30.74726;
		zhichong[37]=32.67629;
		zhichong[38]=34.98494;
		zhichong[39]=37.36318;
		zhichong[40]=39.50234;
		zhichong[41]=41.81746;
		zhichong[42]=44.25980;
		zhichong[43]=46.61902;
		zhichong[44]=49.07044;
		zhichong[45]=51.52772;
		zhichong[46]=54.36601;
		zhichong[47]=56.66586;
		zhichong[48]=59.35234;
		zhichong[49]=62.21757;
	zhuangqiangshijian=0;/////防撞墙射门专用参数
	for(int iiiiiijj=0;iiiiiijj<14;iiiiiijj++)
	{
		oldBallPtv[iiiiiijj].x = ball.x;
		oldBallPtv[iiiiiijj].y = ball.y;
	}
	kl=90;
	cstime=0;
	vx=385;//470;//轮速差限制，用于程序中的防止打滑（ToPositionPDlimit，ToPositionPDchampionnew，CS_CurveShootfball，New_EndProcess）
	yanchi=0;//1.5;
	v_xishu=1.2;//用于比赛时调整cs_topositionnew整体速度
	End_vxishu=1.1;//末端函数速度系数
	anglexishuA=0.000871;//0.0017;
	anglexishuC=0.75;//0.6465;0.772
	endprocessV=0;
	endprocessrobot.x=0;
	endprocessrobot.y=0;

	robot68=0;
	robot2=0;
	flag68to2=0;

	timer = 0;
	IsStart = 1;
	randomNo = !randomNo;
	swL=1;
	distError = 2.0;
	Flag_Bound = 0;
    
    m_chgCharacter=0;  //在进攻中角色的转换；
	EndProcessFlag = 0;//是否在末端函数中赋速度的标志
	defendflag = 0;
	
	charsign=0;  //角色标记
    charrobot=0; 
	showtarget=0;
    showtarget1=0;
    showtarget2=0;
	
	iWarningFlag = 100; //大禁区内小车数量是否超标标志
	g_GoalKeeper = 0;
	g_timeflag = 0;
	//curveflag = 0;
	
	m_Front = 0.0;
	m_MoveParameter.V_MAX = 70.0;
	m_MoveParameter.V_max = 70.0;
	m_MoveParameter.max_distance = 40.0;
	m_MoveParameter.kp4pospd = 12;	//12
	m_MoveParameter.kd4pospd =  2;// 0.50;
	m_MoveParameter.max_distanceG = 25.0;
	m_MoveParameter.kp4pospdG =18.5;//18.50;//15.5
	m_MoveParameter.kd4pospdG =0;// 1.90;
	
	m_AngleParameter.Kp = 18.0;
	m_AngleParameter.Kd = 2;//7.0;
    m_AngleParameter.AngleError = 5.0/180.0*Pi;
	m_AngleParameter.MaxAngleSpeed = 80.0/2;
	m_AngleParameter.MaxAngle = 75.0*Pi/180.0;
	m_decisionparamter.StartSW=1;
	
	m_decisionparamter.oldball.x = 0;
	m_decisionparamter.oldball.y = 0;
	m_decisionparamter.numPara = 7;
	for(int i=0;i<m_decisionparamter.numPara ;i++)
	{
		oldBallPt[i].x=0;
		oldBallPt[i].y=0;
	}	
	for(int i = 0;i<=11;i++)
		oldrbV[i].LeftValue = oldrbV[i].RightValue = 0;
	for(int i=1;i<=11;i++)
	{
		oldRobot[i].x = oldRobot[i].y = oldRobot[i].theta = 0;
	}
    for(int i=1;i<=13;i++)
	{
		oldBallPtv[i].x=ball.x;
		oldBallPtv[i].y=ball.y;
	}
	chartest = FALSE;
	for(int i=0;i<100;i++)
		effecChar[i] = 0;

	//这些分数资料怎么得到的？-> 基本是根据实验得出效果较好的数据
	charPerformancescore00[0]=14;
	charPerformancescore00[1]=14;
	charPerformancescore00[2]=15;
	charPerformancescore00[3]=16;
	charPerformancescore00[4]=17;
	charPerformancescore00[5]=18;
	charPerformancescore00[6]=19;
	charPerformancescore00[7]=20;
	charPerformancescore00[8]=21;
	charPerformancescore00[9]=22;
	charPerformancescore00[10]=23;
	charPerformancescore00[11]=24;
	charPerformancescore00[12]=25;
	charPerformancescore00[13]=26;
	charPerformancescore00[14]=27;
	charPerformancescore00[15]=28;
	charPerformancescore00[16]=28.6;
	charPerformancescore00[17]=29.2;
	charPerformancescore00[18]=29.8;
	charPerformancescore00[19]=30.4;
	charPerformancescore00[20]=31;
	charPerformancescore00[21]=31.6;
	charPerformancescore00[22]=32.2;
	charPerformancescore00[23]=32.8;
	charPerformancescore00[24]=33.4;
	charPerformancescore00[25]=34;
	charPerformancescore00[26]=35;
	charPerformancescore00[27]=36;
	charPerformancescore00[28]=37;
	charPerformancescore00[29]=38;
	charPerformancescore00[30]=39;
	charPerformancescore00[31]=40;
	charPerformancescore00[32]=41;
	charPerformancescore00[33]=42;
	charPerformancescore00[34]=43;
	charPerformancescore00[35]=43;
	charPerformancescore00[36]=43.8;
	charPerformancescore00[37]=44.6;
	charPerformancescore00[38]=45.4;
	charPerformancescore00[39]=46.2;
	charPerformancescore00[40]=47;
	charPerformancescore00[41]=47.8;
	charPerformancescore00[42]=48.6;
	charPerformancescore00[43]=49.4;
	charPerformancescore00[44]=50.2;
	charPerformancescore00[45]=51;
	charPerformancescore00[46]=51.5;
	charPerformancescore00[47]=52;
	charPerformancescore00[48]=52.5;
	charPerformancescore00[49]=53;
	charPerformancescore00[50]=53.5;
	charPerformancescore00[51]=54;
	charPerformancescore00[52]=54.5;
	charPerformancescore00[53]=55;
	charPerformancescore00[54]=55.5;
	charPerformancescore00[55]=56;
	charPerformancescore00[56]=56.8;
	charPerformancescore00[57]=57.6;
	charPerformancescore00[58]=58.4;
	charPerformancescore00[59]=59.2;
	charPerformancescore00[60]=60;
	charPerformancescore00[61]=60.8;
	charPerformancescore00[62]=61.6;
	charPerformancescore00[63]=62.4;
	charPerformancescore00[64]=63.2;
	charPerformancescore00[65]=64;
	charPerformancescore00[66]=64.5;
	charPerformancescore00[67]=65;
	charPerformancescore00[68]=65.5;
	charPerformancescore00[69]=66;
	charPerformancescore00[70]=66.6;
	charPerformancescore00[71]=67;
	charPerformancescore00[72]=67.5;
	charPerformancescore00[73]=68;
	charPerformancescore00[74]=68.5;
	charPerformancescore00[75]=69;
	charPerformancescore00[76]=69.5;
	charPerformancescore00[77]=70;
	charPerformancescore00[78]=70.5;
	charPerformancescore00[79]=71;
	charPerformancescore00[80]=71.5;
	charPerformancescore00[81]=72;
	charPerformancescore00[82]=72.5;
	charPerformancescore00[83]=73;
	charPerformancescore00[84]=73.5;
	charPerformancescore00[85]=74;
	pfmj=75;
	for(pfmi=86;pfmi<=284;pfmi++)//285
	{
		charPerformancescore00[pfmi]=pfmj;
		pfmj++;
	}
	//0/10
	charPerformancescore010[0]=14;
	charPerformancescore010[1]=15;
	charPerformancescore010[2]=16;
	charPerformancescore010[3]=17;
	charPerformancescore010[4]=18;
	charPerformancescore010[5]=19;
	charPerformancescore010[6]=20;
	charPerformancescore010[7]=21;
	charPerformancescore010[8]=22;
	charPerformancescore010[9]=23;
	charPerformancescore010[10]=24;
	charPerformancescore010[11]=25;
	charPerformancescore010[12]=26;
	charPerformancescore010[13]=27;
	charPerformancescore010[14]=28;
	charPerformancescore010[15]=28;
	charPerformancescore010[16]=28.9;
	charPerformancescore010[17]=29.8;
	charPerformancescore010[18]=30.7;
	charPerformancescore010[19]=31.6;
	charPerformancescore010[20]=32.5;
	charPerformancescore010[21]=33.4;
	charPerformancescore010[22]=34.3;
	charPerformancescore010[23]=35.2;
	charPerformancescore010[24]=36.1;
	charPerformancescore010[25]=37;
	charPerformancescore010[26]=37.8;
	charPerformancescore010[27]=38.6;
	charPerformancescore010[28]=39.4;
	charPerformancescore010[29]=40.2;
	charPerformancescore010[30]=41;
	charPerformancescore010[31]=41.8;
	charPerformancescore010[32]=42.6;
	charPerformancescore010[33]=43.4;
	charPerformancescore010[34]=44.2;
	charPerformancescore010[35]=45;
	charPerformancescore010[36]=45.9;
	charPerformancescore010[37]=46.8;
	charPerformancescore010[38]=47.7;
	charPerformancescore010[39]=48.6;
	charPerformancescore010[40]=49.5;
	charPerformancescore010[41]=50.4;
	charPerformancescore010[42]=51.3;
	charPerformancescore010[43]=52.2;
	charPerformancescore010[44]=53.1;
	charPerformancescore010[45]=54;
	charPerformancescore010[46]=54.4;
	charPerformancescore010[47]=54.8;
	charPerformancescore010[48]=55.2;
	charPerformancescore010[49]=55.6;
	charPerformancescore010[50]=56;
	charPerformancescore010[51]=56.4;
	charPerformancescore010[52]=56.8;
	charPerformancescore010[53]=57.2;
	charPerformancescore010[54]=57.6;
	charPerformancescore010[55]=58;
	charPerformancescore010[56]=58.9;
	charPerformancescore010[57]=59.8;
	charPerformancescore010[58]=60.7;
	charPerformancescore010[59]=61.6;
	charPerformancescore010[60]=62.5;
	charPerformancescore010[61]=63.4;
	charPerformancescore010[62]=64.3;
	charPerformancescore010[63]=65.2;
	charPerformancescore010[64]=66.1;
	charPerformancescore010[65]=67;
	charPerformancescore010[66]=67.5;
	charPerformancescore010[67]=68;
	charPerformancescore010[68]=68.5;
	charPerformancescore010[69]=69;
	charPerformancescore010[70]=69.5;
	charPerformancescore010[71]=70;
	charPerformancescore010[72]=70.5;
	charPerformancescore010[73]=71;
	charPerformancescore010[74]=71.5;
	charPerformancescore010[75]=72;
	charPerformancescore010[76]=72.5;
	charPerformancescore010[77]=73;
	charPerformancescore010[78]=73.5;
	charPerformancescore010[79]=74;
	charPerformancescore010[80]=74.5;
	charPerformancescore010[81]=75;
	charPerformancescore010[82]=75.5;
	charPerformancescore010[83]=76;
	charPerformancescore010[84]=76.5;
	charPerformancescore010[85]=77;
	pfmj=78;
	for(pfmi=86;pfmi<=284;pfmi++)//285
	{
		charPerformancescore010[pfmi]=pfmj;
		pfmj++;
	}
	//0/20
	pfmj=24;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=39;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=53;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=46;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=58;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=67;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=72;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=76;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=84;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore020[pfmi]=pfmj;
		pfmj++;
	}
	//0/30
	pfmj=26;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=41;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=54;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=60;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=64;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=77;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=80;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=83;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=94;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore030[pfmi]=pfmj;
		pfmj++;
	}
	//0/40
	pfmj=27;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=42;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=56;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=72;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj=pfmj+5.1;
	}
	pfmj=123;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=130;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj=pfmj-4.7;
	}
	pfmj=83;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=91;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=97;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore040[pfmi]=pfmj;
		pfmj++;
	}
	//0/50
	pfmj=29;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=44;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=62;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=74;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj=pfmj+6;
	}
	pfmj=134;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=140;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj=pfmj-4.9;
	}
	pfmj=91;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=102;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=104;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore050[pfmi]=pfmj;
		pfmj++;
	}
	//0/60
	pfmj=30;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=45;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=63;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=75;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj=pfmj+6.8;
	}
	pfmj=143;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=150;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj=pfmj-5.2;
	}
	pfmj=98;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=104;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=110;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore060[pfmi]=pfmj;
		pfmj++;
	}
	//0/70
	pfmj=31;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=46;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=64;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=78;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj=pfmj+7.4;
	}
	pfmj=152;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=160;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj=pfmj-5.6;
	}
	pfmj=104;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=109;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=114;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore070[pfmi]=pfmj;
		pfmj++;
	}
	//0/80
	pfmj=32;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=47;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=65;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=82;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj=pfmj+7.9;
	}
	pfmj=161;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=170;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj=pfmj-3.5;
	}
	pfmj=135;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=145;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=156;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore080[pfmi]=pfmj;
		pfmj++;
	}
	//0/90
	pfmj=34;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=49;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=68;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=88;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj=pfmj+8.3;
	}
	pfmj=171;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=180;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj=pfmj-3.8;
	}
	pfmj=142;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=153;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=164;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore090[pfmi]=pfmj;
		pfmj++;
	}
	//10/0
	pfmj=13;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=28;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=35;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=43;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=53;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=58;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=65;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=67;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=74;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore100[pfmi]=pfmj;
		pfmj++;
	}
	//10/10
	pfmj=13;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=28;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=35;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=45;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=55;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=60;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=65;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=71;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=79;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1010[pfmi]=pfmj;
		pfmj++;
	}
	//10/20
	pfmj=21;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=36;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=47;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=49;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=59;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=60;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=76;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=81;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=92;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1020[pfmi]=pfmj;
		pfmj++;
	}
	//10/30
	pfmj=26;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=41;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=50;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=53;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=65;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=70;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=78;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=86;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=97;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1030[pfmi]=pfmj;
		pfmj++;
	}
	//10/40
	pfmj=29;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=44;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=58;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=68;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=73;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=85;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=88;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=89;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=102;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1040[pfmi]=pfmj;
		pfmj++;
	}
	//10/50
	pfmj=31;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=46;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=62;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=78;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj=pfmj+4.8;
	}
	pfmj=126;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=132;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj=pfmj-4;
	}
	pfmj=92;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=96;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=105;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1050[pfmi]=pfmj;
		pfmj++;
	}
	//10/60
	pfmj=34;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=49;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=65;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=80;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj=pfmj+5.8;
	}
	pfmj=138;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=143;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj=pfmj-4.5;
	}
	pfmj=98;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=106;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=109;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1060[pfmi]=pfmj;
		pfmj++;
	}
	//10/70
	pfmj=36;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=51;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=65;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=82;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj=pfmj+6.7;
	}
	pfmj=149;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=155;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj=pfmj-3.9;
	}
	pfmj=116;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=111;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=114;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1070[pfmi]=pfmj;
		pfmj++;
	}
	//10/80
	pfmj=38;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=53;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=66;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=85;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj=pfmj+7.5;
	}
	pfmj=160;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=166;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj=pfmj-4;
	}
	pfmj=126;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj=pfmj-1.2;
	}
	pfmj=114;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=117;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1080[pfmi]=pfmj;
		pfmj++;
	}
	//10/90
	pfmj=40;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=55;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=69;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=90;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj=pfmj+8;
	}
	pfmj=170;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=180;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj=pfmj-4.6;
	}
	pfmj=134;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj=pfmj-1.4;
	}
	pfmj=120;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=124;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1090[pfmi]=pfmj;
		pfmj++;
	}
	//20/0
	pfmj=14;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=29;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=35;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=44;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=54;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=58;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=63;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=74;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=83;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore200[pfmi]=pfmj;
		pfmj++;
	}
	//20/10
	pfmj=15;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=30;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=35;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=45;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=55;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=59;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=64;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=76;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=85;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2010[pfmi]=pfmj;
		pfmj++;
	}
	//20/20
	pfmj=19;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=34;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=39;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=48;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=58;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=62;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=69;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=77;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=88;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2020[pfmi]=pfmj;
		pfmj++;
	}
	//20/30
	pfmj=33;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=48;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=55;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=51;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=61;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=65;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=78;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=85;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=94;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2030[pfmi]=pfmj;
		pfmj++;
	}
	//20/40
	pfmj=35;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=50;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=59;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=56;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=70;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=73;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=81;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=86;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=97;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2040[pfmi]=pfmj;
		pfmj++;
	}
	//20/50
	pfmj=37;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=52;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=60;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=78;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=83;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=87;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=88;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=92;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=100;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2050[pfmi]=pfmj;
		pfmj++;
	}
	//20/60
	pfmj=39;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=54;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=66;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=82;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj=pfmj+4.3;
	}
	pfmj=125;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=131;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj=pfmj-3.4;
	}
	pfmj=97;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=97;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=108;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2060[pfmi]=pfmj;
		pfmj++;
	}
	//20/70
	pfmj=42;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=57;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=67;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=85;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj=pfmj+5.5;
	}
	pfmj=140;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=145;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj=pfmj-4;
	}
	pfmj=105;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=103;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=113;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2070[pfmi]=pfmj;
		pfmj++;
	}
	//20/80
	pfmj=45;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=60;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=70;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=88;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj=pfmj+6.3;
	}
	pfmj=151;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=161;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj=pfmj-5.2;
	}
	pfmj=109;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=109;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=119;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2080[pfmi]=pfmj;
		pfmj++;
	}
	//20/90
	pfmj=47;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=62;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=73;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=92;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj=pfmj+7;
	}
	pfmj=162;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=170;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj=pfmj-5.9;
	}
	pfmj=111;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=113;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=123;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore2090[pfmi]=pfmj;
		pfmj++;
	}
	//30/0
	pfmj=40;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=55;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj=pfmj-0.8;
	}
	pfmj=47;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=50;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=58;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=61;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=69;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=77;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=78;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore300[pfmi]=pfmj;
		pfmj++;
	}
	//30/10
	pfmj=40;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=55;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj=pfmj-1.3;
	}
	pfmj=42;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=45;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=52;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=57;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=62;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=70;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=78;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3010[pfmi]=pfmj;
		pfmj++;
	}
	//30/20
	pfmj=36;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=51;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=60;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=58;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=64;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=69;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=76;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=86;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=94;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3020[pfmi]=pfmj;
		pfmj++;
	}
	//30/30
	pfmj=36;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=51;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=65;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=62;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=66;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=72;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=80;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=88;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=97;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3030[pfmi]=pfmj;
		pfmj++;
	}
	//30/40
	pfmj=40;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=55;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=65;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=64;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=68;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=74;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=84;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=91;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=100;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3040[pfmi]=pfmj;
		pfmj++;
	}
	//30/50
	pfmj=43;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=58;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=65;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=66;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=73;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=80;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=86;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=95;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=103;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3050[pfmi]=pfmj;
		pfmj++;
	}
	//30/60
	pfmj=43;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=58;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=65;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=77;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=87;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=89;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=92;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=99;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=107;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3060[pfmi]=pfmj;
		pfmj++;
	}
	//30/70
	pfmj=45;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=60;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=73;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=82;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=112;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=130;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj=pfmj-3.4;
	}
	pfmj=96;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=103;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=111;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3070[pfmi]=pfmj;
		pfmj++;
	}
	//30/80
	pfmj=48;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=63;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=77;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=88;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj=pfmj+3.8;
	}
	pfmj=126;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=141;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj=pfmj-3.9;
	}
	pfmj=102;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=105;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=115;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3080[pfmi]=pfmj;
		pfmj++;
	}
	//30/90
	pfmj=50;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=65;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=82;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=95;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj=pfmj+4.8;
	}
	pfmj=143;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=153;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj=pfmj-4.7;
	}
	pfmj=106;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=111;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=121;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore3090[pfmi]=pfmj;
		pfmj++;
	}
	//40/0
	pfmj=50;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=65;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=68;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=74;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=78;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=83;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=92;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=105;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=115;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore400[pfmi]=pfmj;
		pfmj++;
	}
	//40/10
	pfmj=50;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=65;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=67;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=73;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=77;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=80;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=89;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=98;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=108;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4010[pfmi]=pfmj;
		pfmj++;
	}
	//40/20
	pfmj=45;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=60;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=66;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=72;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=73;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=75;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=81;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=87;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=98;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4020[pfmi]=pfmj;
		pfmj++;
	}
	//40/30
	pfmj=42;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=57;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=64;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=68;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=70;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=72;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=78;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=83;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=96;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4030[pfmi]=pfmj;
		pfmj++;
	}
	//40/40
	pfmj=38;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=53;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=67;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=70;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=72;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=76;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=83;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=90;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=103;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4040[pfmi]=pfmj;
		pfmj++;
	}
	//40/50
	pfmj=45;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=60;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=68;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=82;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=77;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=80;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=85;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=94;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=107;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4050[pfmi]=pfmj;
		pfmj++;
	}
	//40/60
	pfmj=48;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=63;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=69;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=85;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=88;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=90;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=98;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=104;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=114;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4060[pfmi]=pfmj;
		pfmj++;
	}
	//40/70
	pfmj=52;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=67;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=71;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=90;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj=pfmj+4.1;
	}
	pfmj=131;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj=pfmj-3.3;
	}
	pfmj=98;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=102;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=109;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=117;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4070[pfmi]=pfmj;
		pfmj++;
	}
	//40/80
	pfmj=56;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=71;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=75;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=94;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj=pfmj+3.3;
	}
	pfmj=127;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj=pfmj-2.3;
	}
	pfmj=104;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=108;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=115;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=123;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4080[pfmi]=pfmj;
		pfmj++;
	}
	//40/90
	pfmj=61;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=76;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=80;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=99;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj=pfmj+3.6;
	}
	pfmj=135;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj=pfmj-2.4;
	}
	pfmj=111;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=114;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=123;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=130;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore4090[pfmi]=pfmj;
		pfmj++;
	}
	//50/0
	pfmj=56;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=71;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=76;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=85;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=98;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=105;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=102;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=107;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=112;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore500[pfmi]=pfmj;
		pfmj++;
	}
	//50/10
	pfmj=53;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=68;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=75;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=83;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=88;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=94;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=96;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=99;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=106;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5010[pfmi]=pfmj;
		pfmj++;
	}
	//50/20
	pfmj=50;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=65;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=74;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=78;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=81;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=85;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=92;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=98;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=105;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5020[pfmi]=pfmj;
		pfmj++;
	}
	//50/30
	pfmj=50;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=65;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=71;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=76;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj=pfmj-0.8;
	}
	pfmj=68;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=76;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=85;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=92;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=96;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5030[pfmi]=pfmj;
		pfmj++;
	}
	//50/40
	pfmj=53;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=68;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=74;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=78;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj=pfmj-0.7;
	}
	pfmj=71;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=78;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=88;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=96;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=104;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5040[pfmi]=pfmj;
		pfmj++;
	}
	//50/50
	pfmj=54;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=69;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=80;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=86;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=109;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj=pfmj-2.9;
	}
	pfmj=80;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=89;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=100;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=110;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5050[pfmi]=pfmj;
		pfmj++;
	}
	//50/60
	pfmj=57;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=72;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=91;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=97;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=117;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj=pfmj-3;
	}
	pfmj=87;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=99;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=108;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=117;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5060[pfmi]=pfmj;
		pfmj++;
	}
	//50/70
	pfmj=60;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=75;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=93;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=101;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=110;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj=pfmj-1.7;
	}
	pfmj=93;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=104;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=113;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=125;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5070[pfmi]=pfmj;
		pfmj++;
	}
	//50/80
	pfmj=64;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=79;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=94;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=105;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=116;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj=pfmj-1.5;
	}
	pfmj=101;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=107;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=117;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=128;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5080[pfmi]=pfmj;
		pfmj++;
	}
	//50/90
	pfmj=68;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=83;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=96;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=111;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=122;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj=pfmj-1.2;
	}
	pfmj=110;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=112;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=123;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=134;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore5090[pfmi]=pfmj;
		pfmj++;
	}
	//60/0
	pfmj=78;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=93;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=89;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=92;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=98;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=100;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=110;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=114;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=125;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore600[pfmi]=pfmj;
		pfmj++;
	}
	//60/10
	pfmj=74;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=89;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=87;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=88;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=92;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=97;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=103;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=105;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=116;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6010[pfmi]=pfmj;
		pfmj++;
	}
	//60/20
	pfmj=70;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=85;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=85;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=85;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=87;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=93;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=98;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=102;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=113;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6020[pfmi]=pfmj;
		pfmj++;
	}
	//60/30
	pfmj=63;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=78;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=85;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=81;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=86;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=92;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=96;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=101;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=111;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6030[pfmi]=pfmj;
		pfmj++;
	}
	//60/40
	pfmj=63;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=78;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=85;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=82;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=88;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=96;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=103;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=108;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=118;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6040[pfmi]=pfmj;
		pfmj++;
	}
	//60/50
	pfmj=63;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=78;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=85;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=83;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=91;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=100;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=109;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=116;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=124;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6050[pfmi]=pfmj;
		pfmj++;
	}
	//60/60
	pfmj=68;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=82;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=91;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj=pfmj-0.8;
	}
	pfmj=83;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=96;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=105;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=117;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=122;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=129;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6060[pfmi]=pfmj;
		pfmj++;
	}
	//60/70
	pfmj=70;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=85;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=105;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=107;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=105;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=111;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=123;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=125;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=133;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6070[pfmi]=pfmj;
		pfmj++;
	}
	//60/80
	pfmj=75;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=90;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=107;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=115;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=110;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=114;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=125;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=128;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=137;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6080[pfmi]=pfmj;
		pfmj++;
	}
	//60/90
	pfmj=79;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=94;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=109;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=123;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=118;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=120;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=128;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=131;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=140;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore6090[pfmi]=pfmj;
		pfmj++;
	}
	//70/0
	pfmj=72;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=87;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=83;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj=pfmj+3.5;
	}
	pfmj=118;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj=pfmj-1;
	}
	pfmj=108;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=122;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=130;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=147;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=164;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore700[pfmi]=pfmj;
		pfmj++;
	}
	//70/10
	pfmj=69;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=84;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=82;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=103;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=107;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=120;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=129;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=146;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=164;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7010[pfmi]=pfmj;
		pfmj++;
	}
	//70/20
	pfmj=65;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=80;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=81;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=103;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=107;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=118;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=129;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=145;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=164;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7020[pfmi]=pfmj;
		pfmj++;
	}
	//70/30
	pfmj=60;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=75;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=88;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=103;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=106;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=117;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=127;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=144;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=164;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7030[pfmi]=pfmj;
		pfmj++;
	}
	//70/40
	pfmj=65;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=80;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=98;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=103;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=105;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=116;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=127;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=143;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=164;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7040[pfmi]=pfmj;
		pfmj++;
	}
	//70/50
	pfmj=65;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=80;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=97;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=93;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=97;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=101;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=111;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=120;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=134;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7050[pfmi]=pfmj;
		pfmj++;
	}
	//70/60
	pfmj=69;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=84;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=97;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=94;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=100;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=106;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=117;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=125;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=139;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7060[pfmi]=pfmj;
		pfmj++;
	}
	//70/70
	pfmj=69;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=84;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=110;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=129;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj=pfmj-2.3;
	}
	pfmj=106;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=114;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=122;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=128;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=141;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7070[pfmi]=pfmj;
		pfmj++;
	}
	//70/80
	pfmj=72;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=87;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=113;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=139;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj=pfmj-2.8;
	}
	pfmj=111;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=119;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=128;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=133;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=143;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7080[pfmi]=pfmj;
		pfmj++;
	}
	//70/90
	pfmj=75;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=90;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=115;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj=pfmj+3.4;
	}
	pfmj=149;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj=pfmj-3.1;
	}
	pfmj=118;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=125;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=133;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=138;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=146;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore7090[pfmi]=pfmj;
		pfmj++;
	}
	//80/0
	pfmj=78;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=93;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj=pfmj+4.5;
	}
	pfmj=138;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj=pfmj-2;
	}
	pfmj=118;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=137;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=139;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=151;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=163;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=188;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore800[pfmi]=pfmj;
		pfmj++;
	}
	//80/10
	pfmj=78;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=93;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=109;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=137;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=139;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=151;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=163;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=187;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8010[pfmi]=pfmj;
		pfmj++;
	}
	//80/20
	pfmj=78;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=93;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=109;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=137;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=137;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=148;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=163;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=186;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8020[pfmi]=pfmj;
		pfmj++;
	}
	//80/30
	pfmj=65;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=80;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=109;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=137;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=135;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=148;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=162;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=185;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8030[pfmi]=pfmj;
		pfmj++;
	}
	//80/40
	pfmj=67;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=82;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=109;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=136;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=134;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=147;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=161;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=184;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8040[pfmi]=pfmj;
		pfmj++;
	}
	//80/50
	pfmj=73;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=88;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=108;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=123;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj=pfmj-0.7;
	}
	pfmj=116;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=119;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=128;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=139;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=146;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8050[pfmi]=pfmj;
		pfmj++;
	}
	//80/60
	pfmj=74;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=89;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=105;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=112;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=110;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=116;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=121;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=131;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=139;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8060[pfmi]=pfmj;
		pfmj++;
	}
	//80/70
	pfmj=74;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=89;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=118;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=123;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=123;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=126;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=124;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=131;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=142;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8070[pfmi]=pfmj;
		pfmj++;
	}
	//80/80
	pfmj=75;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=90;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj=pfmj+3.3;
	}
	pfmj=123;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=131;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=129;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=134;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj=pfmj-0.6;
	}
	pfmj=128;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=135;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=144;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8080[pfmi]=pfmj;
		pfmj++;
	}
	//80/90
	pfmj=78;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=93;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj=pfmj+3.3;
	}
	pfmj=126;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=138;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=136;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=144;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj=pfmj-1.3;
	}
	pfmj=131;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=139;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=148;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore8090[pfmi]=pfmj;
		pfmj++;
	}
	//90/0
	pfmj=105;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=120;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=145;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj=pfmj-2.9;
	}
	pfmj=116;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj=pfmj+4.4;
	}
	pfmj=160;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=174;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=178;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=186;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=200;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore900[pfmi]=pfmj;
		pfmj++;
	}
	//90/10
	pfmj=105;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=120;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=115;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=134;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=160;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=172;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=176;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=182;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=199;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9010[pfmi]=pfmj;
		pfmj++;
	}
	//90/20
	pfmj=66;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=81;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj=pfmj+3.4;
	}
	pfmj=115;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=134;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=155;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=166;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=172;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=180;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=198;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9020[pfmi]=pfmj;
		pfmj++;
	}
	//90/30
	pfmj=66;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=81;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj=pfmj+3.4;
	}
	pfmj=115;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=134;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=154;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=163;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=168;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=180;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=197;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9030[pfmi]=pfmj;
		pfmj++;
	}
	//90/40
	pfmj=83;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=98;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=115;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=134;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=153;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=161;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=165;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=178;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=196;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9040[pfmi]=pfmj;
		pfmj++;
	}
	//90/50
	pfmj=81;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=96;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=115;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=145;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj=pfmj-1.9;
	}
	pfmj=126;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=130;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=140;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=155;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9050[pfmi]=pfmj;
		pfmj++;
	}
	//90/60
	pfmj=79;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=94;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=115;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=125;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=132;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj=pfmj-0.6;
	}
	pfmj=126;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=125;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=136;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=151;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9060[pfmi]=pfmj;
		pfmj++;
	}
	//90/70
	pfmj=81;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=96;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=118;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=133;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj=pfmj-0.6;
	}
	pfmj=127;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=132;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=141;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=156;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9070[pfmi]=pfmj;
		pfmj++;
	}
	//90/80
	pfmj=83;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=98;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=136;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=134;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj=pfmj-0.6;
	}
	pfmj=128;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=132;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=140;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=157;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9080[pfmi]=pfmj;
		pfmj++;
	}
	//90/90
	pfmj=85;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=100;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj=pfmj+3.1;
	}
	pfmj=131;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj=pfmj-0.7;
	}
	pfmj=136;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj=pfmj-0.7;
	}
	pfmj=129;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=133;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=141;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=157;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore9090[pfmi]=pfmj;
		pfmj++;
	}
	//100/0
	pfmj=115;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=130;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=157;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj=pfmj-1.5;
	}
	pfmj=142;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=162;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=188;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=202;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=226;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=242;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1000[pfmi]=pfmj;
		pfmj++;
	}
	//100/10
	pfmj=115;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=130;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=126;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=142;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=162;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=186;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=199;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=222;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=239;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10010[pfmi]=pfmj;
		pfmj++;
	}
	//100/20
	pfmj=110;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=125;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=126;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=142;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=160;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=184;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=198;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=218;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=235;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10020[pfmi]=pfmj;
		pfmj++;
	}
	//100/30
	pfmj=87;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=102;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=142;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=160;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=184;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=198;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=211;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=228;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10030[pfmi]=pfmj;
		pfmj++;
	}
	//100/40
	pfmj=87;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=102;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=142;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=160;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=182;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=192;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=200;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=216;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10040[pfmi]=pfmj;
		pfmj++;
	}
	//100/50
	pfmj=87;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=102;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=135;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=130;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=142;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=145;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=153;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=179;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10050[pfmi]=pfmj;
		pfmj++;
	}
	//100/60
	pfmj=87;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=102;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=119;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=123;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=130;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=136;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=140;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=148;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=175;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10060[pfmi]=pfmj;
		pfmj++;
	}
	//100/70
	pfmj=83;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=98;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=114;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=121;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=121;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=128;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=136;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=146;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=173;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10070[pfmi]=pfmj;
		pfmj++;
	}
	//100/80
	pfmj=84;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=99;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=114;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=125;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=125;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=134;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=139;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=150;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=178;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10080[pfmi]=pfmj;
		pfmj++;
	}
	//100/90
	pfmj=87;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=102;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=120;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=129;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=129;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=138;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=144;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=154;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=182;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore10090[pfmi]=pfmj;
		pfmj++;
	}
	//110/0
	pfmj=125;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=140;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=145;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=147;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=170;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=186;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=204;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=218;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=247;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1100[pfmi]=pfmj;
		pfmj++;
	}
	//110/10
	pfmj=125;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=140;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj=pfmj-1.5;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=144;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=169;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=186;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=202;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=217;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=244;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11010[pfmi]=pfmj;
		pfmj++;
	}
	//110/20
	pfmj=90;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=105;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=168;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=184;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=202;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=221;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=242;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11020[pfmi]=pfmj;
		pfmj++;
	}
	//110/30
	pfmj=93;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=108;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=167;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=183;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=201;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=219;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=236;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11030[pfmi]=pfmj;
		pfmj++;
	}
	//110/40
	pfmj=93;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=108;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=162;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=171;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=176;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=200;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=208;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11040[pfmi]=pfmj;
		pfmj++;
	}
	//110/50
	pfmj=92;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=107;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=132;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=140;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=149;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=155;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=172;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=196;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11050[pfmi]=pfmj;
		pfmj++;
	}
	//110/60
	pfmj=92;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=107;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=124;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=134;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=139;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=144;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=165;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=195;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11060[pfmi]=pfmj;
		pfmj++;
	}
	//110/70
	pfmj=92;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=107;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=126;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=136;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=136;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=141;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=145;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=167;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=195;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11070[pfmi]=pfmj;
		pfmj++;
	}
	//110/80
	pfmj=92;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=107;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=132;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=138;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=138;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=145;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=149;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=172;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=202;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11080[pfmi]=pfmj;
		pfmj++;
	}
	//110/90
	pfmj=94;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=109;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=138;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=142;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=141;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=148;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=152;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=175;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=205;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore11090[pfmi]=pfmj;
		pfmj++;
	}
	//120/0
	pfmj=109;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=124;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=126;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=141;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=146;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj=pfmj+3.2;
	}
	pfmj=178;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=201;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=223;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=247;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1200[pfmi]=pfmj;
		pfmj++;
	}
	//120/10
	pfmj=109;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=124;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=144;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=173;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=197;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=218;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=244;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12010[pfmi]=pfmj;
		pfmj++;
	}
	//120/20
	pfmj=107;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=122;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=166;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj=pfmj+3.2;
	}
	pfmj=198;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=214;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=236;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=266;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12020[pfmi]=pfmj;
		pfmj++;
	}
	//120/30
	pfmj=107;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=122;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=147;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=163;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=190;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=206;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=222;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj=pfmj+3.8;
	}
	pfmj=260;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12030[pfmi]=pfmj;
		pfmj++;
	}
	//120/40
	pfmj=96;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=111;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=125;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=138;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=154;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=180;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=197;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=215;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=245;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12040[pfmi]=pfmj;
		pfmj++;
	}
	//120/50
	pfmj=95;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=110;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=135;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=145;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=171;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=190;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=200;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=228;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12050[pfmi]=pfmj;
		pfmj++;
	}
	//120/60
	pfmj=94;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=109;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=139;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=139;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=150;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=167;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=185;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj=pfmj+3.3;
	}
	pfmj=218;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12060[pfmi]=pfmj;
		pfmj++;
	}
	//120/70
	pfmj=106;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=121;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=124;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj=pfmj-0.9;
	}
	pfmj=134;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=142;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=161;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=180;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=207;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12070[pfmi]=pfmj;
		pfmj++;
	}
	//120/80
	pfmj=111;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=126;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=142;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=148;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=143;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=152;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=165;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=183;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=213;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12080[pfmi]=pfmj;
		pfmj++;
	}
	//120/90
	pfmj=116;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=131;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=147;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=152;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=147;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=155;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=169;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=188;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj=pfmj+3.2;
	}
	pfmj=220;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore12090[pfmi]=pfmj;
		pfmj++;
	}
	//130/0
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj=pfmj-1.2;
	}
	pfmj=127;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=128;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=133;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=153;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=158;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=164;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj=pfmj+12.2;
	}
	pfmj=286;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1300[pfmi]=pfmj;
		pfmj++;
	}
	//130/10
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj=pfmj-1.2;
	}
	pfmj=127;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=125;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=128;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=129;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=134;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=144;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj=pfmj+13.2;
	}
	pfmj=276;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13010[pfmi]=pfmj;
		pfmj++;
	}
	//130/20
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj=pfmj-1.2;
	}
	pfmj=127;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=131;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=136;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=154;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=158;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=167;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj=pfmj+19.9;
	}
	pfmj=266;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13020[pfmi]=pfmj;
		pfmj++;
	}
	//130/30
	pfmj=125;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=140;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj=pfmj-1.3;
	}
	pfmj=127;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=140;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=158;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=180;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=199;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=219;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=242;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13030[pfmi]=pfmj;
		pfmj++;
	}
	//130/40
	pfmj=126;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=141;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj=pfmj-1.4;
	}
	pfmj=127;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=138;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=155;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=175;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=196;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=215;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=240;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13040[pfmi]=pfmj;
		pfmj++;
	}
	//130/50
	pfmj=122;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=137;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj=pfmj-0.7;
	}
	pfmj=130;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=138;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=154;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=174;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=197;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=213;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj=pfmj+2.6;
	}
	pfmj=239;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13050[pfmi]=pfmj;
		pfmj++;
	}
	//130/60
	pfmj=122;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=137;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj=pfmj-0.7;
	}
	pfmj=130;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=135;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=149;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=168;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj=pfmj+2.5;
	}
	pfmj=193;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=210;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=239;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13060[pfmi]=pfmj;
		pfmj++;
	}
	//130/70
	pfmj=125;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=140;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=138;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=135;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=146;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=155;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=179;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=202;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj=pfmj+3.7;
	}
	pfmj=239;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13070[pfmi]=pfmj;
		pfmj++;
	}
	//130/80
	pfmj=129;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=144;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=144;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=155;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=151;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=157;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=185;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=207;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj=pfmj+4;
	}
	pfmj=247;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13080[pfmi]=pfmj;
		pfmj++;
	}
	//130/90
	pfmj=134;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=149;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=151;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=161;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj=pfmj-0.7;
	}
	pfmj=154;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=158;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=188;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=210;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj=pfmj+4.1;
	}
	pfmj=251;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore13090[pfmi]=pfmj;
		pfmj++;
	}
	//140/0
	pfmj=142;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=157;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=159;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=155;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj=pfmj-2.3;
	}
	pfmj=132;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=135;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj=pfmj+3.5;
	}
	pfmj=170;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=176;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj=pfmj+8;
	}
	pfmj=256;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1400[pfmi]=pfmj;
		pfmj++;
	}
	//140/10
	pfmj=142;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=157;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj=pfmj-1.3;
	}
	pfmj=144;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj=pfmj-1.4;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=127;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=130;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj=pfmj+3.2;
	}
	pfmj=162;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=168;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj=pfmj+8.8;
	}
	pfmj=156;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14010[pfmi]=pfmj;
		pfmj++;
	}
	//140/20
	pfmj=140;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=155;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj=pfmj-1.1;
	}
	pfmj=144;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=145;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj=pfmj-1;
	}
	pfmj=135;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=139;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=148;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=154;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj=pfmj+10.2;
	}
	pfmj=256;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14020[pfmi]=pfmj;
		pfmj++;
	}
	//140/30
	pfmj=131;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=146;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=143;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=146;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=148;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=178;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=189;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=198;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj=pfmj+4.9;
	}
	pfmj=247;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14030[pfmi]=pfmj;
		pfmj++;
	}
	//140/40
	pfmj=131;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=146;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=142;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=148;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=153;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=181;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=190;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=202;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj=pfmj+4.6;
	}
	pfmj=248;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14040[pfmi]=pfmj;
		pfmj++;
	}
	//140/50
	pfmj=131;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=146;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=141;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=148;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=155;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=183;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=197;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=212;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj=pfmj+3.8;
	}
	pfmj=250;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14050[pfmi]=pfmj;
		pfmj++;
	}
	//140/60
	pfmj=131;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=146;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj=pfmj-0.6;
	}
	pfmj=140;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=153;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=155;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=184;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=204;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=215;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj=pfmj+3.7;
	}
	pfmj=252;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14060[pfmi]=pfmj;
		pfmj++;
	}
	//140/70
	pfmj=131;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=146;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj=pfmj-0.9;
	}
	pfmj=137;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=153;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=157;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=185;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=208;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=221;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj=pfmj+4.4;
	}
	pfmj=265;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14070[pfmi]=pfmj;
		pfmj++;
	}
	//140/80
	pfmj=131;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=146;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj=pfmj-0.9;
	}
	pfmj=137;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=155;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=158;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=185;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=212;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj=pfmj+2.2;
	}
	pfmj=234;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj=pfmj+3.8;
	}
	pfmj=272;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14080[pfmi]=pfmj;
		pfmj++;
	}
	//140/90
	pfmj=131;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=146;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=141;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=159;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=158;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=186;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj=pfmj+3;
	}
	pfmj=216;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=236;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj=pfmj+3.8;
	}
	pfmj=274;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore14090[pfmi]=pfmj;
		pfmj++;
	}
	//150/0
	pfmj=150;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=165;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj=pfmj-1.7;
	}
	pfmj=148;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj=pfmj-1.9;
	}
	pfmj=129;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj=pfmj+3.7;
	}
	pfmj=166;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj=pfmj-2.6;
	}
	pfmj=140;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=151;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=158;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=172;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1500[pfmi]=pfmj;
		pfmj++;
	}
	//150/10
	pfmj=130;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=145;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=142;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj=pfmj-1.5;
	}
	pfmj=127;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=128;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=133;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=142;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=144;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=162;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15010[pfmi]=pfmj;
		pfmj++;
	}
	//150/20
	pfmj=130;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=145;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=142;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj=pfmj-1.5;
	}
	pfmj=127;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=136;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=141;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=156;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=166;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=176;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15020[pfmi]=pfmj;
		pfmj++;
	}
	//150/30
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=142;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj=pfmj-0.2;
	}
	pfmj=140;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=150;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=173;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=184;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=188;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=193;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15030[pfmi]=pfmj;
		pfmj++;
	}
	//150/40
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=141;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=145;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=156;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=175;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=190;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=195;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=200;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15040[pfmi]=pfmj;
		pfmj++;
	}
	//150/50
	pfmj=165;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=180;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj=pfmj-3.9;
	}
	pfmj=141;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=148;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=158;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj=pfmj+2;
	}
	pfmj=178;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=196;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=199;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=206;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15050[pfmi]=pfmj;
		pfmj++;
	}
	//150/60
	pfmj=170;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=185;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj=pfmj-4.5;
	}
	pfmj=140;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=153;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=160;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj=pfmj+2.4;
	}
	pfmj=184;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=202;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=206;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=211;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15060[pfmi]=pfmj;
		pfmj++;
	}
	//150/70
	pfmj=133;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=148;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=145;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=156;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=162;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj=pfmj+3.1;
	}
	pfmj=193;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=210;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=222;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=232;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15070[pfmi]=pfmj;
		pfmj++;
	}
	//150/80
	pfmj=133;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=148;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=150;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=160;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=167;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj=pfmj+3.2;
	}
	pfmj=199;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=218;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=231;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=244;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15080[pfmi]=pfmj;
		pfmj++;
	}
	//150/90
	pfmj=134;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=149;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=156;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=163;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=172;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj=pfmj+3.4;
	}
	pfmj=206;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=224;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=238;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=248;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore15090[pfmi]=pfmj;
		pfmj++;
	}
	//160/0
	pfmj=166;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=181;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=180;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj=pfmj-2.8;
	}
	pfmj=152;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=158;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj=pfmj-1.2;
	}
	pfmj=146;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=155;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=166;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=175;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1600[pfmi]=pfmj;
		pfmj++;
	}
	//160/10
	pfmj=129;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=144;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=150;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj=pfmj-2.7;
	}
	pfmj=123;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=132;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=127;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=134;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=147;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=162;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16010[pfmi]=pfmj;
		pfmj++;
	}
	//160/20
	pfmj=129;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=144;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=150;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj=pfmj-1;
	}
	pfmj=140;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=152;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=147;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=158;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=170;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=177;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16020[pfmi]=pfmj;
		pfmj++;
	}
	//160/30
	pfmj=128;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=143;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=144;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=148;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj=pfmj+1.7;
	}
	pfmj=165;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=164;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=174;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=183;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=188;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16030[pfmi]=pfmj;
		pfmj++;
	}
	//160/40
	pfmj=123;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=138;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=144;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=152;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=166;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=170;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=179;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=190;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=193;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16040[pfmi]=pfmj;
		pfmj++;
	}
	//160/50
	pfmj=175;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=190;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj=pfmj-4.5;
	}
	pfmj=145;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=152;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=166;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=177;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=182;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=196;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=200;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16050[pfmi]=pfmj;
		pfmj++;
	}
	//160/60
	pfmj=130;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=145;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=146;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=152;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=167;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj=pfmj+2.3;
	}
	pfmj=190;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=199;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=206;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=210;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16060[pfmi]=pfmj;
		pfmj++;
	}
	//160/70
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=155;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=152;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=170;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj=pfmj+3.1;
	}
	pfmj=201;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=208;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=216;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=222;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16070[pfmi]=pfmj;
		pfmj++;
	}
	//160/80
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=166;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj=pfmj-0.8;
	}
	pfmj=158;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj=pfmj+1.8;
	}
	pfmj=176;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj=pfmj+2.8;
	}
	pfmj=204;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=213;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=226;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=232;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16080[pfmi]=pfmj;
		pfmj++;
	}
	//160/90
	pfmj=127;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=142;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj=pfmj+2.9;
	}
	pfmj=171;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj=pfmj-1;
	}
	pfmj=161;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj=pfmj+2.1;
	}
	pfmj=182;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj=pfmj+2.7;
	}
	pfmj=209;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=220;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=231;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=238;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore16090[pfmi]=pfmj;
		pfmj++;
	}
	//170/0
	pfmj=153;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=168;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=164;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=173;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj=pfmj-3.4;
	}
	pfmj=139;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=142;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=151;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=157;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=171;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore1700[pfmi]=pfmj;
		pfmj++;
	}
	//170/10
	pfmj=153;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=168;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj=pfmj-3.4;
	}
	pfmj=134;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj=pfmj-0.4;
	}
	pfmj=130;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj=pfmj+0.2;
	}
	pfmj=132;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=136;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=142;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=146;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj=pfmj+1.6;
	}
	pfmj=162;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17010[pfmi]=pfmj;
		pfmj++;
	}
	//170/20
	pfmj=124;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=139;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj=pfmj-0.5;
	}
	pfmj=134;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=143;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj=pfmj-0.1;
	}
	pfmj=142;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=143;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=151;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=156;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=171;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17020[pfmi]=pfmj;
		pfmj++;
	}
	//170/30
	pfmj=123;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=138;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=135;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=150;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=164;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj=pfmj-0.8;
	}
	pfmj=156;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=168;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=174;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=186;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17030[pfmi]=pfmj;
		pfmj++;
	}
	//170/40
	pfmj=185;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=200;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj=pfmj-5.9;
	}
	pfmj=141;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=151;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=166;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj=pfmj-0.3;
	}
	pfmj=163;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=172;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=183;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=190;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17040[pfmi]=pfmj;
		pfmj++;
	}
	//170/50
	pfmj=195;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=210;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj=pfmj-6.3;
	}
	pfmj=147;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=152;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=167;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=168;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=175;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=183;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=193;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17050[pfmi]=pfmj;
		pfmj++;
	}
	//170/60
	pfmj=195;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=210;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj=pfmj-5.8;
	}
	pfmj=152;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj=pfmj+0.3;
	}
	pfmj=155;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=169;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj=pfmj+0.5;
	}
	pfmj=174;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=182;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=188;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=199;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17060[pfmi]=pfmj;
		pfmj++;
	}
	//170/70
	pfmj=133;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=148;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=159;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=165;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj=pfmj+1.1;
	}
	pfmj=176;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj=pfmj+0.4;
	}
	pfmj=180;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj=pfmj+0.8;
	}
	pfmj=188;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=195;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=205;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17070[pfmi]=pfmj;
		pfmj++;
	}
	//170/80
	pfmj=135;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=150;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=162;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=168;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj=pfmj+1.5;
	}
	pfmj=183;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj=pfmj+0.9;
	}
	pfmj=192;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj=pfmj+1.3;
	}
	pfmj=205;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj=pfmj+0;
	}
	pfmj=205;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj=pfmj+0.7;
	}
	pfmj=212;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17080[pfmi]=pfmj;
		pfmj++;
	}
	//170/90
	pfmj=138;
	for(pfmi=0;pfmi<=14;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj++;
	}
	pfmj=153;
	for(pfmi=15;pfmi<=24;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj=pfmj+1.2;
	}
	pfmj=165;
	for(pfmi=25;pfmi<=34;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=171;
	for(pfmi=35;pfmi<=44;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj=pfmj+1.9;
	}
	pfmj=190;
	for(pfmi=45;pfmi<=54;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj=pfmj+1;
	}
	pfmj=200;
	for(pfmi=55;pfmi<=64;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj=pfmj+1.4;
	}
	pfmj=214;
	for(pfmi=65;pfmi<=74;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj=pfmj+0.1;
	}
	pfmj=215;
	for(pfmi=75;pfmi<=84;pfmi++)
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj=pfmj+0.6;
	}
	pfmj=221;
	for(pfmi=85;pfmi<=284;pfmi++)//285
	{
		charPerformancescore17090[pfmi]=pfmj;
		pfmj++;
	}
	
}

/************************************************************************************
函数名	：InitDEG()
创建日期：19/4/2001
作者	：
功能	：初始化控制面板参数
备注	；有待补充
***********************************************************************************/
void CDecisionMakingx::InitDEG(DEGame DEG)
{
	//把控制信息传给决策类
	dmDEG = DEG;
}
//决策入口
/************************************************************************************
函数名	：Start(RobotInfor	dmRobot[7],DEGame dmDEG)
创建日期：19/4/2001
作者	：
功能	：决策程序入口  <3>
***********************************************************************************/
void CDecisionMakingx::Startx(RobotInford dmRobot[11],RobotInford OppRobot[11])
{	
	//敌方守门员位置初始化
	OpponentGoalKeeper.x = 150;
	OpponentGoalKeeper.y = 0;
	//把视觉数据传到决策类,转换坐标原点
	for(int i=0;i<11;i++)
	{
		Robot[i+1].x = dmRobot[i].x;
		Robot[i+1].y = walltop-dmRobot[i].y;
		Robot[i+1].theta = dmRobot[i].theta*Pi/180;
		OpponentRobot[i+1].x = OppRobot[i].x;
		OpponentRobot[i+1].y = walltop-OppRobot[i].y;
		//判断敌方守门员并记录其位置
		if(OpponentRobot[i+1].x>205&&OpponentRobot[i+1].x<225&&OpponentRobot[i+1].y<115&&OpponentRobot[i+1].y>65)
		{
			OpponentGoalKeeper.x = OpponentRobot[i+1].x;
			OpponentGoalKeeper.y = OpponentRobot[i+1].y;
		}
	}
	
	//左右半场转换（经过下面的坐标转换，即使是在右半场也可以按左半场制定的策略来比赛）
	//之后制定的策略默认是按左半场来比赛
	if(dmDEG.DEGameGround == RightArea)	
	{
		for(int i=1; i<=11; i++)
		{
			Robot[i].x = wallright - Robot[i].x;
			Robot[i].y = walltop - Robot[i].y;
			Robot[i].theta = Robot[i].theta + Pi;
			if(Robot[i].theta > 2*Pi) Robot[i].theta -= 2*Pi;
			OpponentRobot[i].x = wallright - OpponentRobot[i].x;
			OpponentRobot[i].y = walltop - OpponentRobot[i].y;
			if(OpponentRobot[i+1].x>205&&OpponentRobot[i+1].x<225&&OpponentRobot[i+1].y<115&&OpponentRobot[i+1].y>65)
			{
				OpponentGoalKeeper.x = OpponentRobot[i+1].x;
				OpponentGoalKeeper.y = OpponentRobot[i+1].y;
			}
		}
	}

	//机器人个数设定
	ROBOTAMOUNT = 5;
	
	/////////////////大禁区	
	//判断有多少车在大禁区
	int count=0;
	for(int i=1;i<=ROBOTAMOUNT;i++)
	{		
		if(Robot[i].x<30&&Robot[i].y<125&&Robot[i].y>55)
			count += 1;
	}
	if (count>3)//4、5
		defendmount = 2;
	else if(count>2)//3
		defendmount = 1;
	else
		defendmount=0;
	
	if(defendmount==2)//大禁区范围内小车数量超标
	{
		iWarningFlag--;  //设置100采用递减用于缓冲，若车在大禁区范围内待了5s以上则认为处于大禁区
		if(iWarningFlag<0)
			iWarningFlag = 0;
	}
	else
		iWarningFlag = 100;
	
	////////////////小禁区，用于后卫函数中
    int count2=0;
	for(int i=1;i<=ROBOTAMOUNT;i++)
	{
		if(Robot[i].x<15 && Robot[i].y<115 && Robot[i].y>65)
			count2 += 1;
	}
	//4、5
	if (count2>3)
		ForbinCount = 2;
	//3
	else if(count2>2)
		ForbinCount = 1;
	//0、1、2
	else
		ForbinCount=0;
	
	if(ForbinCount==1)//3
	{
		iWarningFlag2--;
		if(iWarningFlag2<0)
			iWarningFlag2 = 0;
	}
	else
		iWarningFlag2 = 100;
	
	///////////////////rect[10,125,30,55]，用于后卫函数中
    int count3;
    count3=0;
	for(int i=1;i<ROBOTAMOUNT;i++)
	{		
		if(Robot[i].x<30&&Robot[i].x>10&&Robot[i].y<125&&Robot[i].y>55)
			count3 += 1;
	}
	if(count3<2)//1
	{
		charrobot=0;
	}
	else//>1
	{
		charrobot=1;
	}
	//////////////////////////////////////////////////////
	if(m_decisionparamter.nReset)
		RobotReturn2Pt();//归位函数
	else
		MiroSot_DecisionMaking();//比赛入口
	return;
}

/************************************************************************************
函数名	：MiroSot_DecisionMaking()
创建日期：19/4/2001
作者	：
功能	：MIROSOT比赛入口  <4>
备注：程序中出现的角度基本上是弧度值
***********************************************************************************/
void CDecisionMakingx::MiroSot_DecisionMaking()
{
	int areaNo;
	
	preProcess14();//信息预处理，用数组oldBallPt（副本：oldBallPtv，记录更多点）记录球的轨迹，用数组oldRobot记录机器人位置
	
	areaNo = GetAreaNo(ball);//分区，并得到球所在的区域号码（看球落在哪个区块上，采用先粗分后细分的方法）
	
	//得到使用的车号及其对应的角色号
	taskDecompose(areaNo);//根据球的位置把任务分解各个子任务(判断是不是开球状态)得到队形号dmformNo
	formInterpret(dmformNo);//队形解释(根据队形号得到所需角色号，结果按重要性排序存到数组currentForm中）
	charAllot();//角色分配，得到完成队形应该所需要的车号数组currentOrder
	robotManager();//机器人管理，将车号与角色号对应起来得到数组currentResult
    
	bestManager();//优化分配，优化机器人管理(固化后卫)
	
	actProcess();//动作执行，更新小车轮速值以传回FIRADlg.cpp
	
	return;
}
//功能函数
//信息预处理
void CDecisionMakingx::preProcess()
{
	
	int i;
	static int ii=0;
	ii++;
	for(i=1;i<=11;i++)
	{
		if(Robot[i].x == 0 && Robot[i].y == 180.0)
			Robot[i] = oldRobot[i];
	}
	ball.x = Robot[11].x;
	ball.y = Robot[11].y;
	
	if(ii > 7)ii = 7;
	//记录球的信息
	if(ii == 1)
	{
		for(i=0; i<7; i++)    // ???? palce where
		{
			oldBallPt[i].x = ball.x;
			oldBallPt[i].y = ball.y;
		}
	}
	else
	{
		for(i=0; i<6; i++)    // ???? palce where
		{
			oldBallPt[i].x = oldBallPt[i+1].x;
			oldBallPt[i].y = oldBallPt[i+1].y;
		}
		oldBallPt[i].x = ball.x;
		oldBallPt[i].y = ball.y;
	}
	for(i=1;i<=11;i++)
	{
		oldRobot[i] = Robot[i];
	}
	forcastball(oldBallPt,&ballCharacter);	
    //	            ^           ^
	////记录球在连续时刻的位置///      /////////////////////////////////////////////////////
}

//一些参数：Robot是经Startx转换后的所有机器人位姿信息：数组号是按车号排序
//         ball是球的位置
void CDecisionMakingx::preProcess14()
{
	z_time--;
	if (z_time < 0)
	{
		z_time = 0;
	}

	int i;
	static int ii=0;
	ii++;
	//1~5代表我方车，11代表球
	for(i=1;i<=11;i++)   //防止丢帧等识别错误
	{
		if(Robot[i].x == 0 && Robot[i].y == 180.0)
			Robot[i] = oldRobot[i];
	}
	ball.x = Robot[11].x;
	ball.y = Robot[11].y;
	
	if(ii > 7)ii = 7;
	//记录球的信息
	if(ii == 1)
	{
		for(i=0; i<7; i++)    // ???? palce where
		{
			oldBallPt[i].x = ball.x;
			oldBallPt[i].y = ball.y;
		}
		///////////////////value ball speed///////////////
		for(i=0;i<14;i++)
		{
			oldBallPtv[i].x = ball.x;
			oldBallPtv[i].y = ball.y;
		}
		////////////////////////////////
	}
	else
	{
		for(i=0; i<6; i++)    // ???? palce where
		{
			oldBallPt[i].x = oldBallPt[i+1].x;
			oldBallPt[i].y = oldBallPt[i+1].y;
		}
		oldBallPt[i].x = ball.x;
		oldBallPt[i].y = ball.y;
		///////////value ball speed//////
		for(i=0;i<13;i++)
		{
			oldBallPtv[i].x = oldBallPtv[i+1].x;
			oldBallPtv[i].y = oldBallPtv[i+1].y;
		}
		oldBallPtv[i].x = ball.x;//存储此帧最新的球的位置信息
		oldBallPtv[i].y = ball.y;
		/////////////////////////////////
	}
	for(i=1;i<=11;i++)
	{
		oldRobot[i] = Robot[i];//留下此帧的机器人分布
	}
	forcastball14(oldBallPtv,&ballCharacter);//预测球的位置和速度，结果存在ballCharacter中
    //forcastball_14(oldBallPtv,&ballCharacter);
	
	////////////////////////////////////////////////////////////////////////
}
//预测球的位置和速度，结果存在pBall中
int CDecisionMakingx::forcastball14(dbPOINT *pPoint,FORCASTBALL *pBall)//pBall中存储的都是后几帧(单帧时间太短，参数基本没变，无意义)的预测结果
{
	double	aver_x,  aver_y;
	double  aver_xy, aver_xx, aver_yy;
    dbPOINT point1,point2;
	Formulation formu1,formu2;
	aver_x = 0; aver_y = 0; aver_xy = 0; aver_xx = 0; aver_yy = 0;
	
	for(int i=0; i<14; i++)
	{
		aver_x	+= oldBallPtv[i].x;
		aver_y	+= oldBallPtv[i].y;
		aver_xy += oldBallPtv[i].x * oldBallPtv[i].y;
		aver_xx += oldBallPtv[i].x * oldBallPtv[i].x;
		aver_yy += oldBallPtv[i].y * oldBallPtv[i].y;
	}
    
	aver_x = aver_x / 14;    aver_y = aver_y / 14;
	aver_xy = aver_xy / 14;	aver_xx = aver_xx / 14;   aver_yy = aver_yy / 14;
	
	double tempx, tempy;
	tempx = aver_xx - aver_x * aver_x;//x几何平均与算数平均的平方差
	tempy = aver_yy - aver_y * aver_y;

	
								/*   
									 pBall->velocity = (double(82.0)/double(51.0))*(cn_2PointsDist(oldBallPtv[4],oldBallPtv[6])+
									 cn_2PointsDist(oldBallPtv[3],oldBallPtv[5])+
									 cn_2PointsDist(oldBallPtv[2],oldBallPtv[4])+
									 cn_2PointsDist(oldBallPtv[1],oldBallPtv[3])+
									 cn_2PointsDist(oldBallPtv[5],oldBallPtv[7])+
									 cn_2PointsDist(oldBallPtv[7],oldBallPtv[9])+
									 cn_2PointsDist(oldBallPtv[9],oldBallPtv[11])+
									 cn_2PointsDist(oldBallPtv[11],oldBallPtv[13])+
									 cn_2PointsDist(oldBallPtv[6],oldBallPtv[8])+
									 cn_2PointsDist(oldBallPtv[8],oldBallPtv[10])+
									 cn_2PointsDist(oldBallPtv[10],oldBallPtv[12]))/22;   
								*/
	
	pBall->velocity = (cn_2PointsDist(oldBallPtv[4],oldBallPtv[6])+
					   cn_2PointsDist(oldBallPtv[3],oldBallPtv[5])+
					   cn_2PointsDist(oldBallPtv[2],oldBallPtv[4])+
				   	   cn_2PointsDist(oldBallPtv[1],oldBallPtv[3])+
					   cn_2PointsDist(oldBallPtv[5],oldBallPtv[7])+
					   cn_2PointsDist(oldBallPtv[7],oldBallPtv[9])+
					   cn_2PointsDist(oldBallPtv[9],oldBallPtv[11])+
					   cn_2PointsDist(oldBallPtv[11],oldBallPtv[13])+
					   cn_2PointsDist(oldBallPtv[6],oldBallPtv[8])+
					   cn_2PointsDist(oldBallPtv[8],oldBallPtv[10])+
					   cn_2PointsDist(oldBallPtv[10],oldBallPtv[12]))/22;
				 //得到的是球每帧的速度(计算结果是22帧时间间隔的平均速度)
	             //由于时间间隔很小，很接近下一组帧的速度，所以用来预测球的速度
				 //速度单位：位移/帧
	
	
	//vv=pBall->velocity;
	if(tempx == 0 && tempy == 0) 
	{
		pBall->Formu.a = 0.0;
		pBall->Formu.b = 0.0;
		pBall->Formu.c = 0.0;
		return 1;
	}
	else if (tempx == 0 && tempy != 0)
	{
		pBall->Formu.a = -1;
		pBall->Formu.b = 0;
		pBall->Formu.c = oldBallPtv[13].x;
	}
	else    //回归方程，用回归曲线拟合轨迹
	{
		pBall->Formu.b = -1;
		pBall->Formu.a = (aver_xy - aver_x * aver_y) / tempx;//线性回归系数b
		pBall->Formu.c = aver_y - pBall->Formu.a * aver_x;   //线性回归系数a
	}

	//求过一点垂直于一条直线的方程和交点，结果分别存到formu1和point1
	cn_PointPerpendLine(*(pPoint+14-1), &(pBall->Formu),&formu1,&point1);
	//求过一点垂直于一条直线的方程和交点，结果分别存到formu2和point2
	cn_PointPerpendLine(*(pPoint), &(pBall->Formu),&formu2,&point2);
    pBall->angle = cn_LineAngle(point2, point1);
	
	//下一组帧的预期位置
	double dx = oldBallPtv[13].x - oldBallPtv[0].x;  //oldBallPt[13].x - oldBallPt[0].x
	double dy = oldBallPtv[13].y - oldBallPtv[0].y;  //oldBallPt[13].y - oldBallPt[0].y
	pBall->proBall.x = oldBallPtv[13].x + dx;
	pBall->proBall.y = oldBallPtv[13].y + dy;
	//pBall->proBall = getValLine('x', pBall->proBall.x, &pBall->Formu);
	//pBall->proBall = getValLine('y', pBall->proBall.y, &pBall->Formu);

    return 1;
	
}
//下面是几个长预测功能函数
int CDecisionMakingx::forcastball_long(FORCASTBALL* pBall)//需要ballCharacter<需要先运行preProcess14、forcastball14>
{
	dbPOINT pro_ball;
	Formulation pro_line;
	pro_line = ballCharacter.Formu;
	double pro_v;
	pro_v = ballCharacter.velocity*0.8;
	double pro_angle;
	pro_angle = cn_AngleTrim2PI(ballCharacter.angle);
	int pro_time_zhen;
	//double pro_weiyi;
	//pro_weiyi = 50;
	pro_time_zhen = 120; //90帧约等于1s //(int)pro_weiyi / pro_v;
	pro_ball = getValLine('x', ball.x + pro_v * cos(pro_angle) * pro_time_zhen, &pro_line);
	if (pro_ball.x < 0)
	{
		pro_ball.x = -pro_ball.x;
	}
	if (pro_ball.x > 220)
	{
		pro_ball.x = 440 - pro_ball.x;
	}
	if (pro_ball.y < 0)
	{
		pro_ball.y = -pro_ball.y;
	}
	if (pro_ball.y > 180)
	{
		pro_ball.y = 360 - pro_ball.y;
	}
	if (pro_ball.x < 7)
	{
		pro_ball.x = 7;
	}
	if (pro_ball.x > 213)
	{
		pro_ball.x = 213;
	}
	if (pro_ball.y < 7)
	{
		pro_ball.y = 7;
	}
	if (pro_ball.y > 173)
	{
		pro_ball.y = 173;
	}
	pBall->angle = pro_angle;
	pBall->Formu = pro_line;
	pBall->proBall = pro_ball;
	pBall->velocity = pro_v;
	return 1;
}
int CDecisionMakingx::forcastball_long(FORCASTBALL* pBall, char mode, int time)
{
	dbPOINT pro_ball;
	Formulation pro_line;
	pro_line = ballCharacter.Formu;
	double pro_v;
	pro_v = ballCharacter.velocity * 0.8;
	double pro_angle;
	pro_angle = cn_AngleTrim2PI(ballCharacter.angle);
	int pro_time_zhen = 90;
	if (mode == 'z')
	{
		pro_time_zhen = time;
	}
	if (mode == 's')
	{
		pro_time_zhen = 90*time; //90是帧与秒的转换系数，曝光10000时1s约100帧，曝光13000时1s约77帧
	}
	pro_ball = getValLine('x', ball.x + pro_v * cos(pro_angle) * pro_time_zhen, &pro_line);
	if (pro_ball.x < 0)
	{
		pro_ball.x = -pro_ball.x;
	}
	if (pro_ball.x > 220)
	{
		pro_ball.x = 440 - pro_ball.x;
	}
	if (pro_ball.y < 0)
	{
		pro_ball.y = -pro_ball.y;
	}
	if (pro_ball.y > 180)
	{
		pro_ball.y = 360 - pro_ball.y;
	}
	if (pro_ball.x < 7)
	{
		pro_ball.x = 7;
	}
	if (pro_ball.x > 213)
	{
		pro_ball.x = 213;
	}
	if (pro_ball.y < 7)
	{
		pro_ball.y = 7;
	}
	if (pro_ball.y > 173)
	{
		pro_ball.y = 173;
	}
	pBall->angle = pro_angle;
	pBall->Formu = pro_line;
	pBall->proBall = pro_ball;
	pBall->velocity = pro_v;
	return 1;
}
int CDecisionMakingx::forcastball_long2(FORCASTBALL* pBall, char mode, int time, std::vector<dbPOINT> *p)//p加了想不到怎么玩，自个儿去尝试啊
{
	int pro_dirchange = -1;//默认预测位置方向不变
	int maybenum = P_line.size();
	for (int i = 0; i < maybenum; i++)
	{
		pro_Pwall[i] = P_line.at(i);//数据先备份
	}
	//---销毁
	P_line.clear();
	std::vector<dbPOINT>().swap(P_line);
	//---

	dbPOINT pro_ball, pro_wall;
	int pro_Pwallnum = 0;
	int jiaocuoFlag = 0;//决定碰撞点顺序

	//std::vector<dbPOINT>::iterator it = p->begin();

	Formulation pro_line;
	pro_line = ballCharacter.Formu;
	double pro_v;
	pro_v = ballCharacter.velocity * 0.85;
	double pro_angle;
	pro_angle = cn_AngleTrim2PI(ballCharacter.angle);
	int pro_time_zhen = 90;
	if (mode == 'z')
	{
		pro_time_zhen = time;
	}
	if (mode == 's')
	{
		pro_time_zhen = 90 * time; //90是帧与秒的转换系数，曝光10000时1s约100帧，曝光13000时1s约77帧
	}
	pro_ball = getValLine('x', ball.x + pro_v * cos(pro_angle) * pro_time_zhen, &pro_line);

	//碰撞处理
	if (pro_ball.x < 0+2.5)
	{
		pro_ball.x = -pro_ball.x+5;
		pro_Pwallnum++;
		pro_dirchange = -pro_dirchange;
		//---碰撞点记录-刷新
		pro_wall.x = 2.5;
		if (cos(pro_angle) == 0)//虽然不可能，单纯避免出错
		{
			pro_wall.y = ball.y;
		}
		else
		{
			pro_wall.y = ball.y - (ball.x-2.5) * tan(pro_angle);
		}
		jiaocuoFlag = 0;
		if (pro_wall.y > 180-2.5)
		{
			pro_wall.y = 360 - pro_wall.y-5;
			jiaocuoFlag = 1;
		}
		if (pro_wall.y < 0+2.5)
		{
			pro_wall.y = -pro_wall.y+5;
			jiaocuoFlag = 1;
		}
		if (jiaocuoFlag == 0)
		{
			pro_Pwall[knock_num + 0] = pro_wall;//pro_Pwallnum - 1
		}
		else
		{
			pro_Pwall[knock_num + 1] = pro_wall;//pro_Pwallnum
		}
	}
	if (pro_ball.x > 220-2.5)
	{
		pro_ball.x = 440 - pro_ball.x-5;
		pro_Pwallnum++;
		pro_dirchange = -pro_dirchange;
		//---碰撞点记录-刷新
		pro_wall.x = 217.5;
		if (cos(pro_angle) == 0)
		{
			pro_wall.y = ball.y;
		}
		else
		{
			pro_wall.y = ball.y + (220-ball.x-2.5) * tan(pro_angle);
		}
		jiaocuoFlag = 0;
		if (pro_wall.y > 180-2.5)
		{
			pro_wall.y = 360 - pro_wall.y-5;
			jiaocuoFlag = 1;
		}
		if (pro_wall.y < 0+2.5)
		{
			pro_wall.y = -pro_wall.y+5;
			jiaocuoFlag = 1;
		}
		if (jiaocuoFlag == 0)
		{
			pro_Pwall[knock_num + 0] = pro_wall;
		}
		else
		{
			pro_Pwall[knock_num + 1] = pro_wall;
		}
	}
	if (pro_ball.y < 0+2.5)
	{
		pro_ball.y = -pro_ball.y+5;
		pro_Pwallnum++;
		//---碰撞点记录-刷新
		pro_wall.y = 2.5;
		if (sin(pro_angle) == 0)
		{
			pro_wall.x = ball.x;
		}
		else
		{
			pro_wall.x = ball.x - (ball.y-2.5) / tan(pro_angle);
		}
		jiaocuoFlag = 0;
		if (pro_wall.x > 220-2.5)
		{
			pro_wall.x = 440 - pro_wall.x-5;
			jiaocuoFlag = 1;
		}
		if (pro_wall.x < 0+2.5)
		{
			pro_wall.x = -pro_wall.x+5;
			jiaocuoFlag = 1;
		}
		if (jiaocuoFlag == 0)
		{
			pro_Pwall[knock_num + 0] = pro_wall;
		}
		else
		{
			pro_Pwall[knock_num + 1] = pro_wall;
		}
	}
	if (pro_ball.y > 180-2.5)
	{
		pro_ball.y = 360 - pro_ball.y-5;
		pro_Pwallnum++;
		//---碰撞点记录-刷新
		pro_wall.y = 177.5;
		if (sin(pro_angle) == 0)
		{
			pro_wall.x = ball.x;
		}
		else
		{
			pro_wall.x = ball.x + (180-ball.y-2.5) / tan(pro_angle);
		}
		jiaocuoFlag = 0;
		if (pro_wall.x > 220-2.5)
		{
			pro_wall.x = 440 - pro_wall.x-5;
			jiaocuoFlag = 1;
		}
		if (pro_wall.x < 0+2.5)
		{
			pro_wall.x = -pro_wall.x+5;
			jiaocuoFlag = 1;
		}
		if (jiaocuoFlag == 0)
		{
			pro_Pwall[knock_num + 0] = pro_wall;
		}
		else
		{
			pro_Pwall[knock_num + 1] = pro_wall;
		}
	}

	//边界处理
	if (pro_ball.x < 8.0)
	{
		pro_ball.x = 8.0;
	}
	if (pro_ball.x > 212.0)
	{
		pro_ball.x = 212.0;
	}
	if (pro_ball.y < 8.0)
	{
		pro_ball.y = 8.0;
	}
	if (pro_ball.y > 172.0)
	{
		pro_ball.y = 172.0;
	}

	pBall->angle = pro_angle;
	pBall->Formu = pro_line;
	pBall->proBall = pro_ball;
	pBall->velocity = pro_v;


	//重构
	for (int i = 0; i < pro_Pwallnum + knock_num; i++)
	{
		P_line.push_back(pro_Pwall[i]);
	}

	return pro_dirchange;
}
//给定两个点使用一阶贝塞尔曲线拟合小车轨迹
std::vector<dbPOINT> CDecisionMakingx::bezier1(dbPOINT p0, dbPOINT p1, int num)
{
	std::vector<dbPOINT> B;
	double delta = 1.0 / double(num);
	double f1, f2;
	for (double t = 0; t <= 1; t += delta)
	{
		f1 = (1.0 - t);
		f2 = t;
		B.push_back({ f1 * p0.x + f2 * p1.x, f1 * p0.y + f2 * p1.y });
	}
	return B;
}
//给定三个点使用二阶贝塞尔曲线拟合小车轨迹
std::vector<dbPOINT> CDecisionMakingx::bezier2(dbPOINT p0, dbPOINT p1, dbPOINT p2, int num)
{
	std::vector<dbPOINT> B;
	double delta = 1.0 / double(num);
	double f1, f2, f3;
	for (double t = 0; t <= 1; t += delta)
	{
		f1 = (1.0 - t) * (1.0 - t);
		f2 = 2.0 * t * (1.0 - t);
		f3 = t * t;
		B.push_back({ f1 * p0.x + f2 * p1.x + f3 * p2.x, f1 * p0.y + f2 * p1.y + f3 * p2.y });
	}
	return B;
}
//给定四个点使用三阶贝塞尔曲线拟合小车轨迹
std::vector<dbPOINT> CDecisionMakingx::bezier3(dbPOINT p0, dbPOINT p1, dbPOINT p2, dbPOINT p3, int num)
{
	std::vector<dbPOINT> B;
	double delta = 1.0 / double(num);
	double f1, f2, f3, f4;
	for (double t = 0; t <= 1; t += delta)
	{
		f1 = (1.0 - t) * (1.0 - t) * (1.0 - t);
		f2 = 3.0 * t * (1.0 - t) * (1.0 - t);
		f3 = 3.0 * t * t * (1.0 - t);
		f4 = t * t * t;
		B.push_back({ f1 * p0.x + f2 * p1.x + f3 * p2.x + f4 * p3.x, f1 * p0.y + f2 * p1.y + f3 * p2.y + f4 * p3.y});
	}
	return B;
}
//根据容器成员个数调用对应函数，更高阶一般用不到，需要自己去加
std::vector<dbPOINT> CDecisionMakingx::bezier(dbPOINT p0, std::vector<dbPOINT>* p, dbPOINT p1, int num)
{
	std::vector<dbPOINT> B;
	int point_num = p->size();
	std::vector<dbPOINT>::iterator it = p->begin();
	switch (point_num)
	{
	case 0:
	{
		B = bezier1(p0, p1, num);
	}
		break;
	case 1:
	{
		B = bezier2(p0, *it, p1, num);
	}
		break;
	case 2:
	{
		B = bezier3(p0, *it, *(it + 1), p1, num);
	}
		break;
	default:
	{
		B = bezier1(p0, p1, num);
	}
		break;
	}

	return B;
}


/***********************************
注释目的：测试函数有无用到
注释时间：2021-8-7
void CDecisionMakingx::preProcesszq()
{
	int i;
	static int ii=0;
	ii++;
	for(i=1;i<=11;i++)
	{
		if(Robot[i].x == 0 && Robot[i].y == 180.0)
			Robot[i] = oldRobot[i];
	}
	ball.x = Robot[11].x;
	ball.y = Robot[11].y;

	if(ii > 7)ii = 7;
	//记录球的信息
	if(ii == 1)
	{
		for(i=0; i<7; i++)    // ???? palce where
		{
			oldBallPt[i].x = ball.x;
			oldBallPt[i].y = ball.y;
		}
		///////////////////value ball speed///////////////
		for(i=0;i<14;i++)
		{
			oldBallPtv[i].x = ball.x;
			oldBallPtv[i].y = ball.y;
		}
		////////////////////////////////
		for(i=0;i<20;i++)
		{
			oldBallPzq[i].x = ball.x;
			oldBallPzq[i].y = ball.y;
		}
	}
	else
	{
		for(i=0; i<6; i++)    // ???? palce where
		{
			oldBallPt[i].x = oldBallPt[i+1].x;
			oldBallPt[i].y = oldBallPt[i+1].y;
		}
		oldBallPt[i].x = ball.x;
		oldBallPt[i].y = ball.y;
		///////////value ball speed//////
		for(i=0;i<13;i++)
		{
			oldBallPtv[i].x = oldBallPtv[i+1].x;
			oldBallPtv[i].y = oldBallPtv[i+1].y;
		}
		oldBallPtv[i].x = ball.x;
		oldBallPtv[i].y = ball.y;
		/////////////////////////////////
		for(i=0;i<19;i++)
		{
			oldBallPzq[i].x = oldBallPzq[i+1].x;
			oldBallPzq[i].y = oldBallPzq[i+1].y;
		}
		oldBallPzq[i].x = ball.x;
		oldBallPzq[i].y = ball.y;
	}
	for(i=1;i<=11;i++)
	{
		oldRobot[i] = Robot[i];
	}
	forcaseball_zq(oldBallPzq,&ballCharacter);
	//forcastball_zq(oldBallPtv,&ballCharacter);
}
**********************************/
/***************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::forcastball_14(dbPOINT *pPoint, FORCASTBALL *pBall)
{
	///////////带有检测突变点的预测球的信息///////////////////////
	
    double	aver_x,  aver_y;
	double  aver_xy, aver_xx;
    dbPOINT point1,point2;
	Formulation formu1,formu2;
	aver_x=0; aver_y=0;aver_xy=0;aver_xx=0;
	///////检测突变点/////////////////////////////////////////
	int j,k=12;
	double distmax=0,dist1=0;
	Formulation  formu0;
	formu0.a=oldBallPtv[0].y-oldBallPtv[13].y;
	formu0.b=oldBallPtv[13].x-oldBallPtv[0].x;
	formu0.c=oldBallPtv[0].x*oldBallPtv[13].y-oldBallPtv[0].y*oldBallPtv[13].x;
	
    distmax=cn_PointLineDist(oldBallPtv[1],&formu0);
	for(j=2;j<13;j++)
	{
		dist1=cn_PointLineDist(oldBallPtv[j],&formu0);
		if(dist1>=distmax)
		{
			k=j;
			distmax=dist1;
		}
	}
	////////////////////////////////////////////////////////////
	if(k>=10)
	{
		for(int i=0; i<13; i++)
		{
			aver_x	+= oldBallPtv[i].x;
			aver_y	+= oldBallPtv[i].y;
			aver_xy += oldBallPtv[i].x*oldBallPtv[i].y;
			aver_xx	+= oldBallPtv[i].x*oldBallPtv[i].x;
		}
		
		aver_x = aver_x/13;   aver_y = aver_y/13;
		aver_xy = aver_xy/13; aver_xx = aver_xx/13;
		
		double temp;
		temp = aver_xx - aver_x * aver_x;
		pBall->velocity = (cn_2PointsDist(oldBallPtv[4],oldBallPtv[6])+
			cn_2PointsDist(oldBallPtv[3],oldBallPtv[5])+
			cn_2PointsDist(oldBallPtv[2],oldBallPtv[4])+
			cn_2PointsDist(oldBallPtv[1],oldBallPtv[3])+
			cn_2PointsDist(oldBallPtv[5],oldBallPtv[7])+
			cn_2PointsDist(oldBallPtv[7],oldBallPtv[9])+
			cn_2PointsDist(oldBallPtv[9],oldBallPtv[11])+
			cn_2PointsDist(oldBallPtv[11],oldBallPtv[13])+
			cn_2PointsDist(oldBallPtv[6],oldBallPtv[8])+
			cn_2PointsDist(oldBallPtv[8],oldBallPtv[10])+
			cn_2PointsDist(oldBallPtv[10],oldBallPtv[12]))/22;
		
		if(temp == 0) 
		{
			pBall->Formu.a = 0.0;
			pBall->Formu.b = 0.0;
			pBall->Formu.c = 0.0;
			return 1;
		}
		pBall->Formu.a = (aver_xy - aver_x * aver_y)/temp;
		pBall->Formu.c = aver_y - pBall->Formu.a * aver_x;
		pBall->Formu.b = -1;
		//过一点垂直于一条直线的方程和交点
		cn_PointPerpendLine(*(pPoint+m_decisionparamter.numPara-1), &(pBall->Formu),&formu1,&point1);
		//过一点垂直于一条直线的方程和交点
		cn_PointPerpendLine(*(pPoint), &(pBall->Formu),&formu2,&point2);
		pBall->angle = cn_LineAngle(point2, point1);
		
		double dx = oldBallPt[13].x - oldBallPt[0].x;
		double dy = oldBallPt[13].y - oldBallPt[0].y;
		pBall->proBall.x = oldBallPtv[13].x + dx;
		pBall->proBall.y = oldBallPtv[13].y + dy;
	}
	else
	{
        for(int i=k; i<13; i++)
		{
			aver_x	+= oldBallPtv[i].x;
			aver_y	+= oldBallPtv[i].y;
			aver_xy += oldBallPtv[i].x*oldBallPtv[i].y;
			aver_xx	+= oldBallPtv[i].x*oldBallPtv[i].x;
		}
		
		aver_x = aver_x/(13-k);   aver_y = aver_y/(13-k);
		aver_xy = aver_xy/(13-k); aver_xx = aver_xx/(13-k);
		
		double temp;
		temp = aver_xx - aver_x * aver_x;
        
		int m=0;
		double num;
		for(k;k<=12;k++)
		{
			num=cn_2PointsDist(oldBallPtv[k-1],oldBallPtv[k+1]);
			m++;
		}
        pBall->velocity =num/(2*m);
		//pBall->velocity = (cn_2PointsDist(oldBallPtv[4],oldBallPtv[6])+
		//cn_2PointsDist(oldBallPtv[3],oldBallPtv[5])+
		//cn_2PointsDist(oldBallPtv[2],oldBallPtv[4])+
		//cn_2PointsDist(oldBallPtv[1],oldBallPtv[3])+
		//cn_2PointsDist(oldBallPtv[5],oldBallPtv[7])+
		//cn_2PointsDist(oldBallPtv[7],oldBallPtv[9])+
		//cn_2PointsDist(oldBallPtv[9],oldBallPtv[11])+
		//cn_2PointsDist(oldBallPtv[11],oldBallPtv[13])+
		//cn_2PointsDist(oldBallPtv[6],oldBallPtv[8])+
		//cn_2PointsDist(oldBallPtv[8],oldBallPtv[10])+
		//cn_2PointsDist(oldBallPtv[10],oldBallPtv[12]))/22;
		
		if(temp == 0) 
		{
			pBall->Formu.a = 0.0;
			pBall->Formu.b = 0.0;
			pBall->Formu.c = 0.0;
			return 1;
		}
		pBall->Formu.a = (aver_xy - aver_x * aver_y)/temp;
		pBall->Formu.c = aver_y - pBall->Formu.a * aver_x;
		pBall->Formu.b = -1;
		//过一点垂直于一条直线的方程和交点
		cn_PointPerpendLine(*(pPoint+m_decisionparamter.numPara-1), &(pBall->Formu),&formu1,&point1);
		//过一点垂直于一条直线的方程和交点
		cn_PointPerpendLine(*(pPoint+k), &(pBall->Formu),&formu2,&point2);
		pBall->angle = cn_LineAngle(point2, point1);
		
		double dx = (oldBallPt[13].x - oldBallPt[k].x)*13/(13-k);
		double dy = (oldBallPt[13].y - oldBallPt[k].y)*13/(13-k);
		pBall->proBall.x = oldBallPtv[13].x + dx;
		pBall->proBall.y = oldBallPtv[13].y + dy;
	}
    return 1;
}
**************************************/
/**************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::forcaseball_zq(dbPOINT *pPoint, FORCASTBALL *pBall)
{
	//根据轮速确定采用的堆栈里数据的个数 
	static double s=0;
	int z=20;
	if(s<=0.5)
		z=20;
	else if(s<=0.8)
		z=14;
	else if(s<=1.4)
		z=8;
	else 
		z=4;
	//z须偶数
    //预测
    double	aver_x,  aver_y,alls=0;
	double  aver_xy, aver_xx;
    dbPOINT point1,point2;
	Formulation formu1,formu2;
    BallInformation		newBallPzq[20];
	aver_x=0; aver_y=0;aver_xy=0;aver_xx=0;
	for(int i=(20-z), k=0; i<20&&k<20; i++,k++)
	{
		newBallPzq[k].x=oldBallPtv[i].x;
        newBallPzq[k].y=oldBallPtv[i].y;
	}
	
	for(int i=0; i<z; i++)
	{
		aver_x	+= newBallPzq[i].x;
		aver_y	+= newBallPzq[i].y;
		aver_xy += newBallPzq[i].x*newBallPzq[i].y;
		aver_xx	+= newBallPzq[i].x*newBallPzq[i].y;
	}
    
	aver_x = aver_x/z;    aver_y = aver_y/z;
	aver_xy = aver_xy/z;	aver_xx = aver_xx/z;
	
	double temp;
	temp = aver_xx - aver_x * aver_x;
    for(int i=0;(i+2)<z;i++)
	{
		alls+=cn_2PointsDist(newBallPzq[i],newBallPzq[i+2]);
		pBall->velocity=alls/(2*(i+1));
	}
    vv=pBall->velocity;
	//	pBall->velocity = (cn_2PointsDist(oldBallPtv[4],oldBallPtv[6])+
	//cn_2PointsDist(oldBallPtv[3],oldBallPtv[5])+
	//cn_2PointsDist(oldBallPtv[2],oldBallPtv[4])+
	//cn_2PointsDist(oldBallPtv[1],oldBallPtv[3])+
	//cn_2PointsDist(oldBallPtv[5],oldBallPtv[7])+
	//cn_2PointsDist(oldBallPtv[7],oldBallPtv[9])+
	//cn_2PointsDist(oldBallPtv[9],oldBallPtv[11])+
	//cn_2PointsDist(oldBallPtv[11],oldBallPtv[13])+
	//cn_2PointsDist(oldBallPtv[6],oldBallPtv[8])+
	//cn_2PointsDist(oldBallPtv[8],oldBallPtv[10])+
	//cn_2PointsDist(oldBallPtv[10],oldBallPtv[12]))/22;
	
	if(temp == 0) 
	{
		pBall->Formu.a = 0.0;
		pBall->Formu.b = 0.0;
		pBall->Formu.c = 0.0;
		return 1;
	}
	pBall->Formu.a = (aver_xy - aver_x * aver_y)/temp;
	pBall->Formu.c = aver_y - pBall->Formu.a * aver_x;
	pBall->Formu.b = -1;
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(newBallPzq[z-1], &(pBall->Formu),&formu1,&point1);
	//过一点垂直于一条直线的方程和交点
	cn_PointPerpendLine(newBallPzq[0], &(pBall->Formu),&formu2,&point2);
    pBall->angle = cn_LineAngle(point2, point1);
	
	double dx = newBallPzq[z-1].x - newBallPzq[0].x;
	double dy = newBallPzq[z-1].y - newBallPzq[0].y;
	pBall->proBall.x = newBallPzq[z-1].x + dx;
	pBall->proBall.y = newBallPzq[z-1].y + dy;
    s=pBall->velocity;//记录上一周期的轮速
    return 1;
}
**************************************/


//基于球的位置的分区法得到区域号码（看球落在哪个区块上，采用先粗分后细分的方法）
int CDecisionMakingx::GetAreaNo(BallInformation ball)
{  	
	int number;
	double y_co,angle;	
	dbPOINT point1,point2;
	Formulation line;
	if(ball.x <= LINE3)
	{
		if(ball.y <= CENTER_Y - goal_y_widthM/2.0 - 0.0)
		{
			point1.x = LINE1;point1.y = BOUND1;
			angle = Pi - CORNERANGLE;
			cn_PointSlopeLine(point1,angle,&line);
			//point2.x = BOUND1;
			//point2.y = -(line.a*point2.x + line.c)/line.b;
			point2 = getValLine('x', BOUND1, &line);
			if(ball.x >= BOUND1 && ball.y >= BOUND1)
				number = 13;
			else if(ball.y <= BOUND1 && ball.x >= LINE1)
				number = 14;
			else if(ball.x <= BOUND1 && ball.y >= point2.y)
			{
				if(ball.y <= CENTER_Y - goal_y_widthL/2.0) number = 7;
				else number = 6;
			}
			else number = 8;
			if(number == 13)
			{
				//y_co = -(line.c + line.a*ball.x)/line.b;
				y_co = getValLine('x', ball.x, &line).y;
				if(y_co > ball.y) number = 8;
				point1.x = goal_x_widthM;point1.y = CENTER_Y - goal_y_widthM/2.0;
				angle = -BACKANGLE;
				cn_PointSlopeLine(point1,angle,&line);
				//y_co = -(line.c + line.a*ball.x)/line.b;
				y_co = getValLine('x', ball.x, &line).y;
				if(y_co < ball.y) number = 16;
			}
		}
		else if(ball.y <= CENTER_Y)
		{
			if(ball.x <= goal_x_widthM) number = 5;				
			else number = 16;
		}
		else if(ball.y <= CENTER_Y + goal_y_widthM/2.0)
		{
			if(ball.x <= goal_x_widthM) number = 4;				
			else number = 15;
		}
		else
		{
			point1.x = LINE1;point1.y = walltop - BOUND1;
			angle = CORNERANGLE;
			cn_PointSlopeLine(point1,angle,&line);
			//point2.x = BOUND1;
			//point2.y = -(line.a*point2.x + line.c)/line.b;
			point2 = getValLine('x', BOUND1, &line);
			if(ball.x >= BOUND1 && ball.y <= walltop - BOUND1)
				number = 10;
			else if(ball.y >= walltop- BOUND1 && ball.x >= LINE1)
				number = 9;
			else if(ball.x <= BOUND1 && ball.y <= point2.y)
			{
				if(ball.y >= CENTER_Y + goal_y_widthL/2.0) number = 2;
				else number = 3;
			}
			else number = 1;
			if(number == 10)
			{
				//y_co = -(line.c + line.a*ball.x)/line.b;
				y_co = getValLine('x', ball.x, &line).y;
				if(y_co < ball.y) number = 1;
				point1.x = goal_x_widthM;point1.y = CENTER_Y + goal_y_widthM/2.0;
				angle = BACKANGLE;
				cn_PointSlopeLine(point1,angle,&line);
				//y_co = -(line.c + line.a*ball.x)/line.b;
				y_co = getValLine('x', ball.x, &line).y;
				if(y_co > ball.y) number = 15;
			}
		}
		if(number == 15 && ball.x <= LINE2) number = 11;
		if(number == 16 && ball.x <= LINE2) number = 12;
	}
	else
	{
		point1.x = wallright - goal_x_widthM;point1.y = CENTER_Y - goal_y_widthM/2.0;
		angle = FORTHANGLE;
		cn_PointSlopeLine(point1,angle,&line);
		//point2.y = BOUND1;
		//point2.x = -(line.b*point2.y + line.c)/line.a;
		point2 = getValLine('y', BOUND1, &line);
		if(ball.x < point2.x)
		{
			if(ball.y <= BOUND1) number = 21;
			else if(ball.y <= BOUND2) number = 19;//20
			else if(ball.y <= walltop - BOUND2) number = 19;
			else if(ball.y <= walltop - BOUND1) number = 19;//18
			else number = 17;
		}
		else
		{
			if(ball.y <= CENTER_Y - goal_y_widthM/2)
			{
				//y_co = -(line.c + line.a*ball.x)/line.b;
				y_co = getValLine('x', ball.x, &line).y;
				if(y_co <= ball.y) number = 24;
				else number = 25;
				if(number == 25)
				{
					point1.x = wallright - LINE1;point1.y = BOUND1;
					angle = CORNERANGLE;
					cn_PointSlopeLine(point1,angle,&line);
					//point2.x = wallright - BOUND1;
					//point2.y = -(line.a*point2.x + line.c)/line.b;
					point2 = getValLine('x', wallright - BOUND1, &line);
					if(ball.y <= BOUND1 && ball.x <= wallright - LINE1) number = 21;
					else if(ball.x >= wallright - BOUND1 && ball.y >= point2.y) number = 29;
					else 
					{
						//y_co = -(line.c + line.a*ball.x)/line.b;
						y_co = getValLine('x', ball.x, &line).y;
						if(y_co >= ball.y) number = 30;
					}
				}
			}
			else if(ball.y <= CENTER_Y + goal_y_widthM/2)
			{
				if(ball.x >= wallright - goal_x_widthM) number = 28;
				else 
				{
					if(ball.y <= CENTER_Y) number = 24;
					else number = 23;
				}
			}
			else
			{
				point1.x = wallright - goal_x_widthM;point1.y = CENTER_Y + goal_y_widthM/2;
				angle = Pi - FORTHANGLE;
				cn_PointSlopeLine(point1,angle,&line);
				//point2.y = BOUND1;
				//point2.x = -(line.b*point2.y + line.c)/line.a;
				point2 = getValLine('y', BOUND1, &line);
				//y_co = -(line.c + line.a*ball.x)/line.b;
				y_co = getValLine('x', ball.x, &line).y;
				if(y_co >= ball.y) number = 23;
				else number = 22;
				if(number == 22)
				{
					point1.x = wallright - LINE1;point1.y = walltop - BOUND1;
					angle = Pi - CORNERANGLE;
					cn_PointSlopeLine(point1,angle,&line);
					//point2.x = wallright - BOUND1;
					//point2.y = -(line.a*point2.x + line.c)/line.b;
					point2 = getValLine('x', wallright - BOUND1, &line);
					if(ball.y >= walltop - BOUND1 && ball.x <= wallright - LINE1) number = 17;
					else if(ball.x >= wallright - BOUND1 && ball.y <= point2.y) number = 27;
					else 
					{
						//y_co = -(line.c + line.a*ball.x)/line.b;
						y_co = getValLine('x', ball.x, &line).y;
						if(y_co <= ball.y) number = 26;
					}
				}
			}
			if(number == 23 || number == 24)
			{
				if(ball.y <= BOUND2) number = 19;//20
				else if(ball.x <= LINE4) number = 19;
				else if(ball.y >= walltop - BOUND2) number = 19;//18
			}
		}
	}
	if(number==17&&ball.x>CENTER_X)
		number = 31;
	if(number==21&&ball.x>CENTER_X)
		number = 32;
	showballad=number;
	return number;
}


//根据球所在的区号将任务分解得到队形号码dmformNo(同时还能根据开球状态看使用哪种队形模式）
int CDecisionMakingx::taskDecompose(int areaNo)
{
	dmformNo = areaNo;
	
	//--------下面为特殊队形-----------
	//特殊状态：开球
	int timelimit;
	if(!IsStart)//不是开球则退出函数
		//IsStart初始值为1，刚开始进入时肯定是开球状态，经过timelimit帧后才变为非开球状态
	{
		dmDEG.DEGameMode = NormalStart;
		return 1;
	}
	else
	{
		timer++;
		starttimer++;
	}
	//规定多长时间后进入非开球状态（即正常对抗的状态）
	if(dmDEG.DEStartMode==NormalStart)
	{
		timelimit = 40;	//30 到正常非开球状态时的时间
		startflag_1=100;	//2.0second
	}
	else if (dmDEG.DEStartMode==PenaltyKick && dmDEG.DEStartState!=Attack)//点球对方开球
		timelimit = 30;
	else if(dmDEG.DEStartMode==PenaltyKick)
		timelimit = 35;//25
	else if(dmDEG.DEStartMode==GoalKick)//门球
		timelimit = 40;//80
	else
		timelimit = 80;//20//30
	
	if(starttimer>=startflag_1)
		starttimer=0;
	
	if(timer>=timelimit)//
	{
		timer = 0;
		IsStart = 0;
		return 1;
	}
	switch(dmDEG.DEStartMode)  //比赛模式
	{
	case NormalStart://正常
		{
			if(dmDEG.DEStartState==Attack)
				dmformNo = 100;//我方
			else
				dmformNo = 101;//对方开球
		}
		break; 
	case PenaltyKick://点球
		{
			if(dmDEG.DEStartState==Attack)
				if (timer>11)//10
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
			if(dmDEG.DEStartState==Attack)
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


//currentForm[i]存放角色号，其中i代表角色对应的序号(该角色号在当前数组的序号)，角色号决定车在球队中担任的角色
//currentOrder[k]存放车号，其中k代表角色对应的序号(该车号在当前数组的序号)，车号与色标一一对应
//currentResult[j]存放角色号，其中j代表车号
//关联式：currentResult[currentOrder[tempi]]=currentForm[tempi]


//队形解释函数（由队形号得到所需角色号，结果存到数组currentForm中，按角色重要性排序而不是车号）
void CDecisionMakingx::formInterpret(int formNo)
{
	BOOL flag_1 = 0 , down = 0;
	int tempForm[12];
	
	if(oldBallPt[0].x > oldBallPt[3].x&&oldBallPt[3].x > oldBallPt[6].x)
		flag_1 = 1;//球向我方运动
	if(oldBallPt[0].y > oldBallPt[3].y&&oldBallPt[0].y > oldBallPt[6].y)
		down = 1;
	else if(oldBallPt[0].y < oldBallPt[3].y&&oldBallPt[0].y < oldBallPt[6].y)
		down = -1;
	
	switch(formNo)//分配前4号车的角色，5号车专职守门，按角色重要性排序
	{
	case 1:
		{

			if(iWarningFlag==0)//大禁区内我方小车数量超标（num>3）
			{
				tempForm[1] = 1;//边线推球
				tempForm[2] = 27;
				tempForm[3] = 20;
				tempForm[4] = 7;//8
			}
			else
			{
				tempForm[1] = 20;//小禁区上垂直挡球
				tempForm[2] = 7;//8小禁区下半跟球
				tempForm[4] = 27;//大禁区上垂直挡球
				tempForm[3] = 1;//边线推球
			}
		}
		break;	
	case 2:
		{
			if(iWarningFlag==0)
			{   
				tempForm[1] = 27;//大禁区上垂直挡球
				if(ball.y>144)
					tempForm[2] = 1;//边线推球
				else
					tempForm[2] = 29;//大禁区角上定点等球（40,135）	
                tempForm[3] = 20;//小禁区上垂直挡球
				tempForm[4] = 7;//8小禁区下半跟球
			}
			else
			{
                tempForm[1] = 20;
				tempForm[2] = 7;//8
				tempForm[3] = 27;
				if(ball.y>144)
					tempForm[4] = 1;
				else
					tempForm[4] = 29;	
				
				
			}
		}
		break;
	case 3:
		{ 
			if(iWarningFlag==0)
			{
				tempForm[1] = 27;//大禁区上垂直挡球
				tempForm[2] = 15;//大禁区上护球
                tempForm[3] = 20;//小禁区上垂直挡球
				tempForm[4] = 7;//8小禁区下半跟球
			}
			else
			{
                tempForm[1] = 20;
				tempForm[2] = 7;//8
				tempForm[3] = 27;
				tempForm[4] = 15;//质疑这个角色
			}
		}
		break;
	case 4:
		{
			if(down == 1)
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
			if(down == 1)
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
			if(iWarningFlag==0)
			{		
				tempForm[1] = 16;
				tempForm[2] = 22;
				tempForm[3] = 21;
				tempForm[4] = 8;//7
			}
			else
			{
				tempForm[1] = 21;
				tempForm[2] = 8;//7
				tempForm[3] = 16;
				tempForm[4] = 22;
			}
		}
		break;
	case 7:
		{
			if(iWarningFlag==0)
			{
				tempForm[1] = 22;
				if(ball.y<36)
					tempForm[2] = 1;
				else
					tempForm[2] = 28;
                tempForm[3] = 21;
				tempForm[4] = 8;//7
			}
			else
			{
				tempForm[1] = 21;
				tempForm[2] = 8;//7
				tempForm[3] = 22;
				if(ball.y<36)
					tempForm[4] = 1;
				else
					tempForm[4] = 28;	
				
			}
		}
		break;
	case 8:
		{      
			if(iWarningFlag==0)
			{		
				tempForm[1] = 1;
				tempForm[2] = 22;
				tempForm[3] = 21;		
				tempForm[4] = 8;//7
			}
			else
			{
				tempForm[1] = 21;			
				tempForm[2] = 8;//7
				tempForm[3] = 1;
				tempForm[4] = 22;
			}
		}
		break;
	case 9:
		{
			if(iWarningFlag==0)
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
			if(iWarningFlag==0)
			{				
				if(ball.y>=145)
				{
					tempForm[1] = 3;
					tempForm[2] = 27;
				}
				else
				{
					if(down==1)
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
				if(ball.y>=145)
				{
					tempForm[3] = 3;
					tempForm[4] = 27;
				}
				else
				{
					if(down==1)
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
			if(iWarningFlag==0)
			{		
				if(down == 1)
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
				if(down == 1)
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
			if(iWarningFlag==0)
			{				
				if(down == 1)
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
				if(down == 1)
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
			if(iWarningFlag==0)
			{		
				if(ball.y<35)
				{
					tempForm[1] = 3;
					tempForm[2] = 22;
				}
				else
				{
					if(down==-1)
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
				if(ball.y<35)
				{
					tempForm[3] = 3;
					tempForm[4] = 22;
				}
				else
				{
					if(down==-1)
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
			if(iWarningFlag==0)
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
			if(ball.y>=140)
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
				/*if(ball.x<53)//////??????不知有没有必要这样分
				{
				if(down==1)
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
				tempForm[4] = 68;//60;
				}
				*/
				if(down==1)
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
		}
		break;
	case 16:
		{	
			if(ball.y <= 40)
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
				/*if(ball.x<53)
				{
				if(down==-1)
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
				tempForm[4] = 68;//60;
				}
				*/
				if(down==-1)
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
			if(ball.x<110)
			{
				tempForm[1] = 32;	
				tempForm[2] = 33;
				tempForm[3] = 2;
				tempForm[4] = 68;
				if(ball.x<90)
				{
					tempForm[1] = 32;	
					tempForm[2] = 33;
					tempForm[3] = 2;
					if(down==1)
					{
						tempForm[4] = 16;
					}
					else
					{
						tempForm[4] = 15;
					}
					
				}
			}
			else if(ball.x<140)
			{
				if(flag_1==1)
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
					tempForm[3] = 68;//68
					tempForm[4] = 33;
				}
			}
			else //>140
			{
				tempForm[1] = 32;				
				tempForm[2] = 2;
				tempForm[3] =68 ;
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
			tempForm[2] = 68;//68
			tempForm[3] = 32;
			tempForm[4] = 33;
		}
		break;
	case 26:
		{
			tempForm[1] = 1;
			tempForm[2] = 68;//68
			tempForm[3] = 32;
			tempForm[4] = 33;
		}
		break;
	case 27:
		{
			tempForm[1] = 1;
			tempForm[2] = 68;//68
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
			tempForm[2] = 68;//68
			tempForm[3] = 32;		
			tempForm[4] = 33;
		}
		break;
	case 30:
		{
			tempForm[1] = 1;
			tempForm[2] = 68;//68
			tempForm[3] = 32;
			tempForm[4] = 33;
		}
		break;
	case 31:
		{	
			tempForm[1] = 32;
			tempForm[2] = 1;		
			tempForm[3] = 68;//68					
			tempForm[4] = 33;						
		}
		break;
	case 32:
		{
			tempForm[1] = 32;
			tempForm[2] = 1;							
			tempForm[3] = 68;//68				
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
            tempForm[1] = 2;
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
			if(ball.x>90)
				tempForm[3] = 68;//全场协助射门
			else
				tempForm[3] = 33;//协助后卫
			tempForm[4] = 0;
		}
		break;
	case 107://门球
		{
			if(dmDEG.DEStartState==Attack)
			{
				tempForm[1] = 46;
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
	tempForm[ROBOTAMOUNT] = 12;//5号车专职守门

	int i;
	for(i=1;i<6;i++)
	{
		if(tempForm[i]==30||tempForm[i]==31) 
		{
			tempForm[i]=GetChgCharacter(ball,tempForm[i]);
			break;
		}
	}
	if(i==6) 
		m_chgCharacter=0;  //如果阵形中没有30/31号角色，将清零；
	

	//把得到的最终tempForm赋给成员变量currentForm
	for(int tempi=1;tempi<=ROBOTAMOUNT;tempi++)
		currentForm[tempi] = tempForm[tempi];

	//------------------
	//-下面是测试用程序段-
	//------------------
	
	//------
	//for(int j=1;j<=5;j++) tempForm[j] = 2;
	//------
	
	//------
	//tempForm[1] = 4;
	//tempForm[2] = 23;
	//tempForm[3] = 0;
	//tempForm[4] = 0;
	//------
}


//角色分配（任务分配）依据所需角色的重要性依次得到完成队形应该所需要的车号数组currentOrder
void CDecisionMakingx::charAllot()
{
	double temp[12] = {0};	
	for(int i=1;i<=ROBOTAMOUNT;i++)
		currentOrder[i] = 0;
	//计算角色分配指标,tempj为角色序号（currentForm中的序号），tempi为车号
	for(int tempj=1;tempj<ROBOTAMOUNT;tempj++)
	{
		for(int tempi=1;tempi<ROBOTAMOUNT;tempi++)
		{
			temp[tempi] = charPerformance(currentForm[tempj], &Robot[tempi],tempi);
		}
		for(int i=1;i<=tempj;i++)       //？？？把上面的改变覆盖了->没有，currentOrder最新的还没赋值，影响仅为temp[0]=10000
			temp[currentOrder[i]] = 10000;//让前面得到的几个车号处于已经被选择状态，确保不会一个车号多个角色
		
		currentOrder[tempj] = GetBestRobot(temp, currentForm[tempj]);//选取得分最小的车号
	}
	currentOrder[ROBOTAMOUNT] = ROBOTAMOUNT;	
}
//角色指标判断函数（打分函数）得到机器人robotNO使用角色charNo的分数 result 
double CDecisionMakingx::charPerformance(int charNo, RobotInford* pRobot,int robotNO)
{
	float	result;
	int flag_1=0 , down=0;
	if(oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
		down = 1;
	if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
		flag_1 = 1;
	//static float secondpt11;
	switch(charNo)
	{
	case 1://边线推球
		{
			int boundAreaNo,errord;
			dbPOINT	ballPt,tempPt;
			errord = 5;
			ballPt = ball;
			//边界球处理-防丢球
			if(ballPt.x<errord)
				ballPt.x = errord;
			if(ballPt.y<errord)
				ballPt.y = errord;
			if(ballPt.x >wallright - errord)
				ballPt.x = wallright - errord;
			if(ballPt.y >walltop - errord)
				ballPt.y = walltop - errord;

			boundAreaNo = GetBoundAreaNo(ballPt);
			/*
				-------------------------------------------
				|   |                2                    |
				| 1 |--------------------------------------
				|   |               7                 | 3 |
				|   |                                 |   |
				-------------------------------------------
				|   |                                 |   |
				| 4 |               8                 | 6 |
				|   |--------------------------------------
				|   |                5                    |
				-------------------------------------------
			*/
			switch(boundAreaNo)
			{
			case	1:
				{
					tempPt.x = NUMBER2;
					tempPt.y = walltop - NUMBER2;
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
					tempPt.y = walltop/2;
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
					tempPt.y = walltop/2;
				}
				break;
			default:
				{
					tempPt.x = wallright;
					tempPt.y = walltop/2;
				}
				break;
			}
			result = float(GetCharPerformance(1,*pRobot,ballPt,tempPt));
			if(oldResult[robotNO]==1||oldResult[robotNO]==2)//如果上一帧为边线推球或射门
			{
				result=result*0.92;//0.95
				if(EndProcessFlag==1)//如果满足末端函数
				{
					result=result*0.5;
				}
			}
		}
		break;
	case 2://射门
		{
			dbPOINT	dpt;
			dpt.x = wallright + 3;
			dpt.y = walltop/2;
			dbPOINT	ballPt;
			ballPt=ball;
			int k,dist1,dist;
			// 			double deltax;
			//			deltax = 5;
			result = (float)GetCharPerformance(2,*pRobot,ballPt,dpt);
			if(oldResult[robotNO]==1||oldResult[robotNO]==2)
			{
				result=result*0.92;//0.95
				if(EndProcessFlag==1)
				{
					result=result*0.5;
				}
			}					
		}
		break;
	case 3://扫球
		{
			result = float(distRobot2Pt(*pRobot,ball));
			if(oldResult[robotNO]==3)
			{
				result=result*0.92;//0.95
			}
		}
		break;
	case 4://专职后卫
		{
			dbPOINT target;
			target.x = 20;
			if(ball.x<35)
			{
				target.y = ball.y;
			}
			else if(ball.x<60&&flag_1==1)
			{				
				dbPOINT goal;
				Formulation formu;
				formu.a = 1;
				formu.b = 0;
				formu.c = 0;
				if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.y<115&&goal.y>65)
				{
					formu.c = -23;
					cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);
					target.y = goal.y;
				}
				else//球来线与防线无交点 或 交点在球门区外
				{
					target.y = (ball.y-90)*target.x/ball.x+90;
				}
			}
			else//ball.x>110||球停或球去
			{
				//target.y = 90;	
				target.y = (ball.y-90)*target.x/ball.x+90;
			}
			if(target.y<60)
				target.y = 60;
			if(target.y>120)
				target.y = 120;
			result = float(distRobot2Pt(*pRobot,target));
			if(oldResult[robotNO]==4)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 5://大禁区上垂直防守
		{
			dbPOINT pt,goal;
			pt.y = 135;
			Formulation formu;
			formu.a = 0;
			formu.b = 1;
			formu.c = -135;
			if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.x<40&&goal.x>5)
				pt.x = goal.x;
			else
			{
				pt.x = ball.x*45/fabs(ball.y-90);
				if(pt.x>40)
					pt.x = 40;
				if(pt.x<5)
					pt.x = 5;
			}
			if(ball.y<135)
				pt.x = 20;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==5)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 6://大禁区下垂直防守
		{
			dbPOINT pt,goal;
			pt.y = 45;
			Formulation formu;
			formu.a = 0;
			formu.b = 1;
			formu.c = -45;
			if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.x<40&&goal.x>5)
				pt.x = goal.x;
			else
			{
				pt.x = ball.x*45/fabs(90-ball.y);
				if(pt.x>40)
					pt.x = 40;
				if(pt.x<5)
					pt.x = 5;
			}
			if(ball.y>45)
				pt.x = 20;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==6)
			{
				result=float(result*0.9);
			}
			
		}
		break;
	case 7://小禁区上半跟球
		{
			dbPOINT pt;
			pt.x = 20;
			if(ball.x<25)
				pt.y = ball.y;
			else
			{
				pt.y = 20*(ball.y -90)/ball.x + 90 + 5  ;
			}
            if(ball.x<13&&ball.y<=105&&ball.y>65)
                pt.y=ball.y+4;
			if(pt.y>120)
				pt.y = 120;
			if(pt.y<72)
				pt.y = 72;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==7)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 8://小禁区下半跟球
		{
			dbPOINT pt;
			pt.x = 20;
			if(ball.x<25)
				pt.y = ball.y;
			else
			{
				pt.y = 20*(ball.y -90)/ball.x + 90 - 5  ;
			}
            if(ball.x<13&&ball.y<=105&&ball.y>65)
				pt.y=ball.y-4;
			if(pt.y>108)
				pt.y = 108;
			if(pt.y<60)
				pt.y = 60;
			
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==8)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 9://小禁区上垂直挡球
		{
			dbPOINT pt;
			pt.y = 120;
			pt.x = ball.x*30/fabs(ball.y-90);
			if(pt.x<9)
				pt.x = 9;
			if(pt.x>15)
				pt.x = 15;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==9)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 10://小禁区下垂直挡球
		{
			dbPOINT pt;
			pt.y = 60;
			pt.x = ball.x*30/fabs(90-ball.y);
			if(pt.x<9)
				pt.x = 9;
			if(pt.x>20)
				pt.x = 15;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==10)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 11://直冲射门
		{
			dbPOINT pt;
			pt.x = 130;
			pt.y = 90;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==11)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 12://角色12守门
		{
			result = 100;//守门员
		}
		break;
	case 13://边界上协助
		{
			dbPOINT	pt;
			pt.x = ball.x - 30;
			pt.y = ball.y + 30;
			if(pt.x<40)
				pt.x = 40;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==13)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 14://边界下协助
		{
			dbPOINT	pt;
			pt.x = ball.x - 30;
			pt.y = ball.y - 30;
			if(pt.x<40)
				pt.x = 40;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==14)
			{
				result=(float)result*0.9;
			}
		}
		break;
	case 15://大禁区上护球
		{
			dbPOINT	pt;
			pt.x = 40;//45
			pt.y = ball.y+4;
			if(pt.y<95)
				pt.y = 95;
			else if(pt.y>125)
				pt.y = 125;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==15)
			{
				result=result*0.9;
			}
		}
		break;
	case 16://大禁区下护球
		{
			dbPOINT	pt;
			pt.x = 40;//45
			pt.y = ball.y-4;
			if(pt.y>85)
				pt.y = 85;
			else if(pt.y<55)
				pt.y = 55;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==16)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 17://(30,140)-45度
		{
			dbPOINT	pt;
			pt.x = 30;
			pt.y = 140;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==17)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 18://(45,90)定点等球90度
		{
			dbPOINT	pt;	
			pt.x = 45;
			pt.y = 90;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==18)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 19://(30,40)45度
		{
			dbPOINT	pt;
			pt.x = 30;
			pt.y = 40;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==19)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 20:
		{
			dbPOINT pt,target;
			pt.y = 120;
			pt.x = ball.x*30/fabs(ball.y-90);
			target.x=pt.x;
			///////////////////////////////////////////////////////////
			if(target.x>=15&&target.x<=24)
				pt.x=20;
				/*	if(target.x>24)
				{
				pt.y=20*(ball.y -90)/ball.x + 90;
				pt.x=20;
				}
			*/
			///////////////////////////////////////////////////////////
			if(pt.x<4)
				pt.x = 4;
			if(pt.x>=20)
				pt.x = 20;
			
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==20)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 21:	
		{
			dbPOINT pt,target;
			pt.y = 60;
			pt.x = ball.x*30/fabs(ball.y-90);
			target.x=pt.x;
			///////////////////////////////////////////////////////////
			if(target.x>=15&&target.x<=24)
				pt.x=20;
				/*if(target.x>24)
				{
				pt.y=20*(ball.y -90)/ball.x + 90;
				pt.x=20;
		}*/
			///////////////////////////////////////////////////////////
			if(pt.x<4)
				pt.x = 4;
			if(pt.x>=20)
				pt.x = 20;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==21)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 22://大禁区上下垂直定点防守	
		{
			dbPOINT pt,target;
			pt.y = 45;
			
			pt.x = ball.x*35/fabs(ball.y-80);
            target.x=pt.x;
			if(target.x<=9)
				pt.x=5.5;
			else if(target.x>=35)
				pt.x=35;
			if(ball.y>48)
				pt.x=30;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==22)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 23://辅助专职后卫
		{	
			dbPOINT target;
			target.x = 20;
			if(ball.x<35)
			{
				target.y = ball.y;
			}
			else if(ball.x<60&&flag_1==1)
			{
				dbPOINT goal;
				Formulation formu;
				formu.a = 1;
				formu.b = 0;
				formu.c = 0;
				if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.y<115&&goal.y>65)
				{
					formu.c = -23;
					cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);
					target.y = goal.y;
				}
				else//球来线与防线无交点 或 交点在球门区外
				{
					target.y = (ball.y-90)*target.x/ball.x+90;
				}
			}
			else//ball.x>110||球停或球去
			{
				//target.y = 90;	
				target.y = (ball.y-90)*target.x/ball.x+90;			
			}
			if(target.y<60)
				target.y = 60;
			if(target.y>120)
				target.y = 120;
			if(target.y>90)
				target.y = target.y - 13;
			else
				target.y = target.y + 13;
			result = float(distRobot2Pt(*pRobot,target));
			if(oldResult[robotNO]==23)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 24://发球回传
		{
			dbPOINT pt;
			pt.x = 20;
			pt.y = (ball.y-90)*pt.x/ball.x+90;
			if(pt.y<70)
				pt.y = 70;
			if(pt.y>110)
				pt.y = 110;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==24)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 25://大禁区外定点
		{
			dbPOINT pt;
			pt.x = 50;
			pt.y = 90;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==25)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 26://特殊扫球
		{
			result = float(distRobot2Pt(*pRobot, ball)); 
		}
		break;
    case 27://大禁区上垂直定点防守
		{
			dbPOINT pt,target;
			
			pt.y = 135;
			pt.x = ball.x*35/fabs(ball.y-100);
            target.x=pt.x;
			if(target.x<=9)
				pt.x=5.5;
			else if(target.x>=35)
				pt.x=35;
			if(ball.y<132)
				pt.x=30;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==27)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 28://大禁区角上定点等球（40，45）
		{
			dbPOINT pt;
			pt.x = 40;
			pt.y = 50;
			result = float(distRobot2Pt(*pRobot,pt));
		}
		break;
	case 29://大禁区角上定点等球（40，135）
		{
			dbPOINT pt;
			pt.x = 40;
			pt.y = 130;
			result = float(distRobot2Pt(*pRobot,pt));
		}
		break;
	case 30://上斜冲射门
		{
			dbPOINT pt;
			pt.x = 150;
			pt.y = 120;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==30)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 31://下斜冲射门
		{
			dbPOINT pt;
			pt.x = 150;
			pt.y = 60;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==31)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 32://后卫
		{
			
			dbPOINT target;
			target.x = 0;
			target.y = 0;
			target.x=20;
			double dist,distother;
			int OppNO=1;
			dist=distRobot2Pt(OpponentRobot[1],ball);
			int oppi;
			int dangerousflag=0;
			for(oppi=2;oppi<=5;oppi++)
			{
                distother=distRobot2Pt(OpponentRobot[oppi],ball);
				if(distother<dist)
				{
					dist=distother;
					OppNO=oppi;
				}
			}
			if(dist<=10)
			{
				dangerousflag=1;
			}
			if(ball.x<35)
			{
				if(ball.x>=25&&dangerousflag==1)
				{
					Formulation lineoppball;
					dbPOINT ballpt;
					ballpt.x=ball.x;
					ballpt.y=ball.y;
					dbPOINT opprbpt;
					opprbpt.x=OpponentRobot[OppNO].x;
					opprbpt.y=OpponentRobot[OppNO].y;
					StdLineForm(opprbpt,ballpt,&lineoppball);
					Formulation formu;
					formu.a=1;
					formu.b=0;
					formu.c=-23;
					dbPOINT goal;
					if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1)
					{
						if(fabs(ball.y-goal.y)>4)
						{
							if(goal.y>ball.y)
							{
								if(goal.y-ball.y>8)
								{
									target.y=ball.y+6;
								}
								else if(goal.y-ball.y>6)
								{
									target.y=ball.y+4;
								}
								else
								{
									target.y=ball.y+2;
								}
								
							}
							else
							{
								if(ball.y-target.y>8)
								{
									target.y=ball.y-6;
								}
								else if(ball.y-target.y>6)
								{
									target.y=ball.y-4;
								}
								else
								{
									target.y=ball.y-2;
								}
								
							}
							
						}
						else
						{
							target.y = ball.y;
						}
					}
					else
					{
						if(opprbpt.y>ball.y)
						{
							target.y=ball.y-6;
						}
						else
						{
							target.y=ball.y+6;
						}
					}
					
				}
				else
				{
					target.y = ball.y;
				}
			}
			//球向球门处运动，跑预测点
			else if(ball.x<60 && flag_1==1)//back
			{
				dbPOINT goal;
				Formulation formu;
				formu.a = 1;
				formu.b = 0;
				formu.c = 0;
				if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.y<115&&goal.y>65)
				{
					formu.c = -23;
					cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);
					target.y = goal.y;
					if(goal.y>90)
						target.y = target.y+2;
					if(goal.y<90)
						target.y = target.y-2;
					if(dangerousflag==1)
					{
						Formulation lineoppball;
						dbPOINT ballpt;
						ballpt.x=ball.x;
						ballpt.y=ball.y;
						dbPOINT opprbpt;
						opprbpt.x=OpponentRobot[OppNO].x;
						opprbpt.y=OpponentRobot[OppNO].y;
						StdLineForm(opprbpt,ballpt,&lineoppball);
						dbPOINT goal2;
						if(cn_2LinesCrossPoint(&lineoppball,&formu,&goal2)!=-1)
						{
							if(fabs(goal2.y-target.y)>4)
							{
								if(goal2.y>target.y)
								{
									if(goal2.y-target.y>8)
									{
										target.y=target.y+4;
									}
									else if(goal2.y-target.y>6)
									{
										target.y=target.y+3;
									}
									else
									{
										target.y=target.y+2;
									}
								}
								else
								{
									if(target.y-goal2.y>8)
									{
										target.y=target.y-4;
									}
									else if(target.y-goal2.y>6)
									{
										target.y=target.y-3;
									}
									else
									{
										target.y=target.y-2;
									}
								}
							}
							
						}
						else
						{
							if(opprbpt.y>ball.y)
							{
								target.y=target.y-4;
							}
							else
							{
								target.y=target.y+4;
							}
							
						}
						
						
					}
					if(defendmount==0&&goal.y>90)
					{
						target.y = target.y-2;
					}
					if(defendmount==0&&goal.y<90)
					{
						target.y = target.y+2;
					}
					
				}
				else//球来线与防线无交点 或 交点在球门区外
				{
					target.y = (ball.y-90)*target.x/ball.x+90;
				}
			}
			else //球停或球去||ball.x>110
			{
				target.y = (ball.y-90)*target.x/ball.x+90;
			}
            
			if(target.y<60)
				target.y = 60;
			if(target.y>120)
				target.y = 120;
			if(target.y>=90)
				secondpt1=(float)target.y-13;
			else 
                secondpt1=(float)target.y+13;
			//	bool DONE=TRUE;
            // secondpt11=secondpt1;
			result = float(distRobot2Pt(*pRobot,target));
			if(oldResult[robotNO]==32)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 33://帮助后卫
		{	
			dbPOINT target;
			target.x = 20;
            target.y=secondpt1;
			result = float(distRobot2Pt(*pRobot,target));
			if(oldResult[robotNO]==33)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 38://中间跟球
		{
			dbPOINT pt;
			pt.x = ball.x - 70;
			if(pt.x<50)
				pt.x = 50;
			pt.y = 90;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==38)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 39://
		{	
			if(pRobot->x==Robot[1].x&&pRobot->y==Robot[1].y)
				result = 0;
			else
				result = 10000;
		}
		break;
	case 40://
		{
			if(pRobot->x==Robot[2].x&&pRobot->y==Robot[2].y)
				result = 0;
			else
				result = 10000;
		}
		break;
	case 41://
		{
			if(pRobot->x==Robot[1].x&&pRobot->y==Robot[1].y)
				result = 0;
			else
				result = 10000;
		}
		break;
	case 42://
		{
			if(pRobot->x==Robot[1].x && pRobot->y==Robot[1].y)
				result = 0;
			else
				result = 10000;
		}
		break;
	case 43://
		{
			if(pRobot->x==Robot[1].x&&pRobot->y==Robot[1].y)
				result = 0;
			else
				result = 10000;
		}
		break;
	case 44://
		{
			if(pRobot->x==Robot[1].x&&pRobot->y==Robot[1].y)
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
				pt.x = int(wallright*.75);
				pt.y = int(walltop*.75);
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
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==45)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 46://
		{
			if(pRobot->x==Robot[1].x && pRobot->y==Robot[1].y)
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
			if(ball.y>120)
				pt.y = 135;
			if(ball.y<60)
				pt.y = 45;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==47)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 48://大禁区上跟球x=55
		{
			dbPOINT pt;
			pt.x = 55;
			pt.y = ball.y;
			if(ball.y>135)
				pt.y = 155;
			if(ball.y<45)
				pt.y = 45;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==48)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 50:
		{
			dbPOINT pt={200,90};
			
			result = float(distRobot2Pt(*pRobot,pt));
		}
		break;
	case 60://全场协助
		{
			dbPOINT pt;
			if(flag_1==1)
				pt.x = ball.x-30-ballCharacter.velocity*7;
			else
				pt.x = ball.x-30;
			if(ball.x>200)
				pt.x = ball.x - 40;
			if(pt.x<0)
				pt.x=0;
			pt.y = 90+(ball.y-90)*pt.x/ball.x;
			if(pt.x>120)
			{
				if(pt.y>90&&pt.y<105)
					pt.y = 105;
				else if(pt.y<90&&pt.y>75)
					pt.y = 75;
			}
			if(pt.x<50)
				pt.x = 50;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==60)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 61:
		{
			dbPOINT pt;
			pt.x = 125;
			pt.y = ball.y;
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==61)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 62:
		{
			dbPOINT	pt;
			pt.x = ball.x - NUMBERLAX;
			pt.y = ball.y + NUMBERLAY;
			
			if(pt.x<40&&pt.y>45)
			{
				pt.x = 40;
				pt.y = 45;
			}
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==62)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 63:
		{
			dbPOINT	pt;
			pt.x = ball.x - NUMBERLAX;
			pt.y = ball.y - NUMBERLAY;
			//		if(pRobot->y<ball.y+10)
			//			pt.x = ball.x;
			if(pt.x<40&&ball.y<135)
			{
				pt.x = 40;
				pt.y = 135;
			}
			if(pt.y<5)
				pt.y = 5;
			
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==63)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 64:
		{
			if(pRobot->x==Robot[2].x && pRobot->y==Robot[2].y)
				result = 0;
			else
				result = 10000;
		}
		break;
	case 65:
		{
			if(pRobot->x==Robot[1].x && pRobot->y==Robot[1].y)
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
			
			if(pt.x<40&&pt.y>45)
			{
				pt.x = 40;
				pt.y = 45;
			}
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==66)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 67:
		{
			dbPOINT	pt;
			pt.x = ball.x - NUMBERLAX;
			pt.y = ball.y - NUMBERLAY;
			//		if(pRobot->y<ball.y+10)
			//			pt.x = ball.x;
			if(pt.x<40&&ball.y<135)
			{
				pt.x = 40;
				pt.y = 135;
			}
			if(pt.y<5)
				pt.y = 5;
			
			result = float(distRobot2Pt(*pRobot,pt));
			if(oldResult[robotNO]==67)
			{
				result=float(result*0.9);
			}
		}
		break;
	case 68:
		{
			
            dbPOINT Target,homept,homept1,targetball,homept2;//,pt
			double theta;
            homept.x=223;
			homept.y=90;
            if(ball.y>100)
				homept.y=100;
            if(ball.y<80)
				homept.y=80;
            homept1.x=0;
            homept1.y=90;
			if(ball.y>=110)
				homept1.y=105;
            if(ball.y<=70)
				homept1.y=75;
			if(ball.y>150)
			{
				homept2.x=35;
				homept2.y=130;
			}
			else if(ball.y>115)
			{
				homept2.x=15;
				homept2.y=115;
			}
			else if(ball.y>65)
			{
				homept2.x=0;
				homept2.y=90;
			}
			else if(ball.y>30)
			{
				homept2.x=15;
				homept2.y=65;
			}
			else
			{
				homept2.x=35;
				homept2.y=50;
			}
			//确定协助点
			double yanchi68;
			yanchi68=0;
			double bvangle;
			bvangle=cn_AngleTrim2PI(ballCharacter.angle);
			targetball.x=ballCharacter.velocity*cos(bvangle)*yanchi68+ball.x;
            targetball.y=ballCharacter.velocity*sin(bvangle)*yanchi68+ball.y;
			if(targetball.x>215)
			{   
				theta=cn_LineAngle(homept2, targetball);
                Target.x=targetball.x-50;
                Target.y=targetball.y-tan(theta)*50;
				
			}
			
			else if(targetball.x>140)
			{
				theta=cn_LineAngle(homept2, targetball);
                Target.x=targetball.x-50;
                Target.y=targetball.y-tan(theta)*50;
				
				
			}
			else if(targetball.x>110)
			{    
				
				theta=cn_LineAngle(homept2, targetball);
                Target.x=targetball.x-50;
                Target.y=targetball.y-tan(theta)*50;
				if(Target.x<45)
					Target.x=55;
			}
			else
			{ 
				
				theta=cn_LineAngle(homept1, targetball);
				//Target.x=targetball.x-32;
				//Target.y=targetball.y-tan(theta)*32;
				Target.x=targetball.x-50;
				Target.y=targetball.y-tan(theta)*50;
				if(Target.x<=45)
				{ 
					Target.x=55; 
					if(targetball.y>135)
					{
						Target.x=targetball.x-15;
						Target.y=targetball.y-15;
						if(Target.y<135)
							Target.y=135;
					}
					if(targetball.y<45)
					{
						Target.x=targetball.x-15;
						Target.y=targetball.y+15;
						if(Target.y<45)
							Target.y=45;
					}
				}
				
			}
			/*if(ball.x>185&&65<ball.y&&ball.y<=90)     
			{   
			
			  Target.x=160;
			  Target.y=65;
			  
				}
				if(ball.x>185&&90<=ball.y&&ball.y<=115)
				{   
				
				  Target.x=160;
				  Target.y=115;
				  
					}
			*/
			if(Target.y<7)
				Target.y=7;
			if(Target.y>173)
				Target.y=173;
			result = float(distRobot2Pt(*pRobot,Target));
			if(oldResult[robotNO]==68)
			{
				result=result*0.9;
			}
		}
		break;
	default:
		result = float(distRobot2Pt(*pRobot,ball));
		break;
	}
	
	return result;
}
//得到最合适的机器人号码（所有机器人<未被选>中得分最低的最适合角色charNo）
int CDecisionMakingx::GetBestRobot(double Performance[12], int charNo)
{
	//初始化一些必要变量
	double	temp;
	temp = 100000;
	int BestRobotNo;
	BestRobotNo = 0; 

	for(int tempi=1;tempi<ROBOTAMOUNT;tempi++)
	{
		//求最小值的序号（及合适的车号）
		if(temp>Performance[tempi])
		{
			temp = Performance[tempi];
			BestRobotNo = tempi;
		}
	}
	perfRecord[BestRobotNo] = Performance[BestRobotNo];//最小分数
	return BestRobotNo;
}


//机器人管理器，将车号与角色号对应起来得到数组currentResult，并记录该周期下的分配结果
void CDecisionMakingx::robotManager()
{
	//把上层决策决定的角色分配结果传递给各个机器人
	for(int tempi=1;tempi<=ROBOTAMOUNT;tempi++)
	{
		currentResult[currentOrder[tempi]]=currentForm[tempi];
	}
	//把上个周期的队形和角色分配结果存储起来
	for(int tempi=1;tempi<=ROBOTAMOUNT;tempi++)
	{
		oldForm[tempi] = currentForm[tempi];
		oldResult[tempi] = currentResult[tempi];
		oldOrder[tempi] = currentOrder[tempi];
		oldperfRecord[tempi] = perfRecord[tempi];
	}
}


//------------------------------------------------------
/********************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
void CDecisionMakingx::fullback(dbROBOTPOSTURE* pROBOTPOSTURE,dbLRWheelVelocity* pLRWheelVelocity)
{
	dbPOINT www;
	www.x=30;
	www.y=90;
	double dx,dy;
	if(ball.x<30||ball.x>130)
	{	 
		dx = pROBOTPOSTURE->x - www.x;
		dy = pROBOTPOSTURE->y - www.y;
		if(dx*dx + dy*dy < 3*3)
		{
			if(pROBOTPOSTURE->theta < Pi)
			{
				TurnToAnglePD(pROBOTPOSTURE,Pi/2,NOCLOCK,pLRWheelVelocity);
				return;
			}
			else
			{
				TurnToAnglePD(pROBOTPOSTURE,3*Pi/2,NOCLOCK,pLRWheelVelocity);
				return;
			}
		}
		else
		{
			ToPositionPDGoal1(pROBOTPOSTURE,www,sudu,0,pLRWheelVelocity);
			return;
		}
		
	}
	else
	{
		www=PredictBall(width);
		dx = pROBOTPOSTURE->x - www.x;
		dy = pROBOTPOSTURE->y - www.y;
		if(dx*dx + dy*dy < 5*5)
		{
			if(pROBOTPOSTURE->theta < Pi)
			{
				TurnToAnglePD(pROBOTPOSTURE,Pi/2,NOCLOCK,pLRWheelVelocity);
				return;
			}
			else
			{
				TurnToAnglePD(pROBOTPOSTURE,3*Pi/2,NOCLOCK,pLRWheelVelocity);
				return;
			}
		}
		else
		{
			ToPositionPDGoal1(pROBOTPOSTURE,www,sudu,0,pLRWheelVelocity);
			return;
		}
	}
	ToPositionPDGoal1(pROBOTPOSTURE,www,sudu,0,pLRWheelVelocity);
}
****************************************/


////////////////////////////////////////////////
/**************************************** 
注释目的：测试函数有无用到
注释时间：2021-8-7
dbPOINT CDecisionMakingx::PredictBall(int x)
{
	dbPOINT result,point1,point2;
	result.x=30;
	for(int i=1;i<=6;i++)
		ballrecord[i-1]=ballrecord[i];
	ballrecord[6]=filter(ball,1);
	point1=ballrecord[6];
	point2=ballrecord[6-x];
	
	if(point1.x>=point2.x) result.y=point1.y;
	else
	{
		result.y=filter((30-point1.x)*(point1.y-point2.y)/(point1.x-point2.x)+point1.y,1);
		// ????
		if(result.y<0)
			result.y=fabs(result.y)+2;
		else if(result.y>180)
			result.y=180-(result.y-180)-2;
		else ;
	}
	return result;
}
****************************************/
///////////////////////////////////////////////////////
/****************************************
注释目的：测试函数有无用到
注释时间：2021 - 8 - 7
dbPOINT  CDecisionMakingx::filter(dbPOINT ball,int i)
{
	dbPOINT result;
	int num=1,level=1;
	for(int a=1;a<=num;a++)
		level*=10;
	result.x=(int)(ball.x*level);
	result.x/=level;
	result.y=(int)(ball.y*level);
	result.y/=level;
	
	return result;
}

注释目的：测试函数有无用到
注释时间：2021-8-7
///////////////////////////////////////////////////////
double  CDecisionMakingx::filter(double ball,int i)
{
	int num=1,level=1;
	for(int a=1;a<=num;a++)
		level*=10;
	ball=(int)(ball*level);
	ball/=level;
	
	return ball;
}
****************************************/
//////////优化机器人管理 (固化后卫)////////////
void CDecisionMakingx::bestManager()
{
	static  int ii=0,i27=0,i22=0;
	static  int  robotchar32=0,robotchar33=0,robotchar27=0,robotchar22=0;
	int i,k,count,count27,count22;
	int  bestResult[5];//优化结果
	//////////////////固定后卫的处理//////////////////
	for(i=0;i<ROBOTAMOUNT;i++)
	{
		bestResult[i]=0;
	}
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		bestResult[i]=currentResult[i];
	}
	//查出是否有两车执行后卫
	count=0;
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		if(currentForm[i]==32)
			count++;
		if(currentForm[i]==33)
			count++;
	}
	
	////////////////////////////////////////////////////////
	
	if(charrobot==1&&count==2&&ForbinCount==0)
	{   
		//////////////////////查出两后卫的车号/////////////////////
		if(ii==0)
		{
			for(k=1;k<ROBOTAMOUNT;k++)
			{
				if(bestResult[k]==32)
				{
					robotchar32=k;
				}
				if(bestResult[k]==33)
				{
					robotchar33=k;
				}
			}
			ii++;          
		}
		else
		{ 
			//查出32号角色是否被替换//
			for(i=1;i<ROBOTAMOUNT;i++)
			{
				if(i==robotchar32)
					continue;
				else 
				{
					if(bestResult[i]==32)
					{
						bestResult[i]=bestResult[robotchar32];
						bestResult[robotchar32]=32;
					}
				}
			}
			//查出33号角色是否被替换//
			for(i=1;i<ROBOTAMOUNT;i++)
			{
				if(i==robotchar33)
					continue;
				else 
				{
					if(bestResult[i]==33)
					{
						bestResult[i]=bestResult[robotchar33];
						bestResult[robotchar33]=33;
					}	
				}
			}
			ii++; 
		}
		bestResult[robotchar32]=32;
		bestResult[robotchar33]=33;
		for(i=1;i<ROBOTAMOUNT;i++)
		{
			currentResult[i]=bestResult[i];
		}	
	}
	else
	{   
		robotchar32=0;
		robotchar33=0;  
		ii=0;
		for(i=0;i<ROBOTAMOUNT;i++)
			currentResult[i]=bestResult[i];  
	}
	
	////////////27角色的处理/////////////////////////////////
	for(i=0;i<ROBOTAMOUNT;i++)
	{
		bestResult[i]=0;
	}
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		bestResult[i]=currentResult[i];
	}
	//查出是否有车执行27
	count27=0;
	
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		if(currentForm[i]==27)
			count27++;
	}
	int j=0;
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		if(130<Robot[i].y&&Robot[i].y<140&&Robot[i].x<40)
		{
			j=1;
		}
	}
	if(count27==1&&j==1&&ForbinCount==0)//
	{
		if(i27==0)
		{
			for(k=1;k<ROBOTAMOUNT;k++)
			{
				if(bestResult[k]==27)
				{
					robotchar27=k;
				}
				
			}
			i27++;          
		}
		else
		{
			//查出27号角色是否被替换//
			for(i=1;i<ROBOTAMOUNT;i++)
			{
				if(i==robotchar27)
					continue;
				else 
				{
					if(bestResult[i]==27)
					{
						bestResult[i]=bestResult[robotchar27];
						bestResult[robotchar27]=27;
					}
				}
			}
			i27++;
		}
		bestResult[robotchar27]=27;
		for(i=1;i<ROBOTAMOUNT;i++)
		{
			currentResult[i]=bestResult[i];
		}
	}
	else
	{
		robotchar27=0;  
		i27=0;
		for(i=0;i<ROBOTAMOUNT;i++)
			currentResult[i]=bestResult[i];  
	}
	////////////22角色的处理/////////////////////////////////
	for(i=0;i<ROBOTAMOUNT;i++)
	{
		bestResult[i]=0;
	}
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		bestResult[i]=currentResult[i];
	}
	//查出是否有车执行22
	count22=0;
	
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		if(currentForm[i]==22)
			count22++;
	}
	int m=0;
	for(i=1;i<ROBOTAMOUNT;i++)
	{
		if(40<Robot[i].y&&Robot[i].y<50&&Robot[i].x<40)
		{
			m=1;
		}
	}
	if(count22==1&&m==1&&ForbinCount==0)
	{
		if(i22==0)
		{
			for(k=1;k<ROBOTAMOUNT;k++)
			{
				if(bestResult[k]==22)
				{
					robotchar22=k;
				}	
			}
			i22++;          
		}
		else
		{
			//查出27号角色是否被替换//
			for(i=1;i<ROBOTAMOUNT;i++)
			{
				if(i==robotchar22)
					continue;
				else 
				{
					if(bestResult[i]==22)
					{
						bestResult[i]=bestResult[robotchar22];
						bestResult[robotchar22]=22;
					}
				}
			}
			i22++;
		}
		bestResult[robotchar22]=22;
		for(i=1;i<ROBOTAMOUNT;i++)
		{
			currentResult[i]=bestResult[i];
		}
	}
	else
	{
		robotchar22=0;  
		i22=0;
		for(i=0;i<ROBOTAMOUNT;i++)
			currentResult[i]=bestResult[i];  
	}
}


//-------------------------------更新小车轮速值------------------------------
//机器人动作执行
void CDecisionMakingx::actProcess()
{
				//下面两段一次只能运行一段，比赛中用第一段，单调如测摩擦、选车来射门等用第二段

				//比赛用程序段
	            //-----
				
				int i; 
				for(i=1;i<=5;i++)
				{
					rbV[i].LeftValue = rbV[i].RightValue = 0;
				}
				currentResult[5]=12; //5号车守门
				if(!m_decisionparamter.CharNo)//在测试界面上有对应的对话框，默认值为0
				{
					for(i=1;i<=ROBOTAMOUNT;i++)
					{
						charInterpret(i,currentResult[i], &rbV[i]);

						//如果加入预测功能并整合进攻角色,使用下面代码段
						//if(currentResult[i]==1||currentResult[i]==2)
						//{
						//	charInterpret(i, 207, &rbV[i]);
						//}
						//else
						//{
						//	charInterpret(i, currentResult[i], &rbV[i]);
						//}
					}
				}
				//
 			    //-----
	
				//下面的程序用于单调
				// 测摩擦一般用 case 202，车不需要，可以任意用几号
				// 测其他如选车射门，case 11，车从1号测到4号，五号车一般是守门员
				// 具体case可以看下面的角色解释函数
                //-----
				// 
 			    //charInterpret(1,204,&rbV[1]);//调用角色解释函数
				// 
 		        //-----

			  if(!IsStart)
  					return;
			  
//  	static	double	ti=0;
//  	ti++;
//  	if (ti<=80)
//  	{
//  	rbV[1].LeftValue=100;
//   						rbV[1].RightValue=100;
//  	}
//  	else
//  	{
//  		rbV[1].LeftValue=0;
//  						rbV[1].RightValue=0;
// 	}
// 	double	xxx=decisiondata[0][0];
//   		 	charInterpret(1,2,&rbV[1]);
//					 	charInterpret(3,15,&rbV[3]);
		// 	double	xxx=ball.x;
		// 	double	yyy=ball.y;
//	BoundPushBall(Robot[3],ball,rbV[3]);
//			double	pp=distRobot2Pt(Robot[1],ball);
// 		 static	int	zhuangqiangshijian=0;		
// 			zhuangqiangshijian++;
// 		 				if (zhuangqiangshijian>100)
// 						{
// 						rbV[1].LeftValue=30;
// 						rbV[1].RightValue=-30;
// 						
// 						}
// 		  				if (zhuangqiangshijian>200)
// 						{
// 						rbV[1].LeftValue=0;
// 						rbV[1].RightValue=0;
// 						zhuangqiangshijian=0;
// 		 				}									 	
}
//角色解释函数	
void CDecisionMakingx::charInterpret(int robotNo,int charNo,dbLRWheelVelocity *rbV)//robotNo/小车车号   //charNo/角色号  //rbV是个数组，存放几组左右轮速，对映的是对应车号的小车左右轮速
{
	int flag_1=0 , down=0;
	if(oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
		down = 1;
	else if(oldBallPt[0].y < oldBallPt[3].y && oldBallPt[3].y < oldBallPt[6].y)
		down = -1;
	if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
		flag_1 = 1;//向我方球门前进

	switch (charNo)  //pt是自己定义的点（结构体，存储位置信息）
	{
	case 201://测试车拨球时车球距离
		{
			if (distRobot2Pt(Robot[robotNo], ball) < decisiondata[0][0]) //7.2
			{
				rbV->LeftValue = -30;
				rbV->RightValue = 30;
			}
			else
				rbV->LeftValue = rbV->RightValue = 0;
		}
		break;
	case 202://测试摩擦参数用
		{
			static dbPOINT ballpt1;
			double show;
			if(cstime==10)//从第十针开始测
			{
				show=ballCharacter.velocity;
				ballpt1.x=ball.x;
				ballpt1.y=ball.y;
			}
			if (cstime<=99)
			{
				mocadizeng[cstime]=ballCharacter.velocity;
				disdizeng[cstime]=cn_2PointsDist(ballpt1,ball);
			}
			if (cstime==90)
			{
				FILE *fpp;
				fpp=fopen("moca.txt","a+");//"w"行不？   将fpp定义成全局变量行不？
				
				fprintf(fpp,"moca=%lf;\n\n\n",(mocadizeng[10]-mocadizeng[90])/disdizeng[90]);//测90帧
			}
			cstime++;				
		}
		break;
	case 203://走直线--（注释部分为直线增强功能）
		{
		dbPOINT Target[2];
		double speede = 0;
		double Sno = 0;
		double angle = 0, angle0 = 0;
		Sno = 80;
		Target[0].x = 180;
		Target[0].y = 90;

		/*rbV->LeftValue = 20;
		rbV->RightValue = 20;*/

		//Target[1].x = Robot[robotNo].x;
		//Target[1].y = Robot[robotNo].y;
		//speede = 5 * (Target[0].y - Robot[robotNo].y);
		//angle = cn_LineAngle(Target[1], Target[0]);//车到目标点连线的夹角
		//angle = cn_AngleTrim2PI(angle);
		//angle0 = cn_AngleTrim2PI(Robot[robotNo].theta);
		//angle = angle - angle0;//车与目标点连线的夹角与车向角之差,正值是逆时针旋转

		//rbV->LeftValue = Sno - speede;
		//rbV->RightValue = Sno + speede;

		if (distRobot2Pt(Robot[robotNo], Target[0]) > distError)
		{
			ToPositionPD(&Robot[robotNo], Target[0], 80, 0, rbV);
		}
		else
		{
			rbV->LeftValue = 0;
			rbV->RightValue = 0;
		}

		//if (Robot[robotNo].x > 110)
		//{
		//	rbV->LeftValue = 0;
		//	rbV->RightValue = 0;
		//}
		
		//rbV->LeftValue -= 10*angle;
		//rbV->RightValue += 10*angle;

		//if (Robot[robotNo].x > 196)
		//{
		//	rbV->LeftValue = 0;
		//	rbV->RightValue = 0;
		//}
		//----------------------------------------
		//else if (Robot[robotNo].y > 90)
		//{
		//	rbV->LeftValue = Sno++;
		//	rbV->RightValue = Sno;
		//}
		//else if (Robot[robotNo].y < 90)
		//{
		//	rbV->LeftValue = Sno;
		//	rbV->RightValue = Sno++;
		//}

		}
		break;
	case 204://测试程序(qiusubi)
		{
			//BOOL flag_1 = 0, down = 0;
			//if (oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
			//	flag_1 = 1;//球向我方运动
			//else if (oldBallPt[0].x < oldBallPt[3].x && oldBallPt[3].x < oldBallPt[6].x)
			//	flag_1 = -1;
			//if (oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
			//	down = 1;//球向下运动
			//else if (oldBallPt[0].y < oldBallPt[3].y && oldBallPt[3].y < oldBallPt[6].y)
			//	down = -1;
			//rbV->LeftValue= -flag_1*ballCharacter.velocity*77/2;//用此公式小车刚好能跟上小球的速度，曝光13000
			//rbV->RightValue=-flag_1*ballCharacter.velocity*77/2;

			//rbV->LeftValue = -flag_1*ballCharacter.velocity * qiusubi;//qiusubi取的是两个曝光下的平均，在曝光13000下会略快于小球
			//rbV->RightValue = -flag_1*ballCharacter.velocity * qiusubi;

			//10-7 qiusubi 42 略大 车速>球速
			static int time = 0;

			time++;
			if (time < timelimit)
			{
				rbV->LeftValue = (ballCharacter.velocity * qiusubi * time / timelimit) * cos(ballCharacter.angle)+5;
				rbV->RightValue = (ballCharacter.velocity * qiusubi * time / timelimit) * cos(ballCharacter.angle)+5;
			}
			else
			{
				rbV->LeftValue = (ballCharacter.velocity * qiusubi) * cos(ballCharacter.angle)+5;
				rbV->RightValue = (ballCharacter.velocity * qiusubi) * cos(ballCharacter.angle)+5;
			}

			if (Robot[robotNo].x > 215)
			{
				rbV->LeftValue = 0;
				rbV->RightValue = 0;
			}

			//时间调试
			//if (jilunum == 0)
			//{
			//	jilunum++;
			//	z_time = 40;
			//}
			//else
			//{
			//	if (z_time != 0)
			//	{
			//		rbV->RightValue = rbV->LeftValue = 50;
			//	}
			//	else
			//	{
			//		rbV->RightValue = rbV->LeftValue = 0;
			//	}
			//}
		}
		break;
	case 205://转 "8" 字
		{
		static int quanflag = 0;
		dbPOINT pt[3];
		dbPOINT C[2];
		double R = 40;
		double S = 10;//(Robot[robotNo].x - (110 - 2 * R) + 16)*0.25;
		double distError2 = 3.5;
		double xError = 0.5;
		double Angle0;
		Angle0 = cn_AngleTrim2PI(Robot[robotNo].theta);
		pt[0].x = 110;
		pt[0].y = 90;
		pt[1].x = 110 - 2*R;
		pt[1].y = 90;
		pt[2].x = 110 + 2*R;
		pt[2].y = 90;
		C[0].x = 110 - R;
		C[0].y = 90;
		C[1].x = 110 + R;
		C[1].y = 90;
		if (quanflag == 0)
		{
			if (Angle0 > Pi*270/180 - m_AngleParameter.AngleError && Angle0 < Pi * 270 / 180 + m_AngleParameter.AngleError)//distRobot2Pt(Robot[robotNo], pt[1]) > distError2) //&& Robot[robotNo].x < pt[1].x + xError)
			{
				quanflag = 1;
			}
			else
			{
				Circle2point(&Robot[robotNo], C[0], R, S, rbV);//Circle(R, S, rbV);
			}
		}
		if (quanflag == 1)
		{
			//---
			//rbV->LeftValue = 0;
			//rbV->RightValue = 0;
			//---

			if (Angle0 > Pi * 90 / 180 - m_AngleParameter.AngleError && Angle0 < Pi * 90 / 180 + m_AngleParameter.AngleError)//distRobot2Pt(Robot[robotNo], pt[0]) > distError2) //&& Robot[robotNo].x < pt[0].x + xError && Robot[robotNo].x > pt[0].x - xError)
			{
				quanflag = 2;
			}
			else
			{
				Circle2point(&Robot[robotNo], C[0], R, S, rbV);//Circle(R, S, rbV);
		    }
		}
		if (quanflag == 2)
		{
			if (Angle0 > Pi * 270 / 180 - m_AngleParameter.AngleError && Angle0 < Pi * 270 / 180 + m_AngleParameter.AngleError)//distRobot2Pt(Robot[robotNo], pt[2]) > distError2) //&& Robot[robotNo].x > pt[2].x - xError
			{
				quanflag = 3;
			}
			else
			{
				Circle2point(&Robot[robotNo], C[1], -R, S, rbV);
			}
		}
		if (quanflag == 3)
		{
			if (Angle0 > Pi * 90 / 180 - m_AngleParameter.AngleError && Angle0 < Pi * 90 / 180 + m_AngleParameter.AngleError)//distRobot2Pt(Robot[robotNo], pt[0]) > distError2) //&& Robot[robotNo].x < pt[0].x + xError && Robot[robotNo].x > pt[0].x - xError)
			{
				quanflag = 4;
				rbV->LeftValue = 0;
				rbV->RightValue = 0;
			}
			else
			{
				Circle2point(&Robot[robotNo], C[1], -R, S, rbV);//Circle(-R, S, rbV);
			}
		}
		}
		break;
	case 206://单向拦截
		{
			//dbPOINT robot_now;
			//double Angle, Angle0, Difference;
			BOOL flag_1 = 0, down = 0;
			if (oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
				flag_1 = 1;//球向我方运动
			if (oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
				down = 1;//球向下运动

			if ( (ball.x < 110 + distError) && (ball.x > 110 - distError) && flag_pro_ok == 0 && flag_1 == 1)
			{
				forcastball_long(&pro_ball0);//预测目标点
				z_time = 120;
				flag_pro_ok = 1;
				flag_pro = 0;
			}

			if (flag_pro_ok == 1)
			{

				if (flag_pro == 0 && distRobot2Pt(Robot[robotNo], pro_ball0.proBall) > 2*distError)
				{
					//---预测点修正
					//
					forcastball_long(&pro_ball1, 'z', z_time);
					if (cn_2PointsDist(pro_ball0.proBall, pro_ball1.proBall) > 2*distError && repro_count < 120)
					{
						pro_ball0 = pro_ball1;
						repro_count++;
					}
					//
					//---

					ToPositionPD(&Robot[robotNo], pro_ball0.proBall, 80, 0, rbV);//qiusubi * pro_ball0.velocity
					pro_AvoidBall(&Robot[robotNo], ball, pro_ball0.proBall, rbV);
				}
				else
				{
					TurnToPointPD(&Robot[robotNo], ball, 0, rbV);

					//robot_now.x = Robot[robotNo].x;
					//robot_now.y = Robot[robotNo].y;
					//PointToPointDirectionAngle(robot_now, ball, &Angle);
					//Angle = cn_AngleTrim2PI(Angle);
					//Angle0 = cn_AngleTrim2PI(Robot[robotNo].theta);
					//Difference = Angle0 - Angle;
					//Difference = cn_AngleTrim2PI(Difference);
					
					if (z_time == 0)//distRobot2Pt(Robot[robotNo], ball) < 15) //(Difference < Pi*30/180 && Difference > Pi*330/180) || (Difference < Pi * 210 / 180 && Difference > Pi * 150 / 180) )
					{
						flag_pro = 1;
						flag_pro_ok = 0;
						repro_count = 0;
					}

				}

			}
			else
			{
				rbV->LeftValue = rbV->RightValue = 0;
	
				//	Vect_MidShoot1(Robot[robotNo], ball, rbV);
				//	if ((Robot[robotNo].x < wallleft + decisiondata[2][0]) || (Robot[robotNo].x > wallright - decisiondata[2][0]) || (Robot[robotNo].y > walltop - decisiondata[2][0]) || (Robot[robotNo].y < wallbottom + decisiondata[2][0]))
				//	{
				//		zhuangqiangshijian++;
				//		if (zhuangqiangshijian > 40)
				//		{
				//			BoundPushBall(Robot[robotNo], ball, *rbV);
				//			AvoidSelfRobots(&Robot[robotNo], ball, 65, rbV);
				//		}
				//		if (zhuangqiangshijian > 40 + decisiondata[2][3])
				//		{
				//			zhuangqiangshijian = 0;
				//		}
				//	}

			}
		}
		break;
	case 207://沿预测点规划曲线跑车+进攻角色整合<拦截/抢球/射门> 之后的优化方向：将突发情况考虑进去
		{
			int pro_directionFlag = -1;
			repro_ok = 1;//允许修正
			int jishi_z = 71;//预测帧数*
			int ball_AreaNo = GetBoundAreaNo(ball);//大致获得球所在的区
			dbPOINT run_p{ 0, 0 };
			BOOL flag_1 = 0, down = 0, knock_wall = 0;
			if (oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
				flag_1 = 1;//球向我方运动
			if (oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
				down = 1;//球向下运动
			
			//初始预测条件
			if (ball.x > 40 && ball.x < 180 && distRobot2Pt(Robot[robotNo], ball) < 30 && distRobot2Pt(Robot[robotNo], ball) > 10 && (((ball.y > 160 - distError) && down==0) || ((ball.y < 20 + distError) && down==1)) && flag_pro_ok == 0)
			{
				if (jilunum == 0)//记录小车此时的位置
				{
					Robo_p0.x = Robot[robotNo].x;
					Robo_p0.y = Robot[robotNo].y;
					jilunum++;
				}
				pro_directionFlag = forcastball_long2(&pro_ball0, 'z', jishi_z, &P_line);//预测目标点
				z_time = jishi_z;//倒计时帧*
				flag_pro_ok = 1;//关闭初始预测入口
				flag_pro = 0;//执行预测运动置于未完成位
				knock_num = 0;
				if (flag_1 == 1 && pro_directionFlag == 1)
				{
					isLorQ = 'Q';
				}
				else if (flag_1 == 1 && pro_directionFlag == -1)
				{
					isLorQ = 'L';
				}
				else if (flag_1 == 0 && pro_directionFlag == -1)
				{
					isLorQ = 'Q';
				}
				else if (flag_1 == 0 && pro_directionFlag == 1)
				{
					isLorQ = 'L';
				}
			}

			//抢球
			if (flag_pro_ok == 1 && isLorQ == 'Q')
			{
				if (isYknock==0 && (((ball.y > 177.0 - 1.0) && down == 0) || ((ball.y < 3.0 + 1.0) && down == 1)))//((oldBallPtv[0].y > oldBallPtv[3].y && oldBallPtv[3].y > oldBallPtv[6].y && oldBallPtv[7].y < oldBallPtv[10].y && oldBallPtv[10].y < oldBallPtv[13].y) || (oldBallPtv[0].y < oldBallPtv[3].y && oldBallPtv[3].y < oldBallPtv[6].y && oldBallPtv[7].y > oldBallPtv[10].y && oldBallPtv[10].y > oldBallPtv[13].y))
				{
					knock_wall = 1;//球撞墙了
					isYknock = 1;
					knock_num++;
					repro_ok = 0;//碰撞点禁止修正<目前未使用>
				}
				if (isXknock == 0 && (((ball.x > 217.0 - 1.0) && flag_1 == 0) || ((ball.x < 3.0 + 1.0) && flag_1 == 1)) && (ball.y > 111 || ball.y < 69))//((oldBallPtv[0].x > oldBallPtv[3].x && oldBallPtv[3].x > oldBallPtv[6].x && oldBallPtv[7].x < oldBallPtv[10].x && oldBallPtv[10].x < oldBallPtv[13].x) || (oldBallPtv[0].x < oldBallPtv[3].x && oldBallPtv[3].x < oldBallPtv[6].x && oldBallPtv[7].x > oldBallPtv[10].x && oldBallPtv[10].x > oldBallPtv[13].x))
				{
					knock_wall = 1;//球撞墙了
					isXknock = 1;
					knock_num++;
					repro_ok = 0;//碰撞点禁止修正<目前未使用>
				}
				
				if (flag_pro == 0 && distRobot2Pt(Robot[robotNo], pro_ball0.proBall) > 3.5 * distError && z_time != 0)
				{
					forcastball_long2(&pro_ball1, 'z', z_time, &P_line);

					if (repro_count < jishi_z)//*cn_2PointsDist(pro_ball0.proBall, pro_ball1.proBall) > distError
					{
						pro_ball0 = pro_ball1;
						repro_count++;
					}

					//获得小车的运动轨迹
					B_line = bezier(Robo_p0, &P_line, pro_ball0.proBall, jishi_z+2);
					//确定跑点
					run_p = B_line[jishi_z-z_time+1];
					//边界处理
					if (run_p.x < 8.0)
					{
						run_p.x = 8.0;
					}
					if (run_p.x > 212.0)
					{
						run_p.x = 212.0;
					}
					if (run_p.y < 8.0)
					{
						run_p.y = 8.0;
					}
					if (run_p.y > 172.0)
					{
						run_p.y = 172.0;
					}
					//避免跑入禁区
					if (run_p.x < 40 && run_p.y > 45 && run_p.y < 135)
					{
						if (Robot[robotNo].y > 110)
						{
							run_p = { 40, 135 };
						}
						else if (Robot[robotNo].y < 110)
						{
							run_p = { 40, 45 };
						}
						else
						{
							run_p = { 40, 110 };
						}
					}
					//沿着轨迹运动
					ToPositionPD(&Robot[robotNo], run_p, 70, 52, rbV);//*-*pro_ball0.velocity*77/2
				}
				else
				{
					TurnToPointPD(&Robot[robotNo], ball, 0, rbV);

					if (z_time <= 5 || distRobot2Pt(Robot[robotNo], pro_ball0.proBall) < 3.5 * distError)// distRobot2Pt(Robot[robotNo], ball) < 7.5)
					{
						flag_pro = 1;
						flag_pro_ok = 0;
						isXknock = 0;
						isYknock = 0;
						repro_count = 0;
						knock_num = 0;
						jilunum = 0;
						P_line.clear();
						std::vector<dbPOINT>().swap(P_line);
						B_line.clear();
						std::vector<dbPOINT>().swap(B_line);
					}

				}
			}
			//拦截
			else if (flag_pro_ok == 1 && isLorQ == 'L')
			{
				if (flag_pro == 0 && distRobot2Pt(Robot[robotNo], pro_ball0.proBall) > 3.5 * distError && z_time != 0)
				{
					//---普通的预测点修正
					//
					forcastball_long(&pro_ball1, 'z', z_time);

					if (repro_count < jishi_z)//*cn_2PointsDist(pro_ball0.proBall, pro_ball1.proBall) > distError
					{
						pro_ball0 = pro_ball1;
						repro_count++;
					}
					//if (cn_2PointsDist(pro_ball0.proBall, pro_ball1.proBall) > 2 * distError && repro_count < 120)
					//{
					//	pro_ball0 = pro_ball1;
					//	repro_count++;
					//}
					//
					//---

					if (pro_ball0.proBall.x < 8.0)
					{
						pro_ball0.proBall.x = 8.0;
					}
					if (pro_ball0.proBall.x > 212.0)
					{
						pro_ball0.proBall.x = 212.0;
					}
					if (pro_ball0.proBall.y < 8.0)
					{
						pro_ball0.proBall.y = 8.0;
					}
					if (pro_ball0.proBall.y > 172.0)
					{
						pro_ball0.proBall.y = 172.0;
					}
					//避免跑入禁区
					if (pro_ball0.proBall.x < 40 && pro_ball0.proBall.y > 45 && pro_ball0.proBall.y < 135)
					{
						if (Robot[robotNo].y > 110)
						{
							pro_ball0.proBall = { 40, 135 };
						}
						else if (Robot[robotNo].y < 110)
						{
							pro_ball0.proBall = { 40, 45 };
						}
						else
						{
							pro_ball0.proBall = { 40, 110 };
						}
					}
					ToPositionPD(&Robot[robotNo], pro_ball0.proBall, 70, 35, rbV);//qiusubi * pro_ball0.velocity
					pro_AvoidBall(&Robot[robotNo], ball, pro_ball0.proBall, rbV);
				}
				else
				{
					TurnToPointPD(&Robot[robotNo], ball, 0, rbV);

					if (z_time <= 5 || distRobot2Pt(Robot[robotNo], pro_ball0.proBall) < 3.5 * distError)//distRobot2Pt(Robot[robotNo], ball) < 15) //(Difference < Pi*30/180 && Difference > Pi*330/180) || (Difference < Pi * 210 / 180 && Difference > Pi * 150 / 180) )
					{
						flag_pro = 1;
						flag_pro_ok = 0;
						repro_count = 0;
						jilunum = 0;
					}

				}
			}
			//射门
			else
			{
				//功能调试用
				//---
				//rbV->LeftValue = rbV->RightValue = 0;
				//---
				
				//比赛调试用
				// ---
				switch (ball_AreaNo)
				{
				case 1:
				case 2:
				case 3:
				case 4:
				case 5:
				case 6:
					{
						double dJiontPt_y;//x=35与车球连线的交点y坐标
						dbPOINT pt;
						dJiontPt_y = (35 - ball.x) * (Robot[robotNo].y - ball.y) / (Robot[robotNo].x - ball.x) + ball.y;
						//避免小车进入禁区，绕禁区跑，接近球，再推球
						if (dJiontPt_y > 50 && dJiontPt_y < 130 && (ball.x - 35) * (Robot[robotNo].x - 35) < 0)
						{
							if (Robot[robotNo].x < 35 && Robot[robotNo].y < 130 && Robot[robotNo].y>50)//如果小车在禁区中
							{
								pt.x = 40;
								if (ball.y > 90)
									pt.y = 135;
								else
									pt.y = 45;
								if (distRobot2Pt(Robot[robotNo], pt) > distError)
									ToPositionPD(&Robot[robotNo], pt, 80, 35, rbV);//Robot之所以用引用是因为移动过程中小车的位姿也在不断变化，需要实时更新的位姿值而不仅仅是刚开始的位姿
								else
									TurnToPointPD(&Robot[robotNo], ball, 0, rbV);//让小车头朝向球
							}
							else//如果小车不在禁区且直线接近球会进去禁区
							{
								if (dJiontPt_y > 90)
								{
									pt.x = 40;
									pt.y = 135;
								}
								else
								{
									pt.x = 40;
									pt.y = 45;
								}
								if (distRobot2Pt(Robot[robotNo], pt) > distError)
									ToPositionPD(&Robot[robotNo], pt, 80, 35, rbV);
								else
									TurnToPointPD(&Robot[robotNo], ball, 0, rbV);
							}
						}
						else
						{
							BoundPushBall(Robot[robotNo], ball, *rbV);//推球函数(case1主要功能函数)
							AvoidSelfRobots(&Robot[robotNo], ball, 65, rbV);
						}
					}
					break;
				case 7:
				case 8:
					{
						double dx, dy, angle;
						dx = Robot[robotNo].x - ball.x;
						dy = Robot[robotNo].y - ball.y;
						angle = atan2(dy, dx);
						Vect_MidShoot1(Robot[robotNo], ball, rbV);
						if ((Robot[robotNo].x < wallleft + decisiondata[2][0]) || (Robot[robotNo].x > wallright - decisiondata[2][0]) || (Robot[robotNo].y > walltop - decisiondata[2][0]) || (Robot[robotNo].y < wallbottom + decisiondata[2][0]))
						{
							zhuangqiangshijian++;
							if (zhuangqiangshijian > 40)
							{
								BoundPushBall(Robot[robotNo], ball, *rbV);
								AvoidSelfRobots(&Robot[robotNo], ball, 65, rbV);
							}
							if (zhuangqiangshijian > 40 + decisiondata[2][3])
							{
								zhuangqiangshijian = 0;
							}
						}
					}
					break;
				default:
					{
						rbV->LeftValue = rbV->RightValue = 0; 
					}
					break;
				}
				//---
			}
		}
		break;
	case 208://207循迹运动<贝塞尔曲线>
		{
		int jixianzhen = 71;
		if (jilunum == 0)//记录小车此时的位置
		{
			Robo_p0.x = Robot[robotNo].x;
			Robo_p0.y = Robot[robotNo].y;
			jilunum++;
			z_time = jixianzhen;
		}
		else
		{
			dbPOINT run_p{ 0, 0 };
			B_line = bezier2(Robo_p0, { 145, 3 }, { 160, 12 }, jixianzhen+2);
			run_p = B_line[jixianzhen - z_time + 1];
			//边界处理
			if (run_p.x < 8.0)
			{
				run_p.x = 8.0;
			}
			if (run_p.x > 212.0)
			{
				run_p.x = 212.0;
			}
			if (run_p.y < 8.0)
			{
				run_p.y = 8.0;
			}
			if (run_p.y > 172.0)
			{
				run_p.y = 172.0;
			}
			if (distRobot2Pt(Robot[robotNo], { 160, 12 }) > 3 * distError && z_time != 0)
				ToPositionPD(&Robot[robotNo], run_p, 70, 50, rbV);
			else
			{
				rbV->LeftValue = rbV->RightValue = 0;
				//jilunum = 0;
			}
		}
		}
		break;
	case 0://静止
		{
			rbV->LeftValue = rbV->RightValue = 0;
		}
		break;
	case 1://边线推球
		{
			double dJiontPt_y;//x=35与车球连线的交点y坐标
			dbPOINT pt;
			dJiontPt_y = (35-ball.x)*(Robot[robotNo].y-ball.y)/(Robot[robotNo].x-ball.x)+ball.y;
			
			//避免小车进入禁区，绕禁区跑，接近球，再推球
			if(dJiontPt_y>50&&dJiontPt_y<130&&(ball.x-35)*(Robot[robotNo].x-35)<0)
			{
				if(Robot[robotNo].x<35&&Robot[robotNo].y<130&&Robot[robotNo].y>50)//如果小车在禁区中
				{
					pt.x = 40;
					if(ball.y>90)
						pt.y = 135;
					else
						pt.y = 45;
					
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
						ToPositionPD(&Robot[robotNo],pt,80,35,rbV);//Robot之所以用引用是因为移动过程中小车的位姿也在不断变化，需要实时更新的位姿值而不仅仅是刚开始的位姿
					else
						TurnToPointPD(&Robot[robotNo],ball,0,rbV);//让小车头朝向球
				}
				else//如果小车不在禁区且直线接近球会进去禁区
				{
					if(dJiontPt_y>90)
					{
						pt.x = 40;
						pt.y = 135;
					}
					else
					{
						pt.x = 40;
						pt.y = 45;
					}
					
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
						ToPositionPD(&Robot[robotNo],pt,80,35,rbV);
					else
						TurnToPointPD(&Robot[robotNo],ball,0,rbV);
				}
			}
			else
			{
				BoundPushBall(Robot[robotNo],ball,*rbV);//推球函数(case1主要功能函数)
				AvoidSelfRobots(&Robot[robotNo],ball,65,rbV);
			}
		}
		break;
	case 2:///防撞墙射门
		{
			double dx,dy,angle;
			dx = Robot[robotNo].x-ball.x;
			dy = Robot[robotNo].y-ball.y;
			angle=atan2(dy,dx);
			Vect_MidShoot1(Robot[robotNo],ball,rbV);
			if ((Robot[robotNo].x<wallleft+decisiondata[2][0])||(Robot[robotNo].x>wallright-decisiondata[2][0])||(Robot[robotNo].y>walltop-decisiondata[2][0])||(Robot[robotNo].y<wallbottom+decisiondata[2][0]))
			{
		 			zhuangqiangshijian++;
		 			if (zhuangqiangshijian>40)
						{
							BoundPushBall(Robot[robotNo],ball,*rbV);
							AvoidSelfRobots(&Robot[robotNo],ball,65,rbV);	
						}
		  			if (zhuangqiangshijian>40+decisiondata[2][3])
						{
							zhuangqiangshijian=0;
		 				}									 	
			}
		}
		break;
	case 3://扫球
		{	
			double dJiontPt_y;
			dbPOINT pt;
			dJiontPt_y = (35-ball.x)*(Robot[robotNo].y-ball.y)/(Robot[robotNo].x-ball.x)+ball.y;
			
			if(dJiontPt_y>50&&dJiontPt_y<130&&(ball.x-35)*(Robot[robotNo].x-35)<0)
			{
				if(Robot[robotNo].x<35&&Robot[robotNo].y<130&&Robot[robotNo].y>50)
				{
					pt.x = 40;
					if(ball.y>130)
					{
						pt.y = 135;
						if(distRobot2Pt(Robot[robotNo],pt)>distError)
							ToPositionPD(&Robot[robotNo],pt,80,35,rbV);
						else
							TurnToPointPD(&Robot[robotNo],ball,0,rbV);
					}
					else if(ball.y<50)
					{
						pt.y = 45;
						if(distRobot2Pt(Robot[robotNo],pt)>distError)
							ToPositionPD(&Robot[robotNo],pt,80,35,rbV);
						else
							TurnToPointPD(&Robot[robotNo],ball,0,rbV);
					}
					else
						ClearBall(&Robot[robotNo],ball,rbV);
				}
				else//
				{
					if(dJiontPt_y>90)
					{
						pt.x = 40;
						pt.y = 135;
					}
					else
					{
						pt.x = 40;
						pt.y = 45;
					}
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
						ToPositionPD(&Robot[robotNo],pt,80,35,rbV);
					else
						TurnToPointPD(&Robot[robotNo],ball,0,rbV);
				}
			}
			else
			{
				ClearBall(&Robot[robotNo],ball,rbV);
				AvoidSelfRobots(&Robot[robotNo],ball,65,rbV);
			}
		}
		break;
	case 4://专职后卫
		{
			dbPOINT target,pt;
			////////////////////球近时旋转////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<30&&ball.x>15)
			{	
				if(ball.y>Robot[robotNo].y)
				{
					rbV->LeftValue = 25;
					rbV->RightValue = -25;
				}
				else
				{
					rbV->LeftValue = -25;
					rbV->RightValue = 25;
				}
			}
			else
			{
				target.x = 20;
				if(ball.x<35)
				{
					target.y = ball.y;
				}
				else if(ball.x<60 && flag_1==1)
				{
					dbPOINT goal;
					Formulation formu;
					formu.a = 1;
					formu.b = 0;
					formu.c = 0;
					if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.y<115&&goal.y>65)
					{
						formu.c = -23;
						cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);//两直线交点
						target.y = goal.y;
						////////////////
						
						if(defendmount==0)
						{
							target.y = target.y+3;
						}
					}
					else//球来线与防线无交点 或 交点在球门区外
					{
						target.y = (ball.y-90)*target.x/ball.x+90;
					}
				}
				else //球停或球去||ball.x>110
				{
					target.y = (ball.y-90)*target.x/ball.x+90;
				}
				if(target.y<60)
					target.y = 60;
				if(target.y>120)
					target.y = 120;
				
				if(distRobot2Pt(Robot[robotNo],target) > distError)
					ToPositionPDGoal(&Robot[robotNo],target,60,0,rbV);
				else
				{
					if(Robot[robotNo].theta < Pi)
						TurnToAnglePD(&Robot[robotNo],Pi/2,NOCLOCK,rbV);
					else
						TurnToAnglePD(&Robot[robotNo],3*Pi/2,NOCLOCK,rbV);
				}
				
				//////////////////////////向两边推球////////////////////
				if(target.y>90 && ball.y>Robot[robotNo].y&&ball.y<125&&ball.x<24&&ball.x>16)
				{
					pt.x = 25;
					pt.y = 140;
					ToPositionNew(&Robot[robotNo],ball,pt,70,2,rbV);
				}
				else if(target.y<90&&ball.y<Robot[robotNo].y&&ball.y>55&&ball.x<24&&ball.x>16)
				{
					pt.x = 25;
					pt.y = 40;
					ToPositionNew(&Robot[robotNo],ball,pt,70,2,rbV);
				}
				////////////////////////////////////////////////////////////
			}
			
			///////////////////////////////////////////////////////////
			//警察
			dbPOINT car5,cari;
			car5.x=Robot[5].x;			car5.y=Robot[5].y;
			cari.x=Robot[robotNo].x;	cari.y=Robot[robotNo].y;
			
			if(Robot[robotNo].y>65 && Robot[robotNo].y<115 && Robot[robotNo].x<15)
			{
				double angle,angle_e;
				angle=Robot[robotNo].theta;
				angle=cn_AngleTrimPI(angle);
				if(angle>Pi/2)
					angle_e=Pi-angle;
				else
					angle_e=angle;
				
				if(angle_e>0.2)
					TurnToAnglePD(&Robot[robotNo],0,0,rbV);
			}
			
			if(iWarningFlag2==100 && Robot[robotNo].y>65 && Robot[robotNo].y<115 && Robot[robotNo].x<15
				&& cn_2PointsDist(cari,car5)<12)
			{
				position(&Robot[robotNo],target,rbV);
				
			}
			///////////////////////////////////////////////////////////////	
		}
		break;
	case 5://大禁区上垂直防守(远距离)
		{
			dbPOINT pt,goal;
			pt.y = 135;
			Formulation formu;
			formu.a = 0;
			formu.b = 1;
			formu.c = -135;
			if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.x<40&&goal.x>5)
				pt.x = goal.x;
			else
			{
				pt.x = ball.x*45/fabs(ball.y-90);
				if(pt.x>40)
					pt.x = 40;
				if(pt.x<5)
					pt.x = 5;
			}
			if(ball.y<135)
				pt.x = 20;
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				if(Robot[robotNo].x<35&&Robot[robotNo].y<130)
				{
					pt.x = 35;
					pt.y = 140;
					ToPositionN(&Robot[robotNo],pt,80,rbV);
				}
				else
					ToPositionN(&Robot[robotNo],pt,80,rbV);
				//ToPositionN(&Robot[robotNo],pt,70,rbV);
			}
			else	
				AdaptAngle(&Robot[robotNo],rbV,1);
			
			AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			
			/////////////////////////////甩球动作////////////////////////////
			if(ball.x<Robot[robotNo].x+2&&distRobot2Pt(Robot[robotNo],ball)<8)
			{
				rbV->LeftValue = 30;
				rbV->RightValue = -30;
			}
			//////////////////////////////////////////////////////////////////
		}
		break;
	case 6://大禁区下垂直防守
		{
			dbPOINT pt,goal;
			pt.y = 45;
			Formulation formu;
			formu.a = 0;
			formu.b = 1;
			formu.c = -45;
			if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.x<40&&goal.x>5)
				pt.x = goal.x;
			else
			{
				pt.x = ball.x*45/fabs(90-ball.y);
				if(pt.x>40)
					pt.x = 40;
				if(pt.x<5)
					pt.x = 5;
			}
			if(ball.y>45)
				pt.x = 20;
			
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				if(Robot[robotNo].x<35&&Robot[robotNo].y>50)
				{
					pt.x = 35;
					pt.y = 40;
				}
				ToPositionN(&Robot[robotNo],pt,70,rbV);
				//ToPositionN(&Robot[robotNo],pt,70,rbV);
			}
			else
				AdaptAngle(&Robot[robotNo],rbV,1);
			
			AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			
			/////////////////////////////甩球动作////////////////////////////
			if(ball.x<Robot[robotNo].x+2&&distRobot2Pt(Robot[robotNo],ball)<8)
			{
				rbV->LeftValue = -30;
				rbV->RightValue = 30;
			}
			/////////////////////////////////////////////////////////////////
		}
		break;
	case 7://小禁区上半跟球
		{
			if(ball.x>XIAOJINGQU&&ball.x<=XIAOJINGQU+5.0&&ball.y<130&&ball.y>Robot[robotNo].y+3)
			{
				dbPOINT pt;
				pt.x = decisiondata[7][0];//20
				pt.y = 140 /*130*/;
				ToPositionNew(&Robot[robotNo],ball,pt,80,2,rbV);
			}
			else if(ball.x>XIAOJINGQU-5.0&&ball.x<=XIAOJINGQU&&ball.y<130&&ball.y>Robot[robotNo].y+3)
			{
				dbPOINT pt;
				pt.x = decisiondata[7][0];//20
				pt.y = 140 /*130*/;
				ToPositionPD(&Robot[robotNo],pt,80,2,rbV);
			}
			else if(ball.x>XIAOJINGQU-5.0/*&&ball.x<=26*/&&distRobot2Pt(Robot[robotNo],ball)<decisiondata[0][0]&&ball.y<Robot[robotNo].y)
			{
				rbV->LeftValue = -25;
				rbV->RightValue = 25;
			}
			else
			{
				dbPOINT pt;
				pt.x = decisiondata[7][0];//20
				if(ball.x<XIAOJINGQU+7.0)//25
					pt.y = ball.y;
				else
				{
					pt.y = pt.x*(ball.y -90)/ball.x + 90 + decisiondata[7][3];///加5是为了配合case 8 使用 5
				}
				//////////////////////////////////////////////
				if(ball.x<XIAOJINGQU-5.0&&ball.y<=115&&ball.y>65)
					pt.y=ball.y+4+0.5;
				if(pt.y>decisiondata[7][1])
					pt.y = decisiondata[7][1];//120
				if(pt.y<decisiondata[7][2])
					pt.y = decisiondata[7][2];//72

				if(distRobot2Pt(Robot[robotNo],pt)>distError)
					ToPositionPDGoal(&Robot[robotNo],pt,60,0,rbV);
				else
					AdaptAngle(&Robot[robotNo],rbV,0);//0表示转向垂直
			}
		}
		break;
	case 8://小禁区下半跟球
		{
			if(ball.x>XIAOJINGQU && ball.x<=XIAOJINGQU+5.0 && ball.y>50 && ball.y<Robot[robotNo].y+3)
			{
				dbPOINT pt;
				pt.x = decisiondata[8][0];//20
				pt.y = 40/*50*/;
				ToPositionNew(&Robot[robotNo],ball,pt,80,2,rbV);
			}
			else if(ball.x>XIAOJINGQU-5.0&&ball.x<=XIAOJINGQU&&ball.y>50&&ball.y<Robot[robotNo].y+3)
			{
				dbPOINT pt;
				pt.x = decisiondata[8][0];//20
				pt.y = 40;
				ToPositionPD(&Robot[robotNo],pt,80,2,rbV);
			}

			else if(ball.x>XIAOJINGQU-5.0/*&&ball.x<=26*/&&distRobot2Pt(Robot[robotNo],ball)<decisiondata[0][0]&&ball.y>Robot[robotNo].y)
			{
				rbV->LeftValue = 25;
				rbV->RightValue = -25;
			}
			else
			{
				dbPOINT pt;
				pt.x = decisiondata[8][0];//20
				if(ball.x<XIAOJINGQU+7.0)
					pt.y = ball.y;
				else
				{
					pt.y = pt.x*(ball.y -90)/ball.x + 90 - decisiondata[7][3] ;//5
				}
				//////////////////////////////////////////////
				if(ball.x<XIAOJINGQU/*14*/&&ball.y<=115/*105*/&&ball.y>65)
					pt.y=ball.y-4-0.5;
				if(pt.y>decisiondata[8][2])
					pt.y = decisiondata[8][2];//108
				if(pt.y<decisiondata[8][1])
					pt.y = decisiondata[8][1];//60
				
				if(distRobot2Pt(Robot[robotNo],pt)>distError)
					ToPositionPDGoal(&Robot[robotNo],pt,60,0,rbV);
				else
					AdaptAngle(&Robot[robotNo],rbV,0);
			}
		}
		break;
	case 9://小禁区上垂直挡球
		{
			////////////////////球近时旋转/////////////////////////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<Robot[robotNo].x+3)	
			{
				rbV->LeftValue = 30;
				rbV->RightValue = -30;
			}
			///////////////////////////////////////////////////////////////////////
			else
			{
				dbPOINT pt;
				if(Robot[robotNo].x<16&&Robot[robotNo].y>64&&Robot[robotNo].y<116)
				{
					pt.x = 20;
					pt.y = 120;
				}
				else
				{
					double cs_y;
					cs_y = Robot[ROBOTAMOUNT].y;
					if(cs_y>125) cs_y = 125;
					if(cs_y<110) cs_y = 110;
					pt.y = 120;
					pt.x = ball.x*30/fabs(ball.y-90);
					if(pt.x<9)
						pt.x = 9;
					pt.x = pt.x+(cs_y-110);
					if(pt.x>15)
						pt.x = 15;
				}
				if(distRobot2Pt(Robot[robotNo],pt)>distError)
				{
					ToPositionNPTC(&Robot[robotNo],pt,80,rbV);		
				}
				else
					AdaptAngle(&Robot[robotNo],rbV,1);
				//TurnToAnglePD(&Robot[robotNo],0,0,rbV);
				AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			}
		}
		break;
	case 10://小禁区下垂直挡球
		{
			//////////////////////球近时旋转/////////////////////////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<Robot[robotNo].x+3)	
			{
				rbV->LeftValue = -30;
				rbV->RightValue = 30;
			}
			///////////////////////////////////////////////////////////////////////
			else
			{
				dbPOINT pt;
				if(Robot[robotNo].x<16&&Robot[robotNo].y>64&&Robot[robotNo].y<116)
				{
					pt.x = 20;
					pt.y = 60;
				}
				else
				{
					double cs_y;
					cs_y = Robot[ROBOTAMOUNT].y;
					if(cs_y>70) cs_y = 70;
					if(cs_y<55) cs_y = 55;
					pt.y = 60;
					pt.x = ball.x*30/fabs(90-ball.y);
					pt.x = ball.x;
					if(pt.x<9)
						pt.x = 9;
					pt.x = pt.x+(70-cs_y);
					if(pt.x>15)
						pt.x = 15;
				}
				if(distRobot2Pt(Robot[robotNo],pt)>distError)
				{
					ToPositionNPTC(&Robot[robotNo],pt,80,rbV);//ToPositionPD(&Robot[robotNo],pt,70,0,rbV);
				}
				else
					AdaptAngle(&Robot[robotNo],rbV,1);
				AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			}
		}
		break;
	case 11://直冲射门
		{
			dbPOINT pt,goal,directionpt;
			double timeshoot;
			directionpt.x=220;//400;
			directionpt.y=90;//140;

			static dbPOINT factpt={decisiondata[11][0],decisiondata[11][1]};//{140,90};

			int x = shootsign3;
			
			int chongflag=0;//直冲标志



			pt.x =decisiondata[11][0];//140
			pt.y =decisiondata[11][1];//90
			Formulation formu;
			formu.a = 0;
			formu.b = 1;
			formu.c = -90;//-140;//y=140

			if(ballCharacter.Formu.b!=0)//预测线不垂直于X轴
				cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);//球的预测轨迹和y=140的交点为goal
			else 
			{
				goal.x = ball.x;
				goal.y =90;// 140;
			}
			double 	t;
			double s1,s2;
			s1=cn_2PointsDist(ball,goal);//球和目标点的距离
			double Vt;
			Vt=moca*s1;//到目标点球速的减少量 
			double ybv;
			ybv=cn_LineAngle(&ballCharacter.Formu);//球预测线的夹角
			ybv=cn_AngleTrimPI(ybv);
			ybv=fabs(ballCharacter.velocity*sin(ybv));
			if(ybv<0.35&&ball.y<factpt.y+4.5&&ball.y>factpt.y-4.5)//球y向速度低于0.35，球y接近140
			{
				s1=0;
				chongflag=1;//给直冲标志
			}
			t=fabs(s1/((2*ballCharacter.velocity-Vt)/2));//路程除以平均速度（球到目标点的大致时间）
			if(ballCharacter.velocity<0.18&&ball.y<factpt.y+4.5&&ball.y>factpt.y-4.5)//球速低于0.18,并且球y接近140
			{
				goal.x = ball.x;
				goal.y =90;// 140;
			}
			if(readyflag==1)//初值为1
			{
				double robottheta;
				robottheta=cn_AngleTrim2PI(Robot[robotNo].theta);//车向夹角
				if(distRobot2Pt(Robot[robotNo],pt)<=2&&(robottheta<=(4.0/180.0)*Pi||
					fabs(robottheta-Pi)<=(4.0/180.0)*Pi||2*Pi-robottheta<=(4.0/180.0)*Pi))
					//小车车向大致平行于X轴，小车位置在（290，140）左右
				{
					readyflag = 0;
					factpt.x=Robot[robotNo].x;
					factpt.y=Robot[robotNo].y;
					timeshoot=0;
				}
			}
			int tt;
			tt=t;//球到目标点的大致时间
			if(t<=49)
			{
				s2=zhichong[tt];//tt时刻车与（290，140）的距离
			}
			else//t>49
			{
				s2=zhichong[49]+dizeng*(t-49);//到（290,140）的距离
			}
			double distlimit,balltime,rbttime;
			balltime=1.875/ballCharacter.velocity;//为什么用1.875,车的1/4
			double dist,V;
			dist=Robot[robotNo].x-factpt.x;//车到（290，140）的距离
			if(dist<2.5)
			{
				V=25;
			}
			else if(dist<3)
			{
				V=25+15*(dist-2.5);
				//V=100;
			}
			else 
			{
				V=32.5+30*(dist-3);
			}
			
			if(V>100)
			{
				V=100;
			}
			
			V=V/qiusubi;//将车的速度转换为与球速同一单位 以前是25
			rbttime=4/V;//4为车的一半，走车的一半车所需的时间
			if(balltime<rbttime)
			{       
				distlimit=balltime*V;//球走车的一半的时间车走的距离
			}
			else
			{
				distlimit=4;
			}

			if(ballCharacter.velocity>0.2)//球运动
			{
				double fuhao;
				fuhao=cn_AngleTrim2PI(ballCharacter.angle);
				{
					if((fuhao>=3*Pi/2+Pi/6&&fuhao<=2*Pi)||fuhao<=Pi/3+Pi/18)//球预测线与X轴的夹角（-60,70°）
					{
						distlimit=-distlimit;
					}
				}
			}
			
			if(goal.x<220 && goal.x>142 &&

				(    (ball.y<95&&ball.y>85)   ||
				(ball.y<150&&ball.y>80 && down==1||ball.y>30&&ball.y<100&&down==-1)
				&&cn_2PointsDist(pt,goal)>s2-distlimit  &&   readyflag==0
				&&Robot[robotNo].y<95    &&   Robot[robotNo].y>85))//直冲的条件
			{
				goal.x = 230;//500;
				double dist,V;
				dist=Robot[robotNo].x-factpt.x;
				if(dist<2.5)
				{
					V=25;
				}
				else if(dist<3)
				{
					V=25+15*(dist-2.5);
					//V=100;
				}
				else 
				{
					V=32.5+30*(dist-3);
				}
				
				if(V>100)
				{
					V=100;
				}
				ToPositionPD(&Robot[robotNo],goal,V,0,rbV);
				shootsign3 = 5;
			}
			else//不符合直冲的条件
			{   
				if(shootsign3!=0)//5帧的判断时间
				{
					goal.x =230;// 500;
					double dist,V;
					dist=Robot[robotNo].x-factpt.x;
					if(dist<2.5)
					{
						V=25;
						
					}
					else if(dist<3)
					{
						V=25+15*(dist-2.5);
						//V=100;
					}
					else 
					{
						V=32.5+30*(dist-3);
					}
					
					if(V>100)
					{
						V=100;
					}
					ToPositionPD(&Robot[robotNo],goal,V,0,rbV);
					shootsign3--;
				}
				else//if(shootsign3=0)  
				{
					//AvoidShooter(&Robot[robotNo],&pt);
					if(distRobot2Pt(Robot[robotNo],pt)>3)
					{
						readyflag=1;
						if(distRobot2Pt(Robot[robotNo],pt)>25)
					       AvoidALLRobotsM(&Robot[robotNo],pt,70,0,rbV);
						else//3<distRobot2Pt(Robot[robotNo],pt)<25
						   ToPositionPDchampion(&Robot[robotNo],pt,0,0,rbV);
					}	
					else
						TurnToAnglePD(&Robot[robotNo],0,0,rbV);
				}
			}
			EndProcess_Forhit_mid(1,&Robot[robotNo],directionpt,ball,rbV);
		}
		break;
	/*case 11://直冲射门
		{
			dbPOINT pt,goal;	
			static int shootsign = 0,shootsign1 = 0;
          	pt.x = decisiondata[11][0];//140;
			pt.y =  decisiondata[11][1];//90;
		    goal.y = 90;
   
			if(ballCharacter.Formu.a!=0)
			{
				if(ballCharacter.Formu.b!=0)
					goal.x = -(90*ballCharacter.Formu.b+ballCharacter.Formu.c)/ballCharacter.Formu.a;//球轨迹与y=90的交点
				else
					goal.x = ball.x;
			}
			else
				goal.x = ball.x;


			double cs_k;///////////////要修改的参数之一
			cs_k = (goal.x-pt.x)/65+decisiondata[11][2];//1.15;//1.15
			if((goal.x<220 && goal.x>Robot[robotNo].x &&
				((ball.y<95 && ball.y>85)||(ball.y>90 && down==1||ball.y<90&&down==-1) && 
				(cn_2PointsDist(ball,goal)<ballCharacter.velocity*fabs(goal.x- pt.x)/cs_k)))
				||
				((ball.y<95 && ball.y>85))
			  )
			{    
				goal.x = 250;
				goal.y = 90;
			    if(ball.y<95 && ball.y>85)
			   {
					dbPOINT joint;
					double  Anglerb2R, Anglerpt2R;
					double dx,dy,dx1,dy1,ds;
                    
					joint.y=(ball.y-Robot[robotNo].y)*(220-Robot[robotNo].x)/(ball.x-Robot[robotNo].x)+90;
                    Robot[robotNo].theta= cn_AngleTrim2PI(Robot[robotNo].theta);

					//坐标变换，以小车中心为原点，小车朝向为y轴,计算球角度
					dx1 = ball.x - Robot[robotNo].x;
					dy1 = ball.y - Robot[robotNo].y;
					ds=dx1*dx1+dy1*dy1;
					dx = dx1*cos(Robot[robotNo].theta - Pi/2) + dy1*sin(Robot[robotNo].theta - Pi/2);
					dy = -dx1*sin(Robot[robotNo].theta - Pi/2) + dy1*cos(Robot[robotNo].theta - Pi/2);
					Anglerb2R = atan2(dy,dx);	Anglerb2R = cn_AngleTrim2PI(Anglerb2R);
                    //坐标变换，以小车中心为原点，小车朝向为y轴,计算home角度
                    dx1 = 220 - Robot[robotNo].x;
					dy1 = 90 - Robot[robotNo].y;

					dx = dx1*cos(Robot[robotNo].theta - Pi/2) + dy1*sin(Robot[robotNo].theta - Pi/2);
					dy = -dx1*sin(Robot[robotNo].theta - Pi/2) + dy1*cos(Robot[robotNo].theta - Pi/2);
					Anglerpt2R = atan2(dy,dx);	Anglerpt2R = cn_AngleTrim2PI(Anglerpt2R);                       
                   
					if(Robot[robotNo].x<(ball.x-3) && 72<=joint.y && joint.y<=108&&(
												 (Anglerb2R<6*Pi/9&&Anglerb2R>4*Pi/9 )|| (13*Pi/9<Anglerb2R&&Anglerb2R<14*Pi/9))
												 &&(
												 (Anglerpt2R<6*Pi/9&&Anglerpt2R>4*Pi/9 )|| (13*Pi/9<Anglerpt2R&&Anglerpt2R<14*Pi/9))
												 &&(Robot[robotNo].theta<Pi/9||Robot[robotNo].theta>17*Pi/9||
						                         (8*Pi/9<Robot[robotNo].theta&&Robot[robotNo].theta<10*Pi/9)))
					{
                            
				            goal.y = 90;
							ToPositionForShoot(&Robot[robotNo],goal,0,100,rbV);
						    if(ballCharacter.velocity<0.7)
							   shootsign1 = 8;
						    else
							   shootsign1 = 3;
							
					}
					else if(shootsign1!=0)
					{
						 goal.x = 250;
						 goal.y = 90;
						 ToPositionForShoot(&Robot[robotNo],goal,0,120,rbV);
						
						 shootsign1--;
					}
					else
					{   
                       	if(distRobot2Pt(Robot[robotNo],pt)>distError)
						{
							ToPositionN(&Robot[robotNo],pt,80,rbV);
							AvoidALLRobots(&Robot[robotNo],pt,70,rbV);
							AvoidBall(&Robot[robotNo],ball,pt,rbV);
                            AvoidSelfDeal(&Robot[robotNo], 30, rbV);

						}
						else
							AdaptAngle(&Robot[robotNo],rbV,1);
					}
			   }
			 
			  else
			   {
                ToPositionForShoot(&Robot[robotNo],goal,0,100,rbV);
				if(ballCharacter.velocity<0.7)
					shootsign = 8;
				else
					shootsign = 3;
			   }
			}
			else//当不在射门条件中时
			{
				if(shootsign!=0)
				{
					goal.x = 250;
					goal.y = 90;
					ToPositionForShoot(&Robot[robotNo],goal,0,100,rbV);
                    //rbV->LeftValue=100;
                    //rbV->RightValue=100;
					//ToPositionN(&Robot[robotNo],goal,90,rbV);
					shootsign--;
				}
				else
				{
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
					{
						ToPositionN(&Robot[robotNo],pt,80,rbV);
						AvoidALLRobots(&Robot[robotNo],pt,70,rbV);
						AvoidBall(&Robot[robotNo],ball,pt,rbV);
                        AvoidSelfDeal(&Robot[robotNo], 30, rbV);
					}
					else
						AdaptAngle(&Robot[robotNo],rbV,1);
				}
			}
      CS_Endshoot(&Robot[robotNo],  ball,   goal, 110, 1, rbV );
		}
		break;
*/
	case 12://角色12守门
		{
			GoalieAction(&Robot[robotNo],ball,rbV);
			showtarget2=(float)Robot[robotNo].y;
		}
		break;
	case 13://边界上协助
		{
			dbPOINT	pt;
			pt.x = ball.x - 30;
			pt.y = ball.y + 30;
			if(pt.x<45)
				pt.x = 45;
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				if(ball.x<Robot[robotNo].x)
					CS_ToPositionN1(&Robot[robotNo],pt,ball,0,20,80,rbV);
				else
					ToPositionN(&Robot[robotNo],pt,90,rbV);
				AvoidBall(&Robot[robotNo],ball,pt,rbV);
			}
			else
				TurnToPointPD(&Robot[robotNo],ball,0,rbV);
		}
		break;
	case 14://边界下协助
		{
			dbPOINT	pt;
			pt.x = ball.x - 30;
			pt.y = ball.y - 30;
			if(pt.x<45)
				pt.x = 45;
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{	
				if(ball.x<Robot[robotNo].x)
					CS_ToPositionN1(&Robot[robotNo],pt,ball,0,20,80,rbV);
				else
					ToPositionN(&Robot[robotNo],pt,90,rbV);
				AvoidBall(&Robot[robotNo],ball,pt,rbV);
			}
			else
				TurnToPointPD(&Robot[robotNo],ball,0,rbV);
		}
		break;
	case 15://大禁区上护球
		{
			dbPOINT	pt;
			if(ball.x<DAJINGQU+10.0&&ball.x>DAJINGQU&&ball.y>Robot[robotNo].y+3&&ball.y<145)
			{
				pt.x =  decisiondata[15][0];//DAJINGQU-3;//45
				pt.y = 165;
				ToPositionNew(&Robot[robotNo],ball,pt,70,0,rbV);
			}
			else if(ball.x<DAJINGQU&&ball.x>DAJINGQU-5.0&&ball.y>Robot[robotNo].y&&ball.y<145)
			{
				pt.x = decisiondata[15][0];//DAJINGQU-3;//40
				pt.y = 165;
				ToPositionPD(&Robot[robotNo],pt,70,0,rbV);
			}
			else
			{
				if(ball.y<Robot[robotNo].y/*+3*/&&ball.x>DAJINGQU-5.0/*40*/&&distRobot2Pt(Robot[robotNo],ball)<decisiondata[0][0])
				{
					rbV->LeftValue = -30;
					rbV->RightValue = 30;
				}
				else
				{
					pt.x = decisiondata[15][0];//DAJINGQU-3;//40
					pt.y = ball.y+decisiondata[15][3];//3
					if(pt.y<=decisiondata[15][2])//94
						pt.y =decisiondata[15][2];// 94;
					else if(pt.y>=decisiondata[15][1])///////////////////////130
						pt.y = decisiondata[15][1];//130;
					//////////////////////////////////禁区处理////////////////////////////////////////					
					
					dbPOINT robotpt;
					robotpt.x=Robot[robotNo].x;
					robotpt.y=Robot[robotNo].y;
					static int j=0;
					CRect rect(0,130,35,50);
					if(Robot[robotNo].x<35&&Robot[robotNo].y>50&&Robot[robotNo].y<130)//大禁区
					{
						j=1;	
					}
					if(j==1)
						Outofforbiddenzonezq(robotpt,rect,8,1,pt,&j,&pt);
					else
						AoidenterbiddenzoneLC(robotpt,rect,5,&pt);
					////////////////////////////////////////////////////////////////////////////
					// OutOfForbbidenZone(Robot[robotNo],pt);
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
					{
						//ToPositionN(&Robot[robotNo],pt,70,rbV);
                        ToPositionPD(&Robot[robotNo],pt,70,0,rbV);
						AvoidSelfRobots(&Robot[robotNo],pt,70,rbV);
						AvoidBall(&Robot[robotNo],ball,pt,rbV);
					}
					else
						TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);
					//	AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
				}
			}
		}
		break;
	case 16://大禁区下护球
		{
			dbPOINT	pt;
			if(ball.x<DAJINGQU+10.0&&ball.x>DAJINGQU&&ball.y<Robot[robotNo].y-3&&ball.y>35)
			{
				pt.x = decisiondata[16][0];//DAJINGQU+5;//45
				pt.y = 15;
				ToPositionNew(&Robot[robotNo],ball,pt,70,0,rbV);
			}
			else if(ball.x<DAJINGQU&&ball.x>DAJINGQU-5.0&&ball.y<Robot[robotNo].y&&ball.y>35)
			{
				pt.x = decisiondata[16][0];//DAJINGQU;//40
				pt.y = 15;
				ToPositionPD(&Robot[robotNo],pt,70,0,rbV);
			}
			else
			{
				if(ball.y>Robot[robotNo].y&&ball.x>35&&distRobot2Pt(Robot[robotNo],ball)<decisiondata[0][0])
				{
					rbV->LeftValue = 30;
					rbV->RightValue = -30;
				}
				else
				{
					pt.x =decisiondata[16][0];// DAJINGQU;//40
					pt.y = ball.y-decisiondata[15][3];//3
					if(pt.y>=decisiondata[16][1])//86
						pt.y =decisiondata[16][1];// 86;
					else if(pt.y<=decisiondata[16][2])//55
						pt.y = decisiondata[16][2];//55;
					/////禁区处理/////////////////////////////////////////////////////////////////////					
					
					dbPOINT robotpt;
					robotpt.x=Robot[robotNo].x;
					robotpt.y=Robot[robotNo].y;
					static int j=0;
					CRect rect(0,130,35,50);
					if(Robot[robotNo].x<35&&Robot[robotNo].y>50&&Robot[robotNo].y<130)//大禁区
					{
						j=1;	
					}
					
					if(j==1)
						Outofforbiddenzonezq(robotpt,rect,8,1,pt,&j,&pt);
					else
						AoidenterbiddenzoneLC(robotpt,rect,5,&pt);
					/////////////////////////////////////////////////////////////////////////////////
					OutOfForbbidenZone(Robot[robotNo],pt);
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
					{
						//ToPositionN(&Robot[robotNo],pt,70,rbV);
						
                        ToPositionPD(&Robot[robotNo],pt,70,0,rbV);
						AvoidSelfRobotsM(&Robot[robotNo],pt,70,rbV);
						AvoidBall(&Robot[robotNo],ball,pt,rbV);
					}
					else
						TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);
					//	AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
				}
			}
		}
		break;
	case 17://(30,140)面向球
		{
			dbPOINT	pt;
			pt.x = 30;
			pt.y = 140;
			OutOfForbbidenZone(Robot[robotNo],pt);
			
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				//ToPositionN(&Robot[robotNo],pt,80,rbV);
				AvoidSelfRobotsM(&Robot[robotNo],pt,80,rbV);
				
				AvoidBall(&Robot[robotNo],ball,pt,rbV);		
			}
			else
				AdaptAngle(&Robot[robotNo],rbV,1);			
		}
		break;
	case 18://(45,90)90等球
		{
			dbPOINT	pt;
			pt.x = 45;
			pt.y = 90;
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{	
				//ToPositionN(&Robot[robotNo],pt,80,rbV);
				
				AvoidSelfRobotsM(&Robot[robotNo],pt,80,rbV);
				AvoidBall(&Robot[robotNo],ball,pt,rbV);
			}
			else
				AdaptAngle(&Robot[robotNo],rbV,1);
		}
		break;
	case 19://(30,40)面向球
		{
			dbPOINT	pt;
			pt.x = 30;
			pt.y = 40;
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				ToPositionN(&Robot[robotNo],pt,80,rbV);
				AvoidBall(&Robot[robotNo],ball,pt,rbV);			
			}
			else
				AdaptAngle(&Robot[robotNo],rbV,0);
			//TurnToPointPD(&Robot[robotNo],ball,0,rbV);
			//TurnToAnglePD(&Robot[robotNo],Pi/4,0,rbV);
		}
		break;
	case 20://小禁区上垂直防守
		{
			///////////////////球近时旋转/////////////////////////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<decisiondata[0][0]&&ball.x<Robot[robotNo].x+3)	
			{
				rbV->LeftValue = 30;
				rbV->RightValue = -30;
			}
			else
			{
				dbPOINT pt;
				if(Robot[robotNo].x<15/*16*/&&Robot[robotNo].y>65/*64*/&&Robot[robotNo].y<115/*116*/)
				{
					pt.x = 20;
					pt.y = decisiondata[20][1];//120;
				}
				else
				{
					pt.y = decisiondata[20][1];//120;
					pt.x = (ball.x-wallleft)*(pt.y-90)/fabs(ball.y-90);
					if(pt.x<5)
						pt.x = decisiondata[20][0];//3;
 					if(pt.x>20)
 						pt.x = 20;
				}
				if(distRobot2Pt(Robot[robotNo],pt)>distError)
				{	
					ToPositionPD(&Robot[robotNo],pt,80,0,rbV);
				}
				else
				{
					if(pt.x<18)
						AdaptAngle(&Robot[robotNo],rbV,1);
					else 
                        AdaptAngle(&Robot[robotNo],rbV,0);
				}
				AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			}    
		}
		break;
	case 21://小禁区下垂直防守
		{
			///////////////////球近时旋转/////////////////////////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<decisiondata[0][0]&&ball.x<Robot[robotNo].x+3)	
			{
				rbV->LeftValue = -30;
				rbV->RightValue = 30;
			}
			else
			{
				dbPOINT pt;
				if(Robot[robotNo].x<15&&Robot[robotNo].y>65&&Robot[robotNo].y<115)
				{
					pt.x = 20;
					pt.y = decisiondata[21][1];//60;
				}
				else
				{
					pt.y = decisiondata[21][1];//60;
					pt.x = (ball.x-wallleft)*fabs((pt.y-90)/(ball.y-90));
					if(pt.x<5)
						pt.x = decisiondata[21][0];//3;
					if(pt.x>20)
						pt.x = 20;

				}
				if(distRobot2Pt(Robot[robotNo],pt)>distError)
				{
					ToPositionN(&Robot[robotNo],pt,80,rbV);			
				}
				else
				{
					if(pt.x<18)
						AdaptAngle(&Robot[robotNo],rbV,1);
					else 
                        AdaptAngle(&Robot[robotNo],rbV,0);
				}
				AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			}    
		}
		break;
	case 22://大禁区下垂直防守
		{
            ///////////////////球近时旋转/////////////////////////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<Robot[robotNo].x+3&&ball.y<=Robot[robotNo].y+3)	
			{
				rbV->LeftValue = -30;
				rbV->RightValue = 30;
			}
            ///////////////////////////////////////////////////////////////////////
            else if(ball.y>42 && ball.y<=48&& ball.x>Robot[robotNo].x+3&&ball.x<60)
			{
				dbPOINT pt;
				pt.x = 50;
				pt.y = decisiondata[22][1];//45;
				ToPositionNew(&Robot[robotNo],ball,pt,80,2,rbV);
			}
			else
			{
				dbPOINT pt,target;
				/*	if(Robot[robotNo].x<36&&Robot[robotNo].y>49&&Robot[robotNo].y<131)
				{
				pt.x = 35;
				pt.y = 45;
				}
				else
				{*/	
				int k=45;
				if(ball.x<20)
					k=35;
				else
					k=45;
				pt.y =decisiondata[22][1];// 45;
				////////////////////////////
				pt.x=k*ball.x/fabs(90-ball.y);
				////////////////////////////
				if(ball.y>35&&ball.y<55)
					pt.x = ball.x-3;
				
				target.x=pt.x;
				
				//////////////////////////////////////////////////////////////////////
				int count1=0;
				for(int i=1;i<=4;i++)
				{
					if(i==robotNo)
						continue;
					else if(/*Robot[i].y<=(Robot[robotNo].y+10)*/Robot[i].y<45&&Robot[i].y>ball.y&&ball.y>=25&&
						ball.x<=(Robot[i].x+4)&&ball.x>=(Robot[i].x-4)&&ball.x<=10&&Robot[i].y>30
						/*&&Robot[robotNo].x<=(Robot[i].x+4)&&Robot[robotNo].x>=(Robot[i].x-4)*/
						)
					{
						count1=1; 
					}
				}
				////////////////////////////////////////////////////////////
				if(target.x<=7)
					pt.x=decisiondata[22][0];//2;//3.5
				else if(target.x>=decisiondata[22][2])//35
					pt.x=decisiondata[22][2];//35
				else
					pt.x=target.x;
				
				if(ball.y>48&&ball.x<15)
					pt.x=9;
				else if(ball.y>48&&ball.x>decisiondata[22][2])//35
					
					pt.x=decisiondata[22][2];//35
				if(count1==1)
					pt.x=12;
				/////////////禁区处理///////////////////////////////////////				
				
				dbPOINT robotpt;
				robotpt.x=Robot[robotNo].x;
				robotpt.y=Robot[robotNo].y;
				/* CRect rect(0,130,35,50);
				Aoidenterbiddenzone(robotpt,rect,1,&pt);
				/////////////////////////////////////////////////////////*/
				static int j=0;
				CRect rect(0,131,36,49);
				if(Robot[robotNo].x<35&&Robot[robotNo].y>50&&Robot[robotNo].y<130)
				{
					j=1;	
				}
				
				if(j==1)
					Outofforbiddenzonezq(robotpt,rect,8,1,pt,&j,&pt);
				else
					Aoidenterbiddenzone(robotpt,rect,3,&pt);
				///////////////////////////////////////////////////////////					
				//}
				if(distRobot2Pt(Robot[robotNo],pt)>distError)
				{
                    
					//ToPositionN(&Robot[robotNo],pt,80,rbV);
					if(Robot[robotNo].x>70||Robot[robotNo].x<35) 
						ToPositionN(&Robot[robotNo],pt,80,rbV);
					else
					{ 
						ToPositionN(&Robot[robotNo],pt,60,rbV); 
					}
				}
				else
				{
					AdaptAngle(&Robot[robotNo],rbV,1);
				}
				AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			}    
		}
		break;
    case 23://小禁区辅助专职后卫
	    {
		   dbPOINT target;
		   target.x = 20;
		   if(ball.x<35)
		   {
			   target.y = ball.y;
		   }
		   else if(ball.x<60&&flag_1==1)
		   {
			   dbPOINT goal;
			   Formulation formu;
			   formu.a = 1;
			   formu.b = 0;
			   formu.c = 0;
			   if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1&&goal.y<115&&goal.y>65)//交点在小禁区内
			   {
				   formu.c = -23;
				   cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);
				   target.y = goal.y;
			   }
			   else//球来线与防线无交点 或 交点在球门区外
			   {
				   target.y = (ball.y-90)*target.x/ball.x+90;
			   }		
		   }
		   else//ball.x>60||球停或球去
		   {
			   target.y = (ball.y-90)*target.x/ball.x+90;			
		   }
		   if(target.y<60)
			   target.y = 60;
		   if(target.y>120)
			   target.y = 120;
		   if(target.y>90)
		   {
			   target.y = target.y - 11;	//12
			   defendflag = 1;
		   }
		   else
		   {
			   target.y = target.y + 11;	//12
			   defendflag = 0;
		   }
		   
		   if(distRobot2Pt(Robot[robotNo],target) > distError)
			   ToPositionPDGoal(&Robot[robotNo],target,60,0,rbV);
		   //ToPositionN(&Robot[robotNo],target,50,rbV);
		   //ToPositionNPTC(&Robot[robotNo],target,70,rbV);
		   else
		   {
			   if(Robot[robotNo].theta < Pi)
				   TurnToAnglePD(&Robot[robotNo],Pi/2,NOCLOCK,rbV);
			   else
				   TurnToAnglePD(&Robot[robotNo],3*Pi/2,NOCLOCK,rbV);
		   }
		   AvoidSelfBump(&Robot[robotNo],target,1,rbV);
		   ////////////////////球近时旋转////////////////////////
		   if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<27&&ball.x>15)
		   {	
			   if(ball.y>Robot[robotNo].y)
			   {
				   rbV->LeftValue = 25;
				   rbV->RightValue = -25;
			   }
			   else
			   {	
				   rbV->LeftValue = -25;
				   rbV->RightValue = 25;
			   }
		   }
		   
		   
		   ///////////////////////////////////////////////////////////
		   //警察
		   dbPOINT car5,cari;
		   car5.x=Robot[5].x;			car5.y=Robot[5].y;
		   cari.x=Robot[robotNo].x;	cari.y=Robot[robotNo].y;
		   
		   if(Robot[robotNo].y>65 && Robot[robotNo].y<115 && Robot[robotNo].x<15)
		   {
			   double angle,angle_e;
			   angle=Robot[robotNo].theta;
			   angle=cn_AngleTrimPI(angle);
			   if(angle>Pi/2)
				   angle_e=Pi-angle;
			   else
				   angle_e=angle;
			   
			   if(angle_e>0.2)
				   TurnToAnglePD(&Robot[robotNo],0,0,rbV);
		   }
		   
		   if(iWarningFlag2==100 && Robot[robotNo].y>65 && Robot[robotNo].y<115 && Robot[robotNo].x<15
			   && cn_2PointsDist(cari,car5)<12)
		   {
			   position(&Robot[robotNo],target,rbV);
			   
		   }
		   ///////////////////////////////////////////////////////////////
		   
		   //////////////////////////向两边推球///////////////////
		   /*			dbPOINT pt;
		   if(ball.y<90&&ball.y<Robot[robotNo].y&&ball.x<24&&ball.x>16)
		   {
		   pt.x = 25;
		   pt.y = 40;
		   ToPositionNew(&Robot[robotNo],ball,pt,55,2,rbV);
		   }
		   if(ball.y>90&&ball.y>Robot[robotNo].y&&ball.x<24&&ball.x>16)
		   {
		   pt.x = 25;
		   pt.y = 140;
		   ToPositionNew(&Robot[robotNo],ball,pt,55,2,rbV);
			}*/
		   ////////////////////////////////////////////////////////
		}
		break;
	case 24://小禁区辅助专职后卫2
		{
			dbPOINT pt;
			pt.x = 20;
			pt.y = (ball.y-90)*pt.x/ball.x+90;
			if(pt.y<70)
				pt.y = 70;
			if(pt.y>110)
				pt.y = 110;
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
				//ToPositionN(&Robot[robotNo],pt,55,rbV);
				ToPositionNPTC(&Robot[robotNo],pt,80,rbV);
			else
				AdaptAngle(&Robot[robotNo],rbV,0);
			//	AvoidSelfBump(&Robot[robotNo],pt,1,rbV);
		}
		break;
	case 25://大禁区外定点
		{
			dbPOINT pt;
			pt.x = 50;
			pt.y = 90;
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				ToPositionN(&Robot[robotNo],pt,80,rbV);
				AvoidBall(&Robot[robotNo],ball,pt,rbV);		
			}
			else
				AdaptAngle(&Robot[robotNo],rbV,1);
		}
		break;
	case 26://特殊扫球
		{
			CS_ClearBall(&Robot[robotNo],ball,rbV);
		}
		break;
	case 27://大禁区上垂直防守
		{
            ///////////////////球近时旋转/////////////////////////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<Robot[robotNo].x/*+3*/&&ball.y>=Robot[robotNo].y-3)	
			{
				rbV->LeftValue = 30;
				rbV->RightValue =-30;
				
			}
            ///////////////////////////////////////////////////////////////////////
            else if(ball.y>132 && ball.y<=138&& ball.x>Robot[robotNo].x+3&&ball.x<50/*60*/)
			{
				dbPOINT pt;
				pt.x = 60/*50*/;
				pt.y = decisiondata[27][1];//140/*135*/;
				ToPositionNew(&Robot[robotNo],ball,pt,80,2,rbV);
			}
			else
			{
				dbPOINT pt,target;
				/*if(Robot[robotNo].x<36&&Robot[robotNo].y>49&&Robot[robotNo].y<131)
				{
				pt.x = 35;
				pt.y = 135;
				}
				 else*/

				pt.y =decisiondata[27][1];// 135;

// 				int k=45;
// 				if(ball.x<20)
// 					k=35;
// 				else
// 					k=45;
				//pt.y = 45;
				////////////////////////////
//				pt.x=45*ball.x/fabs(90-ball.y);

				pt.x=(135.0-90.0)*ball.x/(ball.y-90);
				if(ball.y<145&&ball.y>125)
					pt.x = ball.x-3;
				//	pt.x = ball.x;
				target.x=pt.x;

				if(target.x<=7)
					pt.x=decisiondata[27][0];//3.5;
				else if(target.x>=decisiondata[27][2])//35
					pt.x=decisiondata[27][2];//35
				else 
					pt.x=target.x;

				if(ball.y<132&&ball.x<12)
					pt.x=6;//9
				else if(ball.y<132&&ball.x>decisiondata[27][2])//35
					pt.x=decisiondata[27][2];//35
				//////////////////////////////////////////////////////////////////////
				int count=0;
				for(int i=1;i<=4;i++)
				{
					if(i==robotNo)
						continue;
					else if(/*Robot[i].y<=(Robot[robotNo].y+10)*/Robot[i].y>135&&Robot[i].y<ball.y&&ball.y<=155&&
						ball.x<=(Robot[i].x+4)&&ball.x>=(Robot[i].x-4)&&ball.x<=10&&Robot[i].y<150)
						/*&&Robot[robotNo].x<=(Robot[i].x+4)&&Robot[robotNo].x>=(Robot[i].x-4)*/
					{
						count=1; 
					}
				}	
				if(count==1)
					pt.x=12;
				
				/////禁区处理/////////////////////////////////////////					
				
				dbPOINT robotpt;
				robotpt.x=Robot[robotNo].x;
				robotpt.y=Robot[robotNo].y;
				/* CRect rect(0,130,35,50);
				Aoidenterbiddenzone(robotpt,rect,1,&pt);
				/////////////////////////////////////////////////////////*/
				static int j=0;
				CRect rect(0,130,35,50);
				if(Robot[robotNo].x<35&&Robot[robotNo].y>50&&Robot[robotNo].y<130)
				{
					j=1;	
				}
				
				if(j==1)
					Outofforbiddenzonezq(robotpt,rect,8,1,pt,&j,&pt);
				else
					AoidenterbiddenzoneLC(robotpt,rect,5/*3*/,&pt);
				//Outofforbiddenzonezq(RobotInford robot, CRect rect, int i, int sign, dbPOINT target, int &j, dbPOINT &pt)
				/////////////////////////////////////////////////////////
				if(distRobot2Pt(Robot[robotNo],pt)>distError)
				{
                    if(Robot[robotNo].x>70||Robot[robotNo].x<35) 
						ToPositionN(&Robot[robotNo],pt,80,rbV);
					else
					{ 
						ToPositionN(&Robot[robotNo],pt,60,rbV); 
					}
				}
				else
				{
					AdaptAngle(&Robot[robotNo],rbV,1);
				}
				AvoidSelfBump(&Robot[robotNo],pt,0,rbV);
			}    
		}
		break;
	case 28://大禁区角上定点等球（40，45）
		{
			dbPOINT pt;
			pt.x = 40;
			pt.y = 50;
			
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
				ToPositionPD(&Robot[robotNo],pt,65,0,rbV);
			else
				//AdaptAngle(&Robot[robotNo],rbV,1);
				TurnToAnglePD(&Robot[robotNo],0.1*Pi,0,rbV);	
			AvoidBall(&Robot[robotNo],ball,pt,rbV);
		}
		break;
	case 29://大禁区角上定点等球（40，135）
		{
			dbPOINT pt;
			pt.x = 40;
			pt.y = 130;
			
			if(distRobot2Pt(Robot[robotNo],pt)>distError)		
				ToPositionPD(&Robot[robotNo],pt,55,0,rbV);
			else
				//AdaptAngle(&Robot[robotNo],rbV,1);//0度
				TurnToAnglePD(&Robot[robotNo],0.9*Pi,0,rbV);
			AvoidBall(&Robot[robotNo],ball,pt,rbV);
		}
		break;
	case 30://上斜冲射门
		{
			dbPOINT pt,goal;
			static int shootsign1 = 0;
			
			pt.x = 150;		//160
			pt.y = 120;		//
			
			Formulation formu;
			formu.a = 1;
			formu.b = 3;
			formu.c = -520;
			
			if(ballCharacter.Formu.b!=0)
				cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);
			else
			{
				goal.x = ball.x;
				goal.y = (520 - ball.x)/3;
			}
			
			double cs_k;
			cs_k = (goal.x-pt.x)/60+0.78;//0.9
			
			if(ball.x+3 * ball.y<520.0+15.0 && ball.x+3*ball.y>520.0-15.0 && ball.x>145		|| 
				(goal.x<220 && goal.x>170 && cn_2PointsDist(ball,goal)<ballCharacter.velocity*fabs(goal.x- pt.x)/cs_k
				&& oldBallPt[0].y<oldBallPt[3].y && oldBallPt[3].y<oldBallPt[6].y)
				)
			{
				goal.x = 300;
				goal.y = 73.3;	//shootsign!=0
				ToPositionM(&Robot[robotNo],goal,80,rbV);
				shootsign1 = 3;
			}
			else
			{
				if(shootsign1!=0)
				{
					goal.x = 300;
					goal.y = 73.3;
					ToPositionM(&Robot[robotNo],goal,80,rbV);
					shootsign1--;
				}
				else
				{
					//让球
					if(ball.x<Robot[robotNo].x && distRobot2Pt(Robot[robotNo],ball)<25)
					{
						if(oldBallPt[0].y<oldBallPt[3].y&&oldBallPt[3].y<oldBallPt[6].y)
							pt.y = 135;
						else
							pt.y = 95;
						ToPositionM(&Robot[robotNo],pt,80,rbV);
					}
					else
					{
						if(distRobot2Pt(Robot[robotNo],pt)>distError)
						{
							ToPositionN(&Robot[robotNo],pt,70,rbV);//	ToPositionPD(&Robot[robotNo],pt,70,0,rbV);
							AvoidALLRobots(&Robot[robotNo],pt,60,rbV);
						}
						else
							TurnToAnglePD(&Robot[robotNo],-0.32175,0,rbV);	
					}
				}
			}
		}
		break;
	case 31://下斜冲射门
		{
			dbPOINT pt,goal;
			static int shootsign2 = 0;
			pt.x = 150;	//160
			pt.y = 60;
			
			Formulation formu;
			formu.a = 1;
			formu.b = -3;
			formu.c = 20;
			if(ballCharacter.Formu.b!=0)
				cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);
			else
			{
				goal.x = ball.x;
				goal.y = (ball.x + 20)/3;
			}
			double cs_k;
			cs_k = cn_2PointsDist(pt,goal)/60+0.78;	//0.9
			
			if(ball.x-3*ball.y<20.0+15.0&&ball.x-3*ball.y>20.0-15.0 && ball.x>145 || (goal.x<220&&goal.x>170 &&
				cn_2PointsDist(ball,goal)<ballCharacter.velocity*cn_2PointsDist(pt,goal)/cs_k
				&&oldBallPt[0].y>oldBallPt[3].y&&oldBallPt[3].y>oldBallPt[6].y))
			{
				goal.x = 300;
				goal.y = 166.667;
				ToPositionM(&Robot[robotNo],goal,80,rbV);
				shootsign2 = 3;
			}
			else
			{
				if(shootsign2!=0)
				{
					goal.x = 300;
					goal.y = 166.667;
					ToPositionM(&Robot[robotNo],goal,80,rbV);
					shootsign2--;
				}
				else
				{
					if(ball.x<Robot[robotNo].x&&distRobot2Pt(Robot[robotNo],ball)<25)
					{
						if(oldBallPt[0].y>oldBallPt[3].y&&oldBallPt[3].y>oldBallPt[6].y)
							pt.y = 45;
						else
							pt.y = 85;
						ToPositionM(&Robot[robotNo],pt,80,rbV);
					}
					else
					{
						if(distRobot2Pt(Robot[robotNo],pt)>distError)
						{
							ToPositionN(&Robot[robotNo],pt,80,rbV);//	ToPositionPD(&Robot[robotNo],pt,70,0,rbV);
							AvoidALLRobots(&Robot[robotNo],pt,60,rbV);
						}
						else
							TurnToAnglePD(&Robot[robotNo],0.4636476,0,rbV);	
					}
				}
			}
		}
		break;
	case 32://后卫
		{
			dbPOINT target,pt; 
			target.x = 0;
			target.y = 0;
			double dist,distother;
			int OppNO=1;
			dist=distRobot2Pt(OpponentRobot[1],ball);
			int oppi;
			int dangerousflag=0;
			for(oppi=2;oppi<=5;oppi++)
			{
                distother=distRobot2Pt(OpponentRobot[oppi],ball);
				if(distother<dist)
				{
					dist=distother;
					OppNO=oppi;
				}
			}
			if(dist<=10)
			{
				dangerousflag=1;
			}
			////////////////////球近时旋转/////////////////////////////////////////
			
			if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<30&&ball.x>15)
			{
				if(ball.y>Robot[robotNo].y)
				{
					rbV->LeftValue = 25;
					rbV->RightValue = -25;
				}
				else
				{
					rbV->LeftValue = -25;
					rbV->RightValue = 25;
				}
			}
			/////////////////////////////////////////////////////////////////////////
			else
			{
				target.x =decisiondata[32][0];// XIAOJINGQU;//20
				//球近时正面对球
				if(ball.x<35)
				{
					if(ball.x>=XIAOJINGQU + 5.0 && dangerousflag==1)
					{
                        Formulation lineoppball;
						dbPOINT ballpt;
						ballpt.x=ball.x;
						ballpt.y=ball.y;
						dbPOINT opprbpt;
						opprbpt.x=OpponentRobot[OppNO].x;
						opprbpt.y=OpponentRobot[OppNO].y;
						StdLineForm(opprbpt,ballpt,&lineoppball);
						Formulation formu;
						formu.a=1;
						formu.b=0;
						formu.c=-XIAOJINGQU-3.0;//23
						dbPOINT goal;
						if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1)
						{
							if(fabs(ball.y-goal.y)>4)
							{
								if(goal.y>ball.y)
								{
									if(goal.y-ball.y>8)
									{
										target.y=ball.y+6;
									}
									else if(goal.y-ball.y>6)
									{
										target.y=ball.y+4;
									}
									else
									{
										target.y=ball.y+2;
									}							
								}
								else
								{
									if(ball.y-target.y>8)
									{
										target.y=ball.y-6;
									}
									else if(ball.y-target.y>6)
									{
										target.y=ball.y-4;
									}
									else
									{
										target.y=ball.y-2;
									}							
								}	
							}
							else
							{
								target.y = ball.y;
							}
						}
						else
						{
							if(opprbpt.y>ball.y)
							{
								target.y=ball.y-6;
							}
							else
							{
								target.y=ball.y+6;
							}
						}	
					}
					else
					{
                        target.y = ball.y;
					}
				}
				//球向球门处运动，跑预测点
				else if(ball.x<60 && flag_1==1)//back
				{
					dbPOINT goal;
					Formulation formu;
					formu.a = 1;
					formu.b = 0;
					formu.c = 0;
					if(cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal)!=-1 && goal.y<115 && goal.y>65)
					{
						formu.c = -XIAOJINGQU-3.0;//23
						cn_2LinesCrossPoint(&ballCharacter.Formu,&formu,&goal);
						target.y = goal.y;
						if(goal.y>90)
							target.y = target.y+2;
						if(goal.y<90)
							target.y = target.y-2;//?????
						//
						if(dangerousflag==1)
						{
							Formulation lineoppball;
							dbPOINT ballpt;
							ballpt.x=ball.x;
							ballpt.y=ball.y;
							dbPOINT opprbpt;
							opprbpt.x=OpponentRobot[OppNO].x;
							opprbpt.y=OpponentRobot[OppNO].y;
							StdLineForm(opprbpt,ballpt,&lineoppball);
							dbPOINT goal2;
							if(cn_2LinesCrossPoint(&lineoppball,&formu,&goal2)!=-1)
							{
								if(fabs(goal2.y-target.y)>4)
								{
									if(goal2.y>target.y)
									{
										if(goal2.y-target.y>8)
										{
											target.y=target.y+4;
										}
										else if(goal2.y-target.y>6)
										{
											target.y=target.y+3;
										}
										else
										{
											target.y=target.y+2;
										}
									}
									else
									{
										if(target.y-goal2.y>8)
										{
											target.y=target.y-4;
										}
										else if(target.y-goal2.y>6)
										{
											target.y=target.y-3;
										}
										else
										{
											target.y=target.y-2;
										}
									}
								}	
							}
							else
							{
								if(opprbpt.y>ball.y)
								{
                                    target.y=target.y-4;
								}
								else
								{
									target.y=target.y+4;
								}	
							}
						}//

						if(defendmount==0&&goal.y>90)
						{
							target.y = target.y-2;
						}
						if(defendmount==0&&goal.y<90)
						{
							target.y = target.y+2;
						}
					}
					else//球来线与防线无交点 或 交点在球门区外
					{
						//球与点（0,90）的连线与x=20的交点的y坐标
						target.y = (ball.y-90)*target.x/ball.x+90;
					}
				}
				else //球停或球去||ball.x>60
				{
					target.y = (ball.y-90)*target.x/ball.x+90;
				}
				/////////////////////////////////////////////////////////////////////////

                double Yvalue;
				float robotY;
                robotY=(float)Robot[robotNo].y;
				robotY2=(float)Robot[robotNo].y;
				//同时有后卫和辅助后卫的情况
               	if(charrobot==1)
				{
					if(robotY>robotY1)//robotY1辅助后卫的站位
					{
						if(target.y>=90)
						{
							Yvalue=target.y+3;                   
						}
						else
						{
							Yvalue=target.y+7;//8                          
						}
						if(Yvalue>120)
							Yvalue= 120;
						if(Yvalue<70)
							Yvalue= 70;
						secondpt=(float)Yvalue-decisiondata[32][2];// 10 9
					}
					else
					{
						if(target.y<=90)
						{
							Yvalue=target.y-3; 
						}
						else
						{
							Yvalue=target.y-7;//8
						}
						if(Yvalue<60)
							Yvalue= 60;
						if(Yvalue>110)
							Yvalue=110;
						secondpt=(float)Yvalue+decisiondata[32][2];//10 9	 
					}
				}
                else
                {
					Yvalue=target.y;
					if(target.y>90)
					{
						Yvalue=target.y;						   
					}
					else 
					{   
						Yvalue=target.y;							
					}
					if(Yvalue<60)
						Yvalue = 60;
					if(Yvalue>120)
						Yvalue= 120;
					if(target.y>90)
					{
						secondpt=(float)Yvalue-10-3;//11确定回归点，可放大
					}
					if(target.y<=90)
					{
						secondpt=(float)Yvalue+10+3;//11确定回归点，可放大
					}
				}
                target.y=Yvalue;
				///////////////////////////////////////////////////////////////////////////
                showtarget=(float)target.y;		
				showtarget1=secondpt;
                ///secondpt0= secondpt;
				if(distRobot2Pt(Robot[robotNo],target) > distError)
					 ToPositionN(&Robot[robotNo],target,80,rbV);	//70
				
				else
				{
					if(Robot[robotNo].theta < Pi)
						TurnToAnglePD(&Robot[robotNo],Pi/2,NOCLOCK,rbV);
					else
						TurnToAnglePD(&Robot[robotNo],3*Pi/2,NOCLOCK,rbV);
				}
				
				//////////////////////////向两边推球////////////////////
				if(target.y>90 && ball.y>Robot[robotNo].y && ball.y<132 && ball.x<XIAOJINGQU+4.0 && ball.x>XIAOJINGQU-4.0 && (robotY>robotY1||defendmount==0))
				{
					pt.x = XIAOJINGQU+5.0;//25
					pt.y = 140;
					ToPositionNew(&Robot[robotNo],ball,pt,70,2,rbV);
				}
				else if(target.y<90&&ball.y<Robot[robotNo].y&&ball.y>48 && ball.x<XIAOJINGQU+4.0 && ball.x>XIAOJINGQU-4.0 && (robotY<robotY1||defendmount==0))
				{
					pt.x = XIAOJINGQU+5.0;//25
					pt.y = 40;
					ToPositionNew(&Robot[robotNo],ball,pt,70,2,rbV);
				}
				////////////////////////////////////////////////////////////
				//	AvoidSelfBump(&Robot[robotNo],target,1,rbV);
			}
			
			///////////////////////////////////////////////////////////
			//警察
			dbPOINT car5,cari;
			car5.x=Robot[5].x;			car5.y=Robot[5].y;
			cari.x=Robot[robotNo].x;	cari.y=Robot[robotNo].y;
			
			if(Robot[robotNo].y>65 && Robot[robotNo].y<115 && Robot[robotNo].x<15)
			{
				double angle,angle_e;
				angle=Robot[robotNo].theta;
				angle=cn_AngleTrimPI(angle);
				if (angle>Pi)
					angle_e=2*Pi-angle;
				if(angle>Pi/2)
					angle_e=Pi-angle;
				else
					angle_e=angle;
				if(angle_e>0.2)
					TurnToAnglePD(&Robot[robotNo],0,0,rbV);
			}

            if(iWarningFlag2==100&&Robot[robotNo].y>65&&Robot[robotNo].y<115&&Robot[robotNo].x<15&&cn_2PointsDist(cari,car5)<12)
			{
				position(&Robot[robotNo],target,rbV);	
			} 
		}
		break;
	case 33://帮助后卫
		{      
			dbPOINT target,pt;

			robotY1=(float)Robot[robotNo].y;

			target.x=decisiondata[33][0];//22;//20
			target.y=secondpt;
			/*if(target.y<60)
			target.y=60;
			if(target.y>120)
			target.y=120;*/
			if(distRobot2Pt(Robot[robotNo],target) > distError)
				ToPositionN(&Robot[robotNo],target,80,rbV);//60
			else
			{
				if(Robot[robotNo].theta < Pi)
					TurnToAnglePD(&Robot[robotNo],Pi/2,NOCLOCK,rbV);
				else
					TurnToAnglePD(&Robot[robotNo],3*Pi/2,NOCLOCK,rbV);
			}
			AvoidSelfBump(&Robot[robotNo],target,1,rbV);
			//////////////////////////向两边推球////////////////////
			if(target.y>90 && ball.y>Robot[robotNo].y&&ball.y<132&&ball.x<XIAOJINGQU+4.0&&ball.x>XIAOJINGQU-4.0&&robotY1>robotY2)
			{
				pt.x = XIAOJINGQU+5;//25
				pt.y = 140;
				ToPositionNew(&Robot[robotNo],ball,pt,70,2,rbV);
			}
			else if(target.y<90&&ball.y<Robot[robotNo].y&&ball.y>48&&ball.x<XIAOJINGQU+4.0&&ball.x>XIAOJINGQU-4.0&&robotY1<robotY2)
			{
				pt.x = XIAOJINGQU+5;//25
				pt.y = 40;
				ToPositionNew(&Robot[robotNo],ball,pt,70,2,rbV);
			}
			////////////////////////////////////////////////////////////
			////////////////////球近时旋转////////////////////////
			if(distRobot2Pt(Robot[robotNo],ball)<8&&ball.x<27&&ball.x>15)
			{	
				if(ball.y>Robot[robotNo].y)
				{
					rbV->LeftValue = 25;
					rbV->RightValue = -25;
				}
				else
				{	
					rbV->LeftValue = -25;
					rbV->RightValue = 25;
				}
			}
			
			///////////////////////////////////////////////////////////
			//警察
			dbPOINT car5,cari;
			car5.x=Robot[5].x;			car5.y=Robot[5].y;
			cari.x=Robot[robotNo].x;	cari.y=Robot[robotNo].y;
			
			if(Robot[robotNo].y>65 && Robot[robotNo].y<115 && Robot[robotNo].x<15)
			{
				double angle,angle_e;
				angle=Robot[robotNo].theta;
				angle=cn_AngleTrimPI(angle);
				if(angle>Pi/2)
					angle_e=Pi-angle;
				else
					angle_e=angle;
				
				if(angle_e>0.2)
					TurnToAnglePD(&Robot[robotNo],0,0,rbV);
			}
			
			if(iWarningFlag2==100 && Robot[robotNo].y>65 && Robot[robotNo].y<115 && Robot[robotNo].x<15
				&& cn_2PointsDist(cari,car5)<12)
			{
				position(&Robot[robotNo],target,rbV);	
			}	
		}
		break;
	case 38://中间跟球(used)
		{
			dbPOINT pt;
			pt.x = ball.x - 70;
			if(pt.x<50)
				pt.x = 50;
			pt.y = 90;
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				ToPositionN(&Robot[robotNo],pt,80,rbV);
				AvoidSelfRobots(&Robot[robotNo],pt,70,rbV);
				//AvoidBall(&Robot[robotNo],ball,pt,rbV);
				//				AvoidSelfBump(&Robot[robotNo],rbV);		
			}
			else
				TurnToAnglePD(&Robot[robotNo],0,0,rbV);			
		}
		break;
	case 39://发球回传
		{
		/*if(timer<STARTTIME)
		{
		rbV->LeftValue = rbV->RightValue = 20;
		}
		else
		{
		rbV->LeftValue = -100;
		rbV->RightValue =-60;
		}*/
			
            if(timer<STARTTIME)
			{
				rbV->LeftValue = 40;
				rbV->RightValue =-40;
			}
			else
			{
				rbV->LeftValue = 0;
				rbV->RightValue =0;
			}
			/*if(dmDEG.DESKickLR ==0)
			{
			rbV->LeftValue = -40;
			rbV->RightValue =40;
			}
			else
			{
			rbV->LeftValue = 40;
			rbV->RightValue =-40;
		}*/
		}
		break;
	case 40://发球射门
		{
			if(timer<STARTTIME)//+5
			{
				rbV->LeftValue = rbV->RightValue = 0;
			}
			else 
			{
				rbV->LeftValue = 120;//60+(timer-STARTTIME)*5;
				rbV->RightValue = 120;//60+(timer-STARTTIME)*5;
			}
			/*if(timer<STARTTIME+8)
			{
			rbV->LeftValue =120; 
			rbV->RightValue = -120;
			}
			else 
			{
			rbV->LeftValue = 0;//60+(timer-STARTTIME)*5;
			rbV->RightValue = 0;//60+(timer-STARTTIME)*5;
		}*/
		}
		break;
	case 41://高速直线
		{
			rbV->LeftValue = 90;
			rbV->RightValue = 90;
		}
		break;
	case 42://高速弧线
		{	//Vect_MidShoot(Robot[robotNo],ball,rbV);	
			//if(timer<STARTTIME+8)
			if(timer<2)
			{
				if(Robot[robotNo].y>90)
				{
				//	rbV->LeftValue = 10+timer*14;//90
				//	rbV->RightValue = 10+timer*8;//90
					TurnToAnglePD(&Robot[robotNo],Pi/15,0,rbV);
				}
				else
				{
				//	rbV->LeftValue = 10+timer*8;//90
			    //    rbV->RightValue = 10+timer*14;//90
					TurnToAnglePD(&Robot[robotNo],Pi/15,0,rbV);
				}
			}
			else
				/*
			{  	           
	            rbV->LeftValue = 80;//60+(timer-STARTTIME)*5;
				rbV->RightValue = 80;//60+(timer-STARTTIME)*5;
			}
			*/
			{
			dbPOINT goal;
			goal.x = 220;
			goal.y = 90;
			CS_ToPositionNew(&Robot[robotNo],ball,goal,1,rbV);
			}
		}
		break;
	case 43://右拐弯弧线
		{
			
			rbV->LeftValue = 16;
			rbV->RightValue = 10;
		}
		break;
	case 44://左拐弯弧线
		{
			rbV->LeftValue = 10;//20
			rbV->RightValue = 16;//50;
		}
		break;
	case 46://高速直线
		{
			if(timer<STARTTIME-3)//+5
			{
				rbV->LeftValue = rbV->RightValue = 0;
			}
			else 
			{
				rbV->LeftValue = 70;//60+(timer-STARTTIME)*5;
				rbV->RightValue = 70;//60+(timer-STARTTIME)*5;
			}
		}
		break;
	case 47://大禁区上跟球x=40
		{
			if(ball.x<46&&ball.x>=35)
			{
				dbPOINT temp;
				if(ball.y>Robot[robotNo].y)
				{	
					temp.x = 50;
					temp.y = 140;
					if(ball.y<90)
					{
						temp.x = 50;
						temp.y = 120;
					}
				}
				else
				{
					temp.x = 50;
					temp.y = 40;
					if(ball.y>90)
					{
						temp.x = 50;
						temp.y = 60;
					}
				}
				ToPositionNew(&Robot[robotNo],ball,temp,65,2,rbV);
			}	
			else
			{
				if(ball.x>38&&distRobot2Pt(Robot[robotNo],ball)<8)
				{
					if(ball.y>90)
					{
						rbV->LeftValue = -25;
						rbV->RightValue = 25;
					}
					else
					{
						rbV->LeftValue = 25;
						rbV->RightValue = -25;
					}
				}
				else
				{
					dbPOINT pt;
					pt.x = 40;
					pt.y = ball.y;
					if(pt.y>120)
						pt.y = 135;
					if(pt.y<60)
						pt.y = 45;
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
					{
						ToPositionPD(&Robot[robotNo],pt,60,ballCharacter.velocity,rbV);
						//					AvoidSelfBump(&Robot[robotNo],rbV);
					}
					else
					{
						if(ball.y<120&&ball.y>60)
							TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);
						else
							TurnToAnglePD(&Robot[robotNo],-Pi,0,rbV);
					}		
				}
			}
		}
		break;
	case 48://大禁区上跟球x=55
		{
			if(ball.x<60&&ball.x>49)
			{
				dbPOINT temp;
				if(ball.y>Robot[robotNo].y)
				{	
					temp.x = 60;
					temp.y = 140;
				}
				else
				{
					temp.x = 60;
					temp.y = 40;
				}
				ToPositionNew(&Robot[robotNo],ball,temp,60,2,rbV);
			}
			else
			{
				if(ball.x>38&&distRobot2Pt(Robot[robotNo],ball)<8)
				{
					if(ball.y>90)
					{
						rbV->LeftValue = -25;
						rbV->RightValue = 25;
					}
					else
					{
						rbV->LeftValue = 25;
						rbV->RightValue = -25;
					}
				}
				else
				{
					dbPOINT pt;
					pt.x = 55;
					pt.y = ball.y;
					if(ball.y>135)
						pt.y = 135;
					if(ball.y<45)
						pt.y = 45;
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
					{
						ToPositionPD(&Robot[robotNo],pt,60,ballCharacter.velocity,rbV);
						//					AvoidSelfBump(&Robot[robotNo],rbV);
					}
					else
					{
						if(ball.y<120&&ball.y>60)
							TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);
						else
							TurnToAnglePD(&Robot[robotNo],-Pi,0,rbV);
						//TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);
					}
				}
			}
		}
		break;
	case 50:
		{
			dbPOINT pt={200,90};
			if(ball.x>197&& ball.y<80)
			{
				pt.x=197;
				pt.y=70;
			}
			if(ball.x>197&& ball.y>100)
			{
				pt.x=197;
				pt.y=110;
			}
			
			
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				ToPositionPD(&Robot[robotNo],pt,80,ballCharacter.velocity,rbV);
			}
			else
			{
				if(ball.y<120&&ball.y>60)
					TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);
				else
					TurnToAnglePD(&Robot[robotNo],-Pi,0,rbV);
			}
			
			
			
			if(ball.x>190 && distRobot2Pt(Robot[robotNo],ball)<10)
			{
				if(ball.y>Robot[robotNo].y)
				{
					rbV->LeftValue = 50;
					rbV->RightValue = -50;
				}
				else
				{
					rbV->LeftValue = -50;
					rbV->RightValue = 50;
				}
			}
		}
		break;
	case 60://全场协助
		{
			dbPOINT pt;
			//球来
			if(flag_1==1)
				pt.x = ball.x-30-ballCharacter.velocity*10;
			else
				pt.x = ball.x-30;
			
			if(ball.x>110)
				pt.x = ball.x - 40;
			
			if(pt.x<0)
				pt.x=0;
			
			pt.y = 90+(ball.y-90)*pt.x/ball.x;
			
			if(pt.x>120)
			{
				if(pt.y>90 && pt.y<105)
					pt.y = 105;
				else if(pt.y<90 && pt.y>75)
					pt.y = 75;
			}
			if(pt.x<50)
				pt.x = 50;
			//防入
			OutOfForbbidenZone(Robot[robotNo],pt);
			
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				ToPositionN(&Robot[robotNo],pt,90,rbV);
				AvoidSelfRobotsM(&Robot[robotNo],pt,60,rbV);
			}
			else
			{
				if(ball.x<190)
					AdaptAngle(&Robot[robotNo],rbV,1);
				else
				{
					dbPOINT pt;
					pt.x = 220;
					pt.y = 90;
					TurnToPointPD(&Robot[robotNo],pt,0,rbV);
					AvoidSelfRobotsM(&Robot[robotNo],pt,60,rbV);
				}
			}
		}
		break;
	case 61://中前卫(5-5);
		{
			MidActAndDefend(&Robot[robotNo],ball,rbV); 
		}
		break;
	case 62://上协助  
		{
			dbPOINT	pt;
			pt.x = ball.x - NUMBERLAX;
			pt.y = ball.y + NUMBERLAY;
			if(pt.x<45)
				pt.x = 45;
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				ToPositionN(&Robot[robotNo],pt,80,rbV);
				
				/*if(distRobot2Pt(Robot[robotNo],pt)>20)
				{
				if(Robot[robotNo].x < pt.x)
				AvoidALLRobots(&Robot[robotNo],pt,70,rbV);
				else
				AvoidSelfRobots(&Robot[robotNo],pt,70,rbV);
			}*/
				AvoidSelfRobotsM(&Robot[robotNo],pt,60,rbV);////////////
				
				AvoidBall(&Robot[robotNo],ball,pt,rbV);
			}
			else
				AdaptAngle(&Robot[robotNo],rbV,1);
			//TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);	
		}
		break;
	case 63://下协助
		{
			dbPOINT	pt;
			pt.x = ball.x - NUMBERLAX;
			pt.y = ball.y - NUMBERLAY;
			if(pt.x<45)
				pt.x = 45;
			OutOfForbbidenZone(Robot[robotNo],pt);
			if(distRobot2Pt(Robot[robotNo],pt)>distError)
			{
				ToPositionN(&Robot[robotNo],pt,80,rbV);
				/*if(distRobot2Pt(Robot[robotNo],pt)>20)
				{
				if(Robot[robotNo].x < pt.x)
				AvoidALLRobots(&Robot[robotNo],pt,70,rbV);
				else
				AvoidSelfRobots(&Robot[robotNo],pt,70,rbV);
			}*/
				
				AvoidSelfRobotsM(&Robot[robotNo],pt,70,rbV);/////////////
				AvoidBall(&Robot[robotNo],ball,pt,rbV);
			}
			else
				//TurnToAnglePD(&Robot[robotNo],Pi/2,0,rbV);
				AdaptAngle(&Robot[robotNo],rbV,1);
		}
		break;
	case 64:
		{
			rbV->LeftValue = 90;
			rbV->RightValue = 90;
		}
		break;
	case 65:
		{
			if (timer<30)
			{
				timer++;
			}
			rbV->LeftValue = 100;//timer*2.3+50;//90
			rbV->RightValue = 100;//timer*2.3+50;//90
		}
		break;
	case 66://上协助直冲射门
		{   
			static int shootsign=0,sign=0;
			dbPOINT	pt,homept,robotpt;
			homept.x=220;
			homept.y=90;
            //dbPOINT joint;
			/* double  Anglerb2R, Anglerpt2R,theta1;*/
			double theta,/*dx,dy,*/dx1,dy1,dx2,dy2,ds,ds1;
            Formulation line_b2d;
            pt.x = ball.x -decisiondata[66][0];// 30;//NUMBERLAX
			pt.y = ball.y +decisiondata[66][1];// 25;//NUMBERLAY
			if(pt.x<45)
				pt.x = 45;
			//计算要转的角度
			dx2=homept.x-Robot[robotNo].x;
			dy2=homept.y-Robot[robotNo].y;
			theta=atan2(dy2,dx2);
			theta = cn_AngleTrim2PI(theta);
            Robot[robotNo].theta= cn_AngleTrim2PI(Robot[robotNo].theta);
            robotpt.x=Robot[robotNo].x;robotpt.y=Robot[robotNo].y;
            StdLineForm(homept,robotpt,&line_b2d);
            ds=cn_PointLineDist(ball,&line_b2d);
            dx1 = ball.x - Robot[robotNo].x;
            dy1 = ball.y - Robot[robotNo].y;
			ds1=sqrt(dx1*dx1+dy1*dy1);
            if(ds1<40&&Robot[robotNo].y>(ball.y+5)&&Robot[robotNo].x<(ball.x-5)&&(fabs(ds)<10)&&
				(theta<Pi/12||theta<23*Pi/12||(11*Pi/12<theta&&theta<13*Pi/12))
				)
			{     
				ToPositionForShoot(&Robot[robotNo],ball,0,100,rbV);
				if(ballCharacter.velocity<0.7)
					shootsign = 8;
				else
					shootsign = 3;
				
			}
			else
			{
				if(shootsign!=0)
				{   
                    ToPositionForShoot(&Robot[robotNo],ball,0,100,rbV);
                    shootsign--;
				}
				else
				{
					if(ball.x>185&&65<ball.y&&ball.y<115)
					{
						pt.x=160;
						pt.y=120;///////
                        theta=-0.147*Pi;//11*Pi/12;
					}
					if(pt.y>175)
                        pt.y=175;
					OutOfForbbidenZone(Robot[robotNo],pt);
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
					{
						ToPositionN(&Robot[robotNo],pt,80,rbV);
						AvoidSelfRobotsM(&Robot[robotNo],pt,60,rbV);
						AvoidBall(&Robot[robotNo],ball,pt,rbV);
					}
					else
					{
						TurnToAnglePD(&Robot[robotNo],theta,0,rbV);
                        if(theta<Pi/14||theta<27*Pi/14||(13*Pi/14<theta&&theta<15*Pi/14))
                            sign=1;
					}
					
				}	
			}
		}
		break;
	case 67://下协助直冲射门
		{   
			static int shootsign=0,sign=0;
			dbPOINT	pt,homept,robotpt;
			homept.x=220;
			homept.y=90;
            //dbPOINT joint;
			//  double  /*Anglerb2R, Anglerpt2R,*/theta1;
			double theta,dx1,dy1,dx2,dy2,ds,ds1;
            Formulation line_b2d;
            pt.x = ball.x -decisiondata[67][0];//30; //NUMBERLAX;
			pt.y = ball.y -decisiondata[67][1];//25; //NUMBERLAY;
			if(pt.x<45)
				pt.x = 45;
			//计算要转的角度
			dx2=homept.x-Robot[robotNo].x;
			dy2=homept.y-Robot[robotNo].y;
			theta=atan2(dy2,dx2);
			theta = cn_AngleTrim2PI(theta);
			//joint.y=(ball.y-Robot[robotNo].y)*(220-Robot[robotNo].x)/(ball.x-Robot[robotNo].x)+90;
            Robot[robotNo].theta= cn_AngleTrim2PI(Robot[robotNo].theta);
            robotpt.x=Robot[robotNo].x;robotpt.y=Robot[robotNo].y;
            StdLineForm(homept,robotpt,&line_b2d);
            ds=cn_PointLineDist(ball,&line_b2d);
            dx1 = ball.x - Robot[robotNo].x;
            dy1 = ball.y - Robot[robotNo].y;
			ds1=sqrt(dx1*dx1+dy1*dy1);

            if(ds1<40&&sign==1&&Robot[robotNo].y<(ball.y-5)&&
				Robot[robotNo].x<(ball.x-5)&&(fabs(ds)<10)&&
				(theta<Pi/12||theta<23*Pi/12||(11*Pi/12<theta&&theta<13*Pi/12))
				)
			{     
				ToPositionForShoot(&Robot[robotNo],ball,0,100,rbV);
				if(ballCharacter.velocity<0.7)
					shootsign = 8;
				else
					shootsign = 3;
				
			}
			else
			{
				if(shootsign!=0)
				{   
					//CS_ToPositionNew(&Robot[robotNo],ball,homept,0,rbV);
					ToPositionForShoot(&Robot[robotNo],ball,0,100,rbV);
                    shootsign--;
				}
				else
				{
					if(ball.x>185&&65<ball.y&&ball.y<115)
					{
						pt.x=160;
						pt.y=60;
                        theta=0.147*Pi;//Pi/12;
					}
					if(pt.y<7)
                        pt.y=7;
					OutOfForbbidenZone(Robot[robotNo],pt);
					if(distRobot2Pt(Robot[robotNo],pt)>distError)
					{
						ToPositionN(&Robot[robotNo],pt,80,rbV);
						AvoidSelfRobotsM(&Robot[robotNo],pt,60,rbV);
						AvoidBall(&Robot[robotNo],ball,pt,rbV);
					}
					else
					{
						// AdaptAngle(&Robot[robotNo],rbV,1);
						TurnToAnglePD(&Robot[robotNo],theta,0,rbV);
                        if(theta<Pi/14||theta<27*Pi/14||(13*Pi/14<theta&&theta<15*Pi/14))
							sign=1;
					}
				}	
			}
		}
		break;
	case 68://全场协助射门//用于X>60的情况下使用
		{
			int ptflag=0;
			dbPOINT Target,homept,homept1,targetball,pt,homept2;
			int iii=0;
			double theta,s,endtheta;
			s=35;
            homept.x=223;
			homept.y=90;
            pt.x=220;
			pt.y=90;
			if(ball.y>100)
				homept.y=100;
            if(ball.y<80)
				homept.y=80;
            homept1.x=0;
            homept1.y=90;
			if(ball.y>=110)
				homept1.y=105;
            if(ball.y<=70)
				homept1.y=75;
			if(ball.y>150)
			{
				homept2.x=35;
				homept2.y=130;
			}
			else if(ball.y>115)
			{
				homept2.x=15;
				homept2.y=115;
			}
			else if(ball.y>65)
			{
				homept2.x=0;
				homept2.y=90;
			}
			else if(ball.y>30)
			{
				homept2.x=15;
				homept2.y=65;
			}
			else
			{
				homept2.x=35;
				homept2.y=50;
			}
			
			/////////////////////////////确定协助点/////////////////////////////////
			double yanchi68;
			yanchi68=0;
			double bvangle;
			bvangle=cn_AngleTrim2PI(ballCharacter.angle);
			targetball.x=ballCharacter.velocity*cos(bvangle)*yanchi68+ball.x;
            targetball.y=ballCharacter.velocity*sin(bvangle)*yanchi68+ball.y;
			if(targetball.x>215)//200
			{   
				iii=1;
				theta=cn_LineAngle(homept2, targetball);
                Target.x=targetball.x-40;///50
                Target.y=targetball.y-tan(theta)*40;//
				
				
				
			}
			
			else if(targetball.x>140)
			{
				theta=cn_LineAngle(homept2, targetball);
                Target.x=targetball.x-40;///50
                Target.y=targetball.y-tan(theta)*40;//
			}
			else if(targetball.x>110)
			{    
				pt.x=targetball.x;
				pt.y=targetball.y;
				theta=cn_LineAngle(homept2, targetball);
                Target.x=targetball.x-40;///
                Target.y=targetball.y-tan(theta)*40;
				if(Target.x<45)
					Target.x=55;
				
                
				
			}
			else
			{ 
				ptflag=1;
				pt.x=targetball.x;
				pt.y=targetball.y;
				///if() 
				theta=cn_LineAngle(homept1, targetball);
				//Target.x=targetball.x-32;
				//Target.y=targetball.y-tan(theta)*32;
				Target.x=targetball.x-32;
				Target.y=targetball.y-tan(theta)*32;
				if(Target.x<=45)
				{ 
					Target.x=55; 
					if(targetball.y>135)
					{
						Target.x=targetball.x-15;
						Target.y=targetball.y-15;
						if(Target.y<135)
							Target.y=135;
					}
					if(targetball.y<45)
					{
						Target.x=targetball.x-15;
						Target.y=targetball.y+15;
						if(Target.y>45)
							Target.y=45;
					}
				}
				
				
			}
			
			if(Target.y<7)
				Target.y=7;
			if(Target.y>173)
				Target.y=173;
            //确定射门条件
            static int shootsign=0,sign=0,robotNum;
            OutOfForbbidenZone(Robot[robotNo],Target);
            if(distRobot2Pt(Robot[robotNo],Target)>distError)
			{
				////ToPositionN(&Robot[robotNo],Target,80,rbV);
				//CS_ToPositiontoAngle(&Robot[robotNo],Target,homept,90,rbV);
				//CS_ToPositiontoAngle(&Robot[robotNo],Target,homept,90,rbV);
				//AvoidSelfRobotsM(&Robot[robotNo],Target,60,rbV);
				CS_ToPosition68(&Robot[robotNo],ball,Target,60,EndProcessFlag,rbV);
				//AvoidBall(&Robot[robotNo],ball,Target,rbV);
				//AvoidSelfDeal(&Robot[robotNo], 30, rbV);
			}
            else
			{
				TurnToAnglePD(&Robot[robotNo],0,0,rbV);
				if(ptflag==1)
				{
					pt=ball;
					TurnToPointPD(&Robot[robotNo],pt,0,rbV);
				}
				
				//AdaptAngle(&Robot[robotNo],rbV,1);
				
				//TurnToAnglePD(&Robot[robotNo],theta,0,rbV);
			}
			robotNum=robotNo;//记录机器人的号码，用于角色转换
		}
		break;
	// 	case 68://全场协助射门//用于X》60的情况下使用
// 		{
// 			int ptflag=0;
// 			dbPOINT Target,homept1,targetball,pt,homept2;
// 			double theta;
//             pt.x=220;
// 			pt.y=90;
// 
// 			//homept1
//             homept1.x=0;
//             homept1.y=90;
// 			if(ball.y>=110)
// 				homept1.y=105;
//             if(ball.y<=70)
// 				homept1.y=75;
// 
// 			//homept2
// 			if(ball.y>150)
// 			{
// 				homept2.x=35;
// 				homept2.y=130;
// 			}
// 			else if(ball.y>115)
// 			{
// 				homept2.x=15;
// 				homept2.y=115;
// 			}
// 			else if(ball.y>65)
// 			{
// 				homept2.x=0;
// 				homept2.y=90;
// 			}
// 			else if(ball.y>30)
// 			{
// 				homept2.x=15;
// 				homept2.y=65;
// 			}
// 			else
// 			{
// 				homept2.x=35;
// 				homept2.y=50;
// 			}
// 			/////////////////////////////确定协助点/////////////////////////////////
// 			double yanchi68;
// 			yanchi68=0;
// 			double bvangle;
// 			bvangle=cn_AngleTrim2PI(ballCharacter.angle);
// 			targetball.x=ballCharacter.velocity*cos(bvangle)*yanchi68+ball.x;
//             targetball.y=ballCharacter.velocity*sin(bvangle)*yanchi68+ball.y;
// 			if(targetball.x>110)
// 			{  
// 				theta=cn_LineAngle(homept2, targetball);
//                 Target.x=targetball.x-50;////////////////////
//                 Target.y=targetball.y-tan(theta)*50;			
// 			}
// 			else
// 			{
// 				ptflag=1;
// 				theta=cn_LineAngle(homept1, targetball);
// 				Target.x=targetball.x-32;
// 				Target.y=targetball.y-tan(theta)*32;
// 				if(Target.x<=45)
// 				{
// 					Target.x=45; //55
// 					if(targetball.y>135)
// 					{
// 						Target.x=targetball.x-15;
// 						Target.y=targetball.y-15;
// 						if(Target.y<135)
// 							Target.y=135;
// 					}
// 					if(targetball.y<45)
// 					{
// 						Target.x=targetball.x-15;
// 						Target.y=targetball.y+15;
// 						if(Target.y>45)
// 							Target.y=45;
// 					}
// 				}	
// 			}
// 			if (((Target.x>110&&Target.y>70&&Target.y<110)||
// 				(Target.x>110&&Target.y>50&&Target.y<70&&down==-1)||
// 				(Target.x>110&&Target.y>110&&Target.y<130&&down==1))&&
// 				(ball.x<190||ball.y<55||ball.y>125))
// 			{
// 				Target.x=120;
// 				Target.y=90;
// 				ptflag=1;
// 			}
// 			if(Target.y<7)
// 				Target.y=7;
// 			if(Target.y>173)
// 				Target.y=173;
//             //确定射门条件
//             static int shootsign=0,sign=0;
//             OutOfForbbidenZone(Robot[robotNo],Target);
//             if(distRobot2Pt(Robot[robotNo],Target)>distError)
// 			{
// 				//ToPositionN(&Robot[robotNo],Target,80,rbV);
// 				//CS_ToPositiontoAngle(&Robot[robotNo],Target,homept,90,rbV);
// 				//CS_ToPositiontoAngle(&Robot[robotNo],Target,homept,90,rbV);
// 				//AvoidSelfRobotsM(&Robot[robotNo],Target,60,rbV);
// 				CS_ToPosition68(&Robot[robotNo],ball,Target,60,EndProcessFlag,rbV);
// 				//AvoidBall(&Robot[robotNo],ball,Target,rbV);
// 				//AvoidSelfDeal(&Robot[robotNo], 30, rbV);
// 			}
//             else
// 			{
// 				AdaptAngle(&Robot[robotNo],rbV,1);
// 				//TurnToAnglePD(&Robot[robotNo],0,0,rbV);
// 				if(ptflag==1)
// 				{
// 					pt=ball;
// 					TurnToPointPD(&Robot[robotNo],pt,0,rbV);
// 				}	
// 				//AdaptAngle(&Robot[robotNo],rbV,1);
// 				//TurnToAnglePD(&Robot[robotNo],theta,0,rbV);
// 			}
// 
// 			//记录机器人的号码，与2号角色的“转换”
//			robot68=robotNo;
// 			float temp2,temp68;
// 			dbPOINT goal;
// 			goal.x=wallright+3;
// 			goal.y=walltop/2;
// 			temp2=GetCharPerformance(2,Robot[robot2],ball,goal);
// 			temp68=GetCharPerformance(2,Robot[robot68],ball,goal);
// 			if (temp68<temp2)
// 			{
// 				New_EndProcess68(&Robot[robotNo],goal,ball,rbV);
// 			}
// 			dbPOINT rpt;
// 			rpt.x=Robot[robot2].x;
// 			rpt.y=Robot[robot2].y;
// 			if (distRobot2Pt(Robot[robotNo],rpt)<20)
// 			{
// 				AvoidSelfShooter(&Robot[robotNo],ball,rbV);
// 			}
//		}
//		break;
	default:
		{
			rbV->LeftValue = 0;
			rbV->RightValue = 0;
		}
		break;
	}
}


//角色集

//决策类函数结束
/**********************-----yg程序的终点-----*******************/
//检验
/******************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

void CDecisionMakingx::Position( dbROBOTPOSTURE *robot, double x, double y,dbLRWheelVelocity* pLRWheelVelocity )
{
	int desired_angle = 0, theta_e = 0, d_angle = 0, vl, vr, vc = 70;
	
	double dx, dy, d_e, Ka = 10.0/90.0;
	dx = x - robot->x;
	dy = y - robot->y;
	
	d_e = sqrt(dx * dx + dy * dy);
	if (dx == 0 && dy == 0)
		desired_angle = 90;
	else
		desired_angle = (int)(180. / Pi * atan2((double)(dy), (double)(dx)));
	theta_e = (int)(desired_angle - (int)robot->theta/Pi*180);
	
	while (theta_e > 180) theta_e -= 360;
	while (theta_e < -180) theta_e += 360;
	
	if (d_e > 100.) 
		Ka = 17. / 90.;
	else if (d_e > 50)
		Ka = 19. / 90.;
	else if (d_e > 30)
		Ka = 21. / 90.;
	else if (d_e > 20)
		Ka = 23. / 90.;
	else 
		Ka = 25. / 90.;	
	if (theta_e > 95 || theta_e < -95)
	{
		theta_e += 180;		
		if (theta_e > 180) 
			theta_e -= 360;
		if (theta_e > 80)
			theta_e = 80;
		if (theta_e < -80)
			theta_e = -80;
		if (d_e < 5.0 && abs(theta_e) < 40)
			Ka = 0.1;
		vr = (int)(-vc * (1.0 / (1.0 + exp(-3.0 * d_e)) - 0.3) + Ka * theta_e);
		vl = (int)(-vc * (1.0 / (1.0 + exp(-3.0 * d_e)) - 0.3) - Ka * theta_e);
	}	
	else if (theta_e < 85 && theta_e > -85)
	{
		if (d_e < 5.0 && abs(theta_e) < 40)
			Ka = 0.1;
		vr = (int)( vc * (1.0 / (1.0 + exp(-3.0 * d_e)) - 0.3) + Ka * theta_e);
		vl = (int)( vc * (1.0 / (1.0 + exp(-3.0 * d_e)) - 0.3) - Ka * theta_e);
	}
	else
	{
		vr = (int)(+.17 * theta_e);
		vl = (int)(-.17 * theta_e);
	}
	pLRWheelVelocity->LeftValue = vl;
	pLRWheelVelocity->RightValue = vr;
	
}
***************************************/
/**************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::BoundDefence(RobotInford charRobot, dbPOINT ballPt,int boundNo, double x, double y, dbLRWheelVelocity &rbV)
{
	dbPOINT	tempPt;
	switch(boundNo)
	{
	case	1:
		{
			tempPt.x = NUMBER4;
			tempPt.y = y;
		}
		break;
	case	2:
		{
			tempPt.x = x;
			tempPt.y = walltop - NUMBER4;
		}
		break;
	case	3:
		{
			tempPt.x = wallright -NUMBER4;
			tempPt.y = y;
		}
		break;
	case	4:
		{
			tempPt.x = x;
			tempPt.y = NUMBER4;
		}
		break;
	default:
		break;
	}
	if(distRobot2Pt(charRobot,tempPt)>2)
		ToPositionPD(&charRobot,tempPt,70,0,&rbV);
	else 
		TurnToPointPD(&charRobot,ballPt,0,&rbV);
	return 1;
}
**********************************/

int CDecisionMakingx::BoundPushBall(RobotInford charRobot,dbPOINT ballPt,dbLRWheelVelocity &rbV)
{
    int		boundAreaNo;
	double	errord,errord1;
	double  dx,dy,dist;
	double  TurnV;
	double  distT,d1,d2;
	
	errord = 10;
	errord1 = 0;
	
	boundAreaNo = GetBoundAreaNo(ballPt);
	charRobot.theta = cn_AngleTrim2PI(charRobot.theta);
	dbPOINT	tempPt,target;
	if(ballPt.x<errord1)///////把球限定在场地内
		ballPt.x = errord1;
	if(ballPt.y<errord1)
		ballPt.y = errord1;
	if(ballPt.x >wallright - errord1)
		ballPt.x = wallright - errord1;
	if(ballPt.y >walltop - errord1)
		ballPt.y = walltop - errord1;
    if(ball.x<35)
	{
		TurnV=40;//50
	}
	else
	{
		TurnV =decisiondata[1][0];//60;//70
	}
    
	distT =decisiondata[1][2];//7;
	d1 = 6;//离边界距离
	d2 = decisiondata[1][3];//8;//沿边界距离
	
	dbPOINT cs_robot,goal;
	cs_robot.x = charRobot.x;
	cs_robot.y = charRobot.y;
    goal.x = 220.0+3.0;
	goal.y = 90;//对方球门中线；
	
	///////////////////////////////////////////////////////////////////////////////	
	New_EndProcess(1,&charRobot,goal,ball,&rbV);//得到末端标志
	///////////////////////////////////////////////////////////////////////////////	
	
	switch(boundAreaNo)
	{
	case	1://主要目的是往外转球
		{  
			tempPt.x = NUMBER2;//3
			tempPt.y = walltop + NUMBER2;
			
			//防止与后卫相撞处理
			if(ballPt.y<145&&charRobot.x>ballPt.x&&(ballPt.y-charRobot.y)/(ballPt.x-charRobot.x)>-3/4)
			{
				target.x = ballPt.x + d1;
				target.y = ballPt.y - d2;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);
				if(dist>2)
				{
					ToPositionN(&charRobot,target,55,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				return 1;
			}
			
			//车在球前的处理
			if(charRobot.x<errord&&charRobot.y>=ballPt.y)
			{
				target.x = ballPt.x + d1;
				target.y = ballPt.y - d2;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>2)
				{
					ToPositionN(&charRobot,target,70,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				return 1;
			}
			
			//角度不好时的处理
			if(charRobot.x<errord&&(charRobot.theta>=0&&charRobot.theta<.4*Pi||charRobot.theta>0.6*Pi&&charRobot.theta<1.4*Pi||charRobot.theta>1.6*Pi&&charRobot.theta<2*Pi))
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				dbPOINT rbPt;
				rbPt.x = charRobot.x;
				rbPt.y = charRobot.y;
				double Error_theta = Getpt2ptAngle(rbPt,ballPt) - charRobot.theta;
				if(Error_theta<0)
					Error_theta = -Error_theta;
				if(Error_theta>Pi)
					Error_theta -= Pi;
				if(Error_theta>Pi/2)
					Error_theta = Pi - Error_theta;
				if(dist>distT)//7
				{
					if(Error_theta<0.15*Pi)
						ToPositionN(&charRobot,ballPt,50,&rbV);
					else
					{
						static int IsBoundFlag = 0;
						if(charRobot.x <= 5) 
							IsBoundFlag++;	
						else 
							IsBoundFlag = 0;
						if(IsBoundFlag > 20)
						{
							dbPOINT pt;
							pt.y = charRobot.y;
							pt.x = 8;
							ToPositionN(&charRobot,pt,60,&rbV);
						}
						else
							TurnToPointPD(&charRobot,ballPt,0,&rbV);
					}
				}
				else
				{
					rbV.LeftValue = TurnV;
					rbV.RightValue = -TurnV;
				}
				return	1;
			}
			
			//球在角落时的处理
			if(ballPt.x<8&&ballPt.y>walltop-8)
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>distT)
				{
					ToPositionN(&charRobot,ballPt,70,&rbV);
				}
				else
				{
					rbV.LeftValue = TurnV;
					rbV.RightValue = -TurnV;
				}
				return	1;
			}
		}
		break;
	case	2:
		{
            tempPt.x = wallright;
			tempPt.y = walltop - NUMBER2-3;
			dx = charRobot.x - ballPt.x;
			dy = charRobot.y - ballPt.y;
			dist = sqrt(dx*dx + dy*dy);
			if(ball.x>=CENTER_X && dx<0 && dist<=10 && ((charRobot.theta>Pi*5/6&&charRobot.theta<=Pi)||(charRobot.theta>Pi*11/6&&charRobot.theta<=2*Pi)))
			{
				tempPt.x = wallright + 5;
				tempPt.y = walltop/2;
			}
			
			dbPOINT mycar[12];
			int carnum;
			CRect rect((int)ball.x,(int)ball.y+7,(int)ball.x+20,(int)ball.y-7);
			GetWarInformation(rect,mycar,carnum,true);
			
			if((ball.x>=160||carnum!=0) && dx<0 && dist<7.5)
			{
				rbV.LeftValue = TurnV;
				rbV.RightValue = -TurnV;
				return 1;
			}
			
			//车在球前的处理
			if(charRobot.y>walltop-errord && charRobot.x>=ballPt.x)
			{
				target.x = ballPt.x - d2;
				target.y = ballPt.y - d1;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>2)
				{
					ToPositionN(&charRobot,target,70,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}

				if (distRobot2Pt(charRobot,ball)<7 && charRobot.y>ball.y&&charRobot.x-3.5>ball.x)
				{
					rbV.LeftValue=-TurnV;
					rbV.RightValue=TurnV;
				}
				else if (distRobot2Pt(charRobot,ball)<7 && charRobot.y<ball.y&&charRobot.x-3.5>ball.x)
				{
					rbV.LeftValue=TurnV;
					rbV.RightValue=-TurnV;
				}
				return 1;
			}
			//车在边界且车的角度不是水平的
			if(charRobot.y>walltop - errord&&(charRobot.theta>.2*Pi&&charRobot.theta<.8*Pi||charRobot.theta>1.2*Pi&&charRobot.theta<1.8*Pi))
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				dbPOINT rbPt;
				rbPt.x = charRobot.x;
				rbPt.y = charRobot.y;
				double Error_theta = Getpt2ptAngle(rbPt,ballPt) - charRobot.theta;
				if(Error_theta<0)
					Error_theta = -Error_theta;
				if(Error_theta>Pi)
					Error_theta -= Pi;
				if(Error_theta>Pi/2)
					Error_theta = Pi - Error_theta;
				
				if(dist>distT)
				{
					if(Error_theta<0.15*Pi)
						ToPositionN(&charRobot,ballPt,50,&rbV);
					else
					{
						static int IsBoundFlag = 0;
						if(charRobot.y > 176) //如果车撞边界
							IsBoundFlag++;	
						else 
							IsBoundFlag = 0;
						if(IsBoundFlag > 20)//后退
						{
							dbPOINT pt;
							pt.x = charRobot.x;
							pt.y = 170;//173
							ToPositionN(&charRobot,pt,60,&rbV);//
						}
						else
							TurnToPointPD(&charRobot,ballPt,0,&rbV);
					}
				}
				else
				{
					rbV.LeftValue = TurnV;//
					rbV.RightValue = -TurnV;//
				}
				return	1;
			}
			
			//球在角落时的处理
			if(ballPt.x>wallright-8&&ballPt.y>walltop-8)
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>distT)//6
				{
					ToPositionN(&charRobot,ballPt,70,&rbV);
				}
				else
				{
					rbV.LeftValue = TurnV;
					rbV.RightValue = -TurnV;
				}
				return	1;
			}

			if(EndProcessFlag == 1)
			{
                New_EndProcess(1,&charRobot,goal,ball,&rbV);	
				return 1;
			}
            else if(dist<7.0&&cs_robot.y>170&&cs_robot.x<ball.x&&ball.y>170)
			{
                rbV.LeftValue =TurnV ;//
				rbV.RightValue =-TurnV;//
				return 1;
			}
			else
			{
				CS_ToPositionNew(&charRobot,ballPt,tempPt,1,&rbV);
			}			
			return 1;		
		}
		break;
	case	3:
		{
			tempPt.x = wallright;
			tempPt.y = walltop/2 - 5;
			
			dx = charRobot.x - ballPt.x;
			dy = charRobot.y - ballPt.y;
			dist = sqrt(dx*dx + dy*dy);
			
			CRect rect((int)ball.x-6,(int)ball.y,(int)ball.x+6,(int)ball.y-10);
			int num;
			GetWarInformation(rect,NULL,num,false);
			if(EndProcessFlag==0&&num==0 && dy>0 && dist<8)
			{
				rbV.LeftValue =TurnV ;//
				rbV.RightValue =-TurnV;//
				return 1;
			}
			
			
			//车在球前的处理
			if(charRobot.x>wallright-errord&&charRobot.y<=ballPt.y)
			{
				target.x = ballPt.x - d1;
				target.y = ballPt.y + d2;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);   
				
				if(dist>2)
				{
					ToPositionN(&charRobot,target,70,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				return 1;
			}
			
			//角度不好时的处理
			if(charRobot.x>wallright - errord&&(charRobot.theta>=0&&charRobot.theta<.4*Pi||charRobot.theta>.6*Pi&&charRobot.theta<1.4*Pi||charRobot.theta>1.6*Pi&&charRobot.theta<2*Pi))
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				dbPOINT rbPt;
				rbPt.x = charRobot.x;
				rbPt.y = charRobot.y;
				double Error_theta = Getpt2ptAngle(rbPt,ballPt) - charRobot.theta;
				if(Error_theta<0)
					Error_theta = -Error_theta;
				if(Error_theta>Pi)
					Error_theta -= Pi;
				if(Error_theta>Pi/2)
					Error_theta = Pi - Error_theta;
				if(dist>distT)
				{
					if(Error_theta<0.1*Pi)
						ToPositionN(&charRobot,ballPt,50,&rbV);
					else
						TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				else
				{
					rbV.LeftValue = TurnV;
					rbV.RightValue = -TurnV;
				}
				return	1;
			}
			
			static int count=0;
			if(num!=0 && charRobot.y>ball.y && charRobot.y<ball.y+10 && 
				distRobot2Pt(charRobot,ballPt)<10)
				count++;
			else
				count = 0;
			if(count>20)
			{   
				if(charRobot.x<=wallright-5)
				{
                    rbV.LeftValue = TurnV;
					rbV.RightValue = -TurnV;
				}
				else
				{
                    dbPOINT tempPt;
					tempPt.x = charRobot.x - 5;
					tempPt.y = charRobot.y + 10;
					ToPositionN(&charRobot,tempPt,60,&rbV);
				}
				return 1;
			}
		}
		break;
	case	4:
		{
			tempPt.x = NUMBER2;
			tempPt.y = NUMBER2;
			
			//防止与后卫相撞处理
			if(ballPt.y>35&&charRobot.x>ballPt.x&&(ballPt.y-charRobot.y)/(ballPt.x-charRobot.x)<3/4)
			{
				target.x = ballPt.x + d1;
				target.y = ballPt.y + d2;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);
				if(dist>2)
				{
					ToPositionN(&charRobot,target,55,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				return 1;
			}
            //车在球前的处理
			if(charRobot.x<errord&&charRobot.y<=ballPt.y)
			{
				target.x = ballPt.x + d1;
				target.y = ballPt.y + d2;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>2)
				{
					ToPositionN(&charRobot,target,70,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				return 1;
			}
			
			//角度不好时的处理
			if(charRobot.x<errord&&(charRobot.theta>=0&&charRobot.theta<.4*Pi||charRobot.theta>.6*Pi&&charRobot.theta<1.4*Pi||charRobot.theta>1.6*Pi&&charRobot.theta<2*Pi))
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				dbPOINT rbPt;
				rbPt.x = charRobot.x;
				rbPt.y = charRobot.y;
				double Error_theta = Getpt2ptAngle(rbPt,ballPt) - charRobot.theta;
				if(Error_theta<0)
					Error_theta = -Error_theta;
				if(Error_theta>Pi)
					Error_theta -= Pi;
				if(Error_theta>Pi/2)
					Error_theta = Pi - Error_theta;
				if(dist>distT)
				{
					if(Error_theta<0.1*Pi)
						ToPositionN(&charRobot,ballPt,50,&rbV);
					else
					{
						static int IsBoundFlag = 0;
						if(charRobot.x < 4) 
							IsBoundFlag++;	
						else 
							IsBoundFlag = 0;
						if(IsBoundFlag > 20)
						{
							dbPOINT pt;
							pt.y = charRobot.y;
							pt.x = 7;
							ToPositionN(&charRobot,pt,60,&rbV);
						}
						else
							TurnToPointPD(&charRobot,ballPt,0,&rbV);
					}
				}
				else
				{
					rbV.LeftValue = -TurnV;
					rbV.RightValue = TurnV;
				}
				return	1;
			}
			
			//球在角落时的处理
			if(ballPt.x<8&&ballPt.y<8)
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>6)
				{
					ToPositionN(&charRobot,ballPt,70,&rbV);
				}
				else
				{
					rbV.LeftValue = -TurnV;
					rbV.RightValue = TurnV;
				}
				return	1;
			}
		}
		break;
	case	5:
		{
            tempPt.x = wallright;
			tempPt.y = NUMBER2+3.0;
			dx = charRobot.x - ballPt.x;
			dy = charRobot.y - ballPt.y;
			dist = sqrt(dx*dx + dy*dy);
			if(ball.x>=CENTER_X && dx<0 && dist<=10 && ((charRobot.theta>Pi*5/6&&charRobot.theta<=Pi)||(charRobot.theta>Pi*11/6&&charRobot.theta<=2*Pi)))
			{
				tempPt.x = wallright + 5;
				tempPt.y = walltop/2;
			}
			
			dbPOINT mycar[12];
			int carnum;
			CRect rect((int)ball.x,(int)ball.y+7,(int)ball.x+20,(int)ball.y-7);
			GetWarInformation(rect,mycar,carnum,true);
			
			if((ball.x>=160||carnum!=0) && dx<0 && dist<7.5)
			{
				rbV.LeftValue = -TurnV;
				rbV.RightValue = TurnV;
				return 1;
			}
			
			//车在球前的处理
			if(charRobot.y<errord&&charRobot.x>=ballPt.x)
			{
				target.x = ballPt.x - d2;
				target.y = ballPt.y + d1;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>2)
				{
					ToPositionN(&charRobot,target,70,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}

				if (distRobot2Pt(charRobot,ball)<7 && charRobot.y>ball.y&&charRobot.x-3.5>ball.x)
				{
					rbV.LeftValue=-TurnV;
					rbV.RightValue=TurnV;
				}
				else if (distRobot2Pt(charRobot,ball)<7 && charRobot.y<ball.y&&charRobot.x-3.5>ball.x)
				{
					rbV.LeftValue=TurnV;
					rbV.RightValue=-TurnV;
				}

				return 1;
			}
			
			//角度不好时的处理
			if(charRobot.y<errord&&(charRobot.theta>.1*Pi&&charRobot.theta<.9*Pi||charRobot.theta>1.1*Pi&&charRobot.theta<1.9*Pi))
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				dbPOINT rbPt;
				rbPt.x = charRobot.x;
				rbPt.y = charRobot.y;
				double Error_theta = Getpt2ptAngle(rbPt,ballPt) - charRobot.theta;
				if(Error_theta<0)
					Error_theta = -Error_theta;
				if(Error_theta>Pi)
					Error_theta -= Pi;
				if(Error_theta>Pi/2)
					Error_theta = Pi - Error_theta;
				if(dist>distT)
				{
					if(Error_theta<0.15*Pi)
						ToPositionN(&charRobot,ballPt,50,&rbV);
					else
					{
						static int IsBoundFlag = 0;
						if(charRobot.y < 4) 
							IsBoundFlag++;	
						else 
							IsBoundFlag = 0;
						if(IsBoundFlag > 20)
						{
							dbPOINT pt;
							pt.x = charRobot.x;
							pt.y = 7;
							ToPositionN(&charRobot,pt,60,&rbV);
						}
						else
							TurnToPointPD(&charRobot,ballPt,0,&rbV);
					}
				}
				else
				{
					rbV.LeftValue = -TurnV;
					rbV.RightValue = TurnV;
				}
				return	1;
			}
			
			//球在角落时的处理
			if(ballPt.x>wallright-8&&ballPt.y<8)
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>6)
				{
					ToPositionN(&charRobot,ballPt,70,&rbV);
				}
				else
				{
					rbV.LeftValue = -TurnV;
					rbV.RightValue = TurnV;
				}
				return	1;
			}
			if(EndProcessFlag == 1)
			{
                New_EndProcess(1,&charRobot,goal,ball,&rbV);	
				return 1;
			}
            else if(dist<7.0&&cs_robot.y<10&&cs_robot.x<ball.x&&ball.y<10)
			{
                rbV.LeftValue =-TurnV ;//
				rbV.RightValue =+TurnV;//
				return 1;
			}
			else
			{
				CS_ToPositionNew(&charRobot,ballPt,tempPt,1,&rbV);
			}
			
			return 1;
		}
		break;
	case 6:
		{
			tempPt.x = wallright;
			tempPt.y = walltop/2 + 5;
			//crossing near the bottom line
			dx = charRobot.x - ballPt.x;
			dy = charRobot.y - ballPt.y;
			dist = sqrt(dx*dx + dy*dy);
			
			CRect rect((int)ball.x-6,(int)ball.y+10,(int)ball.x+6,(int)ball.y);
			int num;
			GetWarInformation(rect,NULL,num,false);
			if(EndProcessFlag==0&&num==0 && dy<0 && dist<8)
			{
				rbV.LeftValue = -TurnV;
				rbV.RightValue = TurnV;
				return 1;
			}
			
			//车在球前的处理
			if(charRobot.x>wallright-errord&&charRobot.y>=ballPt.y)
			{
				target.x = ballPt.x - d1;
				target.y = ballPt.y - d2;
				
				dx = charRobot.x - target.x;
				dy = charRobot.y - target.y;
				dist = sqrt(dx*dx + dy*dy);
				
				if(dist>2)
				{
					ToPositionN(&charRobot,target,70,&rbV);
				}
				else
				{
					TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				return 1;
			}
			
			//角度不好时的处理
			//if(charRobot.x>wallright - errord&&(charRobot.theta>=0&&charRobot.theta<Pi/3||charRobot.theta>Pi*2/3&&charRobot.theta<Pi*4/3||charRobot.theta>Pi*5/3&&charRobot.theta<2*Pi))
			if(charRobot.x>wallright - errord&&(charRobot.theta>=0&&charRobot.theta<.4*Pi||charRobot.theta>.6*Pi&&charRobot.theta<1.4*Pi||charRobot.theta>1.6*Pi&&charRobot.theta<2*Pi))
			{
				dx = charRobot.x - ballPt.x;
				dy = charRobot.y - ballPt.y;
				dist = sqrt(dx*dx + dy*dy);
				dbPOINT rbPt;
				rbPt.x = charRobot.x;
				rbPt.y = charRobot.y;
				double Error_theta = Getpt2ptAngle(rbPt,ballPt) - charRobot.theta;
				if(Error_theta<0)
					Error_theta = -Error_theta;
				if(Error_theta>Pi)
					Error_theta -= Pi;
				if(Error_theta>Pi/2)
					Error_theta = Pi - Error_theta;
				if(dist>distT)
				{
					if(Error_theta<0.1*Pi)
						ToPositionN(&charRobot,ballPt,50,&rbV);
					else
						TurnToPointPD(&charRobot,ballPt,0,&rbV);
				}
				else
				{
					rbV.LeftValue = -TurnV;
					rbV.RightValue = TurnV;
				}
				return	1;
			}
			
			static int count=0;
			if(num!=0 && charRobot.y>ball.y-10 && charRobot.y<ball.y && 
				distRobot2Pt(charRobot,ballPt)<10)
				count++;
			else
				count = 0;
			if(count>20)
			{
				if(charRobot.x<=wallright-5)
				{
					rbV.LeftValue = -TurnV;
					rbV.RightValue = TurnV;
				}
				else
				{
					dbPOINT tempPt;
					tempPt.x = charRobot.x - 5;
					tempPt.y = charRobot.y - 10;
					ToPositionN(&charRobot,tempPt,60,&rbV);
				}
				
				return 1;
			}
		}
		break;
	case 7:
	case 8:
		{
			CS_ToPositionNew(&charRobot,ballPt,goal,1,&rbV);
		}
	default:
		break;
	}
	
	CS_ToPositionNew(&charRobot,ballPt,goal,1,&rbV);
	
	////////////////////////////////////////////////////////////////////
	if(EndProcessFlag==0 && charRobot.x>205 && distRobot2Pt(charRobot,ballPt)<7.5 && charRobot.x<ball.x)
	{
		if(ball.y<90 && ball.y>70)
		{
			if(ball.y>charRobot.y)
			{
				rbV.LeftValue = 60;
				rbV.RightValue = -60;
			}
			else
			{
				rbV.LeftValue = -60;
				rbV.RightValue = 60;
			}
		}
		else if(ball.y>90 && ball.y<115)
		{
			if(ball.y<charRobot.y)
			{
				rbV.LeftValue = -60;
				rbV.RightValue = 60;
			}
			else
			{
				rbV.LeftValue = 60;
				rbV.RightValue = -60;
			}
		}
		else
		{
			if(ball.y<90)
			{
				rbV.LeftValue = -60;
				rbV.RightValue = 60;
			}
			else if(ball.y>90)
			{
				rbV.LeftValue = 60;
				rbV.RightValue = -60;
			}
		}
	}
	
	///////////////////////////////////////////////////////////////////
	
	return	1;
	
	
}
int CDecisionMakingx::GetBoundAreaNo(dbPOINT pt)
/*
	-------------------------------------------
	|   |                2                    |
	| 1 |--------------------------------------
	|   |               7                 | 3 |
	|   |                                 |   |
	-------------------------------------------
	|   |                                 |   |
	| 4 |               8                 | 6 |
	|   |--------------------------------------
	|   |                5                    |
	-------------------------------------------
*/
{
	int	boundAreaNO1;
	if(pt.y>walltop/2)
	{
		if(pt.x<15)//pt.y<walltop-7&&
			boundAreaNO1 = 1;
		else if(pt.y>walltop-15)
			boundAreaNO1 = 2;
		else if(pt.x>wallright-15)
			boundAreaNO1=3;
		else
            boundAreaNO1=7;
	}
	else
	{
		if(pt.x<15)//pt.y>7&&
			boundAreaNO1 = 4;
		else if(pt.y<15)//
			boundAreaNO1 = 5;
		else if(pt.x>wallright-15)
			boundAreaNO1=6;
		else
            boundAreaNO1=8;
	}
	return boundAreaNO1;
}
double CDecisionMakingx::Getpt2ptAngle(dbPOINT pt1, dbPOINT pt2)//两点所连直线与x轴正方向夹角，（以pt1为原点）
{
	double angle;
	double	dx,dy;
	dx = pt2.x - pt1.x;
	dy = pt2.y - pt1.y;
	angle = atan2(dy,dx);
	angle = cn_AngleTrim2PI(angle);
	return	angle;
}
/*********************************
注释目的：测试函数有无用到
注释时间：2021-8-7
BOOL CDecisionMakingx::IsAcute(RobotInford rb, dbPOINT ball, dbPOINT directPt)
{
	dbPOINT	rbPt;
	rbPt.x = rb.x;
	rbPt.y = rb.y;
	double	angleball2robot,angleball2directPt,angle;
	angleball2robot = Getpt2ptAngle(ball,rbPt);
	angleball2directPt = Getpt2ptAngle(ball,directPt);
	angle = fabs(angleball2robot - angleball2directPt);
	angle = cn_AngleTrim2PI(angle);
	if(angle>Pi)
		angle = 2*Pi - angle;
	if(angle<Pi/2)
		return	TRUE;
	else
		return	FALSE;
}
******************************/
/*****************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::PushBallofBound(RobotInford charRobot, dbPOINT ball, dbLRWheelVelocity &rbV)
{
	int boundAreaNo;
	boundAreaNo = GetBoundAreaNo(ball);
	dbPOINT	targetPt;
	switch(boundAreaNo)
	{
	case	1:
		{
			targetPt.x = wallright/4;
			targetPt.y = walltop*5/6;
		}
		break;
	case	2:
	case	5:
		{
			targetPt.x = wallright;
			targetPt.y = walltop/2;
		}
		break;
	case	3:
	case	6:
		{
			targetPt.x = wallright*5/6;
			targetPt.y = walltop/2;
		}
		break;
	case	4:
		{
			targetPt.x = wallright/4;
			targetPt.y = walltop/6;
		}
		break;
	default:
		break;	
	}
	//if(IsAcute(charRobot,ball,targetPt))
	//{
	//dbPOINT	tempPt;
	//tempPt.x = 2*ball.x - targetPt.x;
	//tempPt.y = 2*ball.y - targetPt.y;
	//AvoidPt2Pt(&charRobot,ball,tempPt,&rbV);
	//}
	//else
	ToPositionNew(&charRobot,ball,targetPt,70,2,&rbV);
	return 1;
}
***************************************/
/***************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::ParallelDefence(RobotInford charRobot, dbPOINT ball, double x, double y, dbLRWheelVelocity &rbV)
{
	dbPOINT targetPt;
	targetPt.x = x;
	targetPt.y = y;
	
	if(distRobot2Pt(charRobot,targetPt)>3)
		ToPositionPD(&charRobot,targetPt,70,0,&rbV);
	else
		TurnToAnglePD(&charRobot,Pi/2,0,&rbV);
	
	return 1;
}
int CDecisionMakingx::ptWait(RobotInford charRobot, dbPOINT pt, dbPOINT ball, dbLRWheelVelocity &rbV)
{
	if(distRobot2Pt(charRobot,pt)>5)
		ToPositionPD(&charRobot,pt,70,0,&rbV);
	else
		TurnToPointPD(&charRobot,ball,0,&rbV);
	return 1;
}

//注释目的：测试函数有无用到
//注释时间：2021-8-7
int CDecisionMakingx::GetBoundDefenceNo(dbPOINT ballPt)
{
	int boundNo;
	if(ball.x<NUMBER10)
		boundNo = 1;
	else if(ball.x>wallright - NUMBER10)
		boundNo = 3;
	else if(ball.y>CENTER_Y)
		boundNo = 2;
	else boundNo = 4;
	return	boundNo;
	
}
***************************************/

//ToPositionNew函数的目标角度参数函数
double CDecisionMakingx::TNpara(int i,RobotInford myrobot,dbPOINT ball,dbPOINT goal,double dist,double angle)
{
	double tempp;
	tempp = 0;
	/*if(dist>200)
	tempp = 0.0;
	else if(dist>100)
	tempp = 0.0;
	else if(dist>70)
	tempp = 0.0;
	else if(dist>50)
	tempp = 0.0;
	else if(dist > 40)
	tempp = 0.0;
	else if(dist >30)
	tempp = 0.0;
	else if(dist >20)
	tempp = 1;
	else if(dist >15)
	tempp = 1;
	else if(dist >10)
	tempp = 1;
	else
	tempp = 1;*/
	/////////////////////
	/*	double maxdist,mindist;
	maxdist = 50;
	mindist = 13;
	if(dist<=maxdist&&dist>=mindist)
	tempp = (maxdist - dist)/(maxdist-mindist);
	else if(dist>maxdist)
	tempp = 0;*/
	double distlimit1,distlimit2,ktheta,thetat2b,thetab2r,deltheta,anglelimit1,anglelimit2;
	dbPOINT rpt;
	rpt.x = myrobot.x;
	rpt.y = myrobot.y;
	anglelimit1 = Pi*0.6;
	//if(i<2)
	//	anglelimit2 = Pi*.15;
	//else 
	anglelimit2 = Pi*0.06;
	//if(i==1)
	//	anglelimit2 = Pi*.15;
	distlimit1 = 50;
	distlimit2 = 10;
	//	if(i==0)
	//		distlimit1 = 50;
	thetat2b = Getpt2ptAngle(goal,ball);
	thetab2r = Getpt2ptAngle(ball,rpt);
	deltheta = cn_AngleTrim2PI(thetat2b-thetab2r);
	if(deltheta>Pi)//(-Pi~Pi)
		deltheta -=2*Pi;
	ktheta =(distlimit1-distRobot2Pt(myrobot,ball))/(distlimit1-distlimit2);
	if(ktheta>1)
		ktheta = 1;
	if(ktheta<0)
		ktheta = 0;
	
	if(dist<=distlimit1)
	{
		tempp = (angle - anglelimit2)/(anglelimit1 - anglelimit2)*Pi/2;
		if(tempp>Pi/2)
			tempp = Pi/2;
		if(tempp <0)
			tempp = 0;
		tempp =ktheta*tempp;
	}
	return	tempp;
}
/***************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
//防止撞墙 wallNo=1 left;=2 top;=3 right;=4 bottom;
int CDecisionMakingx::AvoidHitWall(dbROBOTPOSTURE *pRobot, 
								   dbPOINT ball, 
								   int wallNo, 
								   dbLRWheelVelocity &pSpeed)
{
	double error,RError,radius,theta;
	LINEFORMULATION Line1,Line2;
	dbPOINT tempPt1,tempPt2,tempPt3;
	
	tempPt1.x = pRobot->x;
	tempPt1.y = pRobot->y;
	theta = cn_AngleTrimPI(pRobot->theta);
	
	cn_PointSlopeLine(tempPt1,theta,&Line1);
	
	cn_PointPerpendLine(tempPt1,&Line1,&Line2,&tempPt2);//过一点垂直于一条直线的方程和交点
	tempPt2.x = (pRobot->x + ball.x)/2;
	tempPt2.y = (pRobot->y + ball.y)/2;
	
	cn_PointPerpendLine(tempPt2,tempPt1,ball,&Line1,&tempPt3);//过一点垂直于一条直线的方程和交点
	cn_2LinesCrossPoint(&Line1, &Line2,&tempPt3);//两直线交点
	radius = sqrt((tempPt3.x - ball.x)*(tempPt3.x - ball.x) + (tempPt3.y - ball.y)*(tempPt3.y - ball.y));
	
	switch(wallNo)
	{
	case	1:
		RError = pRobot->x;
		
		if((tempPt3.y < pRobot->y && tempPt3.y > ball.y) ||(tempPt3.y > pRobot->y && tempPt3.y < ball.y))
			error = tempPt3.x - radius;
		else 
			error = tempPt3.x - ball.x;
		break;
	case	2:
		RError = walltop - pRobot->y;
		if((tempPt3.x < pRobot->x && tempPt3.x > ball.x) || 
			(tempPt3.x > pRobot->x && tempPt3.x < ball.x))
			error = walltop - (tempPt3.y + radius);
		else 
			error = walltop -  ball.y;
		break;
	case	3:
		RError = wallright - pRobot->x;
		if((tempPt3.y < pRobot->y && tempPt3.y > ball.y) || (tempPt3.y > pRobot->y && tempPt3.y < ball.y))
			error = wallright - (tempPt3.x + radius);
		else 
			error = wallright - ball.x;
		break;
	case	4:
		RError = pRobot->y;
		if((tempPt3.x < pRobot->x && tempPt3.x > ball.x) || (tempPt3.x > pRobot->x && tempPt3.x < ball.x))
			error = tempPt3.y - radius;
		else 
			error = tempPt3.y - ball.y;
		break;
	}
	
	if(RError < 15 &&error < 6)
		TurnToPointPD(pRobot,ball,0,&pSpeed);
	return 1;
}
**************************************/

//射门和类似角色判断函数，第一个参数无用
double CDecisionMakingx::GetCharPerformance(int no,
											RobotInford myRobot,
											dbPOINT ball,
											dbPOINT dpt)//输入：所控制小车的车号（no）、myRobot小车坐标位置信息、ball球位置坐标、dpt目标位置坐标
{
	double	k,angle1,angle,angle2,result,k1,ddist;
	dbPOINT rpt;
	int dist;
	int angleforpi,angle2forpi;

	//小车信息处理
	angle2 = cn_AngleTrim2PI(myRobot.theta);//（trim theta to between 0 and 2pi），当前小车朝向所对应的角度
	rpt.x = myRobot.x;//小车坐标位置信息
	rpt.y = myRobot.y;
	
	
	angle = Getpt2ptAngle(ball,dpt);//两点所连直线与x轴正方向夹角，（以ball为原点）球->目标点
	angle1 = Getpt2ptAngle(rpt,ball);//两点所连直线与x轴正方向夹角，（以rpt为原点）车->球
	angle = angle - angle1;//球点连线与车球连线之间的夹角
	angle2 = angle1 - angle2;//车转向球所需角度
	angle2 = cn_AngleTrim2PI(angle2);//trim theta to between 0 and 2pi
	
	if(angle2>Pi)//(0~Pi)
		angle2 = 2*Pi  -  angle2;
	if(angle2>Pi/2)//(0~Pi/2)
		angle2 = Pi - angle2;//车头方向角与车球连线之间的夹角
	
	angle = cn_AngleTrim2PI(angle);
	
	if(angle>Pi)//(0~Pi)
		angle = 2*Pi - angle;//车球连线与球点连线之间的夹角
	
	ddist = distRobot2Pt(myRobot,ball);//车到球的距离
	dist = ddist;//四舍五入到整型
	if(angle<(Pi/18))//10
	{
		angleforpi = 0;
	}
	else if(angle<(Pi/9))//20
	{
		angleforpi = 10;
	}
	else if(angle<(Pi/6))//30
	{
		angleforpi = 20;
	}
	else if(angle<(2*Pi/9))//40
	{
		angleforpi = 30;
	}
	else if(angle<(5*Pi/18))//50
	{
		angleforpi = 40;
	}
	else if(angle<(6*Pi/18))//60
	{
		angleforpi = 50;
	}
	else if(angle<(7*Pi/18))//70
	{
		angleforpi = 60;
	}
	else if(angle<(8*Pi/18))//80
	{
		angleforpi = 70;
	}
	else if(angle<(9*Pi/18))//90
	{
		angleforpi = 80;
	}
	else if(angle<(10*Pi/18))//100
	{
		angleforpi = 90;
	}
	else if(angle<(11*Pi/18))//110
	{
		angleforpi = 100;
	}
	else if(angle<(12*Pi/18))//120
	{
		angleforpi = 110;
	}
	else if(angle<(13*Pi/18))//130
	{
		angleforpi = 120;
	}
	else if(angle<(14*Pi/18))//140
	{
		angleforpi = 130;
	}
	else if(angle<(15*Pi/18))//150
	{
		angleforpi = 140;
	}
	else if(angle<(16*Pi/18))//160
	{
		angleforpi = 150;
	}
	else if(angle<(17*Pi/18))//170
	{
		angleforpi = 160;
	}
	else
	{
		angleforpi = 170;
	}
	
	
	
	if(angle2<(Pi/18))//10
	{
		angle2forpi = 0;
	}
	else if(angle2<(Pi/9))//20
	{
		angle2forpi = 10;
	}
	else if(angle2<(Pi/6))//30
	{
		angle2forpi = 20;
	}
	else if(angle2<(2*Pi/9))//40
	{
		angle2forpi = 30;
	}
	else if(angle2<(5*Pi/18))//50
	{
		angle2forpi = 40;
	}
	else if(angle2<(6*Pi/18))//60
	{
		angle2forpi = 50;
	}
	else if(angle2<(7*Pi/18))//70
	{
		angle2forpi = 60;
	}
	else if(angle2<(8*Pi/18))//80
	{
		angle2forpi = 70;
	}
	else if(angle2<(9*Pi/18))//90
	{
		angle2forpi = 80;
	}
	else
	{
		angle2forpi = 90;
	}
	
	
	if(angleforpi==0&&angle2forpi==0)
	{
		result = charPerformancescore00[dist];
	}
	if(angleforpi==0&&angle2forpi==10)
	{
		result = charPerformancescore010[dist];
	}
	if(angleforpi==0&&angle2forpi==20)
	{
		result = charPerformancescore020[dist];
	}
	if(angleforpi==0&&angle2forpi==30)
	{
		result = charPerformancescore030[dist];
	}
	if(angleforpi==0&&angle2forpi==40)
	{
		result = charPerformancescore040[dist];
	}
	if(angleforpi==0&&angle2forpi==50)
	{
		result = charPerformancescore050[dist];
	}
	if(angleforpi==0&&angle2forpi==60)
	{
		result = charPerformancescore060[dist];
	}
	if(angleforpi==0&&angle2forpi==70)
	{
		result = charPerformancescore070[dist];
	}
	if(angleforpi==0&&angle2forpi==80)
	{
		result = charPerformancescore080[dist];
	}
	if(angleforpi==0&&angle2forpi==90)
	{
		result = charPerformancescore090[dist];
	}
	if(angleforpi==10&&angle2forpi==0)
	{
		result = charPerformancescore100[dist];
	}
	if(angleforpi==10&&angle2forpi==10)
	{
		result = charPerformancescore1010[dist];
	}
	if(angleforpi==10&&angle2forpi==20)
	{
		result = charPerformancescore1020[dist];
	}
	if(angleforpi==10&&angle2forpi==30)
	{
		result = charPerformancescore1030[dist];
	}
	if(angleforpi==10&&angle2forpi==40)
	{
		result = charPerformancescore1040[dist];
	}
	if(angleforpi==10&&angle2forpi==50)
	{
		result = charPerformancescore1050[dist];
	}
	if(angleforpi==10&&angle2forpi==60)
	{
		result = charPerformancescore1060[dist];
	}
	if(angleforpi==10&&angle2forpi==70)
	{
		result = charPerformancescore1070[dist];
	}
	if(angleforpi==10&&angle2forpi==80)
	{
		result = charPerformancescore1080[dist];
	}
	if(angleforpi==10&&angle2forpi==90)
	{
		result = charPerformancescore1090[dist];
	}
	if(angleforpi==20&&angle2forpi==0)
	{
		result = charPerformancescore200[dist];
	}
	if(angleforpi==20&&angle2forpi==10)
	{
		result = charPerformancescore2010[dist];
	}
	if(angleforpi==20&&angle2forpi==20)
	{
		result = charPerformancescore2020[dist];
	}
	if(angleforpi==20&&angle2forpi==30)
	{
		result = charPerformancescore2030[dist];
	}
	if(angleforpi==20&&angle2forpi==40)
	{
		result = charPerformancescore2040[dist];
	}
	if(angleforpi==20&&angle2forpi==50)
	{
		result = charPerformancescore2050[dist];
	}
	if(angleforpi==20&&angle2forpi==60)
	{
		result = charPerformancescore2060[dist];
	}
	if(angleforpi==20&&angle2forpi==70)
	{
		result = charPerformancescore2070[dist];
	}
	if(angleforpi==20&&angle2forpi==80)
	{
		result = charPerformancescore2080[dist];
	}
	if(angleforpi==20&&angle2forpi==90)
	{
		result = charPerformancescore2090[dist];
	}
	if(angleforpi==30&&angle2forpi==0)
	{
		result = charPerformancescore300[dist];
	}
	if(angleforpi==30&&angle2forpi==10)
	{
		result = charPerformancescore3010[dist];
	}
	if(angleforpi==30&&angle2forpi==20)
	{
		result = charPerformancescore3020[dist];
	}
	if(angleforpi==30&&angle2forpi==30)
	{
		result = charPerformancescore3030[dist];
	}
	if(angleforpi==30&&angle2forpi==40)
	{
		result = charPerformancescore3040[dist];
	}
	if(angleforpi==30&&angle2forpi==50)
	{
		result = charPerformancescore3050[dist];
	}
	if(angleforpi==30&&angle2forpi==60)
	{
		result = charPerformancescore3060[dist];
	}
	if(angleforpi==30&&angle2forpi==70)
	{
		result = charPerformancescore3070[dist];
	}
	if(angleforpi==30&&angle2forpi==80)
	{
		result = charPerformancescore3080[dist];
	}
	if(angleforpi==30&&angle2forpi==90)
	{
		result = charPerformancescore3090[dist];
	}
	if(angleforpi==40&&angle2forpi==0)
	{
		result = charPerformancescore400[dist];
	}
	if(angleforpi==40&&angle2forpi==10)
	{
		result = charPerformancescore4010[dist];
	}
	if(angleforpi==40&&angle2forpi==20)
	{
		result = charPerformancescore4020[dist];
	}
	if(angleforpi==40&&angle2forpi==30)
	{
		result = charPerformancescore4030[dist];
	}
	if(angleforpi==40&&angle2forpi==40)
	{
		result = charPerformancescore4040[dist];
	}
	if(angleforpi==40&&angle2forpi==50)
	{
		result = charPerformancescore4050[dist];
	}
	if(angleforpi==40&&angle2forpi==60)
	{
		result = charPerformancescore4060[dist];
	}
	if(angleforpi==40&&angle2forpi==70)
	{
		result = charPerformancescore4070[dist];
	}
	if(angleforpi==40&&angle2forpi==80)
	{
		result = charPerformancescore4080[dist];
	}
	if(angleforpi==40&&angle2forpi==90)
	{
		result = charPerformancescore4090[dist];
	}
	if(angleforpi==50&&angle2forpi==0)
	{
		result = charPerformancescore500[dist];
	}
	if(angleforpi==50&&angle2forpi==10)
	{
		result = charPerformancescore5010[dist];
	}
	if(angleforpi==50&&angle2forpi==20)
	{
		result = charPerformancescore5020[dist];
	}
	if(angleforpi==50&&angle2forpi==30)
	{
		result = charPerformancescore5030[dist];
	}
	if(angleforpi==50&&angle2forpi==40)
	{
		result = charPerformancescore5040[dist];
	}
	if(angleforpi==50&&angle2forpi==50)
	{
		result = charPerformancescore5050[dist];
	}
	if(angleforpi==50&&angle2forpi==60)
	{
		result = charPerformancescore5060[dist];
	}
	if(angleforpi==50&&angle2forpi==70)
	{
		result = charPerformancescore5070[dist];
	}
	if(angleforpi==50&&angle2forpi==80)
	{
		result = charPerformancescore5080[dist];
	}
	if(angleforpi==50&&angle2forpi==90)
	{
		result = charPerformancescore5090[dist];
	}
	if(angleforpi==60&&angle2forpi==0)
	{
		result = charPerformancescore600[dist];
	}
	if(angleforpi==60&&angle2forpi==10)
	{
		result = charPerformancescore6010[dist];
	}
	if(angleforpi==60&&angle2forpi==20)
	{
		result = charPerformancescore6020[dist];
	}
	if(angleforpi==60&&angle2forpi==30)
	{
		result = charPerformancescore6030[dist];
	}
	if(angleforpi==60&&angle2forpi==40)
	{
		result = charPerformancescore6040[dist];
	}
	if(angleforpi==60&&angle2forpi==50)
	{
		result = charPerformancescore6050[dist];
	}
	if(angleforpi==60&&angle2forpi==60)
	{
		result = charPerformancescore6060[dist];
	}
	if(angleforpi==60&&angle2forpi==70)
	{
		result = charPerformancescore6070[dist];
	}
	if(angleforpi==60&&angle2forpi==80)
	{
		result = charPerformancescore6080[dist];
	}
	if(angleforpi==60&&angle2forpi==90)
	{
		result = charPerformancescore6090[dist];
	}
	if(angleforpi==70&&angle2forpi==0)
	{
		result = charPerformancescore700[dist];
	}
	if(angleforpi==70&&angle2forpi==10)
	{
		result = charPerformancescore7010[dist];
	}
	if(angleforpi==70&&angle2forpi==20)
	{
		result = charPerformancescore7020[dist];
	}
	if(angleforpi==70&&angle2forpi==30)
	{
		result = charPerformancescore7030[dist];
	}
	if(angleforpi==70&&angle2forpi==40)
	{
		result = charPerformancescore7040[dist];
	}
	if(angleforpi==70&&angle2forpi==50)
	{
		result = charPerformancescore7050[dist];
	}
	if(angleforpi==70&&angle2forpi==60)
	{
		result = charPerformancescore7060[dist];
	}
	if(angleforpi==70&&angle2forpi==70)
	{
		result = charPerformancescore7070[dist];
	}
	if(angleforpi==70&&angle2forpi==80)
	{
		result = charPerformancescore7080[dist];
	}
	if(angleforpi==70&&angle2forpi==90)
	{
		result = charPerformancescore7090[dist];
	}
	if(angleforpi==80&&angle2forpi==0)
	{
		result = charPerformancescore800[dist];
	}
	if(angleforpi==80&&angle2forpi==10)
	{
		result = charPerformancescore8010[dist];
	}
	if(angleforpi==80&&angle2forpi==20)
	{
		result = charPerformancescore8020[dist];
	}
	if(angleforpi==80&&angle2forpi==30)
	{
		result = charPerformancescore8030[dist];
	}
	if(angleforpi==80&&angle2forpi==40)
	{
		result = charPerformancescore8040[dist];
	}
	if(angleforpi==80&&angle2forpi==50)
	{
		result = charPerformancescore8050[dist];
	}
	if(angleforpi==80&&angle2forpi==60)
	{
		result = charPerformancescore8060[dist];
	}
	if(angleforpi==80&&angle2forpi==70)
	{
		result = charPerformancescore8070[dist];
	}
	if(angleforpi==80&&angle2forpi==80)
	{
		result = charPerformancescore8080[dist];
	}
	if(angleforpi==80&&angle2forpi==90)
	{
		result = charPerformancescore8090[dist];
	}
	if(angleforpi==90&&angle2forpi==0)
	{
		result = charPerformancescore900[dist];
	}
	if(angleforpi==90&&angle2forpi==10)
	{
		result = charPerformancescore9010[dist];
	}
	if(angleforpi==90&&angle2forpi==20)
	{
		result = charPerformancescore9020[dist];
	}
	if(angleforpi==90&&angle2forpi==30)
	{
		result = charPerformancescore9030[dist];
	}
	if(angleforpi==90&&angle2forpi==40)
	{
		result = charPerformancescore9040[dist];
	}
	if(angleforpi==90&&angle2forpi==50)
	{
		result = charPerformancescore9050[dist];
	}
	if(angleforpi==90&&angle2forpi==60)
	{
		result = charPerformancescore9060[dist];
	}
	if(angleforpi==90&&angle2forpi==70)
	{
		result = charPerformancescore9070[dist];
	}
	if(angleforpi==90&&angle2forpi==80)
	{
		result = charPerformancescore9080[dist];
	}
	if(angleforpi==90&&angle2forpi==90)
	{
		result = charPerformancescore9090[dist];
	}
	if(angleforpi==100&&angle2forpi==0)
	{
		result = charPerformancescore1000[dist];
	}
	if(angleforpi==100&&angle2forpi==10)
	{
		result = charPerformancescore10010[dist];
	}
	if(angleforpi==100&&angle2forpi==20)
	{
		result = charPerformancescore10020[dist];
	}
	if(angleforpi==100&&angle2forpi==30)
	{
		result = charPerformancescore10030[dist];
	}
	if(angleforpi==100&&angle2forpi==40)
	{
		result = charPerformancescore10040[dist];
	}
	if(angleforpi==100&&angle2forpi==50)
	{
		result = charPerformancescore10050[dist];
	}
	if(angleforpi==100&&angle2forpi==60)
	{
		result = charPerformancescore10060[dist];
	}
	if(angleforpi==100&&angle2forpi==70)
	{
		result = charPerformancescore10070[dist];
	}
	if(angleforpi==100&&angle2forpi==80)
	{
		result = charPerformancescore10080[dist];
	}
	if(angleforpi==100&&angle2forpi==90)
	{
		result = charPerformancescore10090[dist];
	}
	if(angleforpi==110&&angle2forpi==0)
	{
		result = charPerformancescore1100[dist];
	}
	if(angleforpi==110&&angle2forpi==10)
	{
		result = charPerformancescore11010[dist];
	}
	if(angleforpi==110&&angle2forpi==20)
	{
		result = charPerformancescore11020[dist];
	}
	if(angleforpi==110&&angle2forpi==30)
	{
		result = charPerformancescore11030[dist];
	}
	if(angleforpi==110&&angle2forpi==40)
	{
		result = charPerformancescore11040[dist];
	}
	if(angleforpi==110&&angle2forpi==50)
	{
		result = charPerformancescore11050[dist];
	}
	if(angleforpi==110&&angle2forpi==60)
	{
		result = charPerformancescore11060[dist];
	}
	if(angleforpi==110&&angle2forpi==70)
	{
		result = charPerformancescore11070[dist];
	}
	if(angleforpi==110&&angle2forpi==80)
	{
		result = charPerformancescore11080[dist];
	}
	if(angleforpi==110&&angle2forpi==90)
	{
		result = charPerformancescore11090[dist];
	}
	if(angleforpi==120&&angle2forpi==0)
	{
		result = charPerformancescore1200[dist];
	}
	if(angleforpi==120&&angle2forpi==10)
	{
		result = charPerformancescore12010[dist];
	}
	if(angleforpi==120&&angle2forpi==20)
	{
		result = charPerformancescore12020[dist];
	}
	if(angleforpi==120&&angle2forpi==30)
	{
		result = charPerformancescore12030[dist];
	}
	if(angleforpi==120&&angle2forpi==40)
	{
		result = charPerformancescore12040[dist];
	}
	if(angleforpi==120&&angle2forpi==50)
	{
		result = charPerformancescore12050[dist];
	}
	if(angleforpi==120&&angle2forpi==60)
	{
		result = charPerformancescore12060[dist];
	}
	if(angleforpi==120&&angle2forpi==70)
	{
		result = charPerformancescore12070[dist];
	}
	if(angleforpi==120&&angle2forpi==80)
	{
		result = charPerformancescore12080[dist];
	}
	if(angleforpi==120&&angle2forpi==90)
	{
		result = charPerformancescore12090[dist];
	}
	if(angleforpi==130&&angle2forpi==0)
	{
		result = charPerformancescore1300[dist];
	}
	if(angleforpi==130&&angle2forpi==10)
	{
		result = charPerformancescore13010[dist];
	}
	if(angleforpi==130&&angle2forpi==20)
	{
		result = charPerformancescore13020[dist];
	}
	if(angleforpi==130&&angle2forpi==30)
	{
		result = charPerformancescore13030[dist];
	}
	if(angleforpi==130&&angle2forpi==40)
	{
		result = charPerformancescore13040[dist];
	}
	if(angleforpi==130&&angle2forpi==50)
	{
		result = charPerformancescore13050[dist];
	}
	if(angleforpi==130&&angle2forpi==60)
	{
		result = charPerformancescore13060[dist];
	}
	if(angleforpi==130&&angle2forpi==70)
	{
		result = charPerformancescore13070[dist];
	}
	if(angleforpi==130&&angle2forpi==80)
	{
		result = charPerformancescore13080[dist];
	}
	if(angleforpi==130&&angle2forpi==90)
	{
		result = charPerformancescore13090[dist];
	}
	if(angleforpi==140&&angle2forpi==0)
	{
		result = charPerformancescore1400[dist];
	}
	if(angleforpi==140&&angle2forpi==10)
	{
		result = charPerformancescore14010[dist];
	}
	if(angleforpi==140&&angle2forpi==20)
	{
		result = charPerformancescore14020[dist];
	}
	if(angleforpi==140&&angle2forpi==30)
	{
		result = charPerformancescore14030[dist];
	}
	if(angleforpi==140&&angle2forpi==40)
	{
		result = charPerformancescore14040[dist];
	}
	if(angleforpi==140&&angle2forpi==50)
	{
		result = charPerformancescore14050[dist];
	}
	if(angleforpi==140&&angle2forpi==60)
	{
		result = charPerformancescore14060[dist];
	}
	if(angleforpi==140&&angle2forpi==70)
	{
		result = charPerformancescore14070[dist];
	}
	if(angleforpi==140&&angle2forpi==80)
	{
		result = charPerformancescore14080[dist];
	}
	if(angleforpi==140&&angle2forpi==90)
	{
		result = charPerformancescore14090[dist];
	}
	if(angleforpi==150&&angle2forpi==0)
	{
		result = charPerformancescore1500[dist];
	}
	if(angleforpi==150&&angle2forpi==10)
	{
		result = charPerformancescore15010[dist];
	}
	if(angleforpi==150&&angle2forpi==20)
	{
		result = charPerformancescore15020[dist];
	}
	if(angleforpi==150&&angle2forpi==30)
	{
		result = charPerformancescore15030[dist];
	}
	if(angleforpi==150&&angle2forpi==40)
	{
		result = charPerformancescore15040[dist];
	}
	if(angleforpi==150&&angle2forpi==50)
	{
		result = charPerformancescore15050[dist];
	}
	if(angleforpi==150&&angle2forpi==60)
	{
		result = charPerformancescore15060[dist];
	}
	if(angleforpi==150&&angle2forpi==70)
	{
		result = charPerformancescore15070[dist];
	}
	if(angleforpi==150&&angle2forpi==80)
	{
		result = charPerformancescore15080[dist];
	}
	if(angleforpi==150&&angle2forpi==90)
	{
		result = charPerformancescore15090[dist];
	}
	if(angleforpi==160&&angle2forpi==0)
	{
		result = charPerformancescore1600[dist];
	}
	if(angleforpi==160&&angle2forpi==10)
	{
		result = charPerformancescore16010[dist];
	}
	if(angleforpi==160&&angle2forpi==20)
	{
		result = charPerformancescore16020[dist];
	}
	if(angleforpi==160&&angle2forpi==30)
	{
		result = charPerformancescore16030[dist];
	}
	if(angleforpi==160&&angle2forpi==40)
	{
		result = charPerformancescore16040[dist];
	}
	if(angleforpi==160&&angle2forpi==50)
	{
		result = charPerformancescore16050[dist];
	}
	if(angleforpi==160&&angle2forpi==60)
	{
		result = charPerformancescore16060[dist];
	}
	if(angleforpi==160&&angle2forpi==70)
	{
		result = charPerformancescore16070[dist];
	}
	if(angleforpi==160&&angle2forpi==80)
	{
		result = charPerformancescore16080[dist];
	}
	if(angleforpi==160&&angle2forpi==90)
	{
		result = charPerformancescore16090[dist];
	}
	if(angleforpi==170&&angle2forpi==0)
	{
		result = charPerformancescore1700[dist];
	}
	if(angleforpi==170&&angle2forpi==10)
	{
		result = charPerformancescore17010[dist];
	}
	if(angleforpi==170&&angle2forpi==20)
	{
		result = charPerformancescore17020[dist];
	}
	if(angleforpi==170&&angle2forpi==30)
	{
		result = charPerformancescore17030[dist];
	}
	if(angleforpi==170&&angle2forpi==40)
	{
		result = charPerformancescore17040[dist];
	}
	if(angleforpi==170&&angle2forpi==50)
	{
		result = charPerformancescore17050[dist];
	}
	if(angleforpi==170&&angle2forpi==60)
	{
		result = charPerformancescore17060[dist];
	}
	if(angleforpi==170&&angle2forpi==70)
	{
		result = charPerformancescore17070[dist];
	}
	if(angleforpi==170&&angle2forpi==80)
	{
		result = charPerformancescore17080[dist];
	}
	if(angleforpi==170&&angle2forpi==90)
	{
		result = charPerformancescore17090[dist];
	}
	return result;
}
/****************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::GoalKeeperx(RobotInford myRobot, dbPOINT ballPt, dbLRWheelVelocity *pSpeed)
{
	double dist,sspeed;
	if(ballPt.y >CENTER_Y+goal_y_widthM/2+20)
		ballPt.y = CENTER_Y+goal_y_widthM/2+20;
	if(ballPt.y <CENTER_Y-goal_y_widthM/2-20)
		ballPt.y = CENTER_Y-goal_y_widthM/2-20;
	dist = fabs(myRobot.y - ballPt.y);
	if(dist>6)
		sspeed = 120;
	else 
		sspeed = 20*dist;
	dbPOINT dpt;
	dpt.x = ballPt.x = -1.5;
	dpt.y = 2*ballPt.y - myRobot.y;
	ToPositionNew(&myRobot,ballPt,dpt,sspeed,0,pSpeed);
	
	return 1;
}
*************************************/
int CDecisionMakingx::GoalieAction(dbROBOTPOSTURE* pRobotInford, 
								   BallInformation ball,
								   dbLRWheelVelocity *pSpeed)
{
	int		gtError = 4;	
	dbPOINT	target,joinPt;
	dbPOINT	homePt;
	double	dx,dy,k_ball,SM_offset;
	int		goToken=0;	
	BOOL    IsGate = 0;//球是否在门区
	BOOL    IsFore = 0;//球是否在向球门运动
	BOOL    BallStop = 0;
	double speed =  decisiondata[12][2];//60.0;//最大速度
	SM_offset = 3.0;	
    homePt.x =  decisiondata[12][0];//3.5;		//6.5;
	homePt.y = CENTER_Y;//90
	
	target = homePt;
	pRobotInford->theta = cn_AngleTrim2PI(pRobotInford->theta);

	//球在前场时，跑球与点（0,90）连线与直线x=target.x的交点
	if(ball.x > CENTER_X)//110
	{
		target.y = (ball.y-90)*target.x/ball.x+90;	
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		
		if(dx*dx + dy*dy >4)
		{
			ToPositionPDGoal(pRobotInford,target,speed,0.0,pSpeed);	
		}
		else
		{
			if(pRobotInford->theta < Pi)
				TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
			else
				TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
		}
	}
	//当球在后场时，即ball.x<110时
	else
	{
		//确定目标点
		if((oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x) && ballCharacter.velocity > 0)				 // GG new add
		{																//可以不用考虑ballCharacter.velocity?
			IsFore = 1;//球往回运动
			target.y = GetCrossPtWithGLLine( decisiondata[12][1]);//-5//x = 0        与（G_OFFSET -5）即与X=0的交点
			joinPt.y = GetCrossPtWithGLLine(SM_offset);//X=8.0 与X=8的交点 
		}
		else
			target.y = ball.y;
		
		if(target.y <= GATE_UP_LINE+1 && target.y >= GATE_DN_LINE-1.0 ) 
			IsGate = 1;

		if (ballCharacter.Formu.b != 0.0)
		{
			k_ball = -ballCharacter.Formu.a/ballCharacter.Formu.b;
			BallStop = 0;
		}
		else
			BallStop = 1;

		if (ball.x < 15)
		{
			if(IsGate)//交点在门框内
			{
				goToken = 3;
				if (IsFore == 1)
					target.y = joinPt.y;
				else target.y = ball.y; 
				if(ball.x < pRobotInford->x+4)		
				{
					if (ball.y < 65 && pRobotInford->y > (ball.y+5))
					{
						goToken = 0;
					}
					else if (ball.y>115 && pRobotInford->y < (ball.y-5))
					{
						goToken = 0;
					}
					else
					{
						//??????
						if(pRobotInford->x>ball.x+2&&fabs(pRobotInford->y - ball.y)<7&&distRobot2Pt(*pRobotInford,ball) < 15)
						{
// 							if (pRobotInford->y>ball.y)
// 							{
// 								pSpeed->LeftValue=-30;
// 								pSpeed->RightValue=30;
// 							}
// 							else
// 							{
// 								pSpeed->LeftValue=30;
// 								pSpeed->RightValue=-30;
// 							}
							pSpeed->LeftValue = pSpeed->RightValue = 0;
// 							target.x=pRobotInford->x;
// 							target.y=ball.y;
// 							//AvoidBall(pRobotInford,ball,target,pSpeed);
// 							ToPositionPD(pRobotInford,target,50,0,pSpeed);
							return 1;
						}
						else
							//	goToken = 0;//ToPositionNew
							goToken = 5;
					}
				}
				else
				{
					goToken = 3;
					//speed = gVMAX;
					//speed =60;
				}
			}
			else
				goToken = 3;
			{
				if(ball.y < 55) 
				{
					target.y = 68;//GOALS_DN_LINE - glError 61
					goToken = 2;//goToken = 1; 
				}
				else if(ball.y > 125) 
				{
					target.y = 112;//GOALS_UP_LINE + glError 119
					goToken = 2;//goToken = 1;
				}
				else if(ball.y >=112)
				{
					target.y = ball.y;
					if (ball.x < pRobotInford->x+4)
					{
						if (BallStop == 1)
						{
							if (ball.y > pRobotInford->y+4)
								goToken = 4;//goToken = 4;//goToken = 0;
							else
							{
								goToken = 5;
							}
						}
						else if (k_ball>1)
						{
							if (ball.y > pRobotInford->y+4)
								goToken = 4;//goToken = 4;//goToken = 0;
							else
								goToken=5;////////////////////////////添加
						}
						else
						{
							target.y = 112;
							goToken = 2;//goToken = 1;
						}
					}
					else
					{
						target.y = 112;
						goToken = 1;
					}
				}
				else if(ball.y <=68)
				{
					target.y = ball.y;
					if(ball.x < pRobotInford->x+4)
					{
						if (BallStop == 1)
						{
							if (ball.y < pRobotInford->y-4)
								goToken = 4;//	goToken = 4;//goToken = 0;
							else
							{
								goToken = 5;
							}
						}
						else if (k_ball<-1)
						{
							if (ball.y < pRobotInford->y-4)
								goToken = 4;//	goToken = 4;//goToken = 0;
							else
								goToken = 5;
						}
						else
						{
							target.y = 68;
							goToken = 2;//goToken = 1;
						}
					}
					else
					{
						target.y = 68;
						goToken = 1;
					}
				}
				else
				{
					target.y = ball.y;
					if(ball.x < pRobotInford->x+4)
					{
						if (ball.y < 70 && ball.y < pRobotInford->y-4) 
							goToken = 4;//goToken = 0;
						else
							goToken = 5;
						if (ball.y > 110 && ball.y > pRobotInford->y+4)
							goToken = 4;//goToken = 0;
						else
							goToken = 5;
					}
					else
						goToken = 3;
				}
			}
		}
		else if(ball.x < 30)//离门<30厘米
		{
			if(IsGate)
			{
				goToken = 3;//move
				if (IsFore == 1)
					target.y = joinPt.y;
				else 
				{
					target.y = ball.y;
					if(target.y < double(GATE_DN_LINE) + gtError+3.0)
						target.y = double(GATE_DN_LINE) + gtError+0.0;//+3;
					
					if(target.y>GATE_UP_LINE - gtError-3.0)
						target.y=target.y = GATE_UP_LINE-gtError;//-3
				} 
			}
			else
			{
				goToken = 3;
				if(ball.y < 66)//GOALS_DN_LINE65
				{
					if(oldBallPt[3].x > oldBallPt[6].x && oldBallPt[3].y < oldBallPt[6].y)
						target.y = GATE_DN_LINE ;//- gtError;
					else
						target.y = GATE_DN_LINE ;//+ gtError+3;///////////
				}
				else if(ball.y > 114) //GOALS_UP_LINE115
				{
					if(oldBallPt[3].x > oldBallPt[6].x && oldBallPt[3].y > oldBallPt[6].y)
						target.y = GATE_UP_LINE ;//+ gtError;
					else
						target.y = GATE_UP_LINE ;//- gtError-3;
				}
				else
				{
					target.y = ball.y;
					if(target.y>GATE_UP_LINE- gtError-3)
						target.y =GATE_UP_LINE- gtError-3;
					if(target.y<GATE_DN_LINE + gtError+3.0)
						target.y=GATE_DN_LINE + gtError+3.0;
					
					goToken = 3;
				}
			}
		}
		else if(ball.x < homePt.x + 50)//离门<55厘米
		{
			if(IsGate)
			{
				goToken = 3;
				if (IsFore == 1)
					target.y = joinPt.y;
				else 
				{
					target.y=ball.y;
					
					if(target.y <= GATE_DN_LINE + 8.0)
						target.y = GATE_DN_LINE + 4.0;//8
					
					if(target.y >= GATE_UP_LINE - 8.0)
						target.y = GATE_UP_LINE - 4.0;//8
				}
			}
			else
			{
				if(ball.y < GATE_DN_LINE) 
					target.y = GATE_DN_LINE + 4.0;//8
				else if(ball.y > GATE_UP_LINE) 
					target.y = GATE_UP_LINE - 4.0;//8
				else target.y = ball.y;
				goToken = 2;
			}
		}
		else if(ball.x < homePt.x + 70.0)//离门<75厘米
		{				
			if(IsGate)
			{
				goToken = 2;
				if(target.y<GATE_DN_LINE + 12.0)
					target.y=GATE_DN_LINE + 6.0;//12
				if(target.y>GATE_UP_LINE - 12.0)
					target.y=GATE_UP_LINE - 6.0;//12
			}
			else
			{
				if(ball.y < GATE_DN_LINE) 
					target.y = GATE_DN_LINE + 6.0;//12	
				else if(ball.y > GATE_UP_LINE) 
					target.y = GATE_UP_LINE - 6.0;//12
				else target.y = ball.y;
				goToken = 2;
			}
		}
		else if(ball.x < homePt.x + 80)//离门<85厘米 
		{
			if(IsGate)
			{
				if(IsFore == 1)
				{
					if(target.y < CENTER_Y-10)
						target.y = GATE_DN_LINE + 10.0;//16
					else if(target.y > CENTER_Y+10.0)
						target.y = GATE_UP_LINE - 10.0;//16
					else target.y = ball.y;
				}
				else
				{
					target.y = CENTER_Y;
				}
			}
			else
			{
				target.y = ball.y;
				if(target.y < GATE_DN_LINE) 
					target.y = GATE_DN_LINE + 12.0;	
				if(target.y > GATE_UP_LINE) 
					target.y = GATE_UP_LINE - 12.0;
			}
			goToken = 2;
		}
		else //离门<110厘米
		{
			if(IsGate)
				target.y = CENTER_Y;//90
			else
				target.y = ball.y;
			if(target.y < GATE_DN_LINE) //70
				target.y = GATE_DN_LINE + 12.0;//15	
			if(target.y > GATE_UP_LINE) 
				target.y = GATE_UP_LINE - 12.0;//15
			goToken = 2;
		}

		//点球
		if ((dmDEG.DEStartMode == PenaltyKick) && (dmDEG.DEStartState != Attack) && (timer>0) && (timer<25))
		{          
			if (dmDEG.DEDQSMDirect == 0)
			{
				target.y = 74;
				goToken = 1;
			}
			else if (dmDEG.DEDQSMDirect == 2) 
			{
				target.y = 106;
				goToken = 1;
			}
		}
		
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		
		switch(goToken)
		{
		case 0:  // 推球
			dbPOINT tempPt;
			tempPt.x = homePt.x;
			//tempPt.x = G_OFFSET;//homePt.x + 5.0;
			if(ball.y < pRobotInford->y)
				tempPt.y = 60;//可放小
			else
				tempPt.y = 120;
			ToPositionNew(pRobotInford,target,tempPt, decisiondata[12][3],0,pSpeed);//60
			break;

		case 1: //跑目标点
			if(defendmount==0)
			{
				target.y = target.y-3;
			}
			if(dx*dx + dy*dy <2.0*2.0)
				ToPositionPDGoal(pRobotInford, target,speed,0.0,pSpeed);
			else
				ToPositionPDGoal(pRobotInford, target,speed,10.0,pSpeed);//20.0
			break;

		case 2: //跑目标点
			ToPositionPDGoal(pRobotInford, target,speed,0.0,pSpeed);
			break;

		case 3://球在车前（x < 30）   跑目标点
			if(dx*dx + dy*dy <2.0*2.0)//值可放小5×5
				ToPositionPDGoal(pRobotInford, target,speed,0.0,pSpeed);
			else
			{
				dx = pRobotInford->x - ball.x;
				dy = pRobotInford->y - ball.y;
				if(sqrt(dx*dx + dy*dy) > 60)
				{
					if(ballCharacter.velocity < 8) 
						speed = gVMAX - 10.0;
					else 
						speed = gVMAX - 15.0;
					
					dx = pRobotInford->x - target.x;
					dy = pRobotInford->y - target.y;
					if(sqrt(dx*dx + dy*dy) > 20)
						speed = gVMAX - 10.0;
					//else speed = gVMAX - 30;
				}
				else
				{	
					dx = pRobotInford->x - target.x;
					dy = pRobotInford->y - target.y;
					if(ballCharacter.velocity > 12.5 || sqrt(dx*dx + dy*dy) > 13) 
						speed = gVMAX;
					else speed = gVMAX - 10;
				}
				if(ballCharacter.velocity > 15 && IsGate == 1) 
					speed = gVMAX ;
				if(ball.x < 10 && IsGate == 1)
					speed = gVMAX ;
				ToPositionPDGoal(pRobotInford, target,speed,20,pSpeed);
			}
			break;

		case 4:
			dbPOINT tempBall;
			tempPt.x = homePt.x;
			tempBall.x = homePt.x;
			if(ball.y < pRobotInford->y)
				tempBall.y = pRobotInford->y-2;
			else
				tempBall.y = pRobotInford->y+2;
			//tempPt.x = G_OFFSET;//homePt.x + 5.0;
			if(ball.y < pRobotInford->y)
				tempPt.y = 60;//可放小//60
			else
				tempPt.y = 120;
			//ToPositionNew(pRobotInford,target,tempPt,55.0,0,pSpeed);
			if (tempBall.y<60)
			{
				target.y = 68;
				ToPositionPDGoal(pRobotInford, target,speed,0.0,pSpeed);
			}
			else if (tempBall.y>120)
			{
				target.y = 112;
				ToPositionPDGoal(pRobotInford, target,speed,0.0,pSpeed);
			}
			else
				ToPositionNew(pRobotInford,tempBall,tempPt, decisiondata[12][3],0,pSpeed);	//60
			break;

		case 5://向两边推球
			dbPOINT tempPt1;
			//tempPt1.x = 25;//homePt.x + 5.0;
			tempPt1.x = homePt.x;
			if(ball.y < pRobotInford->y)
				tempPt1.y = 60;//可放小
			else
				tempPt1.y = 120;
			ToPositionNew(pRobotInford,target,tempPt1, decisiondata[12][3],0,pSpeed);//60
			break;

		case   6://底线不出球
            dbPOINT tempPt2;
            tempPt2.x = homePt.x-1;
			double dx,dy;
			if(ball.y < pRobotInford->y)
			{
				tempPt2.y = 67;
			}
			else
			{
				tempPt2.y = 113;
			}
            dx = pRobotInford->x - tempPt2.x;
			dy = pRobotInford->y - tempPt2.y;
            if(fabs(dx*dx+dy*dy)<1*1)
			{
                ToPositionPDGoal(pRobotInford, tempPt2,speed,0.0,pSpeed);
			}
			else
			{
				TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
			}
			
			break;

        default:
			break;
		}
		
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		if(dx*dx + dy*dy < 2.0*2.0)
			if(pRobotInford->theta < Pi)
				TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
			else
				TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
			////////////////     撞墙处理     /////////////////////////////
			if(pRobotInford->y > GATE_UP_LINE || pRobotInford->y < GATE_DN_LINE)
			{
				double theta = cn_AngleTrim2PI(pRobotInford->theta);
				if(theta < Pi/4 || (theta > Pi && theta - Pi < Pi/4))
					TurnToAnglePD(pRobotInford,Pi/2,ANTICLOCK,pSpeed);
				else if((2*Pi - theta) < Pi/4 || (theta < Pi && Pi - theta < Pi/4))
					TurnToAnglePD(pRobotInford,Pi/2,CLOCKWISE,pSpeed);
			}
			///////////////////////////////////////////////////////////////////////////////////
			if(ballCharacter.velocity<0.3&&ball.x>10&&ball.x<15&&ball.y>65&&ball.y<115)
				g_GoalKeeper++;
			else
				g_GoalKeeper = 0;
			if(g_GoalKeeper>200)
				g_timeflag = 15;
			if(g_timeflag>0)
			{
				dbPOINT tempPt;
				tempPt.x = ball.x;
				if(ball.y>pRobotInford->y)
				{
					pSpeed->LeftValue = -30;
					pSpeed->RightValue = 30;
				}
				else
				{
					pSpeed->LeftValue = 30;
					pSpeed->RightValue = -30;
				}
				g_timeflag--;
			}
	}
	return 1;
}
/************************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
//特殊后位
//2005/7/13
//功能挡球
int CDecisionMakingx::GoaliePtc(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed)
{	
	int		gtError = 4, glError = 4;			// gate corner and goal corner +-
	dbPOINT	target,joinpt;
	dbPOINT	homePt,tempPt;
	double	dx,dy,pos_robx,k_ball,endv;	
	int		goToken=0;	// go first then turn;
	BOOL    Isdo = 0;
	BOOL    BallStop = 0;
	double speed = 50.0;//70.0
	homePt.x = 20;
	homePt.y = CENTER_Y;
	pos_robx = 40 + 3.5;
	target = homePt;
	pRobotInford->theta = cn_AngleTrim2PI(pRobotInford->theta);
	
	target.y = ball.y;
	if (target.y <55) 
		target.y = 55;
	else if (target.y > 125)
		target.y =125;
	tempPt.x = homePt.x;
	if (ballCharacter.Formu.b != 0.0)
	{
		k_ball = -ballCharacter.Formu.a/ballCharacter.Formu.b;
		BallStop = 0;
	}
	else
		BallStop = 1;
	if((oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x))
	{
		
		if(ball.x > 23)
		{
		//if (ball.y > pRobotInford->y) tempPt.y = ball.y + 2;	
		//else tempPt.y = ball.y - 2;
		//if  (tempPt.y > 177)  tempPt.y = 177;
		//	if  (tempPt.y < 3)  tempPt.y = 3;	
			//tempPt.y = ball.y;
			//ToPositionPDGoal(pRobotInford, target,speed,40.0,pSpeed);
			
			joinpt.y = GetCrossPtWithGLLine(23);//38
			if (joinpt.y <55) 
				joinpt.y = 55;
			else if (joinpt.y > 125)
				joinpt.y =125;
			
			if (ball.x < 70)
			{
				if (!BallStop) target.y = joinpt.y ;
				ToPositionPDGoal(pRobotInford, target,speed,ballCharacter.velocity,pSpeed);//ballCharacter.velocity -->0.0
			}
			else if(ball.x < 150)
			{	
				//if (k_ball) target.y = joinpt.y ;
				if (!BallStop) target.y = joinpt.y ;
				endv = ballCharacter.velocity + 30;
				ToPositionPDGoal(pRobotInford, target,speed,endv,pSpeed);
				//ToPositionNPTC(pRobotInford,target,40,pSpeed);
			}
			else //out of the scape between 40 and 150,then the defend robot go back to origional point;
			{
				target.y = 90;
				//if (k_ball) target.y = joinpt.y ;
				//if (!BallStop) target.y = joinpt.y ;
				// endv = ballCharacter.velocity + 30;
				ToPositionPDGoal(pRobotInford, target,speed,0,pSpeed);
				//ToPositionNPTC(pRobotInford,target,40,pSpeed);
			}
			
            dx = pRobotInford->x - target.x ;
			dy = pRobotInford->y - target.y ;
			if((dx*dx + dy*dy) < 3*3)
			{
				if(pRobotInford->theta < Pi)
					TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
				else
					TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
			}
		}
		else//<23
		{
			if(ball.x < pRobotInford->x+2 && ball.x > pRobotInford->x-2)
				tempPt.y = 50;//可放小
			else
				tempPt.y = 130;
			ToPositionNew(pRobotInford,target,tempPt,speed,0,pSpeed);
		}
	}
	
	else   //flag=0表示向前
	{
		if (ball.x >23)
		{ 
            ToPositionPDGoal(pRobotInford, target,speed,ballCharacter.velocity,pSpeed);//ballCharacter.velocity -->0.0
			
			if(ball.x>150)
			{
				target.y=90;
				ToPositionPDGoal(pRobotInford,target,speed,0,pSpeed);
			}   
			
			dx=pRobotInford->x -target.x;
			dy=pRobotInford->y -target.y;
			if((dx*dx+dy*dy)<=3*3)
			{
				if(pRobotInford->theta < Pi)
					TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
				else
					TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
				
			}
		}
		
		else
		{
			if(ball.x < pRobotInford->x+2 && ball.x > pRobotInford->x-2)
				tempPt.y = 50;//可放小
			else
				tempPt.y = 130;
			ToPositionNew(pRobotInford,target,tempPt,50.0,0,pSpeed);
		}
	}
	return 1;
}
*********************************************************/
void CDecisionMakingx::MidActAndDefend (dbROBOTPOSTURE *pRobotInford,BallInformation ball,dbLRWheelVelocity *pSpeed)
{
	dbPOINT  targetPt,crossPt;
	   dbPOINT  homePt;
	   double   speed=60;
	   double   detx=0,dety=0;
	   //  dbPOINT  ballPt;
	   BOOL     isUp=TRUE,isBack=TRUE,isStop=FALSE; //对球的运动的判断
	   homePt.x=125;
	   homePt.y=90;   //在中圈
	   
	   if(ball.y>90) 
		   isUp=TRUE;
	   else 
		   isUp=FALSE;
	   if(oldBallPt[0].x >oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x ) 
		   isBack=TRUE;
	   else   
		   isBack=FALSE;
	   if (ballCharacter.Formu.b==0.0) 
		   isStop=TRUE;
	   else
		   isStop=FALSE;
	   
	   pRobotInford->theta =cn_AngleTrim2PI(pRobotInford->theta );
	   targetPt=homePt;
	   crossPt=homePt;
	   if (ball.x >125)
	   {
		   
		   if(isBack) //run to the target pt;
		   { 
			   crossPt.y =GetCrossPtWithGLLine(127.0);
			   targetPt.y =ball.y ;
			   if(!isStop) 
				   targetPt.y =crossPt.y ;
			   if(isUp) //just defend the upside;
			   {
				   if(targetPt.y>175)
					   targetPt.y =175;
				   else if(targetPt.y<90) 
					   targetPt.y =90;
			   }
			   else //just defend  the downside;
			   {
				   if(targetPt.y>90)
					   targetPt.y =90;
				   else if(targetPt.y<5) 
					   targetPt.y =5;
			   }
			   
			   
		   }
		   else //following the ball.y
		   {
			   targetPt.y =ball.y;
		   }
		   
		   ToPositionPDGoal(pRobotInford,targetPt,speed,ballCharacter.velocity,pSpeed);
		   
		   detx=targetPt.x-pRobotInford->x;
		   dety=targetPt.y-pRobotInford->y;
		   if((detx*detx+dety*dety)<=3.0*3.0)
		   {
			   if(pRobotInford->theta <Pi)
				   TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
			   else
				   TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
		   }
	   }
}

void CDecisionMakingx::AdaptAngle (dbROBOTPOSTURE *pRobotInford,
								   dbLRWheelVelocity *pSpeed,
								   int angleFlag)
{
	
	pRobotInford->theta =cn_AngleTrim2PI(pRobotInford->theta );
	
	if(angleFlag==0)//转向垂直
	{
	       if(pRobotInford->theta <Pi)
			   TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
		   else
			   TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
	}
	else//转向水平
	{
		if(pRobotInford->theta <3*Pi/2 && pRobotInford->theta >Pi/2)
			TurnToAnglePD(pRobotInford,Pi,NOCLOCK,pSpeed);
		else 
			TurnToAnglePD(pRobotInford,0,NOCLOCK,pSpeed);
	}	
	return;
}

int  CDecisionMakingx::GetChgCharacter(BallInformation ball,int curCharacter)
{
	if(m_chgCharacter==0) 
		m_chgCharacter=curCharacter;
	   else
	   {
		   if(m_chgCharacter==30 )
		   {
			   if(ball.y > 125) 
				   m_chgCharacter=31;
			   
		   }
		   else  //==31
		   {
			   if(ball.y < 55) 
				   m_chgCharacter=30;
		   }
	   }      
	   return   m_chgCharacter;
}
/**************************************
注释目的：测试函数有无用到
注释时间：2021 - 8 - 7
int CDecisionMakingx::GoaliePtc1(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed)
{
	int		samepara = 9;
	int		gtError = 4, glError = 4;			// gate corner and goal corner +-
	dbPOINT	target,joinpt;
	dbPOINT	homePt,tempPt;
	double	dx,dy,pos_robx,k_ball,endv;	
	int		goToken=0;	// go first then turn;
	BOOL    Isdo = 0;
	BOOL    BallStop = 0;
	double speed = 50.0;//70.0
	homePt.x = 20;
	homePt.y = CENTER_Y;
	pos_robx = 40 + 3.5;
	target = homePt;
	pRobotInford->theta = cn_AngleTrim2PI(pRobotInford->theta);
	
	target.y = ball.y;
	if (target.y <55) 
		target.y = 55;
	else if (target.y > 125)
		target.y =125;
	tempPt.x = homePt.x;	
	if (ballCharacter.Formu.b != 0.0)
	{
		k_ball = -ballCharacter.Formu.a/ballCharacter.Formu.b;
		BallStop = 0;
	}
	else
		BallStop = 1;
	if((oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x))
	{
		
		if(ball.x > 23)
		{
		//if (ball.y > pRobotInford->y) tempPt.y = ball.y + 2;	
		//else tempPt.y = ball.y - 2;
		//if  (tempPt.y > 177)  tempPt.y = 177;
		//	if  (tempPt.y < 3)  tempPt.y = 3;		 
			//tempPt.y = ball.y;
			//ToPositionPDGoal(pRobotInford, target,speed,40.0,pSpeed);
			
			joinpt.y = GetCrossPtWithGLLine(23);//38
			if (joinpt.y <55) 
				joinpt.y = 55;
			else if (joinpt.y > 125)
				joinpt.y =125;
			if (ball.x < 70)
			{
				target.y = target.y+samepara;
				if (!BallStop) target.y = joinpt.y+samepara;
				ToPositionPDGoal(pRobotInford, target,speed,ballCharacter.velocity,pSpeed);//ballCharacter.velocity -->0.0
			}
			else if(ball.x < 150)
			{	
				target.y = target.y+samepara;
				//if (k_ball) target.y = joinpt.y ;
				if (!BallStop) target.y = joinpt.y+samepara;
				endv = ballCharacter.velocity + 30;
				ToPositionPDGoal(pRobotInford, target,speed,endv,pSpeed);
				//ToPositionNPTC(pRobotInford,target,40,pSpeed);
			}
			else //out of the scape between 40 and 150,then the defend robot go back to origional point;
			{
				target.y = 90+samepara;
				//if (k_ball) target.y = joinpt.y ;
				//if (!BallStop) target.y = joinpt.y ;
				// endv = ballCharacter.velocity + 30;
				ToPositionPDGoal(pRobotInford, target,speed,0,pSpeed);
				//ToPositionNPTC(pRobotInford,target,40,pSpeed);
			}
			
            dx = pRobotInford->x - target.x ;
			dy = pRobotInford->y - target.y ;
			if((dx*dx + dy*dy) < 3*3)
			{
				if(pRobotInford->theta < Pi)
					TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
				else
					TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
			}
		}
		else//<23
		{
			if(ball.x < pRobotInford->x+2 && ball.x > pRobotInford->x-2 && ball.y>pRobotInford->y)
				tempPt.y = 135;
			ToPositionNew(pRobotInford,target,tempPt,speed,0,pSpeed);
		}
	}
	
	else   //flag=0表示向前
	{
		if (ball.x >23)
		{ 
			target.y = target.y+samepara;
            ToPositionPDGoal(pRobotInford, target,speed,ballCharacter.velocity,pSpeed);//ballCharacter.velocity -->0.0
			
			if(ball.x>150)
			{
				target.y=90+samepara;
				ToPositionPDGoal(pRobotInford,target,speed,0,pSpeed);
			}   
			
			dx=pRobotInford->x -target.x;
			dy=pRobotInford->y -target.y;
			if((dx*dx+dy*dy)<=3*3)
			{
				if(pRobotInford->theta < Pi)
					TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
				else
					TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
				
			}
		}
		
		else
		{
			if(ball.x < pRobotInford->x+2 && ball.x > pRobotInford->x-2 && ball.y>pRobotInford->y)
				tempPt.y = 135;
			ToPositionNew(pRobotInford,target,tempPt,50.0,0,pSpeed);
		}
	}
	return 1;
}
************************************/
/************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::GoaliePtc2(dbROBOTPOSTURE* pRobotInford, BallInformation ball,dbLRWheelVelocity *pSpeed)
{	
	int		samepara = 9;
	int		gtError = 4, glError = 4;			// gate corner and goal corner +-
	dbPOINT	target,joinpt;
	dbPOINT	homePt,tempPt;
	double	dx,dy,pos_robx,k_ball,endv;	
	int		goToken=0;	// go first then turn;
	BOOL    Isdo = 0; 
	BOOL    BallStop = 0;
	double speed = 50.0;//70.0
	homePt.x = 20;
	homePt.y = CENTER_Y;
	pos_robx = 40 + 3.5;
	target = homePt;
	pRobotInford->theta = cn_AngleTrim2PI(pRobotInford->theta);
	
	target.y = ball.y;
	if (target.y <55) 
		target.y = 55;
	else if (target.y > 125)
		target.y =125;
	tempPt.x = homePt.x;	
	if (ballCharacter.Formu.b != 0.0)
	{
		k_ball = -ballCharacter.Formu.a/ballCharacter.Formu.b;
		BallStop = 0;
	}
	else
		BallStop = 1;
	if((oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x))
	{
		
		if(ball.x > 23)
		{
		//****if (ball.y > pRobotInford->y) tempPt.y = ball.y + 2;	
		//else tempPt.y = ball.y - 2;
		//if  (tempPt.y > 177)  tempPt.y = 177;
		//	if  (tempPt.y < 3)  tempPt.y = 3;	/**** 
			//tempPt.y = ball.y;
			//ToPositionPDGoal(pRobotInford, target,speed,40.0,pSpeed);
			
			joinpt.y = GetCrossPtWithGLLine(23);//38
			if (joinpt.y <55) 
				joinpt.y = 55;
			else if (joinpt.y > 125)
				joinpt.y =125;
			if (ball.x < 70)
			{
				target.y = target.y-samepara;
				if (!BallStop) target.y = joinpt.y-samepara;
				ToPositionPDGoal(pRobotInford, target,speed,ballCharacter.velocity,pSpeed);//ballCharacter.velocity -->0.0
			}
			else if(ball.x < 120)
			{	
				target.y = target.y-samepara;
				//if (k_ball) target.y = joinpt.y ;
				if (!BallStop) target.y = joinpt.y-samepara;
				endv = ballCharacter.velocity + 30;
				ToPositionPDGoal(pRobotInford, target,speed,endv,pSpeed);
				//ToPositionNPTC(pRobotInford,target,40,pSpeed);
			}
			else //out of the scape between 40 and 150,then the defend robot go back to origional point;
			{
				target.y = 90-samepara;
				//if (k_ball) target.y = joinpt.y ;
				//if (!BallStop) target.y = joinpt.y ;
				// endv = ballCharacter.velocity + 30;
				ToPositionPDGoal(pRobotInford, target,speed,0,pSpeed);
				//ToPositionNPTC(pRobotInford,target,40,pSpeed);
			}
			
            dx = pRobotInford->x - target.x ;
			dy = pRobotInford->y - target.y ;
			if((dx*dx + dy*dy) < 3*3)
			{
				if(pRobotInford->theta < Pi)
					TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
				else
					TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
			}
		}
		else//<23
		{
			if(ball.x < pRobotInford->x+2 && ball.x > pRobotInford->x-2 && ball.y<pRobotInford->y)
				tempPt.y = 45;
			ToPositionNew(pRobotInford,target,tempPt,speed,0,pSpeed);
		}
	}
	
	else   //flag=0表示向前
	{
		if (ball.x >23)
		{ 
			target.y = target.y-samepara;
            ToPositionPDGoal(pRobotInford, target,speed,ballCharacter.velocity,pSpeed);//ballCharacter.velocity -->0.0
			
			if(ball.x>150)
			{
				target.y=90-samepara;
				ToPositionPDGoal(pRobotInford,target,speed,0,pSpeed);
			}   
			
			dx=pRobotInford->x -target.x;
			dy=pRobotInford->y -target.y;
			if((dx*dx+dy*dy)<=3*3)
			{
				if(pRobotInford->theta < Pi)
					TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
				else
					TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
			}
		}
		
		else
		{
			if(ball.x < pRobotInford->x+2 && ball.x > pRobotInford->x-2 && ball.y<pRobotInford->y)
				tempPt.y = 45;
			ToPositionNew(pRobotInford,target,tempPt,50.0,0,pSpeed);
		}
	}
	return 1;
}
************************************/
/************************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
int CDecisionMakingx::GoalieAction2(dbROBOTPOSTURE* pRobotInford,int x, BallInformation ball,dbLRWheelVelocity *pSpeed)
{	
	int		Error_y = 2;						//block goal area up and down corner
	int		xError = 3;						// homePt.x+xError and homePt.x-xError;
	int		gtError = 2, glError = 2;			// gate corner and goal corner +-
	dbPOINT	target;
	dbPOINT	homePt;
	double	dx,dy;
	int		goToken=0;	// go first then turn;
	BOOL    IsGate = 0;
	int sign = 0;
	
	homePt.x = x;homePt.y = CENTER_Y;
	target = homePt;
	pRobotInford->theta = cn_AngleTrim2PI(pRobotInford->theta);
	if(ball.x > CENTER_X + 20)
	{
		dx = pRobotInford->x - homePt.x;
		dy = pRobotInford->y - homePt.y;
		if(dx*dx + dy*dy < 2*2)
			if(pRobotInford->theta < Pi)
				TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
			else
				TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
			else
				ToPositionPD(pRobotInford,homePt,m_MoveParameter.V_max,0.0,pSpeed);	
	}
	else
	{	
		if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)				 // GG new add
		{
			target.y = GetCrossPtWithGLLine(x);			 //update oldball previous
		}
		else
			target.y = ball.y;		
		if(target.y < GATE_UP_LINE && target.y > GATE_DN_LINE)//交点在小禁区
			IsGate = 1;	
		if(ball.x < 10)//x方向离门很近，目标点在禁区里2厘米处
		{			
			if(IsGate)
			{
				if(ball.x < 5)		goToken = 0;//ToPositionNew
				else				goToken = 1;//Move use max_speed
			}
			else
			{
				if (ball.y > 110 && ball.y < 130)
				{
					target.y = ball.y + 50;
					goToken = 1;sign = 1;//Move use max_speed
				}
				else if(ball.y < 70 && ball.y > 50)
				{
					target.y = ball.y - 50;
					goToken = 1;sign = 1;//Move use max_speed
				}
				else if(ball.y < 50) 
				{
					target.y = GOALS_DN_LINE + glError;
					goToken = 2;//ToPositonP:min speed is 20 
				}
				else if(target.y > 130) 
				{
					target.y = GOALS_UP_LINE - glError;
					goToken = 2;
				}
			}
		}
		else if(ball.x < homePt.x + 20)//离门<25厘米
		{
			if(IsGate)
				if(oldBallPt[6].x < oldBallPt[4].x)goToken = 1;//move use max_speed
				else goToken = 2;//ToPositonP:min speed is 20 
				else
				{
					if(target.y < GOALS_DN_LINE)
						if(oldBallPt[4].x > oldBallPt[6].x && oldBallPt[4].y < oldBallPt[6].y)
							target.y = GATE_DN_LINE + gtError;
						else
							target.y = GATE_DN_LINE - gtError;
						else if(target.y > GOALS_UP_LINE) 
							if(oldBallPt[4].x > oldBallPt[6].x && oldBallPt[4].y > oldBallPt[6].y)
								target.y = GATE_UP_LINE - gtError;
							else
								target.y = GATE_UP_LINE + gtError;
							goToken = 3;//ToPositonP:min speed is 15 
				}
		}
		else if(ball.x < homePt.x + 40)//离门<45厘米
		{
			if(IsGate) goToken = 3;//ToPositonP:min speed is 15
			else
			{
				if(target.y < GATE_DN_LINE) 
					target.y = GATE_DN_LINE ;
				else if(target.y > GATE_UP_LINE) 
					target.y = GATE_UP_LINE ;
				goToken = 4;//ToPositonP:min speed is 10
			}
		}
		else if(ball.x < homePt.x + 60)//离门<65厘米
		{				
			if(target.y < GATE_DN_LINE) 
				target.y = GATE_DN_LINE + gtError;	
			else if(target.y > GATE_UP_LINE) 
				target.y = GATE_UP_LINE - gtError;
			goToken = 4;//ToPositonP:min speed is 10
		}
		else if(ball.x < homePt.x + 70)//离门<75厘米 
		{
			if(target.y < GATE_DN_LINE) 
				target.y = CENTER_Y - goal_y_widthS/2;	
			else if(target.y > GATE_UP_LINE) 
				target.y = CENTER_Y + goal_y_widthS/2;
			goToken = 5;//ToPositonP:min speed is 5
		}
		else //离门>75厘米
		{
			if(target.y < GATE_DN_LINE) 
				target.y = CENTER_Y - goal_y_widthS/4;	
			else if(target.y > GATE_UP_LINE) 
				target.y = CENTER_Y + goal_y_widthS/4;
			goToken = 5;//ToPositonP:min speed is 5
		}	
		if(sign != 1)
		{
			if(target.y > GOALS_UP_LINE+2)		target.y = GOALS_UP_LINE+3;
			else if(target.y < GOALS_DN_LINE-2)	target.y = GOALS_DN_LINE-3;
		}
		dx = pRobotInford->x - target.x;
		dy = pRobotInford->y - target.y;
		switch(goToken)
		{
		case	0:
			dbPOINT tempPt;
			tempPt.x = 6;
			if(ball.y < pRobotInford->y)
				tempPt.y = 10;
			else
				tempPt.y = 170;
			ToPositionNew(pRobotInford,target,tempPt,120,0,pSpeed);
			break;
		case	1:
			if(dx*dx + dy*dy <4*4)
				ToPositionPDGoal(pRobotInford, target,m_MoveParameter.V_max,5.0,pSpeed);
			else
				Move2Pt(pRobotInford, target,m_MoveParameter.V_max,pSpeed);
			break;
		case	2:
			if(dx*dx + dy*dy <4*4)
				ToPositionPDGoal(pRobotInford, target,m_MoveParameter.V_max,5.0,pSpeed);
			else
				ToPositionPDGoal(pRobotInford, target,m_MoveParameter.V_max,20.0,pSpeed);
			break;
		case	3:
			ToPositionPDGoal(pRobotInford, target,m_MoveParameter.V_max,15.0,pSpeed);
			break;
		case	4:
			ToPositionPDGoal(pRobotInford, target,m_MoveParameter.V_max,10.0,pSpeed);
			break;
		case	5:
			ToPositionPDGoal(pRobotInford, target,m_MoveParameter.V_max,5.0,pSpeed);
			break;
		default:
			break;
		}
		if(!(goToken == 0 || goToken == 1))
		{
			if(dx*dx + dy*dy < 2*2)
				if(pRobotInford->theta < Pi)
					TurnToAnglePD(pRobotInford,Pi/2,NOCLOCK,pSpeed);
				else
					TurnToAnglePD(pRobotInford,3*Pi/2,NOCLOCK,pSpeed);
		}
	}
	return 1;
}
***********************************************************/
//限制数值函数
double CDecisionMakingx::Limit(double value, double limitation)
{
	double tempv;
	tempv = value;
	if(tempv>limitation)
		tempv = limitation;
	if(tempv<-limitation)
		tempv = -limitation;
	return tempv;
}
/***********************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7
//圆弧射门算法
int CDecisionMakingx::Vect_MidShoot2(dbROBOTPOSTURE pRobot, BallInformation &ball,dbPOINT dpt,int endP,dbLRWheelVelocity *pSpeed)
{
	double l,r,thetatemp,thetatemp1,thetarcpt2ball,distrcpt2ball,delta,sign,vmax,distrcpt2robot,deltheta,thetarc2target;
	dbPOINT rpt,rcpt,tpt;
	rpt.x = pRobot.x;
	rpt.y = pRobot.y;
	
	delta = Pi*0.05;//0;//9度
	deltheta = Pi*0.2;//0.0001;//18度
	
	l = 5;
	r = 15;
	vmax = 120;
	thetatemp = cn_AngleTrim2PI(atan(r/l));
	thetatemp1 = cn_AngleTrim2PI(Getpt2ptAngle(ball,dpt) - Getpt2ptAngle(ball,rpt));
	if(thetatemp1<Pi - delta)
		sign = 1;//车在射门线下
	else if(thetatemp1>Pi+delta)
		sign = -1;
	else
	{
		ToPositionN(&pRobot,ball,vmax,pSpeed);
		if(endP ==1)
			EndProcess(endP,&pRobot,dpt,ball,pSpeed);
		return 1;
	}
	thetarcpt2ball = Getpt2ptAngle(ball,dpt) + sign*thetatemp;
	distrcpt2ball = sqrt(r*r + l*l);
	//得到圆弧所在圆的圆心
	rcpt.x = ball.x - distrcpt2ball*cos(thetarcpt2ball);
	rcpt.y = ball.y - distrcpt2ball*sin(thetarcpt2ball);
	
	distrcpt2robot = distRobot2Pt(pRobot,rcpt);
	if(distrcpt2robot>r)
		thetatemp = cn_AngleTrim2PI(acos(r/distrcpt2robot));
	else 
		thetatemp = deltheta;
	if(thetatemp<deltheta)
		thetatemp = deltheta;
	
	
	thetarc2target = cn_AngleTrim2PI(Getpt2ptAngle(rcpt,rpt) - sign*thetatemp);
	
	tpt.x = rcpt.x + r*cos(thetarc2target);
	tpt.y = rcpt.y + r*sin(thetarc2target);
	
	ToPositionN(&pRobot,tpt,120,pSpeed);
	if(endP==1)
		EndProcess(endP,&pRobot,dpt,ball,pSpeed);
	return 1;
}
***********************************************************/
//---------------------------------------
/*******************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::ToPositionPDGoal1(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double startspeed,double endspeed,dbLRWheelVelocity* pLRWheelVelocity)
{
	int clock_sign,move_sign;
	double theta,theta_e1;//e1为当前角度误差
	static double theta_e2 = 0;//e2为上一周期角度误差
	double dx,dy,dx1,dy1,distance;
	double same_speed;
	
	
	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1 = Target.x - pROBOTPOSTURE->x;
	dy1 = Target.y - pROBOTPOSTURE->y;
	dx = dx1*cos(pROBOTPOSTURE->theta - Pi/2) + dy1*sin(pROBOTPOSTURE->theta - Pi/2);
	dy = -dx1*sin(pROBOTPOSTURE->theta - Pi/2) + dy1*cos(pROBOTPOSTURE->theta - Pi/2);
	distance = sqrt(dx*dx + dy*dy);
	if(distance >Pdistance)//m_MoveParameter.max_distanceG
		same_speed = startspeed;
	else
		same_speed =  distance*distance/(Pdistance*Pdistance)*startspeed;
	if(same_speed < endspeed) same_speed = endspeed;
	theta = atan2(dy,dx);	
	if(fabs(fabs(theta) - Pi/2) > m_AngleParameter.MaxAngle)
	{
		TurnToPointPD(pROBOTPOSTURE,Target,NOCLOCK,pLRWheelVelocity);
		pLRWheelVelocity->LeftValue /= 3;
		pLRWheelVelocity->RightValue /= 3;
		return 0;
	}
	theta = cn_AngleTrim2PI(theta);
	if(theta <= Pi/2)//第一象限
	{
		move_sign = 1;
		clock_sign = 1;
		theta_e1 = Pi/2 - theta;
	}
	else if(theta <= Pi)//第二象限
	{
		move_sign = 1;
		clock_sign = -1;
		theta_e1 = theta - Pi/2;
	}
	else if(theta <= 3*Pi/2)//第三象限
	{
		move_sign = -1;
		clock_sign = 1;
		theta_e1 = 3*Pi/2 - theta;
	}
	else//第四象限
	{
		move_sign = -1;
		clock_sign = -1;
		theta_e1 = theta - 3*Pi/2;
	}
	//	if(theta_e1 > 20.0/180.0*Pi)
	same_speed = same_speed*(1-theta_e1/(Pi/2));
	double kp,kd;
	kp = m_MoveParameter.kp4pospdG;
	kd = m_MoveParameter.kd4pospdG;
	if(distance < 20 && fabs(theta_e1) < Pi/6)
	{
		kp *= 0.3;
		kd *= 0.3;
	}
	pLRWheelVelocity->LeftValue = same_speed*move_sign + clock_sign*(kp*theta_e1);
	pLRWheelVelocity->RightValue = same_speed*move_sign - clock_sign*(kp*theta_e1);
	
	//保存本周期角度误差，下一周期作微分用	
	theta_e2 = theta_e1;
	return 0;
}
***********************************/
int CDecisionMakingx::CS_ToPositionNew(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, 
									    int IfEndprocess, dbLRWheelVelocity *pSpeed)
{
	int flag_1=0 , down=0;
	if(oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)
		down = 1;
	else if(oldBallPt[0].y < oldBallPt[3].y && oldBallPt[3].y < oldBallPt[6].y)
		down = -1;
	if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)
		flag_1 = 1;//球向我方球门运动
// 	if (samespeed>=120)//85
// 	{
// 		samespeed=120;//85
// 	}
	//double v_xishu = 1.0;//用于比赛时调整整体速度
	int hitwall=0;
	double bvangle;
	bvangle=cn_AngleTrim2PI(ballCharacter.angle);
	dbPOINT fball;
	fball.x=ballCharacter.velocity*cos(bvangle)*yanchi+ball.x;
	fball.y=ballCharacter.velocity*sin(bvangle)*yanchi+ball.y;
	dbPOINT realdirectionpt;
	realdirectionpt=directionpt;
	dbPOINT cs_tempt,cs_pt1,cs_pt2;
	CIRCLEFORMULATION cs_circle1;
	LINEFORMULATION line_b2d,line_b2c;
	StdLineForm(fball,directionpt,&line_b2d);
	double shoottime;
	//确定车号
	int robotno=0;
	if(Robot[1].x==robot->x&&Robot[1].y==robot->y)
	{
		robotno=1;
	}
	if(Robot[2].x==robot->x&&Robot[2].y==robot->y)
	{
		robotno=2;
	}
	if(Robot[3].x==robot->x&&Robot[3].y==robot->y)
	{
		robotno=3;
	}
	if(Robot[4].x==robot->x&&Robot[4].y==robot->y)
	{
		robotno=4;
	}
	//确定车到球的时间
	shoottime=GetCharPerformance(robotno,*robot,ball,directionpt);
	if(ballCharacter.velocity>0.2)
	{
		if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)//back
		{
			shoottime=shoottime*(1+ballCharacter.velocity);
		}
		else
		{
			shoottime=shoottime*0.8;
		}
	}	

	fball.x=ballCharacter.velocity*cos(bvangle)*shoottime+ball.x+ballCharacter.velocity*cos(bvangle)*yanchi;
	fball.y=ballCharacter.velocity*sin(bvangle)*shoottime+ball.y+ballCharacter.velocity*sin(bvangle)*yanchi;
	//判断球是否会撞墙
	if(ballCharacter.velocity>0.2)
	{
		if(fball.y>165&&ball.x>35&&ball.x<185)//球在上边线
		{
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y-8;
			if(distRobot2Pt(*robot,ball)>=20)
			{
				pt.y=ball.y-10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);
			hitwall=1;
		}
		if(fball.y<15&&ball.x>35&&ball.x<185)//下边线
		{
			
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y+8;
			if(distRobot2Pt(*robot,ball)>=20)
			{
				pt.y=ball.y+10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);
			hitwall=1;
		}
	}
	else
	{
		if(ball.y>165&&ball.x>35&&ball.x<185)
		{
			
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y-8;
			if(distRobot2Pt(*robot,ball)>=20)
			{
				pt.y=ball.y-10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);
			hitwall=1;		
		}
		if(ball.y<15&&ball.x>35&&ball.x<185)
		{
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y+8;
			if(distRobot2Pt(*robot,ball)>=20)
			{
				pt.y=ball.y+10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);
			hitwall=1;
		}
	}
	fball.x=ball.x+ballCharacter.velocity*cos(bvangle)*yanchi;
	fball.y=ball.y+ballCharacter.velocity*sin(bvangle)*yanchi;

	//通过fball和直线line_b2d得到与之相相垂直的另一直线line_b2c和两直线交点cs_tempt
	cn_PointPerpendLine(fball,&line_b2d,&line_b2c,&cs_tempt);
	
	///////////////////////////////////////////////////////////////////////////////	
	
	cs_circle1.x = fball.x;
	cs_circle1.y = fball.y;
	cs_circle1.r = 15;//18	//15
	//直线与圆的交点
	cn_LineCircleCross(&line_b2c,&cs_circle1,&cs_pt1,&cs_pt2);
	dbPOINT cs_pt3;	
	if (cs_pt1.y<cs_pt2.y)
	{
		cs_pt3=cs_pt1;
		cs_pt1=cs_pt2;
		cs_pt2=cs_pt3;
	}

	////////////////////可以减小绕行半径////////////////////////
	double theta,dx,dy,dx1,dy1;
	theta = atan2(ball.y-directionpt.y,ball.x-directionpt.x);
	theta = cn_AngleTrim2PI(theta);

	////转换坐标系,以球为原点，以目标点指向球的方向为y轴正方向
	dx = robot->x-fball.x;
	dy = robot->y-fball.y;
	dx1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);
	dy1 = -dx*sin(theta - Pi/2) + dy*cos(theta - Pi/2);

    double ztbd,ztuptheta,ztdowntheta;
	ztbd=cn_LineAngle(&line_b2d);//求直线角度
	ztuptheta=ztbd-Pi/9;
	ztdowntheta=ztbd+Pi/9;
	LINEFORMULATION ztup,ztdown;
	if(cs_pt1.y>cs_pt2.y)
	{
        StdLineForm(cs_pt1,ztuptheta,&ztup);
		StdLineForm(cs_pt2,ztdowntheta,&ztdown);
	}
	else
	{
        StdLineForm(cs_pt1,ztdowntheta,&ztdown);
		StdLineForm(cs_pt2,ztuptheta,&ztup);
	}

	int ztflag=0;
	if(robot->y < (-ztup.a*robot->x-ztup.c)/ztup.b&&robot->y > (-ztdown.a*robot->x-ztdown.c)/ztdown.b)
	{
		cs_circle1.x = fball.x;
		cs_circle1.y = fball.y;
		cs_circle1.r = 12;		//15
		cn_LineCircleCross(&line_b2c,&cs_circle1,&cs_pt1,&cs_pt2);
		ztflag=1;
	}

	//一号区
	if(dy1<=0.57735*dx1&&dy1<=-0.57735*dx1) 
		//	if(robot->x > 5+(-line_b2c.b*robot->y-line_b2c.c)/line_b2c.a)//)
	{
        double	angle1,pt1angle2,pt2angle2,/*result,*/ddist,pt1angle,pt2angle,angle2;
		dbPOINT rpt;
		int dist;
		int angleforpi,angle2forpi;
		angle2 = cn_AngleTrim2PI(robot->theta);
		rpt.x = robot->x;
		rpt.y = robot->y;
		pt1angle = Getpt2ptAngle(rpt,cs_pt1);
		pt2angle = Getpt2ptAngle(rpt,cs_pt2);
		pt1angle2 = pt1angle - angle2;//小车方向与车点1连线之间的夹角
		pt2angle2 = pt2angle - angle2;//小车方向与车点2连线之间的夹角
		pt1angle2 = cn_AngleTrim2PI(pt1angle2);
		pt2angle2 = cn_AngleTrim2PI(pt2angle2);
		
		if(pt1angle2>Pi)
			pt1angle2 = 2*Pi  -  pt1angle2;
		if(pt1angle2>Pi/2)//0-Pi/2
			pt1angle2 = Pi - pt1angle2;//小车方向与车点1连线之间的夹角0~Pi/2
		if(pt2angle2>Pi)
			pt2angle2 = 2*Pi  -  pt2angle2;
		if(pt2angle2>Pi/2)//0-Pi/2
			pt2angle2 = Pi - pt2angle2;//小车方向与车点2连线之间的夹角0~Pi/2
        ddist = distRobot2Pt(*robot,ball);
		dist = ddist;
		int pt1score,pt2score;
		//pt1
		if(pt1angle2<Pi/18)//10
		{
            pt1score = charPerformancescore00[dist];
		}
		else if(pt1angle2<Pi/9)//20
		{
			pt1score = charPerformancescore010[dist];
		}
		else if(pt1angle2<Pi/6)//30
		{
            pt1score = charPerformancescore020[dist];
		}
		else if(pt1angle2<2*Pi/9)//40
		{
			pt1score = charPerformancescore030[dist];
		}
		else if(pt1angle2<5*Pi/18)//50
		{
			pt1score = charPerformancescore040[dist];
		}
		else if(pt1angle2<Pi/3)//60
		{
			pt1score = charPerformancescore050[dist];
		}
		else if(pt1angle2<7*Pi/18)//70
		{
			pt1score = charPerformancescore060[dist];
		}
		else if(pt1angle2<8*Pi/18)//80
		{
			pt1score = charPerformancescore070[dist];
		}
		else if(pt1angle2<Pi/2)//90
		{
			pt1score = charPerformancescore080[dist];
		}
		else
		{ 
			pt1score = charPerformancescore090[dist];
		}
		//pt2
		if(pt2angle2<Pi/18)//10
		{
            pt2score = charPerformancescore00[dist];
		}
		else if(pt2angle2<Pi/9)//20
		{
			pt2score = charPerformancescore010[dist];
		}
		else if(pt2angle2<Pi/6)//30
		{
            pt2score = charPerformancescore020[dist];
		}
		else if(pt2angle2<2*Pi/9)//40
		{
			pt2score = charPerformancescore030[dist];
		}
		else if(pt2angle2<5*Pi/18)//50
		{
			pt2score = charPerformancescore040[dist];
		}
		else if(pt2angle2<Pi/3)//60
		{
			pt2score = charPerformancescore050[dist];
		}
		else if(pt2angle2<7*Pi/18)//70
		{
			pt2score = charPerformancescore060[dist];
		}
		else if(pt2angle2<8*Pi/18)//80
		{
			pt2score = charPerformancescore070[dist];
		}
		else if(pt2angle2<Pi/2)//90
		{
			pt2score = charPerformancescore080[dist];
		}
		else
		{ 
			pt2score = charPerformancescore090[dist];
		}
		if(dist<15)
		{
			if(dist<8)
			{
				pt1score=0;
				pt2score=0;
			}
			else
			{
				pt1score=pt1score+(15-dist);
				pt2score=pt2score+(15-dist);
				pt1score=pt1score*(dist-8)/7;
				pt2score=pt2score*(dist-8)/7;
			}
		}
		if(ballCharacter.velocity>0.2)
		{
			if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)//back
			{
				pt1score=pt1score*(1+ballCharacter.velocity);
				pt2score=pt2score*(1+ballCharacter.velocity);
			}
			else
			{
				pt1score=pt1score*0.8;
				pt2score=pt2score*0.8;
			}
		}
		
		dbPOINT fpt1ball,fpt2ball;
		fpt1ball.x = ballCharacter.velocity*cos(bvangle)*pt1score+ball.x;//预测球跑的位置
		fpt1ball.y = ballCharacter.velocity*sin(bvangle)*pt1score+ball.y;//预测球跑的位置
		fpt2ball.x = ballCharacter.velocity*cos(bvangle)*pt2score+ball.x;//预测球跑的位置
		fpt2ball.y = ballCharacter.velocity*sin(bvangle)*pt2score+ball.y;//预测球跑的位置
		LINEFORMULATION pt1b2d,pt2b2d,pt1b2c,pt2b2c;
		StdLineForm(fpt1ball,directionpt,&pt1b2d);
		StdLineForm(fpt2ball,directionpt,&pt2b2d);
		dbPOINT cpt;
		cn_PointPerpendLine(fpt1ball,&pt1b2d,&pt1b2c,&cpt);
		cn_PointPerpendLine(fpt2ball,&pt2b2d,&pt2b2c,&cpt);
		CIRCLEFORMULATION fcirclept1,fcirclept2;
		fcirclept1.x=fpt1ball.x;
		fcirclept1.y=fpt1ball.y;
		fcirclept1.r=18;
		if(ztflag==1)
		{
			fcirclept1.r=12;
		}
		fcirclept2.x=fpt2ball.x;
		fcirclept2.y=fpt2ball.y;
		fcirclept2.r=18;
		if(ztflag==1)
		{
			fcirclept2.r=12;
		}
		dbPOINT ffpt1pt1,ffpt1pt2,ffpt2pt1,ffpt2pt2,fpt1,fpt2;
		cn_LineCircleCross(&pt1b2c,&fcirclept1,&ffpt1pt1,&ffpt1pt2);
		///将上交点放入fpt1
		if(cs_pt1.y>cs_pt2.y&&ffpt1pt1.y>ffpt1pt2.y)
		{
			fpt1=ffpt1pt1;
		}
		else if(cs_pt1.y<cs_pt2.y&&ffpt1pt1.y<ffpt1pt2.y)
		{
			fpt1=ffpt1pt1;
		}
		else
		{
            fpt1=ffpt1pt2;
		}
		
		//将上交点放入fpt2
		cn_LineCircleCross(&pt2b2c,&fcirclept2,&ffpt2pt1,&ffpt2pt2);
		if(cs_pt1.y>cs_pt2.y&&ffpt2pt1.y>ffpt2pt2.y)
		{
			fpt2=ffpt2pt2;
		}
		else if(cs_pt1.y<cs_pt2.y&&ffpt2pt1.y<ffpt2pt2.y)
		{
			fpt2=ffpt2pt2;
		}
		else
		{
			fpt2=ffpt2pt1;
		}
		
		//判断跑点是否合格
		int notcspt1,notcspt2,allout;
		notcspt1=0;
		notcspt2=0;
		allout=0;
		if(fpt1.y>157||fpt1.y<23)
		{
			notcspt1=1;
		}
		if(fpt2.y>157||fpt2.y<23)
		{
			notcspt2=1;
		}
// 		if(cs_pt1.y>157||cs_pt1.y<23)
// 		{
// 			notcspt1=1;
// 		}
// 		if(cs_pt2.y>157||cs_pt2.y<23)
// 		{
// 			notcspt2=1;
//		}
		if(notcspt1==1&&notcspt2==1)
		{
			allout=1;
		}

		double V2=10;
		/////当球高速向边界线移动时
        if(fabs(ballCharacter.velocity)>0.4 && (notcspt1==1||notcspt2==1) && ball.y<=150 && ball.y>=30)
		{
			if(allout==1)//两个点都不符合条件：跑球远离的点
			{
				double distfpt1,distfpt2;
				if(down==-1)
				{
					distfpt1=cs_pt1.y-157;
					distfpt2=cs_pt2.y-157;//有什么意义么？
				}
				else
				{
					distfpt1=23-cs_pt1.y;
					distfpt2=23-cs_pt2.y;
				}

				if(distfpt1<=distfpt2)
				{	
					if(distRobot2Pt(*robot,cs_pt1)>20)
					{	
						//AvoidALLRobotsM(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);
						ToPositionPDchampionnew(robot,cs_pt1,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);	//90
						ToPositionPDchampionnew(robot,cs_pt1,80*v_xishu,pSpeed);
					}	
				}
				else
				{
					if(distRobot2Pt(*robot,cs_pt2)>20)
					{
						//AvoidALLRobotsM(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//80
						ToPositionPDchampionnew(robot,cs_pt2,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//90
						ToPositionPDchampionnew(robot,cs_pt2,80*v_xishu,pSpeed);
					} 
				}
			}
			else//有一个不符合要求的点：跑符合要求的点
			{
				if(notcspt1==1)
				{
					if(distRobot2Pt(*robot,cs_pt2)>20)
					{
						//AvoidALLRobotsM(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//80
						ToPositionPDchampionnew(robot,cs_pt2,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//90
						ToPositionPDchampionnew(robot,cs_pt2,80*v_xishu,pSpeed);
					} 	
				}
				else if(notcspt2==1)
				{	
					if(distRobot2Pt(*robot,cs_pt1)>20)
					{
						//AvoidALLRobotsM(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);
						ToPositionPDchampionnew(robot,cs_pt1,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);	//90
						ToPositionPDchampionnew(robot,cs_pt1,80*v_xishu,pSpeed);
					}
				}
			}
		}
		//正常模式，即没有向边界移动
		else
		{
			notcspt1=0;
			notcspt2=0;
			allout=0;
            if(cs_pt1.y>157||cs_pt1.y<23)
			{
				notcspt1=1;
			}
			if(cs_pt2.y>157||cs_pt2.y<23)
			{
				notcspt2=1;
			}
			if(notcspt1==1&&notcspt2==1)
			{
				allout=1;
			}
			if(allout==1)//所有跑点均不合格：跑球远离得点
			{
				double distcspt1,distcspt2;
				if(cs_pt1.y>90)
				{
					distcspt1=fpt1.y-165;
				}
				else
				{
					distcspt1=15-fpt1.y;
				}
				if(cs_pt2.y>90)
				{
					distcspt2=fpt2.y-165;
				}
				else
				{
					distcspt2=15-fpt2.y;
				}
				if(distcspt1<distcspt2)
				{	
                    if(distRobot2Pt(*robot,cs_pt1)>20)
					{
						//AvoidALLRobotsM(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);
						ToPositionPDchampionnew(robot,cs_pt1,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);	//90
						ToPositionPDchampionnew(robot,cs_pt1,80*v_xishu,pSpeed);
					}
				}
				else
				{
					
					if(distRobot2Pt(*robot,cs_pt2)>20)
					{
						//AvoidALLRobotsM(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//80
						ToPositionPDchampionnew(robot,cs_pt2,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//90
						ToPositionPDchampionnew(robot,cs_pt2,80*v_xishu,pSpeed);
					} 
				}
			}
			else//不是所有跑点不合格：
			{
				if(notcspt1==1)
				{
					
					if(distRobot2Pt(*robot,cs_pt2)>20)
					{
						//AvoidALLRobotsM(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//80
						ToPositionPDchampionnew(robot,cs_pt2,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt2,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);//90
						ToPositionPDchampionnew(robot,cs_pt2,80*v_xishu,pSpeed);
					} 
					
				}
				else if(notcspt2==1)
				{
					
					if(distRobot2Pt(*robot,cs_pt1)>20)
					{
						//AvoidALLRobotsM(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);
						ToPositionPDchampionnew(robot,cs_pt1,90*v_xishu,pSpeed);
					}
					else
					{
						//ToPositionPD(robot,cs_pt1,100-V2,30+qiusubi*ballCharacter.velocity,pSpeed);	//90
						ToPositionPDchampionnew(robot,cs_pt1,80*v_xishu,pSpeed);
					}
				}
				else
				{
					if (pt1score<pt2score)
					{
						ToPositionPDchampionnew(robot,cs_pt1,90*v_xishu,pSpeed);
					}
					else
						ToPositionPDchampionnew(robot,cs_pt2,80*v_xishu,pSpeed);
				}
			}	
		}	
		//hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);
		onezonehitball(robot,ball,pSpeed);
	}
	
	//2号区
	else if(dy1<0.57735*dx1||dy1<-0.57735*dx1)
	{	
		if(dy1<0||distRobot2Pt(*robot,fball)>15)
		{
			//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*yanchi+ball.x;
			//fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*yanchi+ball.y;
			cs_circle1.x = fball.x;
			cs_circle1.y = fball.y;
			cs_circle1.r = 30;

			cn_LineCircleCross(&line_b2d,&cs_circle1,&cs_pt1,&cs_pt2);
			
			if(ballCharacter.velocity>0.4)
			{
				if(cs_pt1.x<cs_pt2.x)
				{
					//ToPositionPD(robot,cs_pt1,85,20+qiusubi*ballCharacter.velocity,pSpeed);	//100
					ToPositionPDchampionnew(robot,cs_pt1,70*v_xishu,pSpeed);
				}
				else
				{
					//ToPositionPD(robot,cs_pt2,85,20+qiusubi*ballCharacter.velocity,pSpeed);	//100
					ToPositionPDchampionnew(robot,cs_pt2,70*v_xishu,pSpeed);
				}
			}
			else
			{
                if(cs_pt1.x<cs_pt2.x)
				{
					//ToPositionPD(robot,cs_pt1,45,20+qiusubi*ballCharacter.velocity,pSpeed);	//45
					ToPositionPDchampionnew(robot,cs_pt1,60*v_xishu,pSpeed);
				}
				else
				{
					//ToPositionPD(robot,cs_pt2,45,20+qiusubi*ballCharacter.velocity,pSpeed);	//45
					ToPositionPDchampionnew(robot,cs_pt2,60*v_xishu,pSpeed);
				}
			}
		}
		else //车在上半部分且距离很近
		{
			//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*yanchi+ball.x;
			//fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*yanchi+ball.y;
			cs_circle1.x = fball.x;
			cs_circle1.y = fball.y;
			cs_circle1.r = 15;//12
			cn_LineCircleCross(&line_b2d,&cs_circle1,&cs_pt1,&cs_pt2);
			if(ballCharacter.velocity>0.4)
			{
				if(cs_pt1.x<cs_pt2.x)
				{
					//ToPositionPD(robot,cs_pt1,85,15+qiusubi*ballCharacter.velocity,pSpeed);	//100
					ToPositionPDchampionnew(robot,cs_pt1,70*v_xishu,pSpeed);
				}
				else
				{
					//ToPositionPD(robot,cs_pt2,85,15+qiusubi*ballCharacter.velocity,pSpeed);	//100
					ToPositionPDchampionnew(robot,cs_pt2,70*v_xishu,pSpeed);
				}
			}
			else
			{
                if(cs_pt1.x<cs_pt2.x)
				{
					//ToPositionPD(robot,cs_pt1,45,15+qiusubi*ballCharacter.velocity,pSpeed);	//45
					ToPositionPDchampionnew(robot,cs_pt1,60*v_xishu,pSpeed);
				}
				else
				{
					//ToPositionPD(robot,cs_pt2,45,15+qiusubi*ballCharacter.velocity,pSpeed);	//45
					ToPositionPDchampionnew(robot,cs_pt2,60*v_xishu,pSpeed);
				}
			}
		}
        New_QuickCurve(robot,ball,pSpeed); 
		//		    hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);
		New_EndProcess(1,robot,realdirectionpt,ball,pSpeed); 
	}


	//3号区
	else	//球在车与对方球门之间			//if(dy1>0)
	{
		dbPOINT cs_robot;
		cs_robot.x = robot->x;
		cs_robot.y = robot->y;
        fball.x=ball.x;
		fball.y=ball.y;
		dbPOINT midpt,cs_tempt;
		LINEFORMULATION line1,line2;
		midpt.x=(cs_robot.x+ball.x)/2;
		midpt.y=(cs_robot.y+ball.y)/2;
		StdLineForm(ball,cs_robot,&line1);
        cn_PointPerpendLine(midpt,&line1,&line2,&cs_tempt);
        StdLineForm(ball,directionpt,&line1);
        cn_2LinesCrossPoint(&line1,&line2,&cs_tempt);
		cs_tempt.x=(cs_tempt.x+ball.x)/2;
        cs_tempt.y=(cs_tempt.y+ball.y)/2;

		if(ballCharacter.velocity>0.4)
		{
			if(cn_2PointsDist(fball,cs_robot)>60)
			{
				if(oldBallPt[0].x<oldBallPt[3].x&&oldBallPt[3].x<oldBallPt[6].x)//球向对方球门运动
				{
					double v,d;
					d=cn_2PointsDist(fball,cs_robot);
					v=0.576*(d-60)+95;
					if(v>=120)
					{
						v=120;
					}
					ToPositionPDlimit(robot,cs_tempt,v*v_xishu,20+qiusubi*ballCharacter.velocity,pSpeed);
				}
				else
					ToPositionPDlimit(robot,cs_tempt,88*v_xishu,20+qiusubi*ballCharacter.velocity,pSpeed);
			}
			else
			{
				if(hitwall==1)
				{
					//CS_CurveShootfball(IfEndprocess,robot,ball,fball,directionpt,pSpeed,hitwall);
					//ToPositionNew(robot,ball,directionpt,samespeed,IfEndprocess,pSpeed);
					hitwallCS_CurveShoot(IfEndprocess,robot,ball,fball,directionpt,realdirectionpt,pSpeed,hitwall);
				}
				else
				{
					CS_CurveShootfball(IfEndprocess,robot,ball,fball,directionpt,pSpeed,hitwall);
				}
			}
		}
        else
		{
            if(cn_2PointsDist(fball,cs_robot)>60)
			{
				if(oldBallPt[0].x<oldBallPt[3].x&&oldBallPt[3].x<oldBallPt[6].x)
				{
					double v,d;
					d=cn_2PointsDist(fball,cs_robot);
					v=0.576*(d-60)+95;
					if(v>=120)
					{
						v=120;
					}
					ToPositionPDlimit(robot,cs_tempt,v*v_xishu,20+qiusubi*ballCharacter.velocity,pSpeed);
				}
				else
					ToPositionPDlimit(robot,cs_tempt,88*v_xishu,20+qiusubi*ballCharacter.velocity,pSpeed);
			}
			else
			{
				if(hitwall==1)
				{
					//CS_CurveShootfball(IfEndprocess,robot,ball,fball,directionpt,pSpeed,hitwall);
					//ToPositionNew(robot,ball,directionpt,samespeed,IfEndprocess,pSpeed);
					hitwallCS_CurveShoot(IfEndprocess,robot,ball,fball,directionpt,realdirectionpt,pSpeed,hitwall);
				}
				else
				{
					CS_CurveShootfball(IfEndprocess,robot,ball,fball,directionpt,pSpeed,hitwall);
				}				
			}
		}
	}
	return 1;
}
////////////////////////////////////////////////////////////
//函数名称：射门函数                                      //
//创建时间：2013.07                                       //
//备注：与原函数相比，此函数对跑一、二区的速度控制更加详细//
////////////////////////////////////////////////////////////
int CDecisionMakingx::CS_ToPositionNewfyp(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, //*robot对应车号小车的场地物体浮点位姿信息  //ball球坐标位置信息 //directionpt，是目标点的坐标位置信息
										   int IfEndprocess, dbLRWheelVelocity *pSpeed)                     //IfEndprocess末端处理标志位 //*pSpeed是对应车号的小车左右轮速
{
	
	int flag_1=0 , down=0;
	double minspeed = 0.0;
	if(oldBallPt[0].y > oldBallPt[3].y && oldBallPt[3].y > oldBallPt[6].y)//球向下运动
		down = 1;
	else if(oldBallPt[0].y < oldBallPt[3].y && oldBallPt[3].y < oldBallPt[6].y)//球向上运动
		down = -1;
	if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)//球向我方球门方向运动
		flag_1 = 1;
// 	if (samespeed>=120)//85
// 	{
//        samespeed=120;//85
// 	}
	int minrflag,midrflag,maxrflag;
	minrflag=0;
	midrflag=0;
	maxrflag=0;
	double	dist6,distE,angle7,angle8,maxe,angle4,anglerb2ball;//定义一些角度、距离参数
	dbPOINT robotpt;//定义并赋值小车位置坐标信息
	robotpt.x=robot->x;
	robotpt.y=robot->y;
	maxe = 7;
	anglerb2ball = Getpt2ptAngle(robotpt,ball);//求两点所连直线与x轴正方向夹角，（以robotpt为原点）
	dist6 = distRobot2Pt(*robot,ball);//求出球和小车的距离
	angle7 = cn_AngleTrim2PI(robot->theta);//trim theta to between 0 and 2pi
	angle8 = cn_AngleTrim2PI(angle7 - anglerb2ball);//trim theta to between 0 and 2pi
	if(angle8>Pi)
		angle8 = 2*Pi  -  angle8;
	if(angle8>Pi/2)	
		angle8 = Pi - angle8;
	distE = fabs(dist6*sin(angle8));

	int hitwall=0;
	double bvangle;
	bvangle=cn_AngleTrim2PI(ballCharacter.angle);//球与左下角原点连线与x轴正方向夹角角度
	dbPOINT fball;
	fball.x=ballCharacter.velocity*cos(bvangle)*yanchi+ball.x;//预测球位置
	fball.y=ballCharacter.velocity*sin(bvangle)*yanchi+ball.y;
	dbPOINT realdirectionpt;     //定义点
	realdirectionpt=directionpt;//directionpt，是目标点的坐标位置信息
	dbPOINT cs_tempt,cs_pt1,cs_pt2,cs_pt;//定义点
	CIRCLEFORMULATION cs_circle1;//定义圆的信息（圆心坐标及半径）
	LINEFORMULATION line_b2d,line_b2c;//定义直线（实际定义的是直线一般式的系数a,b,c）
	StdLineForm(fball,directionpt,&line_b2d);//已知预测球位置点和目标点，求出两点所确定的直线line_b2d（一般式三系数）
	
	double shoottime;
	int robotno=0;
	///确定车号，确定与传来的小车位置信息一致的小车车号
	if(Robot[1].x==robot->x&&Robot[1].y==robot->y)
	{
		robotno=1;
	}
	if(Robot[2].x==robot->x&&Robot[2].y==robot->y)
	{
		robotno=2;
	}
	if(Robot[3].x==robot->x&&Robot[3].y==robot->y)
	{
		robotno=3;
	}
	if(Robot[4].x==robot->x&&Robot[4].y==robot->y)
	{
		robotno=4;
	}
	/////确定车到球的时间
	shoottime=GetCharPerformance(robotno,*robot,ball,directionpt);
	if(ballCharacter.velocity>0.2)
	{
		if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)//back
		{
			shoottime=shoottime*(1+ballCharacter.velocity);
		}
		else
		{
			shoottime=shoottime*0.8;
		}
	}
	/////	
	fball.x=ballCharacter.velocity*cos(bvangle)*shoottime+ball.x+ballCharacter.velocity*cos(bvangle)*yanchi;//预测球位置
	fball.y=ballCharacter.velocity*sin(bvangle)*shoottime+ball.y+ballCharacter.velocity*sin(bvangle)*yanchi;
	if(ballCharacter.velocity>0.2)
	{
		if(fball.y>165&&ball.x>35&&ball.x<185)
		{
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y-8;
			if(distRobot2Pt(*robot,ball)>=20)//车到点的距离
			{
				pt.y=ball.y-10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);//已知两点，求出两点所确定的直线
			hitwall=1;
		}
		if(fball.y<15&&ball.x>35&&ball.x<185)
		{
			
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y+8;
			if(distRobot2Pt(*robot,ball)>=20)//车到点的距离
			{
				pt.y=ball.y+10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);//已知两点，求出两点所确定的直线
			hitwall=1;
		}
	}
	else
	{
		if(ball.y>165&&ball.x>35&&ball.x<185)
		{
		
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y-8;
			if(distRobot2Pt(*robot,ball)>=20)//车到点的距离
			{
				pt.y=ball.y-10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);//已知两点，求出两点所确定的直线
			hitwall=1;
		}
		if(ball.y<15&&ball.x>35&&ball.x<185)
		{
			dbPOINT pt;
			pt.x=ball.x;
			pt.y=ball.y+8;
			if(distRobot2Pt(*robot,ball)>=20)//车到点的距离
			{
				pt.y=ball.y+10;
			}
			directionpt.x=223;
			directionpt.y=pt.y;
			StdLineForm(pt,directionpt,&line_b2d);//已知两点，求出两点所确定的直线
			hitwall=1;
		}
	}
	////以上为选择directionpt坐标，若在边界则同时赋值撞墙标志
	///////////////////////////////////////////////////////////////////////////////////////////////////////
	fball.x=ball.x+ballCharacter.velocity*cos(bvangle)*yanchi;/////预测的球的位置
	fball.y=ball.y+ballCharacter.velocity*sin(bvangle)*yanchi;
	cn_PointPerpendLine(fball,&line_b2d,&line_b2c,&cs_tempt);//过一点作与直线垂直的直线方程和交点
	cs_circle1.x = fball.x;///预测的球的位置为圆心作圆
	cs_circle1.y = fball.y;
	double ball_vy;
	double ballangle1;
	ballangle1=ballCharacter.angle;
	ballangle1=cn_AngleTrim2PI(ballangle1);
	if (ballangle1>Pi)
	{
		ballangle1=ballangle1-2*Pi;
	}
	ballangle1=fabs(ballangle1);
	ball_vy=ballCharacter.velocity*sin(ballangle1);////球每帧变化的距离
	if (ball_vy<0.2)/////////////////////////////**************************************
	{
		cs_circle1.r =40;//12
		minrflag = 1;
	}
	if (ball_vy<0.6&&ball_vy>=0.2)
	{
		cs_circle1.r = 14;//14
		midrflag =1;
	}
	if (ball_vy>=0.6&&ball_vy<1)
	{
		cs_circle1.r = 16;//16
		maxrflag = 1;
	}
	if (ball_vy>=1)
	{
		cs_circle1.r = 18;//18
		maxrflag = 1;
	}
//////以上参数都需要调整cs_circle1.r           ballCharacter.velocity
/////////////////////////////////////////////////////////////
	cn_LineCircleCross(&line_b2c,&cs_circle1,&cs_pt1,&cs_pt2);//求直线和圆的交点，&cs_pt1,&cs_pt2则对应返回的交点，如果没有则返回-1，只有一个则返回0，有两个则返回1，
	dbPOINT cs_pt3;	
	//与圆的交点，令cs_pt1为上交点，cs_pt2为下交点
	if (cs_pt1.y<cs_pt2.y)
	{
		cs_pt3=cs_pt1;
		cs_pt1=cs_pt2;
		cs_pt2=cs_pt3;
	}
////////////////////////////////////////////////////////////////
	double theta,dx,dy,dx1,dy1;
	theta = atan2(ball.y-directionpt.y,ball.x-directionpt.x);//球与目标点连线与x轴正方向夹角
	theta = cn_AngleTrim2PI(theta);//trim theta to between 0 and 2pi
	///////转换坐标系,以球为原点，以目标点指向球的方向为y轴
	dx = robot->x-fball.x;
	dy = robot->y-fball.y;
	dx1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);//(矩阵转换，旋转)
	dy1 = -dx*sin(theta - Pi/2) + dy*cos(theta - Pi/2);
//////////////////////////////////////////////////////////////

	//一号区
	if(dy1<=0.57735*dx1&&dy1<=-0.57735*dx1) 
//	if(robot->x > 5+(-line_b2c.b*robot->y-line_b2c.c)/line_b2c.a)//)
	{
        double	angle1,pt1angle2,pt2angle2,result,ddist,pt1angle,pt2angle,angle2;
		dbPOINT rpt;
		int dist;
		int angleforpi,angle2forpi;
		angle2 = cn_AngleTrim2PI(robot->theta);
		rpt.x = robot->x;//小车位置坐标
		rpt.y = robot->y;
		pt1angle = Getpt2ptAngle(rpt,cs_pt1);//两点所连直线与x轴正方向夹角，（以rpt为原点）
		pt2angle = Getpt2ptAngle(rpt,cs_pt2);//两点所连直线与x轴正方向夹角，（以rpt为原点）
		pt1angle2 = pt1angle - angle2;//车的朝向与车和cs_pt1的连线，之间的夹角
		pt2angle2 = pt2angle - angle2;//车的朝向与车和cs_pt2的连线，之间的夹角
		pt1angle2 = cn_AngleTrim2PI(pt1angle2);
		pt2angle2 = cn_AngleTrim2PI(pt2angle2);
		
		if(pt1angle2>Pi)
			pt1angle2 = 2*Pi  -  pt1angle2;
		if(pt1angle2>Pi/2)
			pt1angle2 = Pi - pt1angle2;                                                                  
		if(pt2angle2>Pi)
			pt2angle2 = 2*Pi  -  pt2angle2;
		if(pt2angle2>Pi/2)
			pt2angle2 = Pi - pt2angle2;
        ddist = distRobot2Pt(*robot,ball);//车和球的距离
		dist = ddist;//车和球的距离
		///////////////////////////////////////////////////////////////
		int pt1score,pt2score;
		/////依据pt1angle2、pt2angle2、dist、ballCharacter.velocity（球速）的大小范围和球的运动方向，来进行情况划分。赋值给pt1score,pt2score不同的评分资料
		//pt1
		if(pt1angle2<Pi/18)//10
		{
            pt1score = charPerformancescore00[dist];
		}
		else if(pt1angle2<Pi/9)//20
		{
			pt1score = charPerformancescore010[dist];
		}
		else if(pt1angle2<Pi/6)//30
		{
            pt1score = charPerformancescore020[dist];
		}
		else if(pt1angle2<2*Pi/9)//40
		{
			pt1score = charPerformancescore030[dist];
		}
		else if(pt1angle2<5*Pi/18)//50
		{
			pt1score = charPerformancescore040[dist];
		}
		else if(pt1angle2<Pi/3)//60
		{
			pt1score = charPerformancescore050[dist];
		}
		else if(pt1angle2<7*Pi/18)//70
		{
			pt1score = charPerformancescore060[dist];
		}
		else if(pt1angle2<8*Pi/18)//80
		{
			pt1score = charPerformancescore070[dist];
		}
		else if(pt1angle2<Pi/2)//90
		{
			pt1score = charPerformancescore080[dist];
		}
		else
		{ 
			pt1score = charPerformancescore090[dist];
		}
		//pt2
		if(pt2angle2<Pi/18)//10
		{
            pt2score = charPerformancescore00[dist];
		}
		else if(pt2angle2<Pi/9)//20
		{
			pt2score = charPerformancescore010[dist];
		}
		else if(pt2angle2<Pi/6)//30
		{
            pt2score = charPerformancescore020[dist];
		}
		else if(pt2angle2<2*Pi/9)//40
		{
			pt2score = charPerformancescore030[dist];
		}
		else if(pt2angle2<5*Pi/18)//50
		{
			pt2score = charPerformancescore040[dist];
		}
		else if(pt2angle2<Pi/3)//60
		{
			pt2score = charPerformancescore050[dist];
		}
		else if(pt2angle2<7*Pi/18)//70
		{
			pt2score = charPerformancescore060[dist];
		}
		else if(pt2angle2<8*Pi/18)//80
		{
			pt2score = charPerformancescore070[dist];
		}
		else if(pt2angle2<Pi/2)//90
		{
			pt2score = charPerformancescore080[dist];
		}
		else
		{ 
			pt2score = charPerformancescore090[dist];
		}
		if(dist<15)/////车球距离
		{
			if(dist<8)
			{
				pt1score=0;
				pt2score=0;
			}
			else
			{
				pt1score=pt1score+(15-dist);
				pt2score=pt2score+(15-dist);
				pt1score=pt1score*(dist-8)/7;
				pt2score=pt2score*(dist-8)/7;
			}
		}
		if(ballCharacter.velocity>0.2)
		{
             if(oldBallPt[0].x > oldBallPt[3].x && oldBallPt[3].x > oldBallPt[6].x)//back
			 {
				 pt1score=pt1score*(1+ballCharacter.velocity);
				 pt2score=pt2score*(1+ballCharacter.velocity);
			 }
			 else
			 {
				 pt1score=pt1score*0.8;
				 pt2score=pt2score*0.8;
			 }
		}
////////////////////////////////////////////////////////////		
		dbPOINT fpt1ball,fpt2ball;
		fpt1ball.x = ballCharacter.velocity*cos(bvangle)*pt1score+ball.x;//预测球跑的位置（上）
		fpt1ball.y = ballCharacter.velocity*sin(bvangle)*pt1score+ball.y;//预测球跑的位置
		fpt2ball.x = ballCharacter.velocity*cos(bvangle)*pt2score+ball.x;//预测球跑的位置（下）
		fpt2ball.y = ballCharacter.velocity*sin(bvangle)*pt2score+ball.y;//预测球跑的位置
		LINEFORMULATION pt1b2d,pt2b2d,pt1b2c,pt2b2c;
		StdLineForm(fpt1ball,directionpt,&pt1b2d);//已知两点，求出两点所确定的直线
		StdLineForm(fpt2ball,directionpt,&pt2b2d);//已知两点，求出两点所确定的直线
		dbPOINT cpt;
		cn_PointPerpendLine(fpt1ball,&pt1b2d,&pt1b2c,&cpt);//过一点求得垂直于一条直线的方程和交点
		cn_PointPerpendLine(fpt2ball,&pt2b2d,&pt2b2c,&cpt);//过一点求得垂直于一条直线的方程和交点
		CIRCLEFORMULATION fcirclept1,fcirclept2;
		fcirclept1.x=fpt1ball.x;
		fcirclept1.y=fpt1ball.y;
		fcirclept1.r=cs_circle1.r;//25260行前后：预测球为中心，以参数ball_vy（球每帧变化的距离）为判定标准调整出来的半径cs_circle1.r
		//////跑上交点的预测圆
		fcirclept2.x=fpt2ball.x;
		fcirclept2.y=fpt2ball.y;
		fcirclept2.r=cs_circle1.r;
		//////跑下交点的预测圆

		dbPOINT ffpt1pt1,ffpt1pt2,ffpt1pt3,ffpt2pt1,ffpt2pt2,ffpt2pt3,fpt1,fpt2;
		cn_LineCircleCross(&pt1b2c,&fcirclept1,&ffpt1pt1,&ffpt1pt2);//求直线和圆的交点，ffpt1pt1, ffpt1pt2这两个点则对应返回的交点（如果没有则返回-1，只有一个则返回0，有两个则返回1）
		///将上交点放入ffpt1pt1
		if (ffpt1pt1.y<ffpt1pt2.y)
		{
			ffpt1pt3=ffpt1pt1;
			ffpt1pt1=ffpt1pt2;
			ffpt1pt2=ffpt1pt3;
		}
		if(cs_pt1.y>cs_pt2.y&&ffpt1pt1.y>ffpt1pt2.y)
		{
			fpt1=ffpt1pt1;//上交点
		}
		else if(cs_pt1.y<cs_pt2.y&&ffpt1pt1.y<ffpt1pt2.y)
		{
			fpt1=ffpt1pt1;
		}
		else
		{
            fpt1=ffpt1pt2;
		}
		
		cn_LineCircleCross(&pt2b2c,&fcirclept2,&ffpt2pt1,&ffpt2pt2);
		if (ffpt2pt1.y<ffpt2pt2.y)
		{
			ffpt2pt3=ffpt2pt1;
			ffpt2pt1=ffpt2pt2;
			ffpt2pt2=ffpt2pt3;
		}
		if(cs_pt1.y>cs_pt2.y&&ffpt2pt1.y>ffpt2pt2.y)
		{
			fpt2=ffpt2pt2;
		}
		else if(cs_pt1.y<cs_pt2.y&&ffpt2pt1.y<ffpt2pt2.y)
		{
			fpt2=ffpt2pt2;
		}
		else
		{
			fpt2=ffpt2pt1;
		}
//////////////////////////////////////////得到预测的跑点

///////////////////////////////////////////////////////////////////////		
		int notcspt1,notcspt2,allout;
		notcspt1=0;
		notcspt2=0;
		allout=0;
		if(fpt1.y>165||fpt1.y<15)//接近上下边界
		{
			notcspt1=1;
		}
		if(fpt2.y>165||fpt2.y<15)//上下边界以内
		{
			notcspt2=1;
		}
		if(cs_pt1.y>165||cs_pt1.y<15)
		{
			notcspt1=1;
		}
		if(cs_pt2.y>165||cs_pt2.y<15)
		{
			notcspt2=1;
		}
		if(notcspt1==1&&notcspt2==1)
		{
			allout=1;
		}

//////判断1，2跑点是否合格
//////////////////////////////////////////////////////////
		double V2=10;
		/////当球高速向边界线移动时需要增加余量
        if(fabs(ballCharacter.velocity)>0.4&&(notcspt1==1||notcspt2==1)&&ball.y<=150&&ball.y>=30)
		{
             if(allout==1)
			 {
                  double distfpt1,distfpt2;
				  if(down==-1)//球向上运动
				  {
					  distfpt1=cs_pt1.y-165;
				  }
				  else//球向下运动
				  {
					  distfpt1=15-cs_pt1.y;
				  }
				  if(down==-1)//球向上运动
				  {
					  distfpt2=cs_pt2.y-165;
				  }
				  else//球向下运动
				  {
					  distfpt2=15-cs_pt2.y;
				  }
				  
				  if(distfpt1<=distfpt2)//////////////设置(最低?)速度(最终限制速度？)
				  {
					    if (distRobot2Pt(*robot,cs_pt1)>50)
						{
							minspeed=100;//车和跑点距离较大时，设置较高的(最低?)速度(最终限制速度？)
						}
						if (distRobot2Pt(*robot,cs_pt1)<=50)//车和跑点距离不太大时
						{
							if (distE>maxe||distRobot2Pt(*robot,cs_pt1)>=10)//distE是球到小车朝向直线的垂直距离  //maxe是(=7)
							{
								if (distRobot2Pt(*robot,cs_pt1)>=30)
								{
										minspeed=90;
								}
								else
								{
									minspeed=65+distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
									if (minspeed>=90)
									{
										minspeed=90;
									}
									if(minspeed<80)
									{
										minspeed=80;
									}
								}
							}
							else
							{
								minspeed=distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
							}
						}
					  ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);//(最低?)速度(最终限制速度？)设置完成后，执行跑点函数
					  cs_pt.x=cs_pt1.x;
					  cs_pt.y=cs_pt1.y;
				  }
				  else//(distfpt1>distfpt2)
				  { 
					  if (distRobot2Pt(*robot,cs_pt2)>50)
						{
							minspeed=100;
						}
						if (distRobot2Pt(*robot,cs_pt2)<=50)
						{
							if (distE>maxe||distRobot2Pt(*robot,cs_pt2)>=10)
							{
								if (distRobot2Pt(*robot,cs_pt2)>=30)
								{
										minspeed=90;
								}
								else
								{
									minspeed=65+distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
									if (minspeed>=90)
									{
										minspeed=90;
									}
									if(minspeed<80)
									{
										minspeed=80;

									}
								}
							}
							else
							{
							
								minspeed=distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
							}
						}
					ToPositionPDchampionnew(robot,cs_pt2,minspeed*v_xishu,pSpeed);
					  cs_pt.x=cs_pt2.x;
					  cs_pt.y=cs_pt2.y;
				  }
			 }
			 else//(allout != 1)
			 {
				 if(notcspt1==1)
				 {
					 if (distRobot2Pt(*robot,cs_pt2)>50)
					{
						minspeed=100;
					}
					if (distRobot2Pt(*robot,cs_pt2)<=50)
					{
						if (distE>maxe||distRobot2Pt(*robot,cs_pt2)>=10)
						{
							if (distRobot2Pt(*robot,cs_pt2)>=30)
							{
									minspeed=90;
							}
							else
							{
								minspeed=65+distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
								if (minspeed>=90)
								{
									minspeed=90;
								}
								if(minspeed<80)
								{
									minspeed=80;
								}
							}
						}
						else
						{
							minspeed=distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
						}
					}  
				   ToPositionPDchampionnew(robot,cs_pt2,minspeed*v_xishu,pSpeed);			 
				   cs_pt.x=cs_pt2.x;
				   cs_pt.y=cs_pt2.y;
				 }
				 if(notcspt2==1)
				 {
					 if (distRobot2Pt(*robot,cs_pt1)>50)
						{
							minspeed=100;
						}
						if (distRobot2Pt(*robot,cs_pt1)<=50)
						{
							if (distE>maxe||distRobot2Pt(*robot,cs_pt1)>=10)
							{
								if (distRobot2Pt(*robot,cs_pt1)>=30)
								{
										minspeed=90;
								}
								else
								{
									minspeed=65+distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
									if (minspeed>=90)
									{
										minspeed=90;
									}
									if(minspeed<80)
									{
										minspeed=80;
									}
								}
							}
							else
							{
								minspeed=distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
							}
						}
					ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);	 
					cs_pt.x=cs_pt1.x;
					cs_pt.y=cs_pt1.y;
				 }
			 }
		}
/////////////////////////////////////////////////////////////////////////////
		else//正常模式
		{
			notcspt1=0;
			notcspt2=0;
			allout=0;
            if(cs_pt1.y>165||cs_pt1.y<15)
			{
				notcspt1=1;
			}
			if(cs_pt2.y>165||cs_pt2.y<15)
			{
				notcspt2=1;
			}
			if(notcspt1==1&&notcspt2==1)
			{
				allout=1;
			}
			if(allout==1)//所有跑点均不合格
			{
				double distcspt1,distcspt2;
				if(cs_pt1.y>90)
				{
					distcspt1=fpt1.y-165;
				}
				else
				{
					distcspt1=15-fpt1.y;
				}
				if(cs_pt2.y>90)
				{
					distcspt2=fpt2.y-165;
				}
				else
				{
					distcspt2=15-fpt2.y;
				}
				if(distcspt1<distcspt2)
				{
					if (distRobot2Pt(*robot,cs_pt1)>50)
					{
						minspeed=100;//110
					}
					if (distRobot2Pt(*robot,cs_pt1)<=50)
					{
						if (distE>maxe||distRobot2Pt(*robot,cs_pt1)>=10)
						{
							if (distRobot2Pt(*robot,cs_pt1)>=30)
							{
									minspeed=90;
							}
							else
							{
								minspeed=65+distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
								if (minspeed>=90)
									{
										minspeed=90;
									}
									if(minspeed<80)
									{
										minspeed=80;
									}
							}
						}
						else
						{
							minspeed=distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
						}
					}	
					ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);	  
					cs_pt.x=cs_pt1.x;
					cs_pt.y=cs_pt1.y;
				}
				else
				{
					if (distRobot2Pt(*robot,cs_pt2)>50)
					{
						minspeed=100;
					}
					if (distRobot2Pt(*robot,cs_pt2)<=50)
					{
						if (distE>maxe||distRobot2Pt(*robot,cs_pt2)>=10)
						{
							if (distRobot2Pt(*robot,cs_pt2)>=30)
							{
									minspeed=90;
							}
							else
							{
								minspeed=65+distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
									if (minspeed>=90)
									{
										minspeed=90;
									}
									if(minspeed<80)
									{
										minspeed=80;

									}
							}
						}
						else
						{
							minspeed=distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
						}
					}
				    ToPositionPDchampionnew(robot,cs_pt2,minspeed*v_xishu,pSpeed);	  
					cs_pt.x=cs_pt2.x;
					cs_pt.y=cs_pt2.y;
				}
			}
			else//不是所有跑点不合格(allout!=1)
			{
				if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)//直线下
				{
					if(cs_pt1.y<cs_pt2.y)
					{
						if(notcspt1==1)
						{
							if (distRobot2Pt(*robot,cs_pt2)>50)
							{
								minspeed=100;
							}
							if (distRobot2Pt(*robot,cs_pt2)<=50)
							{
								if (distE>maxe||distRobot2Pt(*robot,cs_pt2)>=10)
								{
									if (distRobot2Pt(*robot,cs_pt2)>=30)
									{
											minspeed=90;
									}
									else
									{
										minspeed=65+distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
											if (minspeed>=90)
											{
												minspeed=90;
											}
											if(minspeed<80)
											{
												minspeed=80;
											}
									}
								}
								else
								{
									minspeed=distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
								}
							}
						    ToPositionPDchampionnew(robot,cs_pt2,minspeed*v_xishu,pSpeed);
							cs_pt.x=cs_pt2.x;
							cs_pt.y=cs_pt2.y;
							
						}
						else
						{
							if (distRobot2Pt(*robot,cs_pt1)>50)
							{
								minspeed=100;
							}
							if (distRobot2Pt(*robot,cs_pt1)<=50)
							{
								if (distE>maxe||distRobot2Pt(*robot,cs_pt1)>=10)
								{
									if (distRobot2Pt(*robot,cs_pt1)>=30)
									{
											minspeed=90;
									}
									else
									{
										minspeed=65+distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
											if (minspeed>=90)
											{
												minspeed=90;
											}
											if(minspeed<80)
											{
												minspeed=80;
											}
									}
								}
								else
								{
									minspeed=distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
								}
							}
							ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);  
							cs_pt.x=cs_pt1.x;
						    cs_pt.y=cs_pt1.y;
						}
					}
					else //cs-pt1在上方，车在下方
					{
						if(notcspt2==1)
						{
							if (distRobot2Pt(*robot,cs_pt1)>50)
							{
								minspeed=100;
							}
							if (distRobot2Pt(*robot,cs_pt1)<=50)
							{
								if (distE>maxe||distRobot2Pt(*robot,cs_pt1)>=10)
								{
									if (distRobot2Pt(*robot,cs_pt1)>=30)
									{
											minspeed=90;
									}
									else
									{
										minspeed=65+distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
											if (minspeed>=90)
											{
												minspeed=90;
											}
											if(minspeed<80)
											{
												minspeed=80;

											}
									}
								
								}
								else
								{
									minspeed=distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
								}
							}	
						  ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);
							cs_pt.x=cs_pt1.x;
							cs_pt.y=cs_pt1.y;

						}
						else
						{
							if (distRobot2Pt(*robot,cs_pt2)>50)
							{
								minspeed=100;
							}
							if (distRobot2Pt(*robot,cs_pt2)<=50)
							{
								if (distE>maxe||distRobot2Pt(*robot,cs_pt2)>=10)
								{
									if (distRobot2Pt(*robot,cs_pt2)>=30)
									{
											minspeed=90;
									}
									else
									{
										minspeed=65+distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
											if (minspeed>=90)
											{
												minspeed=90;
											}
											if(minspeed<80)
											{
												minspeed=80;

											}
									}
								
								}
								else
								{
									minspeed=distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
								}
							}
						
						 ToPositionPDchampionnew(robot,cs_pt2,minspeed*v_xishu,pSpeed);
							
							cs_pt.x=cs_pt2.x;
							cs_pt.y=cs_pt2.y;
						}
						
					}
					
				/*	if (ballCharacter.velocity>0.4&&down==-1&&notcspt1==0&&dist>30)
					{
						ToPositionPDchampionnew(robot,cs_pt1,minspeed,pSpeed);
							
							cs_pt.x=cs_pt1.x;
							cs_pt.y=cs_pt1.y;

					}*/
					
				}
				else//直线上
				{
					if(cs_pt1.y > cs_pt2.y)
					{
						if(notcspt1==1)
						{
							if (distRobot2Pt(*robot,cs_pt2)>50)
							{
								minspeed=100;
							}
							if (distRobot2Pt(*robot,cs_pt2)<=50)
							{
								if (distE>maxe||distRobot2Pt(*robot,cs_pt2)>=10)
								{
									if (distRobot2Pt(*robot,cs_pt2)>=30)
									{
											minspeed=100;
									}
									else
									{
										minspeed=65+distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
											if (minspeed>=90)
											{
												minspeed=90;
											}
											if(minspeed<80)
											{
												minspeed=80;

											}
									}
								
								}
								else
								{
								
									minspeed=distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
								}
							}
									
							ToPositionPDchampionnew(robot,cs_pt2,minspeed*v_xishu,pSpeed);
							 cs_pt.x=cs_pt2.x;
							 cs_pt.y=cs_pt2.y;
						}
						else
						{
							if (distRobot2Pt(*robot,cs_pt1)>50)
							{
								minspeed=100;
							}
							if (distRobot2Pt(*robot,cs_pt1)<=50)
							{
								if (distE>maxe||distRobot2Pt(*robot,cs_pt1)>=10)
								{
									if (distRobot2Pt(*robot,cs_pt1)>=30)
									{
											minspeed=90;
									}
									else
									{
										minspeed=65+distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
											if (minspeed>=90)
											{
												minspeed=90;
											}
											if(minspeed<80)
											{
												minspeed=80;

											}
									}
								
								}
								else
								{
								
									minspeed=distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
								}
							}							
							ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);
							cs_pt.x=cs_pt1.x;
							cs_pt.y=cs_pt1.y;
						}
						
					}
					else
					{
						if(notcspt2==1)
						{	
							ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);
							cs_pt.x=cs_pt1.x;
							cs_pt.y=cs_pt1.y;
						}
						else
						{
							if (distRobot2Pt(*robot,cs_pt2)>50)
							{
								minspeed=100;
							}
							if (distRobot2Pt(*robot,cs_pt2)<=50)
							{
								if (distE>maxe||distRobot2Pt(*robot,cs_pt2)>=10)
								{
									if (distRobot2Pt(*robot,cs_pt2)>=30)
									{
											minspeed=90;
									}
									else
									{
										minspeed=65+distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
											if (minspeed>=90)
											{
												minspeed=90;
											}
											if(minspeed<80)
											{
												minspeed=80;
											}
									}
								
								}
								else
								{
								
									minspeed=distRobot2Pt(*robot,cs_pt2)+qiusubi*ballCharacter.velocity;
								}
							}
							
							ToPositionPDchampionnew(robot,cs_pt2,minspeed*v_xishu,pSpeed);
							cs_pt.x=cs_pt2.x;
							cs_pt.y=cs_pt2.y;
						}						
					}
				/*	if (ballCharacter.velocity>0.4&&down==1&&notcspt2==0&&dist>30)
					{
						ToPositionPDchampionnew(robot,cs_pt2,minspeed,pSpeed);
							
							cs_pt.x=cs_pt2.x;
							cs_pt.y=cs_pt2.y;

					}*/
				}
			}	
		}
		//	   hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);	
			 onezonehitballfyp(robot,ball,pSpeed,cs_pt); 
	}
//////////////////////////////////////////////////////////////////
	//二号区
	else if(dy1<0.57735*dx1||dy1<-0.57735*dx1)	
	{	////当球距离车不是很近或球速很小时会执行外围跑点
		////若球速大于0.6且小车距离球很近时会执行newquickcurve
	
	//	pSpeed->LeftValue=pSpeed->RightValue=0;
	
		if(dy1<0||distRobot2Pt(*robot,fball)>15)
		{
			//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*yanchi+ball.x;
	        //fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*yanchi+ball.y;
			cs_circle1.x = fball.x;
			cs_circle1.y = fball.y;
	
			if (oldBallPt[6].x<oldBallPt[3].x&&oldBallPt[3].x<oldBallPt[0].x)
			{
				double ball_vx;
				double ballangle;
				ballangle=ballCharacter.angle;
				ballangle=cn_AngleTrim2PI(ballangle);
				if (ballangle>Pi)
				{
					ballangle=ballangle-2*Pi;
				}
				ballangle=fabs(ballangle);
				ballangle=Pi-ballangle;
				ball_vx=ballCharacter.velocity*cos(ballangle);
				if (ball_vx<=0.2)
				{
					cs_circle1.r=14;
				}
				if (ball_vx>0.2&&ball_vx<=0.6)
				{
					cs_circle1.r=20;
				}
				if (ball_vx>0.6&&ball_vx<=1.5)
				{
					cs_circle1.r=24;
				}
				if (ball_vx>1.5&&ball_vx<=2)
				{
					cs_circle1.r = 26;
				}
				if (ball_vx>2)
				{
					cs_circle1.r = 26;
				}
			}
		
			cn_LineCircleCross(&line_b2d,&cs_circle1,&cs_pt1,&cs_pt2);//求直线和圆的交点，cs_pt1, cs_pt2这两个点则对应要返回的交点。如果没有则返回-1，只有一个则返回0，有两个则返回1，
			//左边cs-pt1
			if (cs_pt1.x>cs_pt2.x)
			{
				cs_pt3=cs_pt1;
				cs_pt1=cs_pt2;
				cs_pt2=cs_pt3;
			}
			if (distRobot2Pt(*robot,cs_pt1)>50)
			{
				minspeed=100;
			}
			if (distRobot2Pt(*robot,cs_pt1)<=50)
			{
				
					if (distRobot2Pt(*robot,cs_pt1)>=30)
					{
							minspeed=80;
					}
					else
					{
						minspeed=20+0.3*distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
						if (minspeed<=65)
						{
							minspeed=65;
						}
						if (minspeed>=80)
						{
							minspeed=80;
						}
					}
			}
			ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);	
		}
		else //车在上半部分且距离很近
		{
			//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*yanchi+ball.x;
	        //fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*yanchi+ball.y;
			cs_circle1.x = fball.x;
			cs_circle1.y = fball.y;
			if (oldBallPt[6].x<oldBallPt[3].x&&oldBallPt[3].x<oldBallPt[0].x)//球向己方移动
			{
				double ball_vx;
				double ballangle;
				ballangle=ballCharacter.angle;
				ballangle=cn_AngleTrim2PI(ballangle);
				if (ballangle>Pi)
				{
					ballangle=ballangle-2*Pi;
				}
				ballangle=fabs(ballangle);
				ballangle=Pi-ballangle;
				ball_vx=ballCharacter.velocity*cos(ballangle);
				if (ball_vx<=0.2)
				{
					cs_circle1.r=11;
				}
				if (ball_vx>0.2&&ball_vx<=0.6)
				{
					cs_circle1.r=13;
				}
				if (ball_vx>0.6&&ball_vx<=1.5)
				{
					cs_circle1.r=18;
				}
				if (ball_vx>1.5&&ball_vx<=2)
				{
					cs_circle1.r = 20;
				}
				if (ball_vx>2)
				{
					cs_circle1.r = 21;
				}
			}
			cn_LineCircleCross(&line_b2d,&cs_circle1,&cs_pt1,&cs_pt2);//求直线和圆的交点，cs_pt1, cs_pt2这两个点则对应要返回的交点。如果没有则返回-1，只有一个则返回0，有两个则返回1，
			//左边cs-pt1
			if (cs_pt1.x>cs_pt2.x)
			{
				cs_pt3=cs_pt1;
				cs_pt1=cs_pt2;
				cs_pt2=cs_pt3;
			}
			if (distRobot2Pt(*robot,cs_pt1)>50)
			{
				minspeed=100;
			}
			if (distRobot2Pt(*robot,cs_pt1)<=50)
			{
			
					if (distRobot2Pt(*robot,cs_pt1)>=30)
					{
							minspeed=80;
					}
					else
					{
						minspeed=20+0.3*distRobot2Pt(*robot,cs_pt1)+qiusubi*ballCharacter.velocity;
						if (minspeed<=65)
						{
							minspeed=65;
						}
						if (minspeed>=80)
						{
							minspeed=80;
						}
					}
			}
			//ToPositionPD(robot,cs_pt1,85,15+qiusubi*ballCharacter.velocity,pSpeed);	//100
			ToPositionPDchampionnew(robot,cs_pt1,minspeed*v_xishu,pSpeed);	
		}
        New_QuickCurve(robot,ball,pSpeed); 
//		    hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);
		New_EndProcess(1,robot,realdirectionpt,ball,pSpeed); 
	}
///////////////////////////////////////////////////////////////////////
	//三号区
	else
	{
		dbPOINT cs_robot;
		cs_robot.x = robot->x;
		cs_robot.y = robot->y;
        fball.x=ball.x;
		fball.y=ball.y;
		dbPOINT midpt,cs_tempt;
		LINEFORMULATION line1,line2;
		midpt.x=(cs_robot.x+ball.x)/2;
		midpt.y=(cs_robot.y+ball.y)/2;
		StdLineForm(ball,cs_robot,&line1);
        cn_PointPerpendLine(midpt,&line1,&line2,&cs_tempt);
        StdLineForm(ball,directionpt,&line1);
        cn_2LinesCrossPoint(&line1,&line2,&cs_tempt);
		cs_tempt.x=(cs_tempt.x+ball.x)/2;
        cs_tempt.y=(cs_tempt.y+ball.y)/2;
         
		if(ballCharacter.velocity>0.4)
		{
			if(cn_2PointsDist(fball,cs_robot)>60)
			{
				if(oldBallPt[0].x<oldBallPt[3].x&&oldBallPt[3].x<oldBallPt[6].x)
				{
					double v,d;
					d=cn_2PointsDist(fball,cs_robot);
					v=0.576*(d-60)+95;
					if(v>=120)
					{
						v=120;
					}
					ToPositionPDlimit(robot,cs_tempt,v*v_xishu,(20+qiusubi*ballCharacter.velocity)*v_xishu,pSpeed);
				}
				else
					ToPositionPDlimit(robot,cs_tempt,88*v_xishu,(20+qiusubi*ballCharacter.velocity)*v_xishu,pSpeed);
			}
			else
			{
				if(hitwall==1)
				{
                     hitwallCS_CurveShoot(IfEndprocess,robot,ball,fball,directionpt,realdirectionpt,pSpeed,hitwall);
				}
				else
				{
                     CS_CurveShootfball(IfEndprocess,robot,ball,fball,directionpt,pSpeed,hitwall);
				}				
			}
		}
        else
		{
            if(cn_2PointsDist(fball,cs_robot)>60)
			{
				if(oldBallPt[0].x<oldBallPt[3].x&&oldBallPt[3].x<oldBallPt[6].x)
				{
					double v,d;
					d=cn_2PointsDist(fball,cs_robot);
					v=0.576*(d-60)+95;
					if(v>=120)
					{
						v=120;
					}
					ToPositionPDlimit(robot,cs_tempt,v*v_xishu,(20+qiusubi*ballCharacter.velocity)*v_xishu,pSpeed);
				}
				else
					ToPositionPDlimit(robot,cs_tempt,88*v_xishu,(20+qiusubi*ballCharacter.velocity)*v_xishu,pSpeed);
			}
			else
			{
				if(hitwall==1)
				{
                     hitwallCS_CurveShoot(IfEndprocess,robot,ball,fball,directionpt,realdirectionpt,pSpeed,hitwall);
				}
				else
				{
                     CS_CurveShootfball(IfEndprocess,robot,ball,fball,directionpt,pSpeed,hitwall);
				}				
			}
		}
	}
	return 1;
}


int CDecisionMakingx::CS_CurveShootfball(int IfEndprocess, dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT fball,
										 dbPOINT directionpt, dbLRWheelVelocity*pSpeed,int hitwall)
{
	dbPOINT	cs_robot,cs_middlePt,cs_circlePt,cs_tempt;//,cs_ball,cs_ball1,cs_ball2;
	double kp4new,vemax,samespeed;//k1,k2,
	double Angle_e,disiredAngle,robotangle;
    double dist;
	dist=distRobot2Pt(*robot,fball);
	double bangle;
	bangle=cn_AngleTrim2PI(ballCharacter.angle);
	if(dist<=35)
	{
		samespeed=68;
		//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*0.2+ball.x;
		//fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*0.2+ball.y;
	}
	else
	{
		samespeed=0.5*dist+50.5;
		//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*1+ball.x;
		//fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*1+ball.y;
	}
	samespeed=samespeed*v_xishu;
	
    kp4new = 15;//15
	vemax = 140;
	
	cs_robot.x = robot->x;
	cs_robot.y = robot->y;
	
	cs_middlePt.x = (cs_robot.x+ball.x)/2;
	cs_middlePt.y = (cs_robot.y+ball.y)/2;
	
	LINEFORMULATION  line_b2d,line_b2r,line_m2c;
	StdLineForm(ball,directionpt,&line_b2d);
	StdLineForm(ball,cs_robot,&line_b2r);
	
	cn_PointPerpendLine(cs_middlePt,&line_b2r,&line_m2c,&cs_tempt);
	cn_2LinesCrossPoint(&line_m2c,&line_b2d,&cs_circlePt);
	
	disiredAngle = atan2(cs_circlePt.y-robot->y,cs_circlePt.x-robot->x);
	
    double d1=distRobot2Pt(*robot,ball);
	double d2=fabs(d1*sin(robot->theta-cn_LineAngle(cs_robot,ball)));
	double angle_limit=0.2*Pi;
	double angle;
	angle=cn_AngleTrim2PI(robot->theta-cn_LineAngle(cs_robot,directionpt));
	if(angle>Pi)//(0~Pi)
		angle=Pi*2-angle;
	if(angle<angle_limit)
	{
	/*if(d1<15&&d2<4.5)
	disiredAngle=cn_LineAngle(cs_robot,ball);
		*/
		if(d1<12&&d2<3.5)//11,3.2
			disiredAngle=cn_LineAngle(cs_robot,directionpt);	
	}
	
	double speed_e,la,ka;
	la = 0.5*Pi;
    ka = samespeed;
	
	//////////////离球近时的限速////////////////////
	if(IfEndprocess>=0)
	{	
		///////////////////////////////////////////////////////////////////////////////
		if(distRobot2Pt(*robot,fball)<35)
		{		
            ka = ka*(distRobot2Pt(*robot,fball)/40)+10;
			ka=max(38,ka);//最小35
		}
		else
		{
			ka=samespeed;
		}
		if(ka<ballCharacter.velocity*qiusubi+10 && distRobot2Pt(*robot,fball)<10)
		{
			ka=ballCharacter.velocity *qiusubi+10;
			ka=min(38,ka);//最大35   限制车接近球时的速度，防止因车速太大将球撞开
		}
	}
		
	///////////////////加上对球运动方向的预测///////////////////////////////
    if(ballCharacter.velocity>0.1)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
		
		double k1,k2;
		k1 = ballCharacter.velocity*25*cos(d_BallVelAngle)+ka*cos(disiredAngle);//24
		k2 = ballCharacter.velocity*25*sin(d_BallVelAngle)+ka*sin(disiredAngle);
		disiredAngle = atan2(k2,k1);
		disiredAngle = cn_AngleTrim2PI(disiredAngle);//新目标角度

        ka=sqrt(k1*k1+k2*k2);
		if(ka>72) 
			ka = 72;
	}
	
	////////////////////////////////////////////////////////////////////////////////
	
	robotangle = cn_AngleTrim2PI(robot->theta);
	//计算角度偏差
	Angle_e = robotangle-disiredAngle;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	
	//计算左右轮速度差并计算出左右轮速度
    
    if(Angle_e <= Pi/2)
	{
        if(fabs(Angle_e)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(Angle_e);
			kp4new=max(10,kp4new);//10~15
		}
	}
	else if(Angle_e <= Pi)
	{
		if(fabs(Pi-Angle_e)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(Pi-Angle_e);
			kp4new=max(10,kp4new);
		}
		
	}
    else if(Angle_e<3*Pi/2)
	{
        if(fabs(Angle_e-Pi)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(Angle_e-Pi);
			kp4new=max(10,kp4new);
		}
	}
    else
	{
        if(fabs(2*Pi-Angle_e)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(2*Pi-Angle_e);
			kp4new=max(10,kp4new);
		}
	}
	
	//赋左右轮速
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		if(fabs(Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e))/la;
		//防止打滑
		if(samespeed*speed_e/2>vx)
		{
			speed_e=(vx/samespeed)*2;
		}
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}

	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		if(fabs(Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Pi-Angle_e))/la;
        if(samespeed*speed_e/2>vx)
		{
			speed_e=(vx/samespeed)*2;
		}
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}

	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		if(fabs(Angle_e - Pi)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e - Pi))/la;
        if(samespeed*speed_e/2>vx)
		{
			speed_e=(vx/samespeed)*2;
		}
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}

	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		if(fabs(2*Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(2*Pi - Angle_e))/la;
        if(samespeed*speed_e/2>vx)
		{
			speed_e=(vx/samespeed)*2;
		}
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	//直接射门
	//   hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);
	New_QuickCurve(robot,ball,pSpeed);
	if(IfEndprocess!=0)
	{		
		New_EndProcess(IfEndprocess,robot,directionpt,ball,pSpeed);
	}
	return 1;
}
int CDecisionMakingx::CS_CurveShoot(int	IfEndprocess, dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT	directionpt, double	samespeed, dbLRWheelVelocity	*pSpeed)
{
	dbPOINT	cs_robot{ 0, 0 }, cs_middlePt{ 0, 0 }, cs_circlePt{0, 0}/*,cs_tempt*/;//,cs_ball,cs_ball1,cs_ball2;
	double kp4new,vemax;//k1,k2,
	double Angle_e,disiredAngle,robotangle;
    double dist;
	dist=distRobot2Pt(*robot,ball);
	if(dist<=20)
	{
		samespeed=68;
	}
	else
	{
		samespeed=0.5*dist+58;
	}
	
	
    kp4new = 15.0;//
	vemax = 140;
	
	
	cs_robot.x = robot->x;
	cs_robot.y = robot->y;
	
	cs_middlePt.x = (cs_robot.x+ball.x)/2;
	cs_middlePt.y = (cs_robot.y+ball.y)/2;
	
	LINEFORMULATION  line_b2d,line_b2r,line_m2c;
	StdLineForm(ball,directionpt,&line_b2d);
	StdLineForm(ball,cs_robot,&line_b2r);
	
	//cn_PointPerpendLine(cs_middlePt,&line_b2r,&line_m2c,&cs_tempt);
	//cn_2LinesCrossPoint(&line_m2c,&line_b2d,&cs_circlePt);
    double angle,angle1,angle2,angle3;
	angle = Getpt2ptAngle(ball,directionpt);
	angle1 = Getpt2ptAngle(cs_robot,ball);
	angle = angle - angle1;
    angle = cn_AngleTrim2PI(angle);
    if(angle>Pi)
	{
		angle = 2*Pi - angle;
	}
	angle2 = angle - Pi/9;
	//if(fabs(angle2)>Pi/18)
	if(angle2>0)
	{
		if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)//直线下
		{
			angle3 = angle1 + angle2;
		}
		else
		{
			angle3 = angle1 - angle2;
		}
		StdLineForm(cs_robot,angle3,&line_m2c);
		cn_2LinesCrossPoint(&line_m2c,&line_b2d,&cs_circlePt);
		disiredAngle = atan2(cs_circlePt.y-robot->y,cs_circlePt.x-robot->x);
	}
	else
	{
		disiredAngle=cn_LineAngle(cs_robot,directionpt);
	}
	
	
	double speed_e,la,ka;
	la = 0.5*Pi;
    ka = samespeed;
	
	//////////////离球近时的限速////////////////////
	if(IfEndprocess>=0)
	{
		double cs_x1,cs_y1,cs_x2,cs_y2,af_b2c,af_r2c,delta;
		cs_x1 = ball.x-cs_circlePt.x;
		cs_y1 = ball.y-cs_circlePt.y;
		cs_x2 = cs_robot.x-cs_circlePt.x;
		cs_y2 = cs_robot.y-cs_circlePt.y;
		af_b2c = atan2(cs_x1,cs_y1);
		af_b2c = cn_AngleTrim2PI(af_b2c);
		af_r2c = atan2(cs_x2,cs_y2);
		af_r2c = cn_AngleTrim2PI(af_r2c);
		
		if(cs_circlePt.y>ball.y)
			delta = af_b2c - af_r2c;
		else
			delta = af_r2c - af_b2c;
		
		
		///////////////////////////////////////////////////////////////////////////////
		if(distRobot2Pt(*robot,ball)<35)//
		{
			
            ka = ka*(distRobot2Pt(*robot,ball)/40)+10;
			
		}
		else
		{
			ka=samespeed;
		}
		
		if(ka<ballCharacter.velocity*qiusubi+12&&distRobot2Pt(*robot,ball)<10)
			//if(ka<ballCharacter.velocity*qiusubi+5)
			ka=ballCharacter.velocity*qiusubi+12;
		
	}
	
	//////////////////////////////////////////////////////////////////////
	
	///////////////////加上对球运动方向的预测///////////////////////////////
    if(ballCharacter.velocity>0.1)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
		
		double k1,k2;
		k1 = ballCharacter.velocity*qiusubi*cos(d_BallVelAngle)+ka*cos(disiredAngle);//24
		k2 = ballCharacter.velocity*qiusubi*sin(d_BallVelAngle)+ka*sin(disiredAngle);
		disiredAngle = atan2(k2,k1);
		
		disiredAngle = cn_AngleTrim2PI(disiredAngle);//新目标角度
		
		
        ka=sqrt(k1*k1+k2*k2);
		if(ka>140) 
			ka = 140;
	}
	////////////////////////////////////////////////////////////////////////////////
	
	robotangle = cn_AngleTrim2PI(robot->theta);
	//计算角度偏差
	Angle_e = robotangle-disiredAngle;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	//计算左右轮速度差并计算出左右轮速度
    
	
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		if(fabs(Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e))/la;
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		if(fabs(Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Pi-Angle_e))/la;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		if(fabs(Angle_e - Pi)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e - Pi))/la;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		if(fabs(2*Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(2*Pi - Angle_e))/la;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	//直接射门
	//   hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);
	New_QuickCurve(robot,ball,pSpeed);
	if(IfEndprocess!=0)
	{
		
		New_EndProcess(IfEndprocess,robot,directionpt,ball,pSpeed);
	}
	
	return 1;
}
int CDecisionMakingx::CS_ToPositionNew2(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed)
{  
	
	//球与球门的连线为x的正方向
    double theta,dx,dy,dx1,dy1;
	dbPOINT Robot;
	theta = atan2(ball.y-directionpt.y,ball.x-directionpt.x);
	theta = cn_AngleTrim2PI(theta);
	dx = robot->x-ball.x;
	dy = robot->y-ball.y;
	dy1 = dx*cos(theta-Pi/2) + dy*sin(theta-Pi/2);
	dx1 = dx*sin(theta-Pi/2) - dy*cos(theta-Pi/2);
    Robot.x=dx1;
	Robot.y=dy1;
	//求所跑圆的圆心
    CIRCLEFORMULATION cs_circle1;
    dbPOINT cs_tempt,cs_pt1,cs_pt2,pt;
	LINEFORMULATION line_b2d,line_b2c,line_b2d_1,line_b2c_1,line_b2d_2,line_b2c_2;
    StdLineForm(ball,directionpt,&line_b2d);
    cn_PointPerpendLine(ball,&line_b2d,&line_b2c,&cs_tempt);
    double d=30;
    line_b2d_1.c=line_b2d.c+d*sqrt(line_b2d.a*line_b2d.a+line_b2d.b*line_b2d.b);
    line_b2d_2.c=line_b2d.c-d*sqrt(line_b2d.a*line_b2d.a+line_b2d.b*line_b2d.b);
    line_b2c_1.c=line_b2c.c+d*sqrt(line_b2c.a*line_b2c.a+line_b2c.b*line_b2c.b);
    line_b2c_2.c=line_b2c.c-d*sqrt(line_b2c.a*line_b2c.a+line_b2c.b*line_b2c.b);
	
	cs_circle1.x = ball.x;
	cs_circle1.y = ball.y;
	cs_circle1.r = 12;		
	cn_LineCircleCross(&line_b2c,&cs_circle1,&cs_pt1,&cs_pt2);   
    //求切点
	CIRCLEFORMULATION cs_circle2;			//所跑圆
	CIRCLEFORMULATION cs_circle3;			//辅助圆
    dbPOINT temptargetPt1,temptargetPt2,cs_robot,temptargetPt;
    cs_robot.x = robot->x;
	cs_robot.y = robot->y;
	cs_circle3.x = robot->x;
	cs_circle3.y = robot->y;
    if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)
	{
		if(cs_pt1.y<cs_pt2.y)
			pt = cs_pt1;
		else 
			pt = cs_pt2;
	}
	else
	{
		if(cs_pt1.y > cs_pt2.y)
			pt = cs_pt1;
		else
			pt = cs_pt2;
	}
    cs_circle2.x = pt.x;
	cs_circle2.y = pt.y;
	cs_circle2.r = 12;
	cs_circle3.r = sqrt(cn_2PointsDist(pt,cs_robot)*cn_2PointsDist(pt,cs_robot)
		-cs_circle2.r*cs_circle2.r);
	cn_2CirclesCross(&cs_circle2,&cs_circle3,&temptargetPt1,&temptargetPt2);
    //确定目标点
    if(temptargetPt1.x<=temptargetPt2.x)
		temptargetPt=temptargetPt1;
	else
		temptargetPt=temptargetPt2;
	
    if((dx1>0&&dy1>0)||(dx1<0&&dy1<0))
	{
		
		if(fabs(dx1)<=12)
		{
			if(fabs(temptargetPt1.y)<=fabs(temptargetPt2.y))
				temptargetPt=temptargetPt2;
			else
				temptargetPt=temptargetPt1;
		}
		if((dx1>0&&dx1<30&&dy1<30&&dy1>0))
		{
			temptargetPt.x=pt.x+10;
			temptargetPt.y=pt.y;
		}
		if(dx1<0&&dx1>-35&&dy1>-35&&dy1<0)
			CS_CurveShoot(IfEndprocess,robot,ball,directionpt,samespeed,pSpeed);
	}
	else
	{
		if(fabs(dx1)<=12)
		{
			if(fabs(temptargetPt1.y)<=fabs(temptargetPt2.y))
				temptargetPt=temptargetPt1;
			else
				temptargetPt=temptargetPt2;
		}
		if((dx1>0&&dx1<30&&dy1>-30&&dy1<0))
		{
            temptargetPt.x=pt.x+10;
            temptargetPt.y=pt.y;
		}
		if(dx1<0&&dx1>-35&&dy1<35&&dy1>0)
			CS_CurveShoot(IfEndprocess,robot,ball,directionpt,samespeed,pSpeed);
	}
	//跑点
	if(distRobot2Pt(*robot,temptargetPt)>35)
	{
		ToPositionPD(robot,temptargetPt,75,15+qiusubi*ballCharacter.velocity,pSpeed);//90
		AvoidALLRobots(robot,temptargetPt,60,pSpeed);//80
	}
	else
	{
		ToPositionM(robot,temptargetPt,60,pSpeed);	
		if(distRobot2Pt(*robot,temptargetPt)>35)
			AvoidALLRobots(robot,temptargetPt,60,pSpeed);		//70
	}
    return 1;
}
/*********************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::CS_ToPositionN(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed)
{
	//--------------------------------------------------------
    if (samespeed >= 70)
	{
		samespeed=70;
	}
	//--------------------------------------------------------
	int vemax;
	vemax = 110;
	double dist;
	double Dx,Dy;
	double Anglerb2target;
	
	//计算机器人到目标点的角度
	Dx = directionpt.x - robot->x;
	Dy = directionpt.y - robot->y;
	dist = sqrt(Dx*Dx+Dy*Dy);
	
	if(distRobot2Pt(*robot,directionpt)<40)
		samespeed = 50*distRobot2Pt(*robot,directionpt)/40;
	
	double kp4new;
	
	kp4new = 10.0;
	
	
	//计算targetpt到directionpt的角度
	Anglerb2target = atan2(Dy ,Dx);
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
	
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 10;
	dbPOINT Robot,ORobot[11];
	
	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y-robot->y,directionpt.x-robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	for(int i=0;i<5;i++)
	{
		dx = OpponentRobot[i].x - robot->x;
		dy = OpponentRobot[i].y - robot->y;
		ORobot[i].x = dx*cos(trantheta - Pi/2) + dy*sin(trantheta - Pi/2);
		ORobot[i].y = -dx*sin(trantheta - Pi/2) + dy*cos(trantheta - Pi/2);
		if(ORobot[i].y>0 && ORobot[i].y<temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	//if(fabs(ORobot.x)<15&&ORobot.y>0&&sqrt(ORobot.x*ORobot.x+ORobot.y*ORobot.y)<35)
	if(k<5&&fabs(ORobot[k].x)<15&&ORobot[k].y>0&&ORobot[k].y<30)
	{
		disiredAngle = atan2(ORobot[k].x,-ORobot[k].y);
		//*	if(ORobot.x<0)
		//disiredAngle = atan(-40/((ORobot.x+15)*Pi*sin(ORobot.y*Pi/20)));
		//else 
		//disiredAngle = atan(40/((15-ORobot.x)*Pi*sin(ORobot.y*Pi/20)));
		if(disiredAngle<0)
			disiredAngle += Pi;
		robot->theta = cn_AngleTrim2PI(robot->theta)-trantheta+Pi/2;
		Angle_e = disiredAngle - cn_AngleTrim2PI(robot->theta);
		Angle_e = cn_AngleTrim2PI(Angle_e);
		if(Angle_e<= 0.5*Pi)
		{
			if(Angle_e>0.25*Pi)
				Angle_e =0.25*Pi; 
		}
		else if(Angle_e <= Pi)
		{
			if(Angle_e<0.75*Pi)
				Angle_e = 0.75*Pi;
		}
		else if(Angle_e <= 1.5*Pi)
		{
			if(Angle_e>1.25*Pi)
				Angle_e = 1.25*Pi;
		}	
		else
		{
			if(Angle_e<1.75*Pi)
				Angle_e = 1.75*Pi;
		}
	}
	
	double ka,limitation,a;
	a = Pi*0.4;
	limitation = 100;
	ka=samespeed;
	double speed_e;
	
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e) > 0)
			samespeed = ka*(a-fabs(Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Pi-Angle_e)>0)
			samespeed = ka*(a-fabs(Pi-Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e - Pi)>0)
			samespeed = ka*(a-fabs(Angle_e - Pi))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(2*Pi - Angle_e)>0)
			samespeed = ka*(a-fabs(2*Pi - Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}
	
	if(pSpeed->LeftValue>vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if(pSpeed->LeftValue<-vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if(pSpeed->RightValue<-vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if(pSpeed->RightValue>vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}
	//	AvoidSelfBump(robot,pSpeed);
	return 1;
}
******************************/
int CDecisionMakingx::CS_ToPositionN1(dbROBOTPOSTURE *robot, dbPOINT directionpt, dbPOINT Obstacle, int TurnFlag, double TurnRadius, double samespeed, dbLRWheelVelocity *pSpeed)
{
	if (samespeed >= 65)
	{
		samespeed=65;
	}
	//--------------------------------------------------------
	
	int vemax;
	vemax = 110;
	double dist;
	double Dx,Dy;
	double Anglerb2target;
	
	//计算机器人到目标点的角度
	Dx = directionpt.x - robot->x;
	Dy = directionpt.y - robot->y;
	dist = sqrt(Dx*Dx+Dy*Dy);
	
	if(distRobot2Pt(*robot,directionpt)<40)
		samespeed = 50*distRobot2Pt(*robot,directionpt)/40;
	
	double kp4new;
	
	kp4new = 10.0;
	
	//计算targetpt到directionpt的角度
	Anglerb2target = atan2(Dy ,Dx);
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
	
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 10;
	dbPOINT Obpoint;
	
	trantheta = atan2(directionpt.y-robot->y,directionpt.x-robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	dx = Obstacle.x - robot->x;
	dy = Obstacle.y - robot->y;
	Obpoint.x = dx*cos(trantheta - Pi/2) + dy*sin(trantheta - Pi/2);
	Obpoint.y = -dx*sin(trantheta - Pi/2) + dy*cos(trantheta - Pi/2);
	//if(fabs(ORobot.x)<15&&ORobot.y>0&&sqrt(ORobot.x*ORobot.x+ORobot.y*ORobot.y)<35)
	if(fabs(Obpoint.x)<TurnRadius&&Obpoint.y>0&&Obpoint.y<TurnRadius+10)
	{
		samespeed = 55;
		if(TurnFlag==1)//右转
		{
			disiredAngle = atan2(Obpoint.x,-Obpoint.y);
			if(disiredAngle<0)
				disiredAngle += Pi;
			if(disiredAngle>Pi/2)
				disiredAngle = 0;
		}
		else if(TurnFlag==-1)//左转
		{
			disiredAngle = atan2(Obpoint.x,-Obpoint.y);
			if(disiredAngle<0)
				disiredAngle += Pi;
			if(disiredAngle<Pi/2)
				disiredAngle = Pi;
		}
		else//就近转
		{		
			disiredAngle = atan2(Obpoint.x,-Obpoint.y);
			/*	if(ORobot.x<0)
			disiredAngle = atan(-40/((ORobot.x+15)*Pi*sin(ORobot.y*Pi/20)));
			else 
			disiredAngle = atan(40/((15-ORobot.x)*Pi*sin(ORobot.y*Pi/20)));*/
			if(disiredAngle<0)
				disiredAngle += Pi;
		}
		robot->theta = cn_AngleTrim2PI(robot->theta)-trantheta+Pi/2;
		Angle_e = disiredAngle - cn_AngleTrim2PI(robot->theta);
		Angle_e = cn_AngleTrim2PI(Angle_e);
		if(Angle_e<= 0.5*Pi)
		{
			if(Angle_e>0.25*Pi)
				Angle_e =0.25*Pi; 
		}
		else if(Angle_e <= Pi)
		{
			if(Angle_e<0.75*Pi)
				Angle_e = 0.75*Pi;
		}
		else if(Angle_e <= 1.5*Pi)
		{
			if(Angle_e>1.25*Pi)
				Angle_e = 1.25*Pi;
		}	
		else
		{
			if(Angle_e<1.75*Pi)
				Angle_e = 1.75*Pi;
		}
	}
	
	
	
	double ka,limitation,a;
	a = Pi*0.4;
	limitation = 100;
	ka=samespeed;
	double speed_e;
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e) > 0)
			samespeed = ka*(a-fabs(Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Pi-Angle_e)>0)
			samespeed = ka*(a-fabs(Pi-Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e - Pi)>0)
			samespeed = ka*(a-fabs(Angle_e - Pi))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(2*Pi - Angle_e)>0)
			samespeed = ka*(a-fabs(2*Pi - Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}
	
	if(pSpeed->LeftValue>vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if(pSpeed->LeftValue<-vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if(pSpeed->RightValue<-vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if(pSpeed->RightValue>vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}
	
	return 1;
}

int CDecisionMakingx::AvoidSelfShooter(dbROBOTPOSTURE *robot,BallInformation ball, dbLRWheelVelocity *pSpeed)
{
	dbPOINT cs_pt1,cs_pt2,fball,robotpt,cs_tempt;
	fball.x=ball.x;
	fball.y=ball.y;
	robotpt.x=Robot[robot2].x;
	robotpt.y=Robot[robot2].y;
	LINEFORMULATION line_b2r,line_b2c;
	StdLineForm(fball,robotpt,&line_b2r);
	cn_PointPerpendLine(robotpt,&line_b2r,&line_b2c,&cs_tempt);	
	CIRCLEFORMULATION cs_circle;
	cs_circle.x = robotpt.x;
	cs_circle.y = robotpt.y;
	cs_circle.r = 20;	//15
	//直线与圆的交点
	cn_LineCircleCross(&line_b2c,&cs_circle,&cs_pt1,&cs_pt2);
	dbPOINT cs_pt3;	
	//与圆的交点，上交点为cs_pt1，下交点为cs_pt2
	if (cs_pt1.y<cs_pt2.y)
	{
		cs_pt3=cs_pt1;
		cs_pt1=cs_pt2;
		cs_pt2=cs_pt3;
	}
	double dist1,dist2;
	dist1=distRobot2Pt(*robot,cs_pt1);
	dist2=distRobot2Pt(*robot,cs_pt2);
	if (dist1<dist2)
	{
		ToPositionPD(robot,cs_pt1,70,30,pSpeed);
	}
	else
		ToPositionPD(robot,cs_pt2,70,30,pSpeed);
	return 1;
}
int CDecisionMakingx::AvoidSelfBump(dbROBOTPOSTURE		 *robot,
									dbPOINT				directionpt,
									int					flag, 
									dbLRWheelVelocity	*pSpeed)
{
	int i,samespeed;
	if(flag!=0)
		samespeed = 0;
	else
		samespeed = 15;
	
	robot->theta = cn_AngleTrim2PI(robot->theta);
	for(i=1;i<=ROBOTAMOUNT;i++)
	{
		double dx1,dy1,dx,dy;
		dx1 = Robot[i].x - robot->x;
		dy1 = Robot[i].y - robot->y;
		if(dx1==0&&dy1==0)
			continue;
		dx = dx1*cos(robot->theta - Pi/2) + dy1*sin(robot->theta - Pi/2);
		dy = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
		if(fabs(dy)<8&&fabs(dx)<7)
		{
			if(pSpeed->LeftValue+pSpeed->RightValue>5)
			{
				if(dx<0&&dy>0)
				{
					pSpeed->LeftValue = samespeed;
					pSpeed->RightValue = -samespeed;
				}
				else if(dx>0&&dy>0)
				{
					pSpeed->LeftValue = -samespeed;
					pSpeed->RightValue = samespeed;
				}
			}
			else if(pSpeed->LeftValue+pSpeed->RightValue<-5)
			{
				if(dx>0&&dy<0)
				{
					pSpeed->LeftValue = samespeed;
					pSpeed->RightValue = -samespeed;
				}
				else if(dx>0&&dy>0)
				{
					pSpeed->LeftValue = -samespeed;
					pSpeed->RightValue = samespeed;
				}
			}
			break;
		}
	}
	return 1;
}


int CDecisionMakingx::ToPositionForShoot(dbROBOTPOSTURE *robot, dbPOINT directionpt, int Flag, 
										 double samespeed, dbLRWheelVelocity *pSpeed)
{
	//--------------------------------------------------------
    if (samespeed >= 100)//90
	{
		samespeed= 100;
	}
	//--------------------------------------------------------
	int vemax;
	vemax = 110;
	double dist;
	double Dx,Dy;
	double Anglerb2target;
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	//计算机器人到目标点的角度
	Dx = directionpt.x - robot->x;
	Dy = directionpt.y - robot->y;
	dist = sqrt(Dx*Dx+Dy*Dy);
	
	if(distRobot2Pt(*robot,directionpt)<20)
		//Flag==1车往回赶
		if(Flag==1&&oldBallPt[0].x>oldBallPt[3].x&&oldBallPt[3].x>oldBallPt[6].x)
		{
			samespeed = samespeed*distRobot2Pt(*robot,directionpt)/20;
			if(samespeed<30+ballCharacter.velocity*qiusubi)
				samespeed=30+ballCharacter.velocity*qiusubi;
		}	
		else if(Flag==0&&oldBallPt[0].x<oldBallPt[3].x&&oldBallPt[3].x<oldBallPt[6].x)
		{
			samespeed = samespeed*distRobot2Pt(*robot,directionpt)/20+ballCharacter.velocity*qiusubi;
			//if(samespeed<45+ballCharacter.velocity*qiusubi)
			//	samespeed=45+ballCharacter.velocity*qiusubi;
		}
		else
		{
			samespeed = samespeed*distRobot2Pt(*robot,directionpt)/20;
			if(samespeed<35)
				samespeed = 35;
		}

		double kp4new;
		kp4new = 15.0;//15.0
		
		//计算targetpt到directionpt的角度
		Anglerb2target = atan2(Dy ,Dx);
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
		
		double ka,limitation,a;
		a = Pi*0.4;//0.4
		limitation = 100;
		ka=samespeed;
		double speed_e;
		if(Angle_e <= Pi/2)//角度偏差在第一象限
		{
			speed_e = kp4new*Angle_e;
			speed_e = Limit(speed_e,limitation);
			if(a-fabs(Angle_e)>0)
				samespeed = ka*(a-fabs(Angle_e))/a;
			else samespeed = 0;
			
			pSpeed->LeftValue = samespeed + speed_e/2;
			pSpeed->RightValue = samespeed - speed_e/2;
		}
		else if(Angle_e <= Pi)
		{
			speed_e = kp4new*(Pi - Angle_e);
			speed_e = Limit(speed_e,limitation);
			if(a-fabs(Pi-Angle_e)>0)
				samespeed = ka*(a-fabs(Pi-Angle_e))/a;
			else samespeed = 0;
			
			pSpeed->LeftValue = samespeed + speed_e/2;
			pSpeed->RightValue = samespeed - speed_e/2;
			pSpeed->LeftValue =- pSpeed->LeftValue;
			pSpeed->RightValue =- pSpeed->RightValue;
		}
		else if(Angle_e<3*Pi/2)
		{
			speed_e = kp4new*(Angle_e - Pi);
			speed_e = Limit(speed_e,limitation);
			if(a-fabs(Angle_e - Pi)>0)
				samespeed = ka*(a-fabs(Angle_e - Pi))/a;
			else samespeed = 0;
			
			pSpeed->LeftValue = samespeed - speed_e/2;
			pSpeed->RightValue = samespeed + speed_e/2;
			pSpeed->LeftValue =- pSpeed->LeftValue;
			pSpeed->RightValue =- pSpeed->RightValue;
		}
		else
		{
			speed_e = kp4new*(2*Pi - Angle_e);
			speed_e = Limit(speed_e,limitation);
			if(a-fabs(2*Pi - Angle_e)>0)
				samespeed = ka*(a-fabs(2*Pi - Angle_e))/a;
			else samespeed = 0;
			
			pSpeed->LeftValue = samespeed - speed_e/2;
			pSpeed->RightValue = samespeed + speed_e/2;
		}
		
		if(pSpeed->LeftValue>vemax)
		{
			pSpeed->LeftValue = vemax;
			pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
		}
		if(pSpeed->LeftValue<-vemax)
		{
			pSpeed->LeftValue = -vemax;
			pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
		}
		if(pSpeed->RightValue<-vemax)
		{
			pSpeed->RightValue = -vemax;
			pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
		}
		if(pSpeed->RightValue>vemax)
		{
			pSpeed->RightValue = vemax;
			pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
		}
		robot->y = 180 - robot->y;
		robot->theta = 2*Pi - robot->theta;
		directionpt.y = 180 - directionpt.y;
		robot->theta = cn_AngleTrim2PI(robot->theta);
		
		return 1;
}

int CDecisionMakingx::CS_ClearBall(dbROBOTPOSTURE *pRobot, ballInformation ball, dbLRWheelVelocity *pSpeed)
{
	dbPOINT goal;// 球门位置作为目标点
	goal.x = wallright;
	goal.y = walltop/2;
	
	if(ball.x<40)
	{
		dbPOINT pt;
		pt.x = 40;
		pt.y = ball.y;
		if(distRobot2Pt(*pRobot,pt)>3)
			ToPositionN(pRobot,pt,55,pSpeed);
		else
			TurnToAnglePD(pRobot,Pi/2,0,pSpeed);
		if(distRobot2Pt(*pRobot,ball)<8&&ball.x<pRobot->x)
		{
			if(ball.y>pRobot->y)
			{
				pSpeed->LeftValue = 15;
				pSpeed->RightValue = -15;
			}
			else
			{
				pSpeed->LeftValue = -15;
				pSpeed->RightValue = 15;
			}
		}
	}
	else if(ball.x<55&&ball.y<130&&ball.y>50)
	{
		dbPOINT pt;
		double det;
		det = 30;
		pt.x =40;
		if(pRobot->y>ball.y)//+5
		{	pt.y = 40;
		ToPositionNew(pRobot,ball,pt,55,0,pSpeed);
		}
		else //if(pRobot->y<ball.y-5)
		{
			pt.y = 140;
			ToPositionNew(pRobot,ball,pt,55,0,pSpeed);	
		}
		
	}
	else
		ToPositionNew(pRobot,ball,goal,70,2,pSpeed);
	return 1;
}

int CDecisionMakingx::AvoidBall(dbROBOTPOSTURE *robot, dbPOINT ball, dbPOINT pt, dbLRWheelVelocity *pSpeed)
{
	//避开球
	dbPOINT pt1;
	int det1,det2,det3,det4;
	det1 = 20;
	det2 = 40;
	det3 = 25;
	det4 = 30;
	if(fabs(robot->y - ball.y)<det1&&robot->x>ball.x&&robot->x<ball.x+det2&&pt.x<ball.x)
	{
		if(ball.y<det3)
		{
			pt1.x = ball.x-3;
			pt1.y = ball.y+det4;
			if(pt.y<pt1.y)
				ToPositionN(robot,pt1,80,pSpeed);
		}
		else if(ball.y>walltop-det3)
		{
			pt1.x = ball.x-3;
			pt1.y = ball.y-det4;
			if(pt.y>pt1.y)
				ToPositionN(robot,pt1,80,pSpeed);
		}
		else if(robot->y >= ball.y)
		{
			pt1.x = ball.x - 3;
			pt1.y = ball.y + det4;
			if(pt.y<pt1.y)
				ToPositionN(robot,pt1,80,pSpeed);
		}
		else 
		{
			pt1.x = ball.x - 3;
			pt1.y = ball.y - det4;
			if(pt.y>pt1.y)
				ToPositionN(robot,pt1,80,pSpeed);
		}
	}
	return 1;
}

int CDecisionMakingx::pro_AvoidBall(dbROBOTPOSTURE* robot, dbPOINT ball, dbPOINT pt, dbLRWheelVelocity* pSpeed)
{
	//避开球
	dbPOINT pt1;
	RobotInford robot00;
	robot00.theta = robot->theta;
	robot00.x = robot->x;
	robot00.y = robot->y;
	int det1, det2, det3, det4;
	det1 = 8;//20
	det2 = 8;//40
	det3 = 10;//25
	det4 = 10;//40
	if (distRobot2Pt(robot00, pt) > 18 && fabs(robot->y - ball.y) < det1 && robot->x > ball.x && robot->x < ball.x + det2 && pt.x < ball.x)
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
	if (distRobot2Pt(robot00, pt) > 18 && fabs(robot->y - ball.y) < det1 && robot->x < ball.x && robot->x > ball.x - det2 && pt.x > ball.x)
	{
		if (ball.y < det3)
		{
			pt1.x = ball.x + 3;
			pt1.y = ball.y + det4;
			if (pt.y < pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
		else if (ball.y > walltop - det3)
		{
			pt1.x = ball.x + 3;
			pt1.y = ball.y - det4;
			if (pt.y > pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
		else if (robot->y >= ball.y)//正常情况下，若car.y>ball.y就从上面绕过去
		{
			pt1.x = ball.x + 3;
			pt1.y = ball.y + det4;
			if (pt.y < pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
		else
		{
			pt1.x = ball.x + 3;
			pt1.y = ball.y - det4;
			if (pt.y > pt1.y)
				ToPositionN(robot, pt1, 80, pSpeed);
		}
	}
	return 0;
}


///////////////////////////////////////////////////////////////////
//此函数可以防止小车进入大禁区   用于禁区附近的部分角色			 //
//参数：pt为角色中要求小车跑到的目标点	robot为小车位姿信息		 //
//作者：Bamboo  												 //
///////////////////////////////////////////////////////////////////
int CDecisionMakingx::OutOfForbbidenZone(RobotInford robot, dbPOINT &pt)
{
	double dJiontPt_y;//,dJiontPt_x;
	dJiontPt_y = (35-pt.x)*(robot.y-pt.y)/(robot.x-pt.x)+pt.y;
	//	dJiontPt_x = (130-pt.y)*(robot.x-pt.x)/(robot.y-pt.y)+pt.x;
	if(dJiontPt_y>50&&dJiontPt_y<130&&(robot.x-35)*(pt.x-35)<0)
	{
		if(robot.x<35)
		{
			if(robot.y>130)
			{
				pt.x = 40;
				pt.y = 135;
			}
			else if(robot.y<50)
			{
				pt.x = 40;
				pt.y = 45;
			}
		}
		else //robot.x>=35
		{
			if(pt.y>130)
			{
				pt.x = 40;
				pt.y = 135;
			}
			else if(pt.y<50)
			{
				pt.x = 40;
				pt.y = 45;
			}
		}
	}
	if(robot.x<35&&pt.x<35)
	{
		if(pt.y>130&&(pt.y-130)*(robot.y-130)<0)
		{
			pt.x = 40;
			pt.y = 135;
		}
		else if(pt.y<50&&(pt.y-50)*(robot.y-50)<0)
		{
			pt.x = 40;
			pt.y = 45;
		}
	}
	return 1;
}

int CDecisionMakingx::AvoidOpponentRobots(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed)
{
	if (samespeed >= 60)
	{
		samespeed=60;
	}
	//障碍物划分
	dbPOINT Obstacle[24]{0};
	int i;
	for(i=1;i<=ROBOTAMOUNT;i++)
	{
		Obstacle[i].x = OpponentRobot[i].x;
		Obstacle[i].y = OpponentRobot[i].y;
	}
	
	int count=0,flag[6] = {0};
	double d_Dist;
	for(i=1;i<5;i++)
	{
		for(int j=i+1;j<=5;j++)
		{
			//两障碍物间距离
			d_Dist = sqrt((Obstacle[i].x-Obstacle[j].x)*(Obstacle[i].x-Obstacle[j].x)
				+(Obstacle[i].y-Obstacle[j].y)*(Obstacle[i].y-Obstacle[j].y));
			if(d_Dist<16)
			{
				//标记连接在一起的障碍物
				if(flag[i]==0&&flag[j]==0)
				{
					flag[i] = flag[j] = count+1;
					count++;
				}
				else if(flag[i]!=0&&flag[j]!=0)
				{
					if(flag[i]>flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else
				{
					if(flag[i]==0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}
	
	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[6] = {12,12,12,12,12,12};//为11：11备用，5V5只需3个
	dbPOINT CenterPt[6] = {0};
	int i_Count[6] = {0},i_ORobotInformation[6] = {0};
	for(i=1;i<=5;i++)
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
		default:
			break;
		}
	}
	//5个障碍物最多则只有两组
	for(i=1;i<=2;i++)
	{
		CenterPt[i].x = CenterPt[i].x/i_Count[i];
		CenterPt[i].y = CenterPt[i].y/i_Count[i];
		radius[i] = 0;
		for(int j=1;j<=5;j++)
		{
			if(flag[j]==i&&radius[i]<cn_2PointsDist(Obstacle[j],CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j],CenterPt[i]);
			}
		}
		radius[i] = radius[i]+12;
	}
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 100;
	dbPOINT Robot,ORobot[11];
	//先进行坐标转换
	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y-robot->y,directionpt.x-robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - Pi/2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for(i=1;i<=5;i++)
	{
		if(flag[i]!=0)
		{
			dx = CenterPt[flag[i]].x - robot->x;
			dy = CenterPt[flag[i]].y - robot->y;
		}
		else
		{
			dx = Obstacle[i].x - robot->x;
			dy = Obstacle[i].y - robot->y;
		}
		ORobot[i].x = dx*cos(trantheta) + dy*sin(trantheta);
		ORobot[i].y = -dx*sin(trantheta) + dy*cos(trantheta);
		if(fabs(ORobot[i].x)<radius[flag[i]]&&ORobot[i].y>0&&ORobot[i].y<temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	
	if(k<=5&&temp>0&&temp+5<distRobot2Pt(*robot,directionpt))
	{
		dbPOINT pt1,pt2,tranPt1,tranPt2,TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x*cos(trantheta) - pt1.y*sin(trantheta) + robot->x;
		tranPt1.y = pt1.x*sin(trantheta) + pt1.y*cos(trantheta) + robot->y;
		tranPt2.x = pt2.x*cos(trantheta) - pt2.y*sin(trantheta) + robot->x;
		tranPt2.y = pt2.x*sin(trantheta) + pt2.y*cos(trantheta) + robot->y;
		if(ORobot[k].x>=0)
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
		if( TargetPt.x<8 || TargetPt.x>212 || TargetPt.y<8 || TargetPt.y>172)
		{
			if(bWhitchPt)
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
		if(ORobot[k].y<20)
		{
			//两点法
			dbPOINT TempPt1,TempPt2,TranTempPt1,TranTempPt2;
			if(bWhitchPt)
			{
				TempPt1.x = pt1.x;
				TempPt1.y = pt1.y - radius[flag[k]]/2;
				TempPt2.x = pt1.x;
				TempPt2.y = pt1.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			else
			{
				TempPt1.x = pt2.x;
				TempPt1.y = pt2.y - radius[flag[k]]/2;
				TempPt2.x = pt2.x;
				TempPt2.y = pt2.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			if(distRobot2Pt(*robot,TranTempPt1)<10)
				ToPositionPD(robot,TranTempPt2,60,25,pSpeed);
			else
				ToPositionPD(robot,TranTempPt1,60,25,pSpeed);
			return 1;
		}
		else//单点法
		{
			ToPositionPD(robot,TargetPt,60,25,pSpeed);
		}
	}
	else
		//ToPositionPD(robot,directionpt,50,0,pSpeed);
		return 0;
	return 1;
}

int CDecisionMakingx::AvoidSelfRobots(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed)
{
	if (samespeed >= 60)
	{
		samespeed=60;
	}
	//障碍物划分
	dbPOINT Obstacle[24]{0};
	int i=1;
	for(int j=1;j<=ROBOTAMOUNT;j++)
	{
		if(Robot[j].x==robot->x&&Robot[j].y == robot->y)
			continue;
		else
		{
			Obstacle[i].x = Robot[j].x;
			Obstacle[i].y = Robot[j].y;
			i++;
		}
	}
	int count=0,flag[6] = {0};
	double d_Dist;
	for(i=1;i<4;i++)
	{
		for(int j=i+1;j<=4;j++)
		{
			//两障碍物间距离
			d_Dist = sqrt((Obstacle[i].x-Obstacle[j].x)*(Obstacle[i].x-Obstacle[j].x)
				+(Obstacle[i].y-Obstacle[j].y)*(Obstacle[i].y-Obstacle[j].y));
			if(d_Dist<16)
			{
				//标记连接在一起的障碍物
				if(flag[i]==0&&flag[j]==0)
				{
					flag[i] = flag[j] = count+1;
					count++;
				}
				else if(flag[i]!=0&&flag[j]!=0)
				{
					if(flag[i]>flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else
				{
					if(flag[i]==0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}
	
	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[6] = {12,12,12,12,12,12};//为11：11备用，5V5只需3个
	dbPOINT CenterPt[6] = {0};
	int i_Count[6] = {0},i_ORobotInformation[6] = {0};
	for(i=1;i<=4;i++)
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
		default:
			break;
		}
	}
	//5:5中最多只有2组，11:11中最多则有5组，即需case至5
	for(i=1;i<=2;i++)
	{
		CenterPt[i].x = CenterPt[i].x/i_Count[i];
		CenterPt[i].y = CenterPt[i].y/i_Count[i];
		radius[i] = 0;
		for(int j=1;j<=5;j++)
		{
			if(flag[j]==i&&radius[i]<cn_2PointsDist(Obstacle[j],CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j],CenterPt[i]);
			}
		}
		radius[i] = radius[i]+12;
	}
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 10;
	dbPOINT Robot,ORobot[11];
	
	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y-robot->y,directionpt.x-robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - Pi/2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for(i=1;i<5;i++)
	{
		if(flag[i]!=0)
		{
			dx = CenterPt[flag[i]].x - robot->x;
			dy = CenterPt[flag[i]].y - robot->y;
		}
		else
		{
			dx = Obstacle[i].x - robot->x;
			dy = Obstacle[i].y - robot->y;
		}
		ORobot[i].x = dx*cos(trantheta) + dy*sin(trantheta);
		ORobot[i].y = -dx*sin(trantheta) + dy*cos(trantheta);
		if(fabs(ORobot[i].x)<radius[flag[i]]&&ORobot[i].y>0&&ORobot[i].y<temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	
	if(k<=5&&temp>0&&temp+5<distRobot2Pt(*robot,directionpt))
	{
		//////////////////////此段代码为角度运算，尚不成熟////////////////////////////////////
		/*	double Dx,Dy;
		if(ORobot[k].x==0)
		ORobot[k].x = 0.001;
		Dx = ORobot[k].x/fabs(ORobot[k].x)*ORobot[k].y+
		ORobot[k].x*(144-ORobot[k].x*ORobot[k].x-ORobot[k].y*ORobot[k].y);
		Dy = -ORobot[k].x/fabs(ORobot[k].x)*ORobot[k].x+
		ORobot[k].y*(144-ORobot[k].x*ORobot[k].x-ORobot[k].y*ORobot[k].y);
		disiredAngle = atan(Dy/Dx);
		if(disiredAngle<0)
		disiredAngle += Pi;
		disiredAngle = disiredAngle + trantheta;
		disiredAngle = cn_AngleTrim2PI(disiredAngle);
		
		  robot->theta = cn_AngleTrim2PI(robot->theta);
		  Angle_e = disiredAngle - robot->theta;
		  Angle_e = cn_AngleTrim2PI(Angle_e);
	}*/
		//////////////////////////////////////////////////////////////////////////
		dbPOINT pt1,pt2,tranPt1,tranPt2,TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x*cos(trantheta) - pt1.y*sin(trantheta) + robot->x;
		tranPt1.y = pt1.x*sin(trantheta) + pt1.y*cos(trantheta) + robot->y;
		tranPt2.x = pt2.x*cos(trantheta) - pt2.y*sin(trantheta) + robot->x;
		tranPt2.y = pt2.x*sin(trantheta) + pt2.y*cos(trantheta) + robot->y;
		if(ORobot[k].x>=0)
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
		if( TargetPt.x<8 || TargetPt.x>212 || TargetPt.y<8 || TargetPt.y>172)
		{
			if(bWhitchPt)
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
		if(ORobot[k].y<30)
		{
			//两点法
			dbPOINT TempPt1,TempPt2,TranTempPt1,TranTempPt2;
			if(bWhitchPt)
			{
				TempPt1.x = pt1.x;
				TempPt1.y = pt1.y - radius[flag[k]]/2;
				TempPt2.x = pt1.x;
				TempPt2.y = pt1.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			else
			{
				TempPt1.x = pt2.x;
				TempPt1.y = pt2.y - radius[flag[k]]/2;
				TempPt2.x = pt2.x;
				TempPt2.y = pt2.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			if(TempPt1.y<1)///distRobot2Pt(*robot,TranTempPt1)<10
				ToPositionPD(robot,TranTempPt2,samespeed,35,pSpeed);
			else
				ToPositionPD(robot,TranTempPt1,samespeed,35,pSpeed);
			return 1;
		}
		else//单点法
		{
			ToPositionPD(robot,TargetPt,samespeed,35,pSpeed);
		}
		//		
	}
	else

		return 0;
	return 1;
}

int CDecisionMakingx::AvoidSelfRobotsM(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed)
{
	if (samespeed >= 60)
	{
		samespeed=60;
	}
	//障碍物划分
	dbPOINT Obstacle[24]{0};
	int i=1;
	for(int j=1;j<=ROBOTAMOUNT;j++)
	{
		if(Robot[j].x==robot->x&&Robot[j].y == robot->y)
			continue;
		else
		{
			Obstacle[i].x = Robot[j].x;
			Obstacle[i].y = Robot[j].y;
			i++;
		}
	}
	int count=0,flag[6] = {0};
	double d_Dist;
	for(i=1;i<4;i++)
	{
		for(int j=i+1;j<=4;j++)
		{
			//两障碍物间距离
			d_Dist = sqrt((Obstacle[i].x-Obstacle[j].x)*(Obstacle[i].x-Obstacle[j].x)
				+(Obstacle[i].y-Obstacle[j].y)*(Obstacle[i].y-Obstacle[j].y));
			if(d_Dist<16)
			{
				//标记连接在一起的障碍物
				if(flag[i]==0&&flag[j]==0)
				{
					flag[i] = flag[j] = count+1;
					count++;
				}
				else if(flag[i]!=0&&flag[j]!=0)
				{
					if(flag[i]>flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else
				{
					if(flag[i]==0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}
	
	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[6] = {12,12,12,12,12,12};//为11：11备用，5V5只需3个
	dbPOINT CenterPt[6] = {0};
	int i_Count[6] = {0},i_ORobotInformation[6] = {0};
	for(i=1;i<=4;i++)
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
		default:
			break;
		}
	}
	//5:5中最多只有2组，11:11中最多则有5组，即需case至5
	for(i=1;i<=2;i++)
	{
		CenterPt[i].x = CenterPt[i].x/i_Count[i];
		CenterPt[i].y = CenterPt[i].y/i_Count[i];
		radius[i] = 0;
		for(int j=1;j<=5;j++)
		{
			if(flag[j]==i&&radius[i]<cn_2PointsDist(Obstacle[j],CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j],CenterPt[i]);
			}
		}
		radius[i] = radius[i]+12;
	}
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 10;
	dbPOINT Robot,ORobot[11];
	
	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y-robot->y,directionpt.x-robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - Pi/2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for(i=1;i<5;i++)
	{
		if(flag[i]!=0)
		{
			dx = CenterPt[flag[i]].x - robot->x;
			dy = CenterPt[flag[i]].y - robot->y;
		}
		else
		{
			dx = Obstacle[i].x - robot->x;
			dy = Obstacle[i].y - robot->y;
		}
		ORobot[i].x = dx*cos(trantheta) + dy*sin(trantheta);
		ORobot[i].y = -dx*sin(trantheta) + dy*cos(trantheta);
		if(fabs(ORobot[i].x)<radius[flag[i]]&&ORobot[i].y>0&&ORobot[i].y<temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	
	if(k<=5&&temp>0&&temp+5<distRobot2Pt(*robot,directionpt))
	{
		dbPOINT pt1,pt2,tranPt1,tranPt2,TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x*cos(trantheta) - pt1.y*sin(trantheta) + robot->x;
		tranPt1.y = pt1.x*sin(trantheta) + pt1.y*cos(trantheta) + robot->y;
		tranPt2.x = pt2.x*cos(trantheta) - pt2.y*sin(trantheta) + robot->x;
		tranPt2.y = pt2.x*sin(trantheta) + pt2.y*cos(trantheta) + robot->y;
		if(ORobot[k].x>=0)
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
		if( TargetPt.x<8 || TargetPt.x>212 || TargetPt.y<8 || TargetPt.y>172)
		{
			if(bWhitchPt)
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
		if(ORobot[k].y<30)
		{
			//两点法
			dbPOINT TempPt1,TempPt2,TranTempPt1,TranTempPt2;
			if(bWhitchPt)
			{
				TempPt1.x = pt1.x;
				TempPt1.y = pt1.y - radius[flag[k]]/2;
				TempPt2.x = pt1.x;
				TempPt2.y = pt1.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			else
			{
				TempPt1.x = pt2.x;
				TempPt1.y = pt2.y - radius[flag[k]]/2;
				TempPt2.x = pt2.x;
				TempPt2.y = pt2.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			if(TempPt1.y<1)///distRobot2Pt(*robot,TranTempPt1)<10
				ToPositionPD(robot,TranTempPt2,samespeed,35,pSpeed);
			else
				ToPositionPD(robot,TranTempPt1,samespeed,35,pSpeed);
			return 1;
		}
		else//单点法
		{
			ToPositionPD(robot,TargetPt,samespeed,35,pSpeed);
		}
		//		
	}
	else
		ToPositionPD(robot,directionpt,50,0,pSpeed);
	   return 0;
	   return 1;
}

int CDecisionMakingx::AvoidShooter(dbROBOTPOSTURE *pRobot, dbPOINT *tempt)
{
    CIRCLEFORMULATION circle;
	dbPOINT directionpt,robotpt,target,point;
	point.x=tempt->x;
	point.y=tempt->y;
	target=point;
	directionpt.x=220,directionpt.y=90;
	robotpt.x=pRobot->x;
	robotpt.y=pRobot->y;
	double angle=cn_LineAngle(directionpt,ball);
	double x=6;
	circle.x=ball.x+x*cos(angle);
	circle.y=ball.y+x*sin(angle);
	circle.r=20;
	int count=0;
	for(int i=1;i<=5;i++)
	{ 
		if(Robot[i].x!=pRobot->x&&Robot[i].y!=pRobot->y)
		{
			if(pRobot->x==Robot[char18No].x&&pRobot->y==Robot[char18No].y)
			{
				if(i==char19No)
					continue;
			}
			if(pRobot->x==Robot[char19No].x&&pRobot->y==Robot[char19No].y)
			{
				if(i==char18No)
					continue;
			}
			if(sqrt((circle.x-Robot[i].x)*(circle.x-Robot[i].x)+
				(circle.y-Robot[i].y)*(circle.y-Robot[i].y))<circle.r)
				count++;
		}
	}
	if(count!=0)
	{
		LINEFORMULATION lineb2d,liner2t;
		dbPOINT crosspt;
		StdLineForm(ball,directionpt,&lineb2d);
		StdLineForm(point,robotpt,&liner2t);
		cn_2LinesCrossPoint(&lineb2d,&liner2t,&crosspt);
		if(sqrt((circle.x-point.x)*(circle.x-point.x)+(circle.y-point.y)*(circle.y-point.y))<15)
		{
			dbPOINT pt1;
			LINEFORMULATION line;
			cn_PointPerpendLine(point,&lineb2d,&line,&pt1);
			double angle=cn_LineAngle(pt1,point);
			double r=12;
			if(pt1.x>circle.x
				&&sqrt((circle.x-point.x)*(circle.x-point.x)+
				(circle.y-point.y)*(circle.y-point.y))<20)
				r=25;
			point.x=point.x+r*cos(angle);
			point.y=point.y+r*sin(angle);
		}
		double dist=sqrt((circle.x-robotpt.x)*(circle.x-robotpt.x)+	(circle.y-robotpt.y)*(circle.y-robotpt.y));
		if((crosspt.x-directionpt.x)*(crosspt.x-circle.x)<0&&
			(robotpt.x-crosspt.x)*(point.x-crosspt.x)<0)
		{
			double s1=cn_2PointsDist(ball,crosspt);
			double s2=cn_2PointsDist(robotpt,crosspt);
			if(EndProcessFlag!=0)
			{
				if(s1>20&&s1>1.2*s2)
				{
					target=point;
				}
				else
				{
					dbPOINT tept1,tept2,hp_pt;
					CIRCLEFORMULATION hp_circle;
					hp_circle.x=(circle.x+robotpt.x)/2;
					hp_circle.y=(circle.y+robotpt.y)/2;
					hp_circle.r=dist/2;
					cn_2CirclesCross(&circle,&hp_circle,&tept1,&tept2);
					LINEFORMULATION line_hp;
					StdLineForm(tept1,robotpt,&line_hp);
					cn_2LinesCrossPoint(&line_hp,&lineb2d,&hp_pt);
					if((hp_pt.x-circle.x)*(hp_pt.x-directionpt.x)<0
						&&(hp_pt.x-robotpt.x)*(hp_pt.x-point.x)<0)
						target=tept2;
					else
						target=tept1;
				}
			}
			else
			{
				if(s1>30&&s1>2.5*s2)
				{
					target=point;
				}
				else
				{
					dbPOINT tept1,tept2,hp_pt;
					CIRCLEFORMULATION hp_circle;
					hp_circle.x=(circle.x+robotpt.x)/2;
					hp_circle.y=(circle.y+robotpt.y)/2;
					hp_circle.r=dist/2;
					cn_2CirclesCross(&circle,&hp_circle,&tept1,&tept2);
					LINEFORMULATION line_hp;
					StdLineForm(tept1,robotpt,&line_hp);
					cn_2LinesCrossPoint(&line_hp,&lineb2d,&hp_pt);
					if((hp_pt.x-circle.x)*(hp_pt.x-directionpt.x)<0
						&&(hp_pt.x-robotpt.x)*(hp_pt.x-point.x)<0)
						target=tept2;
					else
						target=tept1;
				}
			}
		}
		
		if(dist<20)
		{
			double disireangle,disire_r;
			int clock;
			dbPOINT circlept,disirepoint;
			circlept.x=circle.x;
			circlept.y=circle.y;
			double angle1=cn_LineAngle(circlept,robotpt);
			double angle2=cn_LineAngle(circlept,point);
			if(angle1>angle2)
				clock=1;//顺时针
			else
				clock=0;
			if(clock==1)
			{
				if(dist<12)    
					disireangle=angle1;
				else
					disireangle=angle1-Pi/2;
			}
			if(clock==0)
			{
				if(dist<12)    
					disireangle=angle1;
				else
					disireangle=angle1+Pi/2;
			}
            disire_r=15;
			disirepoint.x=disire_r*cos(disireangle)+robotpt.x;
			disirepoint.y=disire_r*sin(disireangle)+robotpt.y;
			target=disirepoint;
		}
	}
	else
	{
		target=point;
	}
	tempt->x=target.x;
	tempt->y=target.y;
	return 1;
}

int CDecisionMakingx::AvoidALLRobots(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed)
{
	if (samespeed >= 60)
	{
		samespeed=60;
	}
	//障碍物划分
	dbPOINT Obstacle[24]{0};
	int i;
	for(i=1;i<=ROBOTAMOUNT;i++)
	{
		Obstacle[i].x = OpponentRobot[i].x;
		Obstacle[i].y = OpponentRobot[i].y;
	}
	for(int j=1;j<=ROBOTAMOUNT;j++)
	{
		if(Robot[j].x==robot->x&&Robot[j].y == robot->y)
			continue;
		else
		{
			Obstacle[i].x = Robot[j].x;
			Obstacle[i].y = Robot[j].y;
			i++;
		}
	}
	int count=0,flag[10] = {0};
	double d_Dist;
	for(i=1;i<9;i++)
	{
		for(int j=i+1;j<=9;j++)
		{
			//两障碍物间距离
			d_Dist = sqrt((Obstacle[i].x-Obstacle[j].x)*(Obstacle[i].x-Obstacle[j].x)
				+(Obstacle[i].y-Obstacle[j].y)*(Obstacle[i].y-Obstacle[j].y));
			if(d_Dist<16)
			{
				//标记连接在一起的障碍物
				if(flag[i]==0&&flag[j]==0)
				{
					flag[i] = flag[j] = count+1;
					count++;
				}
				else if(flag[i]!=0&&flag[j]!=0)
				{
					if(flag[i]>flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else
				{
					if(flag[i]==0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}
	
	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[6] = {12,12,12,12,12,12};//为11：11备用，5V5只需3个
	dbPOINT CenterPt[6] = {0};
	int i_Count[6] = {0},i_ORobotInformation[6] = {0};
	for(i=1;i<=9;i++)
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
	for(i=1;i<=4;i++)
	{
		CenterPt[i].x = CenterPt[i].x/i_Count[i];
		CenterPt[i].y = CenterPt[i].y/i_Count[i];
		radius[i] = 0;
		for(int j=1;j<=9;j++)
		{
			if(flag[j]==i&&radius[i]<cn_2PointsDist(Obstacle[j],CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j],CenterPt[i]);
			}
		}
		radius[i] = radius[i]+12;
	}
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 100;//用来记录障碍物
	dbPOINT Robot,ORobot[11];
	
	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y-robot->y,directionpt.x-robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - Pi/2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for(i=1;i<=9;i++)
	{
		if(flag[i]!=0)
		{
			dx = CenterPt[flag[i]].x - robot->x;
			dy = CenterPt[flag[i]].y - robot->y;
		}
		else
		{
			dx = Obstacle[i].x - robot->x;
			dy = Obstacle[i].y - robot->y;
		}
		ORobot[i].x = dx*cos(trantheta) + dy*sin(trantheta);
		ORobot[i].y = -dx*sin(trantheta) + dy*cos(trantheta);
		if(fabs(ORobot[i].x)< radius[flag[i]]&&ORobot[i].y>0&&ORobot[i].y<temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	/////////////////////////避障办法//////////////////////////////////////////
	if(k<=9&&temp>0&&temp+5<distRobot2Pt(*robot,directionpt))
	{
		dbPOINT pt1,pt2,tranPt1,tranPt2,TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x*cos(trantheta) - pt1.y*sin(trantheta) + robot->x;
		tranPt1.y = pt1.x*sin(trantheta) + pt1.y*cos(trantheta) + robot->y;
		tranPt2.x = pt2.x*cos(trantheta) - pt2.y*sin(trantheta) + robot->x;
		tranPt2.y = pt2.x*sin(trantheta) + pt2.y*cos(trantheta) + robot->y;
		if(ORobot[k].x>=0)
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
		if( TargetPt.x<8 || TargetPt.x>212 || TargetPt.y<8 || TargetPt.y>172)
		{
			if(bWhitchPt)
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
		if(ORobot[k].y<30)
		{
			//两点法
			dbPOINT TempPt1,TempPt2,TranTempPt1,TranTempPt2;
			if(bWhitchPt)
			{
				TempPt1.x = pt1.x;
				TempPt1.y = pt1.y - radius[flag[k]]/2;
				TempPt2.x = pt1.x;
				TempPt2.y = pt1.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			else
			{
				TempPt1.x = pt2.x;
				TempPt1.y = pt2.y - radius[flag[k]]/2;
				TempPt2.x = pt2.x;
				TempPt2.y = pt2.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			if(distRobot2Pt(*robot,TranTempPt1)<10)
				ToPositionPD(robot,TranTempPt2,samespeed,35,pSpeed);
			else
				ToPositionPD(robot,TranTempPt1,samespeed,35,pSpeed);
			return 1;
		}
		else//单点法
		{
			ToPositionPD(robot,TargetPt,samespeed,35,pSpeed);
		}
	}
	else
		//ToPositionPD(robot,directionpt,50,0,pSpeed);
		return 0;
	return 1;
}
/*********************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::CS_ToPositionNew1(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed)
{
	if (samespeed>=80)//70
	{
		samespeed=80;//70
	}
	
	dbPOINT cs_tempt,cs_pt1,cs_pt2;
	CIRCLEFORMULATION cs_circle1;
	LINEFORMULATION line_b2d,line_b2c;
	StdLineForm(ball,directionpt,&line_b2d);
	
	cn_PointPerpendLine(ball,&line_b2d,&line_b2c,&cs_tempt);
	
	cs_circle1.x = ball.x;
	cs_circle1.y = ball.y;
	cs_circle1.r = 15;
	cn_LineCircleCross(&line_b2c,&cs_circle1,&cs_pt1,&cs_pt2);
	////////////////////可以减小绕行半径////////////////////////
	double theta,dx,dy,dx1,dy1;
	theta = atan2(ball.y-directionpt.y,ball.x-directionpt.x);
	theta = cn_AngleTrim2PI(theta);
	dx = robot->x-ball.x;
	dy = robot->y-ball.y;
	dx1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);
	dy1 = -dx*sin(theta - Pi/2) + dy*cos(theta - Pi/2);
	if(dy1<=0.57735*dx1&&dy1<=-0.57735*dx1)
		/////////////////////////////////////////////////////////////
		//	if(robot->x > 5+(-line_b2c.b*robot->y-line_b2c.c)/line_b2c.a)//)
	{
		if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)
		{
			if(cs_pt1.y<cs_pt2.y)
				ToPositionPD(robot,cs_pt1,90,15+qiusubi*ballCharacter.velocity,pSpeed);
			//ToPositionN(robot,cs_pt1,65,pSpeed);
			//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
			else 
				ToPositionPD(robot,cs_pt2,90,15+qiusubi*ballCharacter.velocity,pSpeed);
			//ToPositionN(robot,cs_pt2,65,pSpeed);
			//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
		}
		else
		{
			if(cs_pt1.y > cs_pt2.y)
				ToPositionPD(robot,cs_pt1,90,15+qiusubi*ballCharacter.velocity,pSpeed);
			//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
			else
				ToPositionPD(robot,cs_pt2,90,15+qiusubi*ballCharacter.velocity,pSpeed);
			//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
		}
	}
	else if(dy1<=0.57735*dx1||dy1<=-0.57735*dx1)
	{
		cs_circle1.x = ball.x;
		cs_circle1.y = ball.y;
		cs_circle1.r = 10;
		cn_LineCircleCross(&line_b2d,&cs_circle1,&cs_pt1,&cs_pt2);
		if(cs_pt1.x<cs_pt2.x)
			ToPositionPD(robot,cs_pt1,90,15+qiusubi*ballCharacter.velocity,pSpeed);
		//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
		else
			ToPositionPD(robot,cs_pt2,90,15+qiusubi*ballCharacter.velocity,pSpeed);
		//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
	}
	//	else//球在车与对方球门之间
	if(dy1>0)
	{
		dbPOINT cs_robot;
		cs_robot.x = robot->x;
		cs_robot.y = robot->y;
		if(cn_2PointsDist(ball,cs_robot)>35)//远端时跑圆切点
		{
			CIRCLEFORMULATION cs_circle2;//所跑圆
			CIRCLEFORMULATION cs_circle3;//辅助圆
			dbPOINT temptargetPt1,temptargetPt2;
			cs_circle3.x = robot->x;
			cs_circle3.y = robot->y;
			if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)
			{
				if(cs_pt1.y<cs_pt2.y)
				{
					cs_circle2.x = cs_pt1.x;
					cs_circle2.y = cs_pt1.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt1,cs_robot)*cn_2PointsDist(cs_pt1,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
				else 
				{
					cs_circle2.x = cs_pt2.x;
					cs_circle2.y = cs_pt2.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt2,cs_robot)*cn_2PointsDist(cs_pt2,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
			}
			else
			{
				if(cs_pt1.y > cs_pt2.y)
				{
					cs_circle2.x = cs_pt1.x;
					cs_circle2.y = cs_pt1.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt1,cs_robot)*cn_2PointsDist(cs_pt1,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
				else
				{
					cs_circle2.x = cs_pt2.x;
					cs_circle2.y = cs_pt2.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt2,cs_robot)*cn_2PointsDist(cs_pt2,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
			}
			cn_2CirclesCross(&cs_circle2,&cs_circle3,&temptargetPt1,&temptargetPt2);
			if(cn_2PointsDist(temptargetPt1,ball)<cn_2PointsDist(temptargetPt2,ball))
			{
				ToPositionPD(robot,temptargetPt1,70,20,pSpeed);
			}
			else
			{
				ToPositionPD(robot,temptargetPt2,70,20,pSpeed);
			}
		}
		else
		{
			CS_CurveShoot(IfEndprocess,robot,ball,directionpt,samespeed,pSpeed);
		}
	}
	return 1;
}
******************************/

int CDecisionMakingx::GetWarInformation(CRect rect, dbPOINT *car, int &num, bool kind)
{
	//OpponentRobot[5]对方车
	
	dbPOINT oppcar[12],mycar[12],testcar[12];
	double a,b,c,d;
	
	for(int i=1 ;i<6;i++)
	{
		oppcar[i].x = 0.0;
		oppcar[i].y = 0.0;
		mycar[i].x = 0.0;
		mycar[i].y = 0.0;
		testcar[i].x = Robot[i].x;
		testcar[i].y = Robot[i].y;
		a = rect.left;
		b = rect.bottom;
		c = rect.right;
		d = rect.top;
		
	}
	
	num =1;
	
	for(int i=1;i<6;i++)
	{
		if(!kind)//false
		{
			if(OpponentRobot[i].x > rect.left && OpponentRobot[i].y > rect.bottom && 
				OpponentRobot[i].x < rect.right && OpponentRobot[i].y < rect.top)
			{
				oppcar[num].x = OpponentRobot[i].x;
				oppcar[num].y = OpponentRobot[i].y;
				num++;
			}
		}
		else
		{
			if(Robot[i].x > rect.left && Robot[i].y > rect.bottom &&
				Robot[i].x < rect.right && Robot[i].y < rect.top)
			{
				mycar[num].x = Robot[i].x;
				mycar[num].y = Robot[i].y;
				num++;
			}
		}
	}
	num--;
	
	//排序
	for(int i=1;i<=num;i++)
	{
		dbPOINT tempcar;
		tempcar.x =0.0;
		tempcar.y =0.0;
		int j=0;
		if(!kind)//对方车
		{
			for(j=2;j<= num;j++)
			{
				if(oppcar[j].x < oppcar[i].x)
				{
					tempcar.x = oppcar[i].x;
					tempcar.y = oppcar[i].y;
					
					oppcar[i].x = oppcar[j].x;
					oppcar[i].y = oppcar[j].y;
					
					oppcar[j].x = tempcar.x;
					oppcar[j].y = tempcar.y;
				}
			}
		}
		else//我方车
		{
			for(j =2;j<= num;j++)
			{
				if(mycar[j].x < mycar[i].x)
				{
					tempcar.x = mycar[i].x;
					tempcar.y = mycar[i].y;
					
					mycar[i].x = mycar[j].x;
					mycar[i].y = mycar[i].y;
					
					mycar[j].x = tempcar.x;
					mycar[j].y = tempcar.y;	
				}
			}
		}	
	}
	if(!car)
		return num;
	else
	{
		if(kind)
		{
			for(int i =1;i<=num;i++)
			{
				car[i].x = mycar[i].x;
				car[i].y = mycar[i].y;
			}
		}
		else
		{
			for(int i = 1;i<num;i++)
			{
				car[i].x = oppcar[i].x;
				car[i].y = oppcar[i].y;
			}
		}
		return num;
	}
}


//返回避障点 
/******************************
注释目的：测试函数有无用到
注释时间：2021-8-7

dbPOINT CDecisionMakingx::GetAvoidPoint(dbROBOTPOSTURE robot, 
										dbPOINT DirectionPt
										)//RobotInford* pOpponentRobots(从括号声明中取出，已被注释化)
{
	RobotInford* pOpponentRobots = OpponentRobot;
	
	//障碍物划分
	dbPOINT Obstacle[24];
	dbROBOTPOSTURE* pTemp;
	pTemp = pOpponentRobots;
	int i;
	
	for(i=1;i<=ROBOTAMOUNT;i++)
	{
		Obstacle[i].x = pTemp->x;
		Obstacle[i].y = pTemp->y;
		pTemp++;
	}
	for(int j=1;j<=ROBOTAMOUNT;j++)
	{
		if(Robot[j].x==robot.x&&Robot[j].y == robot.y)
			continue;
		else
		{
			Obstacle[i].x = Robot[j].x;
			Obstacle[i].y = Robot[j].y;
			i++;
		}
	}
	int count=0,flag[2*5];
	
	for(i=0;i<2*ROBOTAMOUNT;i++)
		flag[i] = 0;
	double d_Dist;
	for(i=1;i<2*ROBOTAMOUNT-1;i++)
	{
		for(int j=i+1;j<2*ROBOTAMOUNT;j++)
		{
			//两障碍物间距离
			d_Dist = cn_2PointsDist(Obstacle[i],Obstacle[j]);
			if(d_Dist<14)//6
			{
				//标记连接在一起的障碍物
				if(flag[i]==0&&flag[j]==0)//若都没有连接在一起的
				{
					flag[i] = flag[j] = count+1;
					count++;
				}
				else if(flag[i]!=0&&flag[j]!=0)//若都有连接在一起的，统一到标记值较小者
				{
					if(flag[i]>flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else	//此时则一个有连接在一起的，另一个没有任何连接
				{
					if(flag[i]==0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}
	
	//计算出各连接障碍物的中心点	
	dbPOINT CenterPt[11];
	for(i=0;i<11;i++)
	{
		CenterPt[i].x = 0;
		CenterPt[i].y = 0;
	}
	int i_Count[11],iGroup=0;
	for(i=0;i<count;i++)
		i_Count[i] = 0;
	for(i=1;i<2*ROBOTAMOUNT;i++)
	{
		if(flag[i]!=0)
		{
			CenterPt[flag[i]].x += Obstacle[i].x;
			CenterPt[flag[i]].y += Obstacle[i].y;
			i_Count[flag[i]]++;
			if(flag[i]>flag[i-1])
				iGroup = flag[i];
		}
	}
	
	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[11] ={12};
	for(i=1;i<=iGroup;i++)
	{
		CenterPt[i].x = CenterPt[i].x/i_Count[i];
		CenterPt[i].y = CenterPt[i].y/i_Count[i];
		radius[i] = 0;
		for(int j=1;j<=2*ROBOTAMOUNT;j++)
		{
			if(flag[j]==i&&radius[i]<cn_2PointsDist(Obstacle[j],CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j],CenterPt[i]);
			}
		}
		radius[i] = radius[i]+12;
	}
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 100;//用来记录障碍物
	dbPOINT ORobot[2*5];
	
	trantheta = atan2(DirectionPt.y-robot.y,DirectionPt.x-robot.x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - Pi/2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for(i=1;i<2*ROBOTAMOUNT;i++)
	{
		if(flag[i]!=0)
		{
			dx = CenterPt[flag[i]].x - robot.x;
			dy = CenterPt[flag[i]].y - robot.y;
		}
		else
		{
			dx = Obstacle[i].x - robot.x;
			dy = Obstacle[i].y - robot.y;
		}
		ORobot[i].x = dx*cos(trantheta) + dy*sin(trantheta);
		ORobot[i].y = -dx*sin(trantheta) + dy*cos(trantheta);
		if(fabs(ORobot[i].x)< radius[flag[i]]&&ORobot[i].y>0&&ORobot[i].y<temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	/////////////////////////避障办法//////////////////////////////////////////
	if(k<2*ROBOTAMOUNT&&temp>0&&temp+5<distRobot2Pt(robot,DirectionPt))
	{
		dbPOINT pt1,pt2,tranPt1,tranPt2,TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x*cos(trantheta) - pt1.y*sin(trantheta) + robot.x;
		tranPt1.y = pt1.x*sin(trantheta) + pt1.y*cos(trantheta) + robot.y;
		tranPt2.x = pt2.x*cos(trantheta) - pt2.y*sin(trantheta) + robot.x;
		tranPt2.y = pt2.x*sin(trantheta) + pt2.y*cos(trantheta) + robot.y;
		if(ORobot[k].x>=0)
		{
			TargetPt.x = tranPt1.x;
			TargetPt.y = tranPt1.y;
			bWhitchPt = true;
		}
		else
		{
			TargetPt.x = tranPt2.x;
			TargetPt.y = tranPt2.y;
			bWhitchPt = false;
		}
		//出边界处理
		if( TargetPt.x<5 || TargetPt.x>wallright || TargetPt.y<5 || TargetPt.y>walltop-5)
		{
			if(bWhitchPt)
				bWhitchPt = false;
			else
				bWhitchPt = true;
		}
		//两点法避障
		dbPOINT TempPt1,TempPt2,TranTempPt1,TranTempPt2;
		if(bWhitchPt)
		{
			TempPt1.x = pt1.x;
			TempPt1.y = pt1.y - radius[flag[k]]*2/3;
			TempPt2.x = pt1.x;
			TempPt2.y = pt1.y + radius[flag[k]]*2/3;
			TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot.x;
			TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot.y;
			TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot.x;
			TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot.y;
		}
		else
		{
			TempPt1.x = pt2.x;
			TempPt1.y = pt2.y - radius[flag[k]]*2/3;
			TempPt2.x = pt2.x;
			TempPt2.y = pt2.y + radius[flag[k]]*2/3;
			TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot.x;
			TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot.y;
			TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot.x;
			TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot.y;
		}
		if(distRobot2Pt(robot,TranTempPt1)<10||TempPt1.y<0)
			return TranTempPt2;
		else
			return TranTempPt1;
	}
	else
	{
		return DirectionPt;
	}
}
****************************/


//强条件
//本函数目标:仅用于车在球后较好角度范围较好距离的条件下的兜球动作
/********************************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::FG_ToPositionNew(dbROBOTPOSTURE *robot,		//车位姿
									   ballInformation ball,		//球位置
									   dbPOINT directionpt,			//目标点
									   double samespeed,			//平动速度
									   int IfEndprocess,			//是否末端处理标志
									   dbLRWheelVelocity *pSpeed)	//返回轮速
{
	////////////////////////////////////////
	////////
	if(ballCharacter.proBall.x*ballCharacter.proBall.y!=0)
	{	
		ball.x=ballCharacter.proBall.x;
		ball.y=ballCharacter.proBall.y;
	}
	
	
	dbPOINT car,crossc90b2d,tmpdirectionpt,goal;
	LINEFORMULATION line_b2d,line_b2r,line_c90b2d;			//球到目标点联线，球到车联线
	double angle_b2d,angle_b2r,angle_b2d4b2c;				//与X轴夹角
	
	car.x=robot->x;		goal.x=400;
	car.y=robot->y;		goal.y=140;
	
	StdLineForm(ball,directionpt,&line_b2d);		//球到目标的直线
	angle_b2d=cn_LineAngle(&line_b2d);
	angle_b2d=cn_AngleTrimPI(angle_b2d)/Pi*180;
	if(angle_b2d>90) angle_b2d=180-angle_b2d;
	
	StdLineForm(ball,car,&line_b2r);				//球到车的直线
	angle_b2r=cn_LineAngle(&line_b2r);
	angle_b2r=cn_AngleTrimPI(angle_b2r)/Pi*180;
	if(angle_b2r>90) angle_b2r=180-angle_b2r;
	
	//过车垂直于球到目标点的交点对与直线
	cn_PointPerpendLine(car, ball,directionpt,&line_c90b2d,&crossc90b2d);
	
	
	//获得临时目标点
	tmpdirectionpt.x=(crossc90b2d.x+ball.x)/2;
	tmpdirectionpt.y=(crossc90b2d.y+ball.y)/2;
	
	angle_b2d4b2c=angle_b2d-angle_b2r;	//车的位置偏角
	
	//////////////////////////////////////
	///////球在射程中标志/////////
	bool fg_goodangle = false;
	dbPOINT rightdownpt,rightuppt,goalcrosspt;
	rightdownpt.x=400;	rightdownpt.y=111;
	rightuppt.x=400;	rightuppt.y=169;
	
	cn_2LinesCrossPoint(car, ball, rightdownpt, rightuppt, &goalcrosspt);
	
	if(goalcrosspt.y>=rightdownpt.y && goalcrosspt.y<rightuppt.y)
		fg_goodangle =true;
	
	///////////////////////////////////////
	double distc2b=cn_2PointsDist(car,ball);
	double tmepangle=fabs(robot->theta-Pi/2);
	
	////////////分情况处理
	
	//车在球前
	//情况一
	//角度不是太好时先挡一下球的动作  注意加强一下角度条件
	if(car.x-ball.x>-3 )//角度不好判据
	{
		//求回追角
		if(fabs(ballCharacter.angle>30)&&car.y<ballCharacter.proBall.y)
		{
			dbPOINT tmppoint;
			tmppoint.x=ballCharacter.proBall.x+8;
			tmppoint.y=ballCharacter.proBall.y-5;
			ToPositionPD(robot,tmppoint,90,30,pSpeed);
		}
		else if(fabs(ballCharacter.angle>30)&&car.y<ballCharacter.proBall.y)
		{
			dbPOINT tmppoint;
			tmppoint.x=ballCharacter.proBall.x+8;
			tmppoint.y=ballCharacter.proBall.y+5;
			ToPositionPD(robot,tmppoint,90,30,pSpeed);
		}
		else
			//CS_ToPositionNew(robot,ball,goal,2,pSpeed);
			ToPositionN(robot,ball,samespeed,pSpeed);
		
	}
	
	double Angle_e,Dx,Dy,Anglerb2target;//diserangle(从中取出)
	//计算机器人到目标点的角度
	Dx = directionpt.x - robot->x;
	Dy = directionpt.y - robot->y;
	
	//计算targetpt到车的角度
	Anglerb2target = atan2(Dy ,Dx);
	Anglerb2target = cn_AngleTrim2PI(Anglerb2target);
	
	//计算下个周期的目标角度
	double disiredAngle;
	disiredAngle = Anglerb2target;		//记录本次差角
	disiredAngle = cn_AngleTrim2PI(disiredAngle);
	Angle_e = disiredAngle - robot->theta;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	
	//情况二
	//车在后，并且在60度幅角范围内，并且在安全圆外面
	if(car.x<ball.x					&& 
		fabs(angle_b2d4b2c)<=60		&& 
		cn_2PointsDist(car,ball)>20 &&
		Angle_e<0.2)	//60度角内
	{
		//快速靠近球（重心法）跑临时目标点
		if(cn_2PointsDist(car,tmpdirectionpt)>7)
		{
			//务必使终点角度正对好球门
			//不待处理
			ToPositionN(robot,tmpdirectionpt,samespeed,pSpeed);
			//ToPositionPD(robot,tmpdirectionpt,samespeed,30,pSpeed);
			//ActiveToPositionN(robot,ballCharacter,samespeed,pSpeed);
		}
		
	}
	else if(car.x<ball.x)
	{
		dbPOINT frontball;
		
		frontball.x=ball.x+3*line_b2d.b/(line_b2d.a *line_b2d.a+line_b2d.b*line_b2d.b);
		frontball.y=ball.y+3*(-line_b2d.a)/(line_b2d.a*line_b2d.a+line_b2d.b*line_b2d.b);
		
		ToPositionN(robot,frontball,samespeed,pSpeed);
		//ToPositionPD(robot,tmpdirectionpt,samespeed,30,pSpeed);
		//ActiveToPositionN(robot,ballCharacter,samespeed,pSpeed);
	}
	
	//末端处理
	//EndProcess(IfEndprocess,robot,directionpt,ball,pSpeed);
	
	return 1;
}
******************************************/



int CDecisionMakingx::ToPositionM(dbROBOTPOSTURE* robot,dbPOINT directionpt, 
								  double samespeed, dbLRWheelVelocity* pSpeed)
{
	//--------------------------------------------------------
    if (samespeed >= 90)//70
	{
		samespeed=90;
	}
	//--------------------------------------------------------
	
	int vemax;
	vemax = 110;
	double dist;
	double Dx,Dy;
	double Anglerb2target;
	
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	//计算机器人到目标点的角度
	Dx = directionpt.x - robot->x;Dy = directionpt.y - robot->y;
	dist = sqrt(Dx*Dx+Dy*Dy);
	
	if(distRobot2Pt(*robot,directionpt)<30)
		samespeed = samespeed*distRobot2Pt(*robot,directionpt)/30;
	
	if(samespeed<ballCharacter.velocity*qiusubi+10)
		samespeed=ballCharacter.velocity*qiusubi+10;
	
	double kp4new;
	
	kp4new = 15.0;
	
	//计算targetpt到directionpt的角度
	Anglerb2target = atan2(Dy ,Dx);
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
	
	double ka,limitation,a;
	a = Pi*0.4;
	limitation = 100;
	ka=samespeed;
	double speed_e;
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e)>0)
			samespeed = ka*(a-fabs(Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Pi-Angle_e)>0)
			samespeed = ka*(a-fabs(Pi-Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(Angle_e - Pi)>0)
			samespeed = ka*(a-fabs(Angle_e - Pi))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		speed_e = Limit(speed_e,limitation);
		if(a-fabs(2*Pi - Angle_e)>0)
			samespeed = ka*(a-fabs(2*Pi - Angle_e))/a;
		else samespeed = 0;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	
	if(pSpeed->LeftValue>vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if(pSpeed->LeftValue<-vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if(pSpeed->RightValue<-vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if(pSpeed->RightValue>vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}
	robot->y = 180 - robot->y;
	robot->theta = 2*Pi - robot->theta;
	directionpt.y = 180 - directionpt.y;
	robot->theta = cn_AngleTrim2PI(robot->theta);
	return 1;
}


int CDecisionMakingx::position (dbROBOTPOSTURE *pRobot,dbPOINT Target,dbLRWheelVelocity *pSpeed)
{
	int kind=0;
	dbPOINT pt;
	pt.x=pRobot->x;
	pt.y=pRobot->y;
	
	if(pRobot->y > Robot[5].y)
	{	
		kind=1;
		pt.y=pt.y+8;
	}
	else
	{ 
		kind=2;
		pt.y=pt.y-8;
	}
	
	dbPOINT car5,cari;
	car5.x=Robot[5].x;	car5.y=Robot[5].y;
	cari.x=pRobot->x;	cari.y=pRobot->y;
	
	if(distRobot2Pt(*pRobot,pt)>3 && cn_2PointsDist(car5,cari)<20)
		ToPositionN(pRobot,pt,50,pSpeed);
	else
		ToPositionN(pRobot,Target,50,pSpeed);
	return 1;
}



int CDecisionMakingx::CS_ToPositiontoAngle(dbROBOTPOSTURE *robot, 
										   dbPOINT target, dbPOINT directionpt,
										   double samespeed, dbLRWheelVelocity *pSpeed)
{
    if (samespeed>=90)//85
	{
		samespeed=90;//85
	}
	
	dbPOINT cs_tempt,cs_pt1,cs_pt2;
	CIRCLEFORMULATION cs_circle1;
	LINEFORMULATION line_b2d,line_b2c;
	StdLineForm(target,directionpt,&line_b2d);
	
	cn_PointPerpendLine(target,&line_b2d,&line_b2c,&cs_tempt);
	
	cs_circle1.x = target.x;
	cs_circle1.y = target.y;
	cs_circle1.r = 18;		//12
	cn_LineCircleCross(&line_b2c,&cs_circle1,&cs_pt1,&cs_pt2);
	////////////////////可以减小绕行半径////////////////////////////////////
	double theta,dx,dy,dx1,dy1;
	theta = atan2(target.y-directionpt.y,target.x-directionpt.x);
	theta = cn_AngleTrim2PI(theta);
	dx = robot->x-target.x;
	dy = robot->y-target.y;
	dx1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);
	dy1 = -dx*sin(theta - Pi/2) + dy*cos(theta - Pi/2);
    int i=0;
	if(dy1<=0.57735*dx1&&dy1<=-0.57735*dx1)i=1;
	else if(dy1<=0.57735*dx1||dy1<=-0.57735*dx1)i=2;
    else i=3;
	if(dy1<=0.57735*dx1&&dy1<=-0.57735*dx1)//if(dy1<=0.57735*dx1&&dy1>=-0.57735*dx1) //一号区
		//if(robot->x > 5+(-line_b2c.b*robot->y-line_b2c.c)/line_b2c.a)//)
	{
		if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)//直线下
		{
			if(cs_pt1.y<cs_pt2.y)
			{
				if(distRobot2Pt(*robot,cs_pt1)>35)
				{
					ToPositionPD(robot,cs_pt1,75,15+qiusubi*ballCharacter.velocity,pSpeed);//90
					AvoidALLRobots(robot,cs_pt1,50,pSpeed);
				}
				else
				{
					ToPositionPD(robot,cs_pt1,60,15+qiusubi*ballCharacter.velocity,pSpeed);	//90
					//ToPositionN(robot,cs_pt1,65,pSpeed);
					//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
					//AvoidSelfRobots(robot,cs_pt1,80,pSpeed);	//70
					AvoidALLRobots(robot,cs_pt1,50,pSpeed);	//80
				}
			}
			else 
			{
				if(distRobot2Pt(*robot,cs_pt2)>35)
				{
					ToPositionPD(robot,cs_pt2,60,15+qiusubi*ballCharacter.velocity,pSpeed);//90
					AvoidALLRobots(robot,cs_pt2,60,pSpeed);//80
				}
				else
				{
					ToPositionPD(robot,cs_pt2,60,15+qiusubi*ballCharacter.velocity,pSpeed);//90
					//ToPositionN(robot,cs_pt2,65,pSpeed);
					//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
					//AvoidSelfRobots(robot,cs_pt2,80,pSpeed);//70
					AvoidALLRobots(robot,cs_pt2,60,pSpeed);//80
				}
			}
		}
		else//直线上
		{
			if(cs_pt1.y > cs_pt2.y)
			{
				
				if(distRobot2Pt(*robot,cs_pt1)>35)
				{
					ToPositionPD(robot,cs_pt1,75,15+qiusubi*ballCharacter.velocity,pSpeed);//90
					AvoidALLRobots(robot,cs_pt1,60,pSpeed);//80
				}
				else
				{
					ToPositionPD(robot,cs_pt1,60,15+qiusubi*ballCharacter.velocity,pSpeed);	//90
					//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
					//AvoidSelfRobots(robot,cs_pt1,70,pSpeed);
					AvoidALLRobots(robot,cs_pt1,60,pSpeed);	//70
				}
			}
			else
			{
				if(distRobot2Pt(*robot,cs_pt2)>35)
				{
					ToPositionPD(robot,cs_pt2,75,15+qiusubi*ballCharacter.velocity,pSpeed);//90
					AvoidALLRobots(robot,cs_pt2,60,pSpeed);//80
				}
				else
				{
					ToPositionPD(robot,cs_pt2,60,15+qiusubi*ballCharacter.velocity,pSpeed);	//90
					//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
					//AvoidSelfRobots(robot,cs_pt2,70,pSpeed);
					AvoidALLRobots(robot,cs_pt2,60,pSpeed);		//70
				}
				
			}
		}
	}
	//2号区
	else if(dy1<=0.57735*dx1||dy1<=-0.57735*dx1)//0.57735
	{
		cs_circle1.x = ball.x;
		cs_circle1.y = ball.y;
		cs_circle1.r = 12;
		cn_LineCircleCross(&line_b2d,&cs_circle1,&cs_pt1,&cs_pt2);
		if(cs_pt1.x<cs_pt2.x)
		{
			ToPositionPD(robot,cs_pt1,60,15+qiusubi*ballCharacter.velocity,pSpeed);	//100
			//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
			AvoidALLRobots(robot,cs_pt1,50,pSpeed);		//70
		}
		else
		{
			ToPositionPD(robot,cs_pt2,60,15+qiusubi*ballCharacter.velocity,pSpeed);	//100
			AvoidALLRobots(robot,cs_pt2,50,pSpeed);					//70
			//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
		}
	}
	else	//球在车与对方球门之间			//if(dy1>0)
	{
		dbPOINT cs_robot;
		cs_robot.x = robot->x;
		cs_robot.y = robot->y;
		
		//35
		if(cn_2PointsDist(target,cs_robot)>35)		//远端时跑圆切点
		{											
			CIRCLEFORMULATION cs_circle2;			//所跑圆
			CIRCLEFORMULATION cs_circle3;			//辅助圆
			
			dbPOINT temptargetPt1,temptargetPt2;
			cs_circle3.x = robot->x;
			cs_circle3.y = robot->y;
			if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)
			{
				if(cs_pt1.y<cs_pt2.y)
				{
					cs_circle2.x = cs_pt1.x;
					cs_circle2.y = cs_pt1.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt1,cs_robot)*cn_2PointsDist(cs_pt1,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
				else 
				{
					cs_circle2.x = cs_pt2.x;
					cs_circle2.y = cs_pt2.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt2,cs_robot)*cn_2PointsDist(cs_pt2,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
			}
			else
			{
				if(cs_pt1.y > cs_pt2.y)
				{
					cs_circle2.x = cs_pt1.x;
					cs_circle2.y = cs_pt1.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt1,cs_robot)*cn_2PointsDist(cs_pt1,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
				else
				{
					cs_circle2.x = cs_pt2.x;
					cs_circle2.y = cs_pt2.y;
					cs_circle2.r = 12;
					cs_circle3.r = sqrt(cn_2PointsDist(cs_pt2,cs_robot)*cn_2PointsDist(cs_pt2,cs_robot)
						-cs_circle2.r*cs_circle2.r);
				}
			}
			cn_2CirclesCross(&cs_circle2,&cs_circle3,&temptargetPt1,&temptargetPt2);
			
			
			
			if(temptargetPt1.x<temptargetPt2.x)
			{
				
				//ToPositionPD(robot,temptargetPt1,30,20,pSpeed);	//90
				if(distRobot2Pt(*robot,temptargetPt1)>35)
				{
					ToPositionPD(robot,temptargetPt1,75,15+qiusubi*ballCharacter.velocity,pSpeed);//90
					AvoidALLRobots(robot,temptargetPt1,60,pSpeed);//80
				}
				else
				{
					ToPositionM(robot,temptargetPt1,60,pSpeed);	
					
					if(distRobot2Pt(*robot,temptargetPt1)>35)
						AvoidALLRobots(robot,temptargetPt1,60,pSpeed);		//70
				}
				
			}
			else
			{
				if(distRobot2Pt(*robot,temptargetPt2)>35)
				{
					ToPositionPD(robot,temptargetPt2,75,15+qiusubi*ballCharacter.velocity,pSpeed);//90
					AvoidALLRobots(robot,temptargetPt2,60,pSpeed);//80
				}
				else
				{
					ToPositionM(robot,temptargetPt2,60,pSpeed);				//85
					if(distRobot2Pt(*robot,temptargetPt2)>35)
						AvoidALLRobots(robot,temptargetPt2,60,pSpeed);		//70
				}
			}
		}
		else
		{
			//CS_CurveShoot(IfEndprocess,robot,ball,directionpt,samespeed,pSpeed);
			//TurnToPointPD(robot,directionpt,0,pSpeed);
			CS_ToptAngle(robot, target,directionpt, 50,pSpeed);
		}
	}
	
	return 1;
}


int CDecisionMakingx::CS_ToptAngle(dbROBOTPOSTURE *robot, dbPOINT target, dbPOINT directionpt, double samespeed, dbLRWheelVelocity *pSpeed)
{
    dbPOINT	cs_robot,cs_middlePt,cs_circlePt,cs_tempt;//,cs_ball,cs_ball1,cs_ball2;
	double kp4new,vemax;//k1,k2,
	double Angle_e,disiredAngle,robotangle;
	
	
	samespeed=50;
	
	//samespeed+=10;
	kp4new = 15.0;//
	vemax = 110;
	cs_robot.x = robot->x;
	cs_robot.y = robot->y;
	cs_middlePt.x = (robot->x+target.x)/2;
	cs_middlePt.y = (robot->y+target.y)/2;
	
	LINEFORMULATION  line_b2d,line_b2c,line_b2r,line_m2c;
	StdLineForm(target,directionpt,&line_b2d);
	StdLineForm(target,cs_robot,&line_b2r);
	
	cn_PointPerpendLine(cs_middlePt,&line_b2r,&line_m2c,&cs_tempt);
	cn_PointPerpendLine(target,&line_b2d,&line_b2c,&cs_tempt);
	//	cn_2LinesCrossPoint(&line_m2c,&line_b2c,&cs_circlePt);
	
	if(cn_2LinesCrossPoint(&line_m2c,&line_b2c,&cs_circlePt)==-1)
	{
		disiredAngle = atan2(target.y-robot->y,target.x-robot->x);
		disiredAngle = cn_AngleTrim2PI(disiredAngle);
	}
	else
	{		
		if(robot->y != cs_circlePt.y)
			disiredAngle = atan((cs_circlePt.x-robot->x)/(robot->y-cs_circlePt.y));
		else
			disiredAngle = Pi/2;
		
		if(disiredAngle<0)
			disiredAngle = disiredAngle+Pi;//转换成【0，Pi】
		
		if(robot->y > (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)
		{
			if(robot->x < cs_circlePt.x)
				//	if((directionpt.x-ball.x)*(ball.x-robot->x)>0)
				disiredAngle = disiredAngle+Pi;
		}
		else
		{
			if(robot->x > cs_circlePt.x)
				//	if((directionpt.x-ball.x)*(ball.x-robot->x)<0)
				disiredAngle = disiredAngle+Pi;
		}
	}
	
	
	//////////////离球近时的限速////////////////////
	//	if(IfEndprocess>=0)
	//	{  
	double speed_e,la,ka;
	la = 0.5*Pi;
	ka = samespeed;
	/*	double cs_x1,cs_y1,cs_x2,cs_y2,af_b2c,af_r2c,delta;
	cs_x1 = ball.x-cs_circlePt.x;
	cs_y1 = ball.y-cs_circlePt.y;
	cs_x2 = cs_robot.x-cs_circlePt.x;
	cs_y2 = cs_robot.y-cs_circlePt.y;
	af_b2c = atan2(cs_x1,cs_y1);
	af_b2c = cn_AngleTrim2PI(af_b2c);
	af_r2c = atan2(cs_x2,cs_y2);
	af_r2c = cn_AngleTrim2PI(af_r2c);
	
	  if(cs_circlePt.y>ball.y)
	  delta = af_b2c - af_r2c;
	  else
	delta = af_r2c - af_b2c;*/
	
	
	///////////////////////////////////////////////////////////////////////////////
	if(distRobot2Pt(*robot,target)<30 && target.x-robot->x>5)
	{
		ka = ka*distRobot2Pt(*robot,target)/30/*+10*/;	//40+8
	}
	else
	{
		ka=samespeed;
	}
	
	if(ka<ballCharacter.velocity*qiusubi+5)
		ka=ballCharacter.velocity*qiusubi+5;
	
	//	}
	//////////////////////////////////////////////////////////////////////
	
	///////////////////加上对球运动方向的预测///////////////////////////////
	if(ballCharacter.velocity>0.4)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
		double k1,k2;
		k1 = ballCharacter.velocity*24*cos(d_BallVelAngle)+ka*cos(disiredAngle);
		k2 = ballCharacter.velocity*24*sin(d_BallVelAngle)+ka*sin(disiredAngle);
		disiredAngle = atan2(k2,k1);
		disiredAngle = cn_AngleTrim2PI(disiredAngle);
		
		ka = sqrt(k1*k1+k2*k2);
		
		if(ka>90) 
			ka = 90;
	}
	////////////////////////////////////////////////////////////////////////////////
	
	robotangle = cn_AngleTrim2PI(robot->theta);
	//计算角度偏差
	Angle_e = robotangle-disiredAngle;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	//计算左右轮速度差并计算出左右轮速度
	
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		if(fabs(Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e))/la;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		if(fabs(Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Pi-Angle_e))/la;
		
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		if(fabs(Angle_e - Pi)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e - Pi))/la;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		if(fabs(2*Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(2*Pi - Angle_e))/la;
		
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	//限速                   （用处不大）
	if(pSpeed->LeftValue>vemax)
	{
		pSpeed->LeftValue = vemax;
		pSpeed->RightValue = pSpeed->LeftValue - fabs(speed_e);
	}
	if(pSpeed->LeftValue<-vemax)
	{
		pSpeed->LeftValue = -vemax;
		pSpeed->RightValue = pSpeed->LeftValue + fabs(speed_e);
	}
	if(pSpeed->RightValue<-vemax)
	{
		pSpeed->RightValue = -vemax;
		pSpeed->LeftValue = pSpeed->RightValue + fabs(speed_e);
	}
	if(pSpeed->RightValue>vemax)
	{
		pSpeed->RightValue = vemax;
		pSpeed->LeftValue = pSpeed->RightValue - fabs(speed_e);
	}
    return 1;
}

/***********************************************************
用途:识别自己机器人的卡死现象,并及时处理
缺点:不能应用于后防
作者:明晨
时间:2007/8/25
***********************************************************/
int CDecisionMakingx::AvoidSelfDeal(dbROBOTPOSTURE *robot, double samespeed, dbLRWheelVelocity *pSpeed)
{
	
	
	static int count=0;
	static int k=0;
    ////初步确定卡死的车/////////////////////////
	double dx1=0,dy1=0,dx=0,dy=0;
	int m=0;
	robot->theta = cn_AngleTrim2PI(robot->theta);
    for(int i=1;i<=ROBOTAMOUNT&&!count;i++)
	{   
		
		dx1 = Robot[i].x - robot->x;
		dy1 = Robot[i].y - robot->y;
		if(dx1==0&&dy1==0)
            continue;
        dx = dx1*cos(robot->theta - Pi/2) + dy1*sin(robot->theta - Pi/2);
		dy = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
		//以小车的正方向为Y轴
		if(fabs(dy)<10&&fabs(dx)<7)
		{
			k=i;
			count++;
			
		}
	}
    ////确认卡死现象////////////////////////////////////////// 
	if(k)
	{   
		dx1 = Robot[k].x - robot->x;
		dy1 = Robot[k].y - robot->y;
		dx = dx1*cos(robot->theta - Pi/2) + dy1*sin(robot->theta - Pi/2);
		dy = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
		if(fabs(dy)<10&&fabs(dx)<7)
			count++;
		else 
		{
			k=0;
			count=0;
		}
	}
	////处理卡死的小车/////////////////////////////////
	if(count>=20)
	{   
        if(dy<=0)
		{  
			if(dx>=0)
			{
				pSpeed->LeftValue = samespeed;
				pSpeed->RightValue = samespeed+30;
			}
			else
			{
				pSpeed->LeftValue = samespeed+30;
				pSpeed->RightValue = samespeed;
			}
		}
		else 
		{
            if(dx>=0)
			{
				pSpeed->LeftValue = -samespeed;
				pSpeed->RightValue = -samespeed-30;
			}
			else
			{
				pSpeed->LeftValue = -samespeed-30;
				pSpeed->RightValue = -samespeed;
			}
		}
	}
	return 1;
}
int CDecisionMakingx::Outofforbiddenzonezq(dbPOINT robotpt,CRect rect,int i,int sign,dbPOINT target,int *j,dbPOINT *pt)
{
    double a,b,c,d;
	int m;
	m=*j;
    //出禁区范围
    a = double(rect.left)-i;//-8
	b = double(rect.bottom)-i;//40
	c = double(rect.right)+i;//45
	d = double(rect.top)+i;//140
	//确定逃出点
    dbPOINT  targetteam[4];
	targetteam[0].x=rect.right;//37
	targetteam[0].y=d+i;//148
    targetteam[1].x=rect.right;//37
	targetteam[1].y=b-i;//32
	targetteam[2].x=c+i;//53
	targetteam[2].y=d-i;//132
    targetteam[3].x=c+i;//53
	targetteam[3].y=b+i;//48
    
	if(sign==0)
	{
		*pt=target;
	}
	//跑距离原始跑点最近的那个点
	else
	{
		dbPOINT  targetpt;
		targetpt=targetteam[0];
		for(int i=1;i<4;i++)
		{
			if(cn_2PointsDist(*pt, targetpt)>cn_2PointsDist(*pt, targetteam[i])) 
			{
				targetpt=targetteam[i];
			}
		}
		*pt=targetpt;
		//跑出原来的矩形的外边框再加8的新矩形框才算成功跑出
		if(robotpt.x<c&&robotpt.y<d&&robotpt.y>b)
		{
			m=1;
		}
		else
		{
			m=0;
		}
	}
    *j=m;
	//标记是否已经出禁区
    
    return 1;
}
/**************************************************************************
用途:避免进入禁区
缺点:
作者:张强
时间:2007/9/11
***************************************************************************/
int CDecisionMakingx::Aoidenterbiddenzone(dbPOINT robotpt, CRect rect, int i, dbPOINT* pt)
{
	double a = 0, b = 0, c = 0, d = 0;
	//出禁区范围
	a = rect.left;
	b = rect.bottom;
	c = rect.right;
	d = rect.top;
	dbPOINT pt1 = { 0,0 };
	pt1 = *pt;
	//如果机器人和跑点都在矩形同一边线的外侧，则直接退出
	if((robotpt.x>c&&pt1.x>c)||(robotpt.x<a&&pt1.x<a)||(robotpt.y>d&&pt1.y>d)||(robotpt.y<b&&pt1.y<b))
	{
		
	}
	else
	{
		//确定机器人与目标点的连线和给定区域的交点
		Formulation Line[4],robot2target;
		///////////////////////////////////////////
		StdLineForm(robotpt, pt1, &robot2target);
		///////////////////////////////////////////
		Line[0].a=0,Line[0].b=1,Line[0].c=-rect.top;
		Line[1].a=0,Line[1].b=1,Line[1].c=-rect.bottom;
		Line[2].a=1,Line[2].b=0,Line[2].c=-rect.left;
		Line[3].a=1,Line[3].b=0,Line[3].c=-rect.right;
		//////////////////////////////////////////////////
		//确定车点连线与矩形边框所在直线的交点
		int j=0,k=0; 
		dbPOINT allcrosspt[4];
		for(k=0;k<4;k++)
		{
			allcrosspt[k].x=0;
			allcrosspt[k].y=0;
		}
		for(k=0;k<4;k++)
		{   
			dbPOINT target;
			if(cn_2LinesCrossPoint(&Line[k], &robot2target, &target)==1)
			{
				allcrosspt[j]=target;
				j++;
			}
		}
		//确定在禁区内的危险交点
		dbPOINT crosspt[2];
		int sign=0;
		for(k=0;k<2;k++)
		{
			crosspt[k].x=0;
			crosspt[k].y=0;
		}
		for(k=0;k<4;k++)
		{
			if((rect.left-1.0)<=allcrosspt[k].x&&(rect.right+1.0)>=allcrosspt[k].x
				&&(rect.bottom-1.0)<=allcrosspt[k].y&&(rect.top+1.0)>=allcrosspt[k].y)
			{
				crosspt[sign]=allcrosspt[k];
				sign++;
			}
		}
		/////////////////////////////////////////////////////////////////////////////////
		//确定逃出点
		dbPOINT  targetteam[4];
		targetteam[0].x=c;
		targetteam[0].y=d+i;
		targetteam[1].x=c;
		targetteam[1].y=b-i;
		targetteam[2].x=c+i;
		targetteam[2].y=d+i;
		targetteam[3].x=c+i;
		targetteam[3].y=b-i;
		if(sign>=2)
		{
			dbPOINT  targetpt;
			targetpt=targetteam[0];
			for(k=1;k<4;k++)
			{
				if(cn_2PointsDist(pt1, targetpt)>cn_2PointsDist(pt1, targetteam[k])) 
				{
					targetpt=targetteam[k];
				}
			}
			pt1.x=targetpt.x;	
			//
			if((crosspt[0].x-rect.right)*(crosspt[1].x-rect.right)>0)
			{
				if(targetpt.y>90)
				{
					//pt1.y=b-i; 
					pt1=targetteam[3];
				}
				else
				{
					//pt1.y=d+i;
					pt1=targetteam[2];
				}
			}
			//pt1.x=targetpt.x;	
		}	
		*pt=pt1;		
	}
	//Aoidenterbiddenzone(robotpt,rect,5,pt);
	return 1;
}
//针对上一个避免进入禁区函数的改进
int CDecisionMakingx::AoidenterbiddenzoneLC(dbPOINT robotpt, CRect rect, int i, dbPOINT *pt)
{
	double a,b,c,d;
    //出禁区范围
    a = rect.left;
	b = rect.bottom;
	c = rect.right;
	d = rect.top;
    dbPOINT pt1;
	pt1=*pt;
	//如果机器人和跑点都在矩形同一边线的外侧，则直接退出
	if((robotpt.x>c&&pt1.x>c)||(robotpt.x<a&&pt1.x<a)||(robotpt.y>d&&pt1.y>d)||(robotpt.y<b&&pt1.y<b))
	{
		
	}
	else
	{
		//确定机器人与目标点的连线和给定区域的交点
		Formulation Line[4],robot2target;
		///////////////////////////////////////////
		StdLineForm(robotpt, pt1, &robot2target);
		///////////////////////////////////////////
		Line[0].a=0,Line[0].b=1,Line[0].c=-rect.top;
		Line[1].a=0,Line[1].b=1,Line[1].c=-rect.bottom;
		Line[2].a=1,Line[2].b=0,Line[2].c=-rect.left;
		Line[3].a=1,Line[3].b=0,Line[3].c=-rect.right;
		//////////////////////////////////////////////////
		//确定车点连线与矩形边框所在直线的交点
		int j=0,k=0; 
		dbPOINT allcrosspt[4];
		for(k=0;k<4;k++)
		{
			allcrosspt[k].x=0;
			allcrosspt[k].y=0;
		}
		for(k=0;k<4;k++)
		{   
			dbPOINT target;
			if(cn_2LinesCrossPoint(&Line[k], &robot2target, &target)==1)
			{
				allcrosspt[j]=target;
				j++;
			}
		}
		//确定在禁区内的危险交点
		dbPOINT crosspt[4];
		int sign=0;
		for(k=0;k<2;k++)
		{
			crosspt[k].x=0;
			crosspt[k].y=0;
		}
		for(k=0;k<4;k++)
		{
			if((rect.left-1.0)<=allcrosspt[k].x&&(rect.right+1.0)>=allcrosspt[k].x
				&&(rect.bottom-1.0)<=allcrosspt[k].y&&(rect.top+1.0)>=allcrosspt[k].y)
			{
				crosspt[sign]=allcrosspt[k];
				sign++;
			}
		}
		/////////////////////////////////////////////////////////////////////////////////
		//确定逃出点
		dbPOINT  targetteam[4];
		targetteam[0].x=c;
		targetteam[0].y=d+i;
		targetteam[1].x=c;
		targetteam[1].y=b-i;
		targetteam[2].x=c+i;
		targetteam[2].y=d+i;
		targetteam[3].x=c+i;
		targetteam[3].y=b-i;
		if(sign>1)/////////
		{
			dbPOINT  targetpt;
			targetpt=targetteam[0];
			for(k=1;k<4;k++)
			{
				if(cn_2PointsDist(pt1, targetpt)>cn_2PointsDist(pt1, targetteam[k])) 
				{
					targetpt=targetteam[k];
				}
			}
			if (pt1.x<c&&robotpt.x>c)
			{
				pt1.x=targetpt.x;	
			}
			//pt1.x=targetpt.x;
			if (pt1.x>c&&robotpt.x<c)
			{
				if (robotpt.y<=90)
				{
					pt1=targetteam[3];
				}
				else if(robotpt.y>90)
				{
					pt1=targetteam[2];
				}
			}
			if((crosspt[0].x-rect.right)*(crosspt[1].x-rect.right)>0)
			{
				if(targetpt.y>90)
				{
					//pt1.y=b-i; 
					pt1=targetteam[3];
				}
				else
				{
					//pt1.y=d+i;
					pt1=targetteam[2];
				}
			}
			//pt1.x=targetpt.x;	
		}	
		*pt=pt1;		
	}
	//Aoidenterbiddenzone(robotpt,rect,5,pt);
	return 1;

}



int CDecisionMakingx::choosebestpt(dbROBOTPOSTURE pRobotInford, BallInformation &ball, dbPOINT *pt)
{  
	//OpponentGoalKeeper
	//OpponentRobot[i]
	int i;
	dbPOINT robotpt,targetpt,targetpt1,targetpt2,directpt;
	robotpt.x=pRobotInford.x;//对应车号小车的场地物体浮点位姿信息
	robotpt.y=pRobotInford.y;
	targetpt.x=220;//球门中间
	targetpt.y=90;
	targetpt1.x=220;//球门上边界
	targetpt1.y=110;
	targetpt2.x=220;//球门下边界
	targetpt2.y=70;
	Formulation line,line1,line2;//定义直线
	////////////////////////////////////////////////////////////
	StdLineForm(robotpt, targetpt,&line);//车与目标点连线，车与球门中间
	StdLineForm(robotpt, targetpt1,&line1);//车与球门上边界点
	StdLineForm(robotpt, targetpt2,&line2);//车与球门下边界点
	///////////////////////////////////////////////////////////
	int sign1=0,sign2=0;//敌方车数量
	for(i=1;i<=5;i++)//查找在0到180范围外的敌方小车
	{
		if(OpponentRobot[i].x<180)
			continue;
		else//判断两个区间内敌方车的数量,区间1在区间2上方
		{
			if(((line1.a*OpponentRobot[i].x+line1.b*OpponentRobot[i].y)<-line1.c)&&
				((line.a*OpponentRobot[i].x+line.b*OpponentRobot[i].y)>=-line.c))	
			{//区间1，车与球门上边界连线以下，车与球门中间点连线以上
                sign1++;//有敌车，加1
			}
			if(((line2.a*OpponentRobot[i].x+line2.b*OpponentRobot[i].y)>-line2.c)&&
				((line.a*OpponentRobot[i].x+line.b*OpponentRobot[i].y)<=-line.c))
			{//区间2，车与球门下边界连线以上，与中间点连线以下。
                sign2++;
			}
		}
	}
	/////////////////////////////////////////////////////////////
	//选定目标点
	directpt.x=224;
	if(sign1<sign2)//区2中的敌方车多
	{ 
		directpt.y=100;
	}
	else if(sign1>sign2)//区1中的地方车多
	{
		directpt.y=80;
	}
	else//两个区敌方车一样多
	{
		if(OpponentGoalKeeper.y>=90)//从敌方守门员位置来判定，设置攻球目标点
			directpt.y=80;
		else
			directpt.y=100;
	}
	*pt=directpt;//返回设定好的目标点
	return 1;
}

int CDecisionMakingx::ToCatchBall(dbROBOTPOSTURE *robot, ballInformation ball, int IfEndprocess, 
								  dbLRWheelVelocity *pSpeed)
{
    dbPOINT target,shoot_target;//定义点
	shoot_target.x = 225;//射门目标点设为球门中心位置
	shoot_target.y = 90;
	
	/*dbPOINT fball;
	double d_BallVelAngle;
    d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
    fball.x = ballCharacter.velocity*qiusubi*cos(d_BallVelAngle)+ball.x;//24
	fball.y = ballCharacter.velocity*qiusubi*sin(d_BallVelAngle)+ball.y;
	*/
	
	dbPOINT fball;
	fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*0.5+ball.x;
	fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*0.5+ball.y;//预测球位置
	target.x = (robot->x+ball.x)/2;
	target.y = (robot->y+ball.y)/2;//设置目标点
	if(ballCharacter.velocity>0.5)
		ToPositionPD(robot,target,80,30+qiusubi*ballCharacter.velocity,pSpeed);
	else
        ToPositionPD(robot,target,80,30+qiusubi*ballCharacter.velocity,pSpeed);
	//	AvoidALLRobots(robot,target,70,pSpeed);
	if(IfEndprocess == 1)
	{
		New_EndProcess(1,robot,shoot_target,ball,pSpeed);
	}
	return 1;
}

//////////////////////////////////////////////////////////////////////
//函数名：新末端函数                                                //
//添加时间：2014.07.09                                              //
//备注：此函数为改进后的末端函数，而New_EndProcessLC为原来的末端函数//
//////////////////////////////////////////////////////////////////////
int CDecisionMakingx::New_EndProcess(int i,dbROBOTPOSTURE *pRobot, dbPOINT shoot_target,dbPOINT	ballPt,
									 dbLRWheelVelocity	*pSpeed)
{
	double s_speed=120*End_vxishu;
	static int time = 0;//当time=0时用于记录第一次进入函数的车的坐标
	static int endtimes=10;
	double weitiaoyuliang;
	weitiaoyuliang=0.017;//0.018
	int vxup=80;
	double	r,dist,distE,anglerb2ball,anglerb2target,angle1,angle2,angle3,angleball2target,maxe,maxd,maxspeed;
	dbPOINT rbPt,EGoal;

	maxspeed = 180*End_vxishu;//180(调试中)
	EGoal.x = wallright + 3;
	EGoal.y = walltop/2;
	
	maxd = 10;//10;//10;// 12
	maxe = 3;//3;	//2.8;3.2
	//	if(Flag_run == 1)//特殊处理
	//		maxd = 50;
	r = 3.7;
	dist = distRobot2Pt(*pRobot,ballPt);//求出球和小车的距离
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	anglerb2ball = Getpt2ptAngle(rbPt,ballPt);//小车指向球的方向
	anglerb2target = Getpt2ptAngle(rbPt,EGoal);//小车指向目标的方向
	angleball2target = Getpt2ptAngle(ballPt,shoot_target);//球到目标方向
	
	angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);
	
	if(angle1>Pi)//（-Pi~Pi）
		angle1 =angle1 - 2*Pi;
	
	angle2 = cn_AngleTrim2PI(pRobot->theta);
	angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	
	EndProcessFlag = 0;
	//int timelimit;
	//timelimit=48;//40;//39//////////45the best in lab//49
	//     double kp=16;
	
	distE = fabs(dist*sin(angle3));

	//FILE *fp;
	//fp = fopen("speed.txt","a+");
		
	//球和车距离很近，球在车的轨迹范围内 （即车带稳球时）
	if((i>0 && dist<=maxd && distE<=maxe)||(endtimes<10))//&&i>0
	{
		double anglelimit,anglet1,anglet2,anglet3,kk;
		
		//kk =0.95;///比赛时，可以做适量的微调；
		kk=1.00;

		//随着机器人接近对方球门，对角度极限的要求更加严格，角度极限随时间的增加而变大
		anglelimit = (150-pRobot->x )/150*Pi*.15 + Pi*.2+time*0.006*Pi;
		if(anglelimit>Pi*0.4)
			anglelimit = Pi*0.4;

		dbPOINT pt1,pt2;
		pt1.x = pt2.x = wallright;
		
		if(OpponentGoalKeeper.y!=0)
		{
			if(OpponentGoalKeeper.y>90)
			{
				pt1.y = CENTER_Y;
				pt2.y = CENTER_Y-20;
			}
			else
			{
				pt1.y = CENTER_Y+20;
				pt2.y = CENTER_Y;
			}
		}
		else
		{
			pt1.y = CENTER_Y+20;
			pt2.y = CENTER_Y-20;
		}

		//确定anglexishu
		double anglexishu;
		if(time==0)
		{
			endprocessV=fabs(qiusubi*ballCharacter.velocity);
			endprocessrobot.x=pRobot->x;
			endprocessrobot.y=pRobot->y;
		}
		if (cn_2PointsDist(shoot_target,endprocessrobot)>110)
		{
			anglexishuA=0.000871;//0.0017;
			anglexishuC=0.75;//0.6465;0.772
		}
		else
		{
			anglexishuA=0.000871;//0.0017;
			anglexishuC=0.77;//0.6465;0.772
		}

		anglexishu=(anglexishuA*cn_2PointsDist(shoot_target,endprocessrobot)+anglexishuC)-weitiaoyuliang;

		if(anglexishu>=1)
		{
			anglexishu=1;
		}
		
		/////车带稳球且正面向球，//////
		if(angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)
		{
			if(time<timelimit)
				time++;
			//计算角度
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1));
			if(anglet1>Pi)//(-Pi~Pi)
				anglet1 -=2*Pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2));
			if(anglet2>Pi)//(-Pi~Pi)
				anglet2 -=2*Pi;
			//取角度中较小者
			if(fabs(anglet1)>fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);
			
			if(anglek>Pi)//(-Pi~Pi)
				anglek -=2*Pi;
			
			if(anglet3<anglelimit||anglet1*anglet2<0)
			{
				if(anglek>0)//右拐；
				{
					if(anglek<Pi/2)
					{
						if (endprocessV>50*End_vxishu)
						{
							pSpeed->LeftValue =(90.0/timelimit)*time+endprocessV;
						}
						else
						    pSpeed->LeftValue =(90.0/timelimit)*time+50*End_vxishu;//endprocessV;//
						//限制最高速度
						if(pSpeed->LeftValue>s_speed)
							pSpeed->LeftValue=s_speed;
					}
 					else
 					{
 						pSpeed->LeftValue = 100;
 					}

					pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
					
					//左右轮速差别不能太大,否则不能将球带到目标点（会掉球）
 					if(pSpeed->RightValue < pSpeed->LeftValue*anglexishu)
 					{
 						pSpeed->RightValue=pSpeed->LeftValue*anglexishu;
 					}

 					//防止打滑
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek>=Pi/2)
					if(fabs(pSpeed->LeftValue-pSpeed->RightValue)/2>(vx+vxup)/((fabs(pSpeed->LeftValue)+fabs(pSpeed->RightValue))/2))
					{
						pSpeed->RightValue = sqrt(pSpeed->LeftValue*pSpeed->LeftValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
					}
				}

				else //左拐；
				{
					if(anglek>-Pi/2)
						//if(anglek<Pi/2)
					{	
						if (endprocessV>50*End_vxishu)
						{
							pSpeed->RightValue =(90.0/timelimit)*time+endprocessV;
						}
						else
						    pSpeed->RightValue =(90.0/timelimit)*time+50*End_vxishu;
						if(pSpeed->RightValue>s_speed)
							pSpeed->RightValue=s_speed;
					}
 					else
 					{
 						pSpeed->RightValue = 100;
 					}

					pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
					if(pSpeed->LeftValue<pSpeed->RightValue*anglexishu)
 					{
 						pSpeed->LeftValue=pSpeed->RightValue*anglexishu;
 					}
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek<=-Pi/2)
					if(fabs(pSpeed->RightValue-pSpeed->LeftValue)/2>(vx+vxup)/((fabs(pSpeed->LeftValue)+fabs(pSpeed->RightValue))/2))
					{
						pSpeed->LeftValue = sqrt(pSpeed->RightValue*pSpeed->RightValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);
					}	 
				}
				EndProcessFlag = 1;
			}
		}
		
		//////车带稳球且后面向球//////
		else if(angle3>0.8*Pi&&angle3<1.2*Pi)//&&i>0
		{
			
			if(time<timelimit)
				time++;
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target+Pi);
			//xue
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1)+Pi);
			if(anglet1>Pi)
				anglet1 -=2*Pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2)+Pi);
			if(anglet2>Pi)
				anglet2 -=2*Pi;
			if(fabs(anglet1)>fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);	
			if(anglek>Pi)
				anglek -=2*Pi;
			if(anglet3<anglelimit||(anglet1*anglet2<0))
			{
				if(anglek>0)
				{
					if(anglek<Pi/2)
					{
						if (endprocessV>50*End_vxishu)
						{
							pSpeed->RightValue =(90.0/timelimit)*time+endprocessV;
						}
						else
						    pSpeed->RightValue =(90.0/timelimit)*time+50*End_vxishu;
						if(pSpeed->RightValue>s_speed)
							pSpeed->RightValue=s_speed;
					}
 					else
 					{
 						pSpeed->RightValue = 100;//+time*0.6;
 					}
		
					pSpeed->RightValue = -pSpeed->RightValue;
					pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);
 					if(fabs(pSpeed->LeftValue)<fabs(pSpeed->RightValue)*anglexishu)
 					{
 						pSpeed->LeftValue=pSpeed->RightValue*anglexishu;
 					}
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek>=Pi/2)
					
					if(fabs((pSpeed->RightValue*pSpeed->RightValue) - (pSpeed->LeftValue*pSpeed->LeftValue)) > 4*(vx+vxup))
					{
						pSpeed->LeftValue = -sqrt(pSpeed->RightValue*pSpeed->RightValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);	
					}	
				}
				else
				{
					if(anglek>-Pi/2)
						//if(anglek<Pi/2)
					{
						if (endprocessV>50*End_vxishu)
						{
							pSpeed->LeftValue =(90.0/timelimit)*time+endprocessV;
						}
						else
						    pSpeed->LeftValue =(90.0/timelimit)*time+50*End_vxishu;
						if(pSpeed->LeftValue>s_speed)
							pSpeed->LeftValue=s_speed;
					}
					
 					else
 					{
 						pSpeed->LeftValue = 100;
 					}

 					pSpeed->LeftValue = -pSpeed->LeftValue;
					pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
 					if(fabs(pSpeed->RightValue)<fabs(pSpeed->LeftValue)*anglexishu)
 					{
 						pSpeed->RightValue= pSpeed->LeftValue*anglexishu;
 					}
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek<=-Pi/2)
					if(fabs((pSpeed->RightValue*pSpeed->RightValue) - (pSpeed->LeftValue*pSpeed->LeftValue)) > 4*(vx+vxup))
					{
						pSpeed->RightValue = -sqrt(pSpeed->LeftValue*pSpeed->LeftValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
						
					}
				}
				EndProcessFlag = 1;	
			}
		}
        if(i>0 && dist<=maxd && distE<=maxe)
			endtimes=0;
		if(endtimes<10) endtimes++;
		
	}
	/////////////////////////////////////////////////////
	/////////////////////////////////////////////////////
	else
	{	       
		if(endtimes==10)
			time=0;	 
	}	
	
	
	//角度特别好的处理
	//正面向球
	if((angle3<Pi*0.2 && angle3>=0||angle3>Pi*1.8 && angle3<2*Pi) && fabs(angle1)<Pi*0.45 && distE<=maxe &&
		dist<=maxd && (angle2>=0 && angle2<=Pi*0.45||angle2>=Pi*1.55 && angle2<=2*Pi))
	{
		double temp;
		//temp是指机器人方向线与x=220的交点的y坐标
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		
		//直接高速角度方向快速前进
		if(OpponentGoalKeeper.y!=0)
		{
			if((OpponentGoalKeeper.y>90&&temp>=70.0+4.0&&temp<=OpponentGoalKeeper.y-8)||(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110.0-4.0))
			{
				if(ball.x>150)
					pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				else
				{
					//pSpeed->LeftValue = pSpeed->RightValue = 180-(150-ball.x)*0.6;
					pSpeed->LeftValue = pSpeed->RightValue = 180-(150-ball.x)*0.5;
				}
				EndProcessFlag = 1;	
			}
		}
		else
		{
			if(temp>=74&&temp<=106)
			{
				pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				EndProcessFlag = 1;	
			}             
		}
	}
	
	/////////后面向球//////////
	else if((angle3>Pi - Pi*0.2&&angle3<Pi+Pi*0.2)&&fabs(angle1)<Pi*0.45&&distE<=maxe&& dist<=maxd &&
		(angle2>=0.55*Pi&&angle2<=Pi*1.45))
	{
		double temp;
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		if(OpponentGoalKeeper.y!=0)
		{
			if((OpponentGoalKeeper.y>90 && temp>=70.0+4.0&&temp<=OpponentGoalKeeper.y-8)||
				(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110.0-4.0))
			{
				if(ball.x>150)
					pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				else
				{
					//pSpeed->LeftValue = pSpeed->RightValue = -(180 - (150-ball.x)*0.6);
					pSpeed->LeftValue = pSpeed->RightValue = -(180 - (150-ball.x)*0.5);
					
				}
				EndProcessFlag = 1;	
			}	
		}
		else
		{
			if(temp>=74 && temp<=106)
			{
				pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				EndProcessFlag = 1;	
			}             
		}
	}
	return 1;
}

//原来的末端函数
int CDecisionMakingx::New_EndProcessLC(int i,dbROBOTPOSTURE *pRobot, dbPOINT shoot_target,dbPOINT	ballPt,
									 dbLRWheelVelocity	*pSpeed)
{
	double s_speed=120;
	double a=0;
	static int time = 0;
	static int endtimes=10;
	double weitiaoyuliang;
	weitiaoyuliang=0.018;
	int vxup=80;
	double	r,dist,distE,anglerb2ball,anglerb2target,angle1,angle2,angle3,angleball2target,maxe,maxd,maxspeed;
	dbPOINT rbPt,EGoal;
	maxspeed = 180;//180(调试中)
	EGoal.x = wallright + 3;
	EGoal.y = walltop/2;
	
	maxd = 11;//9
	maxe = 3.5;	//2.8;3.2
	//	if(Flag_run == 1)//特殊处理
	//		maxd = 50;
	r = 3.7;
	dist = distRobot2Pt(*pRobot,ballPt);//求出球和小车的距离
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	anglerb2ball = Getpt2ptAngle(rbPt,ballPt);//小车指向球的方向
	anglerb2target = Getpt2ptAngle(rbPt,EGoal);//小车指向目标的方向
	angleball2target = Getpt2ptAngle(ballPt,shoot_target);//球到目标方向
	
	angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);
	
	if(angle1>Pi)//（-Pi~Pi）
		angle1 =angle1 - 2*Pi;
	
	angle2 = cn_AngleTrim2PI(pRobot->theta);
	angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	
	EndProcessFlag = 0;
	int timelimit;
	timelimit=40;
	//     double kp=16;
	
	distE = fabs(dist*sin(angle3));

	
	//球和车距离很近，球在车的轨迹范围内 （即车带稳球时）
	if((i>0 && dist<=maxd && distE<=maxe)||(endtimes<10))//&&i>0
	{
		double anglelimit,anglet1,anglet2,anglet3,kk;
		
		//kk =0.95;///比赛时，可以做适量的微调；
		kk=1.00;

		//随着机器人接近对方球门，对角度极限的要求更加严格，角度极限随时间的增加而变大
		anglelimit = (150-pRobot->x )/150*Pi*.15 + Pi*.2+time*0.006*Pi;
		if(anglelimit>Pi*0.4)
			anglelimit = Pi*0.4;

		dbPOINT pt1,pt2;
		pt1.x = pt2.x = wallright;
		
		if(OpponentGoalKeeper.y!=0)
		{
			if(OpponentGoalKeeper.y>90)
			{
				pt1.y = CENTER_Y;
				pt2.y = CENTER_Y-20;
			}
			else
			{
				pt1.y = CENTER_Y+20;
				pt2.y = CENTER_Y;
			}
		}
		else
		{
			pt1.y = CENTER_Y+20;
			pt2.y = CENTER_Y-20;
		}
		
		/////车带稳球且正面向球，//////
		
		if(angle3<Pi*0.2&&angle3>=0||angle3>Pi*1.8&&angle3<2*Pi)
		{
			double anglexishu;
			if(time==0)
			{
				endprocessV=fabs(qiusubi*ballCharacter.velocity);
				endprocessrobot.x=pRobot->x;
				endprocessrobot.y=pRobot->y;
			}
			
			//case 202测出：小车在不同轮速差下带稳球所跑的距离的关系式
			//anglexishu=((cn_2PointsDist(shoot_target,endprocessrobot)+718)/967)-weitiaoyuliang;
			anglexishu=(anglexishuA*cn_2PointsDist(shoot_target,endprocessrobot)+anglexishuC)-weitiaoyuliang;
			if(anglexishu>=1)
			{
				anglexishu=1;
			}
			a=anglexishu;
			
			if(time<timelimit)
				time++;
			//计算角度
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target);
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1));
			if(anglet1>Pi)//(-Pi~Pi)
				anglet1 -=2*Pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2));
			if(anglet2>Pi)//(-Pi~Pi)
				anglet2 -=2*Pi;
			//取角度中较小者
			if(fabs(anglet1)>fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);
			
			if(anglek>Pi)//(-Pi~Pi)
				anglek -=2*Pi;
			
			if(anglet3<anglelimit||anglet1*anglet2<0)
			{
				if(anglek>0)//右拐；
				{
					if(anglek<Pi/2)
					{
						pSpeed->LeftValue =(90.0/timelimit)*time+50.0;//endprocessV;//
						if(pSpeed->LeftValue>s_speed)
							pSpeed->LeftValue=s_speed;
					}
 					else
 					{
 						pSpeed->LeftValue = 100;
 					}
					pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
					
					//左右轮速差别不能太大
 					if(pSpeed->RightValue<pSpeed->LeftValue*anglexishu)
 					{
 						pSpeed->RightValue=pSpeed->LeftValue*anglexishu;
 					}
 					//防止打滑
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek>=Pi/2)
					if(fabs(pSpeed->LeftValue-pSpeed->RightValue)/2>(vx+vxup)/((fabs(pSpeed->LeftValue)+fabs(pSpeed->RightValue))/2))
					{
						pSpeed->RightValue = sqrt(pSpeed->LeftValue*pSpeed->LeftValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
					}
				}
				else //左拐；
				{
					if(anglek>-Pi/2)
						//if(anglek<Pi/2)
					{	
						pSpeed->RightValue =(90.0/timelimit)*time+50.0;//50
						if(pSpeed->RightValue>s_speed)
							pSpeed->RightValue=s_speed;
					}
 					else
 					{
 						pSpeed->RightValue = 100;
 					}
					pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
 					if(pSpeed->LeftValue<pSpeed->RightValue*anglexishu)
 					{
 						pSpeed->LeftValue=pSpeed->RightValue*anglexishu;
 					}
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek<=-Pi/2)
					if(fabs(pSpeed->RightValue-pSpeed->LeftValue)/2>(vx+vxup)/((fabs(pSpeed->LeftValue)+fabs(pSpeed->RightValue))/2))
					{
						pSpeed->LeftValue = sqrt(pSpeed->RightValue*pSpeed->RightValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);
					}	 
				}
				EndProcessFlag = 1;
			}
		}
		
		//////车带稳球且后面向球//////
		else if(angle3>0.8*Pi&&angle3<1.2*Pi)//&&i>0
		{
			double anglexishu;
			if(time==0)
			{
				endprocessV=fabs(qiusubi*ballCharacter.velocity);
				endprocessrobot.x=pRobot->x;
				endprocessrobot.y=pRobot->y;
			}
			//anglexishu=((cn_2PointsDist(shoot_target,endprocessrobot)+718)/967)-weitiaoyuliang;
			anglexishu=(anglexishuA*cn_2PointsDist(shoot_target,endprocessrobot)+anglexishuC)-weitiaoyuliang;
			if(anglexishu>=1)
			{
				anglexishu=1;
			}						
			a=anglexishu;

			
			if(time<timelimit)
				time++;
			double anglek;
			anglek = cn_AngleTrim2PI(pRobot->theta - anglerb2target+Pi);
			//xue
			anglet1 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt1)+Pi);
			if(anglet1>Pi)
				anglet1 -=2*Pi;
			anglet2 = cn_AngleTrim2PI(pRobot->theta - Getpt2ptAngle(rbPt,pt2)+Pi);
			if(anglet2>Pi)
				anglet2 -=2*Pi;
			if(fabs(anglet1)>fabs(anglet2))
				anglet3 = fabs(anglet2);
			else
				anglet3 = fabs(anglet1);	
			if(anglek>Pi)
				anglek -=2*Pi;
			if(anglet3<anglelimit||(anglet1*anglet2<0))
			{
				if(anglek>0)
				{
					if(anglek<Pi/2)
					{
						pSpeed->RightValue =(90.0/timelimit)*time+50.0;
						if(pSpeed->RightValue>s_speed)
							pSpeed->RightValue=s_speed;
					}
 					else
 					{
 						pSpeed->RightValue = 100;//+time*0.6;
 					}
					
					pSpeed->RightValue = -pSpeed->RightValue;
					pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);
 					if(fabs(pSpeed->LeftValue)<fabs(pSpeed->RightValue)*anglexishu)
 					{
 						pSpeed->LeftValue=pSpeed->RightValue*anglexishu;
 					}
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek>=Pi/2)
					
					if(fabs((pSpeed->RightValue*pSpeed->RightValue) - (pSpeed->LeftValue*pSpeed->LeftValue)) > 4*(vx+vxup))
					{
						pSpeed->LeftValue = -sqrt(pSpeed->RightValue*pSpeed->RightValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->LeftValue = pSpeed->RightValue*(Pi/2-kk*fabs(anglek))/(Pi/2);
						
					}
					
				}
				else
				{
					if(anglek>-Pi/2)
						//if(anglek<Pi/2)
					{
						pSpeed->LeftValue =(90.0/timelimit)*time+50.0;
						if(pSpeed->LeftValue>s_speed)
							pSpeed->LeftValue=s_speed;
					}
					
 					else
 					{
 						pSpeed->LeftValue = 100;
 					}
 					pSpeed->LeftValue = -pSpeed->LeftValue;
					
					pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;
 					if(fabs(pSpeed->RightValue)<fabs(pSpeed->LeftValue)*anglexishu)
 					{
 						pSpeed->RightValue= pSpeed->LeftValue*anglexishu;
 					}
					//if((endprocessrobot.x>=185&&endprocessrobot.y>=50&&endprocessrobot.y<=130)||anglek<=-Pi/2)
					if(fabs((pSpeed->RightValue*pSpeed->RightValue) - (pSpeed->LeftValue*pSpeed->LeftValue)) > 4*(vx+vxup))
					{
						pSpeed->RightValue = -sqrt(pSpeed->LeftValue*pSpeed->LeftValue-4*(vx+vxup));
					}
					if(ball.x>=175&&ball.y>40&&ball.y<140)
					{
						pSpeed->RightValue = pSpeed->LeftValue*(Pi/2-kk*fabs(anglek))/(Pi/2);//*fabs(cos(anglek))*kk;	
					}
				}
				EndProcessFlag = 1;	
			}
		}
        if(i>0 && dist<=maxd && distE<=maxe)
			endtimes=0;
		if(endtimes<10) endtimes++;
		
	}
	/////////////////////////////////////////////////////
	/////////////////////////////////////////////////////
	else
	{	       
		if(endtimes==10)
			time=0;	 
	}
	//角度特别好的处理
	//正面向球
	if((angle3<Pi*0.2 && angle3>=0||angle3>Pi*1.8 && angle3<2*Pi) && fabs(angle1)<Pi*0.45 && distE<=maxe &&
		dist<=maxd && (angle2>=0 && angle2<=Pi*0.45||angle2>=Pi*1.55 && angle2<=2*Pi))
	{
		double temp;
		//temp是指机器人方向线与x=220的交点的y坐标
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		
		//直接高速角度方向快速前进
		if(OpponentGoalKeeper.y!=0)
		{
			if((OpponentGoalKeeper.y>90&&temp>=70.0+4.0&&temp<=OpponentGoalKeeper.y-8)||(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110.0-4.0))
			{
				if(ball.x>150)
					pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				else
				{
					//pSpeed->LeftValue = pSpeed->RightValue = 180-(150-ball.x)*0.6;
					pSpeed->LeftValue = pSpeed->RightValue = 180-(150-ball.x)*0.5;
				}
				EndProcessFlag = 1;	
			}
		}
		else
		{
			if(temp>=74&&temp<=106)
			{
				pSpeed->LeftValue = pSpeed->RightValue = maxspeed;
				EndProcessFlag = 1;	
			}             
		}
	}
	
	/////////后面向球//////////
	else if((angle3>Pi - Pi*0.2&&angle3<Pi+Pi*0.2)&&fabs(angle1)<Pi*0.45&&distE<=maxe&& dist<=maxd &&
		(angle2>=0.55*Pi&&angle2<=Pi*1.45))
	{
		double temp;
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		if(OpponentGoalKeeper.y!=0)
		{
			if((OpponentGoalKeeper.y>90 && temp>=70.0+4.0&&temp<=OpponentGoalKeeper.y-8)||
				(OpponentGoalKeeper.y<=90 && temp>=OpponentGoalKeeper.y+8&&temp<=110.0-4.0))
			{
				if(ball.x>150)
					pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				else
				{
					//pSpeed->LeftValue = pSpeed->RightValue = -(180 - (150-ball.x)*0.6);
					pSpeed->LeftValue = pSpeed->RightValue = -(180 - (150-ball.x)*0.5);
					
				}
				EndProcessFlag = 1;	
			}	
		}
		else
		{
			if(temp>=74 && temp<=106)
			{
				pSpeed->LeftValue = pSpeed->RightValue = -maxspeed;
				EndProcessFlag = 1;	
			}             
		}
	}
	return 1;
}

//////////////////////////////////////////////////
//函数名：case 68中专用末端函数(直冲)           //
//添加时间：2014.07.13                          //
//备注：此函数只用于case 68中,相当于直冲函数    //
//////////////////////////////////////////////////
int CDecisionMakingx:: New_EndProcess68(dbROBOTPOSTURE *pRobot,dbPOINT	shoot_target,dbPOINT ballPt,dbLRWheelVelocity  *pSpeed)
{
	double s_speed=120;
	double	dist,distE,anglerb2ball,anglerb2target,angle1,angle2,angle3,angleball2target,maxspeed;
	dbPOINT rbPt,EGoal;
	maxspeed = 120;//180(调试中)
	EGoal.x = wallright + 3;
	EGoal.y = walltop/2;
	
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	anglerb2ball = Getpt2ptAngle(rbPt,ballPt);//小车指向球的方向
	anglerb2target = Getpt2ptAngle(rbPt,EGoal);//小车指向目标的方向
	angleball2target = Getpt2ptAngle(ballPt,shoot_target);//球到目标方向
	
	angle1 = cn_AngleTrim2PI(anglerb2ball - anglerb2target);
	
	if(angle1>Pi)//（-Pi~Pi）
		angle1 =angle1 - 2*Pi;
	
	angle2 = cn_AngleTrim2PI(pRobot->theta);
	angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	
	dist=distRobot2Pt(*pRobot,ballPt);
	distE = fabs(dist*sin(angle3));


	//角度特别好的处理
	//正面向球
	if(((angle3<Pi*0.1 && angle3>=0||angle3>Pi*1.9 && angle3<2*Pi) && fabs(angle1)<Pi*0.1 &&
		(angle2>=0 && angle2<=Pi*0.1||angle2>=Pi*1.9 && angle2<=2*Pi)) || 
		((angle2>=0 && angle2<=Pi*0.1||angle2>=Pi*1.9 && angle2<=2*Pi)&&dist<14&&distE<4&&rbPt.x<ballPt.x))
	{
		double temp;
		//temp是指机器人方向线与x=220的交点的y坐标
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		if (temp<107&&temp>73)
		{
			pSpeed->LeftValue = pSpeed->RightValue = maxspeed-dist*0.5;
			flag68to2=1;
		}	
	}
	
	//后面向球
	else if(((angle3>Pi - Pi*0.1 && angle3<Pi+Pi*0.1) && fabs(angle1)<Pi*0.1&&(angle2>=0.9*Pi&&angle2<=Pi*1.1)) ||
		((angle2>=0.9*Pi&&angle2<=Pi*1.1)&&dist<14&&distE<4&&rbPt.x<ballPt.x))
	{
		double temp;
		temp = pRobot->y+(wallright-pRobot->x)*tan(angle2);
		if (temp<107&&temp>73)
		{
			pSpeed->LeftValue = pSpeed->RightValue = -(maxspeed-dist*0.5);
			flag68to2=1;
		}
	}
	return 1;
}


int CDecisionMakingx::onezonehitball(dbROBOTPOSTURE *pRobot,dbPOINT	ballPt,dbLRWheelVelocity *pSpeed)
{
	double	dist,distE,anglerb2ball,angle2,angle3,maxe,maxd;
	dbPOINT rbPt;
	
	maxd = 12;//9
	maxe = 4.5;	//2.8;3.2
	dist = distRobot2Pt(*pRobot,ballPt);//求出球和小车的距离
	rbPt.x = pRobot->x;
	rbPt.y = pRobot->y;
	anglerb2ball = Getpt2ptAngle(rbPt,ballPt);//小车指向球的方向
	angle2 = cn_AngleTrim2PI(pRobot->theta);
	angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
	distE = fabs(dist*sin(angle3));
	if(dist<=maxd && distE<=maxe)//&&i>0
	{
		if(ballCharacter.velocity>0.3)
		{
			pSpeed->LeftValue=0;
			pSpeed->RightValue=0;
		}
		else
		{
			if(ball.y<90)
			{
				if(ball.y>pRobot->y)
				{
					pSpeed->LeftValue = 70;
					pSpeed->RightValue = -70;
				}
				else
				{
					pSpeed->LeftValue = -70;
					pSpeed->RightValue = 70;
				}
			}
			else
			{
				if(ball.y<pRobot->y)
				{
					pSpeed->LeftValue = -70;
					pSpeed->RightValue = 70;
				}
				else
				{
					pSpeed->LeftValue = 70;
					pSpeed->RightValue = -70;
				}
			}
		}
	}
	return 1;
}
int CDecisionMakingx::onezonehitballfyp(dbROBOTPOSTURE *pRobot,dbPOINT	ballPt,dbLRWheelVelocity *pSpeed,dbPOINT cs_pt)
{
		double	r,dist,distE,anglerb2ball,anglerb2target,angle1,angle2,angle3,angleball2target,maxe,maxd,maxspeed,angle4,angle5;
		dbPOINT rbPt,EGoal;
		double ball_vx;
		double ballangle1;
		ballangle1=ballCharacter.angle;
		ballangle1=cn_AngleTrim2PI(ballangle1);
		if (ballangle1>Pi)
		{
			ballangle1=ballangle1-2*Pi;
		}
		ballangle1=fabs(ballangle1);
		ball_vx=ballCharacter.velocity*cos(ballangle1);
      
		maxd = 25;//9
		maxe = 6;	//2.8;3.2
		dist = distRobot2Pt(*pRobot,ballPt);//求出球和小车的距离
		rbPt.x = pRobot->x;
		rbPt.y = pRobot->y;
		anglerb2ball = Getpt2ptAngle(rbPt,ballPt);//小车指向球的方向
		anglerb2target = Getpt2ptAngle(rbPt,cs_pt);
		angle2 = cn_AngleTrim2PI(pRobot->theta);
		angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
		angle4 = cn_AngleTrim2PI(angle2-anglerb2target);

		if(angle3>Pi)
			angle3 = 2*Pi  -  angle3;
		if(angle3>Pi/2)	
			angle3 = Pi - angle3;

		if(angle4>Pi)
			angle4 = 2*Pi  -  angle4;
	    if(angle4>Pi/2)
			angle4 = Pi - angle4;
		
		angle5 = cn_AngleTrim2PI(angle2-Pi/2);
		distE = fabs(dist*sin(angle3));

		angle3 = cn_AngleTrim2PI(angle2 - anglerb2ball);
		double k3;
		k3=1+fabs(ball_vx);
		if (k3>1.2)
		{
			k3=1.2;
		}
	
		if(dist<=maxd && distE<=maxe&&dist>9)//&&i>0
		{
           //if(ballCharacter.velocity>0.3)
		  // {
		//	   pSpeed->LeftValue=0;
		//	   pSpeed->RightValue=0;
		  // }
	//	   else
	//	   {
				   if(ball.y>pRobot->y)
				   {
					   if (cs_pt.y<=ball.y)
					   {
						    	if (angle3>=(Pi/2*3)&&angle3<=(2*Pi))
								{
									pSpeed->LeftValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;//28
									pSpeed->RightValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								}
								if (angle3>=(Pi/2)&&angle3<=Pi)
								{
									pSpeed->LeftValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
									pSpeed->RightValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								}
								if (angle3>=0&&angle3<=Pi/2)
								{
									pSpeed->LeftValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;
									pSpeed->RightValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								}
								if (angle3>=Pi&&angle3<=(Pi/2*3))
								{
									pSpeed->LeftValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
									pSpeed->RightValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								}
					   
					   }
					    if (cs_pt.y>=ball.y)
					   {
						    	if (angle3>=(Pi/2*3)&&angle3<=(2*Pi))
								{
									pSpeed->LeftValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
									pSpeed->RightValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								}
								if (angle3>=(Pi/2)&&angle3<=Pi)
								{
									pSpeed->LeftValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
									pSpeed->RightValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								}
								if (angle3>=0&&angle3<=Pi/2)
								{
									pSpeed->LeftValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
									pSpeed->RightValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								}
								if (angle3>=Pi&&angle3<=(Pi/2*3))
								{
									pSpeed->LeftValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
									pSpeed->RightValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								}		   
					   }	   
				   }
				   else
				   {
					   if (cs_pt.y<=ball.y)
					   {
						    if (angle3>=(Pi/2*3)&&angle3<=(2*Pi))
							{
								pSpeed->LeftValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								pSpeed->RightValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
							}
							if (angle3>=(Pi/2)&&angle3<=Pi)
							{
								pSpeed->LeftValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								pSpeed->RightValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
							}
							if (angle3>=0&&angle3<=Pi/2)
							{
								pSpeed->LeftValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								pSpeed->RightValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
							}
							if (angle3>=Pi&&angle3<=(Pi/2*3))
							{
								pSpeed->LeftValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								pSpeed->RightValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
							}
					   }
					    if (cs_pt.y>=ball.y)
					   {
						   if (angle3>=(Pi/2*3)&&angle3<=(2*Pi))
							{
								pSpeed->LeftValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								pSpeed->RightValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;
							}
							if (angle3>=(Pi/2)&&angle3<=Pi)
							{
								pSpeed->LeftValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								pSpeed->RightValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
							}
							if (angle3>=0&&angle3<=Pi/2)
							{
								pSpeed->LeftValue = 2.5*k3-(qiusubi+3)*ball_vx-dist/2;
								pSpeed->RightValue = -2.5*k3-(qiusubi+3)*ball_vx-dist/2;
							}
							if (angle3>=Pi&&angle3<=(Pi/2*3))
							{
								pSpeed->LeftValue = 2.5*k3+(qiusubi+3)*ball_vx+dist/2;
								pSpeed->RightValue = -2.5*k3+(qiusubi+3)*ball_vx+dist/2;
							}
					   }
				   }
		  // }
		}
		if(dist<=11&&distE<=maxe)
		{
			if (cs_pt.y>=ball.y)
			{
			  if ((angle3>=0&&angle3<=Pi/2)||(angle3<=(2*Pi)&&angle3>=(Pi/2*3)))
				{
					pSpeed->LeftValue = -2-qiusubi*ball_vx;
					pSpeed->RightValue = -8-qiusubi*ball_vx;
				}
				else
				{
					pSpeed->LeftValue = 8+qiusubi*ball_vx;
					pSpeed->RightValue = 2+qiusubi*ball_vx;
				}
			}
			if (cs_pt.y<=ball.y)
			{
			 	if ((angle3>=0&&angle3<=Pi/2)||(angle3<=(2*Pi)&&angle3>=(Pi/2*3)))
				{
					pSpeed->LeftValue = -8-qiusubi*ball_vx;
					pSpeed->RightValue = -2-qiusubi*ball_vx;
				}
				else
				{
					pSpeed->LeftValue = 2+qiusubi*ball_vx;
					pSpeed->RightValue = 8+qiusubi*ball_vx;
				}
			}
		}
		return 1;
}
double CDecisionMakingx::cn_PointToLineDistance(dbPOINT A, LINEFORMULATION *Line, double d)
{
    d = fabs(Line->a*A.x+Line->b*A.y+Line->c)/sqrt(Line->a*Line->a+Line->b*Line->b);
	return 1;
}

int CDecisionMakingx::New_toPosition(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed)
{
	Formulation up_Line,down_Line,mid_Line;
	dbPOINT Perpendpoint;
	dbPOINT cs_tempt,Pt,w_tempt;
	dbPOINT cs_pt1,cs_pt2;
	CIRCLEFORMULATION cs_circle;
	double ball_tar_dis;
	Pt.x=robot->x;
	Pt.y=robot->y;
	dbPOINT mid_oppgoalpoint;
	dbPOINT up_oppgoalpoint;
	dbPOINT dowm_oppgoalpoint;
	dbPOINT goal;
	goal.x = 230;
	goal.y = 90;
	
	up_oppgoalpoint.x=220;
	up_oppgoalpoint.y=110;
	dowm_oppgoalpoint.x=220;
	dowm_oppgoalpoint.y=70;
	mid_oppgoalpoint.x=230;
	mid_oppgoalpoint.y=90;
	
	//下界点与球的连线的垂线
	cn_PointPerpendLine(ball,ball,dowm_oppgoalpoint,&down_Line,&Perpendpoint);
	//上界点与球的连线垂线
	cn_PointPerpendLine(ball,ball,up_oppgoalpoint,&up_Line,&Perpendpoint);
	//门点与球的连线的垂线
	cn_PointPerpendLine(ball,ball,mid_oppgoalpoint,&mid_Line,&Perpendpoint);
	
	
	//坐标变换
	double theta,dx,dy,dx1,dy1;
	theta = atan2(ball.y-mid_oppgoalpoint.y,ball.x-mid_oppgoalpoint.x);
	theta = cn_AngleTrim2PI(theta);
	dx = Pt.x-ball.x;
	dy = Pt.y-ball.y;
	dy1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);
	dx1 = dx*sin(theta - Pi/2) -dy*cos(theta - Pi/2);
	if(dx1>0)
	{
		Formulation line_car,targetline;
		dbPOINT target,target1,virtual_ball,cs_tempt1,cs_tempt2;
		cs_circle.x = ball.x;
		cs_circle.y = ball.y;
		cs_circle.r = 20;	
		if(new_style_r==1)
			cs_circle.r = 35;
		if(new_style_r==2)
			cs_circle.r = 30;
		cn_LineCircleCross(&up_Line,&cs_circle,&cs_pt1,&cs_pt2);
		
		dx = cs_pt1.x-ball.x;
	       dy = cs_pt1.y-ball.y;
		   dy1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);
		   dx1 = dx*sin(theta - Pi/2) -dy*cos(theta - Pi/2);
           if(dx1<0)
		   {
			   cs_tempt1.x=cs_pt1.x - 12;
			   cs_tempt1.y=cs_pt1.y;
		   }
		   else
		   { 
			   cs_tempt1.x=cs_pt2.x - 12;
			   cs_tempt1.y=cs_pt2.y;
		   }
		   
           cn_LineCircleCross(&down_Line,&cs_circle,&cs_pt1,&cs_pt2);
		   dx = cs_pt1.x-ball.x;
		   dy = cs_pt1.y-ball.y;
		   dy1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);
		   dx1 = dx*sin(theta - Pi/2) -dy*cos(theta - Pi/2);
           if(dx1<0)
		   {
			   cs_tempt2.x=cs_pt1.x - 12;
			   cs_tempt2.y=cs_pt1.y;
		   }
		   else
		   {
			   cs_tempt2.x=cs_pt2.x - 12;
			   cs_tempt2.y=cs_pt2.y;
		   }
		   
           
		   cn_2PointPerpendLine(Pt,ball,&targetline,&target1);//求球与车的中垂线
		   
           cn_2LinesCrossPoint(&targetline, &mid_Line, &target);//求中垂线与中线垂线的交点
		   
           if(cn_2PointsDist(target , cs_tempt1)<cn_2PointsDist(target , cs_tempt2))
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
		dbPOINT target1,target2;
		
	       Formulation Line1,Line2,targetline;
		   double ball_robot_dis;
           cn_2PointPerpendLine(Pt,ball,&targetline,&cs_tempt);///球与车的连线的中垂线targetline
		   
		   StdLineForm(ball, dowm_oppgoalpoint, &Line1);     //下门点与球的连线
		   StdLineForm(ball, up_oppgoalpoint, &Line2);       //上门点与球的连线
		   cn_2LinesCrossPoint(&targetline, &Line1, &target1);//中垂线与Line1的交点
		   cn_2LinesCrossPoint(&targetline, &Line2, &target2);//中垂线与Line2的交点
		   //目标点矫正
		   
		   if(target1.x>ball.x)
		   {
			   ball_tar_dis=cn_2PointsDist(ball , target1);
			   cs_circle.x = ball.x;
			   cs_circle.y = ball.y;
			   cs_circle.r = ball_tar_dis;		
			   cn_LineCircleCross(&Line1,&cs_circle,&cs_pt1,&cs_pt2);
			   if(cn_2PointsDist(cs_pt1 , target1)>cn_2PointsDist(cs_pt2 , target1))
			   {
				   target1= cs_pt1;
			   }
			   else
			   {
				   target1= cs_pt2;
			   }
		   }
		   if(target2.x>ball.x)
		   {
			   ball_tar_dis=cn_2PointsDist(ball , target2);
			   cs_circle.x = ball.x;
			   cs_circle.y = ball.y;
			   cs_circle.r = ball_tar_dis;		
			   cn_LineCircleCross(&Line2,&cs_circle,&cs_pt1,&cs_pt2);
			   if(cn_2PointsDist(cs_pt1 , target2)>cn_2PointsDist(cs_pt2 , target2))
			   {
				   target2= cs_pt1;
			   }
			   else
			   {
				   target2= cs_pt2;
			   }
		   }
		   cn_2PointPerpendLine(target2,target1,&targetline,&w_tempt);//Line2与Line1的中点cs_tempt
		   cn_2Points_a_equalPoint(w_tempt, ball, 1.33, cs_tempt);	//取等份点
		   //限位处理
		   if(cn_2PointsDist(ball , cs_tempt)>50)
		   {
			   Formulation b2rline;
			   StdLineForm(ball, cs_tempt, &b2rline);
			   ball_tar_dis=45;
			   //求中点
			   cs_circle.x = ball.x;
			   cs_circle.y = ball.y;
			   cs_circle.r = ball_tar_dis;
			   cn_LineCircleCross(&b2rline,&cs_circle,&cs_pt1,&cs_pt2);
			   if(cn_2PointsDist(cs_tempt,cs_pt1 )<cn_2PointsDist(cs_tempt,cs_pt2 ))
			   {
				   cs_tempt=cs_pt1;
			   }
			   else
			   {
				   cs_tempt=cs_pt2;
			   }
		   }
		   if(cn_2PointsDist(ball,Pt)<20/*&&Flag_run != 1*/)//处理球横向跑时的情况
		   {
			   CS_CurveShoot(1,robot,ball,mid_oppgoalpoint,50,pSpeed);
			   return 1;
		   }
		   /*		   if(Flag_run == 1)//处理3区角度较好时的情况
		   { 
		   ToPositionPD1(robot,cs_tempt,60, 10+qiusubi*ballCharacter.velocity,pSpeed);//跟着球减速
		   New_EndProcess(1,robot,goal,ball,pSpeed);	
		   return 1;
	}*/
           ToPositionPD1(robot,cs_tempt,70, 15+qiusubi*ballCharacter.velocity,pSpeed);//跟着球减速
		   return 1;
	} 
	if(cs_tempt.x<6)
		cs_tempt.x=6;
	else if(cs_tempt.x>214)
		cs_tempt.x=214;
	if(cs_tempt.y<6)
		cs_tempt.y=6;
	else if(cs_tempt.y>174)
		cs_tempt.y=174;
	//  ToPositionN(robot,cs_tempt,60,pSpeed);
	ToPositionPD(robot,cs_tempt,95, 15+qiusubi*ballCharacter.velocity,pSpeed);
	
	return 1;
}
/************************************
注释目的：测试函数有无用到
注释时间：2021-8-7

int CDecisionMakingx::QuickCurve(dbROBOTPOSTURE *robot, ballInformation ball, dbLRWheelVelocity *pSpeed)
{
    double dx,dy,dx1,dy1;
	dx1 = ball.x - robot->x;
	dy1 = ball.y - robot->y;
	dx = dx1*cos(robot->theta - Pi/2) + dy1*sin(robot->theta - Pi/2);
	dy = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
	double R,V,V1,V2,t,t1;
	R = 3.75;//
	V = qiusubi*ballCharacter.velocity + 10;//
	V1 = 0.5;//
    V2 = 0;//
	t = 0.5;
	t1 = 0.5;
	
    if(distRobot2Pt(*robot,ball)<6.5&&ballCharacter.velocity<1.8)
	{
		if(ballCharacter.velocity>0.4)//可调
		{
			if(dx>0&&dy>=0)
			{
				pSpeed->LeftValue = V/R*(R + 3.75);
				pSpeed->RightValue = V/R*(R - 3.75);
			}
			else if(dx>0&&dy<0)
			{
				pSpeed->LeftValue = -V/R*(R + 3.75);
				pSpeed->RightValue = -V/R*(R - 3.75);
			}
			else if(dx<0&&dy>0)
			{
				pSpeed->LeftValue = V/R*(R - 3.75);
				pSpeed->RightValue = V/R*(R + 3.75);
			}
			else if(dx<0&&dy<0)
			{
				pSpeed->LeftValue = -V/R*(R - 3.75);
				pSpeed->RightValue = -V/R*(R + 3.75);
			}
			else
			{
				if(dx>0&&ball.y<90)
				{
					pSpeed->LeftValue = V/R*(R + 3.75);
					pSpeed->RightValue = V/R*(R - 3.75);
				}
				else if(dx>0&&ball.y>90)
				{
					pSpeed->LeftValue = -V/R*(R + 3.75);
					pSpeed->RightValue = -V/R*(R - 3.75);
				}
				else if(dx<0&&ball.y<90)
				{
					pSpeed->LeftValue = -V/R*(R - 3.75);
					pSpeed->RightValue = -V/R*(R + 3.75);
				}
				else
				{
					pSpeed->LeftValue = V/R*(R - 3.75);
					pSpeed->RightValue = V/R*(R + 3.75);
				}
			}
		}
        else
		{
            if(dx>0&&dy>0)
			{
				pSpeed->LeftValue = -V;
				pSpeed->RightValue = -V;
			}
			else if(dx>0&&dy<0)
			{
				pSpeed->LeftValue = V;
				pSpeed->RightValue = V;
			}
			else if(dx<0&&dy>0)
			{
				pSpeed->LeftValue = -V;
				pSpeed->RightValue = -V;
			}
			else if(dx<0&&dy<0)
			{
				pSpeed->LeftValue = V;
				pSpeed->RightValue = V;
			}
			else
			{
                if(dx>0&&ball.y<90)
				{
					pSpeed->LeftValue = -V;
					pSpeed->RightValue = -V;
				}
				else if(dx>0&&ball.y>90)
				{
					pSpeed->LeftValue = V;
					pSpeed->RightValue = V;
				}
				else if(dx<0&&ball.y<90)
				{
					pSpeed->LeftValue = V;
					pSpeed->RightValue = V;
				}
				else
				{
					pSpeed->LeftValue = -V;
					pSpeed->RightValue = -V;
				}
			}
			
			if(dx>=(3.75+2+t)&&dx<=(3.75+8)&&dy>=(3.75+2+t+t1)&&dy<=(3.75+8))
			{
				pSpeed->LeftValue = V1;
				//		 pSpeed->RightValue = 0;
				pSpeed->RightValue = V2;
			}
			if(dx>=(3.75+2+t)&&dx<=(3.75+8)&&dy<=-(3.75+2+t+t1)&&dy>=-(3.75+8))
			{
				pSpeed->LeftValue = -V1;
				//		 pSpeed->RightValue = 0;
				pSpeed->RightValue = -V2;
			}
			if(dx<=-(3.75+2+t)&&dx>=-(3.75+8)&&dy>=(3.75+2+t+t1)&&dy<=(3.75+8))
			{
				pSpeed->LeftValue = V2;
				//		 pSpeed->LeftValue = 0;
				pSpeed->RightValue = V1;
			}
            if(dx>=(3.75+2+t)&&dx<=(3.75+8)&&dy<=-(3.75+2+t+t1)&&dy>=-(3.75+8))
			{
				pSpeed->LeftValue = -V2;
				//		pSpeed->LeftValue = 0;
				pSpeed->RightValue = -V1;
			}
		}
	}
	return 1;
}
*******************************/
double CDecisionMakingx::cn_2PointPerpendLine(dbPOINT A, dbPOINT B, LINEFORMULATION *pResult, dbPOINT *pPointCross)
{
    dbPOINT Pt;
    Formulation b2rline,targetline;
    double ball_robot_dis;
    StdLineForm(A, B, &b2rline);
    ball_robot_dis=cn_2PointsDist(A , B);
    //求中点
	dbPOINT temppt,cs_pt1,cs_pt2;
    CIRCLEFORMULATION cs_circle;
	cs_circle.x = A.x;
	cs_circle.y = A.y;
	cs_circle.r = ball_robot_dis/2;		//12
	cn_LineCircleCross(&b2rline,&cs_circle,&cs_pt1,&cs_pt2);
    if(cn_2PointsDist(B,cs_pt1 )>2.5*cn_2PointsDist(A,cs_pt1 ))
	{
        temppt=cs_pt2;
	}
	else
	{
        temppt=cs_pt1;
	}
    return cn_PointPerpendLine(temppt,&b2rline,pResult,pPointCross);
}

double CDecisionMakingx::cn_2Points_a_equalPoint(dbPOINT A, dbPOINT B, double a, dbPOINT C)
{
    C.x = (B.x + a*A.x)/(1 + a);
	C.y = (B.y + a*A.y)/(1 + a);
	return 1;
}

int CDecisionMakingx::ToPositionPD1(dbROBOTPOSTURE *pROBOTPOSTURE, dbPOINT Target, double same_speed, double end_speed, dbLRWheelVelocity *pLRWheelVelocity)
{
    if (same_speed>=120)//90
	{
		same_speed=120;
	}
	int clock_sign,move_sign;
	double theta,theta_e1;//e1为当前角度误差
	static double theta_e2 = 0;//e2为上一周期角度误差
	double dx,dy,dx1,dy1,distance;
	double speed;
	
	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1 = Target.x - pROBOTPOSTURE->x;
	dy1 = Target.y - pROBOTPOSTURE->y;
	dx = dx1*cos(pROBOTPOSTURE->theta - Pi/2) + dy1*sin(pROBOTPOSTURE->theta - Pi/2);
	dy = -dx1*sin(pROBOTPOSTURE->theta - Pi/2) + dy1*cos(pROBOTPOSTURE->theta - Pi/2);
	
	dbPOINT robot;
	robot.x = pROBOTPOSTURE->x;
	robot.y = pROBOTPOSTURE->y;
	distance = cn_2PointsDist(robot,ball);
	if(distance > m_MoveParameter.max_distance)
		speed = same_speed;
	else if(ballCharacter.velocity>0.4)
	{
        speed =  sqrt(distance/m_MoveParameter.max_distance)*same_speed/0.8;
	}
	else 
		speed =  sqrt(distance/m_MoveParameter.max_distance)*same_speed/1.1;
	if(speed < end_speed) speed = end_speed;
	theta = atan2(dy,dx);	
	if(fabs(fabs(theta) - Pi/2) > m_AngleParameter.MaxAngle)
	{
		TurnToPointPD(pROBOTPOSTURE,Target,NOCLOCK,pLRWheelVelocity);
		pLRWheelVelocity->LeftValue /= 2.0;
		pLRWheelVelocity->RightValue /= 2.0;
		return 0;
	}
	///////////////////////加上对球运动方向的预测///////////////////////////////
	double disiredAngle;
	if(ballCharacter.velocity>0.4)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
		double k1,k2;
		k1 = ballCharacter.velocity*24*cos(d_BallVelAngle)+speed*cos(theta);
		k2 = ballCharacter.velocity*24*sin(d_BallVelAngle)+speed*sin(theta);
		disiredAngle = atan2(k2,k1);
		disiredAngle = cn_AngleTrim2PI(disiredAngle);
		
		speed = sqrt(k1*k1+k2*k2);
		
		if(speed>100) 
			speed = 100;
	}
	////////////////////////////////////////////////////////////////////////////////
	
	theta = cn_AngleTrim2PI(theta);
	if(theta <= Pi/2)//第一象限
	{
		move_sign = 1;
		clock_sign = 1;
		theta_e1 = Pi/2 - theta;
	}
	else if(theta <= Pi)//第二象限
	{
		move_sign = 1;
		clock_sign = -1;
		theta_e1 = theta - Pi/2;
	}
	else if(theta <= 3*Pi/2)//第三象限
	{
		move_sign = -1;
		clock_sign = 1;
		theta_e1 = 3*Pi/2 - theta;
	}
	else//第四象限
	{
		move_sign = -1;
		clock_sign = -1;
		theta_e1 = theta - 3*Pi/2;
	}
	
	pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
	pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1);
	
	
	//保存本周期角度误差，下一周期作微分用
	theta_e2 = theta_e1;
	return 0;
}

int CDecisionMakingx::AvoidALLRobotsM(dbROBOTPOSTURE *robot, dbPOINT directionpt, double samespeed, double endspeed, dbLRWheelVelocity *pSpeed)
{
    if (samespeed >= 100)
	{
		samespeed=100;	//55
	}
	
	//障碍物划分
	dbPOINT Obstacle[24]{0};
	int i;
	for(i=1;i<=ROBOTAMOUNT;i++)
	{
		Obstacle[i].x = OpponentRobot[i].x;
		Obstacle[i].y = OpponentRobot[i].y;
	}
	for(int j=1;j<=ROBOTAMOUNT;j++)
	{
		if(Robot[j].x==robot->x&&Robot[j].y == robot->y)
			continue;
		else
		{
			Obstacle[i].x = Robot[j].x;
			Obstacle[i].y = Robot[j].y;
			i++;
		}
	}
	int count=0,flag[10] = {0};
	double d_Dist;
	for(i=1;i<9;i++)
	{
		for(int j=i+1;j<=9;j++)
		{
			//两障碍物间距离
			d_Dist = sqrt((Obstacle[i].x-Obstacle[j].x)*(Obstacle[i].x-Obstacle[j].x)
				+(Obstacle[i].y-Obstacle[j].y)*(Obstacle[i].y-Obstacle[j].y));
			if(d_Dist<16)
			{
				//标记连接在一起的障碍物
				if(flag[i]==0&&flag[j]==0)
				{
					flag[i] = flag[j] = count+1;
					count++;
				}
				else if(flag[i]!=0&&flag[j]!=0)
				{
					if(flag[i]>flag[j])
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
				else
				{
					if(flag[i]==0)
						flag[i] = flag[j];
					else
						flag[j] = flag[i];
				}
			}
		}
	}
	
	//计算出连接障碍物的绕行半径，该值保存于radius[i]中
	double radius[6] = {15,15,15,15,15,15};//为11：11备用，5V5只需3个	12
	dbPOINT CenterPt[6] = {0};
	int i_Count[6] = {0},i_ORobotInformation[6] = {0};
	for(i=1;i<=9;i++)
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
	for(i=1;i<=4;i++)
	{
		CenterPt[i].x = CenterPt[i].x/i_Count[i];
		CenterPt[i].y = CenterPt[i].y/i_Count[i];
		radius[i] = 0;
		for(int j=1;j<=9;j++)
		{
			if(flag[j]==i && radius[i]<cn_2PointsDist(Obstacle[j],CenterPt[i]))
			{
				radius[i] = cn_2PointsDist(Obstacle[j],CenterPt[i]);
			}
		}
		radius[i] = radius[i]+12;
	}
	//绕开障碍物
	double trantheta,dx,dy,temp=200;
	int k = 100;	//用来记录障碍物
	dbPOINT Robot,ORobot[11];
	
	Robot.x = robot->x;
	Robot.y = robot->y;
	trantheta = atan2(directionpt.y-robot->y,directionpt.x-robot->x);
	trantheta = cn_AngleTrim2PI(trantheta);
	trantheta = trantheta - Pi/2;
	trantheta = cn_AngleTrim2PI(trantheta);
	for(i=1;i<=9;i++)
	{
		if(flag[i]!=0)
		{
			dx = CenterPt[flag[i]].x - robot->x;
			dy = CenterPt[flag[i]].y - robot->y;
		}
		else
		{
			dx = Obstacle[i].x - robot->x;
			dy = Obstacle[i].y - robot->y;
		}
		ORobot[i].x = dx*cos(trantheta) + dy*sin(trantheta);
		ORobot[i].y = -dx*sin(trantheta) + dy*cos(trantheta);
		if(fabs(ORobot[i].x)< radius[flag[i]]&&ORobot[i].y>0&&ORobot[i].y<temp)
		{
			temp = ORobot[i].y;
			k = i;
		}
	}
	/////////////////////////避障办法//////////////////////////////////////////
	if(k<=9&&temp>0&&temp+5<distRobot2Pt(*robot,directionpt))
	{
		dbPOINT pt1,pt2,tranPt1,tranPt2,TargetPt;
		BOOL bWhitchPt;
		pt1.x = ORobot[k].x - radius[flag[k]];
		pt2.x = ORobot[k].x + radius[flag[k]];
		pt1.y = pt2.y = ORobot[k].y;
		tranPt1.x = pt1.x*cos(trantheta) - pt1.y*sin(trantheta) + robot->x;
		tranPt1.y = pt1.x*sin(trantheta) + pt1.y*cos(trantheta) + robot->y;
		tranPt2.x = pt2.x*cos(trantheta) - pt2.y*sin(trantheta) + robot->x;
		tranPt2.y = pt2.x*sin(trantheta) + pt2.y*cos(trantheta) + robot->y;
		if(ORobot[k].x>=0)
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
		if( TargetPt.x<8 || TargetPt.x>212 || TargetPt.y<8 || TargetPt.y>172)
		{
			if(bWhitchPt)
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
		if(ORobot[k].y<20)
		{
			//两点法
			dbPOINT TempPt1,TempPt2,TranTempPt1,TranTempPt2;
			if(bWhitchPt)
			{
				TempPt1.x = pt1.x;
				TempPt1.y = pt1.y - radius[flag[k]]/2;
				TempPt2.x = pt1.x;
				TempPt2.y = pt1.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			else
			{
				TempPt1.x = pt2.x;
				TempPt1.y = pt2.y - radius[flag[k]]/2;
				TempPt2.x = pt2.x;
				TempPt2.y = pt2.y + radius[flag[k]]/2;
				TranTempPt1.x = TempPt1.x*cos(trantheta) - TempPt1.y*sin(trantheta) + robot->x;
				TranTempPt1.y = TempPt1.x*sin(trantheta) + TempPt1.y*cos(trantheta) + robot->y;
				TranTempPt2.x = TempPt2.x*cos(trantheta) - TempPt2.y*sin(trantheta) + robot->x;
				TranTempPt2.y = TempPt2.x*sin(trantheta) + TempPt2.y*cos(trantheta) + robot->y;
			}
			
			
			if(distRobot2Pt(*robot,TranTempPt1)<20)	//10
				//	ToPositionPD(robot,TranTempPt2,samespeed,30,pSpeed);
                ToPositionPD(robot,TranTempPt2,70,30,pSpeed);
			else
				//	ToPositionPD(robot,TranTempPt1,samespeed,30,pSpeed);
				ToPositionPD(robot,TranTempPt2,70,30,pSpeed);
			return 1;
		}
		else//单点法
		{
			//	ToPositionPD(robot,TargetPt,samespeed,30,pSpeed);
            ToPositionPD(robot,TargetPt,70,30,pSpeed);
		}
	}
	else
		ToPositionPD(robot,directionpt,samespeed+20,endspeed,pSpeed);
	//ToPositionN(robot,directionpt,50,pSpeed);
	   return 0;
	   return 1;
}

int CDecisionMakingx::New_QuickCurve(dbROBOTPOSTURE *robot, ballInformation ball, dbLRWheelVelocity *pSpeed)
{
    double dx,dy,dx1,dy1,dist,dbv;
	dbv=cn_AngleTrim2PI(ballCharacter.angle);
	dbPOINT fball;
	fball.x=ballCharacter.velocity*cos(dbv)*0+ball.x;
	fball.y=ballCharacter.velocity*sin(dbv)*0+ball.y;
	//转换坐标系，以小车指向为y轴
	dx1 = fball.x - robot->x;
	dy1 = fball.y - robot->y;
	dx = dx1*cos(robot->theta - Pi/2) + dy1*sin(robot->theta - Pi/2);
	dy = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
	dist = distRobot2Pt(*robot,fball);
	double R,V,V1,V2,V3,t,t1,angle;
	R = 3.75*3.0;//
	
	if(ballCharacter.velocity<=0.8)
		//V = qiusubi*ballCharacter.velocity + 4;//
		V=40;
	else
		//V = qiusubi*ballCharacter.velocity * 1.1;
		V=40;
	V1 = 15+qiusubi*ballCharacter.velocity;//20
    V2 = 0;//
	V3 = qiusubi*ballCharacter.velocity +10;
	//	t = 0.5;
	//	t1 = 0.5;
	angle = cn_AngleTrim2PI(ballCharacter.angle);
	
	int clock=1;
	dbPOINT directionpt;
	directionpt.x = 220;
	directionpt.y = 90;
	double angle1,angle2,angle3;
	angle1=cn_LineAngle(directionpt,oldBallPt[0]);
    angle2=cn_LineAngle(directionpt,oldBallPt[3]);
    angle3=cn_LineAngle(directionpt,oldBallPt[6]);
    if(angle3>angle2&&angle2>angle1)
		clock = 1;
	else if(angle1>angle2&&angle2>angle3)
		clock = -1;//相对世界坐标系是顺时针
	
    if(dist<10&&fabs(dx)<(3.75+2+4)&&fabs(dy)<3.75+8&&ballCharacter.velocity<2.0&&ballCharacter.velocity>0.6)
	{
		if(dist<9&&fabs(dx)<8.0&&fabs(dy)<3.75+2&&ballCharacter.velocity<2.0&&ballCharacter.velocity>0.6)
		{
			if(dist<9&&fabs(dx)>3.75+1.5&&fabs(dx)<8.0&&fabs(dy)<3.75+1&&ballCharacter.velocity>0.6)//可调
			{
				//if(angle>=Pi/2&&angle<=Pi)
				if(clock==-1)
				{
					if(dx>0)
					{
						pSpeed->LeftValue = V/R*(R + 3.75);
						pSpeed->RightValue = V/R*(R - 3.75);
					}
					else 
					{
						pSpeed->LeftValue = -V/R*(R - 3.75);
						pSpeed->RightValue = -V/R*(R + 3.75);
					}
				}
				//	if(angle>Pi&&angle<=3*Pi/2)
				if(clock==1)
				{
					if(dx>0)
					{
						pSpeed->LeftValue = -V/R*(R + 3.75);
						pSpeed->RightValue = -V/R*(R - 3.75);
					}
					else 
					{
						pSpeed->LeftValue = V/R*(R - 3.75);
						pSpeed->RightValue = V/R*(R + 3.75);
					}
				}
			}
			else if(fabs(dx)>3.75+1&&fabs(dx)<7.2&&fabs(dy)<=3.75+1&&ballCharacter.velocity>0.4&&
				ballCharacter.velocity<=0.6)
			{
				if(dx>0&&dy>0)
				{
					pSpeed->LeftValue = -V3;
					pSpeed->RightValue = -V3;
				}
				else if(dx>0&&dy<0)
				{
					pSpeed->LeftValue = V3;
					pSpeed->RightValue = V3;
				}
				else if(dx<0&&dy>0)
				{
					pSpeed->LeftValue = -V3;
					pSpeed->RightValue = -V3;
				}
				else if(dx<0&&dy<0)
				{
					pSpeed->LeftValue = V3;
					pSpeed->RightValue = V3;
				}
				else
				{
					if(dx>0&&ball.y<90)
					{
						pSpeed->LeftValue = -V3;
						pSpeed->RightValue = -V3;
					}
					else if(dx>0&&ball.y>90)
					{
						pSpeed->LeftValue = V3;
						pSpeed->RightValue = V3;
					}
					else if(dx<0&&ball.y<90)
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
		if(dist<10&&fabs(dx)>1&&fabs(dx)<=(3.75+2+3.5)&&fabs(dy)>(3.75+1)&&fabs(dy)<(3.75+2+6)&&
			ballCharacter.velocity<0.6)
		{
            if(dx>=(1)&&dx<=(3.75+2+3.5)&&dy>=(3.75)&&dy<=(3.75+8))
			{
				pSpeed->LeftValue = V1;
				//		 pSpeed->RightValue = 0;
				pSpeed->RightValue = V2;
			}
			if(dx>=(1)&&dx<=(3.75+2+3.5)&&dy<=-(3.75)&&dy>=-(3.75+8))
			{
				pSpeed->LeftValue = -V1;
				//		 pSpeed->RightValue = 0;
				pSpeed->RightValue = -V2;
			}
			if(dx<=-(1)&&dx>=-(3.75+2+3.5)&&dy>=(3.75)&&dy<=(3.75+8))
			{
				pSpeed->LeftValue = V2;
				//		 pSpeed->LeftValue = 0;
				pSpeed->RightValue = V1;
			}
			if(dx>=(1)&&dx<=(3.75+2+3.5)&&dy<=-(3.75)&&dy>=-(3.75+8))
			{
				pSpeed->LeftValue = -V2;
				//		pSpeed->LeftValue = 0;
				pSpeed->RightValue = -V1;
			}
		}
	}
	return 1;
}

/////////////边界上的ToPositionNew(),即带球跑点//////////////////
int CDecisionMakingx::hitwallCS_CurveShoot(int IfEndprocess, dbROBOTPOSTURE *robot, ballInformation ball, 
										   dbPOINT fball,dbPOINT directionpt,dbPOINT realdirectionpt, 
										   dbLRWheelVelocity	*pSpeed,int hitwall)
{
	dbPOINT	cs_robot,cs_middlePt,cs_circlePt,cs_tempt;//,cs_ball,cs_ball1,cs_ball2;
	double kp4new,vemax,samespeed;//k1,k2,
	double Angle_e,disiredAngle,robotangle;
    double dist;
	double bangle;
	bangle=cn_AngleTrim2PI(ballCharacter.angle);
	fball.x=ball.x;
	fball.y=ball.y;
	dist=distRobot2Pt(*robot,fball);
	
	if(dist<=35)
	{
		samespeed=68;
		//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*0.2+ball.x;
		//fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*0.2+ball.y;
	}
	else
	{
		samespeed=0.5*dist+50.5;
		//fball.x=ballCharacter.velocity*cos(ballCharacter.angle)*1+ball.x;
		//fball.y=ballCharacter.velocity*sin(ballCharacter.angle)*1+ball.y;
	}
	kp4new = 15.0;//
	vemax = 140;
	
	
	cs_robot.x = robot->x;
	cs_robot.y = robot->y;
	
	cs_middlePt.x = (cs_robot.x+fball.x)/2;
	cs_middlePt.y = (cs_robot.y+fball.y)/2;
	
	LINEFORMULATION  line_b2d,line_b2r,line_m2c;
	StdLineForm(fball,directionpt,&line_b2d);
	StdLineForm(fball,cs_robot,&line_b2r);
	
	cn_PointPerpendLine(cs_middlePt,&line_b2r,&line_m2c,&cs_tempt);
	cn_2LinesCrossPoint(&line_m2c,&line_b2d,&cs_circlePt);
	
	disiredAngle = atan2(cs_circlePt.y-robot->y,cs_circlePt.x-robot->x);
	
    double d1=distRobot2Pt(*robot,fball);
	double d2=fabs(distRobot2Pt(*robot,fball)*sin(robot->theta-cn_LineAngle(cs_robot,fball)));
	double angle_limit=0.2*Pi;
	double angle;
	angle=cn_AngleTrim2PI(robot->theta-cn_LineAngle(cs_robot,directionpt));
	if(angle>Pi)
		angle=Pi*2-angle;
	if(angle<angle_limit)
	{
		if(d1<12 && d2<3.5)//可适当调节  15  4.5
			disiredAngle=cn_LineAngle(cs_robot,fball);
	}
	
	double speed_e,la,ka;
	la = 0.5*Pi;
    ka = samespeed;
	
	//////////////离球近时的限速////////////////////
	if(IfEndprocess>=0)
	{	
		///////////////////////////////////////////////////////////////////////////////
		if(distRobot2Pt(*robot,fball)<35)//
		{	
            ka = ka*(distRobot2Pt(*robot,fball)/40)+10;
			ka=max(35,ka);	
        }
		else
		{
			ka=samespeed;
		}
		
		if(ka<ballCharacter.velocity*qiusubi+10&&distRobot2Pt(*robot,fball)<10)
		{
			ka=ballCharacter.velocity*qiusubi+10;
			ka=min(35,ka);
		}		
	}
	///////////////////加上对球运动方向的预测///////////////////////////////
    if(ballCharacter.velocity>0.1)
	{
		double d_BallVelAngle;
		d_BallVelAngle = cn_AngleTrim2PI(ballCharacter.angle);
		
		double k1,k2;
		k1 = ballCharacter.velocity*qiusubi*cos(d_BallVelAngle)+ka*cos(disiredAngle);//24
		k2 = ballCharacter.velocity*qiusubi*sin(d_BallVelAngle)+ka*sin(disiredAngle);
		disiredAngle = atan2(k2,k1);
		
		disiredAngle = cn_AngleTrim2PI(disiredAngle);//新目标角度
				
        ka=sqrt(k1*k1+k2*k2);
		if(ka>70) 
			ka = 70;
	}
	
	////////////////////////////////////////////////////////////////////////////////
	robotangle = cn_AngleTrim2PI(robot->theta);
	//计算角度偏差
	Angle_e = robotangle-disiredAngle;
	Angle_e = cn_AngleTrim2PI(Angle_e);
	//计算左右轮速度差并计算出左右轮速度
    
    if(Angle_e <= Pi/2)
	{
        if(fabs(Angle_e)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(Angle_e);
			kp4new=max(10,kp4new);
		}
	}
	else if(Angle_e <= Pi)
	{
		if(fabs(Pi-Angle_e)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(Pi-Angle_e);
			kp4new=max(10,kp4new);
		}	
	}
    else if(Angle_e<3*Pi/2)
	{
        if(fabs(Angle_e-Pi)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(Angle_e-Pi);
			kp4new=max(10,kp4new);
		}
	}
    else
	{
        if(fabs(2*Pi-Angle_e)<Pi/6)
		{
			kp4new=(90/Pi)*fabs(2*Pi-Angle_e);
			kp4new=max(10,kp4new);
		}
	}

	//赋左右轮速
	if(Angle_e <= Pi/2)//角度偏差在第一象限
	{
		speed_e = kp4new*Angle_e;
		if(fabs(Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e))/la;
			/*if(samespeed*speed_e/2>vx)
			{
			speed_e=(vx/samespeed)*2;
			}
		*/
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		
	}
	else if(Angle_e <= Pi)
	{
		speed_e = kp4new*(Pi - Angle_e);
		if(fabs(Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Pi-Angle_e))/la;
			/*if(samespeed*speed_e/2>vx)
			{
			speed_e=(vx/samespeed)*2;
			}
		*/
		pSpeed->LeftValue = samespeed + speed_e/2;
		pSpeed->RightValue = samespeed - speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else if(Angle_e<3*Pi/2)
	{
		speed_e = kp4new*(Angle_e - Pi);
		if(fabs(Angle_e - Pi)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(Angle_e - Pi))/la;
			/*if(samespeed*speed_e/2>vx)
			{
			speed_e=(vx/samespeed)*2;
			}
		*/
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
		pSpeed->LeftValue =- pSpeed->LeftValue;
		pSpeed->RightValue =- pSpeed->RightValue;
	}
	else
	{
		speed_e = kp4new*(2*Pi - Angle_e);
		if(fabs(2*Pi - Angle_e)>la)
			samespeed = 0;
		else
			samespeed = ka*(la-fabs(2*Pi - Angle_e))/la;
			/*if(samespeed*speed_e/2>vx)
			{
			speed_e=(vx/samespeed)*2;
			}
		*/
		pSpeed->LeftValue = samespeed - speed_e/2;
		pSpeed->RightValue = samespeed + speed_e/2;
	}
	//直接射门
	//   hold_ball(IfEndprocess,robot,ball,directionpt,80,pSpeed);
	New_QuickCurve(robot,ball,pSpeed);
	if(IfEndprocess!=0)
	{
		directionpt=realdirectionpt;
		New_EndProcess(IfEndprocess,robot,directionpt,ball,pSpeed);
	}
	
	return 1;
}


int CDecisionMakingx::New_QuickCurve2zone(dbROBOTPOSTURE *robot, ballInformation ball, dbLRWheelVelocity *pSpeed)
{
    double dx,dy,dx1,dy1,dist;
	dx1 = ball.x - robot->x;
	dy1 = ball.y - robot->y;
	dx = dx1*cos(robot->theta - Pi/2) + dy1*sin(robot->theta - Pi/2);
	dy = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
	dist = distRobot2Pt(*robot,ball);
	double d0y,d3y,d6y;
	dx1 = ball.x-oldBallPt[0].x;
	dy1 = ball.y - oldBallPt[0].y;
	d0y = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
	dx1 = ball.x-oldBallPt[3].x;
	dy1 = ball.y - oldBallPt[3].y;
	d3y = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
	dx1 = ball.x-oldBallPt[6].x;
	dy1 = ball.y - oldBallPt[6].y;
	d6y = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
	dbPOINT goal;
	goal.x=220;
	goal.y=90;
	double goaldx,goaldy;
	dx1 = ball.x-goal.x;
	dy1 = ball.y-goal.y;
	goaldx = dx1*cos(robot->theta - Pi/2) + dy1*sin(robot->theta - Pi/2);
	goaldy = -dx1*sin(robot->theta - Pi/2) + dy1*cos(robot->theta - Pi/2);
	double R,V,V1,V2,V3,t,t1,angle;	
	R = 3.75*3.0;//
	
	if(ballCharacter.velocity<=0.8)
		V = qiusubi*ballCharacter.velocity + 4;//
	else
		V = qiusubi*ballCharacter.velocity * 1.1;
	V1 = 15+qiusubi*ballCharacter.velocity;//20
    V2 = 0;//
	V3 = qiusubi*ballCharacter.velocity +10;
	//	t = 0.5;
	//	t1 = 0.5;
	angle = cn_AngleTrim2PI(ballCharacter.angle);
	
	int clock;
	dbPOINT directionpt;
	directionpt.x = 220;
	directionpt.y = 90;
	double angle1,angle2,angle3;
	angle1=cn_LineAngle(directionpt,oldBallPt[0]);
    angle2=cn_LineAngle(directionpt,oldBallPt[3]);
    angle3=cn_LineAngle(directionpt,oldBallPt[6]);
    if(angle3>angle2&&angle2>angle1)
		clock = 1;
	else if(angle1>angle2&&angle2>angle3)
		clock = -1;
    
	
    if(dist<10&&fabs(dx)<(3.75+2+4)&&fabs(dy)<3.75+8&&ballCharacter.velocity<2.0&&ballCharacter.velocity>0.6)
	{
		if(dist<9&&fabs(dx)<8.0&&fabs(dy)<3.75+2&&ballCharacter.velocity<2.0&&ballCharacter.velocity>0.6)
		{
			if(dist<9&&fabs(dx)>3.75+1.5&&fabs(dx)<8.0&&fabs(dy)<3.75+1&&ballCharacter.velocity>0.4)//可调
			{
				LINEFORMULATION line_m2c;
				dbPOINT target;
				double angle,angle1,angle2,angle3;
				dbPOINT rbt;
				rbt.x=robot->x;
				rbt.y=robot->y;
				angle1 = Getpt2ptAngle(rbt,ball);
				
				if(robot->y < (-ballCharacter.Formu.a*robot->x-ballCharacter.Formu.c)/ballCharacter.Formu.b)//直线下
				{
					angle3 = angle1 + Pi/9;
				}
				else
				{
					angle3 = angle1 - Pi/9;
				}
				StdLineForm(rbt,angle3,&line_m2c);
				cn_2LinesCrossPoint(&line_m2c,&ballCharacter.Formu,&target);
				ToPositionPD(robot,target,V,V,pSpeed);
				
				//		if(angle>=Pi/2&&angle<=Pi)
				/*if(clock==-1)
				{
				if(dx>0)
				{
				pSpeed->LeftValue = V/R*(R + 3.75);
				pSpeed->RightValue = V/R*(R - 3.75);
				if(d6y<d3y&&d3y<d0y)
				{
				pSpeed->LeftValue=-pSpeed->LeftValue;
				pSpeed->RightValue=-pSpeed->RightValue;
				}
				
				  }
				  else 
				  {
				  pSpeed->LeftValue = -V/R*(R - 3.75);
				  pSpeed->RightValue = -V/R*(R + 3.75);
				  if(d6y>d3y&&d3y>d0y)
				  {
				  pSpeed->LeftValue=-pSpeed->LeftValue;
				  pSpeed->RightValue=-pSpeed->RightValue;
				  }
				  }
				  }
				  //	if(angle>Pi&&angle<=3*Pi/2)
				  if(clock==1)
				  {
				  if(dx>0)
				  {
				  pSpeed->LeftValue = -V/R*(R + 3.75);
				  pSpeed->RightValue = -V/R*(R - 3.75);
				  if(d6y>d3y&&d3y>d0y)
				  {
				  pSpeed->LeftValue=-pSpeed->LeftValue;
				  pSpeed->RightValue=-pSpeed->RightValue;
				  }
				  }
				  else 
				  {
				  pSpeed->LeftValue = V/R*(R - 3.75);
				  pSpeed->RightValue = V/R*(R + 3.75);
				  if(d6y<d3y&&d3y<d0y)
				  {
				  pSpeed->LeftValue=-pSpeed->LeftValue;
				  pSpeed->RightValue=-pSpeed->RightValue;
				  }
				  }
				  }
				*/
			}
			/*else if(fabs(dx)>3.75+1&&fabs(dx)<7.2&&fabs(dy)<=3.75+1&&ballCharacter.velocity>0.4&&ballCharacter.velocity<=0.6)
			{
			if(dx>0&&dy>0)
			{
			pSpeed->LeftValue = -V3;
			pSpeed->RightValue = -V3;
			}
			else if(dx>0&&dy<0)
			{
			pSpeed->LeftValue = V3;
			pSpeed->RightValue = V3;
			}
			else if(dx<0&&dy>0)
			{
			pSpeed->LeftValue = -V3;
			pSpeed->RightValue = -V3;
			}
			else if(dx<0&&dy<0)
			{
			pSpeed->LeftValue = V3;
			pSpeed->RightValue = V3;
			}
			else
			{
			if(dx>0&&ball.y<90)
			{
			pSpeed->LeftValue = -V3;
			pSpeed->RightValue = -V3;
			}
			else if(dx>0&&ball.y>90)
			{
			pSpeed->LeftValue = V3;
			pSpeed->RightValue = V3;
			}
			else if(dx<0&&ball.y<90)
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
			*/
		}
		if(dist<10&&fabs(dx)>1&&fabs(dx)<=(3.75+2+3.5)&&fabs(dy)>(3.75+1)&&fabs(dy)<(3.75+2+6)&&ballCharacter.velocity<0.6)
		{
            if(dx>=(1)&&dx<=(3.75+2+3.5)&&dy>=(3.75)&&dy<=(3.75+8))//1
			{
				if(goaldx>=0&&goaldy>=0)
				{
					pSpeed->LeftValue = V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
				else if(goaldx<=0&&goaldy>=0)
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
                    
				}
				else if(goaldx<=0&&goaldy<=0)
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
				else
				{
					pSpeed->LeftValue = V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
			}
			if(dx>=(1)&&dx<=(3.75+2+3.5)&&dy<=-(3.75)&&dy>=-(3.75+8))//2
			{
				if(goaldx>=0&&goaldy>=0)
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
				else if(goaldx<=0&&goaldy>=0)
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
                    
				}
				else if(goaldx<=0&&goaldy<=0)
				{
					pSpeed->LeftValue = V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
				else
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
			}
			if(dx<=-(1)&&dx>=-(3.75+2+3.5)&&dy>=(3.75)&&dy<=(3.75+8))//3
			{
				if(goaldx>=0&&goaldy>=0)
				{
					pSpeed->LeftValue = V2;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = -V1;
				}
				else if(goaldx<=0&&goaldy>=0)
				{
					pSpeed->LeftValue = -V2;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V1;
                    
				}
				else if(goaldx<=0&&goaldy<=0)
				{
					pSpeed->LeftValue = -V2;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V1;
				}
				else
				{
					pSpeed->LeftValue = V2;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V1;
				}
				
			}
			if(dx>=(1)&&dx<=(3.75+2+3.5)&&dy<=-(3.75)&&dy>=-(3.75+8))//4
			{
				if(goaldx>=0&&goaldy>=0)
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
				else if(goaldx<=0&&goaldy>=0)
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
                    
				}
				else if(goaldx<=0&&goaldy<=0)
				{
					pSpeed->LeftValue = V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
				else
				{
					pSpeed->LeftValue = -V1;
					
					//		 pSpeed->RightValue = 0;
					pSpeed->RightValue = V2;
				}
				
			}
		}
	}
	return 1;
}

//射门和类似角色判断函数
double CDecisionMakingx::oldGetCharPerformance(int no,
											   RobotInford myRobot, 
											   dbPOINT ball, 
											   dbPOINT dpt)
{
	double	k,dist,angle1,angle,angle2,result,k1;
	dbPOINT rpt;
	angle2 = cn_AngleTrim2PI(myRobot.theta);
	rpt.x = myRobot.x;
	rpt.y = myRobot.y;
	
	angle = Getpt2ptAngle(ball,dpt);
	angle1 = Getpt2ptAngle(rpt,ball);
	angle = angle - angle1;
	angle2 = angle1 - angle2;
	angle2 = cn_AngleTrim2PI(angle2);
	
	if(angle2>Pi)
		angle2 = 2*Pi  -  angle2;
	if(angle2>Pi/2)
		angle2 = Pi - angle2;
	
	angle = cn_AngleTrim2PI(angle);
	
	if(angle>Pi)
		angle = 2*Pi - angle;
	
	k = 20;
	if(no ==5)
		k = 10;
	k1 = 2;
	
	dist = distRobot2Pt(myRobot,ball);
	
	result = float(k*angle + dist);
	result += k1*angle2;
	
	return result;
}
int CDecisionMakingx::ToPositionPDchampionnew(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double end_speed,
											  dbLRWheelVelocity* pLRWheelVelocity)
{                                                                    
	double samespeed;
	int clock_sign,move_sign;
	double theta,theta_e1;			//e1为当前角度误差
	static double theta_e2 = 0;		//e2为上一周期角度误差
	double dx,dy,dx1,dy1,distance;
	double speed;
	double Kp;
	
	//坐标变换，以小车中心为原点，小车朝向为y轴
	dx1=Target.x-pROBOTPOSTURE->x;
	dy1=Target.y-pROBOTPOSTURE->y;
	dx=dx1*cos(pROBOTPOSTURE->theta-Pi/2)+dy1*sin(pROBOTPOSTURE->theta-Pi/2);
	dy=-dx1*sin(pROBOTPOSTURE->theta-Pi/2)+dy1*cos(pROBOTPOSTURE->theta-Pi/2);
	theta=atan2(dy,dx);				//目标点的方向角
	
	///////////////////////
	/////////速度调节//////////
	distance = sqrt(dx*dx+dy*dy);
	if(distance>=170)
	{
		samespeed=100;
	}
	else if(distance>=130)
	{
        samespeed = 0.16*distance+69.2;
	}
	else
	{
        samespeed = 0.576*distance+15.12;
	}
	
	//远程高速
	//为了使到定点时保持一定的速度,用增大距离的方法
	
	//if(distance > m_MoveParameter.max_distance)	//	75.0*Pi/180.0
	if(distance>15)
		speed = samespeed;		
	else //近程线性减速
		//speed = distance/m_MoveParameter.max_distance*same_speed;
		speed = samespeed*distance/15;
	
	//低速不低
	if(speed<end_speed)
	{
		speed=end_speed;
	}	
	
    if(distance>25)
	{	
		if(fabs(fabs(theta)-Pi/2)<0.15*Pi)
		{
			theta = cn_AngleTrim2PI(theta);
			if(theta <= Pi/2)//第一象限
			{
				move_sign = 1;
				clock_sign = 1;
				theta_e1 = Pi/2 - theta;
			}
			else if(theta <= Pi)//第二象限
			{
				move_sign = 1;
				clock_sign = -1;
				theta_e1 = theta - Pi/2;
			}
			else if(theta <= 3*Pi/2)//第三象限
			{
				move_sign = -1;
				clock_sign = 1;
				theta_e1 = 3*Pi/2 - theta;
			}
			else//第四象限
			{
				move_sign = -1;
				clock_sign = -1;
				theta_e1 = theta - 3*Pi/2;
			}
			Kp=(45/Pi)*theta_e1+5.5;
			Kp=min(12,Kp);
			//pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
			//pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
			
			//防止打滑
			if(Kp*theta_e1>vx/speed)
			{
				pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(vx/speed);
				pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(vx/speed);
			}
			else
			{
				pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(Kp*theta_e1);
				pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(Kp*theta_e1);
			}
			//保存本周期角度误差，下一周期作微分用	
			theta_e2=theta_e1;
		}

		else
		{
			double sp=45;
			double angle_e=fabs(fabs(theta)-Pi/2);
			double r=30/angle_e;
			double d=7.5;
			theta = cn_AngleTrim2PI(theta-Pi/2);
			if(theta<Pi/2)
			{
				pLRWheelVelocity->LeftValue = sp*(r-d/2)/r;
				pLRWheelVelocity->RightValue = sp*(r+d/2)/r;
			}
			else if(theta<Pi)
			{
				pLRWheelVelocity->LeftValue = -sp*(r-d/2)/r;
				pLRWheelVelocity->RightValue = -sp*(r+d/2)/r;
			}
			else if(theta<Pi*1.5)
			{
				pLRWheelVelocity->LeftValue = -sp*(r+d/2)/r;
				pLRWheelVelocity->RightValue = -sp*(r-d/2)/r;
			}
			else
			{
				pLRWheelVelocity->LeftValue = sp*(r+d/2)/r;
				pLRWheelVelocity->RightValue = sp*(r-d/2)/r;
			}	
		}	
	}

	else
	{
		if(fabs(fabs(theta)-Pi/2)>m_AngleParameter.MaxAngle)
		{
			TurnToPointPD(pROBOTPOSTURE,Target,NOCLOCK,pLRWheelVelocity);
			pLRWheelVelocity->LeftValue /= 2.2;		//2
			pLRWheelVelocity->RightValue /= 2.2;
			
			return 0;
		}
		theta = cn_AngleTrim2PI(theta);
		if(theta <= Pi/2)//第一象限
		{
			move_sign = 1;
			clock_sign = 1;
			theta_e1 = Pi/2 - theta;
		}
		else if(theta <= Pi)//第二象限
		{
			move_sign = 1;
			clock_sign = -1;
			theta_e1 = theta - Pi/2;
		}
		else if(theta <= 3*Pi/2)//第三象限
		{
			move_sign = -1;
			clock_sign = 1;
			theta_e1 = 3*Pi/2 - theta;
		}
		else//第四象限
		{
			move_sign = -1;
			clock_sign = -1;
			theta_e1 = theta - 3*Pi/2;
		}
		Kp=(45/Pi)*theta_e1+5.5;
		Kp=min(12,Kp);
		//pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
		//pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(m_MoveParameter.kp4pospd*theta_e1 + m_MoveParameter.kd4pospd*(theta_e1-theta_e2));
		if(Kp*theta_e1>vx/speed)
		{
			pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(vx/speed);
			pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(vx/speed);
		}
		else
		{
			pLRWheelVelocity->LeftValue = speed*move_sign + clock_sign*(Kp*theta_e1);
			pLRWheelVelocity->RightValue = speed*move_sign - clock_sign*(Kp*theta_e1);
		}
		//保存本周期角度误差，下一周期作微分用	
		theta_e2=theta_e1;
	}
	return 0;
}
int CDecisionMakingx::CS_Endshoot(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed)
{
    static int  m;         //盲冲标记
    dbPOINT cs_robot,cs_tempt;
	double robotangle;
	cs_robot.x = robot->x;
	cs_robot.y = robot->y;
    robotangle=robot->theta;
    robotangle = cn_AngleTrim2PI(robotangle);
    dbPOINT cs_pt1,cs_pt2;
    LINEFORMULATION  line_r2m,line_r2m_m,line_r2m_t,line_r2m_b,line_r2m_l,line_r2m_r;
	CIRCLEFORMULATION cs_circle;
	StdLineForm(cs_robot,robotangle,&line_r2m);//小车直线
	cn_PointPerpendLine(cs_robot,&line_r2m,&line_r2m_m,&cs_tempt);
    cs_circle.x = cs_robot.x;
	cs_circle.y = cs_robot.y;
	if(m)
	{
       cs_circle.r=3.5;
	}
	else
	{
       cs_circle.r=3;
	}
    //cs_circle.r=2.8;
    cn_LineCircleCross(&line_r2m_m,&cs_circle,&cs_pt1,&cs_pt2);
	if(cs_pt1.y>cs_pt2.y)
	{
         cn_PointPerpendLine(cs_pt1,&line_r2m_m,&line_r2m_t,&cs_tempt);
         cn_PointPerpendLine(cs_pt2,&line_r2m_m,&line_r2m_b,&cs_tempt);
	}
	else
	{
         cn_PointPerpendLine(cs_pt2,&line_r2m_m,&line_r2m_t,&cs_tempt);
         cn_PointPerpendLine(cs_pt1,&line_r2m_m,&line_r2m_b,&cs_tempt);
	}
    //
    cs_circle.r=35;
    cn_LineCircleCross(&line_r2m,&cs_circle,&cs_pt1,&cs_pt2);
	if(cs_pt1.x>cs_pt2.x)
	{
         cn_PointPerpendLine(cs_pt1,&line_r2m,&line_r2m_r,&cs_tempt);
         cn_PointPerpendLine(cs_pt2,&line_r2m,&line_r2m_l,&cs_tempt);
	}
	else
	{
         cn_PointPerpendLine(cs_pt2,&line_r2m,&line_r2m_r,&cs_tempt);
         cn_PointPerpendLine(cs_pt1,&line_r2m,&line_r2m_r,&cs_tempt);
	}
	int i=0;
    ////////////////////////////////////////////////////////////////
//	static int  m;
    LINEFORMULATION  line_R;
	dbPOINT jointpt_M,jointpt_U,jointpt_D;
    line_R.a=1;
    line_R.b=0;
    line_R.c=-220;
    cn_2LinesCrossPoint(&line_R,&line_r2m,&jointpt_M);
    cn_2LinesCrossPoint(&line_R,&line_r2m_t,&jointpt_U);
    cn_2LinesCrossPoint(&line_R,&line_r2m_b,&jointpt_D);
	if((ball.y<-(line_r2m_t.a*ball.x+line_r2m_t.c)/line_r2m_t.b)&&
	   (ball.y>-(line_r2m.a*ball.x+line_r2m.c)/line_r2m.b)&&
       (ball.x>-(line_r2m_m.b*ball.y+line_r2m_m.c)/line_r2m_m.a)&&
       (ball.x<-(line_r2m_r.b*ball.y+line_r2m_r.c)/line_r2m_r.a)
	   )
	{
        i=1;              //
		m=30;
	}
	else if((ball.y<=-(line_r2m.a*ball.x+line_r2m.c)/line_r2m.b)&&
	        (ball.y>-(line_r2m_b.a*ball.x+line_r2m_b.c)/line_r2m_b.b)&&
            (ball.x>-(line_r2m_m.b*ball.y+line_r2m_m.c)/line_r2m_m.a)&&
            (ball.x<-(line_r2m_r.b*ball.y+line_r2m_r.c)/line_r2m_r.a)
           )
	{
		i=2;             //
		m=30;
	}
	else
	{
        i=0;
	}
	
	if(m)
	{
		m--;
	}
    double ds=jointpt_M.y-directionpt.y;
	       ds=ds/4;
    if(jointpt_U.y<110&&jointpt_D.y>70&&i)
	{   
		   
           if(i==1)
		   {   
			   if((robotangle>=0&&robotangle<Pi/2)||
				  (robotangle>3*Pi/2&&robotangle<Pi*2)
				 )
               {
                    pSpeed->LeftValue=samespeed+ds/3;
                    pSpeed->RightValue=samespeed-ds/3;
				    if(ds<0)
					{
                      pSpeed->LeftValue=samespeed-ds/3;
                      pSpeed->RightValue=samespeed+ds/3;
					}
			   }
			   else
			   {
                    pSpeed->LeftValue=-(samespeed-ds/3);
                    pSpeed->RightValue=-(samespeed+ds/3);
                    if(ds<0)
					{
                      pSpeed->LeftValue=-samespeed+ds/3;
                      pSpeed->RightValue=-samespeed+ds/3;
					}
			   }

		   }
		   else if(i==2)
		   {
               if((robotangle>=0&&robotangle<Pi/2)||
				  (robotangle>3*Pi/2&&robotangle<Pi*2)
				 )
               {
                    pSpeed->LeftValue=samespeed-ds/3;
                    pSpeed->RightValue=samespeed+ds/3;
                    if(ds>0)
					{
                      pSpeed->LeftValue=samespeed+ds/3;
                      pSpeed->RightValue=samespeed-ds/3;
					}
			   }
			   else
			   {
                    pSpeed->LeftValue=-(samespeed-ds/3);
                    pSpeed->RightValue=-(samespeed+ds/3);
                    if(ds>0)
					{
                      pSpeed->LeftValue=-samespeed-ds/3;
                      pSpeed->RightValue=-samespeed-ds/3;
					}
			   }
		   }
		   else if(m)
		   {
               if((robotangle>=0&&robotangle<Pi/2)||
				  (robotangle>3*Pi/2&&robotangle<Pi*2)
				 )
               {
                    pSpeed->LeftValue=samespeed;
                    pSpeed->RightValue=samespeed;
                    
			   }
			   else
			   {
                    pSpeed->LeftValue=-samespeed;
                    pSpeed->RightValue=-samespeed;
                   
			   }
		   }
           
        	
	}
/*	else if(i&&(cn_2PointsDist(ball,cs_robot)<8))
	{


		  if(ds<0)
		  {
  
			   if((robotangle>=0&&robotangle<Pi/2)||
				  (robotangle>3*Pi/2&&robotangle<Pi*2)
				 )
               {
                    pSpeed->LeftValue=samespeed/3;
                    pSpeed->RightValue=samespeed/3+ds;
			   }
			   else
			   {
                    pSpeed->LeftValue=-(samespeed/3+ds);
                    pSpeed->RightValue=samespeed/3+ds;
			   }
		  }
          if(ds>=0)
		  {   
			   if((robotangle>=0&&robotangle<Pi/2)||
				  (robotangle>3*Pi/2&&robotangle<Pi*2)
				 )
               {
                    pSpeed->LeftValue=samespeed/3+ds;
                    pSpeed->RightValue=samespeed/3;
				  
			   }
			   else
			   {
                    pSpeed->LeftValue=-(samespeed/3);
                    pSpeed->RightValue=-(samespeed/3+ds);
                }
		  }
	}*/

	return i;
}
int CDecisionMakingx::CS_ToPosition68(dbROBOTPOSTURE *robot, ballInformation ball, dbPOINT directionpt, 
									  double samespeed, int IfEndprocess, dbLRWheelVelocity *pSpeed)
{
	if (samespeed>=80)//70
	{
		samespeed=80;//70
	}
	
	dbPOINT cs_tempt,cs_pt1,cs_pt2;
	CIRCLEFORMULATION cs_circle1;
	LINEFORMULATION line_b2d,line_b2c;
	StdLineForm(directionpt,ball,&line_b2d);
	dbPOINT midpt;
	midpt.x=(directionpt.x+ball.x)/2;
	midpt.y=(directionpt.y+ball.y)/2;
	cn_PointPerpendLine(midpt,&line_b2d,&line_b2c,&cs_tempt);
	
	cs_circle1.x = midpt.x;
	cs_circle1.y = midpt.y;
	cs_circle1.r = 20;
	cn_LineCircleCross(&line_b2c,&cs_circle1,&cs_pt1,&cs_pt2);
	////////////////////可以减小绕行半径////////////////////////
	double theta,dx,dy,dx1,dy1;
	theta = atan2(directionpt.y-ball.y,directionpt.x-ball.x);
	theta = cn_AngleTrim2PI(theta);
	dx = robot->x-midpt.x;
	dy = robot->y-midpt.y;
	dx1 = dx*cos(theta - Pi/2) + dy*sin(theta - Pi/2);
	dy1 = -dx*sin(theta - Pi/2) + dy*cos(theta - Pi/2);
	//一号区
	if(dy1<=0.57735*dx1&&dy1<=-0.57735*dx1)
		//	if(robot->x > 5+(-line_b2c.b*robot->y-line_b2c.c)/line_b2c.a)//)
	{
		if(robot->y < (-line_b2d.a*robot->x-line_b2d.c)/line_b2d.b)
		{
			if(cs_pt1.y<cs_pt2.y)
			{
				//ToPositionPD(robot,cs_pt1,90,15+qiusubi*ballCharacter.velocity,pSpeed);
				//ToPositionN(robot,cs_pt1,65,pSpeed);
				//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
				ToPositionPDchampionnew(robot,cs_pt1,60,pSpeed);
				AvoidBall(robot,ball,cs_pt1,pSpeed);
			}
			else 
			{
				//ToPositionPD(robot,cs_pt2,90,15+qiusubi*ballCharacter.velocity,pSpeed);
				ToPositionPDchampionnew(robot,cs_pt2,60,pSpeed);
				AvoidBall(robot,ball,cs_pt2,pSpeed);
				//ToPositionN(robot,cs_pt2,65,pSpeed);
				//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
			}
		}
		else
		{
			if(cs_pt1.y > cs_pt2.y)
			{
				//ToPositionPD(robot,cs_pt1,90,15+qiusubi*ballCharacter.velocity,pSpeed);
				//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);
                ToPositionPDchampionnew(robot,cs_pt1,60,pSpeed);
				AvoidBall(robot,ball,cs_pt1,pSpeed);
			}
			else
			{
				//ToPositionPD(robot,cs_pt2,90,15+qiusubi*ballCharacter.velocity,pSpeed);
				//ToPositionForShoot(robot,cs_pt2,1,70,pSpeed);
				ToPositionPDchampionnew(robot,cs_pt2,60,pSpeed);
				AvoidBall(robot,ball,cs_pt1,pSpeed);
			}
		}
	}
	else
	{	
		ToPositionPD(robot,directionpt,70,0,pSpeed);
		//ToPositionForShoot(robot,cs_pt1,1,70,pSpeed);	
	}
	//else//球在车与对方球门之间	
	return 1;
}