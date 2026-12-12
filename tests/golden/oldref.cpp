// tests/golden/oldref.cpp  —— 【自动抽取，勿手改】见 build_golden.sh 行号
#include <cmath>
#include "oldref.hpp"
#define min(a,b) (((a)<(b))?(a):(b))
#define max(a,b) (((a)>(b))?(a):(b))
namespace oldref {
#define Pi 3.14159265358979323846
#define CLOCKWISE 1
#define ANTICLOCK -1
#define NOCLOCK  0
struct MoveParameter { double max_distance=40.0,max_distanceG=25.0,V_MAX=70.0,V_max=70.0,max_angle=0,kp4pospd=12.0,kd4pospd=2.0,kp4pospdG=18.5,kd4pospdG=0.0; };
struct AngleParameter { double Kp=18.0,Kd=2.0,AngleError=5.0/180.0*Pi,MaxAngleSpeed=80.0/2,MaxAngle=75.0*Pi/180.0,MaxMoveSpeed=0; };
static MoveParameter  m_MoveParameter;
static AngleParameter m_AngleParameter;
static double vx = 385;
struct BallChar { double velocity=0; } ballCharacter;   // 球速桩化=0(同新版)
static double qiusubi = 42;

double cn_AngleTrim2PI(double theta)
{////trim theta to between 0 and 2pi
	double cn_pi = acos(-1);
	if(theta<-100000000000 || theta >1000000)
		theta = 0;
	while(theta>=2*cn_pi)
		theta -= 2*Pi;
	while(theta<0)
		theta += 2*Pi;
	return theta;
}

double cn_AngleTrimPI(double theta)
{//trim theta to the angle between 0 and Pi
	double cn_pi = acos(-1);
	theta = cn_AngleTrim2PI(theta);
	if(theta>cn_pi)
		theta -= cn_pi;
	return theta;
}

double distRobot2Pt(RobotInford robot,dbPOINT point)//车到点的距离
{
	return sqrt((robot.x-point.x)*(robot.x-point.x) + (robot.y-point.y)*(robot.y-point.y));
}

int PointToPointDirectionAngle(dbPOINT Point1,dbPOINT Point2,double *pAngle)
//本函数用于求解从点point1到点point2的方向角，成功返回1，否则，返回0
//求得（0—2pi)之间的弧度方向角存于Angle, 返回Angle
{
	double x,y;
	x=Point2.x-Point1.x;
	y=Point2.y-Point1.y;
	if (x==0 && y==0)
		return 0;
	*pAngle=atan2(y,x);
	if (*pAngle<0)
		*pAngle+=2*Pi;
	return 1;
}

double Limit(double value, double limitation)
{
	double tempv;
	tempv = value;
	if(tempv>limitation)
		tempv = limitation;
	if(tempv<-limitation)
		tempv = -limitation;
	return tempv;
}

int TurnToAnglePD(dbROBOTPOSTURE *pRobot,double dbAngle,int clock,dbLRWheelVelocity *pSpeed)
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

int TurnToPointPD(dbROBOTPOSTURE *pRobot,dbPOINT Point,int clock,dbLRWheelVelocity *pSpeed)	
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

int ToPositionPD(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double same_speed, // pROBOTPOSTURE 是对应车号小车的场地物体浮点位姿信息  //Target小车和球中点位置//same_speed 小车总速度（左右轮速相同）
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

int ToPositionPDchampion(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double RobotV, double end_speed,dbLRWheelVelocity* pLRWheelVelocity)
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

int ToPositionPDchampionnew(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double end_speed,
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

int ToPositionPDGoal(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double startspeed,double endspeed,dbLRWheelVelocity* pLRWheelVelocity)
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

int ToPositionPDlimit(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double same_speed,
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

int ToPositionN(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed)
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

int ToPositionNPTC(dbROBOTPOSTURE* robot,dbPOINT directionpt, double samespeed, dbLRWheelVelocity* pSpeed)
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

int ToPositionM(dbROBOTPOSTURE* robot,dbPOINT directionpt, 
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

int Move2Pt(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,dbLRWheelVelocity* pLRWheelVelocity)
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

int Move2Pt(dbROBOTPOSTURE* pROBOTPOSTURE,dbPOINT Target,double speed,dbLRWheelVelocity* pLRWheelVelocity)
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

int  Circle(double Radius,double SameSpeed,dbLRWheelVelocity* pLRWheelVelocity)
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
} // namespace oldref
