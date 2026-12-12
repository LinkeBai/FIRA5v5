#include "stdafx.h"
#pragma once
#ifndef _august_globe_data_structure
#define _august_globe_data_structure
#include "math.h"

//宏定义
//图像相关
#define Pi 3.14159265358979323846
#define pi 3.14159265358979323846
#define SQR(a) (a)*(a)	
#define centerNum 16
#define SIGN(x,y) x>y?1:-1
#define WIDTH 1920        //指定相机分辨率图片像素宽
#define HEIGHT 1200//指定相机分辨率图片像素高
#define DISP_WIDTH 800          //在主显示区中图片像素宽
#define DISP_HEIGHT 500         //在主显示区中图片像素高
#define GROUND_WIDTH 220            //场地长
#define GROUND_HEIGHT   180            //场地宽
#define GROUND_BITMAP_WIDTH   550             //仿真图像场地位图尺寸像素宽
#define GROUND_BITMAP_HEIGHT  450             //仿真图像场地位图尺寸像素高
#define GROUND_BITMAP_X_OFFSET   124             //仿真图像场地位图原点（0，0）的像素X方向偏移量
#define GROUND_BITMAP_Y_OFFSET   22             //仿真图像场地位图原点（0，0）的像素Y方向偏移量
#define TEAM       0
#define MEMB1	1
#define MEMB2	2
#define MEMB3	3
#define MEMB4	4
#define MEMB5	5
#define BALL	6
#define OPP		7
#define BALL1 0
#define stackSize 200

#define GRIDSIZE 10                                                   //Identifiyall遍历时的网格大小，原640*480时是4，现改用1920*1200时用10，
                                                                                       //越大越容易丢车丢球，太小时间成本长，容易丢帧，在保证不丢车和球的情况下越大越好

#define TEAMSIZEMIN 100            //50                            //色标的色块大小，根据相机分辨率的不同需要改变
#define TEAMSIZEMAX 700           //300
#define OPPSIZEMIN 50                 //30                            //色标的色块大小，根据相机分辨率的不同需要改变
#define OPPSIZEMAX 700              //300
#define BALLSIZEMIN 10                 //30                           //色标的色块大小，根据相机分辨率的不同需要改变
#define BALLSIZEMAX 600             //300

//策略相关
#define CLOCKWISE 1
#define ANTICLOCK -1
#define NOCLOCK  0
#define FOREWARD 1
#define BACKWARD -1



const UINT MYQUEUE_LENGTH = 50;// 循环链队列的长度
const UINT TIMER_SPACE_NUM = 500;// 定时器的时间间隔为500ms

//全局结构体
typedef struct tagGroundInfo {//一个点的坐标映射和标志
	float  x = 0.0;  //x坐标映射
	float  y = 0.0;  //y坐标映射
	//bool flag = false;  //该点是否为场地内的点的标志:1在场内，0不在场内
}GroundInfo;

typedef struct tagGround {//场地参数结构体，用于记录场地的各种参数
	GroundInfo **groundInfo;  //图象内每个点的坐标映射和标志
	CPoint Center;  //场地中心点
	CPoint LeftTop;  //场地左上角
	CPoint RightBottom;  //场地右下角
	CPoint GateLeftTop;  //门区左上角
	CPoint GateRightBottom;  //门区右下角
	double M = 0.0;  //变形参数M
	double E = 0.0;  //变形参数E
}Ground;

//typedef struct
//{
//	double x;
//	double y;
//}CPOINTI;        //像素坐标

typedef struct tagdbPOINT {
	double x;
	double y;
}CPOINTI, dbPOINT, BallInformation, ballInformation;

typedef struct                        //相机畸变参数结构体
{
	double Rx;
	double Ry;
	double Rz;
	double Tx;
	double Ty;
	double Tz;
	double f;
	double k1;
	double cx;
	double cy;
	double sx;
}cc;

//对手机器人位置信息
typedef struct
{
	int x;
	int y;
	int num;
}OppInf;

typedef struct tagdbROBOTPOSTURE	//场地物体浮点位姿信息
{
	double x;	//物体中心的坐标x
	double y;  //物体中心的坐标y,该坐标是以显示坐标为基准的
	double theta;//弧度方向角
}dbROBOTPOSTURE, RobotInford;

typedef struct tagdbOBSTACLE {//障碍线段
	dbPOINT A;
	dbPOINT B;
}dbOBSTACLE, SEGMENT;

typedef struct tagdbLRWheelVelocity {//小车轮速值浮点型
	double LeftValue;
	double RightValue;
}dbLRWheelVelocity, ROBOTCOMMAND;


#endif