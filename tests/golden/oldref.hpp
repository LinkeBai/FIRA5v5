#pragma once
/// @file oldref.hpp
/// @brief 旧版运动函数的"黄金参照"接口（结构体 + 函数声明）
/// 结构体逐字对应旧版 Globe.h。实现见自动抽取的 oldref.cpp。

namespace oldref {

struct dbPOINT          { double x, y; };
struct dbROBOTPOSTURE   { double x, y, theta; };
struct dbLRWheelVelocity{ double LeftValue, RightValue; };
using RobotInford = dbROBOTPOSTURE;  using ballInformation = dbPOINT;

// 黄金参照函数（签名逐字对应旧版）。返回值旧版恒为占位，忽略。
int ToPositionPD           (dbROBOTPOSTURE*, dbPOINT, double same_speed, double end_speed, dbLRWheelVelocity*);
int ToPositionPDchampion   (dbROBOTPOSTURE*, dbPOINT, double RobotV,     double end_speed, dbLRWheelVelocity*);
int ToPositionPDchampionnew(dbROBOTPOSTURE*, dbPOINT, double end_speed,                    dbLRWheelVelocity*);
int ToPositionPDGoal       (dbROBOTPOSTURE*, dbPOINT, double startspeed, double endspeed,  dbLRWheelVelocity*);
int ToPositionPDlimit      (dbROBOTPOSTURE*, dbPOINT, double same_speed, double end_speed, dbLRWheelVelocity*);
int ToPositionN            (dbROBOTPOSTURE*, dbPOINT, double samespeed,                    dbLRWheelVelocity*);
int ToPositionNPTC         (dbROBOTPOSTURE*, dbPOINT, double samespeed,                    dbLRWheelVelocity*);
int ToPositionM            (dbROBOTPOSTURE*, dbPOINT, double samespeed,                    dbLRWheelVelocity*);
int Move2Pt                (dbROBOTPOSTURE*, dbPOINT,                                       dbLRWheelVelocity*);
int Move2Pt                (dbROBOTPOSTURE*, dbPOINT, double speed,                         dbLRWheelVelocity*);

int Circle(double Radius, double SameSpeed, dbLRWheelVelocity*);

} // namespace oldref
