#pragma once
/// @file avoid_oldref.hpp
/// @brief 旧版(陈旭东)避障原语的干净 POD 参照接口。
///
/// 实现(avoid_oldref.cpp)是唯一 include 旧版头的 TU，内部持一个
/// CDecisionMakingx 实例，把场景灌进旧全局 Robot[]/OpponentRobot[]/ROBOTAMOUNT
/// 后直接调用旧避障方法，读回 rbV 左右轮速。坐标全为【世界系】(y 向上, theta 弧度)，
/// 与新版原语同系，避障几何差异即真差异。
///
/// 约定：team[i] = {x,y,theta} (i=0..4 → Robot[1..5])；robot 位姿取 team[selfIdx]
/// (旧版按位置匹配跳过自身)。opp[i] = {x,y} (i=0..4 → OpponentRobot[1..5])。

namespace avoidold {

struct W { double l = 0.0, r = 0.0; };

void init();

/// AvoidSelfRobots(&Robot[selfIdx+1], directionpt, samespeed, &rbV)
W avoidSelfRobots(int selfIdx, const double team[5][3],
                  double dpx, double dpy, double samespeed);

/// AvoidSelfRobotsM(...)
W avoidSelfRobotsM(int selfIdx, const double team[5][3],
                   double dpx, double dpy, double samespeed);

/// AvoidSelfBump(&Robot[selfIdx+1], directionpt(未用), flag, &rbV)
/// baseL/baseR 为调用前 pSpeed 初值(旧版据此决定旋向)。
W avoidSelfBump(int selfIdx, const double team[5][3], int flag,
                double baseL, double baseR);

/// AvoidBall(&robot, ball, pt, &rbV) — baseL/baseR 为 pSpeed 初值(未触发时保留)。
W avoidBall(double rx, double ry, double rt,
            double bx, double by, double px, double py,
            double baseL, double baseR);

/// AvoidOpponentRobots(&robot, directionpt, samespeed, &rbV)
W avoidOpponents(double rx, double ry, double rt,
                 const double opp[5][2], int numOpp,
                 double dpx, double dpy, double samespeed,
                 double baseL, double baseR);

/// AvoidALLRobots(&Robot[selfIdx+1], directionpt, samespeed, &rbV)
W avoidAllRobots(int selfIdx, const double team[5][3],
                 const double opp[5][2], int numOpp,
                 double dpx, double dpy, double samespeed,
                 double baseL, double baseR);

/// AvoidALLRobotsM(&Robot[selfIdx+1], directionpt, samespeed, endspeed, &rbV)
W avoidAllRobotsM(int selfIdx, const double team[5][3],
                  const double opp[5][2], int numOpp,
                  double dpx, double dpy, double samespeed, double endspeed,
                  double baseL, double baseR);

} // namespace avoidold
