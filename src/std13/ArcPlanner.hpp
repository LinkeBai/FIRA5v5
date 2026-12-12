#pragma once
#include <algorithm>
#include <cmath>
namespace fira::std13 {
// 车的当前位置与车头朝向：x/y 为厘米，theta 为弧度。
struct ArcState { double x=0,y=0,theta=0; };
// 输出左右轮速度；score 仅记录径向误差，没有参与候选评分。
struct ArcCommand { double left=0,right=0,score=0; };
// Coordinates: centimetres, y up, heading counterclockwise from +x.
// Wheel velocities are physical forward velocities; transport signs belong to Runner.
// 本函数只负责跟踪当前圆，不负责选障碍、统计圈数或射门。
// 两个无名 double 是兼容参数，当前未使用。inline 允许头文件被多个编译单元包含。
inline ArcCommand regulatedArc(const ArcState& s,double cx,double cy,double radius,
                              int dir,double,double,double vMax,double wheelBase=7.0) {
    if (!(radius>0 && wheelBase>0 && vMax>0)) return {};
    // dir>=0 逆时针，dir<0 顺时针；先求圆心指向车的方位角。
    const double sign=dir>=0?1.0:-1.0;
    const double angle=std::atan2(s.y-cy,s.x-cx);
    // A point ahead ON the circle remains well-defined at zero radial error.
    // 前视弧长：半径的65%，限制6~11cm；除以半径得到前视圆心角。
    const double look=std::clamp(radius*0.65,6.0,11.0);
    const double targetAngle=angle+sign*look/radius;
    // 圆上的前视点减去车的位置，得到从车到目标的向量。
    const double dx=cx+radius*std::cos(targetAngle)-s.x;
    const double dy=cy+radius*std::sin(targetAngle)-s.y;
    // 目标方向与车头夹角，折回[-pi,pi]，避免跨越±180度时错误绕远。
    const double error=std::remainder(std::atan2(dy,dx)-s.theta,2.0*3.141592653589793);
    // 将目标向量投影到车身左侧轴：正数在左，负数在右。
    const double lateral=-std::sin(s.theta)*dx+std::cos(s.theta)*dy;
    const double distance2=dx*dx+dy*dy;
    // 恢复实车低速档：最高35，偏角越大越慢。轮速命令与实际cm/s仍需标定。
    double v=std::min(vMax,35.0)/(1.0+0.8*std::abs(error));
    // 纯追踪：曲率=2*横向偏移/目标距离平方，角速度=前进速度*曲率。
    double w=2.0*v*lateral/std::max(distance2,0.01);
    // 偏角超过约63度时先原地转向，所以并不保证全程不停。
    if (std::abs(error)>1.1) { v=0; w=std::clamp(3.0*error,-3.0,3.0); }
    // 差速车换算：左轮=v-w*轮距/2，右轮=v+w*轮距/2。
    return {v-w*wheelBase/2,v+w*wheelBase/2,std::abs(std::hypot(s.x-cx,s.y-cy)-radius)};
}
}
