#pragma once
#include <cmath>
#include <algorithm>
namespace fira::std13 {
enum class MotionState { ArcEntry, ArcTrack, ArcExit, ShotApproach, ShotAlign, ShotFire, Finished };
struct ControllerState { MotionState state=MotionState::ArcEntry; int obstacle=1; int dir=1; double cx=0,cy=0,r=15,lastAngle=0,arcAngle=0; int alignFrames=0; double goalY=90,prepX=0,prepY=0; };
inline double wrap(double a){while(a>3.141592653589793)a-=6.283185307;while(a<-3.141592653589793)a+=6.283185307;return a;}
inline void beginArc(ControllerState& s,double cx,double cy,double r,int dir,double rx,double ry){s.cx=cx;s.cy=cy;s.r=r;s.dir=dir;s.lastAngle=std::atan2(ry-cy,rx-cx);s.arcAngle=0;s.state=MotionState::ArcTrack;}
// Count signed travel, not absolute increments: rocking cannot accumulate a lap.
inline bool updateArc(ControllerState& s,double rx,double ry,double nextX,double nextY) {
    if (s.state != MotionState::ArcTrack) return false;
    const double a=std::atan2(ry-s.cy,rx-s.cx);
    const double delta=wrap(a-s.lastAngle);
    s.lastAngle=a;
    // Reject discontinuous observations and samples far from the tracking annulus.
    const double radial=std::hypot(rx-s.cx,ry-s.cy);
    if (std::abs(delta)>0.5 || std::abs(radial-s.r)>2.0) return false;
    s.arcAngle+=s.dir*delta;
    // Release on the first valid sample reaching one full signed revolution.
    // Departure planning, not extra circular travel, handles the next target.
    if (s.arcAngle>=6.283185307179586) {
        s.state=MotionState::ArcExit;
        return true;
    }
    return false;
}
}
