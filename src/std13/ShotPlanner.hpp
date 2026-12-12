#pragma once
#include <cmath>
namespace fira::std13 {
struct ShotPoint { double goalY; double prepX; double prepY; };
// Arc approach inspired by RoboCup Junior Bohlebots: offset shrinks as alignment improves.
inline ShotPoint planShot(double bx,double by,double rx,double ry,double goalX=220.0){
 double gy = (ry > by) ? 95.0 : 85.0;
 double dx=goalX-bx, dy=gy-by, len=std::hypot(dx,dy); if(len<1e-6) len=1;
 double ux=dx/len, uy=dy/len;
 double lateral=(rx-bx)*(-uy)+(ry-by)*ux;
 double shrink=std::fmin(1.0,std::fabs(lateral)/18.0);
 double back=8.0+8.0*shrink;
 return {gy,bx-ux*back,by-uy*back};
}
}
