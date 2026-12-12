#include <cmath>
#include <iostream>
#include <stdexcept>
#include "../../src/std13/GoalLineRecorder.hpp"
#include "DecisionMakingx.h"
#undef min
#undef max
struct Probe : CDecisionMakingx {Probe(){m_rollingShot=true;}using CDecisionMakingx::CS_ToPositionNew_1442;using CDecisionMakingx::Vect_MidShoot1;using CDecisionMakingx::ToPositionPD;using CDecisionMakingx::CirclePassTargetlbj_M2;};
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
int main()try{
 {fira::std13::GoalLineRecorder recorder;
  check(!recorder.update(true,218,80,1000),"premature goal point");
  auto contact=recorder.update(true,220,82,1020);
  check(contact && !contact->crossed && contact->y==82 && contact->utcMs==1020,"clamped line contact incorrect");
  auto crossing=recorder.update(true,222,84,1040);
  check(crossing && crossing->crossed && crossing->y==82,"crossing upgrade incorrect");
  recorder.reset();recorder.update(true,218,80,1000);crossing=recorder.update(true,222,84,1040);
  check(crossing && crossing->y==82 && crossing->utcMs==1020,"goal interpolation incorrect");
  recorder.reset();recorder.update(true,218,90,1000);recorder.update(false,0,0,1020);
  check(!recorder.update(true,222,90,1040),"interpolated over missing ball");
  recorder.reset();recorder.update(true,218,120,1000);
  check(!recorder.update(true,222,120,1040),"outside goal mouth recorded");
 }
 { // Restored shot aims at the centre from either side; aligned shots drive.
  for(double y:{85.0,95.0}) {
   Probe d;d.m_original1425Shot=true;d.SpeedShoot=70;
   BallInformation ball{};ball.x=185;ball.y=90;
   dbROBOTPOSTURE r{};r.x=175;r.y=y;dbPOINT goal{},prep{};
   d.choosebestpt_1425(r,ball,&goal,&prep);
   check(goal.x==220 && goal.y==90,"restored centre target incorrect");
   r.y=90;r.theta=0;dbLRWheelVelocity w{};d.Vect_MidShoot1(r,ball,&w);
   check(w.LeftValue>0 && w.RightValue>0,"restored aligned shot failed to drive");
  }
 }
 {Probe a,b;dbROBOTPOSTURE r{};dbLRWheelVelocity w{};
  a.m_isolatedPositionHistory=false;b.m_isolatedPositionHistory=false;
  a.ToPositionPD(&r,{10,3},70,20,&w);
  const double previous=a.m_audit.at("pd_error");
  b.Initialize();b.ToPositionPD(&r,{10,2},70,20,&w);
  check(fabs(b.m_audit.at("pd_previous_error")-previous)<1e-12,"legacy history cleared across runs");
  b.m_isolatedPositionHistory=true;b.Initialize();b.ToPositionPD(&r,{10,2},70,20,&w);
  check(b.m_audit.at("pd_previous_error")==0,"isolated history did not start at zero");
 }

 { // Boundary recovery is continuous for both orbit directions.
   for(int dir:{-1,1}) {
     Probe d;d.m_controlFixes=true;d.celue1=1;d.celue2=0;
     dbLRWheelVelocity wheels{};double previous=0;bool first=true;
     for(double radius:{7.8,7.9,7.99,8.0,8.01,8.1,8.2}) {
       dbROBOTPOSTURE r{};r.x=radius*cos(1.0);r.y=radius*sin(1.0);r.theta=1.0-dir*pi/2;
       d.CirclePassTargetlbj_M2(&r,{0,0},{100,0},dir,&wheels);
       double target=d.m_audit.at("target_heading_rad");
       if(!first)check(fabs(std::remainder(target-previous,2*pi))<.02,"8cm target discontinuity");
       first=false;previous=target;
     }
   }
 }
 { // Once behind the ball, small lateral noise must not cancel alignment.
   Probe d;d.m_controlFixes=true;d.m_cornerGoalY=104;d.isArriveFlag=1;
   ballInformation ball{};ball.x=185;ball.y=90;
   double angle=atan2(14.0,37.15),ux=cos(angle),uy=sin(angle);
   for(double lateral:{.5,1.0,-1.0,1.5,-1.5}) {
     dbROBOTPOSTURE r{};r.x=185-10*ux-lateral*uy;r.y=90-10*uy+lateral*ux;r.theta=angle+1;
     dbLRWheelVelocity w{};d.CS_ToPositionNew_1442(&r,ball,{185-10*ux,90-10*uy},70,0,&w,{});
     check(d.isArriveFlag,"small lateral drift cancelled shot alignment");
     check(d.m_cornerWait==0,"alignment introduced fixed waiting frames");
   }
 }

 { // Closed-loop shot alignment, both corners and initial turn directions.
   for(double gy:{76.0,104.0}) for(double initial:{-1.0,1.0}) {
     Probe d;d.m_controlFixes=true;d.m_cornerGoalY=gy;d.isArriveFlag=1;d.SpeedShoot=70;
     ballInformation ball{};ball.x=185;ball.y=90;
     const double angle=atan2(gy-90,37.15),ux=cos(angle),uy=sin(angle);
     dbPOINT prep{185-10*ux,90-10*uy};dbROBOTPOSTURE r{};r.x=prep.x;r.y=prep.y;r.theta=angle+initial;
     bool fired=false;
     for(int frame=0;frame<240;++frame) {
       dbROBOTPOSTURE measured=r;measured.theta+=(frame%2?.004:-.004);
       dbLRWheelVelocity w{};d.CS_ToPositionNew_1442(&measured,ball,prep,70,0,&w,{});
       if(d.m_cornerCommitted){fired=true;check(w.LeftValue==70 && w.RightValue==70,"shot release speed changed");break;}
       double v=(w.LeftValue+w.RightValue)/2,omega=(w.RightValue-w.LeftValue)/7;
       r.x+=v*cos(r.theta)/60;r.y+=v*sin(r.theta)/60;r.theta+=omega/60;
     }
     check(fired,"noisy closed-loop alignment failed to release within 4 seconds");
   }
 }
 { Probe a,b,fresh;dbROBOTPOSTURE robot{};dbLRWheelVelocity tmp{},one{},two{};
   a.ToPositionPD(&robot,{100,40},70,20,&tmp);
   check(a.m_positionError!=0 && b.m_positionError==0,"PD history shared across objects");
   b.ToPositionPD(&robot,{100,10},70,20,&one);
   fresh.ToPositionPD(&robot,{100,10},70,20,&two);
   check(one.LeftValue==two.LeftValue&&one.RightValue==two.RightValue,"prior run changed new run PD output");
   a.Initialize();check(a.m_positionError==0,"PD history not reset");
 }
 // Wheel ramp respects real frame intervals and retains reverse commands.
 for(double dt:{1.0/60,1.0/90}) {
  fira::std13::TransitionGuide g;double prevL=0,prevR=0;
  for(int f=0;f<120;f++) {
   double l=f<60?70:-70,r=f<60?30:-30;g.wheels(l,r,dt);
   check(fabs(l-prevL)<=600*dt+1e-8&&fabs(r-prevR)<=600*dt+1e-8,"wheel slew bound exceeded");
   prevL=l;prevR=r;
  }
  check(prevL<0&&prevR<0,"smoother disabled legacy reversing");
  g.steer(pi-.02,1,dt);double h=g.steer(-pi+.02,2,dt);
  check(fabs(h-(pi-.02))<=8*dt+1e-8,"heading wrap made a full turn");
  for(int f=0;f<100;f++){double next=g.steer(.1,3,dt);check(fabs(next-h)<=8*dt+1e-8,"heading jumped after transition timeout");h=next;}

 }
 {Probe d;d.m_transition.left=50;d.m_releaseWindow=1;d.Initialize();
  check(!d.m_transition.wheelsValid&&d.m_transition.left==0&&d.m_releaseWindow==0,"transition state leaked across matches");
 }
 {fira::std13::ShotApproach a;a.plan(145,35,1.2,185,90,104);
  double dx=a.p[3].x-a.p[2].x,dy=a.p[3].y-a.p[2].y;
  check(fabs(dx*a.uy-dy*a.ux)<1e-8&&dx*a.ux+dy*a.uy>0,"curve terminal heading not aligned");
  double left=0,right=0;a.command(a.p[3].x,a.p[3].y,atan2(a.uy,a.ux),70,left,right);
  check(left>0&&right>0,"curve stops at preparation point");
 }
 {Probe d;BallInformation ball{};ball.x=185;ball.y=90;dbROBOTPOSTURE robot{};
  robot.x=178;robot.y=90;robot.theta=0;dbLRWheelVelocity out{};
  d.Vect_MidShoot1(robot,ball,&out);
  check(!d.m_cornerCommitted&&fabs(out.LeftValue+out.RightValue)>1,"unsafe centre shot stalled instead of repositioning");
 }
 for(bool upper:{false,true}){
  Probe d;BallInformation ball{};ball.x=183;ball.y=90;
  dbROBOTPOSTURE robot{};robot.x=165;robot.y=upper?85:95;dbPOINT goal{},prep{};
  d.choosebestpt(robot,ball,&goal,&prep);
  check(goal.y==(upper?104:76)&&goal.x==222.15,"wrong inner-corner target");
  check(std::abs(std::hypot(prep.x-ball.x,prep.y-ball.y)-10)<1e-10,"preparation distance changed");
  double gx=goal.x-ball.x,gy=goal.y-ball.y,px=ball.x-prep.x,py=ball.y-prep.y;
  check(std::abs(gx*py-gy*px)<1e-8&&gx*px+gy*py>0,"preparation is not behind shot line");
  robot.y=upper?100:80;d.choosebestpt(robot,ball,&goal,&prep);
  check(goal.y==(upper?104:76),"corner flipped after crossing ball y");
  // Release 30 cm behind the ball, before reaching either preparation point.
  double length=hypot(gx,gy);
  robot.x=ball.x-30*gx/length;robot.y=ball.y-30*gy/length;robot.theta=atan2(gy,gx);
  dbLRWheelVelocity out{};bool fired=false;
  for(int f=0;f<8;f++){out={};d.Vect_MidShoot1(robot,ball,&out);if(d.m_cornerCommitted){fired=true;break;}}
  check(fired&&out.LeftValue==70&&out.RightValue==70,"aligned shot not released at configured speed");
  double keeperY=ball.y+(211-ball.x)*tan(robot.theta);
  check(upper?keeperY>96.15:keeperY<83.85,"central keeper blocks ideal shot");
  ball.x+=2;ball.y+=upper?1:-1;d.Vect_MidShoot1(robot,ball,&out);
  check(d.m_cornerCommitted&&out.LeftValue>50&&out.RightValue>50,"moving ball restarted alignment");
  d.Initialize();check(d.m_cornerGoalY==0&&!d.m_cornerCommitted&&d.m_cornerStable==0,"shot state not reset");
  ball.x=183;ball.y=90;robot.x=165;robot.y=upper?85:95;d.choosebestpt(robot,ball,&goal,&prep);
  robot.x=prep.x;robot.y=prep.y;robot.theta=atan2(goal.y-ball.y,goal.x-ball.x)+pi;
  for(int f=0;f<12;f++)d.Vect_MidShoot1(robot,ball,&out);
  check(!d.m_cornerCommitted,"backwards heading released a shot");
  // Direction alone is insufficient: a laterally displaced robot must reposition.
  d.Initialize();robot.x=165;robot.y=upper?85:95;d.choosebestpt(robot,ball,&goal,&prep);
  robot.x=prep.x;robot.y=prep.y+3;robot.theta=atan2(goal.y-ball.y,goal.x-ball.x);
  for(int f=0;f<12;f++)d.Vect_MidShoot1(robot,ball,&out);
  check(!d.m_cornerCommitted,"side contact released a shot");
 }
 std::cout<<"corner units PASS: both corners, legacy prep, curve terminal tangent, reset, rolling full-speed release, keeper clearance, no reverse/side shot\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
