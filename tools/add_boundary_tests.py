from pathlib import Path
p=Path('tests/std13_golden/corner_test.cpp');s=p.read_text(encoding='utf-8-sig');s=s.replace('using CDecisionMakingx::Vect_MidShoot1;','using CDecisionMakingx::CS_ToPositionNew_1442;using CDecisionMakingx::Vect_MidShoot1;')
pos=s.index('int main()try{')+len('int main()try{')
s=s[:pos]+'''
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
'''+s[pos:];p.write_text(s,encoding='utf-8')
