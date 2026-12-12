from pathlib import Path
p=Path('tests/std13_golden/corner_test.cpp');s=p.read_text(encoding='utf8');pos=s.index(' { Probe a,b,fresh;')
block=''' { // Closed-loop shot alignment, both corners and initial turn directions.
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
'''
s=s[:pos]+block+s[pos:];p.write_text(s,encoding='utf8')
