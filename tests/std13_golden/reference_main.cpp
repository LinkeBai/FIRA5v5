// This executable only links the frozen external original, not Runner or fira_std13.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include "DecisionMakingx.h"

const double xs[]={55,55,55,55,110,110,110,110,110,165,165,165,165};
const double ys[]={150,120,60,30,150,120,90,60,30,150,120,60,30};
std::string order(CDecisionMakingx& d) {
 std::string s;
 for(int k=1;k<d.nTspPts-1;k++) for(int j=0;j<13;j++)
  if(std::abs(d.Obstacles_tsp[k].x-xs[j])<.1 && std::abs(d.Obstacles_tsp[k].y-ys[j])<.1) s+=char('A'+j);
 return s.empty()?"-":s;
}
int main(int argc,char** argv) {
 if(argc!=2) return 2;
 std::ofstream out(argv[1]); out<<std::setprecision(17);
 long frames=0; int cases=0,shotFrames=0,goalFrames=0;
 auto run=[&](int mask,int half,int robot,double radius,int direction,bool extended){
  auto p=std::make_unique<CDecisionMakingx>(); auto& d=*p;
  d.Initialize(); DEGame game{};game.DEGameMode=2;game.DEGameGround=half;game.DEStartMode=NormalStart;game.DEStartState=Attack;d.InitDEG(game);
  d.m_decisionparamter.nReset=0;d.Method=3;d.Changenumber=robot;d.tt=robot;d.celue1=d.celue2=radius>0?2:1;d.r2=std::abs(radius);
  d.SpeedLine=70;d.SpeedCircle=50;d.SpeedShoot=70;
  for(int i=0;i<13;i++)d.selectpoint[i]=(mask>>i)&1;
  for(int i=0;i<8;i++)d.clock_line_m3[i]=direction;
  out<<"C "<<mask<<' '<<half<<' '<<robot<<' '<<radius<<' '<<direction<<'\n'; cases++;
  auto frame=[&](double x,double y,double th,double bx=183,double by=90){
   // Fixture inputs use canonical y-up radians; original input conversion is
   // intentionally independent of the new-system VisionResult adapter.
   RobotInford me[11]{},op[11]{};
   me[robot-1].x=half?220-x:x;me[robot-1].y=half?y:180-y;
   me[robot-1].theta=(half?th-pi:th)*180/pi;
   me[10].x=half?220-bx:bx;me[10].y=half?by:180-by;
   d.Startx(me,op);
   int total=d.nTspPts-2,done=(std::min)(d.ObjectNo-1,total);
   bool shooting=d.ObjectNo>total;
   auto l=d.rbV[robot].LeftValue,r=d.rbV[robot].RightValue;
   if(!std::isfinite(l)||!std::isfinite(r)) throw std::runtime_error("nonfinite original wheel output");
   out<<"F "<<x<<' '<<y<<' '<<th<<' '<<bx<<' '<<by<<' '<<l<<' '<<r<<' '<<done<<' '<<total<<' '<<shooting<<' '<<d.IsShootFinished<<' '<<order(d)<<'\n';
   frames++;shotFrames+=shooting;goalFrames+=d.IsShootFinished;
  };
  frame(37.5,90,0);
  if(!extended)return;
  double a=std::atan2(d.Obstacles_tsp[1].y-90,d.Obstacles_tsp[1].x-37.5);
  for(int f=0;f<4;f++)frame(37.5,90,a);
  // Input replay deliberately spans two revolutions, both radial sides, and
  // headings across +/-pi. No controller counters are forced to reach shooting.
  for(int k=1;k<=7;k++) {
   const auto c=d.Obstacles_tsp[k];int dir=d.clock_used[k];
   for(int f=0;f<360;f++) {
    double angle=dir*f*4*pi/359,rr=std::abs(radius)+1.0*std::sin(f*.1);
    frame(c.x+rr*std::cos(angle),c.y+rr*std::sin(angle),std::remainder(angle+dir*pi/2,2*pi));
   }
  }
  for(int f=0;f<120;f++)frame(160+f*.16,90+8*std::sin(f*.08),.35*std::sin(f*.1));
  for(int f=0;f<20;f++)frame(210,90,0,223,90);
 };
 // Exhaustive route/robot mapping and both field sides, with varied heading starts.
 for(int mask=0;mask<(1<<13);mask++) {
  int count=0;for(int i=0;i<13;i++)count+=(mask>>i)&1;
  if(count!=7)continue;
  for(int half=0;half<2;half++)run(mask,half,1+(mask%5),20,0,false);
 }
 int masks[]={0x1559,0x007f,0x1fc0};
 // Seven-point arbitrary set plus upper/lower subsets, all wheel addresses and directions.
 masks[0]=0;for(char c:std::string("ADEGIJM"))masks[0]|=1<<(c-'A');
 for(int mask:masks)for(int half=0;half<2;half++)for(int robot=1;robot<=5;robot++)for(int dir=-1;dir<=1;dir++)
  {run(mask,half,robot,robot%2?20:13,dir,true);run(mask,half,robot,-12,dir,true);}
 out.close();
 std::cout<<"reference cases="<<cases<<" frames="<<frames<<" shotFrames="<<shotFrames<<" goalFrames="<<goalFrames<<"\n";
 return out.fail()||shotFrames==0||goalFrames==0;
}
