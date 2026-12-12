#pragma once
// Test-only interface for running identical physics against the frozen original.
// Does not include production Runner or any new controller headers.
#include "core/Types.hpp"
#include <array>
#include <memory>
#include <string>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include "DecisionMakingx.h"
#undef min
#undef max
namespace fira::std13 {
inline constexpr double kPointX[]={55,55,55,55,110,110,110,110,110,165,165,165,165};
inline constexpr double kPointY[]={150,120,60,30,150,120,90,60,30,150,120,60,30};
struct Params{int robotNo=1;double r2=20,speedLine=70,speedCircle=50,speedShoot=70;bool rightHalf=false,smallRadius=true;std::array<bool,13>selected{};std::wstring logDir;};
struct Status{int circled=0;bool shooting=false,goal=false;std::string order;};
class Runner {
 std::unique_ptr<CDecisionMakingx> d;Params p;Status s;FILE* log=nullptr;int frame=0;
public:
 ~Runner(){if(log)std::fclose(log);}
 void prepare(const Params& input){
  p=input;s={};d=std::make_unique<CDecisionMakingx>();d->Initialize();
  DEGame g{};g.DEGameMode=2;g.DEGameGround=p.rightHalf?RightArea:LeftArea;g.DEStartMode=NormalStart;g.DEStartState=Attack;d->InitDEG(g);
  d->m_decisionparamter.nReset=0;d->Method=3;d->Changenumber=d->tt=p.robotNo;d->celue1=d->celue2=p.smallRadius?2:1;
  d->r2=p.r2;d->SpeedLine=p.speedLine;d->SpeedCircle=p.speedCircle;d->SpeedShoot=p.speedShoot;
  for(int i=0;i<13;i++)d->selectpoint[i]=p.selected[i];for(int k=0;k<8;k++)d->clock_line_m3[k]=0;
  if(!p.logDir.empty()){
   std::filesystem::create_directories(p.logDir);log=_wfopen((std::filesystem::path(p.logDir)/L"reference.csv").c_str(),L"w");
   if(log)std::fprintf(log,"frame,x,y,th,bx,by,obj,L,R\n");
  }
 }
 const Status& status()const{return s;}
 void step(const VisionResult& v,std::array<WheelVelocity,12>& out){
  out={};RobotInford own[11]{},opp[11]{};
  for(int i=0;i<v.numOurRobots;i++){int id=v.robotIDs[i];own[id].x=v.ourRobots[i].x;own[id].y=v.ourRobots[i].y;own[id].theta=-v.ourRobots[i].theta*180/PI;}
  own[10].x=v.ball.x;own[10].y=v.ball.y;d->Startx(own,opp);
  out[p.robotNo]={d->rbV[p.robotNo].LeftValue,d->rbV[p.robotNo].RightValue};
  s.circled=std::min(d->ObjectNo-1,d->nTspPts-2);s.shooting=d->ObjectNo>d->nTspPts-2;s.goal=d->IsShootFinished;
  if(s.order.empty())for(int k=1;k<d->nTspPts-1;k++)for(int j=0;j<13;j++)if(d->Obstacles_tsp[k].x==kPointX[j]&&d->Obstacles_tsp[k].y==kPointY[j])s.order+=char('A'+j);
  if(log)std::fprintf(log,"%d,%.2f,%.2f,%.4f,%.2f,%.2f,%d,%.1f,%.1f\n",frame++,d->Robot[p.robotNo].x,d->Robot[p.robotNo].y,d->Robot[p.robotNo].theta,d->ball.x,d->ball.y,d->ObjectNo,out[p.robotNo].left,out[p.robotNo].right);
 }
};
}
