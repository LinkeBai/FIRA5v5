#include "std13/Std13Runner.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
using namespace fira;
void require(bool v,const char* message){if(!v)throw std::runtime_error(message);}
bool zero(const std::array<WheelVelocity,12>& o){for(auto w:o)if(w.left!=0||w.right!=0)return false;return true;}
VisionResult makeVision(int robot,bool half,double x,double y,double th,double bx,double by){
 VisionResult v{};v.numOurRobots=1;v.robotIDs[0]=robot-1;
 v.ourRobots[0]=Pose2D(half?220-x:x,half?y:180-y,-(half?th-PI:th));
 v.ball=Vec2(half?220-bx:bx,half?by:180-by);v.ballVisible=true;return v;
}
void units(){
 std13::Params defaults;require(!defaults.smoothTransitions && !defaults.prepareFinalShot && !defaults.rollingShot,"post-14:42 experiment enabled by default");
 std13::Runner r;std::array<WheelVelocity,12> o{};
 auto v=makeVision(5,false,37.5,90,0,183,90);
 r.step(v,o);require(zero(o),"unprepared runner moved");
 std13::Params p;p.robotNo=5;p.r2=20;for(char c:std::string("ADEGIJM"))p.selected[c-'A']=true;
 r.prepare(p);r.step(v,o);require(!zero(o),"selected robot failed to move");
 auto baseline=o;
 for(int k=0;k<12;k++)if(k!=5)require(o[k].left==0&&o[k].right==0,"wrong robot output");
 auto missing=v;missing.numOurRobots=0;r.step(missing,o);require(zero(o),"missing robot moved");
 missing=v;missing.ballVisible=false;r.step(missing,o);require(zero(o),"missing ball moved");
 missing=v;missing.robotIDs[0]=0;r.step(missing,o);require(zero(o),"wrong detected id moved");
 missing=v;missing.ourRobots[0].theta=std::numeric_limits<double>::quiet_NaN();r.step(missing,o);require(zero(o),"NaN heading moved");
 missing=v;missing.ball.x=std::numeric_limits<double>::infinity();r.step(missing,o);require(zero(o),"infinite ball moved");
 r.prepare(p);r.step(v,o);require(o[5].left==baseline[5].left&&o[5].right==baseline[5].right,"reset changed first command");
 for(int id:{-1,0,6,12}){auto q=p;q.robotNo=id;r.prepare(q);r.step(v,o);require(zero(o)&&!r.status().active,"invalid id accepted");}
 {auto q=p;q.selected[1]=true;r.prepare(q);r.step(v,o);require(zero(o)&&!r.status().active,"eight points accepted");}
 {auto q=p;q.smallRadius=true;q.r2=0;r.prepare(q);r.step(v,o);require(zero(o)&&!r.status().active,"zero radius accepted");}
 {auto q=p;q.speedCircle=std::numeric_limits<double>::quiet_NaN();r.prepare(q);r.step(v,o);require(zero(o)&&!r.status().active,"NaN speed accepted");}
 std::cout<<"unit: inactive, selected ID, other outputs, missing observations, nonfinite inputs, reset, invalid settings PASS\n";
}
void homeUnits(){
 for(bool half:{false,true})for(int robot:{1,5}){
  std13::Runner r;std13::Params p;p.robotNo=robot;p.rightHalf=half;
  r.prepareHome(p);std::array<WheelVelocity,12> out;
  auto v=makeVision(robot,half,37.5,90,0,183,90);v.ballVisible=false;
  r.home(v,out);require(zero(out)&&r.status().homeArrived,"home midpoint/no-ball arrival failed");
  v=makeVision(robot,half,35,90,0,183,90);r.prepareHome(p);r.home(v,out);
  require(!r.status().homeArrived&&!zero(out),"previous 35cm target incorrectly accepted");
  v=makeVision(robot,half,37.5,90,PI,183,90);r.prepareHome(p);r.home(v,out);
  require(!r.status().homeArrived&&!zero(out),"home accepted backwards heading");
  v.numOurRobots=0;r.home(v,out);require(zero(out),"home missing robot moved");
  v=makeVision(robot,half,37.5,90,0,183,90);r.home(v,out);
  v=makeVision(robot,half,38.5,90,.1,183,90);r.home(v,out);require(zero(out)&&r.status().homeArrived,"home vision jitter restarted motion");
  for(auto start:std::array<Pose2D,4>{Pose2D(15,40,0),Pose2D(75,130,2),Pose2D(35,90,0),Pose2D(37.5,90,PI)}){
   r.prepareHome(p);double x=start.x,y=start.y,th=start.theta;
   WheelVelocity pending[3]{};int frame=0;
   for(;frame<2500 && !r.status().homeArrived;frame++){
    v=makeVision(robot,half,x,y,th,183,90);v.ballVisible=false;r.home(v,out);
    for(int k=0;k<12;k++)if(k!=robot)require(out[k].left==0&&out[k].right==0,"home moved another robot");
    pending[2]=pending[1];pending[1]=pending[0];pending[0]=out[robot];
    double l=pending[2].left,rr=pending[2].right;
    th+=(rr-l)/7*.04;x+=(rr+l)/2*std::cos(th)*.04;y+=(rr+l)/2*std::sin(th)*.04;
   }
   require(r.status().homeArrived&&std::hypot(x-37.5,y-90)<3&&std::abs(std::remainder(th,2*PI))<.18,"home closed-loop convergence failed");
  }
  r.prepare(p);require(!r.status().homing,"match prepare retained homing state");
 }
 std::cout<<"home: field mirror, robot selection, target, heading, no-ball, dropout, hysteresis, 16 delayed closed loops PASS\n";
}
int main(int argc,char**argv)try{
 units();homeUnits();if(argc<2)return 0;
 bool baseline1425=argc>2 && std::string(argv[2])=="baseline1425";
 bool strictBaseline=baseline1425 || (argc>2 && std::string(argv[2])=="baseline1442");
 bool mutation=argc>2 && !strictBaseline; // Deliberately reverse heading to prove fixtures detect adapter regressions.
 std::ifstream in(argv[1]);require(bool(in),"missing golden file");
 std13::Runner r;std13::Params p;std::string line;long frames=0,cases=0,unchangedFrames=0;double maxError=0;bool wasShooting=false;
 while(std::getline(in,line)){
  std::istringstream s(line);char kind;s>>kind;
  if(kind=='C'){
   int mask,half,robot,dir;double radius;s>>mask>>half>>robot>>radius>>dir;
   p={};p.smoothTransitions=false;p.prepareFinalShot=false;p.robotNo=robot;p.rightHalf=half!=0;p.r2=std::abs(radius);p.smallRadius=radius>0;
   for(int j=0;j<13;j++)p.selected[j]=((mask>>j)&1)!=0;
   p.clockOverride.fill(dir);p.original1425Shot=baseline1425;p.isolatedPositionHistory=!baseline1425;r.prepare(p);wasShooting=false;cases++;continue;
  }
  require(kind=='F',"bad golden record");
  double x,y,th,bx,by,l,rr;int done,total,shot,goal;std::string order;
  s>>x>>y>>th>>bx>>by>>l>>rr>>done>>total>>shot>>goal>>order;require(bool(s),"truncated golden row");
  auto v=makeVision(p.robotNo,p.rightHalf,x,y,th,bx,by);
  if(mutation)v.ourRobots[0].theta=-v.ourRobots[0].theta;
  std::array<WheelVelocity,12> o{};r.step(v,o);auto st=r.status();
  require(std::isfinite(o[p.robotNo].left)&&std::isfinite(o[p.robotNo].right),"nonfinite output");
  // Compare non-shooting motion with the frozen original (per-run PD reset).
  // Shooting wheel outputs intentionally differ; its state and isolation still apply.
  double e=(wasShooting&&!strictBaseline)?0:std::max(std::abs(o[p.robotNo].left-l),std::abs(o[p.robotNo].right-rr));maxError=std::max(maxError,e);
  if(!wasShooting||strictBaseline)unchangedFrames++;
  wasShooting=bool(shot);
  if(e>1e-8||!std::isfinite(e)||st.circled!=done||st.total!=total||st.shooting!=bool(shot)||st.goal!=bool(goal)||st.order!=order){
   std::cerr<<"Mismatch case="<<cases<<" frame="<<frames<<" error="<<e<<" actual="<<o[p.robotNo].left<<","<<o[p.robotNo].right<<" expected="<<l<<","<<rr<<" status="<<st.circled<<","<<st.total<<","<<st.shooting<<","<<st.goal<<","<<st.order<<" expected="<<done<<","<<total<<","<<shot<<","<<goal<<","<<order<<"\n";return 1;
  }
  for(int k=0;k<12;k++)if(k!=p.robotNo)require(o[k].left==0&&o[k].right==0,"extra robot moved");
  frames++;
 }
 require(frames>200000&&cases>3400,"insufficient golden coverage");
 std::cout<<"golden PASS cases="<<cases<<" state frames="<<frames<<" unchanged non-shooting wheel frames="<<unchangedFrames<<" max wheel error="<<maxError<<"\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
