#include "std13/Std13Runner.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <cmath>
#include <map>
int main(int argc,char** argv) {
    if(argc<2||argc>3) return 2;
    const std::string feature=argc==3?argv[2]:"final";
    if(feature!="baseline"&&feature!="final"&&feature!="rolling"&&feature!="smooth"&&feature!="fixes") return 2;
    std::ifstream input(argv[1]); if(!input) return 2;
    std::string line;std::getline(input,line);
    std::map<std::string,std::string> meta;std::istringstream header(line);
    for(std::string token;header>>token;) {auto pos=token.find('=');if(pos!=std::string::npos)meta[token.substr(0,pos)]=token.substr(pos+1);}
    fira::std13::Params p;
    p.robotNo=std::stoi(meta.at("robot"));p.r2=std::stod(meta.at("r2"));p.smallRadius=std::stoi(meta.at("smallRadius"));
    p.speedLine=std::stod(meta.at("line"));p.speedCircle=std::stod(meta.at("circle"));p.speedShoot=std::stod(meta.at("shoot"));p.rightHalf=meta.at("half")=="R";
    for(char c:meta.at("points"))p.selected[c-'A']=true;
    p.smoothTransitions=false;p.prepareFinalShot=false;
    // One controller per process: legacy static histories cannot leak across A/B paths.
    fira::std13::Runner current;
    if(feature=="final")p.prepareFinalShot=true;
    if(feature=="rolling")p.rollingShot=true;
    if(feature=="smooth")p.smoothTransitions=true;
    if(feature=="fixes")p.controlFixes=true;
    current.prepare(p);
    std::cout<<"frame,recorded_stage,left,right\n";
    while(std::getline(input,line)) {
        if(line.empty()||line[0]=='#'||line[0]=='f')continue;
        std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);double a[12];bool valid=true;
        for(double& x:a)if(!(row>>x)){valid=false;break;}if(!valid)continue;
        fira::VisionResult v;v.timestamp=a[1];v.numOurRobots=1;v.robotIDs[0]=p.robotNo-1;
        v.ourRobots[0]=fira::Pose2D(p.rightHalf?220-a[2]:a[2],p.rightHalf?a[3]:180-a[3],-(p.rightHalf?a[4]-fira::PI:a[4]));
        v.ball=fira::Vec2(p.rightHalf?220-a[5]:a[5],p.rightHalf?a[6]:180-a[6]);v.ballVisible=true;
        std::array<fira::WheelVelocity,12> now{};current.step(v,now);
        const int obj=std::clamp(int(a[7]),1,8);
        std::cout.precision(17);
        std::cout<<int(a[0])<<','<<obj<<','<<now[p.robotNo].left<<','<<now[p.robotNo].right<<'\n';
    }
}
