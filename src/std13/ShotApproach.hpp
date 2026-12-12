#pragma once
#include <cmath>
#include <algorithm>
namespace fira::std13 {
// A latched approach curve ends behind the ball with the strike-line tangent.
// The tangent continues past its end: arrival at a preparation point never
// requests a stop. It is used only by the legacy shooting phase.
struct ShotApproach {
    struct Point {double x=0,y=0;};
    Point p[4]{};double bx=0,by=0,ux=1,uy=0;int progress=0;bool planned=false;
    // Smoothed heading rate uses the 60 Hz regression model; release also checks
    // the requested turn, so a single noisy heading cannot release a shot.
    double lastHeading=0,angularRate=0,lastTurn=0; bool observed=false;
    Point at(double t) const {
        double a=1-t;
        return {a*a*a*p[0].x+3*a*a*t*p[1].x+3*a*t*t*p[2].x+t*t*t*p[3].x,
                a*a*a*p[0].y+3*a*a*t*p[1].y+3*a*t*t*p[2].y+t*t*t*p[3].y};
    }
    void plan(double x,double y,double heading,double ballX,double ballY,double goalY) {
        bx=ballX;by=ballY;double d=std::hypot(222.15-bx,goalY-by);
        ux=(222.15-bx)/(std::max)(d,1e-6);uy=(goalY-by)/(std::max)(d,1e-6);
        p[0]={x,y};p[3]={bx-25*ux,by-25*uy};
        double length=std::hypot(p[3].x-x,p[3].y-y);
        double handle=std::clamp(length*.4,8.0,28.0);
        p[1]={x+handle*std::cos(heading),y+handle*std::sin(heading)};
        p[2]={p[3].x-handle*ux,p[3].y-handle*uy};
        progress=0;planned=true;observed=false;angularRate=lastTurn=0;
    }
    void command(double x,double y,double heading,double speed,double& left,double& right) {
        if(observed) angularRate=.9*angularRate+.1*std::remainder(heading-lastHeading,6.283185307179586)*60;
        lastHeading=heading;observed=true;
        double best=1e100;int nearest=progress;
        for(int i=progress;i<=100;i++) {
            auto q=at(i*.01);double d=std::hypot(q.x-x,q.y-y);
            if(d<best){best=d;nearest=i;}
        }
        progress=nearest;
        double look=8.0,walk=0;auto target=at(nearest*.01),last=target;
        for(int i=nearest+1;i<=100 && walk<look;i++){
            target=at(i*.01);walk+=std::hypot(target.x-last.x,target.y-last.y);last=target;
        }
        if(walk<look){
            double beyond=(std::max)(0.0,(x-p[3].x)*ux+(y-p[3].y)*uy);
            target={p[3].x+(look-walk+beyond)*ux,p[3].y+(look-walk+beyond)*uy};
        }
        double dx=target.x-x,dy=target.y-y;
        double error=std::remainder(std::atan2(dy,dx)-heading,6.283185307179586);
        double approachSpeed=25+35*std::clamp((std::hypot(bx-x,by-y)-25)/30,0.0,1.0);
        double v=(std::min)(speed,approachSpeed)/(1+4*std::abs(error));
        v*=std::clamp((1.3-std::abs(error))/.5,0.0,1.0);
        double w=2*v*(-std::sin(heading)*dx+std::cos(heading)*dy)/(std::max)(dx*dx+dy*dy,.01);
        if(std::abs(error)>1.3){v=0;w=std::clamp(3*error,-3.0,3.0);}
        lastTurn=w;left=v-3.5*w;right=v+3.5*w;
    }
};
}
