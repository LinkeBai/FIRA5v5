#include "std13/ArcPlanner.hpp"
#include <cstdio>
#include "std13/IndependentController.hpp"
#include "std13/RoutePlanner.hpp"
#include "std13/Std13Controller.hpp"
int main() {
    bool ok=true;
    for(double radius : {13.0,15.0}) for(int dir : {-1,1}) {
        fira::std13::ArcState s{radius,0,dir*1.5707963267948966};
        double ql[3]={},qr[3]={},maxError=0,angle=0,last=0;
        for(int i=0;i<1800;++i) {
            auto c=fira::std13::regulatedArc(s,0,0,radius,dir,0,0,50);
            for(int j=2;j>0;--j){ql[j]=ql[j-1];qr[j]=qr[j-1];}
            ql[0]=c.left;qr[0]=c.right;
            double v=(ql[2]+qr[2])/2,w=(qr[2]-ql[2])/7;
            s.theta+=w/60;s.x+=v*std::cos(s.theta)/60;s.y+=v*std::sin(s.theta)/60;
            double a=std::atan2(s.y,s.x);angle+=dir*std::remainder(a-last,6.283185307179586);last=a;
            maxError=std::max(maxError,std::abs(std::hypot(s.x,s.y)-radius));
        }
        std::printf("radius=%.0f dir=%d max_radial_error=%.3fcm accumulated_angle=%.3f rad\n",radius,dir,maxError,angle);
        ok=ok && maxError<0.5 && angle>30;
    }
    for (int dir : {-1,1}) {
        fira::std13::ControllerState state;
        fira::std13::beginArc(state,0,0,15,dir,15,0);
        bool completed=false;
        for(int i=1;i<=900;++i) {
            double a=dir*i*0.01;
            bool done=fira::std13::updateArc(state,15*std::cos(a),15*std::sin(a),15,-dir*100);
            if(done) { ok=ok && i==629;completed=true;break; }
        }
        ok=ok && completed;
        ok=ok && !fira::std13::updateArc(state,15,0,15,dir*100);
        fira::std13::beginArc(state,0,0,15,dir,15,0);
        for(int i=0;i<1000;++i) {
            double a=0.1*std::sin(i*0.1);
            ok=ok && !fira::std13::updateArc(state,15*std::cos(a),15*std::sin(a),15,100);
        }
        ok=ok && std::abs(state.arcAngle)<0.2;
    }
    std::printf("full-lap, one-shot completion and rocking rejection: %s\n",ok?"PASS":"FAIL");
    int routes=0;
    for(int mask=0;mask<(1<<13);++mask) {
        std::array<bool,13> selected{};int count=0;
        for(int i=0;i<13;++i) {selected[i]=(mask&(1<<i))!=0;count+=selected[i];}
        if(count!=7) continue;
        auto route=fira::std13::planRoute(selected,37.5,90,175,90);
        int recovered=0;for(int id:route.order) recovered|=1<<id;
        ok=ok && route.valid && route.order.size()==7 && recovered==mask && route.length>0;
        ++routes;
    }
    ok=ok && !fira::std13::planRoute({},0,0,0,0).valid;
    std::printf("route membership %d combinations: %s\n",routes,ok?"PASS":"FAIL");
    // Replay the blue-5 stalled pose with integer commands, motor deadband,
    // and two-frame latency. Both mirrored corner directions must settle and fire.
    for(int side : {-1,1}) {
        fira::std13::IndependentController c;
        c.initialized=true;c.route.valid=true;c.completed=7;c.shooting=true;
        c.goalY=side<0?76.5:103.5;c.arc.state=fira::std13::MotionState::ShotAlign;
        fira::std13::ArcState pose{167.58,side<0?95.67:84.33,side*0.4424};
        double by=side<0?89.05:90.95;
        double queue[3]={};bool fired=false;
        for(int i=0;i<450;++i) {
            auto cmd=c.step(pose,184.97,by,{}, {},15,70,50,70);
            if(c.arc.state==fira::std13::MotionState::ShotFire) {fired=true;break;}
            double l=static_cast<int>(cmd.left),r=static_cast<int>(cmd.right);
            if(std::abs(l)<4) l=0;if(std::abs(r)<4) r=0;
            queue[2]=queue[1];queue[1]=queue[0];queue[0]=(r-l)/7;
            pose.theta+=queue[2]/90;
        }
        std::printf("blue5 stalled alignment side=%d: %s\n",side,fired?"PASS":"FAIL");
        ok=ok && fired;
    }
    {
        fira::std13::IndependentController c;
        c.initialized=true;c.route.valid=true;c.completed=7;c.goalY=76.5;
        c.arc.state=fira::std13::MotionState::ShotApproach;
        double angle=std::atan2(76.5-90,220-185);
        fira::std13::ArcState pose{185-24*std::cos(angle),90-24*std::sin(angle),angle};
        for(int i=0;i<18;++i) {
            auto cmd=c.step(pose,185,90,{}, {},15,70,50,70);
            ok=ok && cmd.left+cmd.right>0;
            ok=ok && c.arc.state!=fira::std13::MotionState::ShotAlign;
        }
        ok=ok && c.arc.state==fira::std13::MotionState::ShotFire;
        std::printf("rolling aligned approach (no stop): %s\n",ok?"PASS":"FAIL");
    }
    // Blue-1 alignment: measured stall location, noisy heading, integer transport,
    // motor deadband and command latency. Validate the TRUE pose when firing.
    for(int side : {-1,1}) {
        fira::std13::IndependentController c;
        c.initialized=true;c.route.valid=true;c.completed=7;c.shooting=true;
        c.goalY=side<0?76.5:103.5;c.arc.state=fira::std13::MotionState::ShotAlign;
        fira::std13::ArcState truth{162.3,side<0?98.93:81.07,side*.40};
        const double bx=183.16,by=side<0?90.19:89.81;
        double queue[9]={};bool fired=false,safe=false;
        for(int i=0;i<900;++i) {
            auto observed=truth;
            observed.theta+=.065*std::sin(i*2.1)+.018*std::sin(i*.7);
            auto cmd=c.step(observed,bx,by,{}, {},15,70,50,70);
            if(c.arc.state==fira::std13::MotionState::ShotFire) {
                fired=true;
                double y=by+(222.15-bx)*std::tan(truth.theta);
                double cross=std::abs(-(bx-truth.x)*std::sin(truth.theta)+(by-truth.y)*std::cos(truth.theta));
                safe=(side<0?(y>=73 && y<=78):(y>=102 && y<=107)) && cross<1;
                break;
            }
            double l=static_cast<int>(cmd.left),r=static_cast<int>(cmd.right);
            if(std::abs(l)<4) l=0;if(std::abs(r)<4) r=0;
            for(int k=8;k>0;--k) queue[k]=queue[k-1];
            queue[0]=(r-l)/7;truth.theta+=queue[8]/90;
        }
        std::printf("blue1 noisy alignment side=%d fire=%d safe_ray=%d\n",side,fired,safe);
        ok=ok && fired && safe;
    }
    for(int side : {-1,1}) {
        fira::std13::IndependentController c;
        c.initialized=true;c.route.valid=true;c.completed=7;c.goalY=side<0?76.5:103.5;
        c.arc.state=fira::std13::MotionState::ShotApproach;
        const double angle=std::atan2(side*10.5,222.15-185);
        fira::std13::ArcState pose{185-24*std::cos(angle),90-24*std::sin(angle),angle};
        fira::std13::ArcCommand cmd;
        for(int i=0;i<18;++i) cmd=c.step(pose,185,90,{}, {},15,70,50,70);
        const bool passed=c.arc.state==fira::std13::MotionState::ShotFire && std::abs(cmd.left-70)<1e-6 && std::abs(cmd.right-70)<1e-6;
        std::printf("non-corner oblique full-speed shot side=%d: %s\n",side,passed?"PASS":"FAIL");
        ok=ok && passed;
    }
    {
        fira::std13::IndependentController c;
        std::array<bool,13> selected{};
        for(int id : {0,3,4,6,8,9,12}) selected[id]=true;
        c.step({37.5,90,0},185,90,selected,{},13,70,50,70);
        bool tangents=true;
        for(int k=0;k<7;++k) {
            const int id=c.route.order[k];
            const double a=std::atan2(c.plannedEntryY[k]-fira::std13::kPointY[id],c.plannedEntryX[k]-fira::std13::kPointX[id]);
            const double nx=k<6?c.plannedEntryX[k+1]:167;
            const double ny=k<6?c.plannedEntryY[k+1]:90;
            const double dx=nx-c.plannedEntryX[k],dy=ny-c.plannedEntryY[k];
            tangents=tangents && (-std::sin(a)*dx+std::cos(a)*dy)/std::hypot(dx,dy)>.999;
        }
        ok=ok && tangents;
        std::printf("entry points pre-align full-lap departures: %s\n",tangents?"PASS":"FAIL");
    }
    return ok?0:1;
}
