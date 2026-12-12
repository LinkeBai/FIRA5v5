#pragma once
#include "std13/RoutePlanner.hpp"
#include "std13/ArcPlanner.hpp"
#include "std13/Std13Controller.hpp"
namespace fira::std13 {
class IndependentController {
public:
    RoutePlan route;
    ControllerState arc;
    int completed=0;
    bool initialized=false, shooting=false, goal=false;
    double goalY=0,entryX=0,entryY=0;
    std::array<double,7> plannedEntryX{},plannedEntryY{};
    std::array<double,6> ballX{},ballY{};
    int ballSamples=0,ballIndex=0, alignSettleFrames=0;
    double shotCorrection=0, strikeHeading=0;
    bool strikeHeadingSet=false;
    std::array<double,7> alignHeading{};
    int alignHeadingCount=0,alignHeadingIndex=0,shotSteadyFrames=0;
    double lastShotMean=0;
    std::array<double,12> recentShotMeans{};
    int shotMeanCount=0,shotMeanIndex=0;
    bool entrySet=false, detouring=false;
    double detourX=0,detourY=0, avoidBallX=185,avoidBallY=90;
    bool clearSegment(double ax,double ay,double bx,double by) const {
        double dx=bx-ax,dy=by-ay,len2=dx*dx+dy*dy;
        for(int id:route.order) {
            double t=std::clamp(((kPointX[id]-ax)*dx+(kPointY[id]-ay)*dy)/std::max(len2,0.001),0.0,1.0);
            if(std::hypot(ax+t*dx-kPointX[id],ay+t*dy-kPointY[id])<11.0) {
                // A small tracking error inside the planning margin may recover
                // outward, but may never cross through the obstacle.
                if(std::hypot(ax-kPointX[id],ay-kPointY[id])<11.0 &&
                   (ax-kPointX[id])*dx+(ay-kPointY[id])*dy>0) continue;
                return false;
            }
        }
        double t=std::clamp(((avoidBallX-ax)*dx+(avoidBallY-ay)*dy)/std::max(len2,0.001),0.0,1.0);
        if(std::hypot(ax+t*dx-avoidBallX,ay+t*dy-avoidBallY)<10.0 &&
           !(std::hypot(ax-avoidBallX,ay-avoidBallY)<10.0 &&
             (ax-avoidBallX)*dx+(ay-avoidBallY)*dy>0)) return false;
        return true;
    }
    ArcCommand safeDrive(const ArcState& s,double x,double y,double speed) {
        if(detouring && std::hypot(s.x-detourX,s.y-detourY)<1.0) detouring=false;
        if(!detouring && !clearSegment(s.x,s.y,x,y)) {
            double best=1e9;
            for(int index=0;index<8;++index) for(int j=0;j<32;++j) {
                double a=j*6.283185307179586/32;
                double cx=index<7?kPointX[route.order[index]]:avoidBallX,cy=index<7?kPointY[route.order[index]]:avoidBallY;
                double wx=cx+16*std::cos(a),wy=cy+16*std::sin(a);
                if(wx<5 || wx>215 || wy<5 || wy>175) continue;
                if(!clearSegment(s.x,s.y,wx,wy)||!clearSegment(wx,wy,x,y)) continue;
                double cost=std::hypot(s.x-wx,s.y-wy)+std::hypot(x-wx,y-wy);
                if(cost<best) {best=cost;detourX=wx;detourY=wy;detouring=true;}
            }
            if(!detouring) {
                struct Waypoint {double x,y,cost;};
                std::vector<Waypoint> starts,ends;
                for(int index=0;index<8;++index) for(int j=0;j<32;++j) {
                    const double a=j*6.283185307179586/32;
                    const double cx=index<7?kPointX[route.order[index]]:avoidBallX;
                    const double cy=index<7?kPointY[route.order[index]]:avoidBallY;
                    const double wx=cx+16*std::cos(a),wy=cy+16*std::sin(a);
                    if(wx<5||wx>215||wy<5||wy>175) continue;
                    if(clearSegment(s.x,s.y,wx,wy)) starts.push_back({wx,wy,std::hypot(wx-s.x,wy-s.y)});
                    if(clearSegment(wx,wy,x,y)) ends.push_back({wx,wy,std::hypot(wx-x,wy-y)});
                }
                for(const auto& a:starts) for(const auto& b:ends) {
                    const double cost=a.cost+std::hypot(a.x-b.x,a.y-b.y)+b.cost;
                    if(cost<best && clearSegment(a.x,a.y,b.x,b.y)) {
                        best=cost;detourX=a.x;detourY=a.y;detouring=true;
                    }
                }
                if(!detouring) return {};
            }
        }
        return drive(s,detouring?detourX:x,detouring?detourY:y,speed);
    }
    ArcCommand drive(const ArcState& s,double x,double y,double speed) {
        double dx=x-s.x,dy=y-s.y;
        double error=wrap(std::atan2(dy,dx)-s.theta);
        double v=std::min(speed,2.5*std::hypot(dx,dy))*std::max(0.0,std::cos(error));
        if(std::abs(error)>.35) v*=std::clamp((.45-std::abs(error))/.10,0.0,1.0); // Blend turning into forward motion.
        double w=std::clamp(2.5*error,-4.0,4.0);
        return {v-3.5*w,v+3.5*w,0};
    }
    ArcCommand step(const ArcState& observation,double bx,double by,const std::array<bool,13>& selected,
                    const std::array<int,8>& directions,double radius,double lineSpeed,double circleSpeed,double shotSpeed) {
        ArcState s=observation;
        // Average angles on the unit circle only during stationary shot alignment.
        // Raw camera jitter must not restart alignment or alternate turn pulses.
        if(completed>=7 && arc.state!=MotionState::ShotFire) {
            alignHeading[alignHeadingIndex]=observation.theta;
            alignHeadingIndex=(alignHeadingIndex+1)%7;
            alignHeadingCount=std::min(7,alignHeadingCount+1);
            double sx=0,sy=0;
            for(int i=0;i<alignHeadingCount;++i) {sx+=std::cos(alignHeading[i]);sy+=std::sin(alignHeading[i]);}
            const double mean=std::atan2(sy,sx);
            recentShotMeans[shotMeanIndex]=mean;shotMeanIndex=(shotMeanIndex+1)%12;
            shotMeanCount=std::min(12,shotMeanCount+1);
            double lo=0,hi=0;
            for(int i=0;i<shotMeanCount;++i) {const double d=wrap(recentShotMeans[i]-mean);lo=std::min(lo,d);hi=std::max(hi,d);}
            shotSteadyFrames=(shotMeanCount==12 && hi-lo<.07)?10:0;
            lastShotMean=mean;
            if(arc.state==MotionState::ShotAlign) s.theta=mean;
        } else {alignHeadingCount=0;alignHeadingIndex=0;shotSteadyFrames=0;shotMeanCount=0;shotMeanIndex=0;}
        avoidBallX=bx;avoidBallY=by;
        ballX[ballIndex]=bx;ballY[ballIndex]=by;
        ballIndex=(ballIndex+1)%6;ballSamples=std::min(6,ballSamples+1);
        if(!initialized) {
            route=planRoute(selected,s.x,s.y,bx-18,by); initialized=true;
            if(route.valid) {
                // Plan backwards: after one revolution the entry point becomes
                // the exit point, with its tangent aimed at the next entry.
                double nx=bx-18,ny=by;
                for(int k=6;k>=0;--k) {
                    const int id=route.order[k];
                    const double cx=kPointX[id],cy=kPointY[id];
                    const int dir=directions[k+1]==0?1:directions[k+1];
                    const double d=std::hypot(nx-cx,ny-cy);
                    const double angle=std::atan2(ny-cy,nx-cx)-dir*std::acos(std::clamp(radius/std::max(d,radius),0.0,1.0));
                    plannedEntryX[k]=cx+radius*std::cos(angle);
                    plannedEntryY[k]=cy+radius*std::sin(angle);
                    nx=plannedEntryX[k];ny=plannedEntryY[k];
                }
            }
        }
        if(!route.valid || goal) return {};
        if(completed<7) {
            int id=route.order[completed];double cx=kPointX[id],cy=kPointY[id];
            int dir=directions[completed+1];if(dir==0) dir=1;
            if(!entrySet) {
                entryX=plannedEntryX[completed];entryY=plannedEntryY[completed];
                entrySet=true;arc.state=MotionState::ArcEntry;
            }
            if(arc.state==MotionState::ArcEntry) {
                if(std::hypot(s.x-entryX,s.y-entryY)>3.0 || std::abs(std::hypot(s.x-cx,s.y-cy)-radius)>1.5) return safeDrive(s,entryX,entryY,std::min(lineSpeed,40.0));
                beginArc(arc,cx,cy,radius,dir,s.x,s.y);
            }
            double nx=bx-18,ny=by;
            if(completed<6) {nx=kPointX[route.order[completed+1]];ny=kPointY[route.order[completed+1]];}
            if(updateArc(arc,s.x,s.y,nx,ny)) {++completed;entrySet=false;detouring=false;return {};}
            return regulatedArc(s,cx,cy,radius,dir,nx,ny,circleSpeed);
        }
        shooting=true;
        if(goalY==0) {goalY=s.y>by?76.5:103.5;arc.state=MotionState::ShotApproach;}
        if(bx>=222.15 && by>=72.15 && by<=107.85) {goal=true;arc.state=MotionState::Finished;return {};}
        double dx=220-bx,dy=goalY-by,len=std::max(0.01,std::hypot(dx,dy));
        double ux=dx/len,uy=dy/len;
        double px=bx-18*ux,py=by-18*uy;
        double error=wrap(std::atan2(uy,ux)-s.theta);
        if(arc.state==MotionState::ShotApproach) {
            const double behind=(bx-s.x)*ux+(by-s.y)*uy;
            const double cross=-(s.x-bx)*uy+(s.y-by)*ux;
            const double hx=std::cos(s.theta),hy=std::sin(s.theta);
            const double contactOffset=-(bx-s.x)*hy+(by-s.y)*hx;
            const double impact=s.theta+std::asin(std::clamp(contactOffset/7.15,-1.0,1.0));
            const double projected=hx>0.2?by+(222.15-bx)*std::tan(impact):-1000;
            const double keeperY=hx>0.2?by+(211-bx)*std::tan(impact):90;
            const bool safeCorner=projected>=73 && projected<=107 && std::abs(hy/hx)>=.12 &&
                (goalY<90?keeperY<=83:keeperY>=97);
            const double contactError=std::abs(-(bx-s.x)*hy+(by-s.y)*hx);
            if(behind>=10 && behind<=36 &&
               std::abs(error)<0.20 && contactError<0.7 && safeCorner && !detouring && shotSteadyFrames>=10) {
                ++arc.alignFrames;
                if(arc.alignFrames>=3) arc.state=MotionState::ShotFire;
            } else arc.alignFrames=0;
            if(arc.state!=MotionState::ShotFire) {
                // Track forward along the shooting line instead of braking at a point
                // whose bearing becomes undefined on arrival. Keep ball clearance.
                if(!detouring && behind>16 && behind<36 && std::abs(cross)<3 && std::abs(error)<0.5)
                    return safeDrive(s,bx-11*ux,by-11*uy,std::min(lineSpeed,18.0));
                if(std::hypot(s.x-px,s.y-py)>0.6) return safeDrive(s,px,py,std::min(lineSpeed,30.0));
                arc.state=MotionState::ShotAlign;arc.alignFrames=0;
            }
        }
        if(arc.state==MotionState::ShotAlign) {
            // A valid oblique shot may use the ray through the actual ball,
            // without rotating back toward a narrower ideal corner line.
            const double ballBearing=std::atan2(by-s.y,bx-s.x);
            const double throughGoal=by+(222.15-bx)*std::tan(ballBearing);
            const double throughKeeper=by+(211-bx)*std::tan(ballBearing);
            if(throughGoal>=73 && throughGoal<=107 && (goalY<90?throughKeeper<=83:throughKeeper>=97))
                error=wrap(ballBearing-s.theta);
            if(alignSettleFrames>0) {--alignSettleFrames;return {};}
            // Never integrate tiny commands below the integer transport / motor deadband.
            // Check both heading and the projected ball ray before releasing the strike.
            const double headingX=std::cos(s.theta),headingY=std::sin(s.theta);
            const double contactOffset=-(bx-s.x)*headingY+(by-s.y)*headingX;
            const double impact=s.theta+std::asin(std::clamp(contactOffset/7.15,-1.0,1.0));
            const double projectedY=headingX>0.2?by+(222.15-bx)*std::tan(impact):-1000;
            const double keeperY=headingX>0.2?by+(211-bx)*std::tan(impact):90;
            const bool cornerSafe=projectedY>=73 && projectedY<=107 && std::abs(headingY/headingX)>=.12 &&
                (goalY<90?keeperY<=83:keeperY>=97);
            const double lateral=std::abs(-(bx-s.x)*headingY+(by-s.y)*headingX);
            if(std::abs(error)<0.20 && cornerSafe && lateral<0.7) {
                if(shotSteadyFrames<10) return {};
                ++arc.alignFrames;
                // Let queued turn commands settle; do not keep nudging inside tolerance.
                if(arc.alignFrames<3) return {};
                arc.state=MotionState::ShotFire;
            } else {
                arc.alignFrames=0;
                const double turn=std::copysign(std::clamp(14*std::abs(error),4.0,7.0),error);
                alignSettleFrames=std::abs(error)>.15?0:15; // Settle near the target after coarse turning.
                return {-turn,turn,0};
            }
        }
        // Commit to the accepted oblique ray; do not chase a changing corner.
        if(!strikeHeadingSet) {strikeHeading=s.theta;strikeHeadingSet=true;}
        const double speed=std::clamp(shotSpeed,0.0,125.0);
        const double turn=std::clamp(2.0*wrap(strikeHeading-observation.theta),-2.0,2.0);
        double left=speed-3.5*turn,right=speed+3.5*turn;
        const double peak=std::max(std::abs(left),std::abs(right));
        if(peak>125) {left*=125/peak;right*=125/peak;}
        return {left,right,0};
    }
};
}
