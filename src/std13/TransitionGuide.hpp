#pragma once
#include <cmath>
#include <algorithm>
namespace fira::std13 {
// State belongs to one match. Angle wrap and wheel ramp are independent of FPS.
struct TransitionGuide {
    int object=0;double heading=0,remaining=0,left=0,right=0;bool headingValid=false,wheelsValid=false;
    double steer(double target,int index,double dt) {
        if(!headingValid){heading=target;headingValid=true;object=index;}
        if(object!=index){object=index;remaining=.35;}
        if(remaining>0 || std::abs(std::remainder(target-heading,6.283185307179586))>8*dt){heading+=std::clamp(std::remainder(target-heading,6.283185307179586),-8*dt,8*dt);remaining-=dt;}
        else heading=target;
        return heading;
    }
    void wheels(double& l,double& r,double dt) {
        if(!wheelsValid){left=0;right=0;wheelsValid=true;}
        const double delta=600*dt;
        // Common scale preserves the direction of the requested wheel change.
        double largest=(std::max)(std::abs(l-left),std::abs(r-right));
        double scale=largest>delta?delta/largest:1;
        left+=(l-left)*scale;right+=(r-right)*scale;l=left;r=right;
    }
};
}
