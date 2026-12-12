#pragma once
#include <cmath>
#include <optional>
namespace fira::std13 {
struct GoalLineHit { double y=0,alpha=0,previousX=0,previousY=0,currentX=0,currentY=0;long long utcMs=0,previousMs=0,currentMs=0;bool crossed=false; };
// Canonical coordinates: opposing goal at x=220, opening 70..110cm.
class GoalLineRecorder {
    double x_=0,y_=0;long long ms_=0;bool valid_=false,contact_=false,cross_=false;
public:
    void reset(){*this=GoalLineRecorder{};}
    std::optional<GoalLineHit> update(bool visible,double x,double y,long long ms){
        if(!visible || !std::isfinite(x) || !std::isfinite(y)){valid_=false;return {};}
        std::optional<GoalLineHit> result;
        if(valid_ && ms>ms_ && ms-ms_<=200 && x_<=220 && x>=220 && x>x_ && x-x_<=40){
            double alpha=(220-x_)/(x-x_),hitY=y_+alpha*(y-y_);
            bool crossed=x>220.01;
            if(hitY>=70 && hitY<=110 && (crossed?!cross_:!contact_)){
                result=GoalLineHit{hitY,alpha,x_,y_,x,y,ms_+std::llround(alpha*(ms-ms_)),ms_,ms,crossed};
                if(crossed)cross_=true;else contact_=true;
            }
        }
        x_=x;y_=y;ms_=ms;valid_=true;return result;
    }
};
}
