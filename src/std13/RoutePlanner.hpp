#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>
namespace fira::std13 {
inline constexpr double kPointX[13]={55,55,55,55,110,110,110,110,110,165,165,165,165};
inline constexpr double kPointY[13]={150,120,60,30,150,120,90,60,30,150,120,60,30};
struct RoutePlan { std::vector<int> order; double length=0; bool valid=false; };
// Exact open travelling-salesman route for seven selected centres. Circle entry,
// tangent transitions and collision checking are separate geometric operations.
inline RoutePlan planRoute(const std::array<bool,13>& selected,double startX,double startY,
                           double endX,double endY) {
    RoutePlan result;
    if(!std::isfinite(startX)||!std::isfinite(startY)||!std::isfinite(endX)||!std::isfinite(endY)) return result;
    std::vector<int> ids;
    for(int i=0;i<13;++i) if(selected[i]) ids.push_back(i);
    if(ids.size()!=7) return result;
    double edge[13][13]={},first[13]={},last[13]={};
    for(int i:ids) {
        first[i]=std::hypot(startX-kPointX[i],startY-kPointY[i]);
        last[i]=std::hypot(endX-kPointX[i],endY-kPointY[i]);
        for(int j:ids) edge[i][j]=std::hypot(kPointX[i]-kPointX[j],kPointY[i]-kPointY[j]);
    }
    result.length=std::numeric_limits<double>::infinity();
    do {
        double cost=first[ids.front()]+last[ids.back()];
        for(unsigned i=1;i<ids.size();++i) cost+=edge[ids[i-1]][ids[i]];
        if(cost<result.length) {result.length=cost;result.order=ids;}
    } while(std::next_permutation(ids.begin(),ids.end()));
    result.valid=true;
    return result;
}
}
