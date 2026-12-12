#pragma once
#include <QJsonObject>
#include <QJsonArray>
#include <QSet>
#include <QPointF>
#include <QVector>
#include <cmath>
#include "std13/RoutePlanner.hpp"
namespace fira::ui {
inline QJsonObject assessTrial(const QJsonObject& record){
 const auto samples=record["trajectory"].toArray();const auto params=record["params"].toObject();
 const QString selected=params["points"].toString();QJsonArray loops;int points=0,valid=0;int gaps=0;
 const double orbitLimit=45.0;
 const double possibleContactDistance=10.6,definiteContactDistance=10.6/std::sqrt(2.0);
 const double start=record["start_utc_ms"].toDouble();
 for(QChar letter:selected){int id=letter.unicode()-'A';if(id<0||id>=13)continue;
  double cx=std13::kPointX[id],cy=std13::kPointY[id],angle=0,sum=0;bool have=false;double stamp=0;QVector<QPointF> polygon;QVector<double> winding;QSet<int> contacts;
  for(auto value:samples){auto a=value.toArray();if(a.size()<7)continue;double ms=a[0].toDouble();
   if(ms<start||ms>start+60000)continue;
   if(!a[3].toBool()){have=false;sum=0;polygon.clear();contacts.clear();++gaps;continue;}
   double x=a[1].toDouble(),y=a[2].toDouble(),r=std::hypot(x-cx,y-cy);double next=std::atan2(y-cy,x-cx);
   if(!std::isfinite(x)||!std::isfinite(y)||r>orbitLimit||r<1|| (have&&(ms<=stamp||ms-stamp>1000||std::hypot(x-polygon.last().x(),y-polygon.last().y())>12))){have=false;sum=0;polygon.clear();contacts.clear();}
   if(r>orbitLimit||r<1)continue;
   if(have){double delta=std::remainder(next-angle,2*3.141592653589793);sum+=delta;}
   if(!have){winding.clear();polygon.append({x,y});have=true;}else polygon.append({x,y});winding.append(sum);angle=next;stamp=ms;
   for(QChar other:selected){int j=other.unicode()-'A';if(j>=0&&j<13&&std::hypot(x-std13::kPointX[j],y-std13::kPointY[j])<definiteContactDistance)contacts.insert(j);}
   if(polygon.size()>20){
    int begin=-1;for(int i=0;i<polygon.size()-20;++i)if(std::hypot(x-polygon[i].x(),y-polygon[i].y())<=3){begin=i;break;}if(begin<0)continue;
    const auto loop=polygon.mid(begin);contacts.clear();for(auto pt:loop)for(QChar other:selected){int j=other.unicode()-'A';if(j>=0&&j<13&&std::hypot(pt.x()-std13::kPointX[j],pt.y()-std13::kPointY[j])<definiteContactDistance)contacts.insert(j);}
    const auto inside=[&](double px,double py){bool in=false;for(int i=0,j=loop.size()-1;i<loop.size();j=i++){auto u=loop[i],v=loop[j];if((u.y()>py)!=(v.y()>py)&&px<(v.x()-u.x())*(py-u.y())/(v.y()-u.y())+u.x())in=!in;}return in;};
    int count=0;for(QChar other:selected){int j=other.unicode()-'A';if(j>=0&&j<13&&inside(std13::kPointX[j],std13::kPointY[j]))++count;}
    if(count==1&&inside(cx,cy)){int earned=std::max(0,5-2*int(contacts.size()));points+=earned;++valid;loops.append(QJsonObject{{"point",QString(letter)},{"score_estimate",earned},{"contact_candidates",contacts.size()},{"angle_deg",std::abs(sum)*180/3.141592653589793},{"end_utc_ms",ms}});break;}
   }
  }
 }
 bool keeperContact=false;for(auto value:samples){auto a=value.toArray();if(a.size()>=7&&a[3].toBool()&&std::hypot(a[1].toDouble()-220,a[2].toDouble()-90)<definiteContactDistance)keeperContact=true;}
 bool goal=valid>0&&!keeperContact&&record["goal_event"].toObject()["event"].toString()=="goal_line_crossing"&&record["goal_event"].toObject()["utc_ms"].toDouble()<=start+60000;
 double matchEnd=record.contains("shot_action_utc_ms")?record["shot_action_utc_ms"].toDouble():record["stop_utc_ms"].toDouble(start+60000);
 return {{"rule_elapsed_estimate_s",std::clamp((matchEnd-start)/1000,0.0,60.0)},{"version",2},{"robot_circumradius_cm",5.3},{"obstacle_circumradius_cm",5.3},{"possible_contact_distance_cm",possibleContactDistance},{"definite_overlap_distance_cm",definiteContactDistance},{"obstacle_score_estimate",points},{"match_score_estimate",points+(goal?5:0)},{"valid_loops",valid},{"loops",loops},{"goal_credit",goal},{"keeper_contact_candidate",keeperContact},{"gap_resets",gaps},{"review_required",true},{"limitations",QStringLiteral("基于视觉中心轨迹估算；正方形外接半径各5.3cm；中心距<7.50cm为几何重叠估计，7.50～10.60cm不能仅凭中心距判碰撞，无法确认碰倒、推障及真实接触；非裁判确认成绩")}};
}
}




