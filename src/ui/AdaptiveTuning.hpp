#pragma once
#include <QJsonObject>
#include <QJsonArray>
#include <QSet>
#include <QVector>
#include <QMap>
#include <QString>
#include <algorithm>
#include <cmath>
#include <limits>
namespace fira::ui {
inline double trainingTime(const QJsonObject& r){
 if(!r.contains("departure_utc_ms")||(!r.contains("ball_arrival_utc_ms")&&!r.contains("endpoint_arrival_utc_ms")))return INFINITY;
 double seconds=((r.contains("endpoint_arrival_utc_ms")?r.value("endpoint_arrival_utc_ms"):r.value("ball_arrival_utc_ms")).toDouble()-r["departure_utc_ms"].toDouble())/1000;
 return seconds>=0?seconds:INFINITY;
}
inline QString trialSignature(const QJsonObject& p){return QString("%1/%2/%3/%4").arg(p["radius"].toDouble(),0,'f',1).arg(p["line"].toInt()).arg(p["circle"].toInt()).arg(p["shoot"].toInt());}
inline QJsonObject diagnoseTrial(const QJsonObject& r){
 const auto samples=r["trajectory"].toArray();int seen=0,jumps=0;double maxGap=0,path=0;QJsonArray prev;
 for(auto value:samples){auto a=value.toArray();if(a.size()<7)continue;if(a[3].toBool()){++seen;if(!prev.isEmpty()){double dt=a[0].toDouble()-prev[0].toDouble();maxGap=std::max(maxGap,dt);double distance=std::hypot(a[1].toDouble()-prev[1].toDouble(),a[2].toDouble()-prev[2].toDouble());if(dt<=0||distance>12)++jumps;else path+=distance;}prev=a;}}
 double visibility=samples.isEmpty()?0:double(seen)/samples.size();
 double circleSeconds=0,lineSeconds=0,shotSeconds=0,turnSeconds=0,radial2=0;int radialCount=0,reversals=0;double previousTurn=0;
 QJsonObject last;
 for(auto value:r["control_samples"].toArray()){
  auto c=value.toObject();double dt=last.isEmpty()?0:(c["utc_ms"].toDouble()-last["utc_ms"].toDouble())/1000;
  if(dt>0&&dt<=.5){QString stage=last["stage"].toString();if(stage=="circle")circleSeconds+=dt;else if(stage=="shot")shotSeconds+=dt;else lineSeconds+=dt;
   double left=last["left"].toDouble(),right=last["right"].toDouble();if(std::abs(left+right)<.25*std::abs(left-right)&&std::abs(left-right)>5)turnSeconds+=dt;
  }
  if(c["stage"].toString()=="circle"){
   if(!last.isEmpty()&&c["circled"].toInt()!=last["circled"].toInt())previousTurn=0;
   if(c.contains("radial_error")){double error=c["radial_error"].toDouble();radial2+=error*error;++radialCount;}
   double turn=c["right"].toDouble()-c["left"].toDouble();if(std::abs(turn)>5){if(previousTurn*turn<0)++reversals;previousTurn=turn;}
  }else previousTurn=0;
  last=c;
 }
 int contacts=0;for(auto v:r["assessment"].toObject()["loops"].toArray())contacts+=v.toObject()["contact_candidates"].toInt();
 bool reliable=samples.size()>=20&&visibility>=.9&&maxGap<=1000&&jumps==0;
 return {{"version",1},{"reliable",reliable},{"visibility_ratio",visibility},{"position_jumps",jumps},{"max_visible_gap_ms",maxGap},{"path_length_cm",path},{"circle_seconds",circleSeconds},{"connection_seconds",lineSeconds},{"shot_approach_seconds",shotSeconds},{"inplace_seconds",turnSeconds},{"circle_turn_reversals",reversals},{"radial_rmse_cm",radialCount?std::sqrt(radial2/radialCount):0},{"has_control_metrics",!r["control_samples"].toArray().isEmpty()},{"contact_candidates",contacts},{"valid_loops",r["assessment"].toObject()["valid_loops"].toInt()}};
}
inline bool cleanTenSecondTrial(const QJsonObject& r){
 auto d=r["diagnosis"].toObject();return r.contains("endpoint_arrival_utc_ms")&&d["reliable"].toBool()&&d["valid_loops"].toInt()==7&&d["contact_candidates"].toInt(-1)==0&&trainingTime(r)<=10;
}
inline QJsonObject proposeAdaptiveTrial(const QJsonArray& trials,const QJsonObject& baseline,int limit=40){
 const bool unlimited=limit==0;limit=unlimited?40:std::clamp(limit,20,100);QJsonObject best;QSet<QString> tried;QVector<QJsonObject> ranked;
 const auto better=[](const QJsonObject& a,const QJsonObject& b){int sa=a["score"].toInt(-1),sb=b["score"].toInt(-1);return sa!=sb?sa>sb:trainingTime(a)<trainingTime(b);};
 for(auto value:trials){auto r=value.toObject();tried.insert(trialSignature(r["params"].toObject()));if(r["params"].toObject()["radius"].toDouble()<10||!r["diagnosis"].toObject()["reliable"].toBool()||r["score"].toInt(-1)<0)continue;ranked.append(r);if(best.isEmpty()||better(r,best))best=r;}
 std::stable_sort(ranked.begin(),ranked.end(),better);
 auto anchor=best.isEmpty()?baseline:best["params"].toObject();anchor["radius"]=std::max(10.0,anchor["radius"].toDouble(10));auto params=anchor;
 const auto decision=[&](const QString& reason,const QString& phase,const QString& axis=QString(),double step=0){return QJsonObject{{"params",params},{"reason",reason},{"phase",phase},{"axis",axis},{"step",step},{"reference_id",best.value("id")},{"trial_number",trials.size()+1},{"halt",false},{"trial_limit",limit}};};
 if(trials.isEmpty())return decision(QStringLiteral("保持当前手动参数，建立基线"),"baseline");
 if(!unlimited && trials.size()>=limit-3)return decision(QStringLiteral("最后3场复测可信最佳组合"),"validation");
 if(!trials.last().toObject()["diagnosis"].toObject()["reliable"].toBool()){
  if(trials.size()==1||trials[trials.size()-2].toObject()["diagnosis"].toObject()["reliable"].toBool())return decision(QStringLiteral("异常场不参与学习，复测可信最佳参数"),"recovery");
 }
 const auto valid=[](const QJsonObject& p){return std::isfinite(p["radius"].toDouble())&&p["radius"].toDouble()>=10&&p["circle"].toDouble()>=10&&p["circle"].toDouble()<=120&&p["line"].toDouble()>=10&&p["line"].toDouble()<=120;};
 // Coarse trials share the starting anchor, so individual effects remain comparable.
 if(unlimited || trials.size()<std::max(8,int(limit*.45))){
  for(QString axis:{QString("radius"),QString("circle"),QString("line")}){
   QVector<double> values;
   if(axis=="radius")values={baseline[axis].toDouble()-2,baseline[axis].toDouble()+2,10,12,14,16};
   else {double step=axis=="circle"?10:15;for(double delta:{step,-step,2*step,-2*step})values.append(baseline[axis].toDouble()+delta);}
   for(double value:values){auto p=baseline;p[axis]=value;if(!valid(p)||tried.contains(trialSignature(p)))continue;params=p;return decision(QStringLiteral("大范围探索 %1：%2→%3，其他参数保持起始值").arg(axis).arg(baseline[axis].toDouble()).arg(value),"coarse",axis,value-baseline[axis].toDouble());}
  }
 }
 // Cross the two best observed values of every axis, including the current best.
 if(unlimited || trials.size()<int(limit*.8)){
  QMap<QString,QVector<double>> values;
  for(QString axis:{QString("radius"),QString("circle"),QString("line")}){values[axis].append(anchor[axis].toDouble());for(auto r:ranked){double v=r["params"].toObject()[axis].toDouble();if(!values[axis].contains(v))values[axis].append(v);if(values[axis].size()>=2)break;}}
  for(double radius:values["radius"])for(double circle:values["circle"])for(double line:values["line"]){auto p=anchor;p["radius"]=radius;p["circle"]=circle;p["line"]=line;if(!valid(p)||tried.contains(trialSignature(p)))continue;params=p;return decision(QStringLiteral("组合验证：半径%1 / 绕障%2 / 直线%3，验证参数间的配合").arg(radius).arg(circle).arg(line),"combination","combination");}
 }
 // Refine around the best combination; if this neighbourhood is exhausted, expand it.
 for(double scale:{1.0,2.0})for(QString axis:{QString("radius"),QString("circle"),QString("line")})for(int sign:{1,-1}){
  double step=(axis=="radius"?.5:axis=="circle"?2:3)*scale;auto p=anchor;p[axis]=std::round((p[axis].toDouble()+sign*step)*10)/10;
  if(!valid(p)||tried.contains(trialSignature(p)))continue;params=p;return decision(QStringLiteral("最佳组合附近微调 %1：%2→%3").arg(axis).arg(anchor[axis].toDouble()).arg(p[axis].toDouble()),"fine",axis,sign*step);
 }
 if(unlimited){
  // Exhausted local candidates: broaden exploration instead of terminating.
  for(int radius=10;radius<=10+tried.size();++radius)for(int circle=20;circle<=120;circle+=10)for(int line=40;line<=120;line+=10){
   auto p=baseline;p["radius"]=radius;p["circle"]=circle;p["line"]=line;
   if(tried.contains(trialSignature(p)))continue;params=p;return decision(QStringLiteral("局部候选已试完，扩大半径与速度组合搜索"),"expanded","combination");
  }
 }
 return decision(QStringLiteral("候选已试完，复测可信最佳组合"),"validation");
}
}
