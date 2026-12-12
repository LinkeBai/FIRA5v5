#include "TuningTrialsWidget.hpp"
#include "TrialAssessment.hpp"
#include "AdaptiveTuning.hpp"
#include <QCheckBox>

#include <QTableWidget>
#include <QHeaderView>
#include <QLabel>
#include <QSpinBox>
#include <QComboBox>
#include <QLineEdit>
#include <QPushButton>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QPainter>
#include <QDateTime>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QSaveFile>
#include <QJsonDocument>
#include <QTabWidget>
#include <QFileInfo>
#include <QSignalBlocker>
#include <QUuid>
#include <QMap>
#include <QMessageBox>
#include <QDialog>
#include <algorithm>
#include <cmath>
#include <limits>
namespace fira::ui {
namespace {
QStringList keys(){return {"radius","line","circle","shoot"};}
QString resultText(const QJsonObject& r){return r["running"].toBool()?QStringLiteral("记录中"):r["result"].toString()=="goal"?QStringLiteral("进球"):r["result"].toString()=="miss"?QStringLiteral("未进球"):QStringLiteral("待确认");}
class TrialTable:public QTableWidget {
public:TrialTable(int columns):QTableWidget(0,columns){}
protected:void paintEvent(QPaintEvent* event)override{
 QTableWidget::paintEvent(event);
 if(rowCount()==0){QPainter painter(viewport());painter.setPen(QColor("#778395"));painter.drawText(viewport()->rect().adjusted(16,16,-16,-16),Qt::AlignCenter,objectName()=="parameterRanking"?QStringLiteral("暂无排名\n完成比赛并保存评分后，自动生成参数排名"):QStringLiteral("暂无比赛记录\n开始13取7比赛后，自动记录参数与轨迹"));}
}
};
}
class TrialTrajectoryPlot:public QWidget {
public:QJsonObject record;explicit TrialTrajectoryPlot(QWidget* parent):QWidget(parent){setMinimumHeight(190);setMaximumHeight(250);}
protected:void paintEvent(QPaintEvent*)override {
 QPainter p(this);p.setRenderHint(QPainter::Antialiasing);p.fillRect(rect(),QColor("#10251e"));
 const double scale=std::min((width()-40)/220.0,(height()-40)/180.0);
 const QRectF field((width()-220*scale)/2,15,220*scale,180*scale);
 const auto project=[&](double x,double y){return QPointF(field.left()+x/220*field.width(),field.bottom()-y/180*field.height());};
 p.setPen(QColor("#607b70"));p.drawRect(field);p.drawLine(project(110,0),project(110,180));
 p.setBrush(Qt::NoBrush);p.setPen(QPen(QColor("#ffeB64"),2));
 const auto goalBox=[&](double x0,double x1,double y0,double y1){p.drawRect(QRectF(project(x0,y1),project(x1,y0)));};
 goalBox(185,220,50,130);goalBox(205,220,65,115);goalBox(220,228,70,110);
 p.drawLine(project(220,70),project(220,110));
 const auto params=record["params"].toObject();QString points=params["points"].toString();double radius=params["radius"].toDouble(10);
 for(QChar c:points){int i=c.unicode()-'A';if(i<0||i>=13)continue;QPointF q=project(std13::kPointX[i],std13::kPointY[i]);p.setPen(QPen(QColor("#7a9389"),1,Qt::DashLine));p.setBrush(Qt::NoBrush);p.drawEllipse(q,radius/220*field.width(),radius/180*field.height());p.drawText(q+QPointF(3,-3),QString(c));}
 QPointF previous,ballPrevious;bool have=false,ballHave=false;
 for(auto value:record["trajectory"].toArray()){
  const auto a=value.toArray();if(a.size()<7)continue;
  if(a[3].toBool()){QPointF q=project(a[1].toDouble(),a[2].toDouble());p.setPen(QPen(QColor("#56ee8b"),1.7));if(have)p.drawLine(previous,q);previous=q;have=true;}else have=false;
  if(a[6].toBool()){QPointF q=project(a[4].toDouble(),a[5].toDouble());p.setPen(QPen(QColor("#ffb342"),1.5));if(ballHave)p.drawLine(ballPrevious,q);ballPrevious=q;ballHave=true;}else ballHave=false;
 }
 auto goal=record["goal_event"].toObject();if(!goal.isEmpty()){QPointF q=project(220,goal["canonical_y"].toDouble());p.setPen(QPen(QColor("#ff72d5"),2));p.drawEllipse(q,5,5);}
 p.setPen(Qt::white);p.drawText(12,height()-7,QStringLiteral("绿色：实际车迹  橙色：球路  粉色：门线点（坐标统一到进攻方向）"));
 }
};
TuningTrialsWidget::TuningTrialsWidget(QWidget* parent,const QString& path):QWidget(parent) {
 path_=path.isEmpty()?QCoreApplication::applicationDirPath()+"/tuning_trials/history.json":path;
 QFile input(path_);if(input.open(QIODevice::ReadOnly)){QJsonParseError error;auto doc=QJsonDocument::fromJson(input.readAll(),&error);if(error.error==QJsonParseError::NoError && doc.isObject() && doc.object()["schema"].toInt()==1){trials_=doc.object()["trials"].toArray();bounds_={};}else path_.clear();}
 for(int i=0;i<trials_.size();++i){auto r=trials_[i].toObject();if(r["running"].toBool()){r["running"]=false;r["interrupted"]=true;trials_[i]=r;}}
 auto* root=new QVBoxLayout(this);root->setContentsMargins(5,5,5,5);status_=new QLabel(QStringLiteral("开始13取7比赛即记录；停赛后选择记录评分。"));status_->setWordWrap(true);root->addWidget(status_);
 auto* recordsPage=new QDialog(this);recordsPage->setObjectName("trialRecordsPage");
 recordsPage->setWindowTitle(QStringLiteral("比赛记录与参数排名"));recordsPage->setModal(false);
 recordsPage->resize(1180,700);recordsPage->setMinimumSize(850,450);
 auto* recordsLayout=new QVBoxLayout(recordsPage);recordsLayout->setContentsMargins(12,12,12,12);
 auto* recordsHint=new QLabel(QStringLiteral("实时更新 · 评分高者优先，同分用时短者优先。选择逐场记录后，可回到调参评分页查看轨迹与评分。"));recordsHint->setWordWrap(true);recordsLayout->addWidget(recordsHint);
 auto* tabs=new QTabWidget;tabs->setObjectName("trialRecordsTabs");
 auto* openRecords=new QPushButton(QStringLiteral("打开比赛记录与参数排名 ↗"));openRecords->setObjectName("openTrialRecordsPage");root->addWidget(openRecords);
 connect(openRecords,&QPushButton::clicked,this,[recordsPage]{recordsPage->show();recordsPage->raise();recordsPage->activateWindow();});
 trialsTable_=new TrialTable(10);trialsTable_->setHorizontalHeaderLabels({QStringLiteral("比赛时间"),QStringLiteral("车辆"),QStringLiteral("半径(cm)"),QStringLiteral("直线"),QStringLiteral("绕障"),QStringLiteral("射门"),QStringLiteral("评分"),QStringLiteral("结果"),QStringLiteral("用时(s)"),QStringLiteral("选点")});
 rankingTable_=new TrialTable(9);rankingTable_->setHorizontalHeaderLabels({QStringLiteral("排名"),QStringLiteral("半径(cm)"),QStringLiteral("直线"),QStringLiteral("绕障"),QStringLiteral("射门"),QStringLiteral("最佳评分"),QStringLiteral("该场用时(s)"),QStringLiteral("比赛时间"),QStringLiteral("车/选点")});
 trialsTable_->setObjectName("trialRecords");rankingTable_->setObjectName("parameterRanking");
 for(auto* table:{trialsTable_,rankingTable_}){table->setSelectionBehavior(QAbstractItemView::SelectRows);table->setSelectionMode(QAbstractItemView::SingleSelection);table->setEditTriggers(QAbstractItemView::NoEditTriggers);table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);table->horizontalHeader()->setStretchLastSection(true);table->horizontalHeader()->setMinimumSectionSize(48);table->verticalHeader()->hide();table->verticalHeader()->setDefaultSectionSize(32);table->setAlternatingRowColors(true);table->setShowGrid(false);table->setMinimumHeight(140);
 table->setStyleSheet("QTableWidget{background:#ffffff;alternate-background-color:#f3f6fa;border:1px solid #dce2ea;color:#243449;selection-background-color:#dcecff;selection-color:#12385e;} QHeaderView::section{background:#eaf0f7;color:#35465c;border:0;border-bottom:1px solid #dce2ea;padding:7px 6px;font-weight:600;} QTableWidget::item{padding:5px;border-bottom:1px solid #edf0f4;}");}
 tabs->addTab(trialsTable_,QStringLiteral("逐场记录"));tabs->addTab(rankingTable_,QStringLiteral("参数排名"));recordsLayout->addWidget(tabs,1);
 plot_=new TrialTrajectoryPlot(this);root->addWidget(plot_);
 auto* rating=new QGridLayout;score_=new QSpinBox;score_->setRange(-1,100);score_->setSpecialValueText(QStringLiteral("未评分"));score_->setValue(-1);
 result_=new QComboBox;result_->addItems({QStringLiteral("待确认"),QStringLiteral("进球"),QStringLiteral("未进球")});notes_=new QLineEdit;notes_->setPlaceholderText(QStringLiteral("轨迹、绕障、射门表现备注"));
 rating->addWidget(new QLabel(QStringLiteral("综合评分0～100")),0,0);rating->addWidget(score_,0,1);rating->addWidget(result_,0,2);rating->addWidget(notes_,1,0,1,3);
 auto* saveButton=new QPushButton(QStringLiteral("保存评分 / 更新排名"));rating->addWidget(saveButton,2,0,1,2);
 auto* apply=new QPushButton(QStringLiteral("回填本场参数"));rating->addWidget(apply,2,2);root->addLayout(rating);
 auto* bestButton=new QPushButton(QStringLiteral("一键应用最优参数（排名第1）"));bestButton->setObjectName("applyBestParameters");root->addWidget(bestButton);
 connect(bestButton,&QPushButton::clicked,this,[this,apply]{
  if(active_>=0){status_->setText(QStringLiteral("请先停止比赛，再应用最优参数。"));return;}
  if(rankingTable_->rowCount()==0){status_->setText(QStringLiteral("暂无已评分参数，请先完成比赛并评分。"));return;}
  const QString bestKey=rankingTable_->item(0,0)->data(Qt::UserRole).toString();
  for(auto value:trials_){auto record=value.toObject();if(parameterKey(record)==bestKey && record["score"].toInt(-1)>=0 && !record["running"].toBool()){
   selectedId_=record["id"].toString();refresh();apply->click();return;
  }}
 });
 auto* assessmentLabel=new QLabel;assessmentLabel->setObjectName("assessmentSummary");assessmentLabel->setWordWrap(true);root->addWidget(assessmentLabel);
 suggestion_=new QLabel; suggestion_->setWordWrap(true);root->addWidget(suggestion_);

 connect(trialsTable_,&QTableWidget::itemSelectionChanged,this,&TuningTrialsWidget::selectTrial);
 connect(saveButton,&QPushButton::clicked,this,&TuningTrialsWidget::saveRating);
 connect(apply,&QPushButton::clicked,this,[this]{auto r=selected();if(r.isEmpty()||active_>=0){status_->setText(QStringLiteral("请先停止比赛并选择记录，再回填。"));return;}auto p=r["params"].toObject();emit applyRequested(p["radius"].toDouble(),p["line"].toInt(),p["circle"].toInt(),p["shoot"].toInt());});
 auto* clear=new QPushButton(QStringLiteral("清空全部记录 · 新场地重新调参"));clear->setObjectName("clearTrialHistory");root->addWidget(clear);
 connect(clear,&QPushButton::clicked,this,[this]{
  if(active_>=0){status_->setText(QStringLiteral("请先停止比赛，再清空记录。"));return;}
  if(QMessageBox::question(this,QStringLiteral("新场地重新调参"),QStringLiteral("清空所有比赛记录、评分和排名，？\n当前半径和速度不变。原始视觉日志保留。"),QMessageBox::Yes|QMessageBox::No,QMessageBox::No)!=QMessageBox::Yes)return;
  const auto oldTrials=trials_,oldBounds=bounds_;trials_={};bounds_={};
  if(!save()){trials_=oldTrials;bounds_=oldBounds;return;}
  suggested_={};liveTrajectory_={};selectedId_.clear();lastRefresh_=0;
  score_->setValue(-1);result_->setCurrentIndex(0);notes_->clear();plot_->record={};plot_->update();
  refresh();restoreBounds();recommend();status_->setText(QStringLiteral("记录和排名已清空，可在新场地开始记录。"));
 });
 auto* autoRating=new QCheckBox(QStringLiteral("停止后自动评分（训练评分0～100，绕障35分换算，不要求进球）"));autoRating->setObjectName("autoRuleRating");autoRating->setChecked(true);root->addWidget(autoRating);
 auto* rescore=new QPushButton(QStringLiteral("按规则重新评估全部轨迹"));rescore->setObjectName("rescoreAllTrials");root->addWidget(rescore);
 connect(rescore,&QPushButton::clicked,this,[this]{if(active_>=0)return;for(int i=0;i<trials_.size();++i){auto r=trials_[i].toObject();auto assessment=assessTrial(r);r["assessment"]=assessment;r["score"]=qRound(assessment["obstacle_score_estimate"].toDouble()*100/35);r["score_source"]="automatic_estimate";r["diagnosis"]=diagnoseTrial(r);trials_[i]=r;}if(save()){refresh();recommend();}});
 auto* next=new QPushButton(QStringLiteral("生成并应用下一组试验参数"));root->addWidget(next);connect(next,&QPushButton::clicked,this,[this]{if(active_>=0)return;auto p=nextTrialParameters();emit applyRequested(p["radius"].toDouble(),p["line"].toInt(),p["circle"].toInt(),p["shoot"].toInt());});
 auto* decisionLabel=new QLabel;decisionLabel->setObjectName("adaptiveDecision");decisionLabel->setWordWrap(true);root->addWidget(decisionLabel);
 auto* targetHint=new QLabel(QStringLiteral("不限场数：持续搜索，直到单场绕满7个障碍、到禁区前沿≤10秒且无视觉碰撞候选。可随时手动停止。"));targetHint->setWordWrap(true);root->addWidget(targetHint);
 auto* autoRun=new QPushButton(QStringLiteral("开始自动调参（到禁区前沿结束）"));autoRun->setObjectName("autoTrainingToggle");autoRun->setCheckable(true);root->addWidget(autoRun);connect(autoRun,&QPushButton::toggled,this,[this,autoRun](bool enabled){autoRun->setText(enabled?QStringLiteral("停止自动调参"):QStringLiteral("开始自动调参（到禁区前沿结束）"));if(auto* count=findChild<QSpinBox*>("autoTrialLimit"))count->setEnabled(!enabled);emit autoTrainingRequested(enabled);});
 auto* help=new QLabel(QStringLiteral("参数组合取最好单场：评分高优先，同分用时短优先；无需进球，全部已评分场次都参与排名和推荐。用时为首个非零轮速指令至车到射门球位（中心距离≤6cm）；球位在射门阶段开始时锁定，未到达显示—，同时保留开赛时间。自动调参无需球：绕障后到对方禁区前沿中点，距离≤3cm结束并计时；同分用时短优先。"));help->setWordWrap(true);root->addWidget(help);
 refresh();recommend();
}
bool TuningTrialsWidget::save(){
 if(path_.isEmpty()){status_->setText(QStringLiteral("历史文件损坏，停止写入以免覆盖，请检查tuning_trials/history.json。"));return false;}
 QDir().mkpath(QFileInfo(path_).absolutePath());QSaveFile file(path_);
 if(!file.open(QIODevice::WriteOnly)){status_->setText(QStringLiteral("记录保存失败：%1").arg(file.errorString()));return false;}
 file.write(QJsonDocument(QJsonObject{{"schema",1},{"trials",trials_},{"bounds",bounds_}}).toJson(QJsonDocument::Compact));
 if(!file.commit()){status_->setText(QStringLiteral("记录提交失败：%1").arg(file.errorString()));return false;}return true;
}
void TuningTrialsWidget::beginTrial(const std13::Params& p,bool blue,const QString& audit,const QString& csv,qint64 start){
 finishTrial();QJsonObject params{{"radius",p.smallRadius?p.r2:12},{"small_radius",p.smallRadius},{"line",p.speedLine},{"circle",p.speedCircle},{"shoot",p.speedShoot},{"robot",p.robotNo},{"blue",blue},{"right_half",p.rightHalf}};
 QString points;for(int i=0;i<13;++i)if(p.selected[i])points+=QChar('A'+i);params["points"]=points;
 QJsonArray directions;for(int value:p.clockOverride)directions.append(value);params["directions"]=directions;
 params["training_endpoint_only"]=p.trainingEndpointOnly;params["isolated_pd"]=p.isolatedPositionHistory;
 QFile exe(QCoreApplication::applicationDirPath()+"/deployment_version.json");QJsonObject build;if(exe.open(QIODevice::ReadOnly))build=QJsonDocument::fromJson(exe.readAll()).object();
 QJsonObject trial{{"id",QUuid::createUuid().toString(QUuid::WithoutBraces)},{"start_utc_ms",double(start)},{"params",params},{"audit_dir",audit},{"csv",csv},{"build",build},{"score",-1},{"result","pending"},{"running",true},{"trajectory",QJsonArray{}}};
 liveTrajectory_={};liveControl_={};lastControlMs_=0;if(!adaptiveSessionId_.isEmpty()){trial["adaptive_session_id"]=adaptiveSessionId_;trial["search_decision"]=pendingDecision_;}trials_.append(trial);active_=trials_.size()-1;selectedId_=trial["id"].toString();if(save()){refresh();status_->setText(QStringLiteral("本场正在记录：参数已锁定，结束后评分。"));}else refresh();
}
void TuningTrialsWidget::markDeparture(qint64 ms){if(active_<0)return;auto r=trials_[active_].toObject();if(!r.contains("departure_utc_ms")){r["departure_utc_ms"]=double(ms);trials_[active_]=r;}}
void TuningTrialsWidget::observe(const VisionResult& v,bool shooting){
 if(active_<0)return;auto r=trials_[active_].toObject();auto params=r["params"].toObject();bool right=params["right_half"].toBool();int robot=params["robot"].toInt();double x=0,y=0;bool seen=false;
 for(int i=0;i<v.numOurRobots;++i)if(v.robotIDs[i]+1==robot){x=right?220-v.ourRobots[i].x:v.ourRobots[i].x;y=right?v.ourRobots[i].y:180-v.ourRobots[i].y;seen=true;break;}
 liveTrajectory_.append(QJsonArray{double(v.hostCaptureUtcMs),x,y,seen,right?220-v.ball.x:v.ball.x,right?v.ball.y:180-v.ball.y,v.ballVisible});
 if(!r.contains("ball_start") && v.ballVisible){r["ball_start"]=QJsonArray{right?220-v.ball.x:v.ball.x,right?v.ball.y:180-v.ball.y};trials_[active_]=r;}
 if(params["training_endpoint_only"].toBool() && seen && shooting && r.contains("departure_utc_ms") && v.hostCaptureUtcMs>=r["departure_utc_ms"].toDouble() && !r.contains("endpoint_arrival_utc_ms") && std::hypot(x-185,y-90)<=3){
  r["endpoint_target"]=QJsonArray{185,90};r["endpoint_arrival_utc_ms"]=double(v.hostCaptureUtcMs);r["endpoint_arrival_robot"]=QJsonArray{x,y};r["endpoint_tolerance_cm"]=3;
  trials_[active_]=r;emit ballArrivalRecorded();
 }
 // Freeze the pre-strike ball position when the controller enters shooting.
 if(!params["training_endpoint_only"].toBool() && shooting && v.ballVisible && r.value("shot_ball_target").toArray().size()!=2 && !r.contains("ball_arrival_utc_ms"))r["shot_ball_target"]=QJsonArray{right?220-v.ball.x:v.ball.x,right?v.ball.y:180-v.ball.y};
 const auto target=r.value("shot_ball_target").toArray();const bool hadArrival=r.contains("ball_arrival_utc_ms");
 if(shooting && seen && target.size()==2 && r.contains("departure_utc_ms") && v.hostCaptureUtcMs>=r["departure_utc_ms"].toDouble() && !r.contains("ball_arrival_utc_ms") && std::hypot(x-target[0].toDouble(),y-target[1].toDouble())<=6.0){
  r["ball_arrival_utc_ms"]=double(v.hostCaptureUtcMs);r["ball_arrival_robot"]=QJsonArray{x,y};r["ball_arrival_threshold_cm"]=6.0;
 }
 if(target.size()==2&&v.ballVisible&&!r.contains("shot_action_utc_ms")&&std::hypot((right?220-v.ball.x:v.ball.x)-target[0].toDouble(),(right?v.ball.y:180-v.ball.y)-target[1].toDouble())>=3)r["shot_action_utc_ms"]=double(v.hostCaptureUtcMs);
 trials_[active_]=r;
 if(v.hostCaptureUtcMs-lastRefresh_>1000){lastRefresh_=v.hostCaptureUtcMs;r["trajectory"]=liveTrajectory_;trials_[active_]=r;if(selectedId_==r["id"].toString()){plot_->record=r;plot_->update();}}
 if(!hadArrival&&r.contains("ball_arrival_utc_ms"))emit ballArrivalRecorded();
}
void TuningTrialsWidget::recordGoal(const QJsonObject& event){
 if(active_<0)return;auto r=trials_[active_].toObject();if(r["goal_event"].toObject()["event"].toString()=="goal_line_crossing")return;
 r["goal_event"]=event;r["trajectory"]=liveTrajectory_;if(event["event"].toString()=="goal_line_crossing")r["result"]="goal";trials_[active_]=r;save();refresh();
}
void TuningTrialsWidget::finishTrial(qint64 stopUtcMs){
 if(active_<0)return;auto r=trials_[active_].toObject();r["trajectory"]=liveTrajectory_;r["control_samples"]=liveControl_;r["running"]=false;r["stop_utc_ms"]=double(stopUtcMs>0?stopUtcMs:QDateTime::currentMSecsSinceEpoch());
 auto check=findChild<QCheckBox*>("autoRuleRating");if(check&&check->isChecked()){auto assessment=assessTrial(r);r["assessment"]=assessment;r["score"]=qRound(assessment["obstacle_score_estimate"].toDouble()*100/35);r["score_source"]="automatic_estimate";}
 r["diagnosis"]=diagnoseTrial(r);
 const QString ref=r["search_decision"].toObject()["reference_id"].toString();
 QString outcome=r["diagnosis"].toObject()["reliable"].toBool()?QStringLiteral("基线已记录"):QStringLiteral("视觉证据不足，不用于参数优劣判断");
 for(auto value:adaptiveTrials_){auto parent=value.toObject();if(!ref.isEmpty()&&parent["id"].toString()==ref&&r["diagnosis"].toObject()["reliable"].toBool()){
  bool improved=r["score"].toInt()>parent["score"].toInt()||(r["score"].toInt()==parent["score"].toInt()&&trainingTime(r)<trainingTime(parent));
  outcome=improved?QStringLiteral("改善：可保留本组，继续单参数验证"):QStringLiteral("未改善：保留原最佳，下一场回退并缩步或换方向");break;
 }}
 r["trial_outcome"]=outcome;
 if(!adaptiveSessionId_.isEmpty())adaptiveTrials_.append(r);
 const QString audit=r["audit_dir"].toString();if(QFileInfo(audit).isAbsolute()&&QDir(audit).exists()){
  QSaveFile report(audit+"/tuning_analysis.json");if(report.open(QIODevice::WriteOnly)){auto summary=r;summary.remove("trajectory");summary.remove("control_samples");report.write(QJsonDocument(summary).toJson(QJsonDocument::Indented));report.commit();}
 }
 trials_[active_]=r;active_=-1;save();refresh();recommend();
 if(auto* label=findChild<QLabel*>("adaptiveDecision"))label->setText(QStringLiteral("本场结论：")+outcome);
}
double TuningTrialsWidget::elapsed(const QJsonObject& r){
 if(r["running"].toBool()||!r.contains("departure_utc_ms")||(!r.contains("ball_arrival_utc_ms")&&!r.contains("endpoint_arrival_utc_ms")))return std::numeric_limits<double>::infinity();
 const double t=((r.contains("endpoint_arrival_utc_ms")?r.value("endpoint_arrival_utc_ms"):r.value("ball_arrival_utc_ms")).toDouble()-r["departure_utc_ms"].toDouble())/1000;
 return t>=0?t:std::numeric_limits<double>::infinity();
}
QString TuningTrialsWidget::parameterKey(const QJsonObject& r){return QString::fromUtf8(QJsonDocument(r["params"].toObject()).toJson(QJsonDocument::Compact));}
QJsonObject TuningTrialsWidget::selected()const{for(auto r:trials_)if(r.toObject()["id"].toString()==selectedId_)return r.toObject();return {};}
void TuningTrialsWidget::selectTrial(){int row=trialsTable_->currentRow();if(row<0||!trialsTable_->item(row,0))return;selectedId_=trialsTable_->item(row,0)->data(Qt::UserRole).toString();auto r=selected();score_->setValue(r["score"].toInt(-1));result_->setCurrentIndex(r["result"].toString()=="goal"?1:r["result"].toString()=="miss"?2:0);notes_->setText(r["notes"].toString());plot_->record=r;plot_->update();if(auto* label=findChild<QLabel*>("assessmentSummary")){auto a=r["assessment"].toObject();label->setText(a.isEmpty()?QString():QStringLiteral("自动估评：有效绕行%1个，绕障%2/35，含射门规则估分%3/40。碰倒、推障与真实接触需复核。详情见记录提示与history.json。").arg(a["valid_loops"].toInt()).arg(a["obstacle_score_estimate"].toInt()).arg(a["match_score_estimate"].toInt()));}recommend();}
void TuningTrialsWidget::saveRating(){
 auto r=selected();if(r.isEmpty()||r["running"].toBool()){status_->setText(QStringLiteral("先停止比赛，再选择本场记录评分。"));return;}
 r["score"]=score_->value();r["result"]=result_->currentIndex()==1?"goal":result_->currentIndex()==2?"miss":"pending";r["notes"]=notes_->text();r["rating_utc_ms"]=double(QDateTime::currentMSecsSinceEpoch());
 for(int i=0;i<trials_.size();++i)if(trials_[i].toObject()["id"]==r["id"]){trials_[i]=r;break;}
 if(save()){refresh();recommend();status_->setText(QStringLiteral("评分已保存，参数排名已更新。"));}
}
void TuningTrialsWidget::refresh(){
 QSignalBlocker blocker(trialsTable_);QVector<QJsonObject> rows;for(auto r:trials_)rows.append(r.toObject());
 std::stable_sort(rows.begin(),rows.end(),[](auto a,auto b){int sa=a["score"].toInt(-1),sb=b["score"].toInt(-1);if(sa!=sb)return sa>sb;double ta=elapsed(a),tb=elapsed(b);return ta!=tb?ta<tb:a["start_utc_ms"].toDouble()>b["start_utc_ms"].toDouble();});
 trialsTable_->setRowCount(rows.size());int selectedRow=-1;
 for(int i=0;i<rows.size();++i){auto r=rows[i],p=r["params"].toObject();double seconds=elapsed(r);QStringList values{QDateTime::fromMSecsSinceEpoch(qint64(r["start_utc_ms"].toDouble())).toString("MM-dd HH:mm:ss"),(p["blue"].toBool()?QStringLiteral("蓝"):QStringLiteral("黄"))+QString::number(p["robot"].toInt()),QString::number(p["radius"].toDouble(),'f',1),QString::number(p["line"].toInt()),QString::number(p["circle"].toInt()),QString::number(p["shoot"].toInt()),r["score"].toInt(-1)<0?QStringLiteral("未评"):QString::number(r["score"].toInt()),resultText(r),std::isfinite(seconds)?QString::number(seconds,'f',3):QStringLiteral("—"),p["points"].toString()};
  auto metadata=r;metadata.remove("trajectory");const QString tooltip=QString::fromUtf8(QJsonDocument(metadata).toJson(QJsonDocument::Indented));
  for(int c=0;c<values.size();++c){auto* item=new QTableWidgetItem(values[c]);item->setTextAlignment(Qt::AlignCenter);item->setToolTip(tooltip);trialsTable_->setItem(i,c,item);}trialsTable_->item(i,0)->setData(Qt::UserRole,r["id"].toString());if(r["id"].toString()==selectedId_)selectedRow=i;
 }
 if(selectedRow>=0){trialsTable_->setCurrentCell(selectedRow,0);trialsTable_->selectRow(selectedRow);selectTrial();}
 QMap<QString,QJsonObject> bestRecords;
 const auto better=[](const QJsonObject& a,const QJsonObject& b){
  int sa=a["score"].toInt(-1),sb=b["score"].toInt(-1);if(sa!=sb)return sa>sb;
  double ta=elapsed(a),tb=elapsed(b);return ta!=tb?ta<tb:a["start_utc_ms"].toDouble()>b["start_utc_ms"].toDouble();
 };
 for(auto value:trials_){auto r=value.toObject();if(r["running"].toBool()||r["score"].toInt(-1)<0)continue;QString key=parameterKey(r);if(!bestRecords.contains(key)||better(r,bestRecords[key]))bestRecords[key]=r;}
 QVector<QJsonObject> ranked;for(auto r:bestRecords)ranked.append(r);std::sort(ranked.begin(),ranked.end(),better);rankingTable_->setRowCount(ranked.size());
 for(int i=0;i<ranked.size();++i){auto r=ranked[i],p=r["params"].toObject();double time=elapsed(r);
  QStringList values{QString::number(i+1),QString::number(p["radius"].toDouble(),'f',1),QString::number(p["line"].toInt()),QString::number(p["circle"].toInt()),QString::number(p["shoot"].toInt()),QString::number(r["score"].toInt()),std::isfinite(time)?QString::number(time,'f',3):QStringLiteral("—"),QDateTime::fromMSecsSinceEpoch(qint64(r["start_utc_ms"].toDouble())).toString("HH:mm:ss"),(p["blue"].toBool()?QStringLiteral("蓝"):QStringLiteral("黄"))+QString::number(p["robot"].toInt())+" / "+p["points"].toString()};
  for(int c=0;c<values.size();++c){auto* item=new QTableWidgetItem(values[c]);item->setTextAlignment(Qt::AlignCenter);rankingTable_->setItem(i,c,item);}rankingTable_->item(i,0)->setData(Qt::UserRole,parameterKey(r));
 }
}
void TuningTrialsWidget::recommend(){
 suggested_={};QVector<QJsonObject> candidates;QMap<QString,QJsonObject> best;
 for(auto value:trials_){auto r=value.toObject();if(r["score"].toInt(-1)<0||r["running"].toBool())continue;
  QJsonObject combination;auto p=r["params"].toObject();for(auto key:keys())combination[key]=p[key];
  QString key=QString::fromUtf8(QJsonDocument(combination).toJson(QJsonDocument::Compact));
  if(!best.contains(key)||r["score"].toInt()>best[key]["score"].toInt()||(r["score"].toInt()==best[key]["score"].toInt()&&elapsed(r)<elapsed(best[key])))best[key]=r;
 }
 for(auto r:best)candidates.append(r);
 std::sort(candidates.begin(),candidates.end(),[](auto a,auto b){int sa=a["score"].toInt(),sb=b["score"].toInt();if(sa!=sb)return sa>sb;double ta=elapsed(a),tb=elapsed(b);return ta!=tb?ta<tb:a["start_utc_ms"].toDouble()>b["start_utc_ms"].toDouble();});
 if(candidates.isEmpty()){suggestion_->setText(QStringLiteral("保存任意一场评分后，即根据全部记录实时推荐参数范围。"));return;}
 const double fullLo[]={4,10,10,10},fullHi[]={10,120,120,120},padding[]={.5,5,5,5};QStringList text;int i=0;
 for(auto key:keys()){double lo=INFINITY,hi=-INFINITY;for(int n=0;n<std::min(3,int(candidates.size()));++n){double v=candidates[n]["params"].toObject()[key].toDouble();lo=std::min(lo,v);hi=std::max(hi,v);}lo=std::max(fullLo[i],lo-padding[i]);hi=std::min(fullHi[i],hi+padding[i]);if(lo>hi){suggested_={};suggestion_->setText(QStringLiteral("高分参数超出当前范围，请先恢复完整范围再比较。"));return;}suggested_.append(lo);suggested_.append(hi);text.append(QString("%1 %2～%3").arg(key).arg(lo).arg(hi));++i;}
 suggestion_->setText(QStringLiteral("依据全部已评分记录的高分前3组（不足3组也推荐），保留探索余量：\n")+text.join("；")+QStringLiteral("\n仅供参考，不限制输入，也不自动修改当前参数。"));
}
 int TuningTrialsWidget::autoTrialLimit()const{return 0;}
 bool TuningTrialsWidget::adaptiveTargetReached()const{return !adaptiveTrials_.isEmpty()&&cleanTenSecondTrial(adaptiveTrials_.last().toObject());}
 bool TuningTrialsWidget::reachedBall()const{return active_>=0&&(trials_[active_].toObject().contains("ball_arrival_utc_ms")||trials_[active_].toObject().contains("endpoint_arrival_utc_ms"));}
 void TuningTrialsWidget::recordControl(qint64 ms,const std13::Status& status,double left,double right,const std::map<std::string,double>& metrics,const std::string& reason){
  if(active_<0||ms<=lastControlMs_||ms-lastControlMs_<40)return;lastControlMs_=ms;
  const auto metric=[&](const char* key,double fallback){auto it=metrics.find(key);return it==metrics.end()?fallback:it->second;};
  bool circling=!status.shooting&&metric("distance_cm",100)>0&&metric("distance_cm",100)<=metric("radius_cm",0)+2;
  QJsonObject sample{{"utc_ms",double(ms)},{"circled",status.circled},{"stage",status.shooting?"shot":circling?"circle":"connection"},{"left",left},{"right",right},{"reason",QString::fromStdString(reason)}};
  auto radial=metrics.find("radial_error_cm");if(radial!=metrics.end())sample["radial_error"]=radial->second;
  liveControl_.append(sample);
 }
 void TuningTrialsWidget::beginAdaptiveSession(const std13::Params& p){
  adaptiveSessionId_=QUuid::createUuid().toString(QUuid::WithoutBraces);adaptiveTrials_={};pendingDecision_={};
  adaptiveBaseline_={{"radius",p.smallRadius?p.r2:12},{"line",p.speedLine},{"circle",p.speedCircle},{"shoot",p.speedShoot}};
 }
 QJsonObject TuningTrialsWidget::endAdaptiveSession(){
  if(adaptiveSessionId_.isEmpty())return {};QJsonObject best;for(auto value:adaptiveTrials_){auto r=value.toObject();if(r["params"].toObject()["radius"].toDouble()<10||!r["diagnosis"].toObject()["reliable"].toBool())continue;
   if(best.isEmpty()||r["score"].toInt()>best["score"].toInt()||(r["score"].toInt()==best["score"].toInt()&&trainingTime(r)<trainingTime(best)))best=r;
  }
  QJsonObject params=best.isEmpty()?adaptiveBaseline_:best["params"].toObject();adaptiveSessionId_.clear();pendingDecision_={};
  if(auto* label=findChild<QLabel*>("adaptiveDecision"))label->setText(QStringLiteral("本批次已结束，恢复可信最佳参数；未找到可信改善时恢复起始参数。"));return params;
 }
 QJsonObject TuningTrialsWidget::nextTrialParameters(){
  QJsonArray evaluated=adaptiveTrials_;QJsonObject baseline=adaptiveBaseline_;
  if(adaptiveSessionId_.isEmpty()){
   baseline=selected()["params"].toObject();if(baseline.isEmpty())baseline={{"radius",10},{"line",70},{"circle",30},{"shoot",70}};
   for(auto value:trials_){auto r=value.toObject();if(r["running"].toBool()||r["score"].toInt(-1)<0)continue;if(!r.contains("diagnosis"))r["diagnosis"]=diagnoseTrial(r);evaluated.append(r);}
  }
  pendingDecision_=proposeAdaptiveTrial(evaluated,baseline,autoTrialLimit());
  if(auto* label=findChild<QLabel*>("adaptiveDecision"))label->setText(QStringLiteral("下一场决策：")+pendingDecision_["reason"].toString());
  auto p=pendingDecision_["params"].toObject();p["halt"]=pendingDecision_["halt"];p["decision_reason"]=pendingDecision_["reason"];return p;
 }
void TuningTrialsWidget::restoreBounds(){emit boundsRequested(10,std::numeric_limits<double>::max(),10,120,10,120,10,120);}
}

















