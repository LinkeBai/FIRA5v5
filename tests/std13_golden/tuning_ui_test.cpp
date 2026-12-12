#include <QApplication>
#include <QTemporaryDir>
#include <QTableWidget>
#include <QTabWidget>
#include <QSpinBox>
#include <QComboBox>
#include <QPushButton>
#include <QFile>
#include <QJsonDocument>
#include <QPixmap>
#include <QDir>
#include <QDebug>
#include <QLabel>
#include <QTimer>
#include <QMessageBox>
#include "ui/TuningTrialsWidget.hpp"
#include "core/Log.hpp"
#include "ui/TrialAssessment.hpp"
#include "ui/AdaptiveTuning.hpp"
int main(int argc,char** argv){
 QApplication app(argc,argv);app.setStyle("Fusion");
 QJsonObject circleRecord{{"start_utc_ms",100000},{"params",QJsonObject{{"points","A"}}}};QJsonArray circleSamples;
 for(int i=0;i<=100;++i){double angle=2*3.141592653589793*i/100;circleSamples.append(QJsonArray{100000+i*50,55+10*cos(angle),150+10*sin(angle),true,185,90,true});}
 circleRecord["trajectory"]=circleSamples;
 if(fira::ui::assessTrial(circleRecord)["obstacle_score_estimate"].toInt()!=5)return 3;
 QJsonArray halfSamples;for(int i=0;i<=50;++i)halfSamples.append(circleSamples[i]);circleRecord["trajectory"]=halfSamples;
 if(fira::ui::assessTrial(circleRecord)["obstacle_score_estimate"].toInt()!=0)return 4;
 auto broken=circleSamples;auto missing=broken[50].toArray();missing[3]=false;broken[50]=missing;circleRecord["trajectory"]=broken;
 if(fira::ui::assessTrial(circleRecord)["obstacle_score_estimate"].toInt()!=0)return 5;
 QJsonArray near;for(int i=0;i<=100;++i){double angle=2*3.141592653589793*i/100;near.append(QJsonArray{100000+i*50,55+6*cos(angle),150+6*sin(angle),true,185,90,true});}circleRecord["trajectory"]=near;
 if(fira::ui::assessTrial(circleRecord)["obstacle_score_estimate"].toInt()!=3)return 6;
 QJsonObject base{{"radius",10},{"line",70},{"circle",30},{"shoot",70}};
 auto initial=fira::ui::proposeAdaptiveTrial({},base);if(initial["params"].toObject()!=base)return 7;
 QJsonObject stable{{"id","base"},{"score",100},{"params",base},{"departure_utc_ms",100000},{"ball_arrival_utc_ms",130000},{"diagnosis",QJsonObject{{"reliable",true},{"valid_loops",7},{"circle_seconds",20},{"connection_seconds",5},{"circle_turn_reversals",0},{"radial_rmse_cm",.3}}}};
 auto coarse=fira::ui::proposeAdaptiveTrial(QJsonArray{stable},base);if(coarse["params"].toObject()["radius"].toDouble()!=12||coarse["phase"]!="coarse")return 8;
 QJsonArray simulated;QSet<QString> phases;QSet<QString> axes;double bestSyntheticTime=INFINITY;
 for(int trial=0;trial<40;++trial){auto next=fira::ui::proposeAdaptiveTrial(simulated,base,40);auto p=next["params"].toObject();phases.insert(next["phase"].toString());axes.insert(next["axis"].toString());auto r=stable;r["id"]=QString("synthetic_%1").arg(trial);r["params"]=p;r["search_decision"]=next;
  double circle=p["circle"].toDouble(),line=p["line"].toDouble(),radius=p["radius"].toDouble();r["score"]=(radius<6||circle>50)?70:100;
  double time=30-(circle-30)*.2-(line-70)*.04+(radius-8)*(radius-8)*.2;r["ball_arrival_utc_ms"]=100000+time*1000;
  if(r["score"].toInt()==100)bestSyntheticTime=std::min(bestSyntheticTime,time);simulated.append(r);
  if(trial>=37&&next["phase"]!="validation")return 9;
 }
 if(bestSyntheticTime>=30||!phases.contains("combination")||!phases.contains("fine")||!axes.contains("radius")||!axes.contains("circle")||!axes.contains("line"))return 10;
 auto unreliable=stable;unreliable["diagnosis"]=QJsonObject{{"reliable",false}};
 auto recovery=fira::ui::proposeAdaptiveTrial(QJsonArray{stable,unreliable},base);if(recovery["halt"].toBool()||recovery["phase"]!="recovery")return 11;
 if(fira::ui::proposeAdaptiveTrial(QJsonArray{stable,unreliable,unreliable},base)["halt"].toBool())return 12;
 auto unlimitedNext=fira::ui::proposeAdaptiveTrial(simulated,base,0);if(unlimitedNext["halt"].toBool()||unlimitedNext["phase"]=="validation")return 18;
 auto success=stable;success["endpoint_arrival_utc_ms"]=110000;auto clean=success["diagnosis"].toObject();clean["contact_candidates"]=0;success["diagnosis"]=clean;
 if(!fira::ui::cleanTenSecondTrial(success))return 19;
 clean["contact_candidates"]=1;success["diagnosis"]=clean;if(fira::ui::cleanTenSecondTrial(success))return 20;
 clean["contact_candidates"]=0;success["diagnosis"]=clean;success["endpoint_arrival_utc_ms"]=110001;if(fira::ui::cleanTenSecondTrial(success))return 21;
 auto unsafeBase=base;unsafeBase["radius"]=4;
 if(fira::ui::proposeAdaptiveTrial({},unsafeBase,0)["params"].toObject()["radius"].toDouble()<10)return 22;
 for(int i=0;i<60;++i){auto proposal=fira::ui::proposeAdaptiveTrial(simulated,base,0);auto p=proposal["params"].toObject();if(p["radius"].toDouble()<10)return 23;auto r=stable;r["id"]=QString("bounded_%1").arg(i);r["params"]=p;simulated.append(r);}
 // A bad visual jump must not drive parameter learning.
 auto badRecord=circleRecord;auto jumpSamples=circleSamples;auto jump=jumpSamples[50].toArray();jump[1]=180;jumpSamples[50]=jump;badRecord["trajectory"]=jumpSamples;
 if(fira::ui::diagnoseTrial(badRecord)["reliable"].toBool())return 15;
 QStringList args=app.arguments();
    const int tuningPreview=args.indexOf("--preview-tuning");
    if(tuningPreview>=0 && tuningPreview+1<args.size()) {
        QTemporaryDir temporary;
        const QString history=temporary.path()+"/history.json";
        fira::ui::TuningTrialsWidget panel(nullptr,history);
        auto fail=[](const char* message){LOGE("TUNING","self-test failed: %s",message);return 2;};
        fira::std13::Params params;params.robotNo=1;params.smallRadius=true;params.original1425Shot=true;
        for(int i:{0,3,4,6,8,9,12})params.selected[i]=true;
        const int durations[]={20,18,22};const int scores[]={90,90,95};
        for(int n=0;n<3;++n){
            params.r2=10+n;params.speedCircle=30;
            panel.beginTrial(params,true,"test-audit","test.csv",100000+n*100000);
            panel.markDeparture(100100+n*100000);
            fira::VisionResult vision{};vision.numOurRobots=1;vision.robotIDs[0]=0;vision.ballVisible=true;
            for(int j=0;j<100;++j){
                vision.hostCaptureUtcMs=100100+n*100000+j*100;
                vision.ourRobots[0].x=35+j*1.4;vision.ourRobots[0].y=90+30*sin(j*.12);
                vision.ball={185,90};panel.observe(vision);
            }
            vision.ourRobots[0].x=185;vision.ourRobots[0].y=90;vision.hostCaptureUtcMs=100100+n*100000+durations[n]*1000;panel.observe(vision,true);if(!panel.reachedBall())return fail("arrival event not recorded");
            panel.recordGoal(QJsonObject{{"event","goal_line_contact"},{"utc_ms",100100+n*100000+durations[n]*1000},{"canonical_y",80}});
            panel.finishTrial(100100+n*100000+durations[n]*1000);
            auto spin=panel.findChild<QSpinBox*>();auto result=panel.findChild<QComboBox*>();
            if(!spin||!result)return fail("rating controls missing");spin->setValue(scores[n]);result->setCurrentIndex(1);
            for(auto button:panel.findChildren<QPushButton*>())if(button->text().startsWith(QStringLiteral("保存评分")))button->click();
            if(n==0){bool recommended=false;for(auto label:panel.findChildren<QLabel*>())if(label->text().contains(QStringLiteral("依据全部已评分记录")))recommended=true;if(!recommended)return fail("single scored trial did not produce recommendation");}
        }
        auto rank=panel.findChild<QTableWidget*>("parameterRanking");
        if(!rank || rank->rowCount()!=3)return fail("parameter ranking not populated");

        if(rank->item(0,1)->text()!="12.0" || rank->item(1,1)->text()!="11.0")return fail("score/time ordering incorrect");
        bool bestApplied=false;QObject::connect(&panel,&fira::ui::TuningTrialsWidget::applyRequested,&panel,[&](double radius,int line,int circle,int shoot){bestApplied=radius==12 && line==70 && circle==30 && shoot==70;});
        panel.findChild<QPushButton*>("applyBestParameters")->click();
        if(!bestApplied)return fail("best parameters not applied");
        QFile saved(history);if(!saved.open(QIODevice::ReadOnly))return fail("history not saved");
        auto stored=QJsonDocument::fromJson(saved.readAll()).object()["trials"].toArray();saved.close();
        if(stored.size()!=3 || stored[0].toObject()["trajectory"].toArray().size()!=101)return fail("trajectory persistence incorrect");
        params.r2=11;
        panel.beginTrial(params,true,"failed-audit","failed.csv",500000);panel.markDeparture(500100);fira::VisionResult arrival{};arrival.numOurRobots=1;arrival.robotIDs[0]=0;arrival.ourRobots[0].x=185;arrival.ourRobots[0].y=90;arrival.ball={185,90};arrival.ballVisible=true;arrival.hostCaptureUtcMs=517100;panel.observe(arrival,true);panel.finishTrial(519100);
        panel.findChild<QSpinBox*>()->setValue(90);panel.findChild<QComboBox*>()->setCurrentIndex(2);
        for(auto button:panel.findChildren<QPushButton*>())if(button->text().startsWith(QStringLiteral("保存评分")))button->click();
        if(rank->item(1,6)->text()!="17.000")return fail("non-goal trial excluded from timed ranking");
        for(auto button:panel.findChildren<QPushButton*>())if(button->text().startsWith(QStringLiteral("采用建议")))return fail("recommendations still constrain inputs");
        fira::ui::TuningTrialsWidget reopened(nullptr,history);
        auto reopenedRank=reopened.findChild<QTableWidget*>("parameterRanking");
        if(reopenedRank->rowCount()!=3)return fail("rankings not restored");
        panel.findChild<QTableWidget*>("trialRecords")->setCurrentCell(0,0);
        panel.resize(720,850);panel.ensurePolished();app.processEvents();
        if(!panel.grab().save(args[tuningPreview+1]))return fail("preview save failed");
        panel.findChild<QPushButton*>("openTrialRecordsPage")->click();app.processEvents();
        auto recordsPage=panel.findChild<QWidget*>("trialRecordsPage");
        QString recordsImage=args[tuningPreview+1];recordsImage.replace(".png","_records.png");recordsPage->grab().save(recordsImage);
        panel.findChild<QTabWidget*>()->setCurrentIndex(1);app.processEvents();
        QString rankImage=args[tuningPreview+1];rankImage.replace(".png","_ranking.png");recordsPage->grab().save(rankImage);recordsPage->close();
        fira::ui::TuningTrialsWidget session(nullptr,temporary.path()+"/session.json");params.r2=12;params.speedCircle=30;
        session.beginAdaptiveSession(params);auto baselineParams=session.nextTrialParameters();if(baselineParams["circle"].toInt()!=30)return fail("session did not preserve baseline");
        session.beginTrial(params,true,"test-audit","test.csv",100000);session.markDeparture(100000);
        fira::VisionResult sample{};sample.numOurRobots=1;sample.robotIDs[0]=0;sample.ballVisible=true;sample.ball={185,90};fira::std13::Status stage;
        std::map<std::string,double> metrics{{"distance_cm",10},{"radius_cm",10},{"radial_error_cm",1}};
        for(int i=0;i<=100;++i){double a=2*3.141592653589793*i/100;sample.hostCaptureUtcMs=100000+i*50;sample.ourRobots[0].x=55+10*cos(a);sample.ourRobots[0].y=180-(150+10*sin(a));session.observe(sample);session.recordControl(sample.hostCaptureUtcMs,stage,10,20,metrics,"test_circle");}
        session.finishTrial(106000);auto nextInSession=session.nextTrialParameters();if(nextInSession["circle"].toInt()!=30||nextInSession["radius"].toDouble()!=10)return fail("session diagnosis did not adjust one axis");
        QFile sessionFile(temporary.path()+"/session.json");sessionFile.open(QIODevice::ReadOnly);auto sessionRecord=QJsonDocument::fromJson(sessionFile.readAll()).object()["trials"].toArray()[0].toObject();sessionFile.close();
        if(sessionRecord["control_samples"].toArray().size()!=101||!sessionRecord["diagnosis"].toObject()["reliable"].toBool()||sessionRecord["search_decision"].toObject()["trial_number"].toInt()!=1){LOGE("TUNING","evidence controls=%d reliable=%d trial=%d",sessionRecord["control_samples"].toArray().size(),sessionRecord["diagnosis"].toObject()["reliable"].toBool(),sessionRecord["search_decision"].toObject()["trial_number"].toInt());return fail("session evidence not persisted");}
        if(session.endAdaptiveSession()["circle"].toInt()!=30)return fail("session exit did not restore best baseline");
        fira::ui::TuningTrialsWidget endpoint(nullptr,temporary.path()+"/endpoint.json");
        params.trainingEndpointOnly=true;params.rightHalf=false;
        endpoint.beginTrial(params,true,"test-audit","test.csv",200000);endpoint.markDeparture(200000);
        sample.ballVisible=false;sample.hostCaptureUtcMs=201000;sample.ourRobots[0].x=185;sample.ourRobots[0].y=90;
        endpoint.observe(sample,false);if(endpoint.reachedBall())return fail("endpoint triggered before loops completed");
        endpoint.observe(sample,true);if(!endpoint.reachedBall())return fail("endpoint requires a visible ball");
        endpoint.finishTrial(201001);
        QFile endpointFile(temporary.path()+"/endpoint.json");endpointFile.open(QIODevice::ReadOnly);
        auto endpointRecord=QJsonDocument::fromJson(endpointFile.readAll()).object()["trials"].toArray()[0].toObject();
        if(!endpointRecord.contains("endpoint_arrival_utc_ms")||fira::ui::trainingTime(endpointRecord)!=1)return fail("endpoint timing not persisted");
        params.rightHalf=true;endpoint.beginTrial(params,true,"test-audit","test.csv",300000);endpoint.markDeparture(300000);
        sample.hostCaptureUtcMs=301000;sample.ourRobots[0].x=35;endpoint.observe(sample,true);
        if(!endpoint.reachedBall())return fail("right-half endpoint not mirrored");endpoint.finishTrial(301001);
        params.trainingEndpointOnly=false;
        auto clear=panel.findChild<QPushButton*>("clearTrialHistory");if(!clear)return fail("clear button missing");
        QTimer::singleShot(0,[]{for(auto w:QApplication::topLevelWidgets())if(auto dialog=qobject_cast<QMessageBox*>(w))dialog->button(QMessageBox::Yes)->click();});
        clear->click();
        if(rank->rowCount()!=0 || panel.findChild<QTableWidget*>("trialRecords")->rowCount()!=0)return fail("clear left records or rankings");
        fira::ui::TuningTrialsWidget empty(nullptr,history);
        if(empty.findChild<QTableWidget*>("trialRecords")->rowCount()!=0)return fail("clear not persisted");
        LOGI("TUNING","self-test PASS: geometry, visual reliability, baseline, one-axis changes, failure rollback, reduced step, bottleneck choice, final validation, recording and rankings");
        return 0;
    }
return 1;}











