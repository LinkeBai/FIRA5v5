#pragma once
#include <QWidget>
#include <QJsonArray>
#include <QJsonObject>
#include "std13/Std13Runner.hpp"
class QTableWidget;class QLabel;class QSpinBox;class QComboBox;class QLineEdit;
namespace fira::ui {
class TrialTrajectoryPlot;
class TuningTrialsWidget:public QWidget {
    Q_OBJECT
public:
    explicit TuningTrialsWidget(QWidget* parent=nullptr,const QString& storagePath={});
    void beginTrial(const std13::Params& params,bool blue,const QString& audit,const QString& csv,qint64 start);
    void observe(const VisionResult& vision,bool shooting=false);
    void markDeparture(qint64 utcMs);
    void recordGoal(const QJsonObject& goal);
    void finishTrial(qint64 stopUtcMs=0);
    bool recording()const{return active_>=0;}
    void restoreBounds();
    QJsonObject nextTrialParameters();
    void beginAdaptiveSession(const std13::Params& params);
    QJsonObject endAdaptiveSession();
    void recordControl(qint64 utcMs,const std13::Status& status,double left,double right,const std::map<std::string,double>& metrics,const std::string& reason);
    bool reachedBall()const;
    int autoTrialLimit()const;
    bool adaptiveTargetReached()const;
    bool adaptiveSessionActive()const{return !adaptiveSessionId_.isEmpty();}
signals:
    void autoTrainingRequested(bool enabled);
    void ballArrivalRecorded();
    void applyRequested(double radius,int line,int circle,int shoot);
    void boundsRequested(double rMin,double rMax,int lMin,int lMax,int cMin,int cMax,int sMin,int sMax);
private:
    bool save();void refresh();void selectTrial();void saveRating();void recommend();
    QJsonObject selected()const;
    static QString parameterKey(const QJsonObject& record);
    static double elapsed(const QJsonObject& record);
    QJsonArray trials_,bounds_,suggested_;
    QJsonArray liveTrajectory_,liveControl_,adaptiveTrials_;
    QJsonObject adaptiveBaseline_,pendingDecision_;
    QString adaptiveSessionId_;
    qint64 lastControlMs_=0;
    QString path_,selectedId_;
    int active_=-1;
    qint64 lastRefresh_=0;
    QTableWidget* trialsTable_=nullptr;QTableWidget* rankingTable_=nullptr;
    QLabel* status_=nullptr;QLabel* suggestion_=nullptr;
    QSpinBox* score_=nullptr;QComboBox* result_=nullptr;QLineEdit* notes_=nullptr;
    TrialTrajectoryPlot* plot_=nullptr;
};
}





