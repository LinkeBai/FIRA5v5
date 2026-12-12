// 注意包含顺序: 先 5V5 类型, 再旧代码头——旧 Defines.h 把 walltop/wallright
// 定义成宏, 放在前面会把 core/Types.hpp 里的同名常量声明替换坏。
#include "std13/Std13Runner.hpp"
#include "legacy/DecisionMakingx.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>

namespace fira::std13 {

Runner::Runner() : dm_(std::make_unique<CDecisionMakingx>()) {}
Runner::~Runner() { closeLog(); }

void Runner::closeLog() {
    if (log_) { std::fclose(log_); log_ = nullptr; }
}

void Runner::prepare(const Params& p) {
    params_ = p;
    // 旧界面"初始预备": Initialize 重置绕障进度/TSP 标志/射门状态
    dm_ = std::make_unique<CDecisionMakingx>();   // 新对象: 连成员默认值一起回到初始
    CDecisionMakingx& d = *dm_;
    d.Initialize();

    DEGame deg{};
    deg.DEGameMode   = 2;
    deg.DEGameGround = p.rightHalf ? RightArea : LeftArea;
    deg.DEStartMode  = NormalStart;
    deg.DEStartState = Attack;
    d.InitDEG(deg);
    d.m_decisionparamter.nReset = 0;

    d.Method       = 3;                 // 方法三: 13取7 TSP 路线
    d.Changenumber = p.robotNo;
    d.tt           = p.robotNo;
    if (p.smallRadius) { d.celue1 = 2; d.celue2 = 2; }   // 旧界面"小半径": 用 r2
    else               { d.celue1 = 1; d.celue2 = 1; }   // 旧界面"大半径": 写死 12cm
    d.r2          = p.r2;
    d.SpeedLine   = p.speedLine;
    d.SpeedCircle = p.speedCircle;
    d.SpeedShoot  = p.speedShoot;
    d.m_enableTransitions=p.smoothTransitions;
    d.m_prepareFinalShot=p.prepareFinalShot;
    d.m_rollingShot=p.rollingShot;
    d.m_controlFixes=p.controlFixes;
    d.m_isolatedPositionHistory=p.isolatedPositionHistory;
    d.m_original1425Shot=p.original1425Shot;
    lastTimestamp_=0;
    for (int i = 0; i < 13; ++i) d.selectpoint[i] = p.selected[i] ? 1 : 0;
    for (int k = 0; k < 8; ++k)  d.clock_line_m3[k] = p.clockOverride[k];

    status_ = Status{};
    // Reject invalid inputs before legacy indexes or geometry can be used.
    status_.active = p.robotNo>=1 && p.robotNo<=5 &&
        std::count(p.selected.begin(),p.selected.end(),true)==7 &&
        std::isfinite(p.r2) && (!p.smallRadius || p.r2>=10) &&
        std::isfinite(p.speedLine) && p.speedLine>=0 && p.speedLine<=125 &&
        std::isfinite(p.speedCircle) && p.speedCircle>=0 && p.speedCircle<=125 &&
        std::isfinite(p.speedShoot) && p.speedShoot>=0 && p.speedShoot<=125;
    lastBall_ = {-1, -1};

    // 轨迹记录: 每趟一个 CSV, 坐标为旧决策内部系(我方视角, 球门在右, y 向上, cm)
    closeLog();
    frame_ = 0;
    orderLogged_ = false;
    t0_ = std::chrono::steady_clock::now();
    logPath_.clear();
    if (!p.logDir.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(p.logDir, ec);
        std::time_t now = std::time(nullptr);
        std::tm tmv{};
        localtime_s(&tmv, &now);
        wchar_t name[64];
        std::wcsftime(name, 64, L"run_%Y%m%d_%H%M%S.csv", &tmv);
        logPath_ = (std::filesystem::path(p.logDir) / name).wstring();
        log_ = _wfopen(logPath_.c_str(), L"w");
        if (log_) {
            std::string sel;
            for (int i = 0; i < 13; ++i) if (p.selected[i]) sel += char('A' + i);
            std::fprintf(log_, "# points=%s robot=%d r2=%.1f smallRadius=%d line=%.0f circle=%.0f shoot=%.0f half=%s\n",
                         sel.c_str(), p.robotNo, p.r2, (int)p.smallRadius, p.speedLine, p.speedCircle,
                         p.speedShoot, p.rightHalf ? "R" : "L");
            std::fprintf(log_, "# controller=baseline1442-pluggable smooth=%d final_shot=%d rolling_shot=%d build=%s %s\n",(int)p.smoothTransitions,(int)p.prepareFinalShot,(int)p.rollingShot,__DATE__,__TIME__);
            std::fprintf(log_, "# control_fixes=%d\n",(int)p.controlFixes);
            std::fprintf(log_, "# isolated_pd=%d original_1425_shot=%d\n",(int)p.isolatedPositionHistory,(int)p.original1425Shot);
            std::fprintf(log_, "frame,t,x,y,th,bx,by,obj,L,R,seen,ballSeen\n");
        }
    }
}

void Runner::prepareHome(const Params& p) {
    prepare(p);
    status_.homing=true;
    status_.active=p.robotNo>=1 && p.robotNo<=5;
    if(log_) std::fprintf(log_,"# mode=home target_canonical=37.5,90 heading=0\n");
}

void Runner::home(const VisionResult& vision, std::array<WheelVelocity,12>& outputs) {
    outputs={};
    if(!status_.active || !status_.homing) return;
    status_.robotSeen=false;
    status_.ballSeen=vision.ballVisible;
    dbROBOTPOSTURE pose{};
    for(int i=0;i<vision.numOurRobots && i<5;i++) {
        if(vision.robotIDs[i]+1!=params_.robotNo) continue;
        pose.x=vision.ourRobots[i].x;
        pose.y=180-vision.ourRobots[i].y;
        pose.theta=-vision.ourRobots[i].theta;
        status_.robotSeen=true;
    }
    if(!status_.robotSeen || !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) {
        status_.homeArrived=false;
        return;
    }
    if(params_.rightHalf){pose.x=220-pose.x;pose.y=180-pose.y;pose.theta-=PI;}
    pose.theta=std::remainder(pose.theta,2*PI);
    const dbPOINT target{37.5,90}; // Same canonical start point as the legacy route planner.
    const double distance=std::hypot(pose.x-target.x,pose.y-target.y);
    if(status_.homeArrived) {
        // Hysteresis keeps small vision noise from restarting an arrived robot.
        if(distance<=3.0 && std::abs(pose.theta)<=10*PI/180) return;
        status_.homeArrived=false;
    }
    dbLRWheelVelocity command{};
    if(distance>2.0) {
        dm_->ToPositionN(&pose,target,40,&command);
        // Keep the original local obstacle steering primitive. Only current
        // observations / selected fixed obstacles participate, never stale poses.
        bool avoiding=false;
        for(int k=0;k<13 && !avoiding;k++) if(params_.selected[k])
            avoiding=dm_->SteerAroundPoint(&pose,{kPointX[k],kPointY[k]},13,target,40,&command);
        auto avoidObserved=[&](double x,double y){
            if(avoiding || !std::isfinite(x) || !std::isfinite(y)) return;
            y=180-y;if(params_.rightHalf){x=220-x;y=180-y;}
            avoiding=dm_->SteerAroundPoint(&pose,{x,y},13,target,40,&command);
        };
        for(int i=0;i<vision.numOurRobots && i<5;i++) if(vision.robotIDs[i]+1!=params_.robotNo)
            avoidObserved(vision.ourRobots[i].x,vision.ourRobots[i].y);
        for(int i=0;i<vision.numOpponents && i<5;i++) avoidObserved(vision.opponents[i].x,vision.opponents[i].y);
        if(vision.ballVisible && !params_.trainingEndpointOnly) avoidObserved(vision.ball.x,vision.ball.y);
    } else if(dm_->TurnFrontToAngle(&pose,0,&command)) status_.homeArrived=true;
    if(std::isfinite(command.LeftValue) && std::isfinite(command.RightValue))
        outputs[params_.robotNo]={command.LeftValue,command.RightValue};
    if(log_) {
        const double t=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0_).count();
        std::fprintf(log_,"%ld,%.3f,%.2f,%.2f,%.4f,0,0,0,%.3f,%.3f,1,%d\n",frame_++,t,
            pose.x,pose.y,pose.theta,outputs[params_.robotNo].left,outputs[params_.robotNo].right,int(status_.ballSeen));
        if(frame_%25==0 || status_.homeArrived)std::fflush(log_);
    }
}

void Runner::step(const VisionResult& vision, std::array<WheelVelocity, 12>& outputs) {
    dm_->m_audit.clear(); dm_->m_auditReason="inactive";
    for (auto& o : outputs) o = WheelVelocity{};
    if (!status_.active || status_.homing) return;
    CDecisionMakingx& d = *dm_;
    d.m_auditReason="waiting_for_vision";
    d.m_audit["isolated_pd"]=params_.isolatedPositionHistory;
    d.m_audit["original_1425_shot"]=params_.original1425Shot;

    // 旧 Startx 输入约定: dmRobot[i] = (i+1) 号车, y 为图像向下坐标(Startx 内做 walltop-y),
    // theta 单位为度且 Startx 不取反。5V5 视觉的世界坐标同样 y 向下, 但朝向是图像系
    // (5V5 自己的 preProcess 做 theta→-theta), 所以这里先取反再换成度。
    // (0,0) 表示本帧没看到: Startx 翻转后为 (0,180), 旧 preProcess 会沿用上一帧位置。
    RobotInford me[11], op[11];
    std::memset(me, 0, sizeof(me));
    std::memset(op, 0, sizeof(op));
    status_.robotSeen = false;
    for (int i = 0; i < vision.numOurRobots && i < 5; ++i) {
        const int id = vision.robotIDs[i];            // 0-4 = 车号-1
        if (id < 0 || id > 4) continue;
        me[id].x     = vision.ourRobots[i].x;
        me[id].y     = vision.ourRobots[i].y;
        me[id].theta = -vision.ourRobots[i].theta * 180.0 / PI;
        if (id + 1 == params_.robotNo) status_.robotSeen = true;
    }
    // Adapter safety boundary: no stale observations may issue motion commands.
    status_.ballSeen = vision.ballVisible;
    if (!status_.robotSeen || (!params_.trainingEndpointOnly && !status_.ballSeen)) {d.m_transition={};lastTimestamp_=0;return;}
    const auto& selected=me[params_.robotNo-1];
    if (!std::isfinite(selected.x) || !std::isfinite(selected.y) || !std::isfinite(selected.theta) ||
        (!params_.trainingEndpointOnly && (!std::isfinite(vision.ball.x) || !std::isfinite(vision.ball.y)))) {d.m_transition={};lastTimestamp_=0;return;}
    // Valid current ball only (missing observations returned above).
    status_.ballSeen = vision.ballVisible;
    if (vision.ballVisible) lastBall_ = vision.ball;
    me[10].x = params_.trainingEndpointOnly ? (params_.rightHalf?35:185) : lastBall_.x;
    me[10].y = params_.trainingEndpointOnly ? 90 : lastBall_.y;
    // Retain original fixed-obstacle input contract; opponents remain empty.

    d.m_controlDt=1.0/60;
    if(std::isfinite(vision.timestamp) && vision.timestamp>0) {
        if(lastTimestamp_>0 && vision.timestamp>lastTimestamp_)
            d.m_controlDt=std::clamp(vision.timestamp-lastTimestamp_,.005,.05);
        lastTimestamp_=vision.timestamp;
    }
    d.m_auditReason="legacy_start_or_route";
    if(!params_.trainingEndpointOnly || d.ObjectNo<=d.nTspPts-2) d.Startx(me, op);
    if(params_.trainingEndpointOnly && d.ObjectNo>d.nTspPts-2) {
        dbROBOTPOSTURE pose{};pose.x=selected.x;pose.y=180-selected.y;pose.theta=selected.theta*PI/180;
        if(params_.rightHalf){pose.x=220-pose.x;pose.y=180-pose.y;pose.theta-=PI;}
        const double endpointDistance=std::hypot(pose.x-185,pose.y-90);
        dbLRWheelVelocity command{};
        if(endpointDistance>3) d.ToPositionN(&pose,{185,90},params_.speedLine,&command);
        d.rbV[params_.robotNo]=command;
        d.m_auditReason="training_penalty_midpoint";
        d.m_audit["endpoint_distance_cm"]=endpointDistance;
    }
    d.m_audit["object_after"]=d.ObjectNo;
    d.m_audit["arrived"]=d.isArriveFlag;
    d.m_audit["corner_stable_frames"]=d.m_cornerStable;
    d.m_audit["corner_wait_frames"]=d.m_cornerWait;
    d.m_audit["corner_committed"]=d.m_cornerCommitted;
    d.m_audit["corner_goal_y"]=d.m_cornerGoalY;

    const int active=params_.robotNo;
    if (std::isfinite(d.rbV[active].LeftValue) && std::isfinite(d.rbV[active].RightValue))
        outputs[active] = WheelVelocity(d.rbV[active].LeftValue, d.rbV[active].RightValue);

    if (log_) {
        const int n = params_.robotNo;
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count();
        std::fprintf(log_, "%ld,%.3f,%.2f,%.2f,%.4f,%.2f,%.2f,%d,%.1f,%.1f,%d,%d\n", frame_++, t,
                     d.Robot[n].x, d.Robot[n].y, d.Robot[n].theta, d.ball.x, d.ball.y, d.ObjectNo,
                     d.rbV[n].LeftValue, d.rbV[n].RightValue, (int)status_.robotSeen, (int)status_.ballSeen);
        if (!orderLogged_ && d.calculate_flag) {
            std::fprintf(log_, "# order");
            for (int k = 0; k < d.nTspPts; ++k)
                std::fprintf(log_, " %.1f:%.1f:%d", d.Obstacles_tsp[k].x, d.Obstacles_tsp[k].y, d.clock_used[k]);
            std::fprintf(log_, "\n");
            orderLogged_ = true;
        }
        if ((frame_ % 50) == 0) std::fflush(log_);
    }

    // 进度(给界面显示)
    status_.total    = d.nTspPts - 2;
    status_.circled  = d.ObjectNo - 1;
    if (status_.circled > status_.total) status_.circled = status_.total;
    status_.shooting = d.ObjectNo > d.nTspPts - 2;
    status_.goal     = d.IsShootFinished;
    if (d.calculate_flag && status_.order.empty()) {
        std::string s;
        for (int k = 1; k <= d.nTspPts - 2; ++k) {
            const dbPOINT pt = d.Obstacles_tsp[k];
            for (int j = 0; j < 13; ++j)
                if (std::fabs(kPointX[j] - pt.x) < 0.5 && std::fabs(kPointY[j] - pt.y) < 0.5) {
                    s += char('A' + j);

                }
        }
        status_.order = s;
    }
}

const std::map<std::string,double>& Runner::diagnostics() const {return dm_->m_audit;}
const std::string& Runner::diagnosticReason() const {return dm_->m_auditReason;}
} // namespace fira::std13
