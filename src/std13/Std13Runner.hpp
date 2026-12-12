#pragma once
// Original controller port: Runner -> CDecisionMakingx::Startx.
// Motion and tuning come from the frozen user-supplied original.
// Missing observations leave all wheel outputs at zero.
#include "core/Types.hpp"

#include "std13/RoutePlanner.hpp"
#include <array>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <map>

class CDecisionMakingx;

namespace fira::std13 {

/// 13 个候选点 A..M 的场地坐标(cm, 左下原点, 我方球门在左), 与旧代码 All_Obstacles 一致


struct Params {
    int    robotNo     = 1;       ///< 执行标准动作的车号 1-5
    bool   smallRadius = false;    ///< true=小半径(用 r2), false=大半径(旧代码写死 12cm)
    double r2          = 20;      ///< 原工程可调半径模式默认20cm；默认固定半径模式为12cm
    double speedLine   = 70;
    double speedCircle = 50;
    double speedShoot  = 70;
    std::array<bool, 13> selected{};   ///< A..M 是否选中
    std::array<int, 8>   clockOverride{};  ///< [1..7] 第 k 个障碍绕向: 0=自动 1=逆时针 -1=顺时针
    bool   smoothTransitions = false; // Rolled back: legacy links and direct wheel output.
    bool   prepareFinalShot = false;  // Post-14:42 experiment; default OFF.
    bool   rollingShot = false;       // OFF = verified 14:42 corner-shot implementation.
    bool   controlFixes = false;      // Continuous inner-circle recovery and shot alignment hysteresis.
    bool isolatedPositionHistory=true;
    bool original1425Shot=false;
    bool trainingEndpointOnly=false; // Auto tuning: no ball, finish at opponent penalty front midpoint.
    bool   rightHalf   = false;   ///< 我方在右半场(坐标镜像)
    std::wstring logDir;          ///< 非空则每次 prepare 新建一个轨迹 CSV(tools/std13_analyze.py 分析)
};

struct Status {
    bool   homing       = false;
    bool   homeArrived  = false;
    bool   active       = false;
    int    circled      = 0;      ///< 已绕完障碍数
    int    total        = 0;      ///< 障碍总数(应为 7)
    bool   shooting     = false;  ///< 已进入射门阶段
    bool   goal         = false;  ///< 判定进球
    bool   robotSeen    = false;  ///< 本帧识别到执行车
    bool   ballSeen     = false;
    std::string order;            ///< 规划出的绕行顺序, 如 "B↻ C↺ ..."
};

class Runner {
public:
    Runner();
    ~Runner();
    /// 开始比赛时调用: 相当于旧界面的"初始预备"(Initialize + 写入参数)
    void prepare(const Params& p);
    // Single selected robot, legacy route start point (37.5,90).
    void prepareHome(const Params& p);
    void home(const VisionResult& vision, std::array<WheelVelocity,12>& outputs);
    /// 每个策略拍调用; outputs[1..5] = 5 辆车轮速(只有执行车非零)
    void step(const VisionResult& vision, std::array<WheelVelocity, 12>& outputs);
    const Status& status() const { return status_; }
    const std::map<std::string,double>& diagnostics() const;
    const std::string& diagnosticReason() const;
    const std::wstring& logPath() const { return logPath_; }
    void flushLog() { if (log_) std::fflush(log_); }

private:
    std::unique_ptr<CDecisionMakingx> dm_;

    Params params_;
    Status status_;
    double lastTimestamp_ = 0;
    Vec2 lastBall_{-1, -1};
    std::FILE* log_ = nullptr;
    std::wstring logPath_;
    long frame_ = 0;
    bool orderLogged_ = false;
    std::chrono::steady_clock::time_point t0_;
    void closeLog();
};

} // namespace fira::std13





