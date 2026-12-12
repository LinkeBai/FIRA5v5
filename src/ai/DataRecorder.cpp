/// @file DataRecorder.cpp
/// @brief 比赛数据记录器 — 逐帧序列化 VisionResult + WheelVelocity 为 JSONL
/// @date 2026-07-08
///
/// 原版无此模块，新版新增用于 AI 训练/分析的数据采集管线。

#include "DataRecorder.hpp"
#include <sstream>
#include <iomanip>
#include <ctime>

namespace fira::ai {

// ═══════════════════════════════════════════════════════════════
//  构造 / 析构
// ═══════════════════════════════════════════════════════════════

DataRecorder::DataRecorder(const std::string& path) : filePath_(path) {}

DataRecorder::~DataRecorder() { stop(); }

// ═══════════════════════════════════════════════════════════════
//  录制控制
// ═══════════════════════════════════════════════════════════════

void DataRecorder::start() {
    if (recording_) return;
    // append 模式：多次 start/stop 写入同一个文件，不覆盖历史数据
    file_.open(filePath_, std::ios::out | std::ios::app);
    if (!file_.is_open()) return;

    // ISO 8601 格式时间戳，便于后续按时间切片分析
    auto t = std::time(nullptr);
    file_ << "# Recording started at "
          << std::put_time(std::localtime(&t), "%Y-%m-%dT%H:%M:%S")
          << std::endl;
    recording_  = true;
    frameCount_ = 0;
}

void DataRecorder::recordFrame(const VisionResult& v,
                                const std::array<WheelVelocity, 12>& c) {
    if (!recording_) return;
    // 每帧一行 JSON → JSONL 格式，支持逐行流式解析
    file_ << serialize(v, c) << std::endl;
    frameCount_++;
}

void DataRecorder::stop() {
    if (!recording_) return;
    auto t = std::time(nullptr);
    // 尾部标注帧数：便于验证数据完整性（录制帧数 vs 预期帧数）
    file_ << "# Recording ended at "
          << std::put_time(std::localtime(&t), "%Y-%m-%dT%H:%M:%S")
          << " — " << frameCount_ << " frames" << std::endl;
    file_.close();
    recording_ = false;
}

// ═══════════════════════════════════════════════════════════════
//  序列化 (JSONL)
// ═══════════════════════════════════════════════════════════════

std::string DataRecorder::serialize(
    const VisionResult& v,
    const std::array<WheelVelocity, 12>& c) const {

    // 手工拼接 JSON（不引入 json 库依赖 — 纯 STL）
    // 结构: {t, ball, ballVis, our[], opp[], cmd[]}
    std::ostringstream js;
    // 12位有效数字: t=开机秒数, 默认6位在>10^5秒(27.8h不关机)后只剩0.1~1s分辨率
    // ——07-17 现场时间戳"冻结"实锤, 帧距分析全废。12位足覆盖10^6秒+亚毫秒。
    js.precision(12);
    js << "{"
       << "\"t\":" << v.timestamp << ","          // 帧时间戳（秒, 开机起算）
       << "\"ball\":[" << v.ball.x << "," << v.ball.y << "],"
       << "\"ballVis\":" << (v.ballVisible ? "true" : "false") << ","
       << "\"our\":[";

    // 我方机器人: [x, y, θ, ID]
    for (int i = 0; i < v.numOurRobots; ++i) {
        if (i > 0) js << ",";
        js << "[" << v.ourRobots[i].x << ","
           << v.ourRobots[i].y << ","
           << v.ourRobots[i].theta << ","
           << v.robotIDs[i] << "]";               // ID 用于跨帧身份追踪
    }
    js << "],\"opp\":[";
    // 对方机器人: [x, y]（跟踪器槽位, 策略消费同源——保持原格式不动）
    for (int i = 0; i < v.numOpponents; ++i) {
        if (i > 0) js << ",";
        js << "[" << v.opponents[i].x << "," << v.opponents[i].y << "]";
    }
    js << "],\"oppid\":[";
    // 对手身份解码支线(2026-07-20): [x, y, θ, 车号]——对方色标与我方同编码方式,
    // 逐对手行为库/真机日志回流进化的原料。解不出号的帧此数组短于5或为空。
    for (int i = 0; i < v.numOppIdent; ++i) {
        if (i > 0) js << ",";
        js << "[" << v.oppIdentWorld[i].x << "," << v.oppIdentWorld[i].y << ","
           << v.oppIdentWorld[i].theta << "," << v.oppIdentIDs[i] << "]";
    }
    js << "],\"cmd\":[";
    // 轮速命令: [left, right] — 从索引1开始（0号保留给系统）
    for (int i = 1; i <= 5; ++i) {
        if (i > 1) js << ",";
        js << "[" << c[i].left << "," << c[i].right << "]";
    }
    js << "],\"roles\":[";
    // 帧元数据(学习数据库): 每车角色号(车1-5)、感知原型(-1=自适应关)、反击预警
    for (int i = 1; i <= 5; ++i) {
        if (i > 1) js << ",";
        js << roles_[i];
    }
    js << "],\"arch\":" << arch_
       << ",\"ct\":" << (ct_ ? 1 : 0) << "}";
    return js.str();
}

} // namespace fira::ai
