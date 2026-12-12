#pragma once
/// @file DataRecorder.hpp
/// @brief 比赛数据记录器 — 逐帧记录 VisionResult + WheelVelocity 为 JSONL
/// @date 2026-07-08

#include <string>
#include <fstream>
#include "core/Types.hpp"

namespace fira::ai {

class DataRecorder {
public:
    explicit DataRecorder(const std::string& filePath = "match_record.jsonl");
    ~DataRecorder();

    /// Start recording a new session.
    void start();

    /// Record one frame.
    void recordFrame(const VisionResult& vision,
                     const std::array<WheelVelocity, 12>& commands);

    /// 可选帧元数据(学习数据库用): 每车角色(index=车号1-5)、感知原型(-1=自适应关)、
    /// 反击预警。recordFrame 前调用, 写进当帧 JSON 的 roles/arch/ct 字段。
    void setFrameMeta(const std::array<int, 6>& carRoles, int archetype, bool counterThreat) {
        roles_ = carRoles; arch_ = archetype; ct_ = counterThreat;
    }

    /// Stop recording and flush.
    void stop();

    /// Check if currently recording.
    bool isRecording() const { return recording_; }

    /// Get number of frames recorded.
    int frameCount() const { return frameCount_; }

    /// Get the output file path.
    const std::string& filePath() const { return filePath_; }

private:
    std::string serialize(const VisionResult& vision,
                          const std::array<WheelVelocity, 12>& cmds) const;

    std::string   filePath_;
    std::ofstream file_;
    bool          recording_  = false;
    int           frameCount_ = 0;
    std::array<int, 6> roles_{};   // 帧元数据(setFrameMeta 灌入)
    int           arch_ = -1;
    bool          ct_ = false;
};

} // namespace fira::ai
