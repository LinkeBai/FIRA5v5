/// @file SimTransmitter.cpp
/// @brief 仿真发射器 — 将轮速命令记录到文件（替代无线发射硬件）
/// @date 2026-07-08
///
/// 通过日志文件模拟 USB340 发射器行为，用于跨平台仿真测试。
/// 日志格式: HH:MM:SS | R1:(左,右) R2:(左,右) ...

#include "SimTransmitter.hpp"
#include <ctime>
#include <iomanip>

namespace fira::hal {

SimTransmitter::SimTransmitter(const std::string& logPath)
    : logPath_(logPath) {}

SimTransmitter::~SimTransmitter() {
    if (logFile_.is_open()) logFile_.close();
}

bool SimTransmitter::init() {
    // append 模式：多次启动/停止不会覆盖历史命令记录
    logFile_.open(logPath_, std::ios::out | std::ios::app);
    if (!logFile_.is_open()) return false;

    // 记录会话开始时间戳 — 用于对照比赛录像回放
    auto t = std::time(nullptr);
    logFile_ << "# SimTransmitter started at "
             << std::put_time(std::localtime(&t), "%Y-%m-%d %H:%M:%S")
             << std::endl;
    connected_ = true;
    return true;
}

bool SimTransmitter::isConnected() const { return connected_; }

void SimTransmitter::setFrequency(int freqHz) { frequency_ = freqHz; }

int SimTransmitter::getFrequency() const { return frequency_; }

void SimTransmitter::send(const WheelVelocity commands[5]) {
    if (!logFile_.is_open()) return;

    // 单行格式: HH:MM:SS | R1:(left,right) R2:(left,right) ...
    // 时间精度到秒（仿真不需要毫秒级同步）
    auto t = std::time(nullptr);
    logFile_ << std::put_time(std::localtime(&t), "%H:%M:%S") << " |";
    for (int i = 0; i < 5; ++i)
        logFile_ << " R" << (i + 1) << ":("
                 << commands[i].left << "," << commands[i].right << ")";
    logFile_ << std::endl;
}

void SimTransmitter::stop() {
    // 安全停止：发送全零命令 → 模拟比赛结束或暂停状态
    WheelVelocity zero{0, 0};
    WheelVelocity cmds[5] = {zero, zero, zero, zero, zero};
    send(cmds);
}

} // namespace fira::hal
