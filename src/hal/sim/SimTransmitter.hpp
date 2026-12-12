#pragma once
/// @file SimTransmitter.hpp
/// @brief Simulated transmitter — logs commands to file.
///        Cross-platform (no hardware required).
/// @date 2026-07-08

#include "hal/Interfaces.hpp"
#include <fstream>
#include <string>

namespace fira::hal {

class SimTransmitter : public ITransmitter {
public:
    /// @param logPath  Path to log file (default: "wheel_commands.log").
    explicit SimTransmitter(const std::string& logPath = "wheel_commands.log");
    ~SimTransmitter() override;

    bool init() override;
    bool isConnected() const override;
    void setFrequency(int freqHz) override;
    int  getFrequency() const override;
    void send(const WheelVelocity commands[5]) override;
    void stop() override;

private:
    std::string logPath_;
    std::ofstream logFile_;
    int frequency_ = 418;
    bool connected_ = false;
};

} // namespace fira::hal
