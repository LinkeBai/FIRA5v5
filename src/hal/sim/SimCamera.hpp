#pragma once
/// @file SimCamera.hpp
/// @brief Simulated camera — reads from video file or image sequence.
///        Cross-platform (no hardware required).
/// @date 2026-07-08

#include "hal/Interfaces.hpp"
#include <opencv2/videoio.hpp>
#include <string>

namespace fira::hal {

class SimCamera : public ICamera {
public:
    /// @param source  Path to video file, or camera index (e.g., "0" for webcam).
    explicit SimCamera(const std::string& source = "0");
    ~SimCamera() override;

    bool open() override;
    void close() override;
    bool isOpen() const override;
    bool grab(cv::Mat& frame) override;
    CameraInfo getInfo() const override;

private:
    std::string source_;
    cv::VideoCapture cap_;
    CameraInfo info_;
};

} // namespace fira::hal
