/// @file SimCamera.cpp
/// @brief Simulated camera implementation — 支持整数索引和文件路径双模式
/// @date 2026-07-08
///
/// 通过 OpenCV VideoCapture 读取视频文件或摄像头，用于跨平台仿真测试。

#include "SimCamera.hpp"

namespace fira::hal {

SimCamera::SimCamera(const std::string& source) : source_(source) {}

SimCamera::~SimCamera() { close(); }

bool SimCamera::open() {
    // ── 双模式判断 ──
    // 尝试 stoi → 成功则为摄像头索引 (0,1,...)；异常则为文件路径
    // 区分逻辑：std::stoi 对 "0" 成功返回 0，对 "video.mp4" 抛出异常
    try {
        int idx = std::stoi(source_);
        cap_.open(idx);
    } catch (...) {
        cap_.open(source_);
    }
    if (!cap_.isOpened()) return false;

    // OpenCV CAP_PROP: 查询视频源的物理属性（分辨率/帧率）
    info_.width  = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    info_.height = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    info_.fps    = cap_.get(cv::CAP_PROP_FPS);
    info_.model  = "SimCamera: " + source_;
    return true;
}

void SimCamera::close() {
    if (cap_.isOpened()) cap_.release();
}

bool SimCamera::isOpen() const { return cap_.isOpened(); }

bool SimCamera::grab(cv::Mat& frame) {
    if (!cap_.isOpened()) return false;
    // cap_.read = grab + retrieve: 一次调用完成解码+返回
    return cap_.read(frame);
}

CameraInfo SimCamera::getInfo() const { return info_; }

} // namespace fira::hal
