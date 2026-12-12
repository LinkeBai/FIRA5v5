#pragma once
/// @file DahengCamera.hpp
/// @brief 大恒 Galaxy 相机驱动 — ICamera 的 Windows 实现
/// @date 2026-07-08
///
/// 移植自老版本 FIRADlg.cpp 的相机控制流程（逐行核对）：
///   OnInitDialog()            line 233   — GXInitLib()
///   OnBnClickedBtnOpenDevice() line 1640 — 枚举/打开设备 + GEV包长优化 + 开始采集
///   InitDevice()              line 1306  — 连续采集模式 + 8bit 像素格式
///   SetPixelFormat8bit()      line 1332  — 遍历枚举选 8bit 格式
///   GetDeviceParam()          line 1404  — 读取宽/高/PayloadSize/Bayer格式
///   PrepareForShowImg()       line 1245  — 为 GXGetImage 分配 pImgBuf
///   GrabThreadProc()          line 2464  — GXGetImage(handle, &frame, 20ms)
///   OnBnClickedBtnCloseDevice() line 1742 — 停采 + 关设备
///   OnBnClickedShutter/Gain   line 1969/2002 — 曝光/增益设置
///
/// 与老版本的结构差异（不是行为差异）：老版本用独立采集线程 + 环形队列
/// (CMyQueue) + 事件通知把帧送给处理线程；新版 ICamera 接口是同步拉取
/// (grab() 阻塞取一帧)，由调用方决定线程模型，所以线程/队列部分不移植——
/// 这是新架构文档（CODE_MAPPING 2.17"CMyQueue 不需要——新版用单帧处理"）
/// 早已定下的设计，非本次简化。
///
/// 编译依赖：大恒 Galaxy SDK（GxIAPI.h + GxIAPI.lib）。CMake 里由
/// ENABLE_HAL_WIN 选项控制，通过 GALAXY_SDK_ROOT 定位 SDK（默认尝试
/// D:/GalaxySDK 和 C:/Program Files/Daheng Imaging/GalaxySDK）。
///
/// ⚠ 本驱动只做了编译验证（本机装有 Galaxy SDK），没有实体相机可联调；
///   首次上真机时请重点确认：设备索引"1"是否对、Bayer 格式映射是否与
///   实际相机一致。

#include "hal/Interfaces.hpp"

// 前向声明代替在头文件里 include GxIAPI.h，避免把 SDK 头传染给所有
// include 本文件的翻译单元（GX_DEV_HANDLE 就是 void*）。
using GX_DEV_HANDLE_FWD = void*;

namespace fira::hal {

class DahengCamera : public ICamera {
public:
    /// @param deviceIndex 设备序号（从 1 开始的字符串序号，老版本硬编码 "1"）
    explicit DahengCamera(int deviceIndex = 1);
    ~DahengCamera() override;

    bool open() override;
    void close() override;
    bool isOpen() const override;
    bool grab(cv::Mat& frame) override;
    CameraInfo getInfo() const override;

    /// 设置曝光时间(us) — 原 OnBnClickedShutter() line 1969
    /// GX_FLOAT_EXPOSURE_TIME
    bool setExposure(double microseconds);

    /// 相机当前实际输出帧率(GX_FLOAT_CURRENT_ACQUISITION_FRAME_RATE), 失败返回-1。
    /// 与软件处理帧率是两个概念: 相机吐多快 vs 我们每秒处理完多少帧。
    double currentFps();

private:
    /// 帧ID连续性(2026-07-27 "处理140>相机130"疑云): 同帧ID重复→拦截(绝不二次处理),
    /// 排空跳过帧计数。统计行每500帧一打, 可反推相机真实出帧率。
    uint64_t lastFrameId_ = UINT64_MAX;
    long     dupCnt_ = 0, skipCnt_ = 0, seqCnt_ = 0;

public:

    /// 设置增益(dB) — 原 OnBnClickedGain() line 2002
    /// GX_FLOAT_GAIN。超出相机实际支持范围(GXGetFloatRange 查得)时会夹到
    /// 边界再设置而不是直接失败；appliedDB 非空时回填实际生效的值，供
    /// UI 提示"超出范围，已夹到 X"。
    bool setGain(double dB, double* appliedDB = nullptr);

    /// 自动白平衡（仅彩色相机有效）。on=单次(ONCE)校准后锁定，off=关闭并复位。
    /// 不用连续模式——它每帧重算增益会让颜色阈值持续失效（黄车被采成蓝色）。
    /// GX_ENUM_BALANCE_WHITE_AUTO
    bool setAutoWhiteBalance(bool on);

    /// 手动白平衡系数（自动关闭时有效）：对红/蓝通道设同一系数，绿为参考。
    /// GX_ENUM_BALANCE_RATIO_SELECTOR + GX_FLOAT_BALANCE_RATIO
    bool setWhiteBalanceRatio(double ratio);

private:
    int deviceIndex_ = 1;
    GX_DEV_HANDLE_FWD hDevice_ = nullptr;
    bool libInited_ = false;
    bool snapping_ = false;

    CameraInfo info_;
    int64_t payloadSize_ = 0;
    void* imgBuf_ = nullptr;   ///< GXGetImage 的用户侧缓冲（原 stFrameData.pImgBuf, malloc(payloadSize)）
};

} // namespace fira::hal
