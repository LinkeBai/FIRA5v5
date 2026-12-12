/// @file DahengCamera.cpp
/// @brief 大恒 Galaxy 相机驱动实现 — 逐行核对移植自 FIRADlg.cpp（行号见 .hpp）
/// @date 2026-07-08
#include "DahengCamera.hpp"
#include "core/Log.hpp"

// OpenCV 必须先于 GxIAPI.h（后者引入 windows.h，其 min/max 宏会破坏
// OpenCV 头文件），并用 NOMINMAX 阻止宏定义。
#include <opencv2/imgproc.hpp>

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <GxIAPI.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>
#include <iostream>
#include <exception>

namespace fira::hal {

namespace {

/// GX Bayer 格式枚举 → OpenCV demosaic 转换码。
/// 老版本把 m_nPixelColorFilter 传给 DxRaw8toRGB24 做同样的选择。
int gxColorFilterToCv(int64_t filter) {
    switch (filter) {
        case GX_COLOR_FILTER_BAYER_RG: return cv::COLOR_BayerRG2BGR;
        case GX_COLOR_FILTER_BAYER_GB: return cv::COLOR_BayerGB2BGR;
        case GX_COLOR_FILTER_BAYER_GR: return cv::COLOR_BayerGR2BGR;
        case GX_COLOR_FILTER_BAYER_BG: return cv::COLOR_BayerBG2BGR;
        default:                       return 0;  // mono / unknown
    }
}

} // namespace

DahengCamera::DahengCamera(int deviceIndex) : deviceIndex_(deviceIndex) {}

DahengCamera::~DahengCamera() { close(); }

bool DahengCamera::open() {
    if (hDevice_ != nullptr) return true;

    try {
        GX_STATUS status;

        // ── GXInitLib — 原 OnInitDialog() line 233 ──
        if (!libInited_) {
            status = GXInitLib();
            if (status != GX_STATUS_SUCCESS) return false;
            libInited_ = true;
        }

        // ── 枚举设备 — 原 line 1647 ──
        uint32_t devNum = 0;
        status = GXUpdateDeviceList(&devNum, 1000);
        if (status != GX_STATUS_SUCCESS || devNum == 0) return false;

        // ── 打开设备（按序号）— 原 line 1641-1667 ──
        std::string indexStr = std::to_string(deviceIndex_);
        GX_OPEN_PARAM openParam;
        openParam.pszContent = const_cast<char*>(indexStr.c_str());
        openParam.openMode   = GX_OPEN_INDEX;
        openParam.accessMode = GX_ACCESS_EXCLUSIVE;
        status = GXOpenDevice(&openParam, &hDevice_);
        if (status != GX_STATUS_SUCCESS) { hDevice_ = nullptr; return false; }

        // ── 网络相机流通道包长优化 — 原 line 1672-1690（可选功能，失败不致命）──
        {
            bool implemented = false;
            if (GXIsImplemented(hDevice_, GX_INT_GEV_PACKETSIZE, &implemented) == GX_STATUS_SUCCESS &&
                implemented) {
                uint32_t packetSize = 0;
                if (GXGetOptimalPacketSize(hDevice_, &packetSize) == GX_STATUS_SUCCESS) {
                    GXSetInt(hDevice_, GX_INT_GEV_PACKETSIZE, packetSize);
                }
            }
        }

        // ── InitDevice：连续采集 — 原 line 1311 ──
        status = GXSetEnum(hDevice_, GX_ENUM_ACQUISITION_MODE, GX_ACQ_MODE_CONTINUOUS);
        // 采集帧率自动(2026-07-27 用户令"解除帧率上限, 曝光定帧率"): 恢复相机
        // 出厂自由跑模式(FRAME_RATE_MODE OFF)——帧率 = min(1/曝光, 带宽/满幅168fps),
        // 曝光 2000μs 即奔满幅上限。此前(2026-07-24)锁定 60fps 的帧龄方案已撤:
        // 主环改为相机节拍驱动+策略 40ms 墙钟节拍解耦, 无需人为压帧率。
        {
            GX_STATUS fs = GXSetEnum(hDevice_, GX_ENUM_ACQUISITION_FRAME_RATE_MODE,
                                     GX_ACQUISITION_FRAME_RATE_MODE_OFF);
            LOGI("HAL", "采集帧率=自动(曝光决定): %s", fs == GX_STATUS_SUCCESS ? "成功" : "不支持(用相机默认)");
        }
        // 强制手动曝光/增益(2026-07-27 实锤: 相机若存过"自动曝光"配置, 手设曝光被
        // 持续覆盖——用户设2000/10000帧率纹丝不动、恒130fps=自动压短曝光的读出上限。
        // 每次打开显式关自动, 手设值才真正落地)。
        {
            GX_STATUS ea = GXSetEnum(hDevice_, GX_ENUM_EXPOSURE_AUTO, GX_EXPOSURE_AUTO_OFF);
            GX_STATUS ga = GXSetEnum(hDevice_, GX_ENUM_GAIN_AUTO, GX_GAIN_AUTO_OFF);
            LOGI("HAL", "自动曝光=关(%s) 自动增益=关(%s) —— 手动值从此生效",
                 ea == GX_STATUS_SUCCESS ? "成功" : "不支持",
                 ga == GX_STATUS_SUCCESS ? "成功" : "不支持");
        }
        if (status != GX_STATUS_SUCCESS) { close(); return false; }

        // ── SetPixelFormat8bit — 原 line 1332-1395 ──
        {
            int64_t pixelSize = 0;
            status = GXGetEnum(hDevice_, GX_ENUM_PIXEL_SIZE, &pixelSize);
            if (status != GX_STATUS_SUCCESS) { close(); return false; }
            if (pixelSize != GX_PIXEL_SIZE_BPP8) {
                uint32_t entryNum = 0;
                if (GXGetEnumEntryNums(hDevice_, GX_ENUM_PIXEL_FORMAT, &entryNum) == GX_STATUS_SUCCESS &&
                    entryNum > 0) {
                    size_t bufSize = entryNum * sizeof(GX_ENUM_DESCRIPTION);
                    auto* desc = new GX_ENUM_DESCRIPTION[entryNum];
                    if (GXGetEnumDescription(hDevice_, GX_ENUM_PIXEL_FORMAT, desc, &bufSize) ==
                        GX_STATUS_SUCCESS) {
                        for (uint32_t i = 0; i < entryNum; ++i) {
                            if ((desc[i].nValue & GX_PIXEL_8BIT) == GX_PIXEL_8BIT) {
                                GXSetEnum(hDevice_, GX_ENUM_PIXEL_FORMAT, desc[i].nValue);
                                break;
                            }
                        }
                    }
                    delete[] desc;
                }
            }
        }

        // ── GetDeviceParam：宽/高/PayloadSize/Bayer — 原 line 1404-1440 ──
        {
            int64_t w = 0, h = 0;
            if (GXGetInt(hDevice_, GX_INT_PAYLOAD_SIZE, &payloadSize_) != GX_STATUS_SUCCESS ||
                GXGetInt(hDevice_, GX_INT_WIDTH, &w) != GX_STATUS_SUCCESS ||
                GXGetInt(hDevice_, GX_INT_HEIGHT, &h) != GX_STATUS_SUCCESS) {
                close();
                return false;
            }
            info_.width  = static_cast<int>(w);
            info_.height = static_cast<int>(h);
            info_.model  = "Daheng Galaxy";

            bool hasColorFilter = false;
            if (GXIsImplemented(hDevice_, GX_ENUM_PIXEL_COLOR_FILTER, &hasColorFilter) ==
                    GX_STATUS_SUCCESS && hasColorFilter) {
                int64_t filter = 0;
                if (GXGetEnum(hDevice_, GX_ENUM_PIXEL_COLOR_FILTER, &filter) == GX_STATUS_SUCCESS) {
                    info_.bayerPattern = gxColorFilterToCv(filter);
                }
            }
        }

        // ── 触发模式默认关闭 — 原 line 1701 ──
        status = GXSetEnum(hDevice_, GX_ENUM_TRIGGER_MODE, GX_TRIGGER_MODE_OFF);
        if (status != GX_STATUS_SUCCESS) { close(); return false; }

        // ── PrepareForShowImg：为 GXGetImage 分配缓冲 — 原 line 1294 ──
        imgBuf_ = std::malloc(static_cast<size_t>(payloadSize_));
        if (imgBuf_ == nullptr) { close(); return false; }

        // ── 流层 Buffer 处理模式 + 清空队列 + 开始采集 — 原 line 1727-1738 ──
        // NEWEST_ONLY：相机连续采集(30~60fps)快于本端处理(25Hz+全分辨率视觉)，
        // 若用 OLDEST_FIRST，帧会在队列里越积越多，grab() 总拿到最旧帧 → 延迟
        // 累积到几百毫秒。控制场景只要最新画面，过时帧直接丢，延迟锁定在 1 帧内。
        GXSetEnum(hDevice_, GX_DS_ENUM_STREAM_BUFFER_HANDLING_MODE,
                  GX_DS_STREAM_BUFFER_HANDLING_MODE_NEWEST_ONLY);
        GXFlushQueue(hDevice_);
        status = GXSendCommand(hDevice_, GX_COMMAND_ACQUISITION_START);
        if (status != GX_STATUS_SUCCESS) { close(); return false; }
        snapping_ = true;

        return true;
    } catch (const std::exception& e) {
        LOGE("HAL", "DahengCamera::open() threw exception: %s", e.what());
        close();
        return false;
    } catch (...) {
        LOGE("HAL", "DahengCamera::open() threw unknown exception");
        close();
        return false;
    }
}

void DahengCamera::close() {
    // 原 OnBnClickedBtnCloseDevice() line 1742-1772
    try {
        if (hDevice_ != nullptr) {
            if (snapping_) {
                GXSendCommand(hDevice_, GX_COMMAND_ACQUISITION_STOP);
                snapping_ = false;
            }
            GXCloseDevice(hDevice_);
            hDevice_ = nullptr;
        }
        if (imgBuf_ != nullptr) {
            std::free(imgBuf_);
            imgBuf_ = nullptr;
        }
        // 原 OnClose() line 595 — GXCloseLib
        if (libInited_) {
            GXCloseLib();
            libInited_ = false;
        }
    } catch (const std::exception& e) {
        LOGE("HAL", "DahengCamera::close() threw exception: %s", e.what());
        // best-effort cleanup; swallow exception
    } catch (...) {
        LOGE("HAL", "DahengCamera::close() threw unknown exception");
    }
}

bool DahengCamera::isOpen() const { return hDevice_ != nullptr && snapping_; }

bool DahengCamera::grab(cv::Mat& frame) {
    // 原 GrabThreadProc() line 2478-2485：GXGetImage(handle, &frame, 20ms)
    if (!isOpen()) return false;

    try {
        GX_FRAME_DATA frameData{};
        frameData.pImgBuf = imgBuf_;
        GX_STATUS status = GXGetImage(hDevice_, &frameData, 20);
        if (status != GX_STATUS_SUCCESS || frameData.nStatus != GX_FRAME_STATUS_SUCCESS) {
            LOGE("HAL", "DahengCamera::grab() GXGetImage failed: status=%d frameStatus=%d",
                 static_cast<int>(status), static_cast<int>(frameData.nStatus));
            return false;
        }
        // 排空队列取最新帧(2026-07-24): 相机60fps > 消费25Hz, GXGetImage 是
        // FIFO——不排空则拿到的是队列里最旧的帧, 帧龄随积压增长(延迟反而变差)。
        // 复用同一缓冲, 覆盖即最新; 队列空时 1ms 超时立即退出, 最多 8 次。
        for (int drain = 0; drain < 8; ++drain) {
            GX_FRAME_DATA fd2{};
            fd2.pImgBuf = imgBuf_;
            GX_STATUS s2 = GXGetImage(hDevice_, &fd2, 1);
            if (s2 != GX_STATUS_SUCCESS || fd2.nStatus != GX_FRAME_STATUS_SUCCESS) break;
            frameData = fd2;
        }

        // ── 帧ID连续性(2026-07-27 "处理140>相机130"疑云): 同帧绝不二次处理 ──
        if (frameData.nFrameID == lastFrameId_) {
            // 排空后仍同帧(队列被清空时理论不应发生): 再阻塞等一帧, 仍同则本次放弃
            GX_FRAME_DATA fd3{};
            fd3.pImgBuf = imgBuf_;
            if (GXGetImage(hDevice_, &fd3, 20) == GX_STATUS_SUCCESS &&
                fd3.nStatus == GX_FRAME_STATUS_SUCCESS)
                frameData = fd3;
            if (frameData.nFrameID == lastFrameId_) { ++dupCnt_; return false; }
        }
        if (lastFrameId_ != UINT64_MAX && frameData.nFrameID > lastFrameId_)
            skipCnt_ += static_cast<long>(frameData.nFrameID - lastFrameId_ - 1);
        lastFrameId_ = frameData.nFrameID;
        if (++seqCnt_ % 500 == 0)
            LOGI("HAL", "帧ID连续性: 已取%ld帧 重复拦截%ld 排空跳过%ld"
                 " (处理帧率>相机读数时看此行: 跳过多=相机实际更快)",
                 seqCnt_, dupCnt_, skipCnt_);

        // 老版本 memcpy 到 m_pBufferRaw；这里等价地拷进调用方的 cv::Mat
        // （CV_8UC1 raw Bayer，宽高以本帧实际返回值为准）。
        cv::Mat raw(frameData.nHeight, frameData.nWidth, CV_8UC1, frameData.pImgBuf);
        raw.copyTo(frame);
        return true;
    } catch (const std::exception& e) {
        LOGE("HAL", "DahengCamera::grab() threw exception: %s", e.what());
        return false;
    } catch (...) {
        LOGE("HAL", "DahengCamera::grab() threw unknown exception");
        return false;
    }
}

CameraInfo DahengCamera::getInfo() const { return info_; }

double DahengCamera::currentFps() {
    if (hDevice_ == nullptr) return -1.0;
    double fps = -1.0;
    if (GXGetFloat(hDevice_, GX_FLOAT_CURRENT_ACQUISITION_FRAME_RATE, &fps) != GX_STATUS_SUCCESS)
        return -1.0;
    return fps;
}

bool DahengCamera::setExposure(double microseconds) {
    // 原 OnBnClickedShutter() line 1969: GXSetFloat(GX_FLOAT_EXPOSURE_TIME)
    if (hDevice_ == nullptr) return false;
    try {
        GX_STATUS st = GXSetFloat(hDevice_, GX_FLOAT_EXPOSURE_TIME, microseconds);
        // 回读真值(2026-07-27): 设的≠生效的(自动曝光覆盖/超范围钳制都可能),
        // 把实际曝光+相机当前输出帧率打进日志, 帧率问题不再盲猜。
        double actual = -1, camFps = -1;
        GXGetFloat(hDevice_, GX_FLOAT_EXPOSURE_TIME, &actual);
        GXGetFloat(hDevice_, GX_FLOAT_CURRENT_ACQUISITION_FRAME_RATE, &camFps);
        LOGI("HAL", "曝光设置: 请求%.0fus → 实际%.0fus | 相机当前输出帧率=%.1ffps%s",
             microseconds, actual, camFps,
             st == GX_STATUS_SUCCESS ? "" : " (设置调用失败!)");
        return st == GX_STATUS_SUCCESS;
    } catch (const std::exception& e) {
        LOGE("HAL", "DahengCamera::setExposure() threw exception: %s", e.what());
        return false;
    } catch (...) {
        LOGE("HAL", "DahengCamera::setExposure() threw unknown exception");
        return false;
    }
}

bool DahengCamera::setGain(double dB, double* appliedDB) {
    // 原 OnBnClickedGain() line 2002: GXSetFloat(GX_FLOAT_GAIN)
    // GX_FLOAT_GAIN 是"按当前选中的增益通道"生效的值，必须先用
    // GX_ENUM_GAIN_SELECTOR 选通道（这里选 ALL=全通道），否则 GXSetFloat
    // 直接失败——这曾被误判成"设备未打开"（真实原因是没选通道）。
    //
    // 相机实际支持的增益范围因型号而异（本机实测上限低于 25dB），超出范围
    // GXSetFloat 会直接返回失败、且不报具体原因。这里先用 GXGetFloatRange
    // 查实际范围，把输入夹到边界内再设置——避免"设不进去"却不知道为什么。
    if (hDevice_ == nullptr) return false;
    try {
        GXSetEnum(hDevice_, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_ALL);
        GX_FLOAT_RANGE range{};
        double clamped = dB;
        if (GXGetFloatRange(hDevice_, GX_FLOAT_GAIN, &range) == GX_STATUS_SUCCESS) {
            clamped = std::max(range.dMin, std::min(range.dMax, dB));
        }
        if (appliedDB) *appliedDB = clamped;
        return GXSetFloat(hDevice_, GX_FLOAT_GAIN, clamped) == GX_STATUS_SUCCESS;
    } catch (const std::exception& e) {
        LOGE("HAL", "DahengCamera::setGain() threw exception: %s", e.what());
        return false;
    } catch (...) {
        LOGE("HAL", "DahengCamera::setGain() threw unknown exception");
        return false;
    }
}

bool DahengCamera::setAutoWhiteBalance(bool on) {
    // GX_ENUM_BALANCE_WHITE_AUTO：开=连续自动，关=关闭。仅彩色相机有效
    //（黑白相机该功能未实现，GXSetEnum 会返回错误 → 本函数返回 false）。
    if (hDevice_ == nullptr) return false;
    try {
        if (on) {
            // 单次(ONCE)：对准白纸/灰卡执行一次白平衡，相机算好增益后自动锁定
            // 并回到 OFF，之后不再变。不用 CONTINUOUS——连续模式每帧按画面内容
            // 重算红/蓝增益，会让采色页调好的 HSI 阈值持续失效（典型症状：黄色偏
            // 多的画面被过度加蓝，黄车被采成蓝色）。颜色识别要求白平衡固定。
            return GXSetEnum(hDevice_, GX_ENUM_BALANCE_WHITE_AUTO,
                             GX_BALANCE_WHITE_AUTO_ONCE) == GX_STATUS_SUCCESS;
        }
        // 关：只停止自动重算，保留当前红/绿/蓝增益不动。绝不复位到 1.0——
        // 那样会丢掉刚校准好的增益，画面立刻跳变(典型症状：复位后整帧偏绿，
        // 因为绿通道灵敏度天生高，1.0/1.0/1.0 并非中性)，之前采好的 HSI 阈值
        // 随之作废。保留增益 → 输出稳定 → 换光照只需重采一次，无需再碰白平衡。
        return GXSetEnum(hDevice_, GX_ENUM_BALANCE_WHITE_AUTO,
                         GX_BALANCE_WHITE_AUTO_OFF) == GX_STATUS_SUCCESS;
    } catch (const std::exception& e) {
        LOGE("HAL", "DahengCamera::setAutoWhiteBalance() threw: %s", e.what());
        return false;
    } catch (...) {
        return false;
    }
}

bool DahengCamera::setWhiteBalanceRatio(double ratio) {
    // 手动白平衡系数：先关自动，再对 红/蓝 通道设同一系数（绿=参考通道）。
    // GX_ENUM_BALANCE_RATIO_SELECTOR 选通道 + GX_FLOAT_BALANCE_RATIO 设值。
    if (hDevice_ == nullptr) return false;
    try {
        GXSetEnum(hDevice_, GX_ENUM_BALANCE_WHITE_AUTO, GX_BALANCE_WHITE_AUTO_OFF);
        bool ok = true;
        // 单次校准(ONCE)是红/绿/蓝三通道都会调增益，并非只调红蓝、绿固定=1；
        // 之前只复位红蓝导致"关了还偏色"（绿通道残留校准值未清）。
        for (int64_t sel : {static_cast<int64_t>(GX_BALANCE_RATIO_SELECTOR_RED),
                            static_cast<int64_t>(GX_BALANCE_RATIO_SELECTOR_GREEN),
                            static_cast<int64_t>(GX_BALANCE_RATIO_SELECTOR_BLUE)}) {
            if (GXSetEnum(hDevice_, GX_ENUM_BALANCE_RATIO_SELECTOR, sel)
                    != GX_STATUS_SUCCESS) ok = false;
            if (GXSetFloat(hDevice_, GX_FLOAT_BALANCE_RATIO, ratio)
                    != GX_STATUS_SUCCESS) ok = false;
        }
        return ok;
    } catch (const std::exception& e) {
        LOGE("HAL", "DahengCamera::setWhiteBalanceRatio() threw: %s", e.what());
        return false;
    } catch (...) {
        return false;
    }
}

} // namespace fira::hal
