#pragma once
/// @file USB340BridgeTransmitter.hpp
/// @brief 经 32 位桥接进程驱动 USB340 发射器 — ITransmitter 的 x64 可用实现
/// @date 2026-07-08
///
/// USB340Transmitter（直接 LoadLibrary 版）在 x64 进程里加载不了 32 位的
/// USB340HID61.dll。本实现改为启动 32 位子进程 usb340_bridge.exe（见
/// bridge/ 子目录），通过匿名管道把轮速命令写给它的 stdin，由它调用 DLL。
/// 主程序保持 x64（OpenCV/Qt 依赖不受影响），真实发射器照常可用。
///
/// 部署要求：usb340_bridge.exe（32位构建，见 bridge/CMakeLists.txt 头部
/// 说明）和 USB340HID61.dll 放在主程序 exe 同目录（或指定路径）。
///
/// ⚠ 只做了无硬件冒烟验证（桥接进程能启动、无设备时 init() 优雅返回
///   false、命令协议收发正常）；发射器实体在场时的端到端联调没做过。

#include "hal/Interfaces.hpp"
#include <string>
#include <mutex>

namespace fira::hal {

class USB340BridgeTransmitter : public ITransmitter {
public:
    /// @param frequency  发射频率 MHz（老版本 418=蓝方, 402=黄方）
    /// @param bridgePath 32位桥接进程路径
    /// @param dllPath    传给桥接进程的 DLL 路径
    explicit USB340BridgeTransmitter(int frequency = 418,
                                     std::string bridgePath = "usb340_bridge.exe",
                                     std::string dllPath = "USB340HID61.dll");
    ~USB340BridgeTransmitter() override;

    bool init() override;
    bool isConnected() const override;
    void setFrequency(int freqMHz) override;
    int  getFrequency() const override;
    void send(const WheelVelocity commands[5]) override;
    void stop() override;

private:
    bool writeLine(const std::string& line);
    std::string readLine();   ///< 读桥接进程的一行回执（阻塞）
    void terminate();

    mutable std::recursive_mutex ioMutex_;
    std::string bridgePath_;
    std::string dllPath_;
    int frequency_ = 418;
    bool connected_ = false;

    // Win32 句柄，用 void* 避免头文件引入 windows.h
    void* hProcess_ = nullptr;
    void* hStdinWrite_ = nullptr;
    void* hStdoutRead_ = nullptr;
};

} // namespace fira::hal
