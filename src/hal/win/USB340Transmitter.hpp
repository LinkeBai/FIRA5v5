#pragma once
/// @file USB340Transmitter.hpp
/// @brief USB340 无线发射器驱动 — ITransmitter 的 Windows 实现
/// @date 2026-07-08
///
/// 移植自老版本的发射流程（逐行核对）：
///   FIRADlg.cpp OnInitDialog() line 366-368 — InitUSB340() + SetFre(418,0)
///   FIRADlg.cpp 处理循环      line 3942-3948 — BuildCarSpeed(1..5) + SendAll(11)
///   接口定义来自 FIRA/USB340HID61_DEF.h（随老项目分发的 DLL 导出表）
///
/// 实现方式：运行时 LoadLibrary("USB340HID61.dll") + GetProcAddress，
/// 不做静态链接——这样编译不需要 .lib，DLL 缺失时 init() 优雅地返回
/// false（回落到 SimTransmitter 由上层决定）。
///
/// ⚠ 重要限制：老项目自带的 USB340HID61.dll 是 32 位 (PE32/i386)。
///   64 位进程无法加载 32 位 DLL——如果新版按 x64 构建（当前默认），
///   init() 会因 LoadLibrary 失败返回 false。要用真实发射器，需要
///   ① 把新版改为 Win32(x86) 构建，或 ② 向厂商索取 64 位版 DLL。
///   这是硬件厂商 DLL 的限制，代码层面无法绕过。
///
/// ⚠ 本驱动只做了编译验证，没有实体发射器/机器人可联调。

#include "hal/Interfaces.hpp"

namespace fira::hal {

class USB340Transmitter : public ITransmitter {
public:
    /// @param frequency 发射频率 MHz。老版本 line 368: 418=蓝方, 402=黄方。
    /// @param dllPath   DLL 路径，默认在可执行文件目录/PATH 中找。
    explicit USB340Transmitter(int frequency = 418,
                               const char* dllPath = "USB340HID61.dll");
    ~USB340Transmitter() override;

    bool init() override;
    bool isConnected() const override;
    void setFrequency(int freqMHz) override;
    int  getFrequency() const override;
    void send(const WheelVelocity commands[5]) override;
    void stop() override;

private:
    // DLL 导出函数指针（签名照抄 USB340HID61_DEF.h，BYTE=unsigned char）
    using FnInitUSB340   = bool (*)();
    using FnCheckIfExist = bool (*)();
    using FnGetFre       = int  (*)();
    using FnSetFre       = bool (*)(int fre, bool op);
    using FnBuildCarSpeed = bool (*)(unsigned char carNum, int left, int right);
    using FnSendAll      = bool (*)(int num);

    void* hDll_ = nullptr;   // HMODULE，用 void* 避免头文件引入 windows.h
    FnInitUSB340    fnInit_ = nullptr;
    FnCheckIfExist  fnCheckIfExist_ = nullptr;
    FnGetFre        fnGetFre_ = nullptr;
    FnSetFre        fnSetFre_ = nullptr;
    FnBuildCarSpeed fnBuildCarSpeed_ = nullptr;
    FnSendAll       fnSendAll_ = nullptr;

    const char* dllPath_;
    int frequency_ = 418;
    bool connected_ = false;
};

} // namespace fira::hal
