/// @file USB340Transmitter.cpp
/// @brief USB340 无线发射器实现（运行时加载 DLL），来源行号见 .hpp
/// @date 2026-07-08
#include "USB340Transmitter.hpp"
#include "core/Log.hpp"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace fira::hal {

USB340Transmitter::USB340Transmitter(int frequency, const char* dllPath)
    : dllPath_(dllPath), frequency_(frequency) {}

USB340Transmitter::~USB340Transmitter() {
#ifdef _WIN32
    if (connected_) stop();
    if (hDll_ != nullptr) {
        ::FreeLibrary(static_cast<HMODULE>(hDll_));
        hDll_ = nullptr;
    }
#endif
}

bool USB340Transmitter::init() {
#ifdef _WIN32
    if (connected_) return true;

    hDll_ = ::LoadLibraryA(dllPath_);
    if (hDll_ == nullptr) {  // DLL 缺失，或 32/64 位不匹配（见 .hpp 注释）
        LOGE("HAL", "USB340 init fail: LoadLibrary('%s') failed (err=%lu)",
             dllPath_, static_cast<unsigned long>(::GetLastError()));
        return false;
    }

    auto* mod = static_cast<HMODULE>(hDll_);
    // DLL 用 C++ 编译且头文件没加 extern "C"，导出的是 MSVC 修饰名
    // （dumpbin /exports 实测）。先按修饰名找，找不到回落纯名。
    auto findFn = [mod](const char* decorated, const char* plain) -> FARPROC {
        FARPROC p = ::GetProcAddress(mod, decorated);
        return p != nullptr ? p : ::GetProcAddress(mod, plain);
    };
    fnInit_          = reinterpret_cast<FnInitUSB340>(findFn("?InitUSB340@@YA_NXZ", "InitUSB340"));
    fnCheckIfExist_  = reinterpret_cast<FnCheckIfExist>(findFn("?CheckIfExist@@YA_NXZ", "CheckIfExist"));
    fnGetFre_        = reinterpret_cast<FnGetFre>(findFn("?GetFre@@YAHXZ", "GetFre"));
    fnSetFre_        = reinterpret_cast<FnSetFre>(findFn("?SetFre@@YA_NH_N@Z", "SetFre"));
    fnBuildCarSpeed_ = reinterpret_cast<FnBuildCarSpeed>(findFn("?BuildCarSpeed@@YA_NEHH@Z", "BuildCarSpeed"));
    fnSendAll_       = reinterpret_cast<FnSendAll>(findFn("?SendAll@@YA_NH@Z", "SendAll"));
    if (!fnInit_ || !fnBuildCarSpeed_ || !fnSendAll_) {
        LOGE("HAL", "USB340 init fail: required export not found "
                    "(Init=%p BuildCarSpeed=%p SendAll=%p)",
             (void*)fnInit_, (void*)fnBuildCarSpeed_, (void*)fnSendAll_);
        ::FreeLibrary(mod);
        hDll_ = nullptr;
        return false;
    }

    // 原 OnInitDialog() line 366-368: InitUSB340() + SetFre(418, 0)
    // （op=0：只改频率不写 ROM，老版本注释"频率修改建议使用op=0"）
    if (!fnInit_()) {
        LOGE("HAL", "USB340 init fail: InitUSB340() returned false");
        return false;
    }
    if (fnSetFre_ != nullptr) fnSetFre_(frequency_, false);

    connected_ = true;
    LOGI("HAL", "USB340 init ok (freq=%d)", frequency_);
    return true;
#else
    LOGE("HAL", "USB340 init fail: not a Windows platform");
    return false;  // 非 Windows 平台无此硬件驱动
#endif
}

bool USB340Transmitter::isConnected() const {
    if (!connected_) return false;
    // DLL 提供 CheckIfExist() 实时查询设备在位状态
    if (fnCheckIfExist_ != nullptr) return fnCheckIfExist_();
    return true;
}

void USB340Transmitter::setFrequency(int freqMHz) {
    frequency_ = freqMHz;
    if (connected_ && fnSetFre_ != nullptr) fnSetFre_(freqMHz, false);
}

int USB340Transmitter::getFrequency() const {
    if (connected_ && fnGetFre_ != nullptr) return fnGetFre_();
    return frequency_;
}

void USB340Transmitter::send(const WheelVelocity commands[5]) {
    // 原处理循环 line 3942-3948：逐车 BuildCarSpeed(1..5) 后 SendAll(11)。
    // SendAll 的参数 11 是老版本的字面值（DLL 文档说 num 为总车数 1-11，
    // 5v5 比赛只用 1-5 号车，但老版本一直传 11），原样保留。
    if (!connected_) return;
    for (int i = 0; i < 5; ++i) {
        fnBuildCarSpeed_(static_cast<unsigned char>(i + 1),
                         static_cast<int>(commands[i].left),
                         static_cast<int>(commands[i].right));
    }
    // 节流：SendAll 每帧调用，失败时避免刷屏——每 50 次失败打一条。
    if (!fnSendAll_(11)) {
        static long failCount = 0;
        if (failCount++ % 50 == 0)
            LOGW("HAL", "USB340 SendAll failed (x%ld)", failCount);
    }
}

void USB340Transmitter::stop() {
    // 老版本没有独立的停止函数；按 DLL 文档语义实现（非移植）：
    // BuildCarSpeed(0,...) 的 CarNum=0 表示"全部车装载相同速度"。
    if (!connected_) return;
    fnBuildCarSpeed_(0, 0, 0);
    fnSendAll_(11);
}

} // namespace fira::hal
