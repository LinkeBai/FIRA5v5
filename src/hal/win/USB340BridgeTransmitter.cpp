/// @file USB340BridgeTransmitter.cpp
/// @brief 32位桥接进程版 USB340 发射器实现，协议见 bridge/usb340_bridge_main.cpp
/// @date 2026-07-08
#include "USB340BridgeTransmitter.hpp"
#include "core/Log.hpp"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include <cstdio>

namespace fira::hal {

USB340BridgeTransmitter::USB340BridgeTransmitter(int frequency,
                                                 std::string bridgePath,
                                                 std::string dllPath)
    : bridgePath_(std::move(bridgePath)),
      dllPath_(std::move(dllPath)),
      frequency_(frequency) {}

USB340BridgeTransmitter::~USB340BridgeTransmitter() {
    if (connected_) {
        stop();
        writeLine("Q\n");   // 让桥接进程正常退出
    }
    terminate();
}

bool USB340BridgeTransmitter::init() {
    std::lock_guard<std::recursive_mutex> lock(ioMutex_);
#ifdef _WIN32
    if (connected_) return true;

    // ── 两条匿名管道：我方写→子进程stdin，子进程stdout→我方读 ──
    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE stdinRead = nullptr, stdinWrite = nullptr;
    HANDLE stdoutRead = nullptr, stdoutWrite = nullptr;
    if (!CreatePipe(&stdinRead, &stdinWrite, &sa, 0)) {
        LOGE("HAL", "USB340 init fail: CreatePipe(stdin) err=%lu", GetLastError());
        return false;
    }
    if (!CreatePipe(&stdoutRead, &stdoutWrite, &sa, 0)) {
        LOGE("HAL", "USB340 init fail: CreatePipe(stdout) err=%lu", GetLastError());
        CloseHandle(stdinRead); CloseHandle(stdinWrite);
        return false;
    }
    // 我方持有的两端不继承给子进程
    SetHandleInformation(stdinWrite, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(stdoutRead, HANDLE_FLAG_INHERIT, 0);

    // ── 启动 32 位桥接进程 ──
    char cmdline[512];
    std::snprintf(cmdline, sizeof(cmdline), "\"%s\" \"%s\" %d",
                  bridgePath_.c_str(), dllPath_.c_str(), frequency_);

    STARTUPINFOA si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdInput  = stdinRead;
    si.hStdOutput = stdoutWrite;
    si.hStdError  = GetStdHandle(STD_ERROR_HANDLE);

    PROCESS_INFORMATION pi{};
    BOOL ok = CreateProcessA(nullptr, cmdline, nullptr, nullptr,
                             TRUE /*继承句柄*/, CREATE_NO_WINDOW,
                             nullptr, nullptr, &si, &pi);
    // 子进程侧的两端句柄我方用不到了，无论成败都关掉
    CloseHandle(stdinRead);
    CloseHandle(stdoutWrite);
    if (!ok) {
        LOGE("HAL", "USB340 init fail: 启动桥接进程失败 '%s' (err=%lu, 检查 usb340_bridge.exe 是否在 exe 目录)",
             bridgePath_.c_str(), GetLastError());
        CloseHandle(stdinWrite);
        CloseHandle(stdoutRead);
        return false;   // 桥接 exe 不存在等
    }
    CloseHandle(pi.hThread);
    hProcess_    = pi.hProcess;
    hStdinWrite_ = stdinWrite;
    hStdoutRead_ = stdoutRead;

    // ── 等桥接进程报告初始化结果 ──
    // 桥接进程启动输出可能有诊断行（如 LOADED），循环读到 READY（成功）
    // 或 ERR（失败）为止；限 10 行防止对端行为异常时死等。
    bool ready = false;
    for (int i = 0; i < 10; ++i) {
        std::string line = readLine();
        if (line.rfind("READY", 0) == 0) { ready = true; break; }
        if (line.rfind("ERR", 0) == 0 || line.empty()) break;  // 空行=管道已断
    }
    if (!ready) {
        LOGE("HAL", "USB340 init fail: 桥接进程未报 READY (USB340HID61.dll 加载失败或发射器未插/被占用)");
        terminate();
        return false;   // DLL 加载失败或发射器没插
    }
    connected_ = true;
    LOGI("HAL", "USB340 init ok: 桥接就绪, 频率 %d MHz", frequency_);
    return true;
#else
    return false;
#endif
}

bool USB340BridgeTransmitter::isConnected() const {
    std::lock_guard<std::recursive_mutex> lock(ioMutex_);
#ifdef _WIN32
    if (!connected_ || hProcess_ == nullptr) return false;
    // 桥接进程若已退出（DLL崩溃等），视为断连
    return WaitForSingleObject(static_cast<HANDLE>(hProcess_), 0) == WAIT_TIMEOUT;
#else
    return false;
#endif
}

void USB340BridgeTransmitter::setFrequency(int freqMHz) {
    std::lock_guard<std::recursive_mutex> lock(ioMutex_);
    if (!connected_) { frequency_ = freqMHz; return; }
    char buf[32];
    std::snprintf(buf, sizeof(buf), "F %d\n", freqMHz);
    if (!writeLine(buf) || readLine() != "OK") {
        LOGE("HAL", "USB340 SetFre failed: requested %d MHz", freqMHz);
        connected_ = false;
        return;
    }
    if (!writeLine("G\n")) return;
    const std::string reply = readLine();
    int actual = 0;
    if (std::sscanf(reply.c_str(), "%d", &actual) != 1 || actual != freqMHz) {
        LOGE("HAL", "USB340 frequency readback mismatch: requested=%d reply=%s", freqMHz, reply.c_str());
        connected_ = false;
        return;
    }
    frequency_ = actual;
    LOGI("HAL", "USB340 frequency verified: %d MHz", actual);
}

int USB340BridgeTransmitter::getFrequency() const {
    std::lock_guard<std::recursive_mutex> lock(ioMutex_);
    // G 命令查询需要非 const 的管道往返；缓存值已在 setFrequency/init 时同步，
    // 直接返回缓存（桥接进程启动时用同一个值 SetFre 过）。
    return frequency_;
}

void USB340BridgeTransmitter::send(const WheelVelocity commands[5]) {
    std::lock_guard<std::recursive_mutex> lock(ioMutex_);
    if (!connected_) return;
    // 高频命令：协议约定无回执，避免每帧一次管道往返
    char buf[160];
    std::snprintf(buf, sizeof(buf), "S %d %d %d %d %d %d %d %d %d %d\n",
                  static_cast<int>(commands[0].left), static_cast<int>(commands[0].right),
                  static_cast<int>(commands[1].left), static_cast<int>(commands[1].right),
                  static_cast<int>(commands[2].left), static_cast<int>(commands[2].right),
                  static_cast<int>(commands[3].left), static_cast<int>(commands[3].right),
                  static_cast<int>(commands[4].left), static_cast<int>(commands[4].right));
    writeLine(buf);
}

void USB340BridgeTransmitter::stop() {
    std::lock_guard<std::recursive_mutex> lock(ioMutex_);
    if (!connected_) return;
    writeLine("X\n");
    readLine();   // 消费 OK
}

bool USB340BridgeTransmitter::writeLine(const std::string& line) {
#ifdef _WIN32
    if (hStdinWrite_ == nullptr) return false;
    DWORD written = 0;
    return WriteFile(static_cast<HANDLE>(hStdinWrite_), line.data(),
                     static_cast<DWORD>(line.size()), &written, nullptr) != 0;
#else
    (void)line;
    return false;
#endif
}

std::string USB340BridgeTransmitter::readLine() {
#ifdef _WIN32
    std::string out;
    char ch = 0;
    DWORD n = 0;
    while (hStdoutRead_ != nullptr &&
           ReadFile(static_cast<HANDLE>(hStdoutRead_), &ch, 1, &n, nullptr) && n == 1) {
        if (ch == '\n') break;
        if (ch != '\r') out.push_back(ch);
    }
    return out;
#else
    return {};
#endif
}

void USB340BridgeTransmitter::terminate() {
#ifdef _WIN32
    if (hStdinWrite_ != nullptr) {
        CloseHandle(static_cast<HANDLE>(hStdinWrite_));  // 关stdin，子进程fgets返回NULL自然退出
        hStdinWrite_ = nullptr;
    }
    if (hProcess_ != nullptr) {
        // 给它 500ms 正常退出，超时强杀
        if (WaitForSingleObject(static_cast<HANDLE>(hProcess_), 500) == WAIT_TIMEOUT) {
            TerminateProcess(static_cast<HANDLE>(hProcess_), 1);
        }
        CloseHandle(static_cast<HANDLE>(hProcess_));
        hProcess_ = nullptr;
    }
    if (hStdoutRead_ != nullptr) {
        CloseHandle(static_cast<HANDLE>(hStdoutRead_));
        hStdoutRead_ = nullptr;
    }
    connected_ = false;
#endif
}

} // namespace fira::hal
