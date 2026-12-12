/// @file Log.cpp
/// @brief 统一日志系统实现 —— 单一 sink：stdout + 单个文件；std::mutex 线程安全。
/// @date 2026-07-12
#define _CRT_SECURE_NO_WARNINGS  // MSVC: localtime/vsnprintf 警告静音（下方仍用 localtime_s）
#include "core/Log.hpp"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <mutex>

namespace fira {

namespace {
std::mutex   g_mutex;
std::FILE*   g_file     = nullptr;
long         g_frame    = 0;
LogLevel     g_minLevel = LogLevel::DEBUG;
LogObserver  g_observer;  // 观察者回调（受 g_mutex 保护，锁外调用拷贝以防重入）

const char* levelName(LogLevel lv) {
    switch (lv) {
        case LogLevel::DEBUG: return "DEBUG";
        case LogLevel::INFO:  return "INFO ";
        case LogLevel::WARN:  return "WARN ";
        case LogLevel::ERROR: return "ERROR";
    }
    return "?????";
}

// 拆出本地时间 + 毫秒，跨平台安全（Windows localtime_s / POSIX localtime_r）。
void localNow(std::tm& out, int& millis) {
    auto now  = std::chrono::system_clock::now();
    auto secs = std::chrono::time_point_cast<std::chrono::seconds>(now);
    millis = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now - secs).count());
    std::time_t t = std::chrono::system_clock::to_time_t(now);
#if defined(_WIN32)
    localtime_s(&out, &t);
#else
    localtime_r(&t, &out);
#endif
}
} // namespace

void Log::init(const std::string& dir) {
    std::lock_guard<std::mutex> lk(g_mutex);
    if (g_file) return;  // 幂等：已初始化不重开

    std::error_code ec;
    std::filesystem::create_directories(dir, ec);

    std::tm tm{}; int ms = 0;
    localNow(tm, ms);
    char name[64];
    std::snprintf(name, sizeof(name), "fira_%04d%02d%02d_%02d%02d%02d.log",
                  tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                  tm.tm_hour, tm.tm_min, tm.tm_sec);
    std::filesystem::path path = std::filesystem::path(dir) / name;
    g_file = std::fopen(path.string().c_str(), "w");

    char banner[128];
    std::snprintf(banner, sizeof(banner),
                  "===== FIRA-5V5 log start %04d-%02d-%02d %02d:%02d:%02d =====",
                  tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                  tm.tm_hour, tm.tm_min, tm.tm_sec);
    std::fprintf(stdout, "%s -> %s\n", banner, path.string().c_str());
    std::fflush(stdout);
    if (g_file) {
        std::fprintf(g_file, "%s\n", banner);
        std::fflush(g_file);
    }
}

void Log::shutdown() {
    std::lock_guard<std::mutex> lk(g_mutex);
    if (g_file) {
        std::fprintf(g_file, "===== FIRA-5V5 log end =====\n");
        std::fclose(g_file);
        g_file = nullptr;
    }
}

void Log::setFrame(long frame)      { g_frame = frame; }
void Log::setMinLevel(LogLevel lv)  { g_minLevel = lv; }

void Log::setObserver(LogObserver obs) {
    std::lock_guard<std::mutex> lk(g_mutex);
    g_observer = std::move(obs);
}

void Log::write(LogLevel level, const char* tag, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    writev(level, tag, fmt, ap);
    va_end(ap);
}

void Log::writev(LogLevel level, const char* tag, const char* fmt, va_list ap) {
    if (static_cast<int>(level) < static_cast<int>(g_minLevel)) return;

    std::tm tm{}; int ms = 0;
    localNow(tm, ms);

    char msg[1024];
    std::vsnprintf(msg, sizeof(msg), fmt, ap);

    char line[1280];
    std::snprintf(line, sizeof(line), "%02d:%02d:%02d.%03d [%s] [%s] (%ld) %s\n",
                  tm.tm_hour, tm.tm_min, tm.tm_sec, ms,
                  levelName(level), tag ? tag : "-", g_frame, msg);

    LogObserver observerCopy;
    {
        std::lock_guard<std::mutex> lk(g_mutex);
        std::fputs(line, stdout);
        std::fflush(stdout);
        if (g_file) {
            std::fputs(line, g_file);
            std::fflush(g_file);
        }
        observerCopy = g_observer;  // 锁内取拷贝
    }
    // 锁外调用：即使回调里再打日志也不会死锁重入。
    if (observerCopy) observerCopy(level, tag ? tag : "-", msg);
}

} // namespace fira
