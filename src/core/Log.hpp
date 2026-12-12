#pragma once
/// @file Log.hpp
/// @brief 极简统一日志系统 — 各模块带 tag 汇入同一大日志文件（core 层，纯 STL，
///        不依赖 Qt/OpenCV）。真机验证时直接看一个文件即可定位哪个模块出错。
/// @date 2026-07-12
///
/// 用法：
///   fira::Log::init();                 // 启动一次，生成 logs/fira_YYYYMMDD_HHMMSS.log
///   LOGI("HAL", "USB340 init ok");
///   LOGD("STRATEGY", "car%d role=%d", car, role);
///   fira::Log::setFrame(frameCount);   // 每帧设置帧号，日志自动带上
///   fira::Log::shutdown();
///
/// 每条自动前缀：HH:MM:SS.mmm [级别] [tag] (帧号) 消息

#include <string>
#include <cstdarg>
#include <functional>

// <windows.h>（经 GxIAPI.h 间接引入）把 ERROR 定义成宏，会污染下面的枚举名。
// 若已被定义先撤销，保证枚举定义正确。
#ifdef ERROR
#undef ERROR
#endif

namespace fira {

enum class LogLevel { DEBUG, INFO, WARN, ERROR };

/// 日志观察者回调：每条日志格式化后触发（在打日志的线程里调用，可能非 GUI 线程）。
/// msg 为消息正文（不含时间戳前缀）。回调内**切勿**再打日志（会重入）。
using LogObserver = std::function<void(LogLevel level, const char* tag, const char* msg)>;

// 供宏体使用的别名常量：宏在调用点展开，而调用点可能已 #include <windows.h>
// （ERROR 变回宏）。宏体用这些不含 ERROR 字样的别名，避免被文本替换破坏。
namespace loglevel {
inline constexpr LogLevel Debug = LogLevel::DEBUG;
inline constexpr LogLevel Info  = LogLevel::INFO;
inline constexpr LogLevel Warn  = LogLevel::WARN;
inline constexpr LogLevel Err   = LogLevel::ERROR;
} // namespace loglevel

class Log {
public:
    /// 创建目录、按启动时刻打开新日志文件、写启动横幅。可重复调用（幂等）。
    static void init(const std::string& dir = "logs");
    /// 关闭文件。
    static void shutdown();
    /// 设置当前帧号（宏输出时带上；未设为 0）。
    static void setFrame(long frame);
    /// 低于此级别的丢弃（默认 DEBUG 全开；真机可设 INFO）。
    static void setMinLevel(LogLevel level);
    /// printf 风格写一条（同时写 stdout + 文件）。宏 LOGx 最终调此。
    static void write(LogLevel level, const char* tag, const char* fmt, ...);
    /// va_list 版本，供已有 va_list 的调用点（如 VisionEngine dlog）复用。
    static void writev(LogLevel level, const char* tag, const char* fmt, va_list ap);
    /// 设置日志观察者（只保留一个；传 nullptr 反注册）。线程安全。
    /// 用于 UI 诊断面板实时接收日志；回调在打日志的线程触发。
    static void setObserver(LogObserver obs);
};

} // namespace fira

// 第一个参数是模块 tag 字符串，如 "VISION"/"STRATEGY"/"HAL"/"AI"/"UI"
#define LOGD(tag, ...) ::fira::Log::write(::fira::loglevel::Debug, tag, __VA_ARGS__)
#define LOGI(tag, ...) ::fira::Log::write(::fira::loglevel::Info,  tag, __VA_ARGS__)
#define LOGW(tag, ...) ::fira::Log::write(::fira::loglevel::Warn,  tag, __VA_ARGS__)
#define LOGE(tag, ...) ::fira::Log::write(::fira::loglevel::Err,   tag, __VA_ARGS__)
