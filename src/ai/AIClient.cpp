/// @file AIClient.cpp
/// @brief Claude Code 集成桥接 — 通过文件IO与 Claude Code (DeepSeek) 交互
/// @date 2026-07-08
///
/// 本模块不调用任何云 API。工作流：
///   1. 应用写入 .prompt.md 文件（含上下文 + 问题）
///   2. 用户在 Claude Code 中粘贴 prompt，获取回复
///   3. 应用读取 .response.md 文件并解析结果

#include "AIClient.hpp"
#include <fstream>
#include <sstream>
#include <filesystem>

namespace fira::ai {

// ═══════════════════════════════════════════════════════════════
//  Prompt 文件写入
// ═══════════════════════════════════════════════════════════════

bool writePromptFile(const std::string& path,
                     const std::string& system,
                     const std::string& message,
                     const std::string& context) {
    // 自动创建父目录（跨平台，无异常）
    std::error_code ec;
    auto dir = std::filesystem::path(path).parent_path();
    if (!dir.empty()) std::filesystem::create_directories(dir, ec);

    // 写入 Markdown 格式的 prompt 文件
    std::ofstream f(path);
    if (!f.is_open()) return false;

    // 分段结构：SYSTEM → TASK → CONTEXT DATA（可选）→ INSTRUCTIONS
    f << "# SYSTEM\n" << system << "\n\n"
      << "# TASK\n" << message << "\n\n";
    if (!context.empty()) {
        f << "# CONTEXT DATA\n```\n" << context << "\n```\n\n";
    }
    // 响应文件命名约定：<basename>.response.md — 解析端按此规则查找
    f << "# INSTRUCTIONS\n"
      << "Copy this prompt into Claude Code. Save the response to: "
      << std::filesystem::path(path).stem().string() << ".response.md\n";
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  响应文件读取
// ═══════════════════════════════════════════════════════════════

std::string readResponseFile(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) return "";
    // rdbuf() 一次性全读：适合 KB 级响应文件，避免逐行拼接开销
    std::ostringstream buf;
    buf << f.rdbuf();
    return buf.str();
}

void ensurePromptDir(const std::string& dir) {
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
}

} // namespace fira::ai
