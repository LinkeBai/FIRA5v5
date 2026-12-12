#pragma once
/// @file AIClient.hpp
/// @brief Claude Code 集成桥接 — 通过文件IO交互（不调用任何云 API）
/// @date 2026-07-08
///
/// 工作流：
///   1. 应用写入 .prompt.md 文件（含上下文 + 问题）
///   2. 用户在 Claude Code (DeepSeek 后端) 中粘贴 prompt，获取回复
///   3. 应用读取 .response.md 文件并应用结果

#include <string>

namespace fira::ai {

/// Write a prompt to be processed by Claude Code (DeepSeek backend).
/// @param promptFile   Path to write the prompt (e.g., "ai_prompts/optimize_params.prompt.md")
/// @param systemRole   System prompt / role definition
/// @param userMessage  The actual question or analysis request
/// @param contextData  Optional data to append (e.g., match stats, game state)
/// @returns true if the file was written successfully
bool writePromptFile(const std::string& promptFile,
                     const std::string& systemRole,
                     const std::string& userMessage,
                     const std::string& contextData = "");

/// Read a response file produced by Claude Code.
/// @param responseFile  Path to the response file (e.g., "ai_prompts/optimize_params.response.md")
/// @returns the full response text, or empty string on failure
std::string readResponseFile(const std::string& responseFile);

/// Create the prompts directory if it doesn't exist.
void ensurePromptDir(const std::string& dir = "ai_prompts");

} // namespace fira::ai
