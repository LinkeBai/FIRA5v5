#pragma once
/// @file CodeGenerator.hpp
/// @brief 策略代码生成器 — 从自然语言描述生成 C++17 策略代码
/// @date 2026-07-08
///
/// 用户描述需求 → 生成 .prompt.md → Claude Code 生成代码 → 保存到 src/strategy/generated/

#include <string>
#include <functional>

namespace fira::ai {

struct GeneratedCode {
    std::string filename;
    std::string code;
    std::string description;
    bool ok = false;
    std::string error;
};

class CodeGenerator {
public:
    CodeGenerator() = default;

    /// Generate a prompt file for Claude Code to write strategy code.
    /// @param outputPath  Where to write the .prompt.md
    /// @param description Natural language description of desired behavior
    /// @returns true if prompt was written
    bool generatePrompt(const std::string& outputPath,
                        const std::string& description);

    /// Parse generated code from Claude Code response file,
    /// write it to src/strategy/generated/.
    GeneratedCode parseResponse(const std::string& responsePath,
                                const std::string& outputDir = "src/strategy/generated/");

    const GeneratedCode& lastResult() const { return lastResult_; }

private:
    GeneratedCode lastResult_;
};

} // namespace fira::ai
