#pragma once
/// @file ParameterOptimizer.hpp
/// @brief 参数优化器 — 生成 prompt 文件供 Claude Code 分析比赛数据并建议参数调整
/// @date 2026-07-08
///
/// 不调用任何云 API。生成 .prompt.md → 用户喂给 Claude Code → 解析 .response.md。

#include <string>
#include <vector>
#include "core/Types.hpp"

namespace fira::ai {

struct ParamSuggestion {
    std::string parameter;
    double      oldValue = 0.0;
    double      newValue = 0.0;
    std::string reason;
};

class ParameterOptimizer {
public:
    ParameterOptimizer() = default;

    /// Load match data from a JSONL file.
    bool loadMatchData(const std::string& jsonlPath);

    /// Generate a prompt file for Claude Code analysis.
    /// @param outputPath  Where to write the .prompt.md file
    /// @param focusArea   "shooting", "defense", "movement", or "all"
    /// @returns true if prompt was written
    bool generatePrompt(const std::string& outputPath,
                        const std::string& focusArea = "all");

    /// Parse suggestions from a Claude Code response file.
    std::vector<ParamSuggestion> parseResponse(const std::string& responsePath);

    /// Apply the suggested parameters to a config file.
    bool applySuggestions(const std::vector<ParamSuggestion>& suggestions,
                          const std::string& configPath);

    /// Quick helper: generate prompt + print instructions.
    std::string quickPrompt(const std::string& focusArea = "all");

    int totalFrames() const { return totalFrames_; }

private:
    std::string matchData_;
    int        totalFrames_ = 0;
};

} // namespace fira::ai
