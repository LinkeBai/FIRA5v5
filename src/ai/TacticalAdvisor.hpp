#pragma once
/// @file TacticalAdvisor.hpp
/// @brief 战术顾问 — 序列化比赛状态生成战术建议 prompt，供 Claude Code 分析
/// @date 2026-07-08
///
/// 序列化比赛状态 → 写入 .prompt.md → Claude Code 分析 → 解析 .response.md

#include <string>
#include <functional>
#include "core/Types.hpp"

namespace fira::ai {

struct TacticalAdvice {
    std::string type;              // "formation", "role_swap", "position", "set_piece"
    std::string description;       // human-readable advice
    int formationNumber = -1;
    int swapRobotA = -1;
    int swapRobotB = -1;
};

class TacticalAdvisor {
public:
    TacticalAdvisor() = default;

    /// Serialize current game state to a string (for prompt context).
    std::string serializeState(const VisionResult& v) const;

    /// Generate a tactical advice prompt file for Claude Code.
    /// @param outputPath  Where to write the .prompt.md
    /// @param state       Current game state
    /// @returns true if prompt was written
    bool generatePrompt(const std::string& outputPath,
                        const VisionResult& state);

    /// Parse tactical advice from Claude Code response file.
    TacticalAdvice parseResponse(const std::string& responsePath);

    /// Quick tactical question — returns the prompt text directly.
    std::string quickPrompt(const VisionResult& state);

    const TacticalAdvice& lastAdvice() const { return lastAdvice_; }

private:
    TacticalAdvice lastAdvice_;
};

} // namespace fira::ai
