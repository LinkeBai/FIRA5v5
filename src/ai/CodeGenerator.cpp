/// @file CodeGenerator.cpp
/// @brief 策略代码生成器 — 通过 Claude Code 从自然语言描述生成 C++17 策略代码
/// @date 2026-07-08
///
/// 工作流：用户描述需求 → 生成 prompt 文件 → Claude Code 生成代码 →
/// 解析回复 → 代码写入 src/strategy/generated/。

#include "CodeGenerator.hpp"
#include "ai/AIClient.hpp"
#include <fstream>
#include <filesystem>

namespace fira::ai {

// ═══════════════════════════════════════════════════════════════
//  代码生成 Prompt 模板
// ═══════════════════════════════════════════════════════════════

static const char* kGenPrompt = R"(
You are a FIRA robot soccer strategy engineer. Generate clean C++17 code
for the FIRA-5V5 strategy engine.

Requirements:
1. Namespace `fira::strategy`
2. Function signature: void fn(const Pose2D& robot, Vec2 ball, ..., WheelVelocity& out)
3. Types from `core/Types.hpp`: Vec2, Pose2D, WheelVelocity, FieldHalf
4. Motion primitives from `strategy/MotionControl.hpp`:
   toPositionPD(), turnToAnglePD(), moveOnAngle(), driveCircle(), turn(), moveToPoint()
5. Field constants: wallleft=0, wallright=220, walltop=180, CENTER_X=110, CENTER_Y=90,
   GOAL_UP_LINE=125, GOAL_DN_LINE=55

Output:
```cpp
// filename: my_strategy.hpp
// description: one-line summary
// ... C++ code ...
```

Generate code for:
)";

// ═══════════════════════════════════════════════════════════════
//  Prompt 生成与响应解析
// ═══════════════════════════════════════════════════════════════

bool CodeGenerator::generatePrompt(const std::string& outputPath,
                                    const std::string& description) {
    return writePromptFile(outputPath, kGenPrompt, description);
}

GeneratedCode CodeGenerator::parseResponse(const std::string& path,
                                            const std::string& outputDir) {
    GeneratedCode gc;
    std::string resp = readResponseFile(path);
    if (resp.empty()) {
        gc.ok = false; gc.error = "No response file found"; return gc;
    }
    gc.ok = true;

    // ── 三阶段解析 ──
    // 阶段 1: 提取文件名 — "filename: xxx.hpp" 标记（由 kGenPrompt 要求输出）
    auto fn = resp.find("filename:");
    if (fn != std::string::npos) {
        auto e = resp.find('\n', fn);
        // "filename: " = 10 字符前缀
        gc.filename = resp.substr(fn + 10, e - fn - 10);
        // 修剪首尾空白（LLM 可能输出多余空格/换行）
        while (!gc.filename.empty() && std::isspace(gc.filename.front()))
            gc.filename.erase(0,1);
        while (!gc.filename.empty() && std::isspace(gc.filename.back()))
            gc.filename.pop_back();
    } else {
        gc.filename = "generated_strategy.hpp";  // 默认文件名
    }

    // 阶段 2: 提取描述 — "description: one-line summary"
    auto desc = resp.find("description:");
    if (desc != std::string::npos) {
        auto e = resp.find('\n', desc);
        // "description: " = 13 字符前缀
        gc.description = resp.substr(desc + 13, e - desc - 13);
    }

    // 阶段 3: 提取代码块 — markdown fence ```cpp...```
    // 找不到 fence 时退化为整段响应（假设模型输出了纯代码）
    auto cs = resp.find("```cpp");
    auto ce = resp.find("```", (cs != std::string::npos) ? cs + 6 : 0);
    if (cs != std::string::npos && ce != std::string::npos)
        gc.code = resp.substr(cs + 6, ce - cs - 6);  // 跳过 "```cpp\n"
    else
        gc.code = resp;

    // 写入生成文件 — 自动创建目录 + 标注来源（方便人类审查后集成）
    std::error_code ec;
    std::filesystem::create_directories(outputDir, ec);
    std::string filePath = outputDir + "/" + gc.filename;
    std::ofstream f(filePath);
    if (f.is_open()) {
        f << "// Auto-generated via Claude Code (DeepSeek backend)\n"
          << "// Description: " << gc.description << "\n"
          << "// Review before integration.\n\n"
          << gc.code << "\n";
    }

    lastResult_ = gc;
    return gc;
}

} // namespace fira::ai
