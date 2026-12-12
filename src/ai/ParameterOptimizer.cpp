/// @file ParameterOptimizer.cpp
/// @brief 参数优化器 — 生成 prompt 文件供 Claude Code 分析比赛数据并建议参数调整
/// @date 2026-07-08
///
/// 工作流：加载比赛 JSONL → 生成分析 prompt → 用户喂给 Claude Code →
/// 解析回复中的参数建议 → 应用到配置文件。

#include "ParameterOptimizer.hpp"
#include "ai/AIClient.hpp"
#include <fstream>
#include <sstream>

namespace fira::ai {

// ═══════════════════════════════════════════════════════════════
//  系统 Prompt 模板
// ═══════════════════════════════════════════════════════════════

static const char* kSystemPrompt = R"(
You are a FIRA robot soccer strategy optimizer. Analyze match data
and suggest specific parameter adjustments.

Output in JSON:
```json
[{"parameter":"name","old":1.0,"new":1.5,"reason":"short explanation"}]
```

Available parameters:
- motion.kp_angle:        PD angle P gain (1.0-5.0)
- motion.kd_angle:        PD angle D gain (0.01-0.5)
- motion.kp_position:     PD position P gain (0.5-3.0)
- motion.kd_position:     PD position D gain (0.01-0.2)
- motion.max_speed:       Max speed cm/s (20-80)
- strategy.defensive_line: Defensive X position (10-60)
- strategy.pressing_dist:  Press trigger distance (20-80)
- shooting.approach_speed: Shot approach speed (20-60)
- goalkeeper.aggressiveness: GK charge threshold (20-60)

Focus on: )";

// ═══════════════════════════════════════════════════════════════
//  数据加载与 Prompt 生成
// ═══════════════════════════════════════════════════════════════

bool ParameterOptimizer::loadMatchData(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) return false;
    std::ostringstream buf;
    buf << f.rdbuf();
    matchData_ = buf.str();
    // 帧计数启发式：行首为 '{' 的行为一帧 JSON 记录的起始行
    // 注意：matchData_[i+1] 检查避免越界（最后一字符为 '\n' 时不会越界，
    // 最后一行无尾随 '\n' 时也不会越界因为 i+1 == size() 时短路退出）
    totalFrames_ = 0;
    for (size_t i = 0; i + 1 < matchData_.size(); ++i)
        if (matchData_[i] == '\n' && matchData_[i+1] == '{') totalFrames_++;
    return true;
}

bool ParameterOptimizer::generatePrompt(const std::string& outputPath,
                                         const std::string& focusArea) {
    std::ostringstream task;
    task << kSystemPrompt << focusArea << ".\n\n";
    task << "Match data (" << totalFrames_ << " frames):\n\n";

    // 大文件截断策略：4000 字符阈值 — 过大上下文会超出 LLM 处理窗口
    // 头尾各取 1500 字符意在保留开场和最近的帧，中间省略的通常
    // 是稳态跑位数据，对参数优化意义不大
    if (matchData_.size() > 4000) {
        task << "(first 1500 chars)\n" << matchData_.substr(0, 1500)
             << "\n...\n(last 1500 chars)\n"
             << matchData_.substr(matchData_.size() - 1500);
    } else {
        task << matchData_;
    }

    task << "\n\nSuggest up to 5 parameter changes to improve " << focusArea << ".";
    return writePromptFile(outputPath, kSystemPrompt, task.str());
}

// ═══════════════════════════════════════════════════════════════
//  响应解析与应用
// ═══════════════════════════════════════════════════════════════

std::vector<ParamSuggestion> ParameterOptimizer::parseResponse(
    const std::string& responsePath) {

    std::string resp = readResponseFile(responsePath);
    std::vector<ParamSuggestion> result;
    if (resp.empty()) return result;

    // 提取 JSON 块：优先查找 markdown code fence (```json...```)
    // 找不到则退化为整段响应文本作为 JSON
    auto js = resp.find("```json");
    auto je = resp.find("```", (js != std::string::npos) ? js + 7 : 0);
    std::string json = (js != std::string::npos)
        ? resp.substr(js + 7, je - js - 7) : resp;

    // 手工 JSON 解析：逐对象提取 parameter / old / new / reason 四字段
    // 刻意不引入 json 库 — 避免为 40 行功能引入整个第三方解析器
    size_t pos = 0;
    while (true) {
        auto p = json.find("\"parameter\"", pos);
        if (p == std::string::npos) break;

        ParamSuggestion s;

        // "parameter": "name" → 提取引号内容
        auto q1 = json.find('"', p + 12) + 1;
        auto q2 = json.find('"', q1);
        s.parameter = json.substr(q1, q2 - q1);

        // "old": number → stod 自动处理整数/浮点/科学计数法
        auto o = json.find(":", json.find("\"old\"", q2)) + 1;
        s.oldValue = std::stod(json.substr(o));

        auto n = json.find(":", json.find("\"new\"", o)) + 1;
        s.newValue = std::stod(json.substr(n));

        // "reason": "text"
        auto r1 = json.find('"', json.find("\"reason\"", n)) + 1;
        auto r2 = json.find('"', r1);
        s.reason = json.substr(r1, r2 - r1);

        result.push_back(s);
        pos = r2 + 1;  // 从 reason 结束位置继续搜索下一组
    }
    return result;
}

bool ParameterOptimizer::applySuggestions(
    const std::vector<ParamSuggestion>& suggestions,
    const std::string& configPath) {

    // 将参数建议写入 JSON 配置文件 — 带尾注释的可读格式
    std::ofstream f(configPath);
    if (!f.is_open()) return false;
    f << "{\n";
    for (size_t i = 0; i < suggestions.size(); ++i) {
        f << "  \"" << suggestions[i].parameter << "\": "
          << suggestions[i].newValue;
        if (i + 1 < suggestions.size()) f << ",";
        f << "  // " << suggestions[i].reason << "\n";  // 行尾注释说明调整原因
    }
    f << "}\n";
    return true;
}

std::string ParameterOptimizer::quickPrompt(const std::string& focusArea) {
    std::ostringstream task;
    task << kSystemPrompt << focusArea << ".\n\n"
         << "Match data (" << totalFrames_ << " frames available).\n"
         << "Suggest up to 5 parameter changes for: " << focusArea;
    return task.str();
}

} // namespace fira::ai
