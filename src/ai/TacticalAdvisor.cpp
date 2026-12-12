/// @file TacticalAdvisor.cpp
/// @brief 战术顾问 — 序列化比赛状态生成战术建议 prompt，供 Claude Code 分析
/// @date 2026-07-08
///
/// 工作流：序列化比赛状态 → 生成分析 prompt → 用户喂给 Claude Code →
/// 解析回复中的战术建议（阵型切换/角色交换/站位调整/定位球）。

#include "TacticalAdvisor.hpp"
#include "ai/AIClient.hpp"
#include <sstream>

namespace fira::ai {

// ═══════════════════════════════════════════════════════════════
//  教练 Prompt 模板
// ═══════════════════════════════════════════════════════════════

static const char* kCoachPrompt =
"You are a FIRA 5v5 robot soccer coach analyzing the current game state.\n"
"Suggest ONE tactical action that would improve our team's position.\n\n"
"Output:\n"
"```json\n"
"{\"type\":\"formation\"|\"role_swap\"|\"position\"|\"set_piece\",\n"
" \"description\":\"what to do (1 sentence)\",\n"
" \"formationNumber\":N, \"swapRobotA\":N, \"swapRobotB\":N}\n"
"```\n\n"
"Current state:\n";

// ═══════════════════════════════════════════════════════════════
//  状态序列化与 Prompt 生成
// ═══════════════════════════════════════════════════════════════

std::string TacticalAdvisor::serializeState(const VisionResult& v) const {
    // 将 VisionResult 转换为人类可读的文本描述，供 LLM 分析
    std::ostringstream s;
    s << "Ball: (" << v.ball.x << "," << v.ball.y
      << ") visible=" << (v.ballVisible ? "yes" : "no") << "\n";
    // 我方机器人：R<ID+1> @ (x,y) θ=<朝向> — ID+1 映射到 1-5 的直观编号
    s << "Our robots (" << v.numOurRobots << "):\n";
    for (int i = 0; i < v.numOurRobots; ++i)
        s << "  R" << (v.robotIDs[i]+1) << " @ ("
          << v.ourRobots[i].x << "," << v.ourRobots[i].y
          << ") θ=" << v.ourRobots[i].theta << "\n";
    s << "Opponents (" << v.numOpponents << "):\n";
    // 对方机器人无 ID（视觉无法区分），仅输出位置
    for (int i = 0; i < v.numOpponents; ++i)
        s << "  @" << v.opponents[i].x << "," << v.opponents[i].y << "\n";
    return s.str();
}

bool TacticalAdvisor::generatePrompt(const std::string& outputPath,
                                      const VisionResult& state) {
    std::string context = serializeState(state);
    return writePromptFile(outputPath, kCoachPrompt,
                           "Suggest a tactical action based on this state.",
                           context);
}

// ═══════════════════════════════════════════════════════════════
//  响应解析
// ═══════════════════════════════════════════════════════════════

TacticalAdvice TacticalAdvisor::parseResponse(const std::string& path) {
    TacticalAdvice a;
    std::string resp = readResponseFile(path);
    if (resp.empty()) return a;
    // description 兜底 = 整段响应文本（如果 JSON 解析失败，至少保留原始建议）
    a.description = resp;

    // 提取 JSON 块
    auto js = resp.find("```json");
    auto je = resp.find("```", (js != std::string::npos) ? js + 7 : 0);
    std::string json = (js != std::string::npos)
        ? resp.substr(js + 7, je - js - 7) : resp;

    // 通用 JSON 字符串提取器: 从 "key": "value" 中提取 value
    // 仅支持字符串值（formationNumber/swapRobotA/swapRobotB 先提取为字符串再 stoi）
    auto get = [&](const std::string& k) -> std::string {
        auto p = json.find("\"" + k + "\"");
        if (p == std::string::npos) return "";
        p = json.find('"', p + k.size() + 2) + 1;  // 跳过 ": " 和开场引号
        auto e = json.find('"', p);
        return json.substr(p, e - p);
    };

    a.type = get("type");
    a.description = get("description");
    if (a.description.empty()) a.description = resp;  // JSON 无描述时退化为全文
    // 数字字段: 先提取字符串再 stoi（空字符串不调用 stoi，避免异常）
    auto fn = get("formationNumber");
    if (!fn.empty()) a.formationNumber = std::stoi(fn);
    auto sa = get("swapRobotA");
    if (!sa.empty()) a.swapRobotA = std::stoi(sa);
    auto sb = get("swapRobotB");
    if (!sb.empty()) a.swapRobotB = std::stoi(sb);

    lastAdvice_ = a;
    return a;
}

std::string TacticalAdvisor::quickPrompt(const VisionResult& state) {
    return std::string(kCoachPrompt) + "\n" + serializeState(state)
           + "\n\nSuggest one tactical action.";
}

} // namespace fira::ai
