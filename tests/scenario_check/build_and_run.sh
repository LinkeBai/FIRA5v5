#!/usr/bin/env bash
# 策略场景检查器 — 构建 + 运行（完整 StrategyEngine::step 决策链）
# 编译 src/strategy/*.cpp（含 StrategyEngine.cpp）+ src/core/{Geometry,Log}.cpp。
set -u
cd "$(dirname "$0")/../.." || exit 2   # 到仓库根 (…/FIRA-5V5)

OUT=tests/scenario_check/scenario_check.exe
LOG=tests/scenario_check/scenario_check.log

# 策略层全部 .cpp（这次 *包含* StrategyEngine.cpp）+ core 依赖
SRCS=$(ls src/strategy/*.cpp)
SRCS="$SRCS src/core/Geometry.cpp src/core/Log.cpp tests/scenario_check/scenario_check.cpp"

echo "== compiling =="
g++ -std=c++17 -O0 -g -Wall -Isrc $SRCS -o "$OUT" 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "BUILD FAILED (rc=$rc)"; exit $rc; fi
echo "== running =="
./"$OUT" "$LOG"
rc=$?
exit $rc
