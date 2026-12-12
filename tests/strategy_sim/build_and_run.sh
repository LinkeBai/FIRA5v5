#!/usr/bin/env bash
# 策略层验证工装 — 构建 + 运行（自我验证 + 仿真日志输出）
# 只编译 src/strategy + src/core（纯 C++，无 OpenCV/Qt/HAL），g++ 秒级构建。
set -u
cd "$(dirname "$0")/../.." || exit 2   # 到仓库根 (…/FIRA-5V5)

OUT=tests/strategy_sim/strategy_sim.exe
LOG=tests/strategy_sim/strategy_sim.log

# 策略层全部 .cpp，排除会拉入 vision/hal 的 StrategyEngine.cpp
SRCS=$(ls src/strategy/*.cpp | grep -v StrategyEngine.cpp)
SRCS="$SRCS src/core/Geometry.cpp src/core/Log.cpp tests/strategy_sim/strategy_sim.cpp"

echo "== compiling =="
g++ -std=c++17 -O0 -g -Wall -Isrc $SRCS -o "$OUT" 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "BUILD FAILED (rc=$rc)"; exit $rc; fi
echo "== running =="
./"$OUT" "$LOG"
rc=$?
echo "== log tail =="
tail -n 8 "$LOG"
exit $rc
