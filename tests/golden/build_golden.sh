#!/usr/bin/env bash
# Golden Master 对照测试 — 构建 + 运行
# 链接 旧版参照(oldref.cpp) + 新版策略层(同 strategy_sim) + 对照 harness
set -u
cd "$(dirname "$0")/../.." || exit 2   # 到仓库根

OUT=tests/golden/golden_test.exe
SRCS=$(ls src/strategy/*.cpp | grep -v StrategyEngine.cpp)
SRCS="$SRCS src/core/Geometry.cpp src/core/Log.cpp tests/golden/oldref.cpp tests/golden/golden_test.cpp"

echo "== compiling golden =="
g++ -std=c++17 -O0 -g -Isrc -Itests/golden $SRCS -o "$OUT" 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "BUILD FAILED (rc=$rc)"; exit $rc; fi
echo "== running golden =="
./"$OUT"
exit $?
