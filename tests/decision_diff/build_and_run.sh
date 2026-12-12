#!/usr/bin/env bash
# 决策级差分工装 — 抽取(如缺) + 构建 + 运行, 报告输出 stdout + tests/decision_diff/report.txt
set -u
cd "$(dirname "$0")/../.." || exit 2   # 仓库根

[ -f tests/decision_diff/oldref_decision_extracted.inc ] || bash tests/decision_diff/extract.sh || exit 2

OUT=tests/decision_diff/diff_test.exe
SRCS="src/strategy/RoleAllocator.cpp src/strategy/FormationManager.cpp src/strategy/PerformanceTables.cpp src/core/Geometry.cpp"
SRCS="$SRCS tests/decision_diff/oldref_decision.cpp tests/decision_diff/diff_test.cpp"

echo "== compiling decision_diff =="
g++ -std=c++17 -O1 -Isrc -Itests/decision_diff $SRCS -o "$OUT" 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "BUILD FAILED (rc=$rc)"; exit $rc; fi
echo "== running decision_diff =="
./"$OUT"
exit $?
