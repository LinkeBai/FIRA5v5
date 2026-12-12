#!/usr/bin/env bash
# 5v5 虚拟对打仿真 —— 新版 StrategyEngine vs 旧版决策链(oldframe 复用 frame_diff 的抽取)。
# 输出: stdout 战报 + tests/match_sim/replay_data.js (配 replay.html 可视化回放)。
set -u
cd "$(dirname "$0")/../.." || exit 2

[ -f tests/frame_diff/oldsrc/DecisionMakingx.cpp ] || bash tests/frame_diff/extract.sh || exit 2

OUT=tests/match_sim/match_sim.exe
NEW_SRCS=$(ls src/strategy/*.cpp)
NEW_SRCS="$NEW_SRCS src/core/Geometry.cpp src/core/Log.cpp"
OLD_SRCS="tests/frame_diff/oldsrc/DecisionMakingx.cpp tests/frame_diff/oldsrc/Geometry.cpp tests/frame_diff/oldref_frame.cpp"
DRV="tests/match_sim/match_sim.cpp"

echo "== compiling match_sim =="
g++ -std=c++17 -O1 -Isrc -Itests/frame_diff -Itests/frame_diff/oldsrc \
    $NEW_SRCS $OLD_SRCS "$DRV" -o "$OUT" 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "BUILD FAILED (rc=$rc)"; exit $rc; fi

echo "== running match_sim =="
./"$OUT"
exit $?
