#!/usr/bin/env bash
# 全帧闭环差分工装 —— 抽取(如缺) + 构建 + 运行。报告: stdout + tests/frame_diff/report.txt
#
# 链接三部分:
#   1) 新版策略层  src/strategy/*.cpp (含 StrategyEngine) + src/core/{Geometry,Log}.cpp
#   2) 旧版参照    tests/frame_diff/oldsrc/{DecisionMakingx,Geometry}.cpp (逐字编译) + oldref_frame.cpp
#   3) 驱动器      tests/frame_diff/frame_diff.cpp
# 新旧两套源【互不 include 对方头】: 旧的只见 -Itests/frame_diff(-> pch/stdafx 桩) 与 oldsrc,
# 新的只见 -Isrc; 桥接靠 oldref_frame.hpp 的纯 double POD 接口。不链 Qt/OpenCV。
set -u
cd "$(dirname "$0")/../.." || exit 2   # 仓库根

[ -f tests/frame_diff/oldsrc/DecisionMakingx.cpp ] || bash tests/frame_diff/extract.sh || exit 2

OUT=tests/frame_diff/frame_diff.exe

NEW_SRCS=$(ls src/strategy/*.cpp)
NEW_SRCS="$NEW_SRCS src/core/Geometry.cpp src/core/Log.cpp"
OLD_SRCS="tests/frame_diff/oldsrc/DecisionMakingx.cpp tests/frame_diff/oldsrc/Geometry.cpp tests/frame_diff/oldref_frame.cpp"
DRV="tests/frame_diff/frame_diff.cpp"

echo "== compiling frame_diff =="
# 旧源需要 -Itests/frame_diff(桩 pch/stdafx) 与 -Itests/frame_diff/oldsrc(旧版头);
# 新源与驱动需要 -Isrc。三个 -I 并存互不干扰(头文件名不冲突)。
g++ -std=c++17 -O1 -Isrc -Itests/frame_diff -Itests/frame_diff/oldsrc \
    $NEW_SRCS $OLD_SRCS "$DRV" -o "$OUT" 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "BUILD FAILED (rc=$rc)"; exit $rc; fi

echo "== running frame_diff =="
./"$OUT"
exit $?
