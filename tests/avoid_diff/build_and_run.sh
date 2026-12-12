#!/usr/bin/env bash
# 原语级避障差分工装 —— 构建 + 运行。仿 tests/frame_diff/build_and_run.sh。
#
# 链接三部分:
#   1) 新版策略层  src/strategy/*.cpp + src/core/{Geometry,Log}.cpp
#   2) 旧版参照    tests/frame_diff/oldsrc/{DecisionMakingx,Geometry}.cpp + tests/avoid_diff/avoid_oldref.cpp
#   3) 驱动器      tests/avoid_diff/avoid_diff.cpp
# 新旧互不 include 对方头: 旧只见 -Itests/frame_diff(桩 pch/stdafx) 与 oldsrc,
# 新只见 -Isrc; 桥接靠 avoid_oldref.hpp 纯 double POD 接口。不链 Qt/OpenCV。
set -u
cd "$(dirname "$0")/../.." || exit 2   # 仓库根

[ -f tests/frame_diff/oldsrc/DecisionMakingx.cpp ] || bash tests/frame_diff/extract.sh || exit 2

OUT=tests/avoid_diff/avoid_diff.exe

NEW_SRCS=$(ls src/strategy/*.cpp)
NEW_SRCS="$NEW_SRCS src/core/Geometry.cpp src/core/Log.cpp"
OLD_SRCS="tests/frame_diff/oldsrc/DecisionMakingx.cpp tests/frame_diff/oldsrc/Geometry.cpp tests/avoid_diff/avoid_oldref.cpp"
DRV="tests/avoid_diff/avoid_diff.cpp"

echo "== compiling avoid_diff =="
g++ -std=c++17 -O1 -Isrc -Itests/frame_diff -Itests/frame_diff/oldsrc -Itests/avoid_diff \
    $NEW_SRCS $OLD_SRCS "$DRV" -o "$OUT" 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "BUILD FAILED (rc=$rc)"; exit $rc; fi

echo "== running avoid_diff =="
./"$OUT"
exit $?
