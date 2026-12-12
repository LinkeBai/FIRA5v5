#!/usr/bin/env bash
# 全帧闭环差分工装 —— 旧版(陈旭东)整条每帧决策链的抽取。
#
# 【与 decision_diff 的区别】
#   decision_diff 只抽了几个纯决策函数(charPerformance/charAllot/...)当参照。
#   本工装要的是【整条每帧链】(preProcess14→GetAreaNo→taskDecompose→formInterpret
#   →charAllot→robotManager→bestManager→actProcess→charInterpret→AdaptAngle→
#   AvoidSelfDeal + 全部运动/射门/避障函数 + 所有跨帧 static/成员)。
#   逐个手抽这些(≈1.5万行、上百个互调函数)既不现实、又极易抄错。
#
# 【采用的办法：整份 DecisionMakingx.cpp / Geometry.cpp 逐字编译】
#   实测这两个 .cpp 除 3 个 MFC/Win 桩类型(CRect/CPoint/POINT/UINT/BOOL)外，
#   不依赖任何 MFC/相机/UI 符号(grep 证实 body 内 0 处 CString/AfxxxxCWnd/...)。
#   于是把它们【原样】iconv 成 UTF-8 放进 oldsrc/，配一套极小桩头(pch.h/stdafx.h，
#   见 tests/frame_diff/ 根目录，非本脚本生成)即可用 g++ -std=c++17 独立编过。
#   → 参照 = 旧版真身，零转写风险，全部跨帧 static 天然保真。
#
# 本脚本只做机械搬运，不改一行业务逻辑：
#   1. iconv GBK→UTF-8：DecisionMakingx.cpp/.h、Geometry.cpp/.h、Globe.h、Defines.h、F2C.H
#   2. 头文件 DecisionMakingx.h 内那几处【类体内】写了 `CDecisionMakingx::` 限定名的
#      成员声明(MSVC 容忍、g++ 报错)——用 sed 去掉该前缀。其余逐字保留。
#   3. 复制 decisiondata.dat(旧版运行时参数表, 8000B = double[100][10])。
set -eu
cd "$(dirname "$0")"

OLD_DIR="/c/Users/asus/Desktop/FIRA-5V5  (陈旭东版本)/FIRA-5V5/FIRA"
OUT=oldsrc
mkdir -p "$OUT"

conv() { iconv -f GBK -t UTF-8 "$OLD_DIR/$1" > "$OUT/$2"; }

# 逐字搬运的头/源(不改内容)
conv Globe.h        Globe.h
conv Defines.h      Defines.h
conv Geometry.h     Geometry.h
conv F2C.H          F2C.H
conv Geometry.cpp   Geometry.cpp
conv DecisionMakingx.cpp DecisionMakingx.cpp

# 头文件：仅去掉【类体内】的 CDecisionMakingx:: 限定前缀(g++ 不接受, 语义等价)
iconv -f GBK -t UTF-8 "$OLD_DIR/DecisionMakingx.h" | sed 's/CDecisionMakingx:://g' > "$OUT/DecisionMakingx.h"

# 运行时参数表(旧版真身), 直接二进制复制
cp "$OLD_DIR/decisiondata.dat" "$OUT/decisiondata.dat"

echo "extracted verbatim old sources -> $OUT/"
ls -la "$OUT/"
