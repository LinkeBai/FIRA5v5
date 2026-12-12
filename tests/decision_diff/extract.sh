#!/usr/bin/env bash
# 决策级差分 — 从旧版(陈旭东) DecisionMakingx.cpp 自动抽取决策函数体
# 产出: tests/decision_diff/oldref_decision_extracted.inc  (被 oldref_decision.cpp #include)
# 抽取行号(以 iconv GBK->UTF-8 后的行号为准, 与原 GBK 文件行号一致):
#   4594-14569  charPerformancescore 打分表初始化(Initialize() 内的纯表段) -> 包成 initPerfTables()
#   15820-15910 taskDecompose()
#   15920-16694 formInterpret()
#   16698-16716 charAllot()
#   16718-17988 charPerformance()
#   17990-18009 GetBestRobot()
#   23027-23066 GetBoundAreaNo()
#   23067-23076 Getpt2ptAngle()
#   23329-24201 GetCharPerformance()
#   24993-25012 GetChgCharacter()
# 处理: 去掉 CDecisionMakingx:: 前缀。其余逐字保留。
set -eu
cd "$(dirname "$0")"
OLD="/c/Users/asus/Desktop/FIRA-5V5  (陈旭东版本)/FIRA-5V5/FIRA/DecisionMakingx.cpp"
TMP=old_utf8_tmp.cpp
OUT=oldref_decision_extracted.inc

iconv -f GBK -t UTF-8 "$OLD" > "$TMP"

{
  echo "// 【自动抽取, 勿手改】由 extract.sh 生成, 行号见脚本头注释"
  # 打分表数组声明(285 维, 同旧版 DecisionMakingx.h)
  sed -n '4594,14569p' "$TMP" | grep -oE "charPerformancescore[0-9]+" | sort -u \
    | sed 's/.*/static double &[285];/'
  echo "void initPerfTables()"
  echo "{"
  sed -n '4594,14569p' "$TMP"
  echo "}"
  sed -n '15820,15910p'  "$TMP"
  sed -n '15920,16694p'  "$TMP"
  sed -n '16698,16716p'  "$TMP"
  sed -n '16718,17988p'  "$TMP"
  sed -n '17990,18009p'  "$TMP"
  sed -n '23027,23066p'  "$TMP"
  sed -n '23067,23076p'  "$TMP"
  sed -n '23329,24201p'  "$TMP"
  sed -n '24993,25012p'  "$TMP"
} | sed 's/CDecisionMakingx:://g' > "$OUT"

rm -f "$TMP"
echo "extracted -> $OUT ($(wc -l < "$OUT") lines)"
