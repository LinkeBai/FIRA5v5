#!/usr/bin/env bash
# 站位表基因组 L1 战役点火脚本(2026-07-17 凌晨用)。
# 前提: 盲谱联赛已收官(无 python/match_sim 进程)。起飞前检查单全自动:
#   ① 互斥自检(双驱动器写同名 _cand 档会互相污染——07-16 双联赛事故规矩)
#   ② 换装 L1 exe + NOREF 金标逐位复验
#   ③ 微型跑(1轮×2代×POP4): 目检 _cand 基因方差(防"冻结基因"重演)
#   ④ 全部通过才点火正式战役
set -u
cd "$(dirname "$0")/../.."

echo "== ① 互斥自检 =="
if tasklist | grep -qi "match_sim\|evolve"; then
    echo "✘ 仍有仿真/驱动器进程在跑, 禁止点火"; exit 1
fi
if tasklist | grep -qi "python"; then
    echo "⚠ 有 python 进程存活, 人工确认不是驱动器后再继续"; tasklist | grep -i python; exit 1
fi
echo "  无冲突进程 ✓"

echo "== ② 换装 L1 exe + 金标 =="
cp -f tests/match_sim/match_sim_l1.exe tests/match_sim/match_sim.exe || exit 1
G=$(FIRA_NOREF=1 ./tests/match_sim/match_sim.exe eval-one faithful 0 900 20 2250 2>/dev/null | tail -1)
echo "  $G"
echo "$G" | grep -q "FIT 19.9840 GF 26 GA 24" || { echo "✘ 金标失守, 中止"; exit 1; }
echo "  金标逐位 ✓"

echo "== ③ 微型跑(基因方差目检) =="
python tests/match_sim/evolve_driver.py hof 1 2 4 4 > tests/match_sim/_l1_micro.log 2>&1
echo "  微型跑退出码 $? (日志 _l1_micro.log); _cand 档站位基因抽查:"
for f in tests/match_sim/_cand1.ini tests/match_sim/_cand2.ini tests/match_sim/_cand3.ini; do
    [ -f "$f" ] && echo "  -- $f --" && grep -E "vertGuardXLim|assistShootDist|guardUpBandHi" "$f"
done
echo "  ↑ 人工目检: 三档站位基因应互不相同(有方差=基因在动)"

echo "== ④ 点火正式战役(确认上面全绿后手动执行) =="
echo "   python tests/match_sim/evolve_driver.py hof 6 8 12 6 > tests/match_sim/hof_l1_campaign.log 2>&1"
