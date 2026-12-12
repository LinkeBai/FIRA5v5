#!/usr/bin/env bash
# 条件化策略矩阵 L2 战役点火脚本(动静统一升维, 2026-07-18)。
# 基因=260维(W 20×12 + b 20); 候选=静层(缺省 r31 站位签名)+矩阵 合体档;
# 对照锚=静层(零矩阵), 全盲回落点=r31——升维战役的正确基线。
# 前提: 真守门联赛已收官(无 python/match_sim 进程)。起飞前检查单全自动:
#   ① 互斥自检(双驱动器写同名 _cand 档会互相污染——07-16 双联赛事故规矩)
#   ② 换装 L2 exe + NOREF 金标逐位复验 + 堂员双布局兼容抽查
#   ③ 微型跑(1轮×2代×POP4): 目检 _cand 为合体档且基因有方差(防"冻结基因"重演)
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

echo "== ② 换装 L2 exe + 金标 =="
cp -f tests/match_sim/match_sim_l2.exe tests/match_sim/match_sim.exe || exit 1
G=$(FIRA_NOREF=1 ./tests/match_sim/match_sim.exe eval-one faithful 0 900 20 2250 2>/dev/null | tail -1)
echo "  $G"
echo "$G" | grep -q "FIT 19.9840 GF 26 GA 24" || { echo "✘ 金标失守, 中止"; exit 1; }
echo "  金标逐位 ✓"
# 堂员双布局兼容抽查: L1 静态档(r31) vs 旧117维矩阵档(r19) 必须都能加载对打
S=$(./tests/match_sim/match_sim.exe selfplay tests/match_sim/hall/hof_r31.ini \
    tests/match_sim/hall/hof_r19.ini 700 2 2250 2>/dev/null | tail -1)
echo "  兼容抽查(r31 vs r19): $S"
echo "$S" | grep -q "^FIT " || { echo "✘ 堂员档加载失败, 中止"; exit 1; }

echo "== ③ 微型跑(合体档+基因方差目检) =="
python tests/match_sim/evolve_driver.py hof-policy 1 2 4 4 > tests/match_sim/_l2_micro.log 2>&1
echo "  微型跑退出码 $? (日志 _l2_micro.log); _cand 档抽查:"
for f in tests/match_sim/_cand1.ini tests/match_sim/_cand2.ini tests/match_sim/_cand3.ini; do
    [ -f "$f" ] && echo "  -- $f 静态键$(grep -cE '^(guard|vert|assist|fullback|goalie|end|windup|shoot|approach)' "$f") p键$(grep -c '^p[0-9]' "$f") 抽样 $(grep -E '^p243=|^p255=' "$f" | tr '\n' ' ')"
done
echo "  ↑ 人工目检: 应为 静态键20+p键260 合体档, 三档 p 抽样互不相同(有方差=基因在动)"
echo "  ↑ 微型跑决赛门若'✘ 本轮无更强者'属正常(2代×4种群找不到更强是诚实结果)"

echo "== ④ 点火正式战役(确认上面全绿后手动执行) =="
echo "   python tests/match_sim/evolve_driver.py hof-policy 6 8 12 22 > tests/match_sim/hof_l2_campaign.log 2>&1"
echo "   (PAR=22: i9-14900HX 24核实测约0.6s/作业, 单轮约20-30分钟;"
echo "    静层缺省=r31 签名, 第6参可换 tests/match_sim/hall/hof_r49.ini 或 faithful 做对照战役)"
