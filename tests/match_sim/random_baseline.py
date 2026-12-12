#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""随机搜索基线(2026-07-19, 论文评审必问题: '进化是否强于同预算乱猜')。

协议: 与 hof-policy 联赛一轮的风格池预算对齐——96 个候选(=8代×12种群),
每候选 260 维基因在驱动器同款界内均匀采样, 静层=r31(与 L2 联赛同构合体档),
fitness = 7 风格 maximin(每风格 10种子×2边=20局, seed500 训练池同款)。
输出: 全部候选的 maximin 分布 + 最优者, 与进化产出(r50-r54)对照。
确定性: 固定种子 LCG, 可复现。
"""
import os, sys, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evolve_driver as ed
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
EXE = os.environ.get("FIRA_SIM_EXE",
                     os.path.join(os.path.dirname(os.path.abspath(__file__)), "match_sim_l2.exe"))
N_CAND, STYLES, PAR = 96, [0, 1, 2, 3, 4, 5, 6], 20

def main():
    ed.init_policy_genome()
    ed.STATIC_LAYER = ed.load_static_layer(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "hall", "hof_r31.ini"))
    rng = ed.Rng(20260719)
    here = os.path.dirname(os.path.abspath(__file__))

    def eval_one_style(pf, k):
        p = subprocess.run([EXE, "eval-one", pf, str(k), "500", "10", "2250"],
                           cwd=ROOT, capture_output=True, text=True,
                           encoding="utf-8", errors="replace")
        for ln in p.stdout.splitlines():
            if ln.startswith("FIT "):
                return float(ln.split()[1])
        raise RuntimeError(f"评估失败 {pf} style{k}: {p.stdout[-200:]}")

    results = []
    for i in range(N_CAND):
        g = [rng.uni(lo, hi) for lo, hi in zip(ed.LO, ed.HI)]   # 界内均匀采样
        pf = os.path.join(here, f"_rand{i % PAR}.ini")          # 槽位复用(同槽串行)
        ed.write_params(g, pf)
        with ThreadPoolExecutor(max_workers=7) as ex:
            fits = list(ex.map(lambda k: eval_one_style(pf, k), STYLES))
        mm = min(fits)
        results.append(mm)
        if (i + 1) % 12 == 0:
            print(f"  候选 {i+1}/{N_CAND}: 当前最优 maximin={max(results):+.1f}", flush=True)
    results.sort(reverse=True)
    print(f"\n随机搜索(96候选, 界内均匀, 静层=r31, 7风格maximin/20局):")
    print(f"  最优={results[0]:+.1f}  P90={results[9]:+.1f}  中位={results[47]:+.1f}  最差={results[-1]:+.1f}")
    print(f"  对照: 进化联赛同预算一轮产出 r50 决赛门 maximin Δ+39.9(绝对值需另换算),")
    print(f"        零矩阵锚(=r31静层)在验证池 maximin = -70.0")

if __name__ == "__main__":
    main()
