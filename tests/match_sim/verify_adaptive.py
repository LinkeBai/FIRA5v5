#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""部署路径终验 —— 世界模型档位晋升前的验收工装。

训练(eval-one <params>)是全时注入; 部署(eval-one adaptive)要过"感知原型匹配 +
球x>110 进攻相位"双门控——两者不是一回事, 晋升必须按部署路径同池配对比:
  A) faithful             忠实基线
  B) adaptive·在役档      当前 tests/match_sim/profile_turtle.ini(+allout 若有)
  C) adaptive·候选档      profile_style3.ini→turtle, profile_style4.ini→allout
全 5 风格 × 同一种子池, 打印配对 Δ 表。结束后恢复在役档原状(晋升是另一步显式操作)。

用法: python verify_adaptive.py [seed0=900] [n=20] [frames=2250] [par=6]
                                [候选turtle档=profile_style3.ini] [候选allout档|none]
"""
import subprocess, sys, os, shutil
try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "match_sim.exe")
ROOT = os.path.join(HERE, "..", "..")
TURTLE = os.path.join(HERE, "profile_turtle.ini")
ALLOUT = os.path.join(HERE, "profile_allout.ini")
STYLE_NAMES = ["原版", "弱速", "强速", "龟缩", "莽攻", "高压", "上翼"]  # 5/6=陪练(2026-07-15)
NSTYLE = len(STYLE_NAMES)

def run_batch(jobs, par):
    """jobs: [(tag, argv)] → {tag: (fit, line)}"""
    out, queue, running = {}, list(jobs), []
    while queue or running:
        while queue and len(running) < par:
            tag, argv = queue.pop(0)
            p = subprocess.Popen(argv, cwd=ROOT, stdout=subprocess.PIPE, text=True,
                                 encoding="utf-8", errors="replace")
            running.append((tag, p))
        tag, p = running.pop(0)
        raw = p.stdout.read().strip().splitlines(); p.wait()
        fit, line = -1e9, "?"
        for ln in raw:
            if ln.startswith("FIT "):
                fit, line = float(ln.split()[1]), ln; break
        out[tag] = (fit, line)
    return out

def main():
    seed0 = int(sys.argv[1]) if len(sys.argv) > 1 else 900
    n     = int(sys.argv[2]) if len(sys.argv) > 2 else 20
    fr    = int(sys.argv[3]) if len(sys.argv) > 3 else 2250
    par   = int(sys.argv[4]) if len(sys.argv) > 4 else 6
    global CAND_T, CAND_A
    CAND_T = (sys.argv[5] if len(sys.argv) > 5
              else os.path.join(HERE, "profile_style3.ini"))
    ca = sys.argv[6] if len(sys.argv) > 6 else "profile_style4.ini"
    CAND_A = None if ca == "none" else (ca if os.path.isabs(ca) else os.path.join(HERE, ca))
    if not os.path.isabs(CAND_T): CAND_T = os.path.join(HERE, CAND_T)
    print(f"════ 部署路径终验: 池 seed{seed0}, {n}种子×2边={2*n}局/格, 并行{par} ════")
    print(f"  候选turtle={os.path.basename(CAND_T)}  候选allout="
          f"{os.path.basename(CAND_A) if CAND_A else '无'}")

    # 阶段 A+B: 忠实 + 在役档自适应(共用当前文件状态, 可并行)
    jobs = [(f"F:{k}", [EXE, "eval-one", "faithful", str(k), str(seed0), str(n), str(fr)])
            for k in range(NSTYLE)]
    jobs += [(f"O:{k}", [EXE, "eval-one", "adaptive", str(k), str(seed0), str(n), str(fr)])
             for k in range(NSTYLE)]
    res = run_batch(jobs, par)

    # 阶段 C: 换上候选档(备份在役, 结束必恢复)
    bak_t = TURTLE + ".verify_bak"
    had_allout = os.path.exists(ALLOUT)
    bak_a = ALLOUT + ".verify_bak"
    shutil.copyfile(TURTLE, bak_t)
    if had_allout: shutil.copyfile(ALLOUT, bak_a)
    try:
        # 候选=在役文件自身时跳过拷贝(SameFileError; 常见于只验 allout 增量的场合)
        if os.path.abspath(CAND_T) != os.path.abspath(TURTLE):
            shutil.copyfile(CAND_T, TURTLE)
        if CAND_A and os.path.exists(CAND_A) and \
           os.path.abspath(CAND_A) != os.path.abspath(ALLOUT):
            shutil.copyfile(CAND_A, ALLOUT)
        jobs = [(f"N:{k}", [EXE, "eval-one", "adaptive", str(k), str(seed0), str(n), str(fr)])
                for k in range(NSTYLE)]
        res.update(run_batch(jobs, par))
    finally:
        shutil.copyfile(bak_t, TURTLE); os.remove(bak_t)
        if had_allout: shutil.copyfile(bak_a, ALLOUT); os.remove(bak_a)
        elif os.path.exists(ALLOUT): os.remove(ALLOUT)

    print(f"{'风格':<4} {'忠实':>9} {'在役Δ':>9} {'候选Δ':>9}")
    so, sn = 0.0, 0.0
    for k in range(NSTYLE):
        f = res[f"F:{k}"][0]; o = res[f"O:{k}"][0] - f; nw = res[f"N:{k}"][0] - f
        so += o; sn += nw
        print(f"{STYLE_NAMES[k]:<4} {f:>+9.1f} {o:>+9.1f} {nw:>+9.1f}")
    print(f"{'合计':<4} {'':>9} {so:>+9.1f} {sn:>+9.1f}")
    for k in range(NSTYLE):
        print(f"  [{STYLE_NAMES[k]}] 候选: {res[f'N:{k}'][1]}")

if __name__ == "__main__":
    main()
