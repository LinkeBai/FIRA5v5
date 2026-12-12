# -*- coding: utf-8 -*-
"""field_check.py —— 真机专项测试自动打分器(小步快跑协议, 2026-07-17)

用法:
  python tests/match_log/field_check.py [match_record.jsonl路径] [--tail N]
  缺省读 build/Release/match_record.jsonl 的最后一个会话段(t 间隔>10s 分段)。

指标(全部来自 07-17 对打原版实测口径):
  控制环   中位帧间隔 → 环频fps           基线: 设计25fps / 07-17实测10fps
  捕获率   球距车<9cm 接触后0.5s仍<12cm    基线: 我方38% vs 原版51% (07-17)
  打转率   原地(位移<6cm)累计转角>=360°    基线: 真机122起/86s vs 仿真17起
  禁区拥堵 禁区(x<40,57<y<123)内>=3台占比  基线: 07-17实测57%; 仿真判点线=4台
  门区红线 门区(x<=15,|y-90|<=25)>1台占比  点球判罚红线
"""
import io, json, math, sys, collections
try: sys.stdout.reconfigure(errors="replace")
except Exception: pass

path = "build/Release/match_record.jsonl"
tail = None
args = sys.argv[1:]
while args:
    a = args.pop(0)
    if a == "--tail": tail = int(args.pop(0))
    else: path = a

rows = []
for ln in io.open(path, encoding="utf-8", errors="replace"):
    ln = ln.strip()
    if ln.startswith("{"):
        try: rows.append(json.loads(ln))
        except ValueError: pass
if tail: rows = rows[-tail:]
if not rows: sys.exit("无数据")

# 会话分段(t 单位=秒; >10s 间隔视为不同会话), 取最后一段
segs, s0 = [], 0
for i in range(1, len(rows)):
    if rows[i]["t"] - rows[i-1]["t"] > 10: segs.append((s0, i)); s0 = i
segs.append((s0, len(rows)))
a, b = segs[-1]
F = rows[a:b]
n = len(F)
dts = [F[i]["t"]-F[i-1]["t"] for i in range(1, n) if F[i]["t"]-F[i-1]["t"] < 1]
med = sorted(dts)[len(dts)//2] if dts else 0.04
dur = sum(dts)
print("会话: 共%d段, 分析最后一段: %d帧 ≈ %.0f秒 (全文件%d帧)" % (len(segs), n, dur, len(rows)))
print("─" * 62)

def verdict(name, val, good, warn, fmt="%.0f", unit="", invert=False):
    ok = (val <= good) if not invert else (val >= good)
    mid = (val <= warn) if not invert else (val >= warn)
    mark = "[OK]" if ok else ("[! ]" if mid else "[XX]")
    print("%s %-14s " % (mark, name) + (fmt % val) + unit)

# ① 控制环
fps = 1.0/med if med > 0 else 0
verdict("控制环", fps, 22, 15, "%.1f", " fps (中位帧距 %.0fms)" % (med*1000), invert=True)

# ② 捕获率(我方 vs 对方同口径)
def caprate(key):
    touch = keep = 0; i = 1
    while i < n-12:
        f = F[i]; best, bd = -1, 9
        for c, r in enumerate(f.get(key, [])):
            d = ((r[0]-f["ball"][0])**2+(r[1]-f["ball"][1])**2)**0.5
            if d < bd: bd, best = d, c
        if best >= 0:
            touch += 1; ok = 0
            for j in range(i+5, min(i+13, n)):
                if best < len(F[j].get(key, [])):
                    r2 = F[j][key][best]
                    if ((r2[0]-F[j]["ball"][0])**2+(r2[1]-F[j]["ball"][1])**2)**0.5 < 12: ok += 1
            if ok >= 5: keep += 1
            i += 13
        else: i += 1
    return keep, touch
ko, to = caprate("our"); kp, tp = caprate("opp")
mine = 100.0*ko/max(1, to); theirs = 100.0*kp/max(1, tp)
verdict("捕获率", mine, max(45.0, theirs), 38, "%.0f", "%% (%d/%d; 对方 %.0f%%)" % (ko, to, theirs), invert=True)

# ③ 病理打转(折算每86秒)
ev = 0; acc = [0.0]*8; anchor = [None]*8; byrole = collections.Counter()
for i in range(1, n):
    for c in range(min(8, len(F[i]["our"]), len(F[i-1]["our"]))):
        p1 = F[i]["our"][c]; p0 = F[i-1]["our"][c]
        dth = abs(p1[2]-p0[2]); dth = min(dth, 2*math.pi-dth)
        if anchor[c] is None: anchor[c] = p1; acc[c] = 0
        if ((p1[0]-anchor[c][0])**2+(p1[1]-anchor[c][1])**2)**0.5 < 6:
            acc[c] += dth
            if acc[c] >= 2*math.pi:
                ev += 1
                if c < len(F[i].get("roles", [])): byrole[F[i]["roles"][c]] += 1
                acc[c] = 0; anchor[c] = None
        else: anchor[c] = p1; acc[c] = 0
per86 = ev*86.0/max(1.0, dur)
verdict("打转/86s", per86, 25, 60, "%.0f", " 起 (实数%d; 按角色 %s; 仿真基线17)" % (ev, dict(byrole.most_common(3))))

# ④ 禁区拥堵 & 门区红线
crowd = sum(1 for f in F if sum(1 for r in f["our"] if r[0] < 40 and 57 < r[1] < 123) >= 3)
four  = sum(1 for f in F if sum(1 for r in f["our"] if r[0] < 40 and 57 < r[1] < 123) >= 4)
gate  = sum(1 for f in F if sum(1 for r in f["our"] if r[0] <= 15 and abs(r[1]-90) <= 25) > 1)
verdict("禁区>=3台", 100.0*crowd/n, 25, 50, "%.0f", "%% (07-17基线57%%)")
verdict("禁区>=4台", 100.0*four/n, 1, 5, "%.1f", "%% (仿真判点线)")
verdict("门区>1台", 100.0*gate/n, 1, 5, "%.1f", "%% (点球红线)")

# ⑤ 领地率(参考, 不判)
terr = 100.0*sum(1 for f in F if f["ball"][0] > 110)/n
print("[i ] 领地率        %.0f%% | 我方识别5/5: %.0f%% | 球可见: %.0f%%" % (
    terr,
    100.0*sum(1 for f in F if len(f["our"]) == 5)/n,
    100.0*sum(1 for f in F if f.get("ballVis"))/n))
