#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""对手风格分类器训练 v2 —— 窗口聚合特征(监督学习, 标签免费: 仿真联赛风格=真值)。

v1(逐秒切片)测试精度 26%(瞎猜 20%): 单秒特征被"比赛相位"主导, 认不出"队伍身份"。
诊断结论(记忆账本): 更强分类须跨时间聚合。v2 改法:
  1. 数据集带 match 列 → 按【场】分层留出(每风格每 5 场留 1 场, 横跨两个边别;
     v1 按行段切测试集恰好全是 side=1 后几场, 带边别偏置);
  2. 窗口聚合: 场内不重叠 W 秒窗 → 每特征 mean/std/slope(末-首) = 24 维
     (W=1 退化为 8 维逐秒基线, 直接可比);
  3. 扫 W ∈ {1,10,20,30,整场}, 报精度表 + 最佳 W 的混淆矩阵与 C++ 权重数组。

纯 Python softmax 逻辑回归(零依赖)。
"""
import csv, math, os, sys
try: sys.stdout.reconfigure(encoding="utf-8")
except Exception: pass

HERE = os.path.dirname(__file__)
# 模式: 默认 5 风格身份; "3class" = 部署对齐的 3 对策组(决策库选档只需要组,
# 组内混淆无害: 弱速↔龟缩之外的 弱速↔原版、强速↔莽攻 混淆不改变选档)。
MODE3 = len(sys.argv) > 1 and sys.argv[1] == "3class"
if MODE3:
    LMAP = {0: 0, 1: 0, 2: 1, 3: 2, 4: 1}   # 原版/弱速→中性, 强速/莽攻→侵略, 龟缩→龟缩
    NAMES = ["中性", "侵略", "龟缩"]
    K = 3
else:
    LMAP = None
    NAMES = ["原版", "弱速", "强速", "龟缩", "莽攻"]
    K = 5

# ── 读数: match 列分组(origLab 供分层切分, 两模式共用同一批测试场以便公平对照) ──
rows = list(csv.reader(open(os.path.join(HERE, "opp_dataset.csv"))))[1:]
matches = {}   # mid -> [label, [8维行...], origLab]
for r in rows:
    mid, feats, orig = int(r[0]), [float(v) for v in r[1:9]], int(r[9])
    lab = LMAP[orig] if LMAP else orig
    matches.setdefault(mid, [lab, [], orig])[1].append(feats)
matches = {m: (v[0], v[1], v[2]) for m, v in matches.items()}
mids = sorted(matches)
print(f"数据: {len(rows)} 行 / {len(mids)} 场 (每场 ~{len(rows)//len(mids)} 行)"
      + ("  [3对策组模式]" if MODE3 else ""))

# ── 按【原始风格】分层留出: 每风格内, 场序号 %5==4 者为测试(横跨两边别/种子) ──
per_style = {}
for mid in mids:
    per_style.setdefault(matches[mid][2], []).append(mid)
test_mids = set()
for lab, ms in per_style.items():
    test_mids |= {m for i, m in enumerate(ms) if i % 5 == 4}

def windows(seq, W):
    """场内不重叠窗口聚合: 每特征 mean/std/slope。W=0 → 整场一窗; W=1 → 仅 mean(8维)。"""
    n = len(seq)
    w = n if W == 0 else W
    out = []
    for beg in range(0, n - w + 1, w):
        chunk = seq[beg:beg + w]
        feat = []
        for j in range(8):
            col = [row[j] for row in chunk]
            m = sum(col) / len(col)
            feat.append(m)
            if W != 1:
                feat.append(math.sqrt(sum((v - m) ** 2 for v in col) / len(col)))
                feat.append(col[-1] - col[0])
        out.append(feat)
    return out

def train_eval(W):
    Xtr, Ytr, Xte, Yte = [], [], [], []
    for mid in mids:
        lab, seq, _orig = matches[mid]
        for f in windows(seq, W):
            (Xte if mid in test_mids else Xtr).append(f)
            (Yte if mid in test_mids else Ytr).append(lab)
    D = len(Xtr[0])
    # 标准化(训练集统计)
    N = len(Xtr)
    mu = [sum(x[j] for x in Xtr) / N for j in range(D)]
    sd = [max(1e-6, math.sqrt(sum((x[j] - mu[j]) ** 2 for x in Xtr) / N)) for j in range(D)]
    std = lambda X: [[(x[j] - mu[j]) / sd[j] for j in range(D)] for x in X]
    Xtr_s, Xte_s = std(Xtr), std(Xte)

    # 类加权(频率倒数): 治类不平衡(3组模式龟缩仅占1/5 → 无权重时龟缩召回崩到19%,
    # 而龟缩检测是决策库唯一在用的判断)。均衡数据下权重≈1, 无副作用。
    cnt = [max(1, sum(1 for y in Ytr if y == k)) for k in range(K)]
    wt = [len(Ytr) / (K * cnt[k]) for k in range(K)]
    W_ = [[0.0] * D for _ in range(K)]
    B = [0.0] * K
    LR, EPOCHS = 0.05, 600
    for ep in range(EPOCHS):
        gW = [[0.0] * D for _ in range(K)]; gB = [0.0] * K
        for x, y in zip(Xtr_s, Ytr):
            z = [B[k] + sum(W_[k][j] * x[j] for j in range(D)) for k in range(K)]
            m = max(z); e = [math.exp(v - m) for v in z]; s = sum(e)
            for k in range(K):
                d = (e[k] / s - (1.0 if y == k else 0.0)) * wt[y]
                gB[k] += d
                for j in range(D): gW[k][j] += d * x[j]
        for k in range(K):
            B[k] -= LR * gB[k] / N
            for j in range(D): W_[k][j] -= LR * gW[k][j] / N

    def pred(x):
        return max(range(K), key=lambda k: B[k] + sum(W_[k][j] * x[j] for j in range(D)))
    acc_tr = sum(pred(x) == y for x, y in zip(Xtr_s, Ytr)) / len(Xtr_s)
    acc_te = sum(pred(x) == y for x, y in zip(Xte_s, Yte)) / max(1, len(Xte_s))
    conf = [[0] * K for _ in range(K)]
    for x, y in zip(Xte_s, Yte): conf[y][pred(x)] += 1
    return acc_tr, acc_te, conf, (mu, sd, B, W_, D), len(Xtr_s), len(Xte_s)

# ── 扫窗口宽度 ──
SWEEP = [1, 10, 20, 30, 0]     # 0=整场
results = {}
print(f"{'窗口':>6} {'训练样本':>8} {'测试样本':>8} {'训练精度':>8} {'测试精度':>8}")
for Wd in SWEEP:
    acc_tr, acc_te, conf, model, ntr, nte = train_eval(Wd)
    results[Wd] = (acc_te, conf, model)
    tag = "整场" if Wd == 0 else f"{Wd}s"
    print(f"{tag:>6} {ntr:>8} {nte:>8} {acc_tr:>8.1%} {acc_te:>8.1%}")

best = max(results, key=lambda w: results[w][0])
acc_te, conf, (mu, sd, B, W_, D) = results[best]
tag = "整场" if best == 0 else f"{best}s"
print(f"\n最佳窗口 {tag}: 测试精度 {acc_te:.1%}  混淆矩阵(行=真值):")
print("        " + "".join(f"{n:>6}" for n in NAMES))
for k in range(K):
    print(f"  {NAMES[k]:>4}  " + "".join(f"{v:>6}" for v in conf[k]))

print(f"\n// ══ 粘进 OpponentModel.cpp 的训练产物(窗口={tag}, {D}维: 每特征 mean/std/slope) ══")
print(f"static const double kMlMu[{D}]  = {{" + ", ".join(f"{v:.4f}" for v in mu) + "};")
print(f"static const double kMlSd[{D}]  = {{" + ", ".join(f"{v:.4f}" for v in sd) + "};")
print(f"static const double kMlB[{K}]   = {{" + ", ".join(f"{v:.4f}" for v in B) + "};")
print(f"static const double kMlW[{K}][{D}] = {{")
for k in range(K):
    print("    {" + ", ".join(f"{v:.4f}" for v in W_[k]) + "},")
print("};")
