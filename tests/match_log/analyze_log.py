#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真机比赛日志分析器 —— match_record.jsonl → 战报统计 + 学习数据库特征。

用法:
  python analyze_log.py [路径, 默认 ../../build/Release/match_record.jsonl]
  python analyze_log.py --selftest        # 合成小日志自检管线

输入: MainWindow「比赛数据输出」录制的 JSONL(# 行=会话起止标记),
每帧: {t, ball, ballVis, our[[x,y,θ,ID]…], opp[[x,y]…], cmd[[l,r]×5],
       roles[5], arch, ct}   (roles/arch/ct 为 2026-07-14 起的新字段, 旧日志兼容)

输出:
  1. 每会话战报: 时长/控球/领地/危险时刻/反击预警次数/角色占比
  2. 每会话【自动风格归纳】(2026-07-15): 全场回望式判定(逐秒快照分布统计,
     比实时分类器多"看完整场"的优势) + 置信度 + 依据 + 与现场实时感知对拍;
     判定分歧或低置信才需要人工裁决——标注从"每场必写"降级为"偶尔纠错"。
  3. opp_features.csv —— 与 tests/match_sim/opp_dataset.csv 同 8 特征列
     (OpponentModel 同公式), label 列由自动归纳填充(原型 0均衡/1高压/2龟缩/
     3上翼/4下翼; 无效会话整段剔除) → 直接可喂 train_classifier.py。
     ⚠自动标签源自同族特征, 训练分类器时属"蒸馏"而非独立真值; 人工纠错过的
     会话才是金标。这就是"真机学习数据库"的入口。
"""
import json, math, os, sys

FPS = 25.0

def parse_sessions(path):
    """按 '# Recording started' 切会话, 返回 [ [frame, ...], ... ]"""
    sessions, cur = [], None
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                if "started" in line:
                    cur = []
                    sessions.append(cur)
                continue
            if cur is None:          # 文件半截开始(旧文件被裁), 也收
                cur = []
                sessions.append(cur)
            try:
                cur.append(json.loads(line))
            except json.JSONDecodeError:
                pass                  # 断电半行等, 跳过
    return [s for s in sessions if s]

class OppFeat:
    """OpponentModel 的纯 Python 镜像(同公式): 8 特征 + 反击预警复算"""
    def __init__(self):
        self.est = dict(lineX=220.0, centroidX=165.0, centroidY=90.0, spreadY=0.0,
                        aggression=0.0, inOurHalf=0, avgSpeed=0.0, peakSpeed=0.0)
        self.warm = 0
        self.win = []
        self.prev = None

    def observe(self, opp):
        if len(opp) < 2:
            return
        prev = self.prev
        self.prev = [p[:] for p in opp]
        if prev is None or len(prev) != len(opp):
            return
        gk = max(range(len(opp)), key=lambda i: opp[i][0])
        sx = sy = sy2 = agg = spd = 0.0
        minx, n, inhalf = 220.0, 0, 0
        for i, p in enumerate(opp):
            if i == gk:
                continue
            n += 1
            sx += p[0]; sy += p[1]; sy2 += p[1] * p[1]
            minx = min(minx, p[0])
            if p[0] < 110.0:
                inhalf += 1
            if self.warm >= 2:
                vx = (p[0] - prev[i][0]) * FPS
                vy = (p[1] - prev[i][1]) * FPS
                if abs(vx) < 300 and abs(vy) < 300:
                    agg += -vx
                    spd += math.hypot(vx, vy)
        if n == 0:
            return
        if self.warm < 2:
            self.warm += 1
            return
        disp = sum(abs(opp[i][0] - prev[i][0]) + abs(opp[i][1] - prev[i][1])
                   for i in range(len(opp)) if i != gk)
        if disp < 0.3:
            return
        a, e = 0.15, self.est
        e["lineX"]      = (1 - a) * e["lineX"] + a * minx
        e["centroidX"]  = (1 - a) * e["centroidX"] + a * (sx / n)
        e["centroidY"]  = (1 - a) * e["centroidY"] + a * (sy / n)
        e["spreadY"]    = (1 - a) * e["spreadY"] + a * math.sqrt(max(0.0, sy2 / n - (sy / n) ** 2))
        e["aggression"] = (1 - a) * e["aggression"] + a * (agg / n)
        e["avgSpeed"]   = (1 - a) * e["avgSpeed"] + a * (spd / n)
        self.win.append(spd / n)
        if len(self.win) > 3:
            self.win.pop(0)
        if len(self.win) == 3:
            e["peakSpeed"] = max(e["peakSpeed"] * 0.9998, min(self.win))
        e["inOurHalf"] = inhalf

def analyze(path):
    sessions = parse_sessions(path)
    if not sessions:
        print("没有可解析的会话:", path)
        return
    feat_rows = []
    names = ["均衡", "高压", "龟缩", "上翼", "下翼"]
    review = []          # 需人工裁决的会话(分歧/低置信)
    for si, fr in enumerate(sessions):
        dur = (fr[-1]["t"] - fr[0]["t"]) if len(fr) > 1 else 0
        poss = terr = danger = ct = 0
        role_cnt = {}
        arch_cnt = {}
        of = OppFeat()
        srows = []       # 本会话特征行(会话判定后统一填 label 再入库)
        snaps = []       # 逐秒瞬时快照(全场回望归纳的原料; EMA 之外的原始分布)
        motion = 0       # 对手真动的帧数(排除静止摆位/无对手)
        prev_opp = None
        for k, f in enumerate(fr):
            b = f["ball"]
            our, opp = f.get("our", []), f.get("opp", [])
            of.observe(opp)
            if len(opp) >= 2 and prev_opp is not None and len(prev_opp) == len(opp):
                d = sum(abs(opp[i][0] - prev_opp[i][0]) + abs(opp[i][1] - prev_opp[i][1])
                        for i in range(len(opp)))
                if d >= 0.3:
                    motion += 1
            prev_opp = [p[:] for p in opp] if opp else None
            if b[0] < 73.3:
                terr += 1
            if our and opp:
                dob = min(math.hypot(r[0] - b[0], r[1] - b[1]) for r in our)
                dop = min(math.hypot(o[0] - b[0], o[1] - b[1]) for o in opp)
                if dob < dop:
                    poss += 1
                if dop < 10 and b[0] < 73.3:
                    danger += 1
            if f.get("ct"):
                ct += 1
            for r in f.get("roles", []):
                role_cnt[r] = role_cnt.get(r, 0) + 1
            arch_cnt[f.get("arch", -1)] = arch_cnt.get(f.get("arch", -1), 0) + 1
            # 逐秒瞬时快照(暖机 2s 后): 场上车瞬时重心/压人数(不经 EMA, 分布统计用)
            if k > 50 and k % 25 == 0 and len(opp) >= 2:
                gk = max(range(len(opp)), key=lambda i: opp[i][0])
                fld = [p for i, p in enumerate(opp) if i != gk]
                snaps.append(dict(
                    cx=sum(p[0] for p in fld) / len(fld),
                    cy=sum(p[1] for p in fld) / len(fld),
                    inh=sum(1 for p in fld if p[0] < 110.0),
                    agg=of.est["aggression"]))
            # 每 25 帧(1s)出一行学习特征, 暖机 250 帧后(与 dataset 模式同采样)
            if k > 250 and k % 25 == 0:
                e = of.est
                srows.append([e["lineX"], e["centroidX"], e["centroidY"],
                              e["spreadY"], e["aggression"], e["inOurHalf"],
                              e["avgSpeed"], e["peakSpeed"], ""])
        n = max(1, len(fr))
        top_roles = sorted(role_cnt.items(), key=lambda kv: -kv[1])[:4]
        arch_str = " ".join(f"{names[a] if 0 <= a < 5 else '关'}{c*100//n}%"
                            for a, c in sorted(arch_cnt.items()))
        print(f"会话{si+1}: {len(fr)}帧/{dur:.0f}s | 控球{poss*100//n}% "
              f"我半场{terr*100//n}% 危险时刻{danger}帧 反击预警{ct}帧")
        print(f"        原型占比: {arch_str} | 角色TOP: "
              + " ".join(f"r{r}={c*100//(n*5)}%" for r, c in top_roles))
        # ── 自动风格归纳(全场回望) + 与现场实时感知对拍 ──
        lab, conf, why = auto_label(snaps, of.est, motion, n)
        live = max(((a, c) for a, c in arch_cnt.items() if 0 <= a < 5),
                   key=lambda kv: kv[1], default=(None, 0))[0]
        agree = ("一致" if live == lab else
                 f"分歧(现场判{names[live]})" if live is not None and lab >= 0 else "—")
        print(f"        ★自动归纳: [{names[lab] if lab >= 0 else '无效(对手静止/缺席)'}]"
              f" 置信{conf} | {why} | 现场感知: {agree}")
        if lab >= 0 and (conf == "低" or agree.startswith("分歧")):
            review.append(f"会话{si+1}: 自动判[{names[lab]}]{conf}置信, {agree} — 请裁决")
        if lab >= 0:
            for r in srows:
                r[8] = lab
            feat_rows.extend(srows)
    out = os.path.join(os.path.dirname(os.path.abspath(path)), "opp_features.csv")
    with open(out, "w", encoding="utf-8") as f:
        f.write("lineX,centroidX,centroidY,spreadY,aggression,inOurHalf,avgSpeed,peakSpeed,label\n")
        for r in feat_rows:
            f.write(",".join(str(round(v, 3)) if v != "" else "" for v in r) + "\n")
    print(f"\n学习特征已导出: {out} ({len(feat_rows)} 行, label 已由自动归纳填充;"
          f" 可直接喂 train_classifier.py)")
    if review:
        print("⚠ 需人工裁决的会话(其余可直接采信自动标签):")
        for r in review:
            print("   " + r)

def median(v):
    s = sorted(v)
    return s[len(s) // 2] if s else 0.0

def auto_label(snaps, est, motion, nframes):
    """全场回望式风格归纳: 逐秒瞬时快照的分布统计(中位数/时间占比), 比实时
    分类器(EMA 瞬时值+滞回)多"看完整场"的优势。返回 (原型idx|-1, 置信, 依据)。
    分类阈值与 OpponentModel 运行时同源(含 2026-07-15 驻扎条款 centroidX<85),
    标签空间=OppArchetype(0均衡/1高压/2龟缩/3上翼/4下翼)——真机数据直接
    以运行时消费的类别体系积累。"""
    if len(snaps) < 20 or motion < nframes * 0.10:
        return -1, "—", f"有效快照{len(snaps)}/动帧占比{motion*100//max(1,nframes)}%: 对手静止或缺席"
    cx, cy = median([s["cx"] for s in snaps]), median([s["cy"] for s in snaps])
    pressShare = sum(1 for s in snaps if s["inh"] >= 3 and s["agg"] > 8) / len(snaps)
    campShare  = sum(1 for s in snaps if s["cx"] < 85) / len(snaps)
    ev = (f"重心中位({cx:.0f},{cy:.0f}) 压人冲锋占比{pressShare*100:.0f}% "
          f"驻扎占比{campShare*100:.0f}% 峰速{est['peakSpeed']:.0f} 均速{est['avgSpeed']:.0f}")
    if campShare > 0.30 or pressShare > 0.25:
        conf = "高" if (campShare > 0.5 or pressShare > 0.4) else "中"
        return 1, conf, ev
    if cx > 150 and est["peakSpeed"] < 55:
        conf = "高" if cx > 165 and est["peakSpeed"] < 45 else "中"
        return 2, conf, ev
    if cy > 115:
        return 3, ("高" if cy > 125 else "低"), ev
    if cy < 65:
        return 4, ("高" if cy < 55 else "低"), ev
    # 均衡的置信: 离各阈值都远才算高
    far = cx < 140 and 75 < cy < 105 and campShare < 0.15 and pressShare < 0.15
    return 0, ("高" if far else "低"), ev

def selftest():
    """合成 2 会话小日志, 验证解析/统计/导出全链路"""
    import tempfile
    p = os.path.join(tempfile.gettempdir(), "selftest_match.jsonl")
    with open(p, "w", encoding="utf-8") as f:
        for s in range(2):
            f.write("# Recording started at 2026-07-14T20:00:00\n")
            for k in range(600):
                t = k / FPS
                opp = [[180 - (k * 0.08 if s else 0) + i * 3, 30 + i * 30] for i in range(5)]
                fr = {"t": t, "ball": [110 + 30 * math.sin(k * 0.05), 90],
                      "ballVis": True,
                      "our": [[40 + i * 30, 90, 0.5, i] for i in range(5)],
                      "opp": opp, "cmd": [[10, 10]] * 5,
                      "roles": [2, 32, 33, 12, 61], "arch": s, "ct": 1 if k % 100 < 5 else 0}
                f.write(json.dumps(fr) + "\n")
            f.write(f"# Recording ended at 2026-07-14T20:01:00 — 600 frames\n")
    print("自检日志:", p)
    analyze(p)

if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    if "--selftest" in sys.argv:
        selftest()
    else:
        path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
            os.path.dirname(__file__), "..", "..", "build", "Release", "match_record.jsonl")
        analyze(path)
