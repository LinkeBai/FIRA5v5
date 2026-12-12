"""13取7 标准动作 真机轨迹分析

用法:
    python analyze.py                 # 分析 exe 目录 std13_runs/ 下最新一次
    python analyze.py run_xxx.csv ... # 指定一次或多次(多次时额外输出汇总表), 支持通配符
    python analyze.py all             # std13_runs/ 下全部, 输出汇总表

输出: 同名 .svg 轨迹图(浏览器打开) + 终端报告。
坐标为旧决策内部系: 我方视角, 对方球门在右(x=220), y 向上, 单位 cm。
"""
import csv, glob, math, os, sys

PTS = {chr(65 + i): p for i, p in enumerate([
    (55, 150), (55, 120), (55, 60), (55, 30), (110, 150), (110, 120), (110, 90),
    (110, 60), (110, 30), (165, 150), (165, 120), (165, 60), (165, 30)])}
CAR_HALF = 3.75          # 7.5cm 方车
TOUCH = 2 * CAR_HALF + 1  # 中心距小于此值 ≈ 蹭到障碍车(两车贴边+1cm 余量)
_HERE = os.path.dirname(os.path.abspath(__file__))
RUNS_DIR = os.path.join(_HERE, "std13_runs") if os.path.isdir(os.path.join(_HERE, "std13_runs")) or os.path.exists(os.path.join(_HERE, "FIRA5V5.exe")) else os.path.join(_HERE, "..", "..", "build", "Release", "std13_runs")


def load(path):
    meta, order, rows = {}, [], []
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    body = []
    for ln in lines:
        if ln.startswith("# points="):
            for kv in ln[2:].split():
                k, v = kv.split("=", 1)
                meta[k] = v
        elif ln.startswith("# order"):
            for tok in ln.split()[2:]:
                x, y, c = tok.split(":")
                order.append((float(x), float(y), int(c)))
        else:
            body.append(ln)
    for r in csv.DictReader(body):
        rows.append({k: float(v) for k, v in r.items()})
    return meta, order, rows


def name_of(x, y):
    for n, (px, py) in PTS.items():
        if abs(px - x) < 0.5 and abs(py - y) < 0.5:
            return n
    return "?"


def analyze(path, verbose=True):
    meta, order, rows = load(path)
    if not rows:
        print(f"{path}: 没有数据(球始终没识别到?)")
        return None
    obs = [(x, y) for (x, y, _) in order[1:-1]]
    t_end = rows[-1]["t"]
    res = {"file": os.path.basename(path), "points": meta.get("points", "?"), "r2": meta.get("r2", "?")}

    # 各障碍阶段: obj=k 表示正在绕第 k 个(1..7), obj=8 表示射门阶段
    stages = []
    for k in range(1, len(obs) + 1):
        seg = [r for r in rows if int(r["obj"]) == k]
        if not seg:
            stages.append(None)
            continue
        ox, oy = obs[k - 1]
        dmin = min(math.hypot(r["x"] - ox, r["y"] - oy) for r in seg)
        stages.append({"k": k, "name": name_of(ox, oy), "clock": order[k][2],
                       "t0": seg[0]["t"], "t1": seg[-1]["t"], "dmin": dmin})
    circled = sum(1 for r in rows if int(r["obj"]) > len(obs)) > 0
    shoot = [r for r in rows if int(r["obj"]) > len(obs)]
    goal = any(r["bx"] > 216 and 70 < r["by"] < 110 for r in rows)
    t_goal = next((r["t"] for r in rows if r["bx"] > 216 and 70 < r["by"] < 110), None)

    # 全程离任意障碍最近距离(含非当前目标的"路过"障碍)
    touches = []
    for n, (ox, oy) in ((name_of(x, y), (x, y)) for x, y in obs):
        d = [(math.hypot(r["x"] - ox, r["y"] - oy), r["t"]) for r in rows]
        dm, tm = min(d)
        if dm < TOUCH:
            touches.append((n, dm, tm))
    # 绕障途中球被碰: 射门阶段前球移动 >3cm
    b0 = (rows[0]["bx"], rows[0]["by"])
    pre = [r for r in rows if int(r["obj"]) <= len(obs)]
    ball_moved = max((math.hypot(r["bx"] - b0[0], r["by"] - b0[1]) for r in pre), default=0) > 3
    lost = sum(1 for r in rows if not r["seen"])
    lost_ball = sum(1 for r in rows if not r["ballSeen"])

    res.update(circled=circled, goal=goal, t_goal=t_goal, t_end=t_end, touches=len(touches),
               ball_moved=ball_moved, lost=lost / len(rows), lost_ball=lost_ball / len(rows),
               t_circle=shoot[0]["t"] if shoot else None)

    if verbose:
        print(f"\n=== {res['file']}  点位 {res['points']}  r2={res['r2']}  共 {len(rows)} 帧 {t_end:.1f}s")
        print(" 序  点  绕向   开始    用时   离障碍中心最近")
        for s in stages:
            if s is None:
                continue
            flag = "  ⚠ 蹭车?" if s["dmin"] < TOUCH else ""
            print(f" #{s['k']}  {s['name']}  {'逆' if s['clock'] == 1 else '顺'}   {s['t0']:5.1f}s  {s['t1'] - s['t0']:5.1f}s   {s['dmin']:5.1f}cm{flag}")
        print(f" 绕完 7 个: {'是, 用时 %.1fs' % res['t_circle'] if circled else '否(卡在第 %d 个)' % max(int(r['obj']) for r in rows)}")
        print(f" 进球: {'是, %.1fs' % t_goal if goal else '否'}")
        if touches:
            print(" ⚠ 疑似蹭到障碍: " + ", ".join(f"{n}({d:.1f}cm@{t:.1f}s)" for n, d, t in touches))
        if ball_moved:
            print(" ⚠ 射门前球就被碰动了(违规风险)")
        if res["lost"] > 0.05:
            print(f" ⚠ 执行车丢识别 {res['lost']:.0%} 帧(检查采色/光照)")
        if res["lost_ball"] > 0.05:
            print(f" ⚠ 球丢识别 {res['lost_ball']:.0%} 帧")
        svg(path, obs, order, rows, stages)
    return res


def svg(path, obs, order, rows, stages):
    S = 3
    X = lambda x: 10 + x * S
    Y = lambda y: 30 + (180 - y) * S
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{220 * S + 20}" height="{180 * S + 40}" '
         f'font-family="sans-serif" font-size="13"><rect width="100%" height="100%" fill="white"/>',
         f'<text x="10" y="18">{os.path.basename(path)}  (颜色: 蓝=开始 → 红=结束; 橙线=球)</text>',
         f'<rect x="{X(0)}" y="{Y(180)}" width="{220 * S}" height="{180 * S}" fill="#eef7ee" stroke="black"/>',
         f'<line x1="{X(220)}" y1="{Y(70)}" x2="{X(220)}" y2="{Y(110)}" stroke="green" stroke-width="6"/>']
    sel = {name_of(x, y) for x, y in obs}
    for n, (x, y) in PTS.items():
        c = "#d33" if n in sel else "#ccc"
        o.append(f'<circle cx="{X(x)}" cy="{Y(y)}" r="{CAR_HALF * S}" fill="{c}"/>'
                 f'<text x="{X(x) + 14}" y="{Y(y) - 8}">{n}</text>')
    for s in stages:
        if s:
            x, y = obs[s["k"] - 1]
            o.append(f'<text x="{X(x) - 14}" y="{Y(y) + 28}" fill="blue" font-weight="bold">#{s["k"]}{"逆" if s["clock"] == 1 else "顺"}</text>')
    n = len(rows)
    for i, r in enumerate(rows):
        t = i / max(1, n - 1)
        col = f"rgb({int(40 + 210 * t)},{int(90 * (1 - t))},{int(230 * (1 - t))})"
        o.append(f'<circle cx="{X(r["x"]):.1f}" cy="{Y(r["y"]):.1f}" r="1.4" fill="{col}"/>')
    o.append('<polyline fill="none" stroke="orange" stroke-width="2" points="' +
             " ".join(f'{X(r["bx"]):.1f},{Y(r["by"]):.1f}' for r in rows[::2]) + '"/>')
    o.append("</svg>")
    out = os.path.splitext(path)[0] + ".svg"
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(o))
    print(f" 轨迹图: {out}")


def main():
    files = []
    for a in sys.argv[1:]:   # Windows 命令行不展开通配符, 这里自己展开
        files += sorted(glob.glob(a)) or [a]
    if len(sys.argv) == 2 and sys.argv[1] == "all":
        files = sorted(glob.glob(os.path.join(RUNS_DIR, "run_*.csv")))
    if not files:
        cands = sorted(glob.glob(os.path.join(RUNS_DIR, "run_*.csv")))
        if not cands:
            print(f"没找到轨迹: {os.path.abspath(RUNS_DIR)}")
            return
        files = [cands[-1]]
    res = [r for r in (analyze(f, verbose=True) for f in files) if r]
    if len(res) > 1:
        ok = [r for r in res if r["circled"] and r["goal"] and not r["ball_moved"]]
        clean = [r for r in ok if r["touches"] == 0]
        print(f"\n=== 汇总 {len(res)} 趟: 合规成功 {len(ok)}  其中零蹭车 {len(clean)}"
              + (f"  平均用时 {sum(r['t_goal'] for r in ok) / len(ok):.1f}s" if ok else ""))
        for r in res:
            print(f"  {r['file']}  {r['points']}  绕完={'Y' if r['circled'] else 'N'} 进球={'Y' if r['goal'] else 'N'} "
                  f"蹭车={r['touches']} 碰球={'Y' if r['ball_moved'] else 'N'} 丢帧={r['lost']:.0%}")


if __name__ == "__main__":
    main()
