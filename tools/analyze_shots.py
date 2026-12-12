# -*- coding: utf-8 -*-
"""单车分位置带球射门测试·裁判脚本(2026-07-28)
用法: python tools/analyze_shots.py [--min 最近N分钟] [--car 只统计某车号1-5]
场地摆位协议: 场上只放一辆车+球; 每次把球摆到一个测试点, 车自然执行原链射门;
球静止≥1.2s且无车贴近 = 一次新试射的"摆球"起点。

每次试射输出: 起始球位/区名 | 执行车 | 接近形态(直线/曲线,按路径弯曲率) |
              耗时 | 结果(进球带/射偏/回带失误/停滞超时)
汇总: 分区×结果矩阵 + 直线vs曲线命中率。
"""
import json, os, sys

def pos(v):
    return (v[0], v[1]) if isinstance(v, list) else (v.get('x', 0), v.get('y', 0))

ZONES = [  # (名字, 判定函数)
    ('中路正面',   lambda x, y: x > 130 and 70 <= y <= 110),
    ('上侧翼',     lambda x, y: x > 130 and y > 110 and y <= 150),
    ('下侧翼',     lambda x, y: x > 130 and y < 70 and y >= 30),
    ('上贴边',     lambda x, y: x > 130 and y > 150),
    ('下贴边',     lambda x, y: x > 130 and y < 30),
    ('中场',       lambda x, y: 110 < x <= 130),
]

def zone(x, y):
    for n, f in ZONES:
        if f(x, y): return n
    return f'其他({x:.0f},{y:.0f})'

def main():
    mins = 15.0; onlyCar = 0
    if '--min' in sys.argv: mins = float(sys.argv[sys.argv.index('--min') + 1])
    if '--car' in sys.argv: onlyCar = int(sys.argv[sys.argv.index('--car') + 1])
    path = os.path.join(os.path.dirname(__file__), '..', 'build', 'Release', 'match_record.jsonl')
    if not os.path.exists(path):
        path = os.path.join(os.path.dirname(__file__), '..', 'match_record.jsonl')
    sz = os.path.getsize(path)
    with open(path, 'rb') as fp:
        fp.seek(max(0, sz - int(mins * 6_000_000)))
        lines = fp.read().decode('utf-8', 'ignore').split('\n')[1:]
    F = []
    for ln in lines:
        ln = ln.strip()
        if ln.startswith('{'):
            try: F.append(json.loads(ln))
            except Exception: pass
    if not F: print('遥测为空'); return
    tEnd = F[-1]['t']
    F = [f for f in F if tEnd - f['t'] <= mins * 60_000]
    print(f'分析 {len(F)} 帧, {(F[-1]["t"]-F[0]["t"])/60000:.1f} 分钟\n')

    trials = []
    state = 'idle'          # idle → staged → running
    still = 0; stageBall = None; t0 = 0
    engageCar = 0; engagePos = None; pathLen = 0.0; lastCarP = None; contact = False
    for k in range(1, len(F)):
        j = F[k]; jp = F[k - 1]
        bx, by = pos(j['ball']); pbx, pby = pos(jp['ball'])
        moved = ((bx - pbx) ** 2 + (by - pby) ** 2) ** 0.5
        near = 0; nd = 1e9; np_ = None
        for i in range(5):
            try: cx, cy = pos(j['our'][i])
            except Exception: continue
            if cx is None: continue
            d = ((cx - bx) ** 2 + (cy - by) ** 2) ** 0.5
            if d < nd: nd = d; near = i + 1; np_ = (cx, cy)
        if state in ('idle',):
            if moved < 0.35 and bx > 110 and nd > 20: still += 1
            else: still = 0
            if still >= 100:                      # ≈1.2s@90Hz
                state = 'staged'; stageBall = (bx, by)
        elif state == 'staged':
            if nd < 20 or moved > 1.5:            # 车到了/球被碰 → 开测
                state = 'running'; t0 = j['t']
                engageCar = near; engagePos = np_; pathLen = 0.0; lastCarP = np_
                contact = False
        elif state == 'running':
            if np_ and lastCarP and near == engageCar:
                pathLen += ((np_[0]-lastCarP[0])**2 + (np_[1]-lastCarP[1])**2) ** 0.5
                lastCarP = np_
            if nd < 11: contact = True
            out = None
            if bx > 216: out = '进球带' if 70 <= by <= 110 else '射偏'
            elif bx < 105 and contact: out = '回带失误'
            elif j['t'] - t0 > 25_000: out = '停滞超时'
            else:
                if moved < 0.35 and nd > 20: still += 1
                else: still = 0
                if still >= 180 and contact: out = '停滞'   # 碰过球又停2s
            if out:
                straight = 999.0
                if engagePos and stageBall:
                    disp = ((stageBall[0]-engagePos[0])**2 + (stageBall[1]-engagePos[1])**2) ** 0.5
                    straight = pathLen / max(1e-6, disp)
                trials.append({
                    'zone': zone(*stageBall), 'ball': stageBall, 'car': engageCar,
                    'curve': '曲线' if straight > 1.25 else '直线',
                    'secs': (j['t'] - t0) / 1000.0, 'out': out})
                state = 'idle'; still = 0
    if onlyCar: trials = [t for t in trials if t['car'] == onlyCar]
    if not trials: print('未切分出任何试射(检查: 摆球后是否静置了1.2秒?)'); return
    print(f'{"区域":<10}{"球位":<12}{"车":<4}{"形态":<6}{"耗时s":<8}结果')
    for t in trials:
        print(f'{t["zone"]:<10}({t["ball"][0]:.0f},{t["ball"][1]:.0f})    '
              f'{t["car"]:<4}{t["curve"]:<6}{t["secs"]:<8.1f}{t["out"]}')
    print('\n── 分区汇总 ──')
    zs = {}
    for t in trials:
        z = zs.setdefault(t['zone'], {'n': 0, '进': 0, '偏': 0, '回': 0, '停': 0, 'tt': 0.0})
        z['n'] += 1; z['tt'] += t['secs']
        if t['out'] == '进球带': z['进'] += 1
        elif t['out'] == '射偏': z['偏'] += 1
        elif t['out'] == '回带失误': z['回'] += 1
        else: z['停'] += 1
    for name, z in zs.items():
        print(f'{name:<10} 试{z["n"]}次: 进{z["进"]} 偏{z["偏"]} 回带{z["回"]} 停滞{z["停"]}'
              f'  命中率{100.0*z["进"]/z["n"]:.0f}%  平均耗时{z["tt"]/z["n"]:.1f}s')
    for m in ('直线', '曲线'):
        ts = [t for t in trials if t['curve'] == m]
        if ts:
            g = sum(1 for t in ts if t['out'] == '进球带')
            print(f'{m}接近: {len(ts)}次, 命中率 {100.0*g/len(ts):.0f}%')

if __name__ == '__main__':
    main()
