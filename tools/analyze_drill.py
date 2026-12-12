# -*- coding: utf-8 -*-
"""双前锋射门单项测试·裁判脚本(2026-07-28)
用法: python tools/analyze_drill.py [match_record.jsonl路径] [--min 最近N分钟]
默认读 build/Release/match_record.jsonl 的最近10分钟。
指标:
  射门尝试  = 球在进攻区(x>150)由我方车触发的东向加速冲刺(>60cm/s)
  射正/进球 = 球到达 x>216 且 y∈[70,110]
  射偏      = 球到达 x>216 但 y 出门框
  回带失误  = 我方车贴球(<13cm)期间球被推向西(vx<-25cm/s 持续>0.3s)  ← 用户铁律
"""
import json, os, sys, time

def pos(v):
    return (v[0], v[1]) if isinstance(v, list) else (v.get('x', 0), v.get('y', 0))

def main():
    path = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('--') else \
        os.path.join(os.path.dirname(__file__), '..', 'build', 'Release', 'match_record.jsonl')
    mins = 10.0
    if '--min' in sys.argv:
        mins = float(sys.argv[sys.argv.index('--min') + 1])

    sz = os.path.getsize(path)
    with open(path, 'rb') as fp:            # 尾部窗口: 90Hz≈每分钟3MB, 富余读
        fp.seek(max(0, sz - int(mins * 6_000_000)))
        lines = fp.read().decode('utf-8', 'ignore').split('\n')[1:]
    frames = []
    for ln in lines:
        ln = ln.strip()
        if ln.startswith('{'):
            try: frames.append(json.loads(ln))
            except Exception: pass
    if not frames:
        print('遥测为空'); return
    tEnd = frames[-1].get('t', 0)
    frames = [f for f in frames if tEnd - f.get('t', 0) <= mins * 60_000]  # t 为 ms
    print(f'分析帧数 {len(frames)}  时长 {(frames[-1]["t"]-frames[0]["t"])/60000:.1f} 分钟')

    shots = ontarget = wide = 0
    backKicks = []           # (时刻s, 球位, 肇事车)
    touch = shotArm = 0      # 触球帧计数 / 冲刺武装
    lastShotT = lastBackT = -9e9
    for k in range(3, len(frames)):
        j = frames[k]; jp = frames[k - 3]
        dt = (j['t'] - jp['t']) / 1000.0
        if dt <= 0: continue
        bx, by = pos(j['ball']); px, py = pos(jp['ball'])
        vx = (bx - px) / dt
        near = -1
        for i in range(5):
            try:
                ox, oy = pos(j['our'][i])
            except Exception: continue
            if ((ox - bx) ** 2 + (oy - by) ** 2) ** 0.5 < 13.0: near = i + 1; break
        if near > 0: touch += 1
        ts = j['t'] / 1000.0
        # 射门尝试: 贴球起脚的东向冲刺(2s 冷却去重)
        if near > 0 and bx > 150 and vx > 60 and ts - lastShotT > 2.0:
            shots += 1; lastShotT = ts; shotArm = 1
        # 射正/射偏: 球压到门线带
        if shotArm and bx > 216:
            if 70 <= by <= 110: ontarget += 1
            else: wide += 1
            shotArm = 0
        if bx < 150: shotArm = 0
        # 回带失误: 贴球期间球持续向西(0.3s 冷却窗内只记一次)
        if near > 0 and vx < -25 and bx < px and ts - lastBackT > 1.5:
            backKicks.append((round(ts % 3600, 1), (round(bx), round(by)), near))
            lastBackT = ts
    mins_eff = max(1e-9, (frames[-1]['t'] - frames[0]['t']) / 60000.0)
    print(f'射门尝试 {shots}  射正(进球带) {ontarget}  射偏 {wide}'
          f'  命中率 {100.0 * ontarget / max(1, ontarget + wide):.0f}%')
    print(f'回带失误 {len(backKicks)} 次 ({len(backKicks)/mins_eff:.1f} 次/分钟), 触球帧 {touch}')
    for t, b, c in backKicks[:12]:
        print(f'  t+{t}s 车{c} 在 {b} 把球往西踢')

if __name__ == '__main__':
    main()
