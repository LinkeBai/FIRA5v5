#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""进化驱动器(进程隔离版) —— 世界决策模型的"数据库"生产线。

为什么在 Python 外层驱动:
  旧引擎有函数级 static(bestManager ii / EndProcess time 等), 同一进程内跨场
  残留 → 同基因两次评估结果不同(实锤见 match_sim.cpp eval-one 注释)。
  每次评估 spawn 一个全新 match_sim.exe 进程 = 洁净宇宙, 且天然多核并行。

v2 重设计(2026-07-15, 治"新基线两连败"的三个根因):
  1. 训练种子每代轮换(500+gen*37) —— run1 赢在隐式正则, 固定池=run2 背题教训;
  2. 每代验证 top-3 而非只验证训练冠军 —— 训练池噪声下真最优常排 2/3 名;
  3. faithful 同池对照锚 + 决赛门 —— 历史最佳按 Δ(候选-忠实,同种子池) 记,
     终局在第三个全新池(900)打加倍局数, Δval>0 且 Δfinal>5 才上位,
     不达标写 .rejected.ini 留档, 绝不污染在役档。

用法:
  python evolve_driver.py maximin [代数] [种群] [并行数]     # 联赛无短板冠军
  python evolve_driver.py style K [代数] [种群] [并行数]     # 风格 K 特化(全时注入)
  python evolve_driver.py style-dep K [代数] [种群] [并行数] # ★train=deploy★
      候选按实战部署路径评估: 注册到对应原型+自适应开(感知门控+进攻相位门+速度层)。
      依据 2026-07-15 终验: 全时进化的龟缩克星决赛+83.6 但部署-11.7(训练赢在
      防守基因, 部署的进攻相位门恰好把防守相位扔回忠实)——评估条件必须=部署条件。
      Δ 的对照锚仍是纯忠实(自适应关), 即"勾选框开 vs 关"的真部署决策。
产物:
  maximin   → tests/match_sim/league_champion.txt       (通过决赛门才写)
  style K   → tests/match_sim/profile_style<K>.ini      (通过决赛门才写)
  style-dep → tests/match_sim/profile_style<K>dep.ini   (通过决赛门才写)
  未过门 → 同名 .rejected.ini (含全部对照数据, 供分析)
"""
import subprocess, sys, os, re, itertools
try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

# FIRA_SIM_EXE 覆盖(L2 战役预演用): 相对路径按驱动器启动目录(=仓库根)解析。
# 绝对化: Windows CreateProcess 对"相对路径+正斜杠"的 exe 解析不稳(实锤 07-18)。
EXE = os.path.abspath(os.environ.get("FIRA_SIM_EXE",
                      os.path.join(os.path.dirname(__file__), "match_sim.exe")))
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
STYLES = 5
# 基因空间 v3(2026-07-15): +2 站位基因(fullbackX 后卫线x / guardMidX 大禁区护球线x)
# ——失败回放v1阴性结果实锤: 失球多为站位级失败, 速度系数基因够不着。
KEYS = ["endVXishu", "windupFrames", "shootLoops", "approachGain",
        "fullbackSpeed", "goalieSpeed", "goalieMoveSpeed", "fullbackX", "guardMidX",
        # 基因空间 v4(2026-07-16 晚) = 站位表基因组 L1: 防守带/巡逻线/协助埋伏
        # ——参数级(速度/系数)天花板实锤后, 把"站哪儿"提为基因(行为骨架坐标)。
        "guardUpBandLo", "guardUpBandHi", "guardDnBandLo", "guardDnBandHi",
        "vertGuardUpY", "vertGuardDnY", "vertGuardXLim",
        "assistLagX", "assistLagY", "assistShootDist", "assistShootDistNear",
        # 基因空间 v5(2026-07-24 第四批): v4 全攻全守手调常数→基因(默认=当日
        # 真机手调值; 全部仅 guardBallSide>0.5 时被消费, 候选恒门开)
        "pressShallow", "pressDeep", "pressMaxUp", "pressMaxDn", "pressFloorDn",
        "sinkOffset", "pushCap", "atkDepth", "atkSideOff", "atkArmX", "atkOppBack"]
FAITHFUL = [1.1, 48, 5, 1.2, 80, 75, 75, 20, 38,
            87, 133, 48, 92, 133, 47, 35, 35, 30, 40, 32,
            14, 26, 72, 60, 44, 5, 58, 48, 25, 115, 3]
# fullbackX 下界 16: 规程红线——门区深15cm, 双后卫中心≤15 即"门区>1防守"判点球
# (规11.1); 旧设计 x=20 合法但仅剩1台余量(禁区防守=双后卫+门将=3, >3才罚)。
# 裁判器(match_sim)已把违规变成真判罚, 此处收界=省搜索空间, 双保险。
# L1 界设计: 带上/下界区间互不重叠(构造上不可能翻转); vertGuardXLim≤40<禁区41 红线。
LO = [0.80, 10, 1, 0.90, 50, 50, 50, 16, 25,  70, 110, 35, 75, 115, 30, 25, 20, 15, 25, 20,
       6, 16,  50, 45, 39, 0, 38, 30, 10, 100, 2]
HI = [1.60, 80, 8, 1.60, 110, 110, 110, 60, 80,  100, 150, 65, 105, 150, 65, 40, 55, 45, 55, 45,
      30, 45, 100, 85, 55, 12, 75, 70, 45, 140, 4]
INT_GENES = {1, 2}

# 确定性 LCG(与 C++ 侧一致的可复现原则)
class Rng:
    def __init__(self, seed): self.s = (seed * 2654435761 + 12345) & 0xFFFFFFFF
    def uni(self, a, b):
        self.s = (self.s * 1664525 + 1013904223) & 0xFFFFFFFF
        return a + (b - a) * ((self.s >> 8) & 0xFFFFFF) / 16777216.0

def mutate(g, rng, sigma):
    c = list(g)
    # len(c) 而非硬编码维数: v3 扩基因时此处曾漏改(range(7)), 新基因全程冻结在
    # 忠实值 → 整场战役逐位复现旧结果(2026-07-15 实锤教训)
    for i in range(len(c)):
        span = HI[i] - LO[i]
        c[i] += rng.uni(-1, 1) * sigma * span * 0.15
        c[i] = max(LO[i], min(HI[i], c[i]))
        if i in INT_GENES: c[i] = round(c[i])
    return c

# 策略矩阵布局常量(与 Tunables.hpp 镜像, 两处必须同步改):
# v3 档(2026-07-24 第四批) 31 行×12 列 + 31 偏置 = 403 维;
# v2 档(r20-r71) 20 行 = 260 维; v1 档(r5-r19) 9 行 = 117 维。
POLICY_FEAT, POLICY_OUT, POLICY_OUT_V2, POLICY_OUT_LEGACY = 12, 31, 20, 9
POLICY_GENES = POLICY_OUT * POLICY_FEAT + POLICY_OUT                  # 403
POLICY_GENES_V2 = POLICY_OUT_V2 * POLICY_FEAT + POLICY_OUT_V2         # 260
POLICY_GENES_LEGACY = POLICY_OUT_LEGACY * POLICY_FEAT + POLICY_OUT_LEGACY   # 117

POLICY = False       # hof-policy 模式置 True: 基因=403维条件化策略矩阵(W 31×12 + b 31)
STATIC_LAYER = None  # L2 静层 {键:值}(合体档静态键, 全盲回落点); None=纯忠实静层

def load_static_layer(path):
    """读静层档(L1 名人堂档/champion_params 等)的静态键 → {key: value}。
    只认 KEYS 里的键(round/valDelta 等元数据自然忽略); 缺键=忠实(引擎侧补)。
    拒载(2026-07-18 对抗审查修复): policy 档不能作静层(矩阵会被无声剥离,
    空静层却打"对照锚=静层"横幅=整场白跑); 零静态键=垃圾档。两者硬失败。"""
    d = {}
    for ln in open(path):
        k, _, v = ln.partition("=")
        k = k.strip()
        if k == "policy" and float(v) != 0:
            sys.exit(f"✘ 静层档 {path} 是 policy 矩阵档: 矩阵不能作静层, "
                     f"请传 L1 静态档(如 tests/match_sim/hall/hof_r31.ini)或 'faithful'")
        if k in KEYS:
            d[k] = float(v)
    if not d:
        sys.exit(f"✘ 静层档 {path} 不含任何静态键(0/{len(KEYS)}): 拒载")
    return d

def write_params(g, path):
    with open(path, "w") as f:
        if POLICY:
            # L2 合体档: 静层键在前(L1 站位签名, conf=0 全盲回落点) + policy=1 头
            # + p0..p259(match_sim loadParamFile 按 p 键计数识别布局, 维数不明拒载
            # ——半个大脑比没有大脑危险)
            if STATIC_LAYER:
                for k in KEYS:
                    if k in STATIC_LAYER:
                        f.write(f"{k}={STATIC_LAYER[k]:.4f}\n")
            # r66+ 固定键(非基因): v4 全攻全守防守门——门前双卫线随球退+拦截手
            # 压球路+引擎级禁区名额帽。候选恒门开, 在新地形上进化调参; 历史堂员
            # 档无此键=门关, 保持各自成档时的真实行为。load_static_layer 不认
            # 此键(不在 KEYS), 不会渗入静层。
            f.write("guardBallSide=1\n")
            f.write("policy=1\n")
            # 布局版本标记(审查修复): 加载器凭它识破"恰在 p116 后截断的 260 档
            # 被误判旧 117 档"——行9权重变身偏置的静默灾难
            f.write(f"policyRows={POLICY_OUT}\n")
            for i, v in enumerate(g):
                f.write(f"p{i}={v:.5f}\n")
        else:
            for k, v in zip(KEYS, g):
                f.write(f"{k}={v:.4f}\n")

def init_policy_genome():
    """切换到 260 维策略矩阵基因空间(hof-policy 模式; L2 动静统一 2026-07-18)。
    行0-8=参数行(=旧117维空间), 行9-19=站位行(L1 骨架的 conf 门控动态增量)。
    界: 行 r 的权重 ±span_r/6(12 列求和最坏±2·span, conf 与 φ∈[-1,1] 再压一半,
    引擎侧还有硬钳制——三重保险), 偏置 ±span_r/4。全零基因≡恒静层;
    静层=忠实时即恒忠实(锚点)。"""
    global POLICY, FAITHFUL, LO, HI, INT_GENES
    POLICY = True
    spans = [hi - lo for lo, hi in zip(LO, HI)]      # 20 维静态表全跨度
    assert len(spans) == POLICY_OUT, "基因空间应为 v5=31 维静态表(与 KEYS/LO/HI 同步)"
    lo, hi = [], []
    for r in range(POLICY_OUT):
        lo += [-spans[r] / 6] * POLICY_FEAT
        hi += [+spans[r] / 6] * POLICY_FEAT
    for r in range(POLICY_OUT):
        lo.append(-spans[r] / 4)
        hi.append(+spans[r] / 4)
    FAITHFUL = [0.0] * POLICY_GENES
    LO, HI = lo, hi
    INT_GENES = set()

def eval_jobs(jobs, par):
    """jobs: list of (tag, argv[, extra_env]). 并行跑, 返回 ({tag: fitness}, {tag: 原始行}).
    ★失败即中止(2026-07-18 对抗审查修复)★ 无 FIT 行/非零退出码不再记 -1e9 冒充
    分数: 基线/锚侧(996/998)作业一旦静默失败, 决赛门 Δ 会变天文数字自动放行,
    损坏轮直接污染名人堂。进程隔离+确定性种子使重跑廉价, fail-stop 无副作用。"""
    out, lines, queue = {}, {}, list(jobs)
    running = []
    while queue or running:
        while queue and len(running) < par:
            job = queue.pop(0)
            tag, argv = job[0], job[1]
            jenv = None
            if len(job) > 2 and job[2]:
                jenv = dict(os.environ); jenv.update(job[2])
            # eval-one 输出含中文(ARCH 行), Windows 默认 GBK 解码会炸 → 显式 UTF-8
            p = subprocess.Popen(argv, cwd=ROOT, stdout=subprocess.PIPE, text=True,
                                 encoding="utf-8", errors="replace", env=jenv)
            running.append((tag, p, argv))
        tag, p, argv = running.pop(0)
        raw = p.stdout.read().strip().splitlines()
        rc = p.wait()
        fit = None
        for ln in raw:
            if ln.startswith("FIT "):
                fit = float(ln.split()[1]); lines[tag] = ln; break
        if fit is None or rc != 0:
            raise RuntimeError(f"评估作业失败 tag={tag} rc={rc} argv={argv} "
                               f"输出尾={raw[-3:] if raw else '(空)'}")
        out[tag] = fit
    return out, lines

def fitness_of(g, idx, styles, seed0, n, frames, deploy_arch=None):
    """构造该基因在指定风格集上的评估 job 列表.
    deploy_arch 非 None → train=deploy: 参数注册到该原型走自适应链, 而非全时注入."""
    pf = os.path.join(os.path.dirname(__file__), f"_cand{idx}.ini")
    write_params(g, pf)
    extra = [str(deploy_arch)] if deploy_arch is not None else []
    return [(f"{idx}:{k}",
             [EXE, "eval-one", pf, str(k), str(seed0), str(n), str(frames)] + extra)
            for k in styles]

def min_over(res, idx, styles):
    return min(res[f"{idx}:{k}"] for k in styles)

# 风格→部署原型(OppArchetype): 3龟缩→2Turtle, 4莽攻→1AllOut, 5高压→1AllOut,
# 6上翼→3WingUp (莽攻感知"高压"占比0%已实锤; 高压/上翼是新造陪练)
ARCH_OF_STYLE = {3: 2, 4: 1, 5: 1, 6: 3}

def main_gauntlet():
    """★研究线C: 失败回放引导进化(2026-07-15)★ fitness=失球情境库复败率(取负)。
    题库按 题号%5 分池: 训练{0,1,2}(每代轮换其二, 防背题)/验证{3}/测试{4}。
    决赛门: 测试池 Δ复败率>2pt(≈2σ@1300题) 且 Δ验证>0; 另报整场 fitness 权衡
    (防守特化不能以整场崩盘为代价)。产物: gauntlet_champion.ini / .rejected.ini"""
    GEN = int(sys.argv[2]) if len(sys.argv) > 2 else 6
    POP = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    PAR = int(sys.argv[4]) if len(sys.argv) > 4 else 6
    TRAIN_CAP, VAL_CAP, TEST_CAP = 400, 600, 1300
    rng = Rng(20260715)
    def gjobs(g, idx, rems, cap):
        pf = os.path.join(os.path.dirname(__file__), f"_cand{idx}.ini")
        write_params(g, pf)
        return [(f"{idx}:g", [EXE, "eval-gauntlet", pf, "5", rems, str(cap)])]

    pop = [list(FAITHFUL)] + [mutate(FAITHFUL, rng, 1.0) for _ in range(POP - 1)]
    print(f"════ 失败回放引导进化: {GEN}代×{POP}种群, 训练{TRAIN_CAP}题/代(轮换), 并行{PAR} ════")
    fres, flines = eval_jobs([("998:g", [EXE, "eval-gauntlet", "faithful", "5", "3", str(VAL_CAP)])], PAR)
    faith_val = fres["998:g"]
    print(f"  忠实基线·验证池(rem3) = {faith_val:+.2f} ({flines.get('998:g','')})")

    best, best_dval = list(FAITHFUL), 0.0
    valcache = {tuple(FAITHFUL): faith_val}
    for gen in range(GEN):
        rems = ["01", "02", "12"][gen % 3]     # 训练子池每代轮换(防背题)
        jobs = list(itertools.chain.from_iterable(
            gjobs(g, i, rems, TRAIN_CAP) for i, g in enumerate(pop)))
        res, _ = eval_jobs(jobs, PAR)
        fits = sorted(((res[f"{i}:g"], i) for i in range(POP)), reverse=True)
        vjobs, pending = [], []
        for rank in range(min(3, POP)):
            g = pop[fits[rank][1]]
            key = tuple(g)
            if key in valcache or any(k == key for k, _ in pending): continue
            idx = 990 + rank
            vjobs += gjobs(g, idx, "3", VAL_CAP)
            pending.append((key, idx))
        if vjobs:
            vres, _ = eval_jobs(vjobs, PAR)
            for key, idx in pending:
                valcache[key] = vres[f"{idx}:g"]
        line = []
        for rank in range(min(3, POP)):
            g = pop[fits[rank][1]]
            dval = valcache[tuple(g)] - faith_val
            line.append(f"#{fits[rank][1]}训{fits[rank][0]:+.1f}/Δ验{dval:+.1f}")
            if dval > best_dval:
                best_dval, best = dval, list(g)
        print(f"  G{gen} (池{rems}) top3: {'  '.join(line)}  历史最佳Δ验={best_dval:+.2f}")
        champ, elite2 = pop[fits[0][1]], pop[fits[1][1]]
        sigma = 0.7 ** gen
        pop = [list(champ), list(elite2)] + \
              [mutate(champ if rng.uni(0, 1) < 0.5 else elite2, rng, sigma)
               for _ in range(POP - 2)]

    print(f"── 决赛门(测试池 rem4, ≤{TEST_CAP} 题) + 整场权衡 ──")
    cres, cl = eval_jobs(gjobs(best, 997, "4", TEST_CAP), PAR)
    bres, bl = eval_jobs([("996:g", [EXE, "eval-gauntlet", "faithful", "5", "4", str(TEST_CAP)])], PAR)
    dfinal = cres["997:g"] - bres["996:g"]
    print(f"  冠军: {cl.get('997:g','?')}")
    print(f"  忠实: {bl.get('996:g','?')}")
    pf997 = os.path.join(os.path.dirname(__file__), "_cand997.ini")
    tres, tl = eval_jobs([("t1", [EXE, "eval-one", pf997, "0", "900", "10", "2250"]),
                          ("t0", [EXE, "eval-one", "faithful", "0", "900", "10", "2250"])], PAR)
    dmatch = tres["t1"] - tres["t0"]
    print(f"  整场权衡(vs原版@900, 20局): 冠军 {tres['t1']:+.1f} vs 忠实 {tres['t0']:+.1f} (Δ{dmatch:+.1f})")
    blessed = (best_dval > 0.0) and (dfinal > 2.0)
    print(f"  Δ验={best_dval:+.2f}pt Δ测={dfinal:+.2f}pt → {'✔ 上位' if blessed else '✘ 拒绝(留档)'}")
    out = os.path.join(os.path.dirname(__file__),
                       "gauntlet_champion" + (".ini" if blessed else ".rejected.ini"))
    write_params(best, out)
    with open(out, "a") as f:
        f.write(f"valDelta={best_dval:.3f}\ntestDelta={dfinal:.3f}\nmatchDelta={dmatch:.3f}\n")
    print(f"已写 {out}")

def main_hof():
    """★名人堂联赛协同进化(世界模型v2, 2026-07-15 深夜)★
    用户指令: 泛化对象必须包括老引擎变体(锚点永不下岗), 防进化遗忘+防剪刀石头布
    循环(AlphaStar league 两条精髓)。
    对手池 = 锚点风格(训练用 0原版/3龟缩/5高压 三根; 决赛用全 7 风格)
           + hall/ 目录里的历代冠军(selfplay 模式对打, 可交换上下文保证零污染)。
    fitness = maximin(全池最差项)——冠军必须无短板。
    每轮: 进化 GEN×POP → 三池门(轮换训练/固定验证700/决赛900) → 过门者入堂
    hall/hof_r<k>.ini 并成为下一轮对手; 未过门则联赛提前收官(诚实停机)。
    用法: python evolve_driver.py hof [轮数=4] [GEN=6] [POP=10] [PAR=6]"""
    R   = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    GEN = int(sys.argv[3]) if len(sys.argv) > 3 else 6
    POP = max(int(sys.argv[4]) if len(sys.argv) > 4 else 10, 2)   # 精英保留取 top2, 下限2
    PAR = int(sys.argv[5]) if len(sys.argv) > 5 else 6
    # 赛制取舍(2026-07-16 用户二次指令: "不一定真跑十分钟, 以数据量优先"):
    # 回到 20局×90s 的实测噪声下限协议; 半场易边/规则6/裁判全保留(已内置,
    # match_sim 在 frames/2 自动易边, 任何时长都成立)。10分钟整场制留作
    # 决赛门可选加严项(需要时把 EF 临时提到 15000)。
    N, EF = 10, 2250                       # 风格对手: 10种子×2边=20局
    NSP = 20                               # 自博弈对手: 20局(开球权逐场交替)
    # 训练池=决赛池=全7风格。⚠首战教训(2026-07-15夜): 训练只用3锚点(0/3/5)时
    # 冠军对没训过的莽攻崩-162被maximin处决(Δ验+125但Δ决-28)——训练/决赛分布差
    # 是玻璃大炮制造机, 省训练成本的正确方式是减代数而非减风格。
    TRAIN_STYLES = FINAL_STYLES = [0, 1, 2, 3, 4, 5, 6]
    hall_dir = os.path.join(os.path.dirname(__file__), "hall")
    os.makedirs(hall_dir, exist_ok=True)
    # 忠实基线="0号堂员"常驻对手池(2026-07-16, 演示实锤的门真空修复):
    # 此前 maximin 只保证"最差格全池最优", 忠实本身不在池里 → r5 直接对决
    # 输忠实 5:10 仍能入堂。现在每代冠军必须正面打赢进化起点。
    hall = ["faithful"]
    # 数值序(2026-07-18 对抗审查修复): 字典序把 hof_r9 排在 hof_r19/r49 之后,
    # "取最新堂员当种子"实取最老的 r6-r9——种子机制要修的问题原样复发。
    hall += sorted((os.path.join(hall_dir, f) for f in os.listdir(hall_dir)
                    if f.endswith(".ini")),
                   key=lambda p: int(re.search(r"(\d+)", os.path.basename(p)).group(1)))
    rng = Rng(20260716)

    def pool_jobs(g, idx, styles, seed0, n, nsp, blind=False):
        """一个候选的全池评估 job 集: 风格对手走 eval-one, 名人堂走 selfplay。"""
        pf = os.path.join(os.path.dirname(__file__), f"_cand{idx}.ini")
        write_params(g, pf)
        jobs = [(f"{idx}:s{k}", [EXE, "eval-one", pf, str(k), str(seed0), str(n), str(EF)])
                for k in styles]
        jobs += [(f"{idx}:h{j}", [EXE, "selfplay", pf, h, str(seed0), str(nsp), str(EF)])
                 for j, h in enumerate(hall)]
        if blind:
            # 境界考格(2026-07-16 用户定义): 全盲也能赢——①100%盲整场打原版;
            # ②木桩速攻(风格7零轮速站桩+100%盲, 空场必须进球, 原地打转=不及格)。
            # 两格直接入 maximin: 盲格不赢, 冠军无效。
            B = {"FIRA_DROPOUT": "100"}
            jobs.append((f"{idx}:b0", [EXE, "eval-one", pf, "0", str(seed0), str(n), str(EF)], B))
            jobs.append((f"{idx}:b7", [EXE, "eval-one", pf, "7", str(seed0), str(n), str(EF)], B))
        return jobs

    def pool_min(res, idx, styles):
        pref = f"{idx}:"
        return min(v for k, v in res.items() if k.startswith(pref))

    def load_policy_genome(path):
        """读堂员档为 260 维基因(仅 policy=1 档; 静态 Tunables 档返回 None)。
        旧 117 维档(r5-r19)自动升维: W 行0-8 行主序平坦下标两代相同, 偏置
        p108+r → 240+r, 行9-19 全零(=旧行为在新表示下的特例)。维数不明=None。
        注意: 作种子时其增量将骑在当前静层上(与其原生忠实基线不同)——作对手时
        仍从原档加载, 历史行为逐位保真。堂员不只是对手, 也是育种种子(2026-07-16:
        完备世界首轮从零起步一轮即收官——现任强者的基因白白闲置在对手席上)。"""
        try:
            ps, isp, rows = {}, False, None
            for ln in open(path):
                k, _, v = ln.partition("=")
                k = k.strip()
                if k == "policy": isp = (float(v) != 0)
                elif k == "policyRows": rows = int(float(v))
                elif k.startswith("p") and k[1:].isdigit():
                    i = int(k[1:])
                    if i >= POLICY_GENES: return None   # 越界 p 键=超维档, 拒作种子
                    ps[i] = float(v)
            if not isp: return None
            # 三代布局(2026-07-24 升维): 31行/403 · 20行/260 · 9行/117。
            # policyRows 声明优先(截断档防线), 无声明按键数; W 行主序平坦前缀
            # 跨代同位, 偏置段整体平移; 缺失行零填充=conf增量恒零。
            if rows is not None and rows not in (POLICY_OUT, POLICY_OUT_V2, POLICY_OUT_LEGACY):
                return None
            g = [0.0] * POLICY_GENES
            W_NEW = POLICY_OUT * POLICY_FEAT                 # 新偏置段起点
            src_rows = None
            if (rows == POLICY_OUT or rows is None) and len(ps) == POLICY_GENES:
                src_rows = POLICY_OUT
            elif (rows in (POLICY_OUT_V2, None)
                  and len(ps) == POLICY_GENES_V2 and max(ps) < POLICY_GENES_V2):
                src_rows = POLICY_OUT_V2
            elif (rows in (POLICY_OUT_LEGACY, None)
                  and len(ps) == POLICY_GENES_LEGACY and max(ps) < POLICY_GENES_LEGACY):
                src_rows = POLICY_OUT_LEGACY
            else:
                return None
            W_SRC = src_rows * POLICY_FEAT                   # 源 W 段末
            for i, v in ps.items():
                g[i if i < W_SRC else W_NEW + (i - W_SRC)] = v
            return g
        except Exception:
            return None

    def load_static_genome(path):
        """读静态堂员档为 len(KEYS) 维基因(policy 档返回 None)。
        按键名回填, 缺键=忠实默认——旧 9 键档(r1-r5)在基因空间 v4(20维)下
        自动升维: 新增站位基因取忠实值, 语义不变。"""
        try:
            d = {}
            for ln in open(path):
                k, _, v = ln.partition("=")
                k = k.strip()
                if k == "policy" and float(v) != 0: return None
                if k in KEYS: d[k] = float(v)
            if not d: return None
            return [d.get(k, FAITHFUL[i]) for i, k in enumerate(KEYS)]
        except Exception:
            return None

    champion = list(FAITHFUL)
    fails = 0                        # 连续未过门轮数(容2轮: 换随机轨迹重试一次)
    for rnd in range(1, R + 1):
        print(f"════ 名人堂联赛 第{rnd}/{R}轮: 池={len(TRAIN_STYLES)}锚点+{len(hall)}堂员, "
              f"{GEN}代×{POP}, 并行{PAR} ════")
        # 忠实对照锚(验证池): maximin 基线
        fres, _ = eval_jobs(pool_jobs(FAITHFUL, 998, TRAIN_STYLES, 700, N, NSP), PAR)
        faith_val = pool_min(fres, 998, TRAIN_STYLES)
        # 防自欺: L2 模式的锚=静层(零矩阵≡r31 等), 不是纯忠实——日志如实标注
        anchor = "静层锚(零矩阵)" if (POLICY and STATIC_LAYER) else "忠实基线"
        print(f"  {anchor}·验证池 = {faith_val:+.2f}")
        # 种群: 忠实 + 上轮冠军 + 现任堂员基因(育种种子!) + 突变体
        seeds = []
        for h in hall:
            if h == "faithful": continue
            pg = load_policy_genome(h) if POLICY else load_static_genome(h)
            if pg: seeds.append(pg)
        k = POP // 3                     # 取最新的至多 POP/3 个堂员当精英种子
        seeds = seeds[-k:] if k else []  # k=0 时 seeds[-0:]==全体(切片陷阱), 须显式空
        pop = [list(FAITHFUL), list(champion)] + [list(s) for s in seeds]
        while len(pop) < POP:
            parent = seeds[-1] if (seeds and rng.uni(0, 1) < 0.4) else champion
            pop.append(mutate(parent, rng, 1.0))
        best, best_dval = list(FAITHFUL), 0.0
        valcache = {tuple(FAITHFUL): faith_val}
        for gen in range(GEN):
            tseed = 500 + rnd * 101 + gen * 37       # 轮换训练种子(跨轮也不重)
            jobs = list(itertools.chain.from_iterable(
                pool_jobs(g, i, TRAIN_STYLES, tseed, N, NSP) for i, g in enumerate(pop)))
            res, _ = eval_jobs(jobs, PAR)
            fits = sorted(((pool_min(res, i, TRAIN_STYLES), i) for i in range(POP)),
                          reverse=True)
            vjobs, pending = [], []
            for rank in range(min(3, POP)):
                g = pop[fits[rank][1]]
                key = tuple(g)
                if key in valcache or any(k == key for k, _ in pending): continue
                idx = 990 + rank
                vjobs += pool_jobs(g, idx, TRAIN_STYLES, 700, N, NSP)
                pending.append((key, idx))
            if vjobs:
                vres, _ = eval_jobs(vjobs, PAR)
                for key, idx in pending:
                    valcache[key] = pool_min(vres, idx, TRAIN_STYLES)
            line = []
            for rank in range(min(3, POP)):
                g = pop[fits[rank][1]]
                dval = valcache[tuple(g)] - faith_val
                line.append(f"#{fits[rank][1]}训{fits[rank][0]:+.1f}/Δ验{dval:+.1f}")
                if dval > best_dval:
                    best_dval, best = dval, list(g)
            print(f"  G{gen} (种子{tseed}) top3: {'  '.join(line)}  最佳Δ验={best_dval:+.2f}")
            ch, e2 = pop[fits[0][1]], pop[fits[1][1]]
            sigma = 0.7 ** gen
            pop = [list(ch), list(e2)] + \
                  [mutate(ch if rng.uni(0, 1) < 0.5 else e2, rng, sigma)
                   for _ in range(POP - 2)]
        # 决赛门: 全 7 风格 + 全堂员, 种子900, 加倍局数, maximin 对比忠实
        print(f"── 第{rnd}轮决赛门(全池 {len(FINAL_STYLES)}风格+{len(hall)}堂员, 2N局) ──")
        cres, cl = eval_jobs(pool_jobs(best, 997, FINAL_STYLES, 900, 2 * N, 2 * NSP, blind=True), PAR)
        bres, bl = eval_jobs(pool_jobs(FAITHFUL, 996, FINAL_STYLES, 900, 2 * N, 2 * NSP, blind=True), PAR)
        cfin, bfin = pool_min(cres, 997, FINAL_STYLES), pool_min(bres, 996, FINAL_STYLES)
        dfinal = cfin - bfin
        ref = "静层锚" if (POLICY and STATIC_LAYER) else "忠实"
        for k in FINAL_STYLES:
            print(f"  风格{k}: 冠军 {cres[f'997:s{k}']:+.1f} vs {ref} {bres[f'996:s{k}']:+.1f}")
        for j in range(len(hall)):
            print(f"  堂员{j}: 冠军 {cres[f'997:h{j}']:+.1f} vs {ref} {bres[f'996:h{j}']:+.1f}")
        print(f"  全盲整场: 冠军 {cres['997:b0']:+.1f} vs {ref} {bres['996:b0']:+.1f}")
        print(f"  木桩速攻: 冠军 {cres['997:b7']:+.1f} vs {ref} {bres['996:b7']:+.1f}")
        blessed = (best_dval > 0.0) and (dfinal > 5.0)
        print(f"  Δ验={best_dval:+.2f} Δ决(maximin)={dfinal:+.2f} → "
              f"{'✔ 入堂' if blessed else ('✘ 本轮无更强者' if fails == 0 else '✘ 联赛收官(连续两轮无更强者)')}")
        if not blessed:
            fails += 1
            if fails >= 2:
                break                # 连续两轮找不到 → 诚实收官
            continue                 # 换随机轨迹重试一轮(rng 状态自然前进)
        fails = 0
        # 文件序号=len(hall): hall 含"faithful"伪堂员(占0号), 实档数=len-1 → 下一号=len
        out = os.path.join(hall_dir, f"hof_r{len(hall)}.ini")
        write_params(best, out)
        with open(out, "a") as f:
            f.write(f"round={rnd}\nvalDelta={best_dval:.3f}\nfinalDelta={dfinal:.3f}\n")
        print(f"  已入堂: {out}")
        hall.append(out)
        champion = list(best)

def main():
    global STATIC_LAYER
    # 环境卫生(2026-07-18 对抗审查修复): shell 里残留的 FIRA_NOREF/FIRA_DROPOUT/
    # FIRA_LATENCY 等会被全部子进程继承, 无声改写整场战役的世界协议(裁判关闭/
    # 盲注固定/门宽退回遗留)。确属故意(如全盲对照战役)则 set FIRA_ALLOW_ENV=1 放行。
    if "FIRA_ALLOW_ENV" not in os.environ:
        bad = {k: os.environ[k] for k in os.environ
               if k.startswith("FIRA_") and k != "FIRA_SIM_EXE"}
        if bad:
            print(f"✘ 残留 FIRA_* 环境变量会无声改写世界协议: {bad}")
            print("  清理后重跑; 确属故意则 set FIRA_ALLOW_ENV=1 显式放行。")
            sys.exit(1)
    mode = sys.argv[1] if len(sys.argv) > 1 else "maximin"
    if mode == "hof-policy":
        # ★L2 条件化策略矩阵联赛(动静统一升维, 2026-07-18)★ 基因=260维,
        # 其余机制(锚点/堂员/三池门/盲考格)与 hof 全同; 名人堂沿用同一目录
        # ——L2 冠军必须打赢全部静态/旧矩阵前辈(谱系跨表示形式延续)。
        # 静层(argv[6], 缺省=hall/hof_r31.ini 部署冠军): 候选=静层+矩阵合体档,
        # 全零基因≡静层本身 ⇒ 本模式的对照锚/进化起点=r31 而非忠实——升维战役
        # 的正确基线(conf=0 全盲回落点=r31 签名, 已过境界考格; Δ门=必须赢过
        # L1 平台本身)。传 "faithful" 显式退回纯忠实静层。
        # 用法: python evolve_driver.py hof-policy [轮数] [GEN] [POP] [PAR] [静层档]
        init_policy_genome()
        sl = sys.argv[6] if len(sys.argv) > 6 else \
             os.path.join(os.path.dirname(__file__), "hall", "hof_r31.ini")
        if sl != "faithful":
            if not os.path.exists(sl):
                # 相对路径兜底(审查修复): 依次探 驱动器目录/其 hall 子目录——
                # 'hall/hof_r49.ini' 或裸 'hof_r49.ini' 都可用
                for cand in (os.path.join(os.path.dirname(__file__), sl),
                             os.path.join(os.path.dirname(__file__), "hall",
                                          os.path.basename(sl))):
                    if os.path.exists(cand):
                        sl = cand; break
                else:
                    sys.exit(f"✘ 静层档不存在: {sl}")
            STATIC_LAYER = load_static_layer(sl)
            if len(STATIC_LAYER) < len(KEYS):
                print(f"⚠ 静层档 {sl} 仅 {len(STATIC_LAYER)}/{len(KEYS)} 键(缺键=忠实)")
            print(f"※ L2 静层: {sl} ({len(STATIC_LAYER)} 键) —— 对照锚=静层(零矩阵), 非纯忠实")
        main_hof(); return
    if mode == "hof":
        main_hof(); return
    if mode == "gauntlet":
        main_gauntlet(); return
    if mode in ("style", "style-dep"):
        styleK = int(sys.argv[2]); a = 3
    else:
        styleK = None; a = 2
    deploy_arch = None
    if mode == "style-dep":
        deploy_arch = ARCH_OF_STYLE.get(styleK)
        if deploy_arch is None:
            print(f"style-dep 只支持风格 {sorted(ARCH_OF_STYLE)} (有对应原型)"); return
    GEN = int(sys.argv[a])   if len(sys.argv) > a     else 5
    POP = int(sys.argv[a+1]) if len(sys.argv) > a + 1 else 8
    PAR = int(sys.argv[a+2]) if len(sys.argv) > a + 2 else 6
    styles = [styleK] if styleK is not None else list(range(STYLES))
    # 每风格 10种子×2边=20局×90s。曾用 4种子(8局): 噪声±30 主导, 新基线下产出
    # 假冠军(验证+22.7, 20局全量复测对龟缩 -50)——20局/评估是实测噪声下限(run2 教训)。
    N, EF = 10, 2250
    VAL_SEED, FINAL_SEED, TOPK = 700, 900, 3
    rng = Rng(20260714)

    pop = [list(FAITHFUL)] + [mutate(FAITHFUL, rng, 1.0) for _ in range(POP - 1)]
    label = (f"style{styleK}" if styleK is not None else "maximin") + \
            ("·部署路径" if deploy_arch is not None else "")
    print(f"════ 进程隔离进化v2[{label}]: {GEN}代×{POP}种群×{len(styles)}风格×20局, 并行{PAR} ════")

    # faithful 对照锚: 验证池(700)上的忠实基线分(自适应关)。Δval = 候选验证分 - 此锚。
    # 进程隔离+同种子 → 逐局确定, 同池配对差分免掉池构成噪声。
    fres, _ = eval_jobs(fitness_of(FAITHFUL, 998, styles, VAL_SEED, N, EF), PAR)
    faith_val = min_over(fres, 998, styles)
    print(f"  忠实基线·验证池(seed{VAL_SEED}) = {faith_val:+.2f}")

    best, best_dval = list(FAITHFUL), 0.0     # 历史最佳=忠实起步, 须严格为正才换人
    # 基因→验证分缓存(精英跨代复评免重付)。部署模式下"忠实基因走部署链"≠纯忠实锚
    # (自适应还开着速度层), 不能预seed——让它真评一次, G0 顺带量出速度层单独贡献。
    valcache = {} if deploy_arch is not None else {tuple(FAITHFUL): faith_val}

    for gen in range(GEN):
        train_seed = 500 + gen * 37           # ★每代换训练种子(run1 隐式正则)★
        jobs = list(itertools.chain.from_iterable(
            fitness_of(g, i, styles, train_seed, N, EF, deploy_arch)
            for i, g in enumerate(pop)))
        res, _ = eval_jobs(jobs, PAR)
        fits = sorted(((min_over(res, i, styles), i) for i in range(POP)), reverse=True)

        # ★验证 top-K 而非只验证训练冠军★ 训练池噪声下真最优常排 2/3 名
        vjobs, pending = [], []
        for rank in range(min(TOPK, POP)):
            g = pop[fits[rank][1]]
            key = tuple(g)
            if key in valcache or any(k == key for k, _ in pending): continue
            idx = 990 + rank
            vjobs += fitness_of(g, idx, styles, VAL_SEED, N, EF, deploy_arch)
            pending.append((key, idx))
        if vjobs:
            vres, _ = eval_jobs(vjobs, PAR)
            for key, idx in pending:
                valcache[key] = min_over(vres, idx, styles)
        genbest_line = []
        for rank in range(min(TOPK, POP)):
            g = pop[fits[rank][1]]
            dval = valcache[tuple(g)] - faith_val
            genbest_line.append(f"#{fits[rank][1]}训{fits[rank][0]:+.1f}/Δ验{dval:+.1f}")
            if dval > best_dval:
                best_dval, best = dval, list(g)
        print(f"  G{gen} (种子{train_seed}) top{min(TOPK,POP)}: {'  '.join(genbest_line)}"
              f"  历史最佳Δ验={best_dval:+.2f}")

        champ, elite2 = pop[fits[0][1]], pop[fits[1][1]]
        sigma = 0.7 ** gen
        pop = [list(champ), list(elite2)] + \
              [mutate(champ if rng.uni(0, 1) < 0.5 else elite2, rng, sigma)
               for _ in range(POP - 2)]

    # ★决赛门★ 第三个全新池(900), 加倍局数(40局/风格), 冠军 vs 忠实配对对照。
    print(f"── 决赛门(seed{FINAL_SEED}, {2*N}种子×2边={4*N}局/风格) ──")
    cres, clines = eval_jobs(fitness_of(best, 997, styles, FINAL_SEED, 2*N, EF, deploy_arch), PAR)
    bres, blines = eval_jobs(fitness_of(FAITHFUL, 996, styles, FINAL_SEED, 2*N, EF), PAR)
    cfit, bfit = min_over(cres, 997, styles), min_over(bres, 996, styles)
    dfinal = cfit - bfit
    for k in styles:
        print(f"  风格{k} 冠军: {clines.get(f'997:{k}','?')}")
        print(f"  风格{k} 忠实: {blines.get(f'996:{k}','?')}")
    blessed = (best_dval > 0.0) and (dfinal > 5.0)
    print(f"  Δ验证={best_dval:+.2f}  Δ决赛={dfinal:+.2f}  → {'✔ 上位' if blessed else '✘ 拒绝(留档)'}")

    stem = (f"profile_style{styleK}" if styleK is not None else "league_champion")
    if deploy_arch is not None: stem += "dep"
    ext = ".ini" if styleK is not None else ".txt"
    out = os.path.join(os.path.dirname(__file__),
                       stem + (ext if blessed else ".rejected" + ext))
    write_params(best, out)
    with open(out, "a") as f:
        if styleK is not None: f.write(f"vsStyle={styleK}\n")
        if deploy_arch is not None: f.write(f"deployArch={deploy_arch}\n")
        f.write(f"valDelta={best_dval:.3f}\nfinalDelta={dfinal:.3f}\n"
                f"faithVal={faith_val:.3f}\nchampFinal={cfit:.3f}\nfaithFinal={bfit:.3f}\n")
    print(f"已写 {out}")
    if not blessed:
        print("未过决赛门: 在役档未动。可分析 .rejected.ini 或加代数/换突变种子重试。")

if __name__ == "__main__":
    main()
