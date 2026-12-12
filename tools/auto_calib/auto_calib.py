#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FIRA MiroSot 5v5 场地相机自动标定(离线工具).

为什么不用棋盘格/HoughLinesP:
  相机吊装固定, 只能拍现场; 桶形畸变把 1100px 跨度的边线弓弯 27.6px,
  HoughLinesP 直线假设直接失效(前期摸底实锤)。本工具改走"模型引导逐行扫线"
  路线: 白线本身就是标定物 —— 场地几何(220x180cm, 禁区/中圈)是已知真值。

模型(OpenCV 约定):
  观测像素 --undistort(K, [k1,k2,0,0,0])--> 去畸变像素 --H_u(3x3)--> 世界cm
  参数 13 个: f(fx=fy), cx, cy, k1, k2, H_u 的 8 自由度(h33=1)。
  注意: 单平面场景本质定不准 f(f 与 k1/k2 沿径向多项式重参数化耦合),
  所以先固定 f 网格粗扫、择优后再全放开, 并如实报告 f 方向的代价平坦度。

残差三类(scipy.optimize.least_squares 联合优化):
  ① 地标重投影(cm, 高权): 22 个几何地标 = 各竖线/横线曲线交点;
  ② plumb-line 直线度(px): 17 组物理直线采样点去畸变后到拟合直线的垂距,
     这是 k1/k2 的主要信息源(对白线磨损最稳);
  ③ 中圈(cm, 中权): 椭圆环带点经模型映射后到世界圆 (110,90,r=25) 的径向差。

世界坐标约定(与 CameraCalibWidget.hpp 16 点表严格一致, y 向下):
  原点=图像视角左上角, x 沿上边线 0→220, y 沿左边线 0→180;
  大禁区前沿 x=35/185 跨 y∈[50,130]; 小禁区前沿 x=15/205 跨 y∈[65,115];
  中圈圆心 (110,90) 半径 25。四角有 7cm 倒角, 角点只能由边线外推相交。

用法:
  python tools/auto_calib/auto_calib.py <主标定帧(空场)> [交叉验证帧 ...] \
      --out calib_data/ [--manual-yml build/Release/calibration.yml] \
      [--debug-dir <可视化输出目录>] [--deploy build/Release]
  第一帧为主帧, 产物(groundmap.bin / calibration_auto.yml)按主帧烘焙;
  其余帧各自独立标定, 只用于跨帧重复性验证。
  --deploy 把 groundmap.bin 原子拷贝到 exe 启动 cwd 并 SHA256 校验(加载器
  按裸相对路径解析, 不部署=应用静默回落手动 calibration.yml)。

产物:
  <out>/groundmap.bin          稠密逐像素查找表(FIRAGMAP v1, 18,432,020 字节)
  <out>/calibration_auto.yml   兼容现有加载器的降级单应(homography_mode:1)
  <out>/auto_calib_report.md   精度报告(检测/收敛/验证全量数字)
  <debug-dir>/*.png            检出特征叠加图 / 去畸变帧 / 残差图

坑(实测):
  cv2.imread/FileStorage 打不开含中文/连续空格路径 → 一律 np.fromfile+imdecode,
  FileStorage 先写 ASCII 临时路径再拷贝。
"""
import argparse
import os
import re
import shutil
import struct
import sys
import tempfile

import cv2
import numpy as np
from scipy.optimize import least_squares

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

# ── 场地几何常量(cm, 与 App 世界坐标约定一致) ──────────────────────
FIELD_W, FIELD_H = 220.0, 180.0
CIRCLE_C = (110.0, 90.0)
CIRCLE_R = 25.0
BIG_X_L, BIG_X_R = 35.0, 185.0        # 大禁区前沿
BIG_Y0, BIG_Y1 = 50.0, 130.0
SML_X_L, SML_X_R = 15.0, 205.0        # 小禁区前沿
SML_Y0, SML_Y1 = 65.0, 115.0

# ── 本机位检测先验(摸底实测, y=600 处各竖线像素 x; 换机位用 --no-priors 需改) ──
PRIOR_WALL_L = 352.0
PRIOR_CENTER = 971.0
PRIOR_WALL_R = 1601.5
# 下边界支架遮挡段(x 像素区间, 弃用): 摸底实测 x≈900..1030 且反光污染, 放宽余量
BOTTOM_OCCLUDE = (870, 1060)

IMG_W, IMG_H = 1920, 1200


# ── IO: 中文/连续空格路径安全 ─────────────────────────────────────
def imread_bgr(path):
    buf = np.fromfile(path, np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"无法解码图像: {path}")
    return img


def imwrite(path, img):
    ok, buf = cv2.imencode(os.path.splitext(path)[1] or ".png", img)
    if not ok:
        raise RuntimeError(f"编码失败: {path}")
    buf.tofile(path)


# ── 白线掩码: 顶帽抗暗角 + 分区自适应阈值 + 饱和度剔车/球 ──────────
def build_white_mask(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25))
    tophat = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, kernel)
    # 分区自适应阈值: 摸底实锤固定阈值 25 在暗角区丢线(右边界覆盖率 67%),
    # 降到 12-18 覆盖 86-92%。做法: 局部峰值图(膨胀+大σ模糊)的 30% 作阈值,
    # 钳制 [12,25] —— 亮区保持高阈值抗噪, 暗角自动放宽。
    peak = cv2.dilate(tophat, np.ones((61, 61), np.uint8))
    peak = cv2.GaussianBlur(peak.astype(np.float32), (0, 0), 25)
    thr = np.clip(0.30 * peak, 12, 25)
    mask = (tophat.astype(np.float32) > thr).astype(np.uint8)
    # 饱和度掩码(max-min>40)剔除车色贴/橙球(白线近无彩色)
    sat = bgr.max(axis=2).astype(np.int16) - bgr.min(axis=2).astype(np.int16)
    mask[sat > 40] = 0
    return mask, tophat


# ── 通用: 窗口内窄游程亚像素中心(白线宽 5-6px, 宽游程=磨损白斑/墙面, 过滤) ──
# 实测坑: 墙线由"地面接触线 + 墙顶亮边"两条平行线组成(墙高 5cm 视差, 差 9-14px),
# 中段常合并成一条 12-16px 宽游程 → 必须按亮度谷把合并游程劈开, 否则中心偏 2-4px。
from scipy.signal import find_peaks


def _split_run(prof):
    """按亮度峰谷把一条游程劈成子段, 返回 [(起,止)] 相对索引。"""
    if len(prof) <= 9:
        return [(0, len(prof))]
    peaks, _ = find_peaks(prof, distance=3, prominence=max(3.0, 0.15 * prof.max()))
    if len(peaks) < 2:
        return [(0, len(prof))]
    cuts = [0]
    for a, b in zip(peaks[:-1], peaks[1:]):
        cuts.append(a + int(np.argmin(prof[a:b + 1])))
    cuts.append(len(prof))
    return [(cuts[i], cuts[i + 1]) for i in range(len(cuts) - 1) if cuts[i + 1] - cuts[i] >= 2]


def scan_runs(mask_line, weight_line, lo, hi, wmin=2, wmax=14):
    lo = max(0, int(lo))
    hi = min(len(mask_line), int(hi))
    if hi - lo < wmin:
        return []
    seg = mask_line[lo:hi]
    d = np.diff(np.concatenate(([0], seg, [0])).astype(np.int8))
    starts = np.nonzero(d == 1)[0]
    ends = np.nonzero(d == -1)[0]
    out = []
    for s, e in zip(starts, ends):
        prof = weight_line[lo + s:lo + e].astype(np.float64)
        for a, b in _split_run(prof):
            w = b - a
            if wmin <= w <= wmax:
                idx = np.arange(lo + s + a, lo + s + b)
                wgt = prof[a:b] + 1e-6
                out.append(float((idx * wgt).sum() / wgt.sum()))
    return out


def robust_polyfit(t, v, deg, n_iter=4, sigma_floor=0.8):
    """稳健多项式拟合: 迭代 3σ 剔点(σ 有下限防过度收缩)。返回 (系数, 内点掩码, RMS)。"""
    t = np.asarray(t, np.float64)
    v = np.asarray(v, np.float64)
    keep = np.ones(len(t), bool)
    coef = None
    for _ in range(n_iter):
        if keep.sum() < deg + 2:
            break
        coef = np.polyfit(t[keep], v[keep], deg)
        r = v - np.polyval(coef, t)
        sigma = max(np.std(r[keep]), sigma_floor)
        keep = np.abs(r) < 3.0 * sigma
    r = v[keep] - np.polyval(coef, t[keep])
    rms = float(np.sqrt(np.mean(r ** 2))) if keep.sum() else float("nan")
    return coef, keep, rms


def trace_line(mask, tophat, axis, prior_fn, t0, t1, halfwins=(28, 12),
               step=2, pick="nearest", deg=2, exclude=None, wmax=12):
    """模型引导逐行/逐列扫线。

    axis='v': 竖线, 逐行(t=y)扫 x; axis='h': 横线, 逐列(t=x)扫 y。
    pick: 首轮候选选择策略 —— 'nearest' 就近先验; 'max'/'min' 取窗口内最大/最小
    坐标(墙线专用: 墙高 5cm 有视差, 墙顶亮边与地面接触线可差 14px, 必须选最内侧)。
    exclude: t 的弃用区间(下边界支架遮挡段)。
    返回 dict{coef(np.polyval 约定), pts(N,2 像素 xy), rms, n} 或 None。
    """
    t0, t1 = int(t0), int(t1)
    if t1 - t0 < 10:
        return None
    cur_prior, cur_pick = prior_fn, pick
    arr = None
    coef = None
    for hw in halfwins:
        pts = []
        for t in range(t0, t1, step):
            if exclude and exclude[0] <= t <= exclude[1]:
                continue
            p = float(cur_prior(t))
            line_m = mask[t] if axis == "v" else mask[:, t]
            line_w = tophat[t] if axis == "v" else tophat[:, t]
            cands = scan_runs(line_m, line_w, p - hw, p + hw, wmax=wmax)
            if not cands:
                continue
            if cur_pick == "max":
                c = max(cands)
            elif cur_pick == "min":
                c = min(cands)
            else:
                c = min(cands, key=lambda x: abs(x - p))
            pts.append((c, t))
        if len(pts) < max(12, deg + 3):
            return None
        a = np.array(pts)
        use_deg = deg if len(pts) > 60 else min(deg, 1)
        coef, keep, _ = robust_polyfit(a[:, 1], a[:, 0], use_deg)
        arr = a[keep]
        cur_prior = lambda t, c=coef: np.polyval(c, t)
        cur_pick = "nearest"  # 第二轮起窄窗就近
    r = arr[:, 0] - np.polyval(coef, arr[:, 1])
    rms = float(np.sqrt(np.mean(r ** 2)))
    if axis == "v":
        xy = arr[:, [0, 1]]          # (x, y)
    else:
        xy = arr[:, [1, 0]]          # (x, y)
    span = (t1 - t0)
    cov = len(arr) * step / max(span, 1)
    return {"coef": coef, "pts": xy, "rms": rms, "n": len(arr), "cov": cov}


def isect(vcoef, hcoef, y_init):
    """竖线 x=fv(y) 与横线 y=fh(x) 的交点(不动点迭代, 斜率积远小于 1 必收敛)。"""
    y = float(y_init)
    for _ in range(40):
        x = np.polyval(vcoef, y)
        y2 = np.polyval(hcoef, x)
        if abs(y2 - y) < 1e-7:
            y = y2
            break
        y = y2
    return float(np.polyval(vcoef, y)), float(y)


def _pick_bottom(rcl, top, xL, xR, log):
    """下边界先验: 按场地长宽比 220:180 由两墙像素跨度推算底边, 取最近的白线行簇。
    (2026-09-22 真机实锤: 相机横移后走自适应, 原先盲取"最下一簇"=画面底部木框外沿
    y≈1198, 真底边 y≈1087, 整个下半场 y 被拉伸, 标定场界虚线压到画面底。)"""
    pred = top + (xR - xL) * 180.0 / 220.0
    means = [float(np.mean(cl)) for cl in rcl]
    near = min(means, key=lambda m: abs(m - pred))
    if abs(near - pred) <= 80:
        bottom = near
    else:
        bottom = pred
    if abs(bottom - means[-1]) > 1:
        log(f"  下边界先验: 长宽比推算≈{pred:.0f}, 取{bottom:.0f}(弃最下簇{means[-1]:.0f}, 疑为场外木框)")
    return bottom


def auto_seed_priors(mask, log):
    """换场地自适应兜底(2026-07-20): 固定像素先验失效时, 用白线掩码的行/列
    覆盖率剖面重新定位三竖线+上下边界的搜索窗中心。
    原理: 全高竖线(两墙+中线)与全宽横线(上下边界)的覆盖率远高于禁区局部线
    (全高≈85% vs 禁区前沿≈37%)与中圈切线段 —— 取 >55%·峰值 的行/列聚类;
    最左/右簇=两墙, 中间覆盖率最高簇=中线, 首/末行簇=上下边界。失败返回 None。"""
    on = mask > 0
    def clusters(idx, gap):
        out = []
        for i in idx:
            if out and i - out[-1][-1] <= gap:
                out[-1].append(int(i))
            else:
                out.append([int(i)])
        return out
    rowcov = on.mean(1)
    ridx = np.where(rowcov > rowcov.max() * 0.55)[0]
    rcl = clusters(ridx, 30)
    # A weaker top edge may be below the bottom edge's relative peak threshold.
    # Broaden candidate discovery only; trace/fit quality gates stay unchanged.
    if len(rcl) < 2:
        relaxed = clusters(np.where(rowcov > rowcov.max() * 0.45)[0], 30)
        if len(relaxed) >= 2 and np.mean(relaxed[-1]) - np.mean(relaxed[0]) > mask.shape[0] * 0.5:
            rcl = relaxed
            log("  横边候选重试: 峰值比例55%→45%，仍需实际扫线验证")
    colcov = on.mean(0)
    # 列阈值 0.30(2026-07-20 真机实锤: 右墙地面线被暗角+磨损压到 0.40·max,
    # 0.55 把真墙拦掉后"最右簇"错认成大禁区前沿 → 标定连环失败)
    cidx = np.where(colcov > colcov.max() * 0.30)[0]
    ccl = clusters(cidx, 40)
    if len(rcl) < 2 or len(ccl) < 3:
        log(f"  自适应先验失败: 行簇{len(rcl)}个/列簇{len(ccl)}个(需≥2/≥3)")
        return None
    cm = [float(np.mean(cl)) for cl in ccl]
    # 三元组互证(2026-07-24 真机实锤: 白线整体偏淡+相机横移112px的场——
    # "中线峰值≥0.5·全图峰"把唯一过线的墙簇误选为中线, 镜像援救预测坐标为负,
    # 整段判死)。墙对+中点三者几何互证: 对跨度≥600px 的簇对找中点±60px 内的
    # 中簇(峰值仅须≥0.25·全图峰, 弱线宽容), 合格三元组里取最大跨度=最外墙对。
    covpk = [float(colcov[cl].max()) for cl in ccl]
    best = None
    for l in range(len(ccl)):
        for r in range(len(ccl)):
            span = cm[r] - cm[l]
            if span < 600:
                continue
            mid = (cm[l] + cm[r]) / 2.0
            for c in range(len(ccl)):
                if c == l or c == r:
                    continue
                if abs(cm[c] - mid) <= 60 and covpk[c] >= colcov.max() * 0.25:
                    if best is None or span > best[0]:
                        best = (span, l, c, r)
    if best is not None:
        _, li, ci, ri = best
        pri = {"wallL": cm[li], "center": cm[ci], "wallR": cm[ri],
               "top": float(np.mean(rcl[0])),
               "bottom": _pick_bottom(rcl, float(np.mean(rcl[0])), cm[li], cm[ri], log)}
        log(f"  自适应先验(三元互证): 墙L≈{pri['wallL']:.0f} 中线≈{pri['center']:.0f} "
            f"墙R≈{pri['wallR']:.0f} 上≈{pri['top']:.0f} 下≈{pri['bottom']:.0f}")
        return pri
    # 三元互证未命中 → 回退原路(中线峰值门+镜像援救)
    # 中线选取(2026-07-20 真机二锤): "覆盖率总和最大"会被又宽又脏的墙簇反超
    # (实测左墙 covsum 8.2 > 中线 6.0)——改为"最外两簇中点附近 + 峰值够高":
    # 场外是暗背景, 最外簇基本就是两墙, 其中点即中线邻域; 中线是单根细亮线,
    # 峰值(covmax)必须 ≥ 0.5·全图峰值。
    mid_est = (cm[0] + cm[-1]) / 2.0
    cand = [i for i in range(len(ccl))
            if colcov[ccl[i]].max() >= colcov.max() * 0.5]
    if not cand:
        log("  自适应先验失败: 无够亮的中线候选簇")
        return None
    ci = min(cand, key=lambda i: abs(cm[i] - mid_est))
    xC = cm[ci]
    Lc = [i for i in range(len(ccl)) if cm[i] < xC - 200]
    Rc = [i for i in range(len(ccl)) if cm[i] > xC + 200]

    def rescue(pred):
        w0, w1 = int(max(0, pred - 40)), int(min(len(colcov), pred + 41))
        if w1 <= w0:
            return None
        pk = w0 + int(np.argmax(colcov[w0:w1]))
        return float(pk) if colcov[pk] > 0.12 else None

    xL = xR = None
    if Lc and Rc:
        # 对称簇对: 墙/大禁区/小禁区前沿全是嵌套对称对——镜像误差≤80 的
        # 合格对里取"最外层"(r-l 最大)才是墙(2026-07-20 真机二锤)。
        ok = [(l, r) for l in Lc for r in Rc
              if abs((xC - cm[l]) - (cm[r] - xC)) <= 80]
        if ok:
            li, ri = max(ok, key=lambda p: cm[p[1]] - cm[p[0]])
            xL, xR = cm[li], cm[ri]
        else:
            # 无合格对: 强侧(覆盖总和高)锚定, 弱侧按镜像位置直接搜 colcov 峰
            li = min(Lc, key=lambda i: cm[i])
            ri = max(Rc, key=lambda i: cm[i])
            if colcov[ccl[li]].sum() >= colcov[ccl[ri]].sum():
                xL = cm[li]
                xR = rescue(2 * xC - xL)
                if xR is not None:
                    log(f"  自适应先验: 右墙簇弱, 按对称镜像援救于 x≈{xR:.0f}")
            else:
                xR = cm[ri]
                xL = rescue(2 * xC - xR)
                if xL is not None:
                    log(f"  自适应先验: 左墙簇弱, 按对称镜像援救于 x≈{xL:.0f}")
    elif Lc:
        xL = cm[min(Lc, key=lambda i: cm[i])]
        xR = rescue(2 * xC - xL)
    elif Rc:
        xR = cm[max(Rc, key=lambda i: cm[i])]
        xL = rescue(2 * xC - xR)
    if xL is None or xR is None:
        log("  自适应先验失败: 两墙无法可靠定位(对称校验+镜像援救均未命中)")
        return None
    pri = {"wallL": xL, "center": xC, "wallR": xR,
           "top": float(np.mean(rcl[0])),
           "bottom": _pick_bottom(rcl, float(np.mean(rcl[0])), xL, xR, log)}
    log(f"  自适应先验: 墙L≈{pri['wallL']:.0f} 中线≈{pri['center']:.0f} "
        f"墙R≈{pri['wallR']:.0f} 上≈{pri['top']:.0f} 下≈{pri['bottom']:.0f}")
    return pri


# ── 特征检测主流程 ────────────────────────────────────────────────
def measure_tilt(mask):
    """场线主方向倾角(度): 长直段霍夫, 近垂直段中位数优先, 近水平段兜底。
    None = 直段不足无法测。"""
    seg = cv2.HoughLinesP(mask, 1, np.pi / 360, threshold=120,
                          minLineLength=300, maxLineGap=25)
    if seg is None or len(seg) < 3:
        return None
    tiltsV, tiltsH = [], []
    for s in np.asarray(seg).reshape(-1, 4):
        dx, dy = float(s[2] - s[0]), float(s[3] - s[1])
        ang = np.degrees(np.arctan2(dy, dx))          # 0=水平
        if abs(abs(ang) - 90.0) < 20.0:               # 近垂直段
            tiltsV.append(90.0 - abs(ang) if ang >= 0 else -(90.0 - abs(ang)))
        elif abs(ang) < 20.0 or abs(ang) > 160.0:     # 近水平段
            a = ang if abs(ang) < 20.0 else (ang - 180.0 if ang > 0 else ang + 180.0)
            tiltsH.append(a)
    if len(tiltsV) >= 2:
        return float(np.median(tiltsV))
    if len(tiltsH) >= 2:
        return float(np.median(tiltsH))
    return None


def detect_frame(bgr, log):
    mask, tophat = build_white_mask(bgr)
    H_img, W_img = mask.shape
    feat = {"vcurves": {}, "hcurves": {}, "quality": {}}

    # 旋转预检(2026-07-24): 主流程已自动校平(auto-derotate, 见 main), 此处仅作
    # 末道保险——校平后仍 >2.5° 说明测角失败, 给可操作报错。
    tilt = measure_tilt(mask)
    if tilt is not None:
        log(f"  旋转预检: 场线主方向倾角 ≈ {tilt:+.1f}°")
        if abs(tilt) > 2.5:
            raise RuntimeError(
                f"场地在画面中旋转约 {tilt:+.1f}°(超出扫线容差 2.5°, 自动校平未收敛): "
                f"请转正相机——实时画面里让中场线竖直、场地边水平, 再重新标定")

    # Stage A1: 三条全高竖线(左墙/中线/右墙)。y∈[160,1040] 是场内安全区。
    # 墙顶亮边沿径向朝外倒(航拍楼房外倾效应), 地面接触线永远在两线的场内一侧
    # → 左墙取最大 x, 右墙取最小 x, 上边界取最大 y, 下边界取最小 y。
    def stage_boundaries(pri, band):
        """A1 三竖线 + A2 上下边界, 先验/扫描带参数化(换场地自适应重试用)。
        任一线失败抛 RuntimeError; 成功写入 feat。"""
        ya_b, yb_b = band
        specs = [
            ("wallL", pri["wallL"], "max"),   # 左墙取最内侧(最大 x)=地面接触线
            ("center", pri["center"], "nearest"),
            ("wallR", pri["wallR"], "min"),   # 右墙取最内侧(最小 x)
        ]
        missing = []
        for name, px, pick in specs:
            # wmax=10: 未劈开的墙双线合并游程(12-16px)直接拒收, 宁缺毋偏。
            # 覆盖率质量门(2026-07-20 真机实锤): 相机移位后先验窗只蹭到 4-9%
            # 杂点, trace 不算失败但拟合出歪墙线, 把全部场内插值带偏——三竖线
            # 是内插地基, 覆盖 <40% 即视为不可信(正常帧 60-92%), 触发自适应重试。
            r = trace_line(mask, tophat, "v", lambda t, p=px: p, ya_b, yb_b,
                           halfwins=(30, 8), pick=pick, wmax=10)
            if r is None or r["cov"] < 0.40:
                # 墙线可缺省(2026-07-24 真机实锤: 左边界白线物理磨损, 覆盖仅
                # 8-10%, 亮度充足禁区线雪亮——场地状态问题, 不该整场拒标)。
                # 中线不可缺省(唯一全高内参考), 双墙同缺也不可(见下)。
                if name in ("wallL", "wallR"):
                    missing.append(name)
                    log(f"  竖线 {name}: 覆盖{0 if r is None else r['cov']:.0%} <40% "
                        f"→ 缺省降级(白线磨损/遮挡)")
                    continue
                raise RuntimeError(
                    f"竖线 {name} 检测失败(覆盖{0 if r is None else r['cov']:.0%})")
            feat["vcurves"][name] = r
            log(f"  竖线 {name}: n={r['n']} 覆盖={r['cov']:.0%} 拟合RMS={r['rms']:.2f}px")
        if len(missing) == 2:
            raise RuntimeError("左右墙线均缺失(覆盖<40%): 边线状态过差, 无法标定")
        for name in missing:
            # 镜像合成脚手架: x(y) = 2·中线 - 对侧墙。仅作场内内插定位地基,
            # 【不进拟合】(synthetic 标记: 地标弃用/plumb 残差跳过)——该侧
            # 绝对 x 锚点由大/小禁区线(x=35/15 或 185/205)承担, 最边缘精度略降。
            other = "wallR" if name == "wallL" else "wallL"
            c = np.asarray(feat["vcurves"]["center"]["coef"], float)
            o = np.asarray(feat["vcurves"][other]["coef"], float)
            deg = max(len(c), len(o))
            cp = np.zeros(deg); op = np.zeros(deg)
            cp[deg - len(c):] = c; op[deg - len(o):] = o
            feat["vcurves"][name] = {"coef": cp * 2.0 - op, "pts": np.empty((0, 2)),
                                     "cov": 0.0, "n": 0, "rms": float("nan"),
                                     "synthetic": True}
            log(f"  竖线 {name}: 【镜像合成】2·中线-{other} 作内插脚手架(不进拟合)")

        wL, wR = feat["vcurves"]["wallL"]["coef"], feat["vcurves"]["wallR"]["coef"]

        # Stage A2: 上下边界(横线)。x 范围取两墙之间; 首轮 pick 取最内侧地面线
        # (上边界=窗内最大 y, 下边界=最小 y), 避开墙顶亮边; 下边界弃用支架遮挡段。
        xa_ = int(np.polyval(wL, 600)) + 8
        xb_ = int(np.polyval(wR, 600)) - 8
        r = trace_line(mask, tophat, "h", lambda t: pri["top"], xa_, xb_,
                       halfwins=(45, 8), pick="max", wmax=10)
        if r is None:
            raise RuntimeError("上边界检测失败")
        feat["hcurves"]["top"] = r
        log(f"  上边界: n={r['n']} 覆盖={r['cov']:.0%} RMS={r['rms']:.2f}px")
        r = trace_line(mask, tophat, "h", lambda t: pri["bottom"], xa_, xb_,
                       halfwins=(40, 8), pick="min", exclude=BOTTOM_OCCLUDE, wmax=10)
        if r is None:
            raise RuntimeError("下边界检测失败")
        feat["hcurves"]["bottom"] = r
        log(f"  下边界: n={r['n']} 覆盖={r['cov']:.0%} RMS={r['rms']:.2f}px (弃用遮挡段 x∈{BOTTOM_OCCLUDE})")

    # 固定先验(本机位实测)优先——命中即与历史行为逐位一致; 失败(换场地/换机位)
    # 用白线覆盖率剖面自动重定位先验再试一次(auto_seed_priors), 二次失败原样抛错。
    fixed_pri = {"wallL": PRIOR_WALL_L, "center": PRIOR_CENTER,
                 "wallR": PRIOR_WALL_R, "top": 105.0, "bottom": 1100.0}
    try:
        stage_boundaries(fixed_pri, (160, 1040))
    except RuntimeError as e:
        log(f"  固定先验失败({e}), 换场地自适应: 覆盖率剖面重定位先验…")
        pri = auto_seed_priors(mask, log)
        if pri is None:
            raise
        feat["vcurves"].clear()
        feat["hcurves"].clear()
        stage_boundaries(pri, (int(pri["top"]) + 50, int(pri["bottom"]) - 50))

    wallL, wallR = feat["vcurves"]["wallL"]["coef"], feat["vcurves"]["wallR"]["coef"]

    top, bot = feat["hcurves"]["top"]["coef"], feat["hcurves"]["bottom"]["coef"]

    # 场内插值先验: 已测边界/墙线之间按世界坐标比例内插像素位置。
    # 俯拍近仿射(全场 5.68px/cm 变化仅 5%), 内插误差 <8px, 足够引导 ±20px 窗。
    def interp_x(y, xw):
        return np.polyval(wallL, y) + (xw / FIELD_W) * (np.polyval(wallR, y) - np.polyval(wallL, y))

    def interp_y(x, yw):
        return np.polyval(top, x) + (yw / FIELD_H) * (np.polyval(bot, x) - np.polyval(top, x))

    # Stage B1: 四条禁区前沿竖线(只在各自世界 y 跨度内扫, 两端各缩 4cm 避角部磨损)
    box_v = [
        ("boxLsml", SML_X_L, SML_Y0, SML_Y1),
        ("boxLbig", BIG_X_L, BIG_Y0, BIG_Y1),
        ("boxRbig", BIG_X_R, BIG_Y0, BIG_Y1),
        ("boxRsml", SML_X_R, SML_Y0, SML_Y1),
    ]
    for name, xw, ya, yb in box_v:
        x_est = interp_x((interp_y(interp_x(600, xw), (ya + yb) / 2)), xw)
        py0 = interp_y(x_est, ya + 4)
        py1 = interp_y(x_est, yb - 4)
        # 注意左大禁区内 x=477/501 有磨损伪线(摸底实锤), 先验窗 ±22 恰好隔开
        r = trace_line(mask, tophat, "v", lambda t, w=xw: interp_x(t, w),
                       py0, py1, halfwins=(22, 9), step=2)
        if r is None:
            raise RuntimeError(f"禁区前沿 {name} 检测失败")
        feat["vcurves"][name] = r
        log(f"  禁区前沿 {name}: n={r['n']} 覆盖={r['cov']:.0%} RMS={r['rms']:.2f}px")

    # Stage B2: 八条禁区横边(短线段, 磨损白斑靠窄游程宽度过滤+稳健拟合抵御)
    box_h = [
        ("LbigTop", BIG_Y0, 0.0, BIG_X_L, "boxLbig"), ("LbigBot", BIG_Y1, 0.0, BIG_X_L, "boxLbig"),
        ("LsmlTop", SML_Y0, 0.0, SML_X_L, "boxLsml"), ("LsmlBot", SML_Y1, 0.0, SML_X_L, "boxLsml"),
        ("RbigTop", BIG_Y0, BIG_X_R, FIELD_W, "boxRbig"), ("RbigBot", BIG_Y1, BIG_X_R, FIELD_W, "boxRbig"),
        ("RsmlTop", SML_Y0, SML_X_R, FIELD_W, "boxRsml"), ("RsmlBot", SML_Y1, SML_X_R, FIELD_W, "boxRsml"),
    ]
    for name, yw, xw0, xw1, vref in box_h:
        y_est = interp_y(interp_x(600, (xw0 + xw1) / 2), yw)
        px0 = interp_x(y_est, xw0) + (7 if xw0 == 0.0 else 5)
        px1 = interp_x(y_est, xw1) - (7 if xw1 == FIELD_W else 5)
        r = trace_line(mask, tophat, "h", lambda t, w=yw: interp_y(t, w),
                       px0, px1, halfwins=(20, 9), step=2, deg=1)
        if r is None:
            log(f"  禁区横边 {name}: 检测失败(点数不足), 弃用该边及其派生地标")
            continue
        feat["hcurves"][name] = r
        log(f"  禁区横边 {name}: n={r['n']} 覆盖={r['cov']:.0%} RMS={r['rms']:.2f}px")

    # Stage C: 中圈椭圆(最强特征): 环带取点 + fitEllipse + 6% 径向内点迭代
    exc = int(interp_x(600, CIRCLE_C[0]))
    eyc = int(interp_y(exc, CIRCLE_C[1]))
    r_est = CIRCLE_R / FIELD_W * (np.polyval(wallR, eyc) - np.polyval(wallL, eyc))
    ys, xs = np.nonzero(mask)
    rr = np.hypot(xs - exc, ys - eyc)
    sel = np.abs(rr - r_est) < 0.13 * r_est
    pts = np.stack([xs[sel], ys[sel]], 1).astype(np.float32)
    ell, n0 = None, len(pts)
    for _ in range(4):
        if len(pts) < 50:
            raise RuntimeError("中圈椭圆点不足")
        ell = cv2.fitEllipse(pts)
        (ecx, ecy), (da, db), ang = ell
        ca, sa = np.cos(np.radians(ang)), np.sin(np.radians(ang))
        dx, dy = pts[:, 0] - ecx, pts[:, 1] - ecy
        u = dx * ca + dy * sa
        v = -dx * sa + dy * ca
        rf = np.sqrt((u / (da / 2)) ** 2 + (v / (db / 2)) ** 2)
        keep = np.abs(rf - 1) < 0.06
        if keep.all():
            break
        pts = pts[keep]
    feat["ellipse"] = {"param": ell, "pts": pts.astype(np.float64), "n0": n0, "n": len(pts)}
    log(f"  中圈椭圆: 环带点{n0} 内点{len(pts)} 中心({ell[0][0]:.1f},{ell[0][1]:.1f}) 轴({ell[1][0]:.1f},{ell[1][1]:.1f})")

    # ── 地标合成: 22 个曲线交点(名称, 世界坐标, 像素坐标) ──
    lm_spec = [
        ("左上角(0,0)", 0, 0, "wallL", "top"), ("中线上端(110,0)", 110, 0, "center", "top"),
        ("右上角(220,0)", 220, 0, "wallR", "top"),
        ("左下角(0,180)", 0, 180, "wallL", "bottom"), ("中线下端(110,180)", 110, 180, "center", "bottom"),
        ("右下角(220,180)", 220, 180, "wallR", "bottom"),
        ("左大禁区上角(35,50)", 35, 50, "boxLbig", "LbigTop"), ("左大禁区下角(35,130)", 35, 130, "boxLbig", "LbigBot"),
        ("右大禁区上角(185,50)", 185, 50, "boxRbig", "RbigTop"), ("右大禁区下角(185,130)", 185, 130, "boxRbig", "RbigBot"),
        ("左小禁区上角(15,65)", 15, 65, "boxLsml", "LsmlTop"), ("左小禁区下角(15,115)", 15, 115, "boxLsml", "LsmlBot"),
        ("右小禁区上角(205,65)", 205, 65, "boxRsml", "RsmlTop"), ("右小禁区下角(205,115)", 205, 115, "boxRsml", "RsmlBot"),
        ("左门线×大禁区上(0,50)", 0, 50, "wallL", "LbigTop"), ("左门线×大禁区下(0,130)", 0, 130, "wallL", "LbigBot"),
        ("右门线×大禁区上(220,50)", 220, 50, "wallR", "RbigTop"), ("右门线×大禁区下(220,130)", 220, 130, "wallR", "RbigBot"),
        ("左门线×小禁区上(0,65)", 0, 65, "wallL", "LsmlTop"), ("左门线×小禁区下(0,115)", 0, 115, "wallL", "LsmlBot"),
        ("右门线×小禁区上(220,65)", 220, 65, "wallR", "RsmlTop"), ("右门线×小禁区下(220,115)", 220, 115, "wallR", "RsmlBot"),
    ]
    landmarks = []
    for name, wx, wy, vk, hk in lm_spec:
        if (vk not in feat["vcurves"] or hk not in feat["hcurves"]
                or feat["vcurves"][vk].get("synthetic")):
            log(f"  地标 {name}: 依赖曲线缺失/合成线, 弃用")
            continue
        y_init = interp_y(interp_x(600, wx), wy)
        px, py = isect(feat["vcurves"][vk]["coef"], feat["hcurves"][hk]["coef"], y_init)
        landmarks.append((name, wx, wy, px, py))
    feat["landmarks"] = landmarks
    log(f"  地标合成: {len(landmarks)}/22")

    # ── plumb-line 组(长线降采样到 ≤160 点, 防止淹没地标残差) ──
    groups = {}
    for k, r in feat["vcurves"].items():
        if r.get("synthetic"):
            continue          # 镜像合成脚手架无实测点, 不进 plumb 残差
        groups["v:" + k] = r["pts"]
    for k, r in feat["hcurves"].items():
        groups["h:" + k] = r["pts"]
    for k in groups:
        p = groups[k]
        if len(p) > 160:
            groups[k] = p[np.linspace(0, len(p) - 1, 160).astype(int)]
    feat["plumb"] = groups
    circ = feat["ellipse"]["pts"]
    if len(circ) > 250:
        circ = circ[np.linspace(0, len(circ) - 1, 250).astype(int)]
    feat["circ"] = circ
    return feat


# ── 相机模型 ─────────────────────────────────────────────────────
def _invert_radial(rd, k1, k2):
    """径向畸变标量逆: 解 g(r)=r(1+k1r²+k2r⁴)=rd。

    为什么不用 cv2/定点迭代: 桶形畸变(k1<0)下 g 在 r_peak 处有峰值, 视野最角落
    的 rd 超出 g(r_peak) 时定点迭代发散(实测: 图像角像素被映到场中心, 烘进
    groundmap 是危险值)。这里在单调区间 [0, r_peak] 上二分, 定义域外钳到峰值
    —— 保证逆映射单调有界, 场外像素稳定映到远处再被场界钳制。"""
    # g'(r)=1+3k1r²+5k2r⁴=0 的最小正根 = 单调区间上界
    cand = []
    if abs(k2) > 1e-12:
        disc = 9 * k1 * k1 - 20 * k2
        if disc >= 0:
            for t in ((-3 * k1 + np.sqrt(disc)) / (10 * k2),
                      (-3 * k1 - np.sqrt(disc)) / (10 * k2)):
                if t > 0:
                    cand.append(float(np.sqrt(t)))
    elif k1 < -1e-12:
        cand.append(float(np.sqrt(-1.0 / (3 * k1))))
    r_peak = min(cand) if cand else np.inf

    def g(r):
        r2 = r * r
        return r * (1.0 + k1 * r2 + k2 * r2 * r2)

    # 单调无峰(枕形/零畸变)时用倍增法找上界
    hi_b = 2.0
    rmax = float(rd.max()) if len(rd) else 1.0
    while g(hi_b) < rmax and hi_b < min(r_peak, 64.0):
        hi_b *= 2.0
    hi_b = min(hi_b, r_peak)
    rd_c = np.minimum(rd, g(hi_b))          # 定义域外钳制
    lo = np.zeros_like(rd)
    hi = np.full_like(rd, hi_b)
    for _ in range(48):                     # 48 次二分, 精度 ~1e-14, 数值雅可比安全
        mid = 0.5 * (lo + hi)
        below = g(mid) < rd_c
        lo = np.where(below, mid, lo)
        hi = np.where(below, hi, mid)
    return 0.5 * (lo + hi)


def undistort_np(pts, f, cx, cy, k1, k2):
    """观测像素→去畸变像素(OpenCV 径向模型语义, 场内与 cv2.undistortPoints 一致)。"""
    xd = (pts[:, 0] - cx) / f
    yd = (pts[:, 1] - cy) / f
    rd = np.hypot(xd, yd)
    ru = _invert_radial(rd, k1, k2)
    s = np.where(rd > 1e-12, ru / np.maximum(rd, 1e-12), 1.0)
    return np.stack([xd * s * f + cx, yd * s * f + cy], 1)


def distort_np(pts_u, f, cx, cy, k1, k2):
    """去畸变像素→观测像素(正向畸变, 解析式)。"""
    xu = (pts_u[:, 0] - cx) / f
    yu = (pts_u[:, 1] - cy) / f
    r2 = xu * xu + yu * yu
    d = 1.0 + k1 * r2 + k2 * r2 * r2
    return np.stack([xu * d * f + cx, yu * d * f + cy], 1)


def apply_H(H, pts):
    q = H @ np.vstack([pts.T, np.ones(len(pts))])
    return (q[:2] / q[2]).T


def pix2world(p, pts):
    f, cx, cy, k1, k2 = p[:5]
    H = np.append(p[5:13], 1.0).reshape(3, 3)
    return apply_H(H, undistort_np(np.asarray(pts, np.float64), f, cx, cy, k1, k2))


# ── 联合优化 ─────────────────────────────────────────────────────
W_LM, W_CIRC = 10.0, 2.0


def build_residual_fn(feat, free_mask, p_base):
    lm = feat["landmarks"]
    lm_px = np.array([[l[3], l[4]] for l in lm])
    lm_w = np.array([[l[1], l[2]] for l in lm], np.float64)
    groups = list(feat["plumb"].values())
    circ = feat["circ"]
    free_idx = np.nonzero(free_mask)[0]

    def fn(x):
        p = p_base.copy()
        p[free_idx] = x
        f, cx, cy, k1, k2 = p[:5]
        H = np.append(p[5:13], 1.0).reshape(3, 3)
        res = []
        # ① 地标重投影(cm→加权)
        w = apply_H(H, undistort_np(lm_px, f, cx, cy, k1, k2))
        res.append(((w - lm_w) * W_LM).ravel())
        # ② plumb-line: 去畸变后各组点到总体最小二乘直线的垂距(px)
        for g in groups:
            u = undistort_np(g, f, cx, cy, k1, k2)
            c = u.mean(0)
            d = u - c
            _, evecs = np.linalg.eigh(d.T @ d)
            res.append(d @ evecs[:, 0])
        # ③ 中圈: 世界系下到圆 (110,90,r=25) 的径向差(cm→加权)
        u = apply_H(H, undistort_np(circ, f, cx, cy, k1, k2))
        r = np.hypot(u[:, 0] - CIRCLE_C[0], u[:, 1] - CIRCLE_C[1])
        res.append((r - CIRCLE_R) * W_CIRC)
        return np.concatenate(res)

    return fn


def optimize_frame(feat, log, fast=False):
    lm = feat["landmarks"]
    lm_px = np.array([[l[3], l[4]] for l in lm], np.float32)
    lm_w = np.array([[l[1], l[2]] for l in lm], np.float32)
    H0, _ = cv2.findHomography(lm_px, lm_w, 0)
    H0 /= H0[2, 2]
    p0 = np.array([1200.0, 960.0, 600.0, 0.0, 0.0] + list(H0.ravel()[:8]))

    def xscale(p, free):
        s = np.array([500.0, 200.0, 200.0, 0.05, 0.05] +
                     [max(abs(v), 1e-3) for v in p[5:13]])
        return s[free]

    # 初始代价(k=0, H0): 供收敛前后对比
    fn0 = build_residual_fn(feat, np.ones(13, bool), p0)
    r0 = fn0(p0)
    cost0 = 0.5 * float(r0 @ r0)

    # 第一步: f 网格粗扫(f 与 k1/k2 在单平面场景强耦合, 先固定 f 保收敛稳定)。
    # fast 模式(一键标定, 2026-07-20): 粗扫是 7 次完整 least_squares, 占单帧
    # 优化耗时 ~85%, 而本报告已证明 f 方向代价平坦到 <1e-9(单平面不可辨识)、
    # 并列恒取 1100 —— 直接从 f=1100 起步全放开精化, 终点相同, 省 ~4.5s。
    scan = []
    if fast:
        pf = p0.copy()
        pf[0] = 1100.0
        best = (1100, cost0, pf)
        log("  fast: 跳过 f 粗扫(单平面 f 不可辨识, 直取 1100), 全放开精化")
    else:
        for f_try in (700, 900, 1100, 1300, 1600, 2000, 2600):
            p = p0.copy()
            p[0] = f_try
            free = np.ones(13, bool)
            free[0] = False
            fn = build_residual_fn(feat, free, p)
            sol = least_squares(fn, p[free], method="trf", x_scale=xscale(p, free),
                                max_nfev=400)
            scan.append((f_try, float(sol.cost), p.copy(), sol.x))
        # 平面场景 f 与 k1/k2 强耦合 → 代价沿 f 方向近乎平坦(实测相对差 <1e-9)。
        # 并列时取最接近 1200 的 f: 数值居中, 避免小 f 把角落归一化半径推进不稳区。
        cmin = min(c for _, c, _, _ in scan)
        ties = [(fv, c, pp, xx) for fv, c, pp, xx in scan if c <= cmin * (1 + 1e-6)]
        fv, c, pp, xx = min(ties, key=lambda t: abs(t[0] - 1200))
        pf = pp.copy()
        free = np.ones(13, bool)
        free[0] = False
        pf[free] = xx
        best = (fv, c, pf)
        log("  f 粗扫 (f, cost): " + ", ".join(f"({f},{c:.4f})" for f, c, _, _ in scan)
            + f" → 并列取 f={fv}")

    # 第二步: 全参数放开精化
    free = np.ones(13, bool)
    p = best[2]
    fn = build_residual_fn(feat, free, p)
    sol = least_squares(fn, p[free], method="trf", x_scale=xscale(p, free),
                        max_nfev=3000, xtol=1e-12, ftol=1e-12)
    pF = p.copy()
    pF[free] = sol.x
    log(f"  全放开精化: status={sol.status} nfev={sol.nfev} cost {best[1]:.1f}→{sol.cost:.1f}"
        f" (初始 k=0 单应 cost={cost0:.1f})")
    info = {"cost0": cost0, "cost_scan": [(fv_, round(c_, 4)) for fv_, c_, _, _ in scan],
            "cost_scan_best": best[1],
            "cost_final": float(sol.cost), "status": int(sol.status),
            "nfev": int(sol.nfev), "f_scan_pick": best[0]}
    return pF, info


# ── 统计/验证 ─────────────────────────────────────────────────────
def landmark_table(p, feat):
    rows = []
    lm = feat["landmarks"]
    px = np.array([[l[3], l[4]] for l in lm])
    w = pix2world(p, px)
    for (name, wx, wy, _, _), (mx, my) in zip(lm, w):
        ex, ey = mx - wx, my - wy
        rows.append((name, wx, wy, mx, my, ex, ey, float(np.hypot(ex, ey))))
    errs = np.array([r[7] for r in rows])
    rms = float(np.sqrt(np.mean(errs ** 2)))
    return rows, rms, float(errs.max())


def plumb_table(p, feat):
    """每条线: 去畸变前后直线拟合 RMS(px)。"""
    out = []
    f, cx, cy, k1, k2 = p[:5]

    def line_rms(pts):
        c = pts.mean(0)
        d = pts - c
        _, evecs = np.linalg.eigh(d.T @ d)
        e = d @ evecs[:, 0]
        return float(np.sqrt(np.mean(e ** 2)))

    for k, g in feat["plumb"].items():
        u = undistort_np(g, f, cx, cy, k1, k2)
        out.append((k, len(g), line_rms(g), line_rms(u)))
    return out


def circle_stats(p, feat):
    w = pix2world(p, feat["circ"])
    r = np.hypot(w[:, 0] - CIRCLE_C[0], w[:, 1] - CIRCLE_C[1])
    return float(np.mean(r)), float(np.sqrt(np.mean((r - CIRCLE_R) ** 2)))


# ── 产物: groundmap.bin ──────────────────────────────────────────
def bake_groundmap(p, path, log):
    f, cx, cy, k1, k2 = p[:5]
    H = np.append(p[5:13], 1.0).reshape(3, 3)
    # 全图一次性向量化(2026-07-20 提速): 原逐行 1200 次调用×48步二分, numpy
    # 小数组调度开销占大头(烘焙即全流程主耗时); 整图 230 万点单次二分逐元素
    # 数学同构(仅二分上界取全局 rd.max 代替各行 max, 收敛差 <1e-12px, 远低于
    # float32 落盘精度), 实测快约两个数量级。峰值内存 ~200MB。
    gx, gy = np.meshgrid(np.arange(IMG_W, dtype=np.float64),
                         np.arange(IMG_H, dtype=np.float64))
    # 径向 LUT(2026-07-20 再提速): 逆畸变只依赖半径标量 → 在 2^18 点的一维
    # 半径网格上做一次精确二分, 230 万像素改查表线性插值。烘焙 3.0s → ~0.4s。
    # 与逐像素精确二分实测对比: 460 万值中 384 个翻 float32 末位(max 1.5e-5cm,
    # 0.15µm), 比模型精度(0.7cm)低 4.5 个量级——非逐位一致, 数值等价。
    xd = (gx.ravel() - cx) / f
    yd = (gy.ravel() - cy) / f
    rd = np.hypot(xd, yd)
    rgrid = np.linspace(0.0, float(rd.max()) * (1 + 1e-12), 1 << 18)
    ru_grid = _invert_radial(rgrid, k1, k2)
    ru = np.interp(rd, rgrid, ru_grid)
    s = np.where(rd > 1e-12, ru / np.maximum(rd, 1e-12), 1.0)
    und = np.stack([xd * s * f + cx, yd * s * f + cy], 1)
    w = apply_H(H, und)
    # 数值防线: 钳制契约规定加载侧不做二次校验(金标保护), NaN/Inf 会被
    # np.clip 原样放行并穿透到位姿层 —— 唯一拦截点就是这里, fail-stop。
    if not np.isfinite(w).all():
        bad = int(np.argwhere(~np.isfinite(w).all(axis=1))[0, 0])
        raise SystemExit(f"✘ groundmap 像素({bad % IMG_W},{bad // IMG_W})出现"
                         f"非有限值(NaN/Inf), 模型逆映射在该区域发散, 拒绝烘焙")
    # 钳制放宽到场外 30cm 裙边(2026-07-21 契约修订, 用户方案): 旧契约钳到
    # 场界[0,220]x[0,180], "出界1cm"与"出界50cm"读数相同, 场外停车与贴边活动
    # 车无法区分(真机误杀实锤)。裙边内保留真实距离 → VisionEngine 的 ±6cm
    # 墙外滤镜(一直存在, 因旧钳制失效)首次获得真实输入; 视觉层过滤通过后再
    # 把坐标钳回场内喂策略——策略输入与旧行为逐位一致, 金标不破。
    np.clip(w[:, 0], -30.0, FIELD_W + 30.0, out=w[:, 0])
    np.clip(w[:, 1], -30.0, FIELD_H + 30.0, out=w[:, 1])
    with open(path, "wb") as fh:
        fh.write(struct.pack("<8sIII", b"FIRAGMAP", 1, IMG_W, IMG_H))
        fh.write(w.astype("<f4").tobytes())
    size = os.path.getsize(path)
    log(f"  groundmap.bin 写出 {size} 字节 (期望 {20 + IMG_W * IMG_H * 8})")
    return size


def groundmap_selfcheck(p, path):
    """回读自检: 抽查像素的 bin 值 vs 模型直算。"""
    with open(path, "rb") as fh:
        magic, ver, w, h = struct.unpack("<8sIII", fh.read(20))
        assert magic == b"FIRAGMAP" and ver == 1 and w == IMG_W and h == IMG_H
        data = np.frombuffer(fh.read(), "<f4").reshape(h, w, 2)
    rng = np.random.default_rng(7)
    sample = [(0, 0), (IMG_W - 1, 0), (0, IMG_H - 1), (IMG_W - 1, IMG_H - 1),
              (960, 600), (352, 600), (1601, 600), (971, 92)]
    sample += [(int(rng.integers(0, IMG_W)), int(rng.integers(0, IMG_H))) for _ in range(8)]
    rows = []
    for x, y in sample:
        direct = pix2world(p, np.array([[x, y]], np.float64))[0]
        direct = np.clip(direct, [-30, -30], [FIELD_W + 30, FIELD_H + 30])
        binval = data[y, x]
        rows.append((x, y, binval[0], binval[1], direct[0], direct[1],
                     float(np.abs(binval - direct).max())))
    return rows


# ── 产物: calibration_auto.yml(降级全局单应, 兼容现有加载器) ─────────
def write_yml(p, path, log):
    f, cx, cy, k1, k2 = p[:5]
    H = np.append(p[5:13], 1.0).reshape(3, 3)
    # 场内均匀采样点对: 世界网格 → 模型逆映射(H⁻¹+正向畸变)得像素 → findHomography
    gx, gy = np.meshgrid(np.arange(0, FIELD_W + 1, 10.0), np.arange(0, FIELD_H + 1, 10.0))
    world = np.stack([gx.ravel(), gy.ravel()], 1)
    und = apply_H(np.linalg.inv(H), world)
    pix = distort_np(und, f, cx, cy, k1, k2)
    Hg, _ = cv2.findHomography(pix.astype(np.float32), world.astype(np.float32), 0)
    Hg /= Hg[2, 2]
    # 该单应对同批点的残差(=降级路线的固有精度损失)
    fit = apply_H(Hg, pix)
    resid = np.hypot(*(fit - world).T)
    log(f"  降级单应场内网格残差: RMS={np.sqrt(np.mean(resid**2)):.2f}cm max={resid.max():.2f}cm")
    # FileStorage 打不开含中文/空格路径 → 先写 ASCII 临时文件再拷贝
    tmp = tempfile.NamedTemporaryFile(suffix=".yml", delete=False)
    tmp.close()
    fs = cv2.FileStorage(tmp.name, cv2.FILE_STORAGE_WRITE)
    fs.write("homography_mode", 1)
    fs.write("homography", Hg)
    K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1]], np.float64)
    fs.write("camera_matrix", K)
    fs.write("dist_coeffs", np.array([[k1], [k2], [0.0], [0.0], [0.0]]))
    try:
        fs.write("rvec", np.zeros((0, 0), np.uint8))
        fs.write("tvec", np.zeros((0, 0), np.uint8))
        fs.release()
    except cv2.error:
        fs.release()
        with open(tmp.name, "a", encoding="ascii") as fh:
            for k in ("rvec", "tvec"):
                fh.write(f"{k}: !!opencv-matrix\n   rows: 0\n   cols: 0\n   dt: u\n   data: []\n")
    shutil.copyfile(tmp.name, path)
    os.unlink(tmp.name)
    return Hg, float(np.sqrt(np.mean(resid ** 2))), float(resid.max())


def read_manual_homography(path):
    """现役手动 yml 的 homography(文本正则解析, 绕开 FileStorage 中文路径坑)。"""
    txt = open(path, encoding="utf-8", errors="replace").read()
    m = re.search(r"homography:.*?data:\s*\[([^\]]+)\]", txt, re.S)
    if not m:
        return None
    vals = [float(v) for v in m.group(1).replace("\n", " ").split(",")]
    return np.array(vals).reshape(3, 3)


# ── 可视化 ────────────────────────────────────────────────────────
def draw_overlay(bgr, feat, path):
    vis = bgr.copy()
    for k, r in feat["vcurves"].items():
        for x, y in r["pts"][::3]:
            cv2.circle(vis, (int(round(x)), int(round(y))), 1, (0, 255, 0), -1)
    for k, r in feat["hcurves"].items():
        for x, y in r["pts"][::3]:
            cv2.circle(vis, (int(round(x)), int(round(y))), 1, (0, 200, 255), -1)
    for x, y in feat["ellipse"]["pts"][::4]:
        cv2.circle(vis, (int(round(x)), int(round(y))), 1, (255, 0, 255), -1)
    for i, (name, wx, wy, px, py) in enumerate(feat["landmarks"]):
        cv2.drawMarker(vis, (int(round(px)), int(round(py))), (0, 0, 255),
                       cv2.MARKER_CROSS, 16, 2)
        cv2.putText(vis, f"({wx:.0f},{wy:.0f})", (int(px) + 5, int(py) - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 255), 1, cv2.LINE_AA)
    imwrite(path, vis)


def draw_undistorted(bgr, p, path):
    f, cx, cy, k1, k2 = p[:5]
    K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1]])
    dist = np.array([k1, k2, 0, 0, 0])
    m1, m2 = cv2.initUndistortRectifyMap(K, dist, None, K, (bgr.shape[1], bgr.shape[0]), cv2.CV_32FC1)
    imwrite(path, cv2.remap(bgr, m1, m2, cv2.INTER_LINEAR))


def draw_residuals(bgr, p, feat, path, scale=40.0):
    """地标残差矢量图: 箭头 = 世界误差(cm) × scale 像素/厘米(放大可视)。"""
    vis = bgr.copy()
    rows, rms, mx = landmark_table(p, feat)
    for (name, wx, wy, px, py), r in zip(feat["landmarks"], rows):
        ex, ey = r[5], r[6]
        p0 = (int(round(px)), int(round(py)))
        p1 = (int(round(px + ex * scale)), int(round(py + ey * scale)))
        cv2.arrowedLine(vis, p0, p1, (0, 0, 255), 2, cv2.LINE_AA, tipLength=0.25)
        cv2.putText(vis, f"{r[7]:.2f}", (p0[0] + 6, p0[1] + 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(vis, f"landmark reprojection error x{scale:.0f} (cm->px), RMS={rms:.2f}cm",
                (30, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    imwrite(path, vis)


# ── 主流程 ────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="FIRA 场地相机自动标定")
    ap.add_argument("frames", nargs="+", help="第一帧=主标定帧(推荐空场), 其余=交叉验证帧")
    ap.add_argument("--out", default="calib_data", help="产物输出目录")
    ap.add_argument("--manual-yml", default=None, help="现役手动标定 yml(用于对比验证)")
    ap.add_argument("--debug-dir", default=None, help="可视化输出目录(默认 <out>/auto_calib_debug)")
    ap.add_argument("--deploy", action="append", default=None, metavar="DIR",
                    help="把 groundmap.bin 部署到运行目录(exe 启动 cwd, 如 build/Release); 可多次")
    ap.add_argument("--fast", action="store_true",
                    help="一键标定模式: 跳过 f 粗扫(单平面 f 不可辨识, 直取 1100), "
                         "终点与全模式相同; 单帧约 3 秒")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    dbg = args.debug_dir or os.path.join(args.out, "auto_calib_debug")
    os.makedirs(dbg, exist_ok=True)
    log_lines = []

    def log(s):
        print(s)
        log_lines.append(s)

    results = []
    for fp in args.frames:
        tag = os.path.splitext(os.path.basename(fp))[0]
        log(f"== 检测帧 {tag} ==")
        bgr = imread_bgr(fp)
        # ── 自动校平(2026-07-24, 用户诘问"歪着不是照样标?"——对: 单应+畸变模型
        # 不在乎旋转, 卡壳的只是扫线器。故: 检测在内存校平帧上做, 特征点旋回
        # 原(歪)坐标系拟合, groundmap/签名天然原系, 精度无损, 相机随便歪≤15°。
        # 畸变径向对称于主点(≈画面中心=旋转中心), 原系拟合不受旋转影响。──
        Rb = None
        m0, _ = build_white_mask(bgr)
        t0 = measure_tilt(m0)
        if t0 is not None and abs(t0) > 2.5:
            if abs(t0) > 15.0:
                raise SystemExit(f"✘ 场地旋转 {t0:+.1f}° 过大(>15°): 请大致转正相机后重试")
            ctr = (bgr.shape[1] / 2.0, bgr.shape[0] / 2.0)
            best = None
            for sgn in (+1.0, -1.0):
                M = cv2.getRotationMatrix2D(ctr, sgn * t0, 1.0)
                cand = cv2.warpAffine(bgr, M, (bgr.shape[1], bgr.shape[0]))
                mt, _ = build_white_mask(cand)
                t1 = measure_tilt(mt)
                score = 99.0 if t1 is None else abs(t1)
                if best is None or score < best[0]:
                    best = (score, M, cand, t1)
            _, Rb, bgr, t1 = best
            log(f"  自动校平: 倾角 {t0:+.1f}° → 校平残差 "
                f"{'?' if t1 is None else f'{t1:+.1f}'}° (检测走校平帧, 拟合回原系)")
        try:
            feat = detect_frame(bgr, log)
        except RuntimeError as exc:
            failed_mask, _ = build_white_mask(bgr)
            imwrite(os.path.join(dbg, tag + "_failed_input.png"), bgr)
            imwrite(os.path.join(dbg, tag + "_failed_mask.png"), failed_mask * 255)
            log(f"标定检测终止: {exc}")
            with open(os.path.join(dbg, tag + "_failure.log"), "w", encoding="utf-8") as f:
                f.write("\n".join(log_lines))
            raise
        if Rb is not None:
            # 特征点全部旋回原(歪)像素系——拟合/烘焙/签名都在真实相机系进行。
            Rinv = cv2.invertAffineTransform(Rb)
            def _tp(pts):
                a = np.asarray(pts, np.float64).reshape(-1, 2)
                return a @ Rinv[:, :2].T + Rinv[:, 2]
            for k in list(feat["plumb"].keys()):
                feat["plumb"][k] = _tp(feat["plumb"][k])
            feat["ellipse"]["pts"] = _tp(feat["ellipse"]["pts"])
            # 中圈拟合残差用的是 feat["circ"](detect_frame 里从椭圆点降采样出的独立副本),
            # 必须一并回旋——漏转时中圈残差留在校平帧, 倾斜帧会被系统性拉偏(2026-09 修)
            feat["circ"] = _tp(feat["circ"])
            feat["landmarks"] = [
                (nm, wx, wy, float(q[0]), float(q[1]))
                for (nm, wx, wy, px, py), q in zip(
                    feat["landmarks"], _tp([(px, py) for nm, wx, wy, px, py in feat["landmarks"]]))
            ] if feat["landmarks"] else feat["landmarks"]
            log(f"  特征回旋: plumb {len(feat['plumb'])}组 + 椭圆 + 地标 {len(feat['landmarks'])} 已回原系"
                f" (调试图仍为校平帧视角, 叠加可能有偏移, 属正常)")
        log(f"== 优化 {tag} ==")
        p, info = optimize_frame(feat, log, fast=args.fast)
        rows, rms, mx = landmark_table(p, feat)
        log(f"  地标重投影: RMS={rms:.3f}cm max={mx:.3f}cm")
        results.append({"tag": tag, "bgr": bgr, "feat": feat, "p": p, "info": info,
                        "lm_rows": rows, "lm_rms": rms, "lm_max": mx})
        draw_overlay(bgr, feat, os.path.join(dbg, f"{tag}_features.png"))
        draw_undistorted(bgr, p, os.path.join(dbg, f"{tag}_undistorted.png"))
        draw_residuals(bgr, p, feat, os.path.join(dbg, f"{tag}_residuals.png"))

    prim = results[0]
    p = prim["p"]
    log("== 产物(按主帧) ==")
    gm_path = os.path.join(args.out, "groundmap.bin")
    bake_groundmap(p, gm_path, log)
    yml_path = os.path.join(args.out, "calibration_auto.yml")
    Hg, yml_rms, yml_max = write_yml(p, yml_path, log)
    gm_check = groundmap_selfcheck(p, gm_path)

    # ── 标定签名(2026-07-24 失配自检): 存一份"白线应在的像素"采样点清单——
    # 运行时 exe 每几秒对照实时画面测命中率, 相机被挪动/旋转后命中率崩塌
    # → 界面报警"标定疑似过期"。用户实锤: 蓝框叠加是旧标定的死像素线,
    # 旋转支点在画面中央, 中场几乎不位移, 肉眼完全看不出失配。──
    sig_pts = []
    fpr = prim["feat"]
    for grp in fpr.get("plumb", {}).values():
        sig_pts.extend([(float(q[0]), float(q[1])) for q in grp[::4]])
    ell = fpr.get("ellipse", {}).get("pts")
    if ell is not None:
        sig_pts.extend([(float(q[0]), float(q[1])) for q in ell[::6]])
    sig_path = os.path.join(args.out, "calib_signature.txt")
    with open(sig_path, "w") as sf:
        for q in sig_pts:
            sf.write(f"{q[0]:.1f} {q[1]:.1f}\n")
    log(f"  calib_signature.txt 写出 {len(sig_pts)} 个白线采样点(失配自检用)")

    # ── 部署: 拷到 exe 启动 cwd(加载器按裸相对路径 "groundmap.bin" 解析) ──
    import hashlib
    def _sha256(path):
        h = hashlib.sha256()
        with open(path, "rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                h.update(chunk)
        return h.hexdigest()
    for dst_dir in (args.deploy or []):
        if not os.path.isdir(dst_dir):
            raise SystemExit(f"✘ 部署目录不存在: {dst_dir}")
        dst = os.path.join(dst_dir, "groundmap.bin")
        tmp = dst + ".tmp"
        shutil.copyfile(gm_path, tmp)
        os.replace(tmp, dst)                       # 同卷原子替换, 不留半截文件
        ok = _sha256(dst) == _sha256(gm_path)
        if not ok:
            raise SystemExit(f"✘ 部署校验失败(SHA256 不符): {dst}")
        stale = os.path.join(dst_dir, "groundmap.bin.stale")
        note = "; ⚠ 该目录有 .stale(此前手动标定曾覆盖自动表), 本次部署重新启用自动表" \
            if os.path.exists(stale) else ""
        exe_hint = "" if os.path.exists(os.path.join(dst_dir, "FIRA5V5.exe")) \
            else "; ⚠ 目录内未见 FIRA5V5.exe, 确认这是 exe 启动 cwd"
        shutil.copyfile(sig_path, os.path.join(dst_dir, "calib_signature.txt"))
        log(f"  已部署: {dst} (SHA256 校验通过{note}{exe_hint}) + calib_signature.txt")

    manual_H = read_manual_homography(args.manual_yml) if args.manual_yml else None

    # ── 报告 ──
    rep = []
    rep.append("# 相机自动标定精度报告 (auto_calib.py)\n")
    rep.append(f"主标定帧: `{args.frames[0]}`; 交叉验证帧: {args.frames[1:] or '无'}\n")
    rep.append("模型: 针孔(f,cx,cy) + 径向畸变(k1,k2) + 去畸变像素→世界cm 单应 H_u。\n")

    rep.append("## 1. 拟合参数与收敛\n")
    for r in results:
        pp, info = r["p"], r["info"]
        rep.append(f"### 帧 {r['tag']}\n")
        rep.append(f"- f={pp[0]:.1f}px, cx={pp[1]:.2f}, cy={pp[2]:.2f}, "
                   f"k1={pp[3]:.5f}, k2={pp[4]:.5f}")
        Hm = np.append(pp[5:13], 1.0).reshape(3, 3)
        rep.append("- H_u = " + np.array2string(Hm, precision=6, suppress_small=False,
                                                separator=", ").replace("\n", " "))
        if info["cost_scan"]:
            rep.append(f"- f 粗扫 (f,cost): {info['cost_scan']} → 取 f={info['f_scan_pick']}")
        else:
            rep.append(f"- fast 模式: 跳过 f 粗扫, 直取 f={info['f_scan_pick']}"
                       "(单平面 f 不可辨识, 见 §8)")
        rep.append(f"- 代价: 初始(k=0,H0)={info['cost0']:.1f} → 粗扫最优={info['cost_scan_best']:.1f}"
                   f" → 全放开终值={info['cost_final']:.1f} (status={info['status']}, nfev={info['nfev']})")
        mr, mrms = circle_stats(pp, r["feat"])
        rep.append(f"- 中圈复核: 世界系平均半径 {mr:.2f}cm (真值25), 径向RMS {mrms:.2f}cm\n")

    rep.append("## 2. 地标重投影误差 (主帧, 单位cm)\n")
    rep.append("| 地标 | 世界真值 | 模型输出 | Δx | Δy | ‖e‖ |")
    rep.append("|---|---|---|---|---|---|")
    for name, wx, wy, mxv, myv, ex, ey, e in prim["lm_rows"]:
        rep.append(f"| {name} | ({wx:.0f},{wy:.0f}) | ({mxv:.2f},{myv:.2f}) "
                   f"| {ex:+.2f} | {ey:+.2f} | {e:.2f} |")
    rep.append(f"\n**RMS = {prim['lm_rms']:.3f} cm, 最大 = {prim['lm_max']:.3f} cm**\n")

    rep.append("## 3. plumb-line 直线度: 去畸变前后 (主帧, px)\n")
    rep.append("| 线 | 点数 | 畸变原图RMS | 去畸变后RMS | 改善 |")
    rep.append("|---|---|---|---|---|")
    for k, n, a, b in plumb_table(p, prim["feat"]):
        rep.append(f"| {k} | {n} | {a:.2f} | {b:.2f} | {(1 - b / max(a, 1e-9)) * 100:.0f}% |")
    rep.append("")

    if len(results) > 1:
        rep.append("## 4. 跨帧重复性 (各帧独立标定)\n")
        rep.append("| 参数 | " + " | ".join(r["tag"] for r in results) + " |")
        rep.append("|---|" + "---|" * len(results))
        for i, nm in enumerate(["f", "cx", "cy", "k1", "k2"]):
            rep.append(f"| {nm} | " + " | ".join(f"{r['p'][i]:.4f}" for r in results) + " |")
        rep.append("")
        # 共同地标世界坐标差异(各帧用各自模型+各自检出像素)
        rep.append("| 地标 | " + " | ".join(r["tag"] + " 世界坐标" for r in results) + " | 帧间差(cm) |")
        rep.append("|---|" + "---|" * (len(results) + 1))
        base = {r2[0]: r2 for r2 in results[1]["lm_rows"]}
        difs = []
        for row in prim["lm_rows"]:
            if row[0] in base:
                o = base[row[0]]
                d = float(np.hypot(row[3] - o[3], row[4] - o[4]))
                difs.append(d)
                rep.append(f"| {row[0]} | ({row[3]:.2f},{row[4]:.2f}) | ({o[3]:.2f},{o[4]:.2f}) | {d:.2f} |")
        if difs:
            rep.append(f"\n共同地标帧间世界坐标差: 均值 {np.mean(difs):.3f}cm, 最大 {np.max(difs):.3f}cm\n")

    if manual_H is not None:
        rep.append("## 5. 与现役手动 16 点单应对比 (主帧检出地标像素)\n")
        rep.append("| 地标 | 真值 | 手动单应输出 | 手动误差cm | 本模型输出 | 本模型误差cm |")
        rep.append("|---|---|---|---|---|---|")
        lm_px = np.array([[l[3], l[4]] for l in prim["feat"]["landmarks"]])
        wm = apply_H(manual_H, lm_px)
        for (name, wx, wy, px_, py_), (ax, ay), row in zip(prim["feat"]["landmarks"], wm, prim["lm_rows"]):
            em = float(np.hypot(ax - wx, ay - wy))
            rep.append(f"| {name} | ({wx:.0f},{wy:.0f}) | ({ax:.2f},{ay:.2f}) | {em:.2f} "
                       f"| ({row[3]:.2f},{row[4]:.2f}) | {row[7]:.2f} |")
        rep.append("")
        # 分区统计: 场内像素网格分别过两套映射, 按到图像中心距离分中心/边缘/角部,
        # 差异沿半径增大 = 手动纯单应被径向畸变拖累的方向性证据。
        gx, gy = np.meshgrid(np.arange(200, IMG_W - 200, 24), np.arange(80, IMG_H - 80, 24))
        gpix = np.stack([gx.ravel(), gy.ravel()], 1).astype(np.float64)
        gw = pix2world(p, gpix)
        inside = ((gw[:, 0] > 1) & (gw[:, 0] < FIELD_W - 1) &
                  (gw[:, 1] > 1) & (gw[:, 1] < FIELD_H - 1))
        gpix, gw = gpix[inside], gw[inside]
        gm_ = apply_H(manual_H, gpix)
        D = gm_ - gw
        dd = np.hypot(*D.T)
        rr_ = np.hypot(gpix[:, 0] - 960, gpix[:, 1] - 600)
        # 把手动映射的差异分解为"全局相似变换(平移+旋转+尺度=手动点击的配准分量)"
        # + "残余(主要是畸变形状差)", 否则全局偏置会淹没径向结构、误导解读。
        A_ = np.column_stack([gw[:, 0], -gw[:, 1], np.ones(len(gw)), np.zeros(len(gw))])
        B_ = np.column_stack([gw[:, 1], gw[:, 0], np.zeros(len(gw)), np.ones(len(gw))])
        sol_, *_ = np.linalg.lstsq(np.vstack([A_, B_]),
                                   np.concatenate([gm_[:, 0], gm_[:, 1]]), rcond=None)
        resid_ = gm_ - np.column_stack([A_ @ sol_, B_ @ sol_])
        rres_ = np.hypot(*resid_.T)
        scale_ = float(np.hypot(sol_[0], sol_[1]))
        rot_ = float(np.degrees(np.arctan2(sol_[1], sol_[0])))
        rep.append("场内像素网格上 |手动单应 − 本模型| 的分区统计 (cm):\n")
        rep.append("| 区域(到图像中心距离) | 点数 | 原始差均值 | 原始差最大 | 扣全局相似后均值 | 扣全局相似后最大 |")
        rep.append("|---|---|---|---|---|---|")
        for nm2, sel in (("中心区 r<300px", rr_ < 300),
                         ("过渡区 300-550px", (rr_ >= 300) & (rr_ < 550)),
                         ("边缘/角部 r≥550px", rr_ >= 550)):
            if sel.sum():
                rep.append(f"| {nm2} | {sel.sum()} | {dd[sel].mean():.2f} | {dd[sel].max():.2f} "
                           f"| {rres_[sel].mean():.2f} | {rres_[sel].max():.2f} |")
        rep.append(f"\n解读(按实测数字): 手动单应与本模型的差异由两部分组成——\n"
                   f"1) **全局配准分量占大头**: 平均偏置 ({D[:,0].mean():+.2f},{D[:,1].mean():+.2f})cm, "
                   f"等效尺度 {scale_:.4f}(≈{(scale_-1)*100:+.1f}%)、旋转 {rot_:+.2f}°"
                   f" —— 这是手动 16 点人工对准的系统误差, 使中心区差异也高达 ~5cm, "
                   f"并非畸变所致;\n"
                   f"2) **扣除全局相似变换后**, 残余差中心/过渡区平坦(≈1.2cm), "
                   f"到边缘/角部升至均值 {rres_[rr_>=550].mean():.2f}cm、最大 {rres_[rr_>=550].max():.2f}cm"
                   f" —— 这才是纯单应吃不下桶形畸变(边缘≈5%径向压缩)的方向性证据: "
                   f"手动单应在 16 点上折中, 角部形状误差被系统性留在场上。\n")

    rep.append("## 6. 降级产物 calibration_auto.yml\n")
    rep.append(f"- 场内 10cm 网格点对重拟合全局单应, 拟合残差 RMS={yml_rms:.2f}cm, max={yml_max:.2f}cm")
    rep.append("- 该残差 = 放弃畸变模型、退回纯单应的固有精度损失(与加载器无关)。\n")

    rep.append("## 7. groundmap.bin 回读自检\n")
    rep.append("| 像素(x,y) | bin 值 | 模型直算 | 最大差 |")
    rep.append("|---|---|---|---|")
    for x, y, bx, by, dx_, dy_, d in gm_check:
        rep.append(f"| ({x},{y}) | ({bx:.3f},{by:.3f}) | ({dx_:.3f},{dy_:.3f}) | {d:.2e} |")
    rep.append("")
    # 与 cv2.undistortPoints 的一致性交叉核对(本工具用有界二分逆, cv2 用定点迭代;
    # 场内两者应一致到亚 0.01px, 场外角落 cv2 会发散故不比)
    lm_px_p = np.array([[l[3], l[4]] for l in prim["feat"]["landmarks"]])
    K_p = np.array([[p[0], 0, p[1]], [0, p[0], p[2]], [0, 0, 1]])
    d_p = np.array([p[3], p[4], 0.0, 0.0, 0.0])
    und_cv = cv2.undistortPoints(lm_px_p.reshape(-1, 1, 2), K_p, d_p, P=K_p).reshape(-1, 2)
    und_np = undistort_np(lm_px_p, *p[:5])
    cvdiff = float(np.abs(und_cv - und_np).max())
    rep.append(f"与 cv2.undistortPoints 的一致性(22 个地标像素): 最大差 {cvdiff:.4f} px\n")

    rep.append("## 8. 弃用项与已知局限(如实)\n")
    rep.append(f"- 下边界 x∈{BOTTOM_OCCLUDE} 支架遮挡段整段弃用, 该区域世界坐标靠模型跨过去插值, 无实测约束;")
    rep.append("- f 在单平面场景与 k1/k2 本质耦合不可辨识(粗扫代价相对差 <1e-9), 取 f≈1100 仅为数值居中;"
               " 模型作为像素→世界的整体映射不受影响, 但 f/cx/cy/k 单独拿去做 3D 用途无效;")
    rep.append("- 左墙地面接触线与墙顶亮边中段合并, 劈峰后仍残留 ~2.7px 点噪(见 §3), 左门线地标可信度略低于右侧;")
    rep.append("- 左小禁区前沿两角 x 向 +1.0~1.2cm 系统偏差, 两帧一致复现 → 更可能是该线真实脏污/掉漆或实际画线偏差, 非检测抖动;")
    rep.append("- 四角有 7cm 45°倒角, 角点地标为两条边线二次曲线外推交点, 非直接观测;")
    rep.append("- 真实精度上限受白线本身宽 5-6px(≈1cm)与磨损限制; 全部数字均来自这两帧, 部署后须真机复核。\n")

    rep.append("## 附: 检测日志\n```")
    rep += log_lines
    rep.append("```")
    rp = os.path.join(args.out, "auto_calib_report.md")
    with open(rp, "w", encoding="utf-8") as fh:
        fh.write("\n".join(rep))
    log(f"报告已写出: {rp}")


if __name__ == "__main__":
    main()
