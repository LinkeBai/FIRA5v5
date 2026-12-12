#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""标定真实精度验收: 把精确打印的 ChArUco 板平放在场上, 用板上角点当独立真值.

为什么需要(2026-09 精度攻关):
  auto_calib_report.md 的"地标误差"拿场地【标准尺寸】当真值。合成实验实锤:
  白线相对标准尺寸有 ±1cm 画线偏差时, 报告口径显示 max 11.5mm, 而真实物理
  误差只有 2.4mm —— 报告数字分不清"标定不准"和"场地画得不准"。
  ChArUco 板(OpenCV aruco 模块, 激光打印尺寸误差 <0.1%)的角点间距是精确已知的,
  且与场地画线无关 → 这才是测"groundmap 把像素映到真实地面有多准"的可靠尺子。

测的是什么:
  每张照片: 板角点(亚像素) → groundmap.bin 双线性查表 → 视差修正(板厚)
  → 与板坐标做 2D 刚体配准(3DOF, 不许缩放) → 残差 = 该处真实映射误差(mm)。
  另报相似配准的尺度偏差(‰): 尺度偏 1‰ ≈ 全场跨度 2.2mm。
  不测的: 整场绝对平移/旋转(板放哪里没有真值)。

用法:
  1) python charuco_verify.py board --out charuco_A3.png   (A3 1:1 打印, 贴平整硬板)
     打印后钢尺量 6 格总长÷6 → --square
  2) 板平放场上拍 6~10 张: 中心/四角/四条边中点, 这些位置正是畸变最大处
  3) python charuco_verify.py verify shots/*.png --groundmap build/Release/groundmap.bin \
        --square 65.0 --thick 3 --cam-height 287
  合格线(目标 3mm): 每张 max < 3mm 且尺度偏差 |‰| < 1。
"""
import argparse
import glob
import os
import struct
import sys

import cv2
import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

# 板型按本机位尺寸定: 相机高 2.87m 时地面仅 ~5.7px/cm, 码每位需 ≥4px 才稳检
# → A3 放 6x4 格、65mm 方格(码 49mm=6位×8mm≈4.7px/位), 4x4 字典位数最少最抗小尺寸
SQUARES = (6, 4)
DICT = cv2.aruco.DICT_4X4_50
MARKER_RATIO = 0.75


def make_board(square_mm, marker_mm=None):
    d = cv2.aruco.getPredefinedDictionary(DICT)
    return cv2.aruco.CharucoBoard(SQUARES, square_mm, marker_mm or square_mm * MARKER_RATIO, d)


def imread(path):
    return cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR)   # 中文路径安全


def load_groundmap(path):
    with open(path, "rb") as fh:
        magic, ver, w, h = struct.unpack("<8sIII", fh.read(20))
        if magic != b"FIRAGMAP" or ver != 1:
            raise SystemExit(f"✘ 不是 FIRAGMAP v1: {path}")
        return np.frombuffer(fh.read(), "<f4").reshape(h, w, 2).astype(np.float64)


def lookup(gm, pts):
    """亚像素双线性查表(C++ 端按整像素查, 验收用双线性以免把量化误差算进标定误差)。"""
    mx = gm[:, :, 0].astype(np.float32)
    my = gm[:, :, 1].astype(np.float32)
    p = pts.reshape(-1, 1, 2).astype(np.float32)
    x = cv2.remap(mx, p[:, :, 0], p[:, :, 1], cv2.INTER_LINEAR).ravel()
    y = cv2.remap(my, p[:, :, 0], p[:, :, 1], cv2.INTER_LINEAR).ravel()
    return np.stack([x, y], 1)


def fit_rigid(src, dst, scale=False):
    """最小二乘 2D 刚体/相似(Umeyama)。返回 (变换后 src, 尺度)。"""
    ms, md = src.mean(0), dst.mean(0)
    a, b = src - ms, dst - md
    U, S, Vt = np.linalg.svd(b.T @ a)
    D = np.diag([1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = (S * np.diag(D)).sum() / (a ** 2).sum() if scale else 1.0
    return (s * (R @ a.T)).T + md, s


def cmd_board(a):
    px_per_mm = 300 / 25.4                      # A3 @300dpi = 4961x3508
    sq = 65.0
    b = make_board(sq)
    w, h = (int(round(n * sq * px_per_mm)) for n in SQUARES)
    canvas = np.full((3508, 4961), 255, np.uint8)
    y0, x0 = (3508 - h) // 2, (4961 - w) // 2
    canvas[y0:y0 + h, x0:x0 + w] = b.generateImage((w, h), marginSize=0, borderBits=1)
    cv2.imencode(".png", canvas)[1].tofile(a.out)
    print(f"已生成 {a.out}: A3 横向 300dpi, {SQUARES[0]}x{SQUARES[1]} 格, 名义方格 {sq}mm")
    print("⚠ 打印时选'实际大小'; 打完钢尺量 6 格总长÷6 作为 --square(打印机常缩放 0.5~2%)")


def cmd_verify(a):
    files = []
    for g in a.images:
        files += sorted(glob.glob(g)) if any(c in g for c in "*?[") else [g]
    gm = load_groundmap(a.groundmap)
    board = make_board(a.square, a.marker)
    dp = cv2.aruco.DetectorParameters()
    dp.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    cp = cv2.aruco.CharucoParameters()
    cp.tryRefineMarkers = True
    det = cv2.aruco.CharucoDetector(board, cp, dp)
    H = a.cam_height
    h_cm = a.thick / 10.0
    nadir = lookup(gm, np.array([[gm.shape[1] / 2.0, gm.shape[0] / 2.0]]))[0]   # 同 VisionEngine
    k = (H - h_cm) / H if H else 1.0

    all_err, worst = [], 0.0
    print(f"{'照片':<34}{'角点':>5}{'板心世界(cm)':>18}{'RMS mm':>9}{'max mm':>9}{'尺度‰':>8}")
    for f in files:
        img = imread(f)
        if img is None:
            print(f"{os.path.basename(f):<34} 读不出")
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        cc, ci, _, _ = det.detectBoard(gray)
        if ci is None or len(ci) < 8:
            print(f"{os.path.basename(f):<34} 角点<8, 跳过(板被遮挡/过暗?)")
            continue
        obj, ip = board.matchImagePoints(cc, ci)
        obj = obj.reshape(-1, 3)[:, :2] / 10.0              # mm → cm
        w = lookup(gm, ip.reshape(-1, 2))
        w = nadir + (w - nadir) * k                         # 板面高出地面 thick → 视差修正
        fit, _ = fit_rigid(obj, w)
        e = np.hypot(*(fit - w).T) * 10.0                   # mm
        _, s = fit_rigid(obj, w, scale=True)
        all_err.append(e)
        worst = max(worst, e.max())
        c = w.mean(0)
        print(f"{os.path.basename(f):<34}{len(e):>5}{f'({c[0]:.1f},{c[1]:.1f})':>18}"
              f"{np.sqrt(np.mean(e**2)):>9.2f}{e.max():>9.2f}{(s - 1) * 1000:>+8.2f}")
        if a.debug_dir:
            os.makedirs(a.debug_dir, exist_ok=True)
            vis = img.copy()
            for (x, y), ee in zip(ip.reshape(-1, 2), e):
                col = (0, 200, 0) if ee < 2 else (0, 200, 255) if ee < 3 else (0, 0, 255)
                cv2.circle(vis, (int(x), int(y)), 4, col, -1)
            cv2.imencode(".png", vis)[1].tofile(os.path.join(a.debug_dir, "verify_" + os.path.basename(f)))
    if not all_err:
        raise SystemExit("✘ 没有可用照片")
    e = np.concatenate(all_err)
    print(f"\n总计 {len(e)} 角点: RMS={np.sqrt(np.mean(e**2)):.2f}mm P95={np.percentile(e, 95):.2f}mm max={worst:.2f}mm")
    print("✔ 达标(≤3mm)" if worst <= 3.0 else "✘ 未达标: 看哪张照片(哪个区域)超差, 该区域就是模型短板")


def main():
    ap = argparse.ArgumentParser(description="ChArUco 板验收标定真实精度")
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("board")
    b.add_argument("--out", default="charuco_A3.png")
    v = sub.add_parser("verify")
    v.add_argument("images", nargs="+")
    v.add_argument("--groundmap", required=True)
    v.add_argument("--square", type=float, required=True, help="钢尺实测方格边长 mm")
    v.add_argument("--marker", type=float, default=None, help="码边长 mm(默认 0.75×方格)")
    v.add_argument("--thick", type=float, default=0.0, help="板+底板厚度 mm(视差修正用)")
    v.add_argument("--cam-height", type=float, default=287.0, help="相机离地高度 cm(parallax.ini)")
    v.add_argument("--debug-dir", default=None)
    a = ap.parse_args()
    {"board": cmd_board, "verify": cmd_verify}[a.cmd](a)


if __name__ == "__main__":
    main()
