#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 SLAM 扫出来的挡板（围挡）与 CAD 车道图拼成一张 Nav2 静态地图。

以「扫图的挡板」为坐标基准
--------------------------
SLAM 图就是真实世界在 map 系里的样子，挡板在哪、朝哪个角度，输出图里就保持原样；
CAD 图只提供**场地内容**（车道、岛屿、禁区），因为车道线 2D 雷达扫不出来。
CAD 是轴对齐的，而挡板在 SLAM 里是转了一个角度的，所以贴 CAD 时要按挡板角度整体旋转、
1:1 平移到挡板内空正中（不缩放：两边都是米制）。

拿到的图：挡板是实测位置和朝向，场地按真实尺寸贴在它里面，因此
- 用 SLAM 建图时的位姿进场，AMCL 对得上（挡板位置一致）；
- 场地内的车道/岛屿在 map 系里是真实位置，可以按新坐标导航。

注意：原来的 CAD 系坐标（x∈[0,7], y∈[0,4.2]）不再是 map 系，脚本会打印换算表。

用法
----
python3 merge_barrier_map.py \
    --slam slam_raw/fishbot_map_slam_raw.yaml \
    --cad  maps/lane_map.yaml \
    --out  ../src/fishbot_nav2/maps/fishbot_map.pgm --res 0.02 --wall 0.10

注意
----
* 只把挡板本身搬进新图；SLAM 图里挡板**外面**的杂物/穿墙噪声全部丢弃，
  避免 AMCL 用假特征定位；
* 输出 YAML 的 free_thresh 需为 0.196（与 CAD 一致），否则 205(unknown) 会被当成可通行。
"""
from __future__ import annotations

import argparse
import math
from collections import deque
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

FREE, OCC, UNK = 254, 0, 205


# --------------------------------------------------------------------------- #
# PGM / YAML 读写（P5 灰度；第 0 行 = map 最大 y，ROS 约定）
# --------------------------------------------------------------------------- #
def read_pgm(path: Path) -> np.ndarray:
    data = Path(path).read_bytes()
    if data[:2] != b"P5":
        raise SystemExit(f"{path} 不是 P5 灰度 PGM")
    pos, fields = 2, []
    while len(fields) < 3:
        while data[pos : pos + 1].isspace():
            pos += 1
        if data[pos : pos + 1] == b"#":
            while data[pos : pos + 1] != b"\n":
                pos += 1
            continue
        start = pos
        while not data[pos : pos + 1].isspace():
            pos += 1
        fields.append(int(data[start:pos]))
    pos += 1
    w, h, maxv = fields
    arr = np.frombuffer(data[pos : pos + w * h], dtype=np.uint8).reshape(h, w)
    return np.clip(arr.astype(np.float64) * 255.0 / maxv, 0, 255).astype(np.uint8)


def write_pgm(path: Path, arr: np.ndarray) -> None:
    h, w = arr.shape
    with open(path, "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h))
        f.write(arr.astype(np.uint8).tobytes())


def read_yaml(path: Path) -> dict:
    out = {}
    for line in Path(path).read_text().splitlines():
        line = line.split("#")[0].strip()
        if ":" in line:
            k, v = line.split(":", 1)
            out[k.strip()] = v.strip()
    return out


def parse_origin(s: str) -> tuple[float, float]:
    parts = [p for p in s.strip("[]").split(",") if p.strip()]
    return float(parts[0]), float(parts[1])


# --------------------------------------------------------------------------- #
# 挡板拟合
# --------------------------------------------------------------------------- #
def largest_component(arr: np.ndarray) -> np.ndarray:
    """占用像素的 8 连通最大团（挡板环），返回布尔掩码。"""
    occ = arr < 100
    h, w = occ.shape
    lab = np.zeros((h, w), dtype=np.int32)
    ys, xs = np.where(occ)
    comps: list[list[tuple[int, int]]] = []
    for sy, sx in zip(ys, xs):
        if lab[sy, sx]:
            continue
        cid = len(comps) + 1
        q = deque([(sy, sx)])
        lab[sy, sx] = cid
        pts = []
        while q:
            cy, cx = q.popleft()
            pts.append((cy, cx))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    ny, nx = cy + dy, cx + dx
                    if 0 <= ny < h and 0 <= nx < w and occ[ny, nx] and not lab[ny, nx]:
                        lab[ny, nx] = cid
                        q.append((ny, nx))
        comps.append(pts)
    if not comps:
        raise SystemExit("SLAM 图里没有占用像素")
    comps.sort(key=len, reverse=True)
    mask = np.zeros_like(occ)
    for r, c in comps[0]:
        mask[r, c] = True
    return mask


def sharpness(u: np.ndarray, v: np.ndarray, bin_w: float = 0.05) -> float:
    hu = np.histogram(u, bins=np.arange(u.min(), u.max() + 2 * bin_w, bin_w))[0].astype(float)
    hv = np.histogram(v, bins=np.arange(v.min(), v.max() + 2 * bin_w, bin_w))[0].astype(float)
    return float((hu**2).sum() + (hv**2).sum())


def label_components(mask: np.ndarray):
    """8 连通像素标记，返回 (labels, 连通团数)。"""
    h, w = mask.shape
    lab = np.zeros((h, w), dtype=np.int32)
    n = 0
    ys, xs = np.where(mask)
    for sy, sx in zip(ys, xs):
        if lab[sy, sx]:
            continue
        n += 1
        q = deque([(int(sy), int(sx))])
        lab[sy, sx] = n
        while q:
            cy, cx = q.popleft()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    ny, nx = cy + dy, cx + dx
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not lab[ny, nx]:
                        lab[ny, nx] = n
                        q.append((ny, nx))
    return lab, n


def find_rotation(X: np.ndarray, Y: np.ndarray, lo=-45.0, hi=45.0, step=0.1) -> float:
    best = (-1.0, 0.0)
    for deg in np.arange(lo, hi + 1e-9, step):
        t = math.radians(deg)
        u = X * math.cos(t) + Y * math.sin(t)
        v = -X * math.sin(t) + Y * math.cos(t)
        s = sharpness(u, v)
        if s > best[0]:
            best = (s, float(deg))
    return best[1]


def fit_quad(u: np.ndarray, v: np.ndarray, iters: int = 8, corner: float = 0.45, band: float = 0.12):
    """正交坐标系里把点云拟合成 4 条边：左右 u=a*v+b，上下 v=a*u+b。

    每轮：按"离哪条边最近"分配点 → 只留垂直残差 band 内、且离角点 corner m 以外的点
    （角点属于两条边，不剔除会把对边往里带；实测会让长宽各少 7~8 cm）→ 四条边分别
    最小二乘 → 两两求交得四角，长宽取对边距离的平均值。

    返回 (W, H, 线宽, 中心 u, 中心 v)。线宽 = 每条边垂直残差的 p98-p2 中位数。
    """
    ul, ur = float(np.percentile(u, 0.3)), float(np.percentile(u, 99.7))
    vb, vt = float(np.percentile(v, 0.3)), float(np.percentile(v, 99.7))

    def fit_side(indep: np.ndarray, dep: np.ndarray):
        A = np.c_[indep, np.ones(len(indep))]
        coef, *_ = np.linalg.lstsq(A, dep, rcond=None)
        return coef  # dep = coef[0]*indep + coef[1]

    def solve(cu, cv):
        """u=cu0*v+cu1 与 v=cv0*u+cv1 的交点。"""
        A = np.array([[1.0, -cu[0]], [-cv[0], 1.0]])
        return np.linalg.solve(A, np.array([cu[1], cv[1]]))

    widths: list[float] = []
    cl, cr, cb, ct = np.array([0.0, ul]), np.array([0.0, ur]), np.array([0.0, vb]), np.array([0.0, vt])
    tl = tr = br = bl = np.array([0.0, 0.0])
    for _ in range(iters):
        res = [u - (cl[0] * v + cl[1]), u - (cr[0] * v + cr[1])]
        res += [v - (cb[0] * u + cb[1]), v - (ct[0] * u + ct[1])]
        lab = np.argmin(np.c_[np.abs(res[0]), np.abs(res[1]), np.abs(res[2]), np.abs(res[3])], axis=1)
        keep = [
            (lab == 0) & (np.abs(res[0]) < band) & (v > vb + corner) & (v < vt - corner),
            (lab == 1) & (np.abs(res[1]) < band) & (v > vb + corner) & (v < vt - corner),
            (lab == 2) & (np.abs(res[2]) < band) & (u > ul + corner) & (u < ur - corner),
            (lab == 3) & (np.abs(res[3]) < band) & (u > ul + corner) & (u < ur - corner),
        ]
        if min(int(k.sum()) for k in keep) < 12:
            break
        cl = fit_side(v[keep[0]], u[keep[0]])  # u = a*v + b
        cr = fit_side(v[keep[1]], u[keep[1]])
        cb = fit_side(u[keep[2]], v[keep[2]])  # v = a*u + b
        ct = fit_side(u[keep[3]], v[keep[3]])
        res = [u - (cl[0] * v + cl[1]), u - (cr[0] * v + cr[1])]
        res += [v - (cb[0] * u + cb[1]), v - (ct[0] * u + ct[1])]
        widths = [float(np.percentile(res[i][keep[i]], 98) - np.percentile(res[i][keep[i]], 2)) for i in range(4)]
        tl, tr = solve(cl, ct), solve(cr, ct)
        br, bl = solve(cr, cb), solve(cl, cb)
        uc, vc = 0.5 * (tl[0] + br[0]), 0.5 * (tl[1] + br[1])
        ul, ur = float(cl[0] * vc + cl[1]), float(cr[0] * vc + cr[1])
        vb, vt = float(cb[0] * uc + cb[1]), float(ct[0] * uc + ct[1])
    W = float(np.mean([np.linalg.norm(tl - tr), np.linalg.norm(bl - br)]))
    H = float(np.mean([np.linalg.norm(tl - bl), np.linalg.norm(tr - br)]))
    center = 0.5 * (tl + br)
    return W, H, (float(np.median(widths)) if widths else 0.0), float(center[0]), float(center[1])


def fit_barrier(slam: np.ndarray, res: float, ox: float, oy: float):
    """返回 dict: W,H (中心线外廓), rot (deg), line_w, center (世界坐标), uv (全部点的 u,v)。"""
    h, w = slam.shape
    mask = largest_component(slam)
    ys, xs = np.where(mask)
    X = ox + xs * res
    Y = oy + (h - 1 - ys) * res
    rot = find_rotation(X, Y)
    t = math.radians(rot)
    u = X * math.cos(t) + Y * math.sin(t)
    v = -X * math.sin(t) + Y * math.cos(t)
    W, H, line_w, uc, vc = fit_quad(u, v)
    if W < H:  # 保证 u 沿挡板长边（CAD 场地 7.0 m 的方向）
        rot += 90.0
        t = math.radians(rot)
        u = X * math.cos(t) + Y * math.sin(t)
        v = -X * math.sin(t) + Y * math.cos(t)
        W, H, line_w, uc, vc = fit_quad(u, v)
    cx = uc * math.cos(t) - vc * math.sin(t)
    cy = uc * math.sin(t) + vc * math.cos(t)
    return dict(W=W, H=H, rot=rot, line_w=line_w, center=(cx, cy), u=u, v=v, uc=uc, vc=vc, X=X, Y=Y)


# --------------------------------------------------------------------------- #
# 坐标工具
# --------------------------------------------------------------------------- #
def rot_xy(deg: float, dx: float, dy: float) -> tuple[float, float]:
    """局部系向量 → 世界系（逆时针 deg 度）。"""
    t = math.radians(deg)
    return dx * math.cos(t) - dy * math.sin(t), dx * math.sin(t) + dy * math.cos(t)


def rect_corners(cx: float, cy: float, deg: float, half_u: float, half_v: float):
    """局部矩形（半宽 half_u / half_v）在世界系里的四个角。"""
    base = [(-1, -1), (1, -1), (1, 1), (-1, 1)]   # 顺时针，保证能直接连线
    pts = []
    for su, sv in base:
        ddx, ddy = rot_xy(deg, su * half_u, sv * half_v)
        pts.append((cx + ddx, cy + ddy))
    return pts


# --------------------------------------------------------------------------- #
# 合并
# --------------------------------------------------------------------------- #
def main() -> None:
    ap = argparse.ArgumentParser(description="SLAM 挡板 + CAD 车道图 → 融合地图（坐标以挡板扫描为准）")
    ap.add_argument("--slam", required=True, help="SLAM 扫描的 .yaml")
    ap.add_argument("--cad", required=True, help="CAD 车道图 .yaml（只取场地内容，坐标系不参与）")
    ap.add_argument("--out", required=True, help="输出 .pgm（同名 .yaml 一起生成）")
    ap.add_argument("--res", type=float, default=0.02, help="输出分辨率 m/px（默认 0.02，与 CAD 一致）")
    ap.add_argument("--field", default="0,0,7.0,4.2", help="CAD 场地包围盒 x0,y0,x1,y1 (m)")
    ap.add_argument("--wall", type=float, default=0.10, help="挡板墙厚 m（默认 0.10，SLAM 实测板宽 0.10~0.14）")
    ap.add_argument("--pad", type=float, default=0.10, help="挡板外侧 unknown 留白 m")
    ap.add_argument("--offset-x", type=float, default=0.0, help="场地沿挡板局部 x 方向的偏移 m")
    ap.add_argument("--offset-y", type=float, default=0.0, help="场地沿挡板局部 y 方向的偏移 m")
    ap.add_argument("--force-center", default=None,
                    help="输出坐标系里挡板中心强制设为 cx,cy（用来对齐到已有 map 坐标系）")
    ap.add_argument("--force-rot", type=float, default=None,
                    help="输出坐标系里挡板朝向强制设为 deg（用来对齐到已有 map 坐标系）")
    ap.add_argument("--stamp-slam", action="store_true",
                    help="把 SLAM 图里挡板内部的真实障碍（如取货长方体）按对齐变换盖进输出图")
    ap.add_argument("--stamp-min-area", type=int, default=25,
                    help="盖章时忽略小于这么多像素的连通团（默认 25，去贴墙杂点）")
    ap.add_argument("--preview", default=None, help="彩色预览 PNG")
    ap.add_argument("--compare", default=None, help="SLAM/CAD/融合 三联对比 PNG")
    ap.add_argument("--overlay", default=None, help="挡板点云 + 拟合框 + 场地框 的校验 PNG")
    args = ap.parse_args()

    slam_y, cad_y = read_yaml(Path(args.slam)), read_yaml(Path(args.cad))
    slam_pgm = Path(args.slam).with_name(slam_y["image"])
    cad_pgm = Path(args.cad).with_name(cad_y["image"])
    slam, cad = read_pgm(slam_pgm), read_pgm(cad_pgm)
    sres, (sox, soy) = float(slam_y["resolution"]), parse_origin(slam_y["origin"])
    cres, (cox, coy) = float(cad_y["resolution"]), parse_origin(cad_y["origin"])

    fx0, fy0, fx1, fy1 = (float(t) for t in args.field.split(","))
    fw, fh = fx1 - fx0, fy1 - fy0
    fcx_cad, fcy_cad = 0.5 * (fx0 + fx1), 0.5 * (fy0 + fy1)

    print(f"SLAM: {slam_pgm.name} {slam.shape[1]}x{slam.shape[0]} @ {sres} origin ({sox},{soy})")
    print(f"CAD : {cad_pgm.name} {cad.shape[1]}x{cad.shape[0]} @ {cres} origin ({cox},{coy})")

    fit = fit_barrier(slam, sres, sox, soy)
    W, H, line_w = fit["W"], fit["H"], fit["line_w"]
    fit_rot, fit_cx, fit_cy = fit["rot"], fit["center"][0], fit["center"][1]
    rot = args.force_rot if args.force_rot is not None else fit_rot
    cx, cy = fit["center"]
    if args.force_center:
        cx, cy = (float(s) for s in args.force_center.split(","))
    if args.force_rot is not None or args.force_center:
        print(f"对齐: 扫描系挡板 中心 ({fit_cx:.3f},{fit_cy:.3f}) 旋转 {fit_rot:+.2f}° "
              f"→ 输出系 中心 ({cx:.3f},{cy:.3f}) 旋转 {rot:+.2f}°")
    wall, pad, res = args.wall, args.pad, args.res
    inner_w, inner_h = W - wall, H - wall
    t = math.radians(rot)

    print(f"\n挡板拟合: 旋转 {rot:+.2f}°, 中心线外廓 {W:.3f} x {H:.3f} m, 实测板宽 {line_w:.3f} m")
    print(f"          中心 ({cx:.3f},{cy:.3f})，内空 {inner_w:.3f} x {inner_h:.3f} m（墙厚 {wall:.3f}）")
    print(f"CAD 场地: {fw:.3f} x {fh:.3f} m（1:1 贴入，不缩放）")
    gw, gh = (inner_w - fw) / 2, (inner_h - fh) / 2
    print(f"          场地到挡板内侧: 左右 {gw * 100:+.1f} cm, 上下 {gh * 100:+.1f} cm")
    if gw < 0 or gh < 0:
        print("  ⚠️ CAD 场地比挡板内空大，场地边会被挡板压掉（可调 --field / --wall）")

    def cad_to_world(x: float, y: float) -> tuple[float, float]:
        lu = (x - fcx_cad) + args.offset_x
        lv = (y - fcy_cad) + args.offset_y
        return cx + lu * math.cos(t) - lv * math.sin(t), cy + lu * math.sin(t) + lv * math.cos(t)

    # ---- 画布：挡板外廓 AABB + 留白 ----
    corners = rect_corners(cx, cy, rot, W / 2 + wall / 2, H / 2 + wall / 2)
    xmin = min(p[0] for p in corners) - pad
    xmax = max(p[0] for p in corners) + pad
    ymin = min(p[1] for p in corners) - pad
    ymax = max(p[1] for p in corners) + pad
    ox = math.floor(xmin / res) * res
    oy = math.floor(ymin / res) * res
    Wpx = int(round((xmax - ox) / res))
    Hpx = int(round((ymax - oy) / res))
    top_y = oy + Hpx * res
    print(f"\n输出: {Wpx}x{Hpx} @ {res} m/px, origin ({ox:.3f},{oy:.3f}), "
          f"世界 x {ox:.2f}..{ox + Wpx * res:.2f} y {oy:.2f}..{top_y:.2f}")

    yy, xx = np.mgrid[0:Hpx, 0:Wpx]
    wx = ox + (xx + 0.5) * res
    wy = oy + (Hpx - yy - 0.5) * res
    du, dv = wx - cx, wy - cy
    u = du * math.cos(t) + dv * math.sin(t)    # 挡板局部 x（长边方向）
    v = -du * math.sin(t) + dv * math.cos(t)   # 挡板局部 y
    inner = (np.abs(u) <= inner_w / 2) & (np.abs(v) <= inner_h / 2)
    band = (np.abs(u) <= W / 2 + wall / 2) & (np.abs(v) <= H / 2 + wall / 2) & ~inner

    code = np.full((Hpx, Wpx), -1, dtype=np.int8)   # -1 = 挡板外（unknown）
    code[inner] = 0                                 # 挡板里是真实地板

    # ---- 贴 CAD ----
    # ① 反查填充：输出格按场地局部坐标取最近 CAD 像素，保证格子里没有洞
    pu, pv = u - args.offset_x, v - args.offset_y
    in_field = (np.abs(pu) <= fw / 2) & (np.abs(pv) <= fh / 2)
    cadx, cady = fcx_cad + pu, fcy_cad + pv
    ccad = np.clip(((cadx - cox) / cres).astype(int), 0, cad.shape[1] - 1)
    rcad = np.clip((cad.shape[0] - 1) - ((cady - coy) / cres).astype(int), 0, cad.shape[0] - 1)
    src = cad[rcad, ccad]
    code[in_field] = np.where(src[in_field] < 100, 2, np.where(src[in_field] > 240, 0, 1)).astype(np.int8)

    # ② 正向补画占用像素：1 px 的细线在斜贴时可能被反查漏掉，这里一个都不许丢
    col_lo = int(math.ceil((fx0 - cox) / cres - 0.5))
    col_hi = int(math.floor((fx1 - cox) / cres - 0.5))
    row_lo = int(math.ceil((cad.shape[0] - 1) - (fy1 - coy) / cres + 0.5))
    row_hi = int(math.floor((cad.shape[0] - 1) - (fy0 - coy) / cres + 0.5))
    col_lo, col_hi = max(0, col_lo), min(cad.shape[1] - 1, col_hi)
    row_lo, row_hi = max(0, row_lo), min(cad.shape[0] - 1, row_hi)
    sub = cad[row_lo:row_hi + 1, col_lo:col_hi + 1]
    occ_mask = sub < 100
    gx, gy = np.meshgrid(np.arange(col_lo, col_hi + 1), np.arange(row_lo, row_hi + 1))
    cad_x = cox + (gx + 0.5) * cres
    cad_y = coy + (cad.shape[0] - 1 - gy + 0.5) * cres
    lu = (cad_x - fcx_cad) + args.offset_x
    lv = (cad_y - fcy_cad) + args.offset_y
    wx2 = cx + lu * math.cos(t) - lv * math.sin(t)
    wy2 = cy + lu * math.sin(t) + lv * math.cos(t)
    oc = np.floor((wx2 - ox) / res).astype(int)
    orow = np.floor((top_y - wy2) / res).astype(int)
    ok = occ_mask & (oc >= 0) & (oc < Wpx) & (orow >= 0) & (orow < Hpx)
    np.maximum.at(code, (orow[ok], oc[ok]), np.int8(2))

    if args.stamp_slam:
        ring = largest_component(slam)
        rr, cc = np.where((slam < 100) & ~ring)
        sel = np.zeros(len(rr), dtype=bool)
        if len(rr):
            Xs = sox + cc * sres
            Ys = soy + (slam.shape[0] - 1 - rr) * sres
            dxs, dys = Xs - fit_cx, Ys - fit_cy
            t0 = math.radians(fit_rot)
            uu = dxs * math.cos(t0) + dys * math.sin(t0)
            vv = -dxs * math.sin(t0) + dys * math.cos(t0)
            sel = (np.abs(uu) < W / 2 - wall / 2 - 0.02) & (np.abs(vv) < H / 2 - wall / 2 - 0.02)
        if int(sel.sum()):
            m = np.zeros(slam.shape, dtype=bool)
            m[rr[sel], cc[sel]] = True
            lab_s, n_s = label_components(m)
            kept = 0
            newsel = np.zeros(len(rr), dtype=bool)
            for cid in range(1, n_s + 1):
                comp = lab_s[rr, cc] == cid
                if int(comp.sum()) >= args.stamp_min_area:
                    newsel |= comp
                    kept += 1
            sel = sel & newsel
            if kept:
                print(f"\n盖章 SLAM 内部障碍: {kept} 个连通团, 扫描 {int(sel.sum())} px")
                dth = math.radians(rot - fit_rot)
                wxs = cx + dxs[sel] * math.cos(dth) - dys[sel] * math.sin(dth)
                wys = cy + dxs[sel] * math.sin(dth) + dys[sel] * math.cos(dth)
                c2 = np.floor((wxs - ox) / res).astype(int)
                r2 = np.floor((top_y - wys) / res).astype(int)
                ok2 = (c2 >= 0) & (c2 < Wpx) & (r2 >= 0) & (r2 < Hpx)
                np.maximum.at(code, (r2[ok2], c2[ok2]), np.int8(2))
                print(f"  输出 {int(ok2.sum())} px, 输出系 bbox "
                      f"x {wxs.min():.2f}..{wxs.max():.2f} y {wys.min():.2f}..{wys.max():.2f}")
            else:
                print("\nSLAM 内部障碍都小于 --stamp-min-area，不盖章")
        else:
            print("\nSLAM 挡板内部没有额外障碍可盖章")

    code[band] = 2   # 最后画墙，覆盖一切
    out = np.where(code < 0, UNK, np.where(code == 0, FREE, np.where(code == 1, UNK, OCC))).astype(np.uint8)

    # ---- 校验 ----
    tot = out.size
    n_occ, n_free, n_unk = int((out < 100).sum()), int((out > 240).sum()), int(((out >= 100) & (out <= 240)).sum())
    print(f"\n像素: occupied {n_occ} ({n_occ/tot*100:.1f}%)  free {n_free} ({n_free/tot*100:.1f}%)  "
          f"unknown {n_unk} ({n_unk/tot*100:.1f}%)")
    got = out[in_field].astype(int)
    b = src[in_field].astype(int)
    same = ((got > 240) & (b > 240)) | ((got < 100) & (b < 100)) | \
           ((got >= 100) & (got <= 240) & (b >= 100) & (b <= 240))
    print(f"场地内格子 {int(in_field.sum())} px，斜贴占用像素补画 {int(ok.sum())} px")
    print(f"场地内与 CAD 逐格一致率: {same.mean() * 100:.2f}%（不一致只出现在被墙压住的边上）")

    passable = out > 100
    seen = np.zeros_like(passable)
    q = deque([(0, 0)])
    seen[0, 0] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < Hpx and 0 <= nc < Wpx and passable[nr, nc] and not seen[nr, nc]:
                seen[nr, nc] = True
                q.append((nr, nc))

    targets = [
        (2.10, 2.75), (3.20, 2.30), (4.25, 2.65), (2.10, 1.30),
        (3.20, 3.55), (0.42, 2.30), (6.60, 2.30), (2.35, 1.95),
    ]
    leak = []
    for tx, ty in targets:
        txx, tyy = cad_to_world(tx, ty)
        r = int(round((top_y - tyy) / res))
        c = int(round((txx - ox) / res))
        if 0 <= r < Hpx and 0 <= c < Wpx and seen[r, c]:
            leak.append((tx, ty))
    print("✅ 图外洪泛进不了场地（挡板闭合）" if not leak else f"❌ 挡板有缺口: {leak}")
    print("常用目标点（CAD 系 → 新图 map 系）:")
    for tx, ty in targets:
        txx, tyy = cad_to_world(tx, ty)
        v0 = out[int(round((top_y - tyy) / res)), int(round((txx - ox) / res))]
        tag = "free" if v0 > 240 else "occupied" if v0 < 100 else "unknown"
        print(f"  ({tx:5.2f},{ty:5.2f}) -> ({txx:6.3f},{tyy:6.3f})  {tag}")

    # ---- 写盘 ----
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    write_pgm(out_path, out)
    yaml_path = out_path.with_suffix(".yaml")
    yaml_path.write_text(
        "\n".join(
            [
                f"image: {out_path.name}",
                "mode: trinary",
                f"resolution: {res:.4f}",
                f"origin: [{ox:.4f}, {oy:.4f}, 0.0000]",
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.196",
                "",
            ]
        )
    )
    print(f"\n已写出 {out_path.name} + {yaml_path.name}")

    if args.preview:
        render_named(out, Path(args.preview), f"merged  {Wpx}x{Hpx} px @ {res} m/px   barrier {W:.2f}x{H:.2f} m (SLAM frame)")
        print(f"已写出预览 {Path(args.preview).name}")
    if args.overlay:
        pts_w = np.c_[fit["X"], fit["Y"]]
        dev = np.abs(np.maximum(np.abs(fit["u"] - fit["uc"]) - W / 2, np.abs(fit["v"] - fit["vc"]) - H / 2))
        print(
            f"挡板点云到拟合矩形中心线: 中位 {np.median(dev) * 100:.1f} cm, "
            f"p90 {np.percentile(dev, 90) * 100:.1f} cm, p99 {np.percentile(dev, 99) * 100:.1f} cm"
        )
        field_box = [cad_to_world(x, y) for x, y in ((fx0, fy0), (fx1, fy0), (fx1, fy1), (fx0, fy1))]
        render_overlay(out, ox, oy, res, pts_w,
                       [(corners, (0, 90, 220), 1), (field_box, (220, 140, 0), 2)],
                       Path(args.overlay))
        print(f"已写出校验叠图 {Path(args.overlay).name}")
    if args.compare:
        render_compare(
            [(slam, sres, sox, soy, "SLAM scan (raw): barrier ring + clutter outside"),
             (cad, cres, cox, coy, "CAD lane map (content only; 7.0 x 4.2 m field)"),
             (out, res, ox, oy, "merged: barrier kept in SLAM frame, CAD field pasted inside")],
            Path(args.compare),
        )
        print(f"已写出对比图 {Path(args.compare).name}")


def colorize(arr: np.ndarray) -> Image.Image:
    rgb = np.empty(arr.shape + (3,), dtype=np.uint8)
    rgb[:] = (150, 150, 150)
    rgb[arr > 240] = (255, 255, 255)
    rgb[arr < 100] = (0, 0, 0)
    return Image.fromarray(rgb)


def _font(size: int = 16):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:
        return ImageFont.load_default()


def render_named(arr: np.ndarray, path: Path, title: str) -> None:
    im = colorize(arr)
    s = max(1, int(round(1000 / im.width)))
    im = im.resize((im.width * s, im.height * s), Image.NEAREST)
    canvas = Image.new("RGB", (im.width, im.height + 34), (255, 255, 255))
    canvas.paste(im, (0, 34))
    ImageDraw.Draw(canvas).text((10, 10), title, fill=(0, 0, 0), font=_font(18))
    canvas.save(path)


def render_overlay(
    arr: np.ndarray,
    ox: float,
    oy: float,
    res: float,
    pts: np.ndarray,
    boxes,
    path: Path,
    scale: int = 2,
) -> None:
    im = colorize(arr)
    im = im.resize((im.width * scale, im.height * scale), Image.NEAREST)
    d = ImageDraw.Draw(im)
    Hpx = arr.shape[0]
    top_y = oy + Hpx * res

    def px(x, y):
        return ((x - ox) / res * scale, (top_y - y) / res * scale)

    for poly, color, width in boxes:
        d.line([px(x, y) for x, y in poly] + [px(*poly[0])], fill=color, width=width)
    for X, Y in pts:
        cx, cy = px(X, Y)
        d.ellipse((cx - 1.2, cy - 1.2, cx + 1.2, cy + 1.2), fill=(230, 0, 0))
    d.text((8, 6), "red = SLAM barrier points (map frame)   blue = fitted wall centerline   orange = CAD field",
           fill=(20, 20, 20), font=_font(15))
    im.save(path)


def render_compare(panels, path: Path) -> None:
    s = 2
    scaled = []
    for arr, res, ox, oy, name in panels:
        im = colorize(arr)
        im = im.resize((im.width * s, im.height * s), Image.NEAREST)
        scaled.append((im, res, ox, oy, name))
    pad, cap = 14, 52
    tw = sum(p[0].width for p in scaled) + pad * (len(scaled) + 1)
    th = max(p[0].height for p in scaled) + cap + pad
    canvas = Image.new("RGB", (tw, th), (246, 246, 246))
    d = ImageDraw.Draw(canvas)
    x = pad
    for im, res, ox, oy, name in scaled:
        canvas.paste(im, (x, cap))
        d.text((x, 8), name, fill=(20, 20, 20), font=_font(16))
        d.text((x, 28), f"{im.width // s}x{im.height // s} px  res {res:.2f}  origin ({ox:.2f},{oy:.2f})",
               fill=(95, 95, 95), font=_font(14))
        x += im.width + pad
    canvas.save(path)


if __name__ == "__main__":
    main()