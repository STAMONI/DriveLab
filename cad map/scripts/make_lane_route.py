#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 CAD 车道图生成「沿车道行驶」的航点路线（并换算到地图坐标系）。

思路
----
1. CAD 图里，**粗黑块**=物理边界（围挡内侧的地台/岛），**细线（虚线、箭头、
   停车位线）**=地面标线，车可以压过去。所以可达区域 = 全部非粗黑块区域。
2. 对粗黑块做距离变换，得到"离物理边界多远"，用它给 A* 加权，
   让路径自然贴到车道中间（离两边都远）。
3. 用一组锚点（人工按车道走向点的）串成闭环，A* 逐段连通。
4. 输出沿用 merge_barrier_map.py 的坐标换算（CAD → 地图）：
       cad2map(x, y) = R(+ROT) · (x - FCX, y - FCY) + (CX, CY)
   CX,CY = 挡板中心（地图系），FCX,FCY = 场地中心（CAD 系），ROT = 挡板相对 CAD 的旋转角。

用法
----
python3 make_lane_route.py \
    --cad ../maps/lane_map.pgm \
    --out ../routes/lane_route.json \
    --preview ../routes/lane_route_preview.png \
    --step 0.25
"""
from __future__ import annotations

import argparse
import heapq
import json
import math
from collections import deque
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# 地图系里挡板的位姿（与 merge_barrier_map.py / README §12 一致）
CX, CY, ROT_DEG = 3.553, -0.771, 12.40
FCX, FCY = 3.5, 2.1          # 场地中心（CAD 系），即 7.0x4.2 的中心

# 车道锚点（CAD 坐标系，单位 m）。顺着"外圈 + 中圈"走一圈。
ANCHORS = [
    (0.60, 3.35), (2.00, 3.32), (3.50, 3.32), (5.20, 3.30),
    (6.28, 2.62), (6.36, 1.60), (6.05, 0.80), (5.10, 0.60),
    (4.40, 0.80), (4.18, 1.60), (4.15, 2.40), (2.50, 2.42),
    (1.20, 2.42), (0.45, 2.55), (0.28, 3.05),
]


# --------------------------------------------------------------------------- #
# 基础读写
# --------------------------------------------------------------------------- #
def read_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    fields: list[bytes] = []
    pos = 0
    while len(fields) < 4:
        while pos < len(data) and data[pos : pos + 1].isspace():
            pos += 1
        if data[pos : pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        start = pos
        while pos < len(data) and not data[pos : pos + 1].isspace():
            pos += 1
        fields.append(data[start:pos])
    magic, w, h, maxv = fields[0], int(fields[1]), int(fields[2]), int(fields[3])
    if magic != b"P5" or maxv != 255:
        raise ValueError(f"{path}: 只支持 P5 / 255")
    pos += 1
    return np.frombuffer(data[pos : pos + w * h], dtype=np.uint8).reshape(h, w)


def read_res_origin(yaml_path: Path) -> tuple[float, float, float]:
    res, ox, oy = 0.02, 0.0, 0.0
    for line in yaml_path.read_text(encoding="utf-8").splitlines():
        if line.startswith("resolution:"):
            res = float(line.split(":")[1])
        elif line.startswith("origin:"):
            vals = line.split(":")[1].strip().strip("[]").split(",")
            ox, oy = float(vals[0]), float(vals[1])
    return res, ox, oy


# --------------------------------------------------------------------------- #
# 可达区域 + 距离场
# --------------------------------------------------------------------------- #
def structural_mask(occ: np.ndarray) -> np.ndarray:
    """粗黑块 = 物理边界；细线（标线）不算。"""
    h, w = occ.shape
    lab = np.zeros((h, w), np.int32)
    struct = np.zeros((h, w), bool)
    n = 0
    for y in range(h):
        for x in range(w):
            if not occ[y, x] or lab[y, x]:
                continue
            n += 1
            q = deque([(y, x)])
            lab[y, x] = n
            pts = []
            while q:
                cy, cx = q.popleft()
                pts.append((cy, cx))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < h and 0 <= nx < w and occ[ny, nx] and not lab[ny, nx]:
                            lab[ny, nx] = n
                            q.append((ny, nx))
            ys = [p[0] for p in pts]
            xs = [p[1] for p in pts]
            hh = max(ys) - min(ys) + 1
            ww = max(xs) - min(xs) + 1
            fill = len(pts) / float(hh * ww)
            if min(hh, ww) >= 5 and fill > 0.3:
                struct |= lab == n
    return struct


def distance_transform(mask: np.ndarray) -> np.ndarray:
    """到最近非可达格的距离（米），用倒角近似，不依赖 scipy。"""
    h, w = mask.shape
    big = 1e9
    d = np.where(mask, big, 0.0)
    for y in range(h):
        for x in range(w):
            if d[y, x] == 0:
                continue
            v = d[y, x]
            if y > 0:
                v = min(v, d[y - 1, x] + 1)
            if x > 0:
                v = min(v, d[y, x - 1] + 1)
            if y > 0 and x > 0:
                v = min(v, d[y - 1, x - 1] + 1.414)
            if y > 0 and x < w - 1:
                v = min(v, d[y - 1, x + 1] + 1.414)
            d[y, x] = v
    for y in range(h - 1, -1, -1):
        for x in range(w - 1, -1, -1):
            if d[y, x] == 0:
                continue
            v = d[y, x]
            if y < h - 1:
                v = min(v, d[y + 1, x] + 1)
            if x < w - 1:
                v = min(v, d[y, x + 1] + 1)
            if y < h - 1 and x < w - 1:
                v = min(v, d[y + 1, x + 1] + 1.414)
            if y < h - 1 and x > 0:
                v = min(v, d[y + 1, x - 1] + 1.414)
            d[y, x] = v
    return d


def outer_region(not_free: np.ndarray) -> np.ndarray:
    """从图边界的 unknown 洪水填充，得到场地外部（含围挡本身）。"""
    h, w = not_free.shape
    out = np.zeros((h, w), bool)
    q: deque[tuple[int, int]] = deque()
    for x in range(w):
        for y in (0, h - 1):
            if not_free[y, x] and not out[y, x]:
                out[y, x] = True
                q.append((y, x))
    for y in range(h):
        for x in (0, w - 1):
            if not_free[y, x] and not out[y, x]:
                out[y, x] = True
                q.append((y, x))
    while q:
        cy, cx = q.popleft()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                ny, nx = cy + dy, cx + dx
                if 0 <= ny < h and 0 <= nx < w and not_free[ny, nx] and not out[ny, nx]:
                    out[ny, nx] = True
                    q.append((ny, nx))
    return out


# --------------------------------------------------------------------------- #
# A*：代价里惩罚"贴近边界"，让路径走在车道中间
# --------------------------------------------------------------------------- #
NB = [(-1, -1, 1.414), (-1, 0, 1.0), (-1, 1, 1.414), (0, -1, 1.0),
      (0, 1, 1.0), (1, -1, 1.414), (1, 0, 1.0), (1, 1, 1.414)]


def astar(ok: np.ndarray, dm: np.ndarray, s: tuple[int, int], g: tuple[int, int]):
    h, w = ok.shape
    sx, sy = s
    gx, gy = g
    if not ok[sy, sx]:
        sx, sy = snap(ok, sx, sy)
    if not ok[gy, gx]:
        gx, gy = snap(ok, gx, gy)
    dist = np.full((h, w), np.inf)
    prev = np.full((h, w, 2), -1, np.int32)
    dist[sy, sx] = 0.0
    pq = [(0.0, sy, sx)]
    while pq:
        d0, cy, cx = heapq.heappop(pq)
        if (cy, cx) == (gy, gx):
            break
        if d0 > dist[cy, cx] + 1e-9:
            continue
        for dy, dx, ln in NB:
            ny, nx = cy + dy, cx + dx
            if 0 <= ny < h and 0 <= nx < w and ok[ny, nx]:
                pen = 1.0 + 60.0 * max(0.0, 0.22 - dm[ny, nx]) ** 2
                nd = d0 + ln * pen
                if nd < dist[ny, nx] - 1e-9:
                    dist[ny, nx] = nd
                    prev[ny, nx] = (cy, cx)
                    heapq.heappush(pq, (nd, ny, nx))
    if not np.isfinite(dist[gy, gx]):
        return None
    path = [(gy, gx)]
    cur = (gy, gx)
    while cur != (sy, sx):
        cur = tuple(prev[cur])
        path.append(cur)
    return path[::-1]


def snap(ok: np.ndarray, x: int, y: int) -> tuple[int, int]:
    h, w = ok.shape
    for r in range(1, 15):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h and ok[ny, nx]:
                    return nx, ny
    raise RuntimeError("找不到可达格")


# --------------------------------------------------------------------------- #
# 平滑 / 重采样
# --------------------------------------------------------------------------- #
def chaikin(pts: np.ndarray, iters: int = 3) -> np.ndarray:
    for _ in range(iters):
        q = 0.75 * pts + 0.25 * np.roll(pts, -1, axis=0)
        r = 0.25 * pts + 0.75 * np.roll(pts, -1, axis=0)
        out = np.empty((len(pts) * 2, 2))
        out[0::2] = q
        out[1::2] = r
        pts = out
    return pts


def resample(pts: np.ndarray, step: float) -> np.ndarray:
    d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    n = max(2, int(round(d[-1] / step)))
    s = np.linspace(0, d[-1], n, endpoint=False)
    return np.stack([np.interp(s, d, pts[:, 0]), np.interp(s, d, pts[:, 1])], axis=1)


# --------------------------------------------------------------------------- #
def cad2map(x: float, y: float) -> tuple[float, float]:
    th = math.radians(ROT_DEG)
    du, dv = x - FCX, y - FCY
    return (CX + du * math.cos(th) - dv * math.sin(th),
            CY + du * math.sin(th) + dv * math.cos(th))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cad", default="../maps/lane_map.pgm")
    ap.add_argument("--out", default="../routes/lane_route.json")
    ap.add_argument("--preview", default="../routes/lane_route_preview.png")
    ap.add_argument("--step", type=float, default=0.25, help="航点间距 m")
    ap.add_argument("--min-clear", type=float, default=0.11, help="允许的最小离障距离 m")
    args = ap.parse_args()

    cad = Path(args.cad).resolve()
    img = read_pgm(cad)
    res, ox, oy = read_res_origin(cad.with_suffix(".yaml"))
    h, w = img.shape
    occ = img < 100

    struct = structural_mask(occ)
    out = outer_region(img < 250)
    drv = (~out) & (~struct)
    dm = distance_transform(drv) * res
    ok = drv & (dm >= args.min_clear)
    print(f"CAD {w}x{h} @ {res} m/px, 可达 {drv.sum()} px, 最远离障 {dm.max():.2f} m")

    def w2p(x: float, y: float) -> tuple[int, int]:
        return int(round((x - ox) / res - 0.5)), int(round(h - ((y - oy) / res - 0.5)))

    def p2w(cx: int, cy: int) -> tuple[float, float]:
        return ox + (cx + 0.5) * res, oy + (h - cy - 0.5) * res

    # 逐段 A*
    pix: list[tuple[int, int]] = []
    for i in range(len(ANCHORS)):
        s = ANCHORS[i]
        g = ANCHORS[(i + 1) % len(ANCHORS)]
        seg = astar(ok, dm, w2p(*s), w2p(*g))
        if seg is None:
            raise SystemExit(f"A* 失败: {s} -> {g}")
        pix += seg if not pix else seg[1:]
    cad_pts = np.array([p2w(cx, cy) for cy, cx in pix])

    # 平滑 + 等距重采样
    cad_pts = chaikin(cad_pts, iters=3)
    cad_pts = resample(cad_pts, args.step)
    # 闭环：把首点补到末尾
    cad_pts = np.vstack([cad_pts, cad_pts[0]])

    # 检查平滑后是否还在可走区
    bad = []
    for x, y in cad_pts[:-1]:
        cx, cy = w2p(x, y)
        if not (0 <= cx < w and 0 <= cy < h) or not drv[cy, cx]:
            bad.append((round(x, 2), round(y, 2)))
    print(f"航点 {len(cad_pts)-1} 个, 间距 {args.step} m, 越界点 {len(bad)}")
    if bad:
        print("  前几个越界点:", bad[:5])

    # 转到地图系
    map_pts = [cad2map(x, y) for x, y in cad_pts]
    out_path = Path(args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    yaw = []
    for i in range(len(map_pts) - 1):
        dx = map_pts[i + 1][0] - map_pts[i][0]
        dy = map_pts[i + 1][1] - map_pts[i][1]
        yaw.append(math.atan2(dy, dx))
    yaw.append(yaw[0])
    payload = {
        "frame_id": "map",
        "resolution": res,
        "cad_params": {"CX": CX, "CY": CY, "ROT_DEG": ROT_DEG, "FCX": FCX, "FCY": FCY},
        "n": len(map_pts) - 1,
        "lap_length_m": round(float(np.sum(np.hypot(*np.diff(np.array(map_pts), axis=0).T))), 2),
        "waypoints": [
            {"x": round(x, 4), "y": round(y, 4), "yaw": round(t, 4)}
            for (x, y), t in zip(map_pts, yaw)
        ],
    }
    out_path.write_text(json.dumps(payload, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"写出 {out_path}  圈长 {payload['lap_length_m']} m")

    # 预览：CAD 图上画路线
    prev = Path(args.preview).resolve()
    prev.parent.mkdir(parents=True, exist_ok=True)
    rgb = np.zeros((h, w, 3), np.uint8)
    rgb[img >= 250] = [250, 250, 250]
    rgb[(img >= 100) & (img < 250)] = [255, 215, 130]
    rgb[occ] = [150, 150, 150]
    rgb[struct] = [40, 40, 40]
    s = 4
    im = Image.fromarray(rgb).resize((w * s, h * s), Image.NEAREST)
    dr = ImageDraw.Draw(im)
    pts = [((x - ox) / res * s, (h - (y - oy) / res) * s) for x, y in cad_pts]
    dr.line(pts, fill=(220, 0, 0), width=3)
    for i in range(0, len(pts) - 1, 10):
        dr.ellipse([pts[i][0] - 3, pts[i][1] - 3, pts[i][0] + 3, pts[i][1] + 3],
                   fill=(0, 120, 255))
    start = pts[0]
    dr.ellipse([start[0] - 12, start[1] - 12, start[0] + 12, start[1] + 12],
               outline=(0, 160, 0), width=4)
    f = ImageFont.load_default(size=22)
    dr.text((10, 8), f"{len(cad_pts)-1} waypoints, {payload['lap_length_m']} m lap",
            font=f, fill=(0, 0, 0))
    im.save(prev)
    print(f"预览 {prev}")


if __name__ == "__main__":
    main()