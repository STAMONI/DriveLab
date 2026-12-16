#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成「完整任务航点轨迹」——三种跑圈路径，每次循环随机抽一条。

设计
----
1. 场地是一个"三横四竖"的车道网格（CAD 坐标，单位 m）：

        TL --- TC --- TD --- TR       TOP   y = 3.30
         |      |      |      |
        ML --- MC --- MD --- MR       MID   y = 2.20
         |      |      |      |
        BL --- BC     BD --- BR       BOT   y = 0.40（中间是足球场凹口，不通）

   四条竖道：LEFT x=0.40 / C x=2.16 / D x=4.20 / RIGHT x=6.30。
   本脚本把"交叉口名字序列"翻译成带**右侧通行偏移**的折线航点：
   东西向 东行→y=中心−0.20、西行→y=中心+0.20；南北向 北行→x=中心+0.20、南行→x=中心−0.20。

2. 三种路径（都覆盖全部 8 条车道，都经过两个红绿灯、两个会车点）：

       v1  外圈 + 内圈的"8 字"，从车位出来向东
       v2  v1 的镜像（反向绕行），从车位出来向西
       v3  先左内圈、再右侧大圈，从车位出来向西

   超车只在部分路段出现（用户要求：除超车外，其他场景每种路径都要有）。

3. 红绿灯：`L1` 在 TOP×D（(4.20,3.30)）、`L2` 在 MID×C（(2.16,2.20)）。
   停止线按**行驶方向**分别取：东行在灯前 0.62 m、西行在灯另一侧 0.62 m，
   走到哪一侧就在哪一侧停。

4. 会车/让行：`Y1` 在 MC、`Y2` 在 MD 路口中心，航点带 `dwell:2.0`。

5. 进出车位（车位 ⇄ 车道）由 `mission_runner.py` 用 /cmd_vel 脚本化执行，
   不写进航点。

用法
----
python3 make_mission.py --cad ../maps/lane_map.pgm \
    --out ../routes/mission.json --preview ../routes/mission_preview.png
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# ---- 与 merge_barrier_map.py 完全一致的坐标换算（CAD → 地图） ----
CX, CY, ROT_DEG = 3.553, -0.771, 12.40
FCX, FCY = 3.5, 2.1

# 车道中心线（CAD）
T_Y, M_Y, B_Y = 3.30, 2.20, 0.40
L_X, C_X, D_X, R_X = 0.40, 2.16, 4.20, 6.30
HALF = 0.20          # 半车道宽：右侧通行时相对中心线的偏移

# 交叉口
J = {
    "TL": (L_X, T_Y), "TC": (C_X, T_Y), "TD": (D_X, T_Y), "TR": (R_X, T_Y),
    "ML": (L_X, M_Y), "MC": (C_X, M_Y), "MD": (D_X, M_Y), "MR": (R_X, M_Y),
    "BL": (L_X, B_Y), "BC": (C_X, B_Y), "BD": (D_X, B_Y), "BR": (R_X, B_Y),
}

# 上方三个小停车位（CAD）：内腔 0.30 m 宽 × 0.36 m 深，车头朝北开进去
SLOTS = [(1, 4.23), (2, 4.57), (3, 4.93)]
SLOT_Y = 3.97
SLOT_MOUTH_Y = 3.44
SLOT_LANE_Y = 3.24
SLOT_CYCLE = [2, 1, 3]
CHARGE_SLOT = 3

SPEED_STRAIGHT = 0.18
SPEED_TURN = 0.10
SPEED_JUNCTION = 0.08
SPEED_PARK = 0.05
SPEED_OVERTAKE = 0.15

# 三种路径（交叉口序列）
TOURS = {
    "v1": dict(
        desc="外圈+内圈 8 字，向东出发",
        exit_heading="east",
        js=["TD", "TR", "MR", "BR", "BD", "MD", "TD", "TC", "MC", "BC", "BL", "ML",
            "MC", "MD", "MR", "TR", "TL", "ML", "BL", "BC", "MC", "TC", "TD"],
        overtakes=[("TD->TR", 0.65, 1.45, 0.35), ("BL->ML", 0.55, 1.25, 0.30)],
    ),
    "v2": dict(
        desc="v1 的反向（镜像），向西出发",
        exit_heading="west",
        js=["TD", "TC", "MC", "BC", "BL", "ML", "TL", "TR", "MR", "MD", "MC", "ML",
            "BL", "BC", "MC", "TC", "TD", "MD", "BD", "BR", "MR", "TR", "TD"],
        overtakes=[("MD->MC", 0.45, 1.25, 0.30)],
    ),
    "v3": dict(
        desc="先左内圈、再右侧大圈（右侧 S 弯 + 顶车道红绿灯原地掉头），向西出发",
        exit_heading="west",
        js=["TD", "TC", "TL", "ML", "BL", "BC", "MC", "MD", "MR", "TR", "TD", "MD",
            "BD", "BR", "MR", "ML", "MC", "TC", "TD"],
        overtakes=[],                     # 用户要求：删掉 v3 的超车
        scurves=[("BR->MR", 0.20, 1.60, 0.15)],   # 右侧竖道 BR→MR（1.8 m）跑一个 S 弯
        uturn=dict(light="L1", run=1.0),          # L1 绿灯后原地掉头
    ),
    "v4": dict(
        desc="右侧大 8 字 + 左上小环，向东出发",
        exit_heading="east",
        js=["TD", "TR", "MR", "MD", "MC", "ML", "TL", "TC", "TD", "MD",
            "BD", "BR", "MR", "TR", "TD", "TC", "MC", "BC", "BL", "ML"],
        overtakes=[("TD->TR", 0.65, 1.45, 0.35), ("MC->ML", 0.45, 1.25, 0.30)],
    ),
    "v5": dict(
        desc="左侧小 8 字 + 右侧大圈（顶部来回），向西出发",
        exit_heading="west",
        js=["TD", "TC", "TL", "ML", "BL", "BC", "MC", "TC", "TD", "TR",
            "MR", "MD", "BD", "BR", "MR", "MD", "MC", "ML"],
        overtakes=[("TD->TR", 0.65, 1.45, 0.35), ("MC->ML", 0.45, 1.25, 0.30)],
    ),
}

# 红绿灯：(id, 交叉口, 轴向, 车道中心线坐标)
LIGHTS = [
    dict(id="L1", at="TD", axis="h", line=T_Y),
    dict(id="L2", at="MC", axis="h", line=M_Y),
]
# 会车/让行点
YIELDS = [
    dict(id="Y1", at="MC", dwell=2.0),
    dict(id="Y2", at="MD", dwell=2.0),
]


def cad2map(x: float, y: float) -> tuple[float, float]:
    du, dv = x - FCX, y - FCY
    th = math.radians(ROT_DEG)
    return (CX + du * math.cos(th) - dv * math.sin(th),
            CY + du * math.sin(th) + dv * math.cos(th))


# --------------------------------------------------------------------------- #
# 几何工具
# --------------------------------------------------------------------------- #
def resample(pts, step: float = 0.12):
    if len(pts) < 2:
        return list(pts)
    dense = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        k = max(1, int(math.ceil(d / (step * 0.25))))
        for i in range(k):
            t = i / k
            dense.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    dense.append(pts[-1])
    acc = [0.0]
    for (x0, y0), (x1, y1) in zip(dense, dense[1:]):
        acc.append(acc[-1] + math.hypot(x1 - x0, y1 - y0))
    total = acc[-1]
    if total < 1e-9:
        return [pts[0]]
    n = max(1, int(round(total / step)))
    out, j = [], 0
    for i in range(n + 1):
        s = total * i / n
        while j < len(acc) - 2 and acc[j + 1] < s:
            j += 1
        seg = acc[j + 1] - acc[j]
        t = 0.0 if seg < 1e-12 else (s - acc[j]) / seg
        out.append((dense[j][0] + (dense[j + 1][0] - dense[j][0]) * t,
                    dense[j][1] + (dense[j + 1][1] - dense[j][1]) * t))
    return out


def smooth_corners(pts, cut=0.12, min_angle_deg=20.0):
    if len(pts) < 3:
        return list(pts)
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        p0, p1, p2 = pts[i - 1], pts[i], pts[i + 1]
        v1 = (p1[0] - p0[0], p1[1] - p0[1])
        v2 = (p2[0] - p1[0], p2[1] - p1[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        if l1 < 1e-9 or l2 < 1e-9:
            out.append(p1)
            continue
        cosang = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)))
        if math.degrees(math.acos(cosang)) < min_angle_deg:
            out.append(p1)
            continue
        c = min(cut, l1 * 0.45, l2 * 0.45)
        a = (p1[0] - v1[0] / l1 * c, p1[1] - v1[1] / l1 * c)
        b = (p1[0] + v2[0] / l2 * c, p1[1] + v2[1] / l2 * c)
        for k in range(1, 7):
            t = k / 7
            out.append(((1 - t) ** 2 * a[0] + 2 * (1 - t) * t * p1[0] + t * t * b[0],
                        (1 - t) ** 2 * a[1] + 2 * (1 - t) * t * p1[1] + t * t * b[1]))
    out.append(pts[-1])
    return out


def apply_lateral(pts, s0, s1, lateral, ramp=0.45):
    """在弧长 [s0,s1] 内把路径往左平移 lateral（梯形过渡），用于借道超车。"""
    acc = [0.0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        acc.append(acc[-1] + math.hypot(x1 - x0, y1 - y0))
    out = []
    for i, (x, y) in enumerate(pts):
        s = acc[i]
        if s <= s0 or s >= s1:
            k = 0.0
        elif s < s0 + ramp:
            k = (s - s0) / ramp
        elif s > s1 - ramp:
            k = (s1 - s) / ramp
        else:
            k = 1.0
        if k <= 0:
            out.append((x, y))
            continue
        i0, i1 = max(0, i - 1), min(len(pts) - 1, i + 1)
        dx, dy = pts[i1][0] - pts[i0][0], pts[i1][1] - pts[i0][1]
        n = math.hypot(dx, dy) or 1.0
        out.append((x - dy / n * lateral * k, y + dx / n * lateral * k))
    return out


def apply_sine(pts, s0, s1, amp, cycles=1.0):
    """在弧长 [s0,s1] 上叠加一个正弦横向偏移 → S 弯（振幅 amp）。"""
    if s1 <= s0:
        return list(pts)
    acc = [0.0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        acc.append(acc[-1] + math.hypot(x1 - x0, y1 - y0))
    out = []
    for i, (x, y) in enumerate(pts):
        s = acc[i]
        if s <= s0 or s >= s1:
            out.append((x, y))
            continue
        k = math.sin(2.0 * math.pi * cycles * (s - s0) / (s1 - s0))
        i0, i1 = max(0, i - 1), min(len(pts) - 1, i + 1)
        dx, dy = pts[i1][0] - pts[i0][0], pts[i1][1] - pts[i0][1]
        n = math.hypot(dx, dy) or 1.0
        out.append((x - dy / n * amp * k, y + dx / n * amp * k))
    return out


def lane_pts(a: str, b: str):
    """交叉口 a → b 的一段车道折线（已按右侧通行偏移）。"""
    (x0, y0), (x1, y1) = J[a], J[b]
    if abs(y0 - y1) < 1e-6:                     # 水平行驶
        y = y0 - HALF if x1 > x0 else y0 + HALF
        return [(x0, y), (x1, y)]
    if abs(x0 - x1) < 1e-6:                     # 垂直行驶
        x = x0 + HALF if y1 > y0 else x0 - HALF
        return [(x, y0), (x, y1)]
    raise ValueError(f"{a}->{b} 不是同一车道上的相邻交叉口")


def structure_mask(pgm, res=0.02, ox=-0.1, oy=-0.1):
    """粗黑块（岛、围挡）= 物理边界；细线（车道线/箭头/车位线）= 地面漆，可压。"""
    from collections import deque

    occ = pgm < 128
    H, W = occ.shape
    lbl = np.zeros_like(occ, dtype=int)
    struct = np.zeros_like(occ)
    n = 0
    for y in range(H):
        for x in range(W):
            if occ[y, x] and lbl[y, x] == 0:
                n += 1
                lbl[y, x] = n
                q = deque([(y, x)])
                pix = []
                while q:
                    cy, cx = q.popleft()
                    pix.append((cy, cx))
                    for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < H and 0 <= nx < W and occ[ny, nx] and lbl[ny, nx] == 0:
                            lbl[ny, nx] = n
                            q.append((ny, nx))
                if len(pix) < 60:
                    continue
                ys = [p[0] for p in pix]
                xs = [p[1] for p in pix]
                h = max(ys) - min(ys) + 1
                w = max(xs) - min(xs) + 1
                if min(h, w) >= 5 and len(pix) / (h * w) > 0.3:
                    for (yy, xx) in pix:
                        struct[yy, xx] = True
    return struct


def clearance_along(pts, struct, res=0.02, ox=-0.1, oy=-0.1):
    ys, xs = np.nonzero(struct)
    sx = ox + (xs + 0.5) * res
    sy = oy + (struct.shape[0] - (ys + 0.5)) * res
    out = np.empty(len(pts))
    for i, (px, py) in enumerate(pts):
        out[i] = np.min(np.hypot(sx - px, sy - py))
    return out


# --------------------------------------------------------------------------- #
# 生成一条路径
# --------------------------------------------------------------------------- #
def build_variant(key: str, spec: dict, step: float) -> dict:
    js = spec["js"]
    legs = []
    BLOCKED = {frozenset(("BC", "BD"))}          # 底行中间是足球场凹口，不通
    for a, b in zip(js, js[1:]):
        if frozenset((a, b)) in BLOCKED:
            raise ValueError(f"{key}: {a}->{b} 要穿过足球场凹口，不通")
        raw = lane_pts(a, b)
        length = math.hypot(raw[-1][0] - raw[0][0], raw[-1][1] - raw[0][1])
        speed = SPEED_STRAIGHT if length > 1.2 else SPEED_TURN
        for (oname, s0, s1, amp) in spec.get("overtakes", []) + [
                (n, s0, s1, a2) for (n, s0, s1, a2) in spec.get("scurves", [])]:
            if oname == f"{a}->{b}" and (s1 > length - 0.30 or s0 < 0.30):
                print(f"  ⚠ {key}: {oname} 的 s={s0}..{s1} 贴到路口（段长 {length:.2f} m）")
        legs.append(dict(name=f"{a}->{b}", a=a, b=b, pts=raw, v=speed))

    # 相邻两段在交叉口各按右侧偏移，端点会差 ±0.20 m；补成"两条偏移线的交点"，
    # 否则折线会在每个路口斜接出一段 0.2~0.4 m 的斜线（渲染难看、车也会斜着切弯角）。
    for i in range(1, len(legs)):
        pv, cu = legs[i - 1], legs[i]
        (px0, py0), (px1, py1) = J[pv["a"]], J[pv["b"]]
        (cx0, cy0), (cx1, cy1) = J[cu["a"]], J[cu["b"]]
        pv_h = abs(py0 - py1) < 1e-6          # 上一段是横的
        cu_h = abs(cy0 - cy1) < 1e-6          # 这一段是横的
        if pv_h and not cu_h:                 # 横 → 竖：取竖段的 x、横段的 y
            corner = (cu["pts"][0][0], pv["pts"][-1][1])
        elif (not pv_h) and cu_h:             # 竖 → 横：取竖段的 x、横段的 y
            corner = (pv["pts"][-1][0], cu["pts"][0][1])
        else:                                 # 同向（直行/掉头），直接接
            corner = cu["pts"][0]
        pv["pts"][-1] = corner
        cu["pts"][0] = corner

    waypoints: list[dict] = []
    total = 0.0
    for leg in legs:
        pts = resample(smooth_corners(leg["pts"]), step)
        for (name, s0, s1, amp) in spec.get("scurves", []):
            if name == leg["name"]:
                pts = apply_sine(pts, s0, s1, amp)
        for (name, s0, s1, lat) in spec.get("overtakes", []):
            if name == leg["name"]:
                pts = apply_lateral(pts, s0, s1, lat)
        acc = 0.0
        for i, (x, y) in enumerate(pts):
            if i > 0:
                acc += math.hypot(x - pts[i - 1][0], y - pts[i - 1][1])
            if i < len(pts) - 1:
                dx, dy = pts[i + 1][0] - x, pts[i + 1][1] - y
            else:
                dx, dy = x - pts[i - 1][0], y - pts[i - 1][1]
            yaw = math.degrees(math.atan2(dy, dx))
            wp = dict(x=round(x, 4), y=round(y, 4), yaw=round(yaw, 2),
                      v=leg["v"], kind="lane", leg=leg["name"], s=round(acc, 3))
            for (name, s0, s1, amp) in spec.get("scurves", []):
                if name == leg["name"] and s0 <= acc <= s1:
                    wp["kind"] = "scurve"
            for (name, s0, s1, lat) in spec.get("overtakes", []):
                if name == leg["name"] and s0 <= acc <= s1:
                    wp["kind"] = "overtake"
                    wp["v"] = SPEED_OVERTAKE
            waypoints.append(wp)
        total += acc

    # ---- 红绿灯：按行驶方向取停止线 ----
    lights_out = []
    for lt in LIGHTS:
        jx, jy = J[lt["at"]]
        if lt["axis"] == "h":
            cands = [("east", (jx - 0.62, lt["line"] - HALF)),
                     ("west", (jx + 0.62, lt["line"] + HALF))]
        else:
            cands = [("north", (lt["line"] + HALF, jy - 0.62)),
                     ("south", (lt["line"] - HALF, jy + 0.62))]
        best = None
        for direction, (px, py) in cands:
            bi, bd = None, 1e9
            for i, wp in enumerate(waypoints):
                d = math.hypot(wp["x"] - px, wp["y"] - py)
                if d < bd:
                    bd, bi = d, i
            if bd < 0.20 and (best is None or bd < best[1]):
                best = (bi, bd, direction, (px, py))
        if best is None:
            lights_out.append(dict(id=lt["id"], cad=list(J[lt["at"]]), hit=False))
            continue
        bi, bd, direction, pos = best
        waypoints[bi]["kind"] = "light"
        waypoints[bi]["light"] = lt["id"]
        waypoints[bi]["v"] = 0.0
        ut = spec.get("uturn") or {}
        if ut.get("light") == lt["id"]:
            waypoints[bi]["kind"] = "uturn"
            waypoints[bi]["uturn_run"] = float(ut.get("run", 1.0))
        lights_out.append(dict(id=lt["id"], cad=list(J[lt["at"]]), hit=True,
                               dir=direction, stop_cad=list(pos), index=bi,
                               dist=round(bd, 3)))

    # ---- 会车点 ----
    yields_out = []
    for yl in YIELDS:
        jx, jy = J[yl["at"]]
        bi, bd = None, 1e9
        for i, wp in enumerate(waypoints):
            if wp["kind"] in ("light", "uturn"):
                continue
            d = math.hypot(wp["x"] - jx, wp["y"] - jy)
            if d < bd:
                bd, bi = d, i
        if bi is None or bd > 0.35:
            yields_out.append(dict(id=yl["id"], cad=[jx, jy], hit=False))
            continue
        waypoints[bi]["kind"] = "yield"
        waypoints[bi]["dwell"] = yl["dwell"]
        waypoints[bi]["v"] = 0.06
        yields_out.append(dict(id=yl["id"], cad=[jx, jy], hit=True, index=bi,
                               dist=round(bd, 3), dwell=yl["dwell"]))

    # ---- 坐标系转换 ----
    for wp in waypoints:
        X, Y = cad2map(wp["x"], wp["y"])
        wp["map_x"], wp["map_y"] = round(X, 4), round(Y, 4)
        wp["map_yaw"] = round(wp["yaw"] + ROT_DEG, 2)

    return dict(id=key, desc=spec["desc"], exit_heading=spec["exit_heading"],
                waypoints=waypoints, lights=lights_out, yields=yields_out,
                overtakes=[dict(leg=n, s0=s0, s1=s1, lateral=lat)
                           for (n, s0, s1, lat) in spec.get("overtakes", [])],
                scurves=[dict(leg=n, s0=s0, s1=s1, amp=amp)
                         for (n, s0, s1, amp) in spec.get("scurves", [])],
                uturn=spec.get("uturn"),
                stats=dict(n=len(waypoints), length_m=round(total, 2)))


# --------------------------------------------------------------------------- #
# 渲染
# --------------------------------------------------------------------------- #
COLORS = {"v1": (220, 40, 40), "v2": (30, 90, 220), "v3": (10, 150, 90),
          "v4": (150, 40, 190), "v5": (200, 120, 20)}


def render(cad, struct, variants, path: Path, only=None) -> None:
    H, W = cad.shape
    res, ox, oy = 0.02, -0.1, -0.1
    img = np.stack([cad] * 3, axis=-1).astype(np.uint8)
    img[struct] = (40, 120, 220)
    pil = Image.fromarray(img)
    S = 2
    pil = pil.resize((W * S, H * S), Image.NEAREST)
    d = ImageDraw.Draw(pil)
    try:
        f = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 20)
        f2 = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 15)
    except OSError:
        f = f2 = ImageFont.load_default()

    def P(x, y):
        return ((x - ox) / res * S, (H - (y - oy) / res) * S)

    for v in variants:
        if only and v["id"] != only:
            continue
        col = COLORS.get(v["id"], (0, 0, 0))
        pts = [P(w["x"], w["y"]) for w in v["waypoints"]]
        d.line(pts, fill=col, width=2)
        for w, p in zip(v["waypoints"], pts):
            if w["kind"] == "light":
                d.ellipse([p[0] - 7, p[1] - 7, p[0] + 7, p[1] + 7], outline=(255, 200, 0), width=3)
            elif w["kind"] == "yield":
                d.ellipse([p[0] - 6, p[1] - 6, p[0] + 6, p[1] + 6], outline=(0, 160, 0), width=3)
            elif w["kind"] == "overtake":
                d.ellipse([p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2], fill=(150, 0, 190))
            elif w["kind"] == "uturn":
                d.rectangle([p[0] - 8, p[1] - 8, p[0] + 8, p[1] + 8],
                            outline=(235, 120, 0), width=3)
        st = pts[0]
        d.ellipse([st[0] - 9, st[1] - 9, st[0] + 9, st[1] + 9], outline=col, width=3)

    for sid, sx in SLOTS:
        p = P(sx, SLOT_Y)
        q = P(sx, SLOT_LANE_Y)
        d.line([q[0], q[1], p[0], p[1]], fill=(0, 130, 160), width=3)
        d.ellipse([p[0] - 11, p[1] - 11, p[0] + 11, p[1] + 11], outline=(0, 130, 160), width=3)
        d.text((p[0] - 5, p[1] - 40), f"S{sid}", fill=(0, 100, 130), font=f)

    title = "mission variants (red=v1 blue=v2 green=v3)" if not only else f"mission {only}"
    d.text((9 * S, 6 * S),
           f"{title}   yellow=light  orange-box=uturn  green-ring=yield  "
           f"purple=overtake  cyan=slot",
           fill=(0, 0, 0), font=f)
    pil.save(path)
    print(f"预览图 {path}")


# --------------------------------------------------------------------------- #
# 主流程
# --------------------------------------------------------------------------- #
def main() -> None:
    ap = argparse.ArgumentParser(description="生成完整任务航点（三种路径，含行为标注）")
    ap.add_argument("--cad", default="../maps/lane_map.pgm")
    ap.add_argument("--out", default="../routes/mission.json")
    ap.add_argument("--preview", default="../routes/mission_preview.png")
    ap.add_argument("--step", type=float, default=0.12)
    ap.add_argument("--min-clear", type=float, default=0.11)
    args = ap.parse_args()

    cad = np.array(Image.open(args.cad).convert("L"))
    struct = structure_mask(cad)
    print(f"物理边界体素 {int(struct.sum())} 个")

    variants = [build_variant(k, v, args.step) for k, v in TOURS.items()]

    lanes = {
        "top": ((L_X, T_Y), (R_X, T_Y)),
        "middle": ((L_X, M_Y), (R_X, M_Y)),
        "bottom_left": ((L_X, B_Y), (C_X, B_Y)),
        "bottom_right": ((D_X, B_Y), (R_X, B_Y)),
        "left": ((L_X, B_Y), (L_X, T_Y)),
        "C": ((C_X, B_Y), (C_X, T_Y)),
        "D": ((D_X, B_Y), (D_X, T_Y)),
        "right": ((R_X, B_Y), (R_X, T_Y)),
    }
    all_ok = True
    for v in variants:
        wps = v["waypoints"]
        xy = np.array([(w["x"], w["y"]) for w in wps])
        clear = clearance_along([(w["x"], w["y"]) for w in wps], struct)
        min_c = float(clear.min())
        bad = int((clear < args.min_clear).sum())
        cov, ok = {}, True
        for nm, (p0, p1) in lanes.items():
            ts = np.linspace(0, 1, 40)
            samples = np.stack([p0[0] + (p1[0] - p0[0]) * ts,
                                p0[1] + (p1[1] - p0[1]) * ts], axis=1)
            dd = np.min(np.linalg.norm(samples[:, None, :] - xy[None, :, :], axis=2), axis=1)
            cov[nm] = round(float(dd.max()), 2)
            if dd.max() > 0.45:
                ok = False
        all_ok = all_ok and ok and bad == 0
        n_light = sum(1 for w in wps if w["kind"] == "light")
        n_yield = sum(1 for w in wps if w["kind"] == "yield")
        n_over = sum(1 for w in wps if w["kind"] == "overtake")
        n_s = sum(1 for w in wps if w["kind"] == "scurve")
        n_u = sum(1 for w in wps if w["kind"] == "uturn")
        print(f"\n[{v['id']}] {v['desc']}")
        print(f"  航点 {len(wps)} 个 / {v['stats']['length_m']:.2f} m，"
              f"离物理边界最近 {min_c*100:.1f} cm，过近点 {bad} 个，"
              f"出口朝向 {v['exit_heading']}")
        print(f"  场景：红灯 {n_light} 处（L1={v['lights'][0]['hit']} L2={v['lights'][1]['hit']}）、"
              f"会车 {n_yield} 处、超车航点 {n_over} 个、S 弯航点 {n_s} 个、原地掉头 {n_u} 处")
        worst = max(cov.items(), key=lambda kv: kv[1])
        print(f"  车道覆盖最大缺口 {worst[0]} {worst[1]:.2f} m → {'OK' if ok else '有缺口!'}")
        v["stats"].update(n=len(wps), min_clearance_m=round(min_c, 3),
                          coverage=cov, coverage_ok=ok)

    payload = dict(
        frame_id="map",
        cad_params=dict(cx=CX, cy=CY, rot_deg=ROT_DEG, fcx=FCX, fcy=FCY),
        lane_half=HALF,
        parking=dict(
            slot_y=SLOT_Y, mouth_y=SLOT_MOUTH_Y, lane_y=SLOT_LANE_Y,
            yaw_cad=90.0, yaw_map=round(90.0 + ROT_DEG, 2),
            slots=[dict(id=i, cad=[x, SLOT_Y],
                        map=list(cad2map(x, SLOT_Y)),
                        mouth_map=list(cad2map(x, SLOT_MOUTH_Y)),
                        lane_map=list(cad2map(x, SLOT_LANE_Y))) for i, x in SLOTS],
            cycle=SLOT_CYCLE, charge_slot=CHARGE_SLOT,
        ),
        variants=[dict(id=v["id"], desc=v["desc"], exit_heading=v["exit_heading"],
                       waypoints=v["waypoints"], lights=v["lights"], yields=v["yields"],
                       overtakes=v["overtakes"], scurves=v["scurves"],
                       uturn=v["uturn"], stats=v["stats"]) for v in variants],
    )
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"\n已写入 {out}（{len(variants)} 条路径）")

    pv = Path(args.preview)
    render(cad, struct, variants, pv)
    for v in variants:
        render(cad, struct, variants, pv.with_name(f"mission_{v['id']}.png"), only=v["id"])
    print("三条路径全部通过校验 ✅" if all_ok else "⚠ 有路径未通过校验")


if __name__ == "__main__":
    main()