"""激光定位（不依赖 nav2 / AMCL）。

思路：
- 地图用 nav2 同一张融合图（maps/fishbot_map.yaml：0 占用 / 205 未知 / 254 自由）。
- 预计算两个距离场：到最近占用格的 d_occ、到最近非自由格的 d_free。
- 把 /scan 的点先转进 base 系（laser_link → base_link：平移 0.1 m、yaw 158°），
  给定候选位姿 (x, y, θ) 把点投到图上打分：
      score = 最近 80% 点的 d_occ 均值（截尾，容忍偶发噪声/新物体）
              + 0.4 × 落在 unknown 的点比例
              + 1.0（车心净空 < 0.14 m 时的罚分）
- 局部：位姿先用 odom 增量预测，再在 (x, y, θ) 上做逐级缩小的网格搜索（refine）。
- 全局：在图中自由区（净空 ≥ 0.16 m）撒网格 × 一组朝向粗搜，取前几名 refine。
"""

import math
import os

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class LidarMap:
    """融合图 + 距离场 + 打分。"""

    def __init__(self, yaml_path):
        with open(yaml_path, encoding='utf-8') as fh:
            meta = yaml.safe_load(fh)
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)),
                                meta['image'])
        img = np.array(Image.open(img_path).convert('L'))
        self.res = float(meta['resolution'])
        self.ox = float(meta['origin'][0])
        self.oy = float(meta['origin'][1])
        self.H, self.W = img.shape
        occ = img < 100
        free = img > 250
        self.occ = occ
        self.unk = (~(occ | free)).astype(np.float32)
        self.d_occ = (ndimage.distance_transform_edt(~occ) * self.res).astype(np.float32)
        # 细线（CAD 车道标线/车位线/箭头，≤4 px = 0.08 m）是地面漆，不是物理障碍，车心压上去也不算撞；
        # 用 2 次开运算只留真障碍（挡板墙 0.10 m、岛、长方体），再算“到最近不可通行格”的距离。
        solid = ndimage.binary_opening(occ, iterations=2)
        self.solid = solid
        # 车心不可达的格：真障碍（solid）+ 未知区；地面漆线（occ & ~solid）可压过去。
        blocked = solid | ((~free) & (~occ))
        self.d_free = (ndimage.distance_transform_edt(~blocked) * self.res).astype(np.float32)

    def sample(self, arr, xs, ys):
        c = np.rint((xs - self.ox) / self.res - 0.5).astype(np.int32)
        r = np.rint(self.H - 0.5 - (ys - self.oy) / self.res).astype(np.int32)
        inb = (c >= 0) & (c < self.W) & (r >= 0) & (r < self.H)
        out = np.full(xs.shape, 999.0, dtype=np.float32)
        out[inb] = arr[r[inb], c[inb]]
        return out, inb

    def score(self, pts, x, y, t, trim=0.8, unk_weight=0.4,
              clear_min=0.14, penalty=1.0):
        """打分（越小越好）：返回 (总分, 截尾距离, 未知比例, 车心净空)。"""
        c, s = math.cos(t), math.sin(t)
        wx = x + c * pts[:, 0] - s * pts[:, 1]
        wy = y + s * pts[:, 0] + c * pts[:, 1]
        d, _ = self.sample(self.d_occ, wx, wy)
        np.minimum(d, 1.5, out=d)
        n = len(pts)
        k = max(1, int(round(n * trim)))
        if k < n:
            dist_trim = float(np.partition(d, k - 1)[:k].mean())
        else:
            dist_trim = float(d.mean())
        u, _ = self.sample(self.unk, wx, wy)
        unkfrac = float(u.mean())
        df, _ = self.sample(self.d_free, np.array([x]), np.array([y]))
        clear = float(df[0])
        pen = penalty if clear < clear_min else 0.0
        return dist_trim + unk_weight * unkfrac + pen, dist_trim, unkfrac, clear

    def free_positions(self, min_clear=0.16, step=0.2):
        """图中可作车心的自由位置（净空 ≥ min_clear），按 step 抽稀。"""
        stride = max(1, int(round(step / self.res)))
        mask = self.d_free >= min_clear
        rows = np.arange(0, self.H, stride)
        cols = np.arange(0, self.W, stride)
        rr, cc = np.meshgrid(rows, cols, indexing='ij')
        ok = mask[rr, cc]
        xs = self.ox + (cc[ok] + 0.5) * self.res
        ys = self.oy + (self.H - 1 - rr[ok] + 0.5) * self.res
        return xs, ys


class LidarLocalizer:
    """把 /scan 点集配准到 LidarMap 上的定位器。"""

    def __init__(self, yaml_path, laser_yaw_deg=158.0, laser_x=0.1,
                 laser_y=0.0, min_range=0.12, max_range=7.9):
        self.map = LidarMap(yaml_path)
        self.lyaw = math.radians(float(laser_yaw_deg))
        self.lx = float(laser_x)
        self.ly = float(laser_y)
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self._free_xy = None

    def scan_to_base(self, ranges, angle_min, angle_increment):
        """LaserScan.ranges → base 系 xy 点阵 (N, 2)。"""
        r = np.asarray(ranges, dtype=np.float32)
        if r.size == 0:
            return np.zeros((0, 2), dtype=np.float32)
        a = (float(angle_min)
             + np.arange(r.size, dtype=np.float32) * float(angle_increment))
        ok = np.isfinite(r) & (r > self.min_range) & (r < self.max_range)
        r = r[ok]
        a = a[ok]
        if r.size == 0:
            return np.zeros((0, 2), dtype=np.float32)
        xl = r * np.cos(a)
        yl = r * np.sin(a)
        c, s = math.cos(self.lyaw), math.sin(self.lyaw)
        xb = self.lx + c * xl - s * yl
        yb = self.ly + s * xl + c * yl
        return np.stack([xb, yb], axis=1).astype(np.float32)

    @staticmethod
    def front_clearance(pts, cone_deg=30.0, min_fwd=0.02):
        """base 系点集里车头方向 ±cone 内最近距离（米）。没有点返回 None。"""
        if pts is None or len(pts) == 0:
            return None
        ang = np.arctan2(pts[:, 1], pts[:, 0])
        sel = (pts[:, 0] > min_fwd) & (np.abs(ang) <= math.radians(cone_deg))
        if not np.any(sel):
            return None
        return float(np.hypot(pts[sel, 0], pts[sel, 1]).min())

    def refine(self, pts, x, y, t, span=0.06, dt_deg=2.0, n=4, iters=3):
        """在 (x, y, t) 附近做逐级缩小的网格搜索；返回 (score_tuple, x, y, t)。"""
        best = (self.map.score(pts, x, y, t), x, y, t)
        for _ in range(iters):
            _, bx, by, bt = best
            for dx in np.linspace(-span, span, n):
                for dy in np.linspace(-span, span, n):
                    for da in np.linspace(-dt_deg, dt_deg, n):
                        xx = bx + dx
                        yy = by + dy
                        tt = bt + math.radians(da)
                        sc = self.map.score(pts, xx, yy, tt)
                        if sc[0] < best[0][0]:
                            best = (sc, xx, yy, tt)
            span /= 2.5
            dt_deg /= 2.0
        return best

    def global_search(self, pts, yaw_step_deg=5.0, pos_step=0.2,
                      top_k=6, coarse_max_pts=140):
        """全图粗搜 + 精修，返回按分数排序的 [(score, x, y, yaw), ...]。"""
        if len(pts) < 12:
            return []
        if self._free_xy is None:
            self._free_xy = self.map.free_positions(min_clear=0.16, step=pos_step)
        xs, ys = self._free_xy
        step = max(1, int(math.ceil(len(pts) / float(coarse_max_pts))))
        sub = pts[::step]
        yaws = np.deg2rad(np.arange(-180.0, 180.0, yaw_step_deg))
        cands = []
        for x0, y0 in zip(xs, ys):
            for t0 in yaws:
                sc = self.map.score(sub, float(x0), float(y0), float(t0))
                cands.append((sc[0], float(x0), float(y0), float(t0)))
        cands.sort(key=lambda z: z[0])
        picked = []
        for c in cands:
            if all(math.hypot(c[1] - p[1], c[2] - p[2]) > 0.35
                   or abs(wrap_angle(c[3] - p[3])) > math.radians(45.0)
                   for p in picked):
                picked.append(c)
            if len(picked) >= top_k:
                break
        refined = []
        for c in picked:
            best = self.refine(pts, c[1], c[2], c[3], span=0.10,
                               dt_deg=yaw_step_deg, n=4, iters=3)
            refined.append(best)
        refined.sort(key=lambda z: z[0][0])
        return refined


# ----------------------------------------------------------------------
# 车道跟随用的纯函数（不依赖 ROS，方便单测）
# ----------------------------------------------------------------------

def progress_index(points, x, y, progress, back=2, fwd=25):
    """在 progress 前后窗口里找离 (x, y) 最近的点；只前进不后退。

    返回 (新 progress, 到该点距离)。窗口限制防止在折返路径上跳段。
    """
    lo = max(0, progress - back)
    hi = min(len(points), progress + fwd)
    best_i, best_d2 = progress, 1e18
    for i in range(lo, hi):
        d2 = (points[i][0] - x) ** 2 + (points[i][1] - y) ** 2
        if d2 < best_d2:
            best_d2, best_i = d2, i
    if best_i < progress:
        best_i = progress
    d = math.hypot(points[best_i][0] - x, points[best_i][1] - y)
    return best_i, d


def lookahead_point(points, acc, progress, lookahead):
    """从 progress 沿点集前进 lookahead 米处的目标点；返回 (tx, ty, idx)。"""
    ti = progress
    last = len(points) - 1
    while ti < last and acc[ti] - acc[progress] < lookahead:
        ti += 1
    return points[ti][0], points[ti][1], ti


def pursuit_command(alpha, lookahead, speed, turn_in_place=0.55,
                    wmax=0.6, vmax=0.7):
    """纯追踪控制律：偏角大就原地转，否则按曲率 2 sin(α)/L 给角速度并降速。

    alpha：车头相对目标点的偏角（弧度）；返回 (v, w)。
    仿真（外环 347 点，0.05 m 段、30~100° 折角）：L=0.20、v=0.12 时
    起步后最大横向误差 0.08 m / p95 0.02 m；直接用角误差比例律会切角 0.23 m。
    """
    if abs(alpha) > turn_in_place:
        return 0.0, max(-vmax, min(vmax, 2.5 * alpha))
    kappa = 2.0 * math.sin(alpha) / max(lookahead, 1e-3)
    w = max(-wmax, min(wmax, speed * kappa))
    v = speed * max(0.4, 1.0 - 0.5 * abs(alpha) / turn_in_place)
    return v, w


def drive_target(x, y, yaw, distance):
    """从 (x, y, yaw) 沿车头方向走 distance（可负）后的 map 系目标点。"""
    return (x + distance * math.cos(yaw), y + distance * math.sin(yaw))
