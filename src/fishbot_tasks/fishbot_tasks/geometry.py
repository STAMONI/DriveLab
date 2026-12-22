"""路径几何工具：切片、闭合环起点对齐、借道绕行。

这里刻意不 import rclpy / ROS 消息，方便单测；ROS 侧只负责把
``list[(x, y)]`` 转成 ``nav_msgs/Path``。

坐标系约定：全部用 map 系二维点 ``(x, y)``，单位米；角度弧度。
"""

import math
from dataclasses import dataclass, field

Point = tuple


class GeometryError(ValueError):
    """几何上做不到（例如让不开了 / 路径点太少）。"""


# ---------------------------------------------------------------------------
# 基础运算
# ---------------------------------------------------------------------------

def dist(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1])


def path_length(points, closed=False):
    """折线长度；closed=True 时把末点回连首点也算进去。"""
    if len(points) < 2:
        return 0.0
    total = sum(dist(points[i], points[i + 1]) for i in range(len(points) - 1))
    if closed:
        total += dist(points[-1], points[0])
    return total


def cumulative_lengths(points):
    """每个顶点到起点的弧长。"""
    acc = [0.0]
    for i in range(1, len(points)):
        acc.append(acc[-1] + dist(points[i - 1], points[i]))
    return acc


def yaw_between(a, b):
    """a→b 的朝向（弧度，[-pi, pi]）。"""
    return math.atan2(b[1] - a[1], b[0] - a[0])


def path_yaws(points):
    """每个顶点的切向朝向；端点用相邻两点差，内部用前后点差。"""
    n = len(points)
    if n == 0:
        return []
    if n == 1:
        return [0.0]
    yaws = []
    for i in range(n):
        j = min(i + 1, n - 1)
        k = max(i - 1, 0)
        if i == 0:
            j, k = 1, 0
        elif i == n - 1:
            j, k = n - 1, n - 2
        yaws.append(yaw_between(points[k], points[j]))
    return yaws


def point_in_polygon(pt, polygon):
    """射线法；polygon 为 [(x, y), ...]（不要求首尾闭合）。"""
    x, y = pt
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = (x2 - x1) * (y - y1) / (y2 - y1 + 1e-15) + x1
            if x < xin:
                inside = not inside
    return inside


def _seg_distance(pt, a, b):
    ax, ay = a
    bx, by = b
    px, py = pt
    dx, dy = bx - ax, by - ay
    den = dx * dx + dy * dy
    if den < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / den))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def dist_to_polygon(pt, polygon):
    """点到多边形边界的最短距离（在多边形内部返回 0）。"""
    if point_in_polygon(pt, polygon):
        return 0.0
    n = len(polygon)
    return min(_seg_distance(pt, polygon[i], polygon[(i + 1) % n]) for i in range(n))


def normals(points):
    """每个顶点的左手法向量 ``(-dy, dx)``（单位化）。

    折线方向决定法向：对逆时针闭合路径，左手边即场地内侧。
    """
    n = len(points)
    out = []
    for i in range(n):
        prev_i = i - 1 if i > 0 else 0
        next_i = i + 1 if i < n - 1 else n - 1
        dx = points[next_i][0] - points[prev_i][0]
        dy = points[next_i][1] - points[prev_i][1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            out.append((0.0, 0.0))
        else:
            out.append((-dy / length, dx / length))
    return out


def closed_normals(points):
    """闭合折线每个顶点的左手法向量（前后点差，首尾相接）。"""
    n = len(points)
    out = []
    for i in range(n):
        p_prev = points[(i - 1) % n]
        p_next = points[(i + 1) % n]
        dx = p_next[0] - p_prev[0]
        dy = p_next[1] - p_prev[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            out.append((0.0, 0.0))
        else:
            out.append((-dy / length, dx / length))
    return out


def nearest_index(points, pt, closed=False):
    """离 pt 最近的顶点下标；closed=True 时同时比较回连段。"""
    if not points:
        raise GeometryError('空路径')
    best_i, best_d = 0, float('inf')
    for i, p in enumerate(points):
        d = dist(p, pt)
        if d < best_d:
            best_i, best_d = i, d
    if closed and len(points) > 2:
        d = dist(points[-1], pt)
        if d < best_d:
            best_i = 0
    return best_i


def slice_path(points, i0, i1, closed=True):
    """取 ``points[i0]..points[i1]``（含两端）；closed 时允许跨环。"""
    n = len(points)
    if not 0 <= i0 < n or not 0 <= i1 < n:
        raise GeometryError(f'下标越界：i0={i0}, i1={i1}, n={n}')
    if i0 <= i1:
        return list(points[i0:i1 + 1])
    if not closed:
        raise GeometryError(f'非闭合路径不能跨环取点：i0={i0} > i1={i1}')
    return list(points[i0:]) + list(points[:i1 + 1])


def rotate_to_start(points, pt):
    """把闭合环旋转到离 pt 最近的顶点作起点（末点补回首点，保证闭环可走）。"""
    if len(points) < 3:
        return list(points)
    loop = list(points)
    if dist(loop[0], loop[-1]) < 1e-6:
        loop = loop[:-1]
    idx = nearest_index(loop, pt)
    return loop[idx:] + loop[:idx] + [loop[idx]]


def resample(points, step, closed=False):
    """等弧长重采样（step 米）。"""
    if step <= 0:
        raise GeometryError('重采样步长必须 > 0')
    if len(points) < 2:
        return list(points)
    src = list(points) + ([points[0]] if closed and dist(points[0], points[-1]) > 1e-6 else [])
    acc = cumulative_lengths(src)
    total = acc[-1]
    if total <= step:
        return [src[0], src[-1]]
    count = int(total / step)
    out = []
    for k in range(count + 1):
        target = min(k * step, total)
        i = 0
        while i < len(acc) - 2 and acc[i + 1] < target:
            i += 1
        seg = acc[i + 1] - acc[i]
        t = 0.0 if seg < 1e-12 else (target - acc[i]) / seg
        out.append((
            src[i][0] + t * (src[i + 1][0] - src[i][0]),
            src[i][1] + t * (src[i + 1][1] - src[i][1]),
        ))
    if dist(out[-1], src[-1]) > 1e-9:
        out.append(src[-1])
    return out


def sparsify(points, spacing):
    """按弧长抽稀导航目标点：保留首末点，相邻目标 ≥ spacing（最后一点可能略近）。"""
    if spacing <= 0:
        raise GeometryError('抽稀间距必须 > 0')
    if len(points) <= 2:
        return list(points)
    acc = cumulative_lengths(points)
    out = [points[0]]
    last_s = 0.0
    for i in range(1, len(points) - 1):
        if acc[i] - last_s >= spacing:
            out.append(points[i])
            last_s = acc[i]
    if dist(out[-1], points[-1]) > 1e-6:
        out.append(points[-1])
    return out


# ---------------------------------------------------------------------------
# 借道绕行
# ---------------------------------------------------------------------------

@dataclass
class DetourResult:
    points: list
    applied: bool = False
    runs: list = field(default_factory=list)     # [(起点弧长, 终点弧长)]
    max_shift: float = 0.0
    min_clearance: float = float('inf')
    message: str = ''


def borrow_around_zone(points, polygon, borrow=0.40, clearance=0.10,
                       ramp=0.30, max_extra=0.60, speed=0.12):
    """施工区/障碍区借道。

    思路：找出路径上“离障碍多边形 < clearance”的连续段，把这些点沿**左手法向**
    平移（逆时针外车道时左手就是内侧对向车道），两端用 ``ramp`` 米余弦过渡，
    平移到离多边形至少 ``clearance`` 为止；平移量从 ``borrow`` 起，不够再加大，
    最多 ``borrow + max_extra``。平移后仍躲不开就抛 :class:`GeometryError`。

    返回的 ``DetourResult`` 带打点信息（最大平移量、最小净距），可直接打日志。
    """
    if len(points) < 2:
        raise GeometryError('路径点太少')
    if len(polygon) < 3:
        raise GeometryError('障碍多边形至少 3 个点')

    dists = [dist_to_polygon(p, polygon) for p in points]
    hits = [i for i, p in enumerate(points)
            if dists[i] <= clearance + 1e-9 or point_in_polygon(p, polygon)]
    if not hits:
        return DetourResult(points=list(points), applied=False,
                            min_clearance=min(dists), message='路径不经过障碍区')

    # 连续命中段（开放路径，不允许首尾相连的整段命中）
    runs = []
    start = hits[0]
    prev = hits[0]
    for i in hits[1:]:
        if i == prev + 1:
            prev = i
        else:
            runs.append((start, prev))
            start = prev = i
    runs.append((start, prev))
    if len(runs) == 1 and runs[0][0] == 0 and runs[0][1] == len(points) - 1:
        raise GeometryError('整条路径都在障碍区里，借道无意义，检查 zone 配置')

    acc = cumulative_lengths(points)
    nrm = normals(points)
    shifted = [list(p) for p in points]
    used_shift = borrow
    min_clear = float('inf')

    for (a, b) in runs:
        s_a, s_b = acc[a], acc[b]
        # 过渡段：a 前 ramp 米、b 后 ramp 米（按弧长线性映射到下标）
        w = [0.0] * len(points)
        for i in range(len(points)):
            s = acc[i]
            if s <= s_a - ramp or s >= s_b + ramp:
                continue
            if s < s_a:
                t = (s - (s_a - ramp)) / ramp
            elif s > s_b:
                t = ((s_b + ramp) - s) / ramp
            else:
                t = 1.0
            t = max(0.0, min(1.0, t))
            w[i] = 0.5 - 0.5 * math.cos(math.pi * t)

        # 找到能让这一段净距达标的平移量
        shift = borrow
        while True:
            worst = float('inf')
            inside = False
            for i in range(len(points)):
                if w[i] <= 1e-6:
                    continue
                px = points[i][0] + w[i] * shift * nrm[i][0]
                py = points[i][1] + w[i] * shift * nrm[i][1]
                if point_in_polygon((px, py), polygon):
                    inside = True
                    break
                worst = min(worst, dist_to_polygon((px, py), polygon))
            if not inside and worst >= clearance:
                break
            if shift >= borrow + max_extra:
                raise GeometryError(
                    f'借道 {borrow + max_extra:.2f} m 仍躲不开障碍区'
                    f'（最差点净距 {worst:.2f} m，要求 {clearance:.2f} m）')
            shift = min(borrow + max_extra, shift + 0.05)

        for i in range(len(points)):
            if w[i] > 1e-6:
                shifted[i][0] += w[i] * shift * nrm[i][0]
                shifted[i][1] += w[i] * shift * nrm[i][1]
                min_clear = min(min_clear, dist_to_polygon(shifted[i], polygon))
        used_shift = max(used_shift, shift)

    return DetourResult(
        points=[(p[0], p[1]) for p in shifted],
        applied=True,
        runs=[(acc[a], acc[b]) for (a, b) in runs],
        max_shift=used_shift,
        min_clearance=min_clear,
        message=f'借道 {used_shift:.2f} m，最小净距 {min_clear:.2f} m',
    )