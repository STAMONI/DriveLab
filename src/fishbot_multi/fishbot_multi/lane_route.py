"""车道路径几何：中心线 -> 左右车道 -> 掉头弧线 -> nav_msgs/Path。

坐标约定：map 坐标系，中心线按**逆时针**顺序给出，左手法向指向环内。
于是：
  - 逆时针靠右 = 外车道 = 中心线向左偏移 -lane_width/2
  - 顺时针靠右 = 内车道 = 中心线向左偏移 +lane_width/2，再反向走

路径文件（YAML）：
    frame_id: map
    lane_width: 0.4          # 单车道宽，米
    u_turn_at: [0.0, 0.0]    # 可选：路口/尽头附近的一个点，用来找掉头索引
    points:                  # 闭合中心线，逆时针顺序
      - [x, y]
      - ...
"""

import math

import yaml

__all__ = [
    'RouteError', 'load_route', 'lane_points', 'lane_path_points',
    'u_turn_arc', 'nearest_index', 'resample', 'path_length',
    'to_path_msg', 'yaw_at',
]


class RouteError(ValueError):
    """路径文件缺东西/几何退化。"""


def load_route(path):
    try:
        with open(path, encoding='utf-8') as fh:
            data = yaml.safe_load(fh)
    except OSError as exc:
        raise RouteError(f'读不到路径文件 {path}：{exc}') from exc
    if not isinstance(data, dict):
        raise RouteError(f'路径文件 {path} 格式不对，需要 YAML 字典')

    points = data.get('points') or []
    if len(points) < 4:
        raise RouteError('中心线至少 4 个点')
    cleaned = []
    for i, pt in enumerate(points):
        if not isinstance(pt, (list, tuple)) or len(pt) != 2:
            raise RouteError(f'第 {i + 1} 个点不是 [x, y]')
        cleaned.append((float(pt[0]), float(pt[1])))

    lane_width = float(data.get('lane_width', 0.4))
    if not 0.1 <= lane_width <= 2.0:
        raise RouteError(f'lane_width={lane_width} 不合理')

    return {
        'frame_id': str(data.get('frame_id', 'map')),
        'lane_width': lane_width,
        'points': cleaned,
        'u_turn_at': data.get('u_turn_at'),
    }


def _segment_normals(points):
    """每个顶点的左手法向量（闭合折线用前后两点平均）。"""
    n = len(points)
    normals = []
    for i in range(n):
        p_prev = points[(i - 1) % n]
        p_next = points[(i + 1) % n]
        dx = p_next[0] - p_prev[0]
        dy = p_next[1] - p_prev[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            normals.append((0.0, 0.0))
            continue
        normals.append((-dy / length, dx / length))
    return normals


def _offset(points, distance):
    normals = _segment_normals(points)
    return [(p[0] + distance * n[0], p[1] + distance * n[1])
            for p, n in zip(points, normals)]


def lane_points(route, lane='outer', direction='ccw', offset=None):
    """把中心线变成一条可行驶车道（带行驶方向）。"""
    if lane not in ('outer', 'inner'):
        raise RouteError(f'lane 只能是 outer/inner，收到 {lane!r}')
    if direction not in ('ccw', 'cw'):
        raise RouteError(f'direction 只能是 ccw/cw，收到 {direction!r}')

    half = route['lane_width'] / 2.0 if offset is None else float(offset)
    dist = -half if lane == 'outer' else half
    pts = _offset(route['points'], dist)
    if direction == 'cw':
        pts.reverse()
    return pts


def lane_path_points(route, lane='outer', direction='ccw', step=0.05):
    """车道中心线 + 等距重采样，直接可以喂控制器。"""
    return resample(lane_points(route, lane, direction), step)


def nearest_index(points, pose, closed=True):
    """离 pose 最近的点下标。"""
    if not points:
        raise RouteError('空路径')
    best_i, best_d = 0, float('inf')
    for i, (x, y) in enumerate(points):
        d = (x - pose[0]) ** 2 + (y - pose[1]) ** 2
        if d < best_d:
            best_i, best_d = i, d
    return best_i


def u_turn_arc(route, index=None, radius=None, pose=None):
    """从一条车道拐到对向车道的半圆弧。

    index 指定掉头点在中心线上的下标；也可以给 pose 自动找。
    返回路径点（从当前车道中心线出发，180° 后落在对向车道中心线上）。
    """
    base = route['points']
    n = len(base)
    if index is None:
        if pose is None:
            raise RouteError('u_turn 需要 index 或 pose')
        index = nearest_index(base, pose)
    index %= n
    radius = float(radius if radius is not None else route['lane_width'] / 2.0)

    p = base[index]
    p_next = base[(index + 1) % n]
    dx, dy = p_next[0] - p[0], p_next[1] - p[1]
    length = math.hypot(dx, dy) or 1.0
    tx, ty = dx / length, dy / length
    nx, ny = -ty, tx  # 左手法向 = 环内

    steps = max(12, int(math.pi * radius / 0.02))
    points = []
    for k in range(steps + 1):
        theta = math.pi * k / steps
        # 起点在右侧车道（-n），终点在左侧车道（+n）
        px = p[0] + radius * (-nx * math.cos(theta) + tx * math.sin(theta))
        py = p[1] + radius * (-ny * math.cos(theta) + ty * math.sin(theta))
        points.append((px, py))
    return points


def resample(points, step=0.05):
    """按弧长等距重采样；闭合折线会把首尾接上。"""
    if len(points) < 2:
        return list(points)
    step = max(float(step), 0.01)
    out = [points[0]]
    for i in range(len(points)):
        x0, y0 = points[i]
        x1, y1 = points[(i + 1) % len(points)]
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg < 1e-9:
            continue
        count = max(1, int(seg / step))
        for k in range(1, count + 1):
            t = k / count
            out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    if math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) < 1e-6:
        out.pop()
    return out


def path_length(points):
    total = 0.0
    for i in range(len(points) - 1):
        total += math.hypot(points[i + 1][0] - points[i][0],
                            points[i + 1][1] - points[i][1])
    return total


def yaw_at(points, i):
    n = len(points)
    p = points[i]
    q = points[(i + 1) % n]
    if math.hypot(q[0] - p[0], q[1] - p[1]) < 1e-9:
        q = points[(i - 1) % n]
        return math.atan2(p[1] - q[1], p[0] - q[0])
    return math.atan2(q[1] - p[1], q[0] - p[0])


def to_path_msg(points, frame_id='map', stamp=None):
    """几何点 -> nav_msgs/Path（延迟导入，纯几何测试不需要 ROS）。"""
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    if stamp is None:
        from builtin_interfaces.msg import Time
        stamp = Time()

    msg = Path()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    n = len(points)
    if n == 0:
        return msg
    for i in range(n):
        x, y = points[i]
        yaw = yaw_at(points, i)
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.poses.append(pose)
    return msg