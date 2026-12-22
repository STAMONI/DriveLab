"""把 missions.yaml 展开成可执行步骤序列（纯 Python）。

一层：``build_plan`` 负责“任务 → 步骤”：车道切片、停车点插入、施工区借道、
进出车位动作展开；ROS 节点只按步骤执行，不再做几何判断。
"""

import math

from .geometry import (
    GeometryError,
    borrow_around_zone,
    nearest_index,
    path_length,
    resample,
    rotate_to_start,
    slice_path,
)
from .mission_spec import SpecError, landmark_xy


class PlannerError(ValueError):
    """任务步骤在几何/配置上走不通。"""


OUTER_SIGN = -1.0   # 外车道 = 中心线沿法向偏移 -half（右手侧）
INNER_SIGN = 1.0


def load_route(path):
    """读 lanes.yaml（与 fishbot_multi 的格式兼容）。"""
    import yaml

    try:
        with open(path, encoding='utf-8') as fh:
            data = yaml.safe_load(fh)
    except OSError as exc:
        raise PlannerError(f'读不到车道文件 {path}：{exc}') from exc
    if not isinstance(data, dict):
        raise PlannerError(f'{path} 顶层必须是字典')
    points = data.get('points') or []
    if len(points) < 4:
        raise PlannerError('车道中心线至少 4 个点')
    route = {
        'frame_id': str(data.get('frame_id', 'map')),
        'lane_width': float(data.get('lane_width', 0.4)),
        'points': [(float(p[0]), float(p[1])) for p in points],
    }
    if len(route['points']) < 4:
        raise PlannerError('车道中心线点太少')
    return route


def lane_path(route, lane='outer', direction='ccw'):
    """中心线 → 车道线（已等距重采样，闭合，末点不重复）。"""
    from .geometry import closed_normals

    half = route['lane_width'] / 2.0
    sign = OUTER_SIGN if lane == 'outer' else INNER_SIGN
    base = route['points']
    nrm = closed_normals(base)
    shifted = [(p[0] + sign * half * n[0], p[1] + sign * half * n[1])
               for p, n in zip(base, nrm)]
    if direction == 'cw':
        shifted.reverse()
    return resample(shifted, 0.05, closed=True)


def _yaw_at(points, idx):
    n = len(points)
    a = points[max(0, idx - 1) % n]
    b = points[min(n - 1, idx + 1) % n]
    return math.atan2(b[1] - a[1], b[0] - a[0])


class PlanStep:
    """一个执行步骤；字段按 kind 取用，没用到的保持默认值。"""

    def __init__(self, kind, **kwargs):
        self.kind = kind
        self.points = list(kwargs.pop('points', []))
        self.speed = float(kwargs.pop('speed', 0.15))
        self.seconds = float(kwargs.pop('seconds', 0.0))
        self.yaw_deg = float(kwargs.pop('yaw_deg', 0.0))
        self.distance = float(kwargs.pop('distance', 0.0))
        self.landmark = kwargs.pop('landmark', '')
        self.detail = kwargs.pop('detail', '')
        self.slope_mode = bool(kwargs.pop('slope_mode', False))
        if kwargs:
            raise TypeError(f'PlanStep 不认识的字段：{sorted(kwargs)}')

    def to_dict(self):
        return {
            'kind': self.kind,
            'points': [list(p) for p in self.points],
            'speed': self.speed,
            'seconds': self.seconds,
            'yaw_deg': self.yaw_deg,
            'distance': self.distance,
            'landmark': self.landmark,
            'detail': self.detail,
            'slope_mode': self.slope_mode,
        }

    def __repr__(self):
        return f'<PlanStep {self.kind} {self.detail}>'


class Plan:
    def __init__(self, mission, frame_id, steps, warnings):
        self.mission = mission
        self.frame_id = frame_id
        self.steps = steps
        self.warnings = warnings

    def describe(self):
        lines = []
        for i, step in enumerate(self.steps):
            if step.kind == 'follow':
                lines.append(
                    f'[{i}] follow {len(step.points)} 点 / '
                    f'{path_length(step.points):.2f} m，限速 {step.speed:.2f} m/s'
                    + (f'（{step.detail}）' if step.detail else ''))
            elif step.kind == 'stop':
                lines.append(f'[{i}] stop {step.seconds:.1f} s'
                             + (f'（{step.detail}）' if step.detail else ''))
            elif step.kind == 'goto':
                p = step.points[0]
                lines.append(f'[{i}] goto ({p[0]:.2f}, {p[1]:.2f}) v={step.speed:.2f}'
                             + (f'（{step.detail}）' if step.detail else ''))
            elif step.kind == 'rotate':
                lines.append(f'[{i}] rotate → {step.yaw_deg:.1f}°'
                             + (f'（{step.detail}）' if step.detail else ''))
            elif step.kind == 'drive':
                lines.append(f'[{i}] drive {step.distance:+.2f} m v={step.speed:.2f}'
                             + (f'（{step.detail}）' if step.detail else ''))
            elif step.kind == 'wait_light':
                lines.append(f'[{i}] wait_light ≤ {step.seconds:.0f} s')
            else:
                lines.append(f'[{i}] {step.kind}')
        return lines


def build_plan(spec, route, mission_name, start_pose=None):
    """展开任务；``start_pose`` 用于闭合环线对齐起点（可选）。"""
    if mission_name not in spec['missions']:
        raise PlannerError(f'没有任务 {mission_name!r}，可选：'
                           f'{sorted(spec["missions"])}')
    mission = spec['missions'][mission_name]
    default_speed = float(spec['defaults'].get('speed', 0.15))
    steps = []
    warnings = []

    for idx, raw in enumerate(mission['steps']):
        where = f'任务 {mission_name} 第 {idx + 1} 步'
        kind = raw['kind']
        try:
            if kind == 'follow':
                steps.extend(_plan_follow(spec, route, raw, default_speed,
                                          start_pose, warnings, where))
            elif kind == 'stop':
                steps.append(PlanStep('stop', seconds=raw['seconds'],
                                      detail=where))
            elif kind == 'goto':
                x, y = landmark_xy(spec, raw['landmark'])
                steps.append(PlanStep(
                    'goto', points=[(x, y)],
                    speed=float(raw.get('speed', default_speed)),
                    landmark=raw['landmark'], detail=raw['landmark']))
            elif kind == 'rotate':
                steps.append(PlanStep('rotate', yaw_deg=raw['yaw_deg'],
                                      detail=where))
            elif kind == 'rotate_to_lane':
                x, y = landmark_xy(spec, raw['landmark'])
                pts = lane_path(route, raw['lane'], raw['direction'])
                i = nearest_index(pts, (x, y), closed=True)
                yaw = math.degrees(_yaw_at(pts, i))
                steps.append(PlanStep('rotate', yaw_deg=yaw,
                                      landmark=raw['landmark'],
                                      detail=f'{raw["landmark"]} 处车道朝向'))
            elif kind == 'drive':
                steps.append(PlanStep('drive', distance=raw['distance'],
                                      speed=float(raw.get('speed', 0.10)),
                                      detail=where))
            elif kind == 'park_in_slot':
                steps.extend(_plan_park_in_slot(spec, route, raw, where))
            elif kind == 'park_side':
                steps.extend(_plan_park_side(spec, route, raw, where))
            elif kind == 'wait_light':
                steps.append(PlanStep('wait_light', seconds=raw['timeout']))
            else:  # pragma: no cover - load_spec 已经挡住
                raise PlannerError(f'{where} 不支持 {kind!r}')
        except (SpecError, GeometryError) as exc:
            raise PlannerError(f'{where}：{exc}') from exc

    if not steps:
        raise PlannerError(f'任务 {mission_name} 展开后没有步骤')
    return Plan(mission_name, spec['frame_id'], steps, warnings)


# ---------------------------------------------------------------------------
# follow
# ---------------------------------------------------------------------------

def _plan_follow(spec, route, raw, default_speed, start_pose, warnings, where):
    pts = lane_path(route, raw['lane'], raw['direction'])
    full_loop = 'from' not in raw and 'to' not in raw
    if full_loop and start_pose is not None:
        pts = rotate_to_start(pts, start_pose)

    if 'from' in raw:
        i0 = nearest_index(pts, landmark_xy(spec, raw['from']), closed=True)
    else:
        i0 = 0
    if 'to' in raw:
        i1 = nearest_index(pts, landmark_xy(spec, raw['to']), closed=True)
    else:
        i1 = len(pts) - 1

    if full_loop:
        seg = pts if start_pose is not None else pts + [pts[0]]
    elif i0 == i1:
        seg = pts[i0:] + pts[:i0] + [pts[i0]]
    else:
        seg = slice_path(pts, i0, i1, closed=True)

    base_speed = float(raw.get('speed', default_speed))
    zones = spec['zones']

    # 停车事件按路径顺序切开：follow → stop → follow ...
    stops = []
    for stop in raw['stop_at']:
        x, y = landmark_xy(spec, stop['landmark'])
        pos = nearest_index(seg, (x, y), closed=False)
        stops.append((pos, stop['landmark'], stop['seconds']))
    stops.sort(key=lambda item: item[0])
    indices = [s[0] for s in stops]
    if len(indices) != len(set(indices)):
        raise PlannerError(f'{where} 有两个停车点落在同一个路径点上，'
                           '把它们在地图上分开一点')
    if indices and len(seg) - 1 in indices and 0 in indices:
        pass

    out = []
    begin = 0
    for pos, name, seconds in stops:
        if pos < begin:
            raise PlannerError(f'{where} 停车点 {name} 不在路径前进方向上')
        part = seg[begin:pos + 1]
        if len(part) >= 2:
            out.extend(_emit_follow(spec, part, base_speed, zones,
                                    raw, where, warnings, name))
        out.append(PlanStep('stop', seconds=seconds, detail=f'{name} 停车'))
        begin = pos
    tail = seg[begin:]
    if len(tail) >= 2:
        out.extend(_emit_follow(spec, tail, base_speed, zones,
                                raw, where, warnings, ''))

    if not out:
        raise PlannerError(f'{where} 切片后没有可走的路径')
    return out


def _emit_follow(spec, points, base_speed, zones, raw, where, warnings, stop_name):
    speed = base_speed
    detail = '环线一遍' if not raw.get('from') and not raw.get('to') else ''
    for zone_name in raw['avoid_zones']:
        zone = zones[zone_name]
        try:
            result = borrow_around_zone(
                points,
                zone['polygon'],
                borrow=zone['borrow'],
                clearance=zone['clearance'],
                ramp=zone['ramp'],
                max_extra=zone['max_extra'],
            )
        except GeometryError as exc:
            raise PlannerError(f'{where} 施工区 {zone_name}：{exc}') from exc
        if result.applied:
            points = result.points
            speed = min(speed, zone['speed'])
            detail = (detail + '；' if detail else '') + \
                f'借道 {zone_name}：{result.message}'
            warnings.append(f'[{zone_name}] {result.message}')
    return [PlanStep('follow', points=points, speed=speed, detail=detail,
                     slope_mode=raw.get('slope_mode', False))]


# ---------------------------------------------------------------------------
# 进出车位
# ---------------------------------------------------------------------------

def _plan_park_in_slot(spec, route, raw, where):
    slot = raw['slot']
    x, y = landmark_xy(spec, f'slot_{slot}')
    lane_x, lane_y = landmark_xy(spec, f'slot_{slot}_lane')
    yaw_deg = spec['landmarks'][f'slot_{slot}'].get('yaw_deg')
    if yaw_deg is None:
        raise PlannerError(f'{where} 地标 slot_{slot} 缺 yaw_deg（进车位朝向）')
    depth = float(raw['depth'])
    speed = float(raw['speed'])
    dwell = float(raw['dwell'])

    steps = [
        PlanStep('goto', points=[(lane_x, lane_y)], speed=0.08,
                 landmark=f'slot_{slot}_lane', detail='车位正前对准点'),
        PlanStep('rotate', yaw_deg=yaw_deg, detail='转正对车位'),
        PlanStep('drive', distance=depth, speed=speed, detail='直行进车位'),
        PlanStep('stop', seconds=dwell, detail=f'{slot} 号位接驳'),
        PlanStep('drive', distance=-depth, speed=speed, detail='倒车出车位'),
    ]
    try:
        pts = lane_path(route, raw.get('lane', 'outer'), raw.get('direction', 'ccw'))
        i = nearest_index(pts, (lane_x, lane_y), closed=True)
        lane_yaw = math.degrees(_yaw_at(pts, i))
    except (GeometryError, SpecError) as exc:
        raise PlannerError(f'{where} 统计车道朝向失败：{exc}') from exc
    steps.append(PlanStep('rotate', yaw_deg=lane_yaw, detail='转回车道方向'))
    return steps


def _norm_deg(angle):
    """把角度收进 (-180, 180]。"""
    out = math.fmod(angle + 180.0, 360.0)
    if out <= 0.0:
        out += 360.0
    return out - 180.0


def _plan_park_side(spec, route, raw, where):
    """最左横车位：到对准点 → 转成车头朝外 → 倒车入位 → 停 → 开出 → 转回车道。

    车位被 CAD 车位线围成孤立 free 岛，nav2 不进去，所以整段用 /odom 动作完成。
    ``slot`` 是车位中心地标、``front`` 是车位南侧车道对准点；倒车距离默认取两点间距离。
    """
    slot = raw.get('slot', 'slot_side')
    front = raw.get('front', 'slot_side_front')
    sx, sy = landmark_xy(spec, slot)
    fx, fy = landmark_xy(spec, front)
    depth = float(raw.get('depth', math.hypot(sx - fx, sy - fy)))
    if depth <= 1e-3:
        raise PlannerError(f'{where} 车位 {slot} 与对准点 {front} 重合，没法倒车')
    approach_deg = math.degrees(math.atan2(sy - fy, sx - fx))
    face_out_deg = _norm_deg(approach_deg + 180.0)
    speed = float(raw.get('speed', 0.05))
    dwell = float(raw.get('dwell', 10.0))

    steps = [
        PlanStep('goto', points=[(fx, fy)], speed=0.08, landmark=front,
                 detail='横车位对准点'),
        PlanStep('rotate', yaw_deg=face_out_deg, detail='车头朝外，准备倒车入位'),
        PlanStep('drive', distance=-depth, speed=speed, detail='倒车入横车位'),
        PlanStep('stop', seconds=dwell, detail='横车位接驳'),
        PlanStep('drive', distance=depth, speed=speed, detail='直行出车位'),
    ]
    try:
        pts = lane_path(route, raw.get('lane', 'outer'), raw.get('direction', 'ccw'))
        i = nearest_index(pts, (fx, fy), closed=True)
        lane_yaw = math.degrees(_yaw_at(pts, i))
    except (GeometryError, SpecError) as exc:
        raise PlannerError(f'{where} 统计车道朝向失败：{exc}') from exc
    steps.append(PlanStep('rotate', yaw_deg=lane_yaw, detail='转回车道方向'))
    return steps