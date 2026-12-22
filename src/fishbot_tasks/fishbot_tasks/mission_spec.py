"""任务 YAML 的读取与校验（纯 Python，不依赖 ROS）。"""

import yaml


class SpecError(ValueError):
    """任务文件写错了（缺字段 / 引用了不存在的地标）。"""


STEP_KINDS = {
    'follow', 'stop', 'goto', 'rotate', 'rotate_to_lane',
    'drive', 'park_in_slot', 'park_side', 'wait_light',
}

LANES = ('outer', 'inner')
DIRECTIONS = ('ccw', 'cw')


def _need(d, key, where):
    if key not in d:
        raise SpecError(f'{where} 缺字段 {key!r}')
    return d[key]


def _num(value, where, positive=False, allow_zero=False):
    try:
        out = float(value)
    except (TypeError, ValueError) as exc:
        raise SpecError(f'{where} 不是数字：{value!r}') from exc
    if positive and not (out > 0):
        raise SpecError(f'{where} 必须 > 0，收到 {out}')
    if not allow_zero and not positive and out == 0:
        pass
    return out


def _point(value, where):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise SpecError(f'{where} 必须是 [x, y]')
    return (float(value[0]), float(value[1]))


def load_spec(path):
    """读入 missions.yaml 并校验，返回规范化后的字典。"""
    try:
        with open(path, encoding='utf-8') as fh:
            data = yaml.safe_load(fh)
    except OSError as exc:
        raise SpecError(f'读不到任务文件 {path}：{exc}') from exc
    if not isinstance(data, dict):
        raise SpecError(f'{path} 顶层必须是字典')

    frame_id = str(data.get('frame_id', 'map'))

    defaults = data.get('defaults') or {}
    if not isinstance(defaults, dict):
        raise SpecError('defaults 必须是字典')
    for key in ('speed', 'goal_spacing'):
        if key in defaults:
            _num(defaults[key], f'defaults.{key}', positive=True)

    landmarks = data.get('landmarks') or {}
    if not isinstance(landmarks, dict) or not landmarks:
        raise SpecError('landmarks 不能为空')
    norm_landmarks = {}
    for name, value in landmarks.items():
        if not isinstance(value, dict):
            raise SpecError(f'landmarks.{name} 必须是字典')
        x = _num(_need(value, 'x', f'landmarks.{name}'), f'landmarks.{name}.x')
        y = _num(_need(value, 'y', f'landmarks.{name}'), f'landmarks.{name}.y')
        item = {'x': x, 'y': y}
        if 'yaw_deg' in value:
            item['yaw_deg'] = _num(value['yaw_deg'], f'landmarks.{name}.yaw_deg')
        if 'note' in value:
            item['note'] = str(value['note'])
        norm_landmarks[name] = item

    zones = data.get('zones') or {}
    if not isinstance(zones, dict):
        raise SpecError('zones 必须是字典')
    norm_zones = {}
    for name, value in zones.items():
        if not isinstance(value, dict):
            raise SpecError(f'zones.{name} 必须是字典')
        polygon = _need(value, 'polygon', f'zones.{name}')
        if not isinstance(polygon, list) or len(polygon) < 3:
            raise SpecError(f'zones.{name}.polygon 至少 3 个点')
        item = {'polygon': [_point(p, f'zones.{name}.polygon') for p in polygon]}
        for key, default in (('clearance', 0.10), ('borrow', 0.40),
                             ('ramp', 0.30), ('max_extra', 0.60), ('speed', 0.12)):
            item[key] = _num(value.get(key, default), f'zones.{name}.{key}',
                             positive=True)
        if 'note' in value:
            item['note'] = str(value['note'])
        norm_zones[name] = item

    missions = data.get('missions') or {}
    if not isinstance(missions, dict) or not missions:
        raise SpecError('missions 不能为空')

    def check_landmark(name, where):
        if name not in norm_landmarks:
            raise SpecError(f'{where} 引用了不存在的地标 {name!r}')

    norm_missions = {}
    for mname, mission in missions.items():
        if not isinstance(mission, dict):
            raise SpecError(f'missions.{mname} 必须是字典')
        steps = _need(mission, 'steps', f'missions.{mname}')
        if not isinstance(steps, list) or not steps:
            raise SpecError(f'missions.{mname}.steps 必须是非空列表')
        norm_steps = []
        for idx, step in enumerate(steps):
            where = f'missions.{mname}.steps[{idx}]'
            if not isinstance(step, dict):
                raise SpecError(f'{where} 必须是字典')
            kind = str(_need(step, 'kind', where))
            if kind not in STEP_KINDS:
                raise SpecError(f'{where}.kind 不支持 {kind!r}，可选 {sorted(STEP_KINDS)}')
            item = {'kind': kind}

            if kind == 'follow':
                lane = str(step.get('lane', 'outer'))
                direction = str(step.get('direction', 'ccw'))
                if lane not in LANES:
                    raise SpecError(f'{where}.lane 只能是 outer/inner')
                if direction not in DIRECTIONS:
                    raise SpecError(f'{where}.direction 只能是 ccw/cw')
                item.update(lane=lane, direction=direction)
                for key in ('from', 'to'):
                    if key in step:
                        check_landmark(step[key], where)
                        item[key] = step[key]
                stops = step.get('stop_at') or []
                if not isinstance(stops, list):
                    raise SpecError(f'{where}.stop_at 必须是列表')
                norm_stops = []
                for j, stop in enumerate(stops):
                    sw = f'{where}.stop_at[{j}]'
                    if not isinstance(stop, dict):
                        raise SpecError(f'{sw} 必须是字典')
                    check_landmark(_need(stop, 'landmark', sw), sw)
                    seconds = _num(_need(stop, 'seconds', sw), f'{sw}.seconds',
                                   positive=True)
                    norm_stops.append({'landmark': stop['landmark'],
                                       'seconds': seconds})
                item['stop_at'] = norm_stops
                zone_names = step.get('avoid_zones') or []
                if not isinstance(zone_names, list):
                    raise SpecError(f'{where}.avoid_zones 必须是列表')
                for zname in zone_names:
                    if zname not in norm_zones:
                        raise SpecError(f'{where}.avoid_zones 引用了不存在的区域 {zname!r}')
                item['avoid_zones'] = list(zone_names)
                if 'speed' in step:
                    item['speed'] = _num(step['speed'], f'{where}.speed', positive=True)
                item['slope_mode'] = bool(step.get('slope_mode', False))

            elif kind == 'stop':
                item['seconds'] = _num(_need(step, 'seconds', where),
                                       f'{where}.seconds', positive=True)

            elif kind == 'goto':
                check_landmark(_need(step, 'landmark', where), where)
                item['landmark'] = step['landmark']
                if 'speed' in step:
                    item['speed'] = _num(step['speed'], f'{where}.speed', positive=True)

            elif kind == 'rotate':
                item['yaw_deg'] = _num(_need(step, 'yaw_deg', where),
                                       f'{where}.yaw_deg')

            elif kind == 'rotate_to_lane':
                check_landmark(_need(step, 'landmark', where), where)
                item['landmark'] = step['landmark']
                item['lane'] = str(step.get('lane', 'outer'))
                item['direction'] = str(step.get('direction', 'ccw'))
                if item['lane'] not in LANES:
                    raise SpecError(f'{where}.lane 只能是 outer/inner')
                if item['direction'] not in DIRECTIONS:
                    raise SpecError(f'{where}.direction 只能是 ccw/cw')

            elif kind == 'drive':
                item['distance'] = _num(_need(step, 'distance', where),
                                        f'{where}.distance')
                if item['distance'] == 0:
                    raise SpecError(f'{where}.distance 不能为 0')
                if 'speed' in step:
                    item['speed'] = _num(step['speed'], f'{where}.speed', positive=True)

            elif kind == 'park_in_slot':
                slot = _need(step, 'slot', where)
                try:
                    slot = int(slot)
                except (TypeError, ValueError) as exc:
                    raise SpecError(f'{where}.slot 必须是整数') from exc
                if not 1 <= slot <= 9:
                    raise SpecError(f'{where}.slot 超出范围 1..9')
                item['slot'] = slot
                check_landmark(f'slot_{slot}', where)
                check_landmark(f'slot_{slot}_lane', where)
                item['dwell'] = _num(step.get('dwell', 5.0), f'{where}.dwell',
                                     positive=True)
                item['depth'] = _num(step.get('depth', 0.70), f'{where}.depth',
                                     positive=True)
                item['speed'] = _num(step.get('speed', 0.05), f'{where}.speed',
                                     positive=True)

            elif kind == 'park_side':
                slot = str(step.get('slot', 'slot_side'))
                front = str(step.get('front', 'slot_side_front'))
                check_landmark(slot, where)
                check_landmark(front, where)
                item['slot'] = slot
                item['front'] = front
                if 'depth' in step:
                    item['depth'] = _num(step['depth'], f'{where}.depth',
                                         positive=True)
                item['dwell'] = _num(step.get('dwell', 10.0), f'{where}.dwell',
                                     positive=True)
                item['speed'] = _num(step.get('speed', 0.05), f'{where}.speed',
                                     positive=True)
                item['lane'] = str(step.get('lane', 'outer'))
                item['direction'] = str(step.get('direction', 'ccw'))
                if item['lane'] not in LANES:
                    raise SpecError(f'{where}.lane 只能是 outer/inner')
                if item['direction'] not in DIRECTIONS:
                    raise SpecError(f'{where}.direction 只能是 ccw/cw')

            elif kind == 'wait_light':
                item['timeout'] = _num(step.get('timeout', 15.0),
                                       f'{where}.timeout', positive=True)

            norm_steps.append(item)
        norm_missions[mname] = {
            'description': str(mission.get('description', '')),
            'steps': norm_steps,
        }

    return {
        'frame_id': frame_id,
        'defaults': {k: float(v) for k, v in defaults.items()
                     if k in ('speed', 'goal_spacing')},
        'landmarks': norm_landmarks,
        'zones': norm_zones,
        'missions': norm_missions,
    }


def landmark_xy(spec, name):
    try:
        item = spec['landmarks'][name]
    except KeyError as exc:
        raise SpecError(f'没有地标 {name!r}') from exc
    return (item['x'], item['y'])

def load_landmarks_file(path):
    """读 ``landmarks_captured.yaml``（RViz 采集的覆盖值）。"""
    try:
        with open(path, encoding='utf-8') as fh:
            data = yaml.safe_load(fh)
    except OSError as exc:
        raise SpecError(f'读不到地标文件 {path}：{exc}') from exc
    if not isinstance(data, dict):
        raise SpecError(f'{path} 顶层必须是字典')
    raw = data.get('landmarks', data)
    if not isinstance(raw, dict):
        raise SpecError(f'{path} 的 landmarks 必须是字典')
    out = {}
    for name, value in raw.items():
        if not isinstance(value, dict):
            raise SpecError(f'{path} 地标 {name} 必须是字典')
        item = {'x': _num(_need(value, 'x', name), f'{name}.x'),
                'y': _num(_need(value, 'y', name), f'{name}.y')}
        if 'yaw_deg' in value:
            item['yaw_deg'] = _num(value['yaw_deg'], f'{name}.yaw_deg')
        out[name] = item
    return out


def merge_landmarks(spec, extra):
    """把采集到的地标覆盖进 spec（同名覆盖，其它保留）。"""
    spec['landmarks'].update(extra)
    return spec
