"""车道路径几何的单元测试（不需要 ROS）。"""

import math

import pytest
import yaml

from fishbot_multi.lane_route import (
    RouteError, lane_points, load_route, nearest_index, path_length,
    resample, u_turn_arc, yaw_at,
)


def _square_route(tmp_path, **extra):
    data = {'frame_id': 'map', 'lane_width': 0.4,
            'points': [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]]}
    data.update(extra)
    path = tmp_path / 'lanes.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return load_route(str(path))


def _area(points):
    total = 0.0
    for i in range(len(points)):
        x0, y0 = points[i]
        x1, y1 = points[(i + 1) % len(points)]
        total += x0 * y1 - x1 * y0
    return total / 2.0


def test_outer_lane_is_outside_and_inner_inside(tmp_path):
    route = _square_route(tmp_path)
    base = route['points']
    outer = lane_points(route, 'outer', 'ccw')
    inner = lane_points(route, 'inner', 'ccw')
    assert _area(outer) > _area(base) > _area(inner)
    # 每个点到中心线折线的距离都约等于 0.2
    for pts in (outer, inner):
        for x, y in pts:
            dist = min(abs(x - 0), abs(x - 4), abs(y - 0), abs(y - 4))
            assert dist == pytest.approx(0.2, abs=0.06)


def test_direction_reverses_point_order(tmp_path):
    route = _square_route(tmp_path)
    ccw = lane_points(route, 'inner', 'ccw')
    cw = lane_points(route, 'inner', 'cw')
    assert cw == list(reversed(ccw))


def test_u_turn_connects_opposite_lanes(tmp_path):
    route = _square_route(tmp_path)
    base = route['points']
    idx = 1  # 角点 (4, 0)
    arc = u_turn_arc(route, index=idx, radius=0.2)
    assert len(arc) > 20

    start, end = arc[0], arc[-1]
    p = base[idx]
    for point in (start, end):
        assert math.hypot(point[0] - p[0], point[1] - p[1]) == pytest.approx(
            0.2, abs=1e-6)
    # 两端落在中心线两侧（沿法向一正一负）
    nx, ny = -1.0, 0.0  # (4,0) 处切向 +y，左手法向 (-1,0)
    d_start = (start[0] - p[0]) * nx + (start[1] - p[1]) * ny
    d_end = (end[0] - p[0]) * nx + (end[1] - p[1]) * ny
    assert d_start * d_end < 0
    # 弧长约为 pi*r
    assert path_length(arc) == pytest.approx(math.pi * 0.2, rel=0.05)


def test_resample_spacing(tmp_path):
    route = _square_route(tmp_path)
    points = resample(route['points'], 0.1)
    assert 150 <= len(points) <= 170  # 周长 16 m / 0.1
    gaps = [math.hypot(points[i + 1][0] - points[i][0],
                       points[i + 1][1] - points[i][1])
            for i in range(len(points) - 1)]
    assert max(gaps) <= 0.11


def test_nearest_index_and_yaw(tmp_path):
    route = _square_route(tmp_path)
    assert nearest_index(route['points'], (3.8, 0.1)) == 1
    assert yaw_at(route['points'], 0) == pytest.approx(0.0)


def test_load_route_rejects_bad_files(tmp_path):
    with pytest.raises(RouteError):
        load_route(str(tmp_path / 'nope.yaml'))

    bad = tmp_path / 'bad.yaml'
    bad.write_text(yaml.safe_dump({'points': [[0, 0], [1, 1]]}),
                   encoding='utf-8')
    with pytest.raises(RouteError):
        load_route(str(bad))
    bad2 = tmp_path / 'bad2.yaml'
    bad2.write_text('points: [[0,0],[1,0],[1,1],[0,1]]\nlane_width: 9\n',
                    encoding='utf-8')
    with pytest.raises(RouteError):
        load_route(str(bad2))
