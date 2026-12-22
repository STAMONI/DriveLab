"""计划展开单测：任务 → 步骤（停车点顺序、施工区借道、进出车位）。"""

import math
import os

import pytest

from fishbot_tasks.geometry import dist, dist_to_polygon, path_length
from fishbot_tasks.mission_spec import landmark_xy, load_spec
from fishbot_tasks.planner import PlannerError, build_plan, load_route

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MISSIONS = os.path.join(PKG, 'config', 'missions.yaml')
LANES = os.path.join(os.path.dirname(PKG), 'fishbot_multi', 'config', 'lanes.yaml')

pytestmark = pytest.mark.skipif(
    not os.path.exists(LANES), reason='需要同工作空间的 fishbot_multi/config/lanes.yaml')


@pytest.fixture(scope='module')
def spec():
    return load_spec(MISSIONS)


@pytest.fixture(scope='module')
def route():
    return load_route(LANES)


def test_all_missions_build(spec, route):
    for name in spec['missions']:
        plan = build_plan(spec, route, name)
        assert plan.steps
        assert plan.frame_id == 'map'


def test_delivery_stop_order(spec, route):
    plan = build_plan(spec, route, 'delivery')
    kinds = [s.kind for s in plan.steps]
    assert kinds == ['follow', 'stop', 'follow', 'stop', 'follow', 'stop', 'follow']
    seconds = [s.seconds for s in plan.steps if s.kind == 'stop']
    assert seconds == [5.0, 2.0, 2.0]

    stops = [i for i, s in enumerate(plan.steps) if s.kind == 'stop']
    # 地标写的是环岛中心，停车点取离它最近的车道点，所以留 1 m 容差
    landmarks = [('cuboid', 1.05), ('roundabout_top_right', 1.0),
                 ('roundabout_top_left', 1.0)]
    for idx, (name, tol) in zip(stops, landmarks):
        end = plan.steps[idx - 1].points[-1]
        x, y = landmark_xy(spec, name)
        assert dist(end, (x, y)) < tol, f'{name} 停车点离地标太远'


def test_delivery_loop_one_pass(spec, route):
    plan = build_plan(spec, route, 'delivery')
    first = plan.steps[0].points
    last = plan.steps[-1].points
    assert dist(first[0], last[-1]) < 0.05
    total = sum(path_length(s.points) for s in plan.steps if s.kind == 'follow')
    assert 16.0 < total < 18.5  # 一圈 17.2 m（被停车点切段后总和不变）


def test_construction_detour(spec, route):
    plan = build_plan(spec, route, 'construction')
    follow = [s for s in plan.steps if s.kind == 'follow']
    assert len(follow) == 1
    step = follow[0]
    assert step.speed == pytest.approx(0.12)
    assert '借道' in step.detail
    zone = spec['zones']['construction']
    for p in step.points:
        assert dist_to_polygon(p, zone['polygon']) >= zone['clearance'] - 1e-6
    # 绕行比原路更长，而且必须在借道段真的让出去了
    assert path_length(step.points) > 2.5


def test_shuttle_park_sequence(spec, route):
    # 默认 shuttle = 最左横车位：倒车入位（drive 负距离），停 10 s，直行开出，再走一圈
    plan = build_plan(spec, route, 'shuttle')
    kinds = [s.kind for s in plan.steps]
    assert kinds == ['goto', 'rotate', 'drive', 'stop', 'drive', 'rotate', 'follow']
    front_x, front_y = landmark_xy(spec, 'slot_side_front')
    assert dist(plan.steps[0].points[0], (front_x, front_y)) < 1e-6
    slot_x, slot_y = landmark_xy(spec, 'slot_side')
    approach = math.degrees(math.atan2(slot_y - front_y, slot_x - front_x))
    assert plan.steps[1].yaw_deg == pytest.approx(approach - 180.0, abs=0.2)
    depth = math.hypot(slot_x - front_x, slot_y - front_y)
    assert plan.steps[2].distance == pytest.approx(-depth, abs=1e-6)
    assert plan.steps[4].distance == pytest.approx(depth, abs=1e-6)
    assert plan.steps[3].seconds == pytest.approx(10.0)


def test_slot_2_park_in_sequence(spec, route):
    plan = build_plan(spec, route, 'shuttle_slot_2')
    kinds = [s.kind for s in plan.steps]
    assert kinds[:6] == ['goto', 'rotate', 'drive', 'stop', 'drive', 'rotate']
    assert plan.steps[1].yaw_deg == pytest.approx(102.4)
    assert plan.steps[2].distance == pytest.approx(0.70)
    assert plan.steps[4].distance == pytest.approx(-0.70)
    assert plan.steps[3].seconds == pytest.approx(10.0)
    lane_x, lane_y = landmark_xy(spec, 'slot_2_lane')
    assert dist(plan.steps[0].points[0], (lane_x, lane_y)) < 1e-6


def test_lap_slot_3_sequence(spec, route):
    plan = build_plan(spec, route, 'lap_slot_3')
    kinds = [s.kind for s in plan.steps]
    assert kinds == [
        'drive', 'rotate', 'follow',                          # 倒出 3 号位 → 外环
        'goto', 'rotate', 'drive', 'stop', 'drive', 'rotate',  # 横车位倒车入位 10 s
        'follow', 'stop',                                      # 左小环岛 2 s
        'follow', 'stop', 'follow', 'stop', 'follow',          # 长方体 5 s、右小环岛 2 s
        'goto', 'rotate', 'drive', 'stop',                     # 回 3 号位
    ]
    assert plan.steps[0].distance == pytest.approx(-0.70)
    assert plan.steps[-2].distance == pytest.approx(0.70)
    assert [s.seconds for s in plan.steps if s.kind == 'stop'] == [10.0, 2.0, 5.0, 2.0, 2.0]
    total = sum(path_length(s.points) for s in plan.steps if s.kind == 'follow')
    assert 16.5 < total < 18.0  # 一圈 17.2 m（被停车点切段后总和不变）


def test_lap_charge_sequence(spec, route):
    # 充电位（2 号位，车头朝外）起步：直行 +0.70 出位，最后朝外 -77.6° 后倒车 -0.70 回位
    plan = build_plan(spec, route, 'lap_charge')
    kinds = [s.kind for s in plan.steps]
    assert kinds[0] == 'drive' and kinds[-4:] == ['goto', 'rotate', 'drive', 'stop']
    assert plan.steps[0].distance == pytest.approx(0.70)
    assert plan.steps[-2].kind == 'drive'
    assert plan.steps[-2].distance == pytest.approx(-0.70)
    assert plan.steps[-3].kind == 'rotate'
    assert plan.steps[-3].yaw_deg == pytest.approx(-77.6)
    assert [s.seconds for s in plan.steps if s.kind == 'stop'] == [10.0, 2.0, 5.0, 2.0, 2.0]


def test_slope_mission_flag(spec, route):
    plan = build_plan(spec, route, 'slope')
    follow = [s for s in plan.steps if s.kind == 'follow']
    assert follow and follow[0].slope_mode
    assert follow[0].speed == pytest.approx(0.12)


def test_start_pose_rotates_loop(spec, route):
    # 起点取环线上靠近 cuboid 的一点（模拟车现在停在右下角）
    start = (5.17, -2.18)  # 外车道右下角弯心附近
    plan = build_plan(spec, route, 'delivery', start_pose=start)
    follows = [s for s in plan.steps if s.kind == 'follow']
    assert dist(follows[0].points[0], start) < 0.1
    assert dist(follows[-1].points[-1], follows[0].points[0]) < 0.05


def test_unknown_mission(spec, route):
    with pytest.raises(PlannerError):
        build_plan(spec, route, 'no_such_mission')