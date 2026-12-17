# -*- coding: utf-8 -*-
"""现场车道文件 lanes.yaml 的契约测试。

这些用例保护三件容易被改坏的事：

1. 文件必须能加载（YAML 结构对、点是 [x, y]）；
2. 点序必须**逆时针**——`lane_points` 不做方向归一化，顺时针会让
   outer/inner 左右反过来（历史事故：CAD 原始点序是顺时针，outer 反而更短）；
3. outer 车道周长必须大于 inner，否则说明并线方向错了。
"""

import math
import os

import pytest

from fishbot_multi.lane_route import load_route, lane_path_points

# 相对本文件定位，避免依赖运行目录
LANES_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          os.pardir, 'config', 'lanes.yaml')


def _signed_area(points):
    return sum(points[i][0] * points[(i + 1) % len(points)][1]
               - points[(i + 1) % len(points)][0] * points[i][1]
               for i in range(len(points))) / 2.0


def _length(points):
    return sum(math.hypot(points[i + 1][0] - points[i][0],
                          points[i + 1][1] - points[i][1])
               for i in range(len(points) - 1))


def test_lanes_yaml_loads():
    route = load_route(LANES_YAML)
    assert route['frame_id'] == 'map'
    assert route['lane_width'] > 0
    assert len(route['points']) >= 4


def test_lanes_points_are_counterclockwise():
    route = load_route(LANES_YAML)
    assert _signed_area(route['points']) > 0, 'lanes.yaml 必须是逆时针点序'


def test_outer_lane_longer_than_inner():
    route = load_route(LANES_YAML)
    outer = _length(lane_path_points(route, lane='outer', direction='ccw'))
    inner = _length(lane_path_points(route, lane='inner', direction='ccw'))
    assert outer > inner, f'outer({outer:.2f}m) 应比 inner({inner:.2f}m) 长'
