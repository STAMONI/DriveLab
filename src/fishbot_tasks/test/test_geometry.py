"""几何工具单测：切片、重采样、借道绕行。"""

import math

import pytest

from fishbot_tasks.geometry import (
    GeometryError,
    borrow_around_zone,
    dist,
    dist_to_polygon,
    path_length,
    point_in_polygon,
    resample,
    rotate_to_start,
    slice_path,
    sparsify,
)


def _square():
    return [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]


def test_slice_wrap():
    pts = [(float(i), 0.0) for i in range(10)]
    part = slice_path(pts, 8, 2)
    assert [p[0] for p in part] == [8, 9, 0, 1, 2]
    with pytest.raises(GeometryError):
        slice_path(pts, 8, 2, closed=False)


def test_resample_length_and_spacing():
    pts = resample(_square(), 0.3, closed=True)
    # 折线拐角处弦长略短于弧长，允许 0.2 m 误差
    assert path_length(pts, closed=True) == pytest.approx(4.0, abs=0.2)
    gaps = [dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
    assert max(gaps) <= 0.31


def test_rotate_to_start_closes_loop():
    pts = _square()
    out = rotate_to_start(pts, (1.05, 0.05))
    assert dist(out[0], (1.0, 0.0)) < 1e-9
    assert dist(out[0], out[-1]) < 1e-9
    assert len(out) == len(pts) + 1


def test_sparsify_keeps_ends():
    pts = [(i * 0.05, 0.0) for i in range(41)]  # 2 m
    out = sparsify(pts, 0.25)
    assert out[0] == pts[0]
    assert out[-1] == pts[-1]
    for a, b in zip(out, out[1:]):
        assert dist(a, b) >= 0.24


def test_detour_noop_when_path_clear():
    pts = [(i * 0.1, 0.0) for i in range(11)]
    poly = [(0.0, 1.0), (1.0, 1.0), (1.0, 1.5), (0.0, 1.5)]
    result = borrow_around_zone(pts, poly)
    assert not result.applied
    assert result.points == pts


def test_detour_clears_zone_and_keeps_side():
    pts = [(i * 0.1, 0.0) for i in range(21)]  # 沿 +x
    # 障碍在路径南侧，和路径只隔 2 cm（小于 clearance 10 cm）
    poly = [(0.4, -0.30), (1.1, -0.30), (1.1, -0.02), (0.4, -0.02)]
    result = borrow_around_zone(pts, poly, borrow=0.4, clearance=0.10, ramp=0.2)
    assert result.applied
    assert result.max_shift == pytest.approx(0.4)
    for p in result.points:
        assert dist_to_polygon(p, poly) >= 0.10 - 1e-6
    # 左手法向为 +y：借道只能往北，不能往南
    assert result.points[len(result.points) // 2][1] > 0.2


def test_detour_raises_when_impossible():
    pts = [(i * 0.1, 0.0) for i in range(21)]
    poly = [(0.3, -1.0), (1.2, -1.0), (1.2, 1.0), (0.3, 1.0)]
    with pytest.raises(GeometryError):
        borrow_around_zone(pts, poly, borrow=0.4, clearance=0.1, max_extra=0.2)


def test_point_in_polygon():
    poly = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    assert point_in_polygon((0.5, 0.5), poly)
    assert not point_in_polygon((1.5, 0.5), poly)
    assert math.isclose(dist_to_polygon((0.5, 1.2), poly), 0.2, abs_tol=1e-9)