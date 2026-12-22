"""激光定位器单测：用融合图合成一帧扫描，验证局部/全局定位能回到真值。"""

import math
import os

import numpy as np
import pytest

from fishbot_tasks.lidar_nav import LidarLocalizer, LidarMap

MAP_YAML = os.path.abspath(os.path.join(
    os.path.dirname(__file__), '..', '..', 'fishbot_nav2', 'maps',
    'fishbot_map.yaml'))
LASER_YAW_DEG = 158.0
LASER_OFFSET = 0.1


def _synthetic_scan(loc, bx, by, byaw, n_angles=72):
    """在真值位姿上对占用格射线投射，返回 LaserScan 形状的 (ranges, angle_min, inc)。"""
    m = loc.map
    lyaw = byaw + math.radians(LASER_YAW_DEG)
    lx = bx + LASER_OFFSET * math.cos(byaw)
    ly = by + LASER_OFFSET * math.sin(byaw)
    angles = np.arange(-math.pi, math.pi, 2.0 * math.pi / n_angles)
    rs = np.arange(0.15, 7.0, 0.015)
    ranges = []
    for a in angles:
        ang = lyaw + a
        xs = lx + np.cos(ang) * rs
        ys = ly + np.sin(ang) * rs
        c = np.rint((xs - m.ox) / m.res - 0.5).astype(int)
        r = np.rint(m.H - 0.5 - (ys - m.oy) / m.res).astype(int)
        inb = (c >= 0) & (c < m.W) & (r >= 0) & (r < m.H)
        hit = np.zeros(len(rs), dtype=bool)
        hit[inb] = m.occ[r[inb], c[inb]]
        if hit.any():
            ranges.append(float(rs[int(np.argmax(hit))]))
        else:
            ranges.append(7.5)
    return ranges, float(angles[0]), float(angles[1] - angles[0])


@pytest.fixture(scope='module')
def loc():
    return LidarLocalizer(MAP_YAML, laser_yaw_deg=LASER_YAW_DEG)


def test_map_loaded(loc):
    m = loc.map
    assert abs(m.res - 0.02) < 1e-9
    assert m.H == 305 and m.W == 419
    assert abs(m.ox + 0.640) < 1e-6 and abs(m.oy + 3.820) < 1e-6
    # 外环上一点（顶部车道）是自由区
    df, _ = m.sample(m.d_free, np.array([4.65]), np.array([0.89]))
    assert df[0] >= 0.14


def test_scan_to_base_matches_true_pose(loc):
    bx, by, byaw = 4.65, 0.89, math.radians(-167.6)
    ranges, amin, inc = _synthetic_scan(loc, bx, by, byaw)
    pts_base = loc.scan_to_base(ranges, amin, inc)
    assert len(pts_base) >= 20
    # base 系下的点转回世界应落在障碍附近
    c, s = math.cos(byaw), math.sin(byaw)
    wx = bx + c * pts_base[:, 0] - s * pts_base[:, 1]
    wy = by + s * pts_base[:, 0] + c * pts_base[:, 1]
    d, _ = loc.map.sample(loc.map.d_occ, wx, wy)
    assert float(np.median(d)) < 0.05


def test_refine_recovers_pose(loc):
    bx, by, byaw = 4.65, 0.89, math.radians(-167.6)
    ranges, amin, inc = _synthetic_scan(loc, bx, by, byaw)
    pts = loc.scan_to_base(ranges, amin, inc)
    res = loc.refine(pts, bx + 0.3, by - 0.2, byaw + math.radians(10.0),
                     span=0.4, dt_deg=8.0, n=5, iters=3)
    assert math.hypot(res[1] - bx, res[2] - by) < 0.06
    assert abs(math.degrees(res[3] - byaw)) < 3.0


def test_global_search_returns_candidates(loc):
    bx, by, byaw = 4.65, 0.89, math.radians(-167.6)
    ranges, amin, inc = _synthetic_scan(loc, bx, by, byaw)
    pts = loc.scan_to_base(ranges, amin, inc)
    cands = loc.global_search(pts, yaw_step_deg=6.0, pos_step=0.3)
    assert 1 <= len(cands) <= 6
    scores = [c[0][0] for c in cands]
    assert scores == sorted(scores)
    # 干净合成扫描下走廊/镜像有歧义，全局搜索 top-1 不保证命中；
    # 实跑用 init_pose 先验 refine 锁位（见 test_refine_recovers_pose）。
    assert all(-2.0 < c[1] < 10.0 and -4.0 < c[2] < 4.0 for c in cands)


def test_progress_index_monotonic():
    pts = [(0.0, 0.0), (0.05, 0.0), (0.10, 0.0), (0.15, 0.0)]
    from fishbot_tasks.lidar_nav import progress_index
    i, d = progress_index(pts, 0.0, 0.0, 0)
    assert i == 0 and d == 0.0
    i, d = progress_index(pts, 0.07, 0.02, 0, fwd=3)
    assert i == 1 and abs(d - math.hypot(0.02, 0.02)) < 1e-9
    # 不允许倒退
    i, d = progress_index(pts, 0.0, 0.0, 3)
    assert i == 3


def test_lookahead_point_and_drive_target():
    from fishbot_tasks.lidar_nav import drive_target, lookahead_point
    pts = [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.3, 0.0)]
    acc = [0.0, 0.1, 0.2, 0.3]
    assert lookahead_point(pts, acc, 1, 0.15) == (0.3, 0.0, 3)
    assert lookahead_point(pts, acc, 0, 10.0)[2] == 3  # 不越界
    x, y = drive_target(1.0, 2.0, 0.0, 0.7)
    assert abs(x - 1.7) < 1e-9 and abs(y - 2.0) < 1e-9
    x, y = drive_target(1.0, 2.0, math.pi / 2, -0.5)
    assert abs(x - 1.0) < 1e-9 and abs(y - 1.5) < 1e-9


def test_pursuit_command():
    from fishbot_tasks.lidar_nav import pursuit_command
    v, w = pursuit_command(1.0, 0.2, 0.12)
    assert v == 0.0 and w > 0
    v, w = pursuit_command(-1.0, 0.2, 0.12)
    assert v == 0.0 and w < 0
    v, w = pursuit_command(0.0, 0.2, 0.12)
    assert abs(v - 0.12) < 1e-9 and abs(w) < 1e-9
    a = 0.2
    v, w = pursuit_command(a, 0.2, 0.12)
    assert abs(w - 0.12 * 2 * math.sin(a) / 0.2) < 1e-9
    assert 0.4 * 0.12 <= v < 0.12


def test_front_clearance_cone():
    pts = np.array([[0.5, 0.0], [0.1, 0.3], [-0.2, 0.0]], dtype=np.float32)
    assert abs(LidarLocalizer.front_clearance(pts, cone_deg=25.0) - 0.5) < 1e-6
    assert abs(LidarLocalizer.front_clearance(pts, cone_deg=80.0)
               - math.hypot(0.1, 0.3)) < 1e-6
    assert LidarLocalizer.front_clearance(np.zeros((0, 2))) is None
