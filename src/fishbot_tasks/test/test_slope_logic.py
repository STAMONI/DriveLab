"""坡道逻辑单测。"""

import math

import pytest

from fishbot_tasks.slope_logic import (
    StallDetector,
    quat_to_pitch_deg,
    scale_to_percentage,
    speed_scale,
)


def test_pitch_identity():
    assert quat_to_pitch_deg(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0, abs=1e-6)


def test_pitch_about_y():
    # 绕 y 轴转 30°：q = (0, sin15°, 0, cos15°)
    half = math.radians(30.0) / 2.0
    assert quat_to_pitch_deg(0.0, math.sin(half), 0.0, math.cos(half)) == \
        pytest.approx(30.0, abs=1e-6)


def test_speed_scale_curve():
    assert speed_scale(0.0) == 1.0
    assert speed_scale(5.0) == 1.0
    assert speed_scale(15.0) == pytest.approx(0.4)
    assert speed_scale(10.0) == pytest.approx(0.7)
    assert speed_scale(30.0) == pytest.approx(0.4)
    assert speed_scale(-12.0) == speed_scale(12.0)  # 下坡同样限速


def test_percentage():
    assert scale_to_percentage(1.0) == 100
    assert scale_to_percentage(0.4) == 40
    assert scale_to_percentage(0.0) == 0


def test_stall_reports_once_until_clear():
    det = StallDetector(pitch_deg=8.0, min_cmd=0.05, max_odom=0.02,
                        hold=1.5, reset=0.5)
    # 坡上给 0.2 m/s，但车不动
    assert det.update(0.0, 0.2, 0.0, 10.0) is False
    assert det.update(1.0, 0.2, 0.0, 10.0) is False
    assert det.update(1.6, 0.2, 0.0, 10.0) is True
    assert det.reported
    # 继续卡着也不重复报
    assert det.update(3.0, 0.2, 0.0, 10.0) is False
    # 车动起来后复位
    assert det.update(4.0, 0.2, 0.15, 10.0) is False
    assert det.update(4.6, 0.2, 0.15, 10.0) is False
    assert not det.reported


def test_stall_ignores_flat_ground():
    det = StallDetector(pitch_deg=8.0, hold=0.5)
    assert det.update(0.0, 0.0, 0.0, 1.0) is False
    assert det.update(1.0, 0.0, 0.0, 1.0) is False
    assert not det.reported