import pytest

from fishbot_odom_calibration.calibration_values import (
    build_driver_calibration_values,
)


@pytest.mark.parametrize(
    ("motor_mode", "distance_name", "yaw_name", "old_distance", "old_yaw"),
    [
        ("diff_2wd", "calib_2dx", "calib_2dyaw", 0.81, 0.82),
        ("diff_4wd", "calib_4dx", "calib_4dyaw", 0.83, 0.84),
        ("mecanum", "calib_mx", "calib_myaw", 0.85, 0.86),
    ],
)
def test_residual_scales_adjust_old_calibration_values(
    motor_mode, distance_name, yaw_name, old_distance, old_yaw
):
    result = build_driver_calibration_values(
        motor_mode,
        {
            "calib_2dx": 0.81,
            "calib_2dyaw": 0.82,
            "calib_4dx": 0.83,
            "calib_4dyaw": 0.84,
            "calib_mx": 0.85,
            "calib_myaw": 0.86,
            "wheel_dis_2wd": 165.0,
            "wheel_dis_4wd": 330.0,
        },
        yaw_scale=0.97,
        distance_scale=1.03,
    )

    expected_distance = old_distance * 1.03
    expected_yaw = old_yaw * 0.97

    assert result[distance_name] == pytest.approx(expected_distance)
    assert result[yaw_name] == pytest.approx(expected_yaw)
    assert result["uart_commands"] == [
        f"${distance_name}={expected_distance:.3f}",
        f"${yaw_name}={expected_yaw:.3f}",
    ]
