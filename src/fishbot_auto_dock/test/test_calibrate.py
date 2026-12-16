import math

from fishbot_auto_dock.calibrate import base_in_dock, summarize, write_config


def test_inverse_pose_and_wrap_mean():
    pose = base_in_dock(-0.40, 0.01, math.pi)
    assert abs(pose[0] + 0.40) < 1e-9
    assert abs(pose[1] - 0.01) < 1e-9
    result = summarize([
        (-0.40, 0.01, math.pi - 0.01),
        (-0.401, 0.011, -math.pi + 0.01),
        (-0.399, 0.009, math.pi),
    ])
    assert abs(result[0] + 0.40) < 1e-9
    assert abs(abs(result[2]) - math.pi) < 0.02


def test_unstable_calibration_rejected():
    try:
        summarize([(-0.4, 0, math.pi), (-0.3, 0, math.pi)])
    except ValueError:
        pass
    else:
        raise AssertionError('unstable samples accepted')


def test_writes_only_calibration_values(tmp_path):
    path = tmp_path / 'dock.yaml'
    path.write_text('node:\n  ros__parameters:\n    calibrated: false\n'
                    '    target_base_x_m: 0.0 # note\n'
                    '    target_base_y_m: 0.0\n'
                    '    target_base_yaw_rad: 3.14\n'
                    '    max_linear_speed_mps: 0.05\n')
    write_config(str(path), (-0.4, 0.01, math.pi))
    result = path.read_text()
    assert 'calibrated: true' in result
    assert 'target_base_x_m: -0.400000 # note' in result
    assert 'target_base_y_m: 0.010000' in result
    assert 'max_linear_speed_mps: 0.05' in result
