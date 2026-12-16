"""Run the package's offline checks without requiring pytest."""

from pathlib import Path
from tempfile import TemporaryDirectory

from test_detector import (
    test_correct_v_and_noise,
    test_flat_wall_is_not_concave_v,
    test_missing_arm_and_wrong_size,
    test_off_center_recess_with_separate_wall_cluster,
)
from test_calibrate import (
    test_inverse_pose_and_wrap_mean,
    test_unstable_calibration_rejected,
    test_writes_only_calibration_values,
)
from test_state_machine import (
    test_cancel_active_nav_goal_and_locked_target_without_live_detection,
    test_persistent_dock_pose_relocks_after_three_seconds_of_change,
    test_navigation_handoff_reverse_charge_and_cancel,
    test_aligning_rotates_to_dock_axis_then_enters_reverse,
    test_centerline_projection_both_sides_and_rotated_dock,
    test_centerline_nav_trim_turn_then_reverse,
    test_centerline_trim_commands_forward_on_both_sides,
    test_centerline_rejects_inside_ray_and_excessive_shift,
    test_centerline_trim_stops_for_stale_scan_and_obstacle,
    test_centerline_trim_turn_checks_footprint_before_forward_path,
    test_centerline_nav_failure_stops,
    test_reverse_lateral_limit_stops,
    test_rear_alignment_rejects_ten_degree_error,
    test_reverse_guard_uses_dock_frame_despite_robot_yaw,
    test_reverse_guard_stops_before_near_target_correction,
    test_reverse_steering_reduces_dock_lateral_error_on_both_sides,
    test_reverse_stops_without_relocking_when_dock_detection_moves,
    test_dock_observations_use_scan_time_transform_and_skip_missing_tf,
    test_start_rejects_uncalibrated_pose,
    test_start_accepts_physically_charging_calibration,
    test_existing_controller_mode_blocks_start,
    test_start_rejects_missing_map_transform,
)


for check in (
    test_correct_v_and_noise,
    test_missing_arm_and_wrong_size,
    test_flat_wall_is_not_concave_v,
    test_off_center_recess_with_separate_wall_cluster,
    test_navigation_handoff_reverse_charge_and_cancel,
    test_aligning_rotates_to_dock_axis_then_enters_reverse,
    test_centerline_projection_both_sides_and_rotated_dock,
    test_centerline_nav_trim_turn_then_reverse,
    test_centerline_trim_commands_forward_on_both_sides,
    test_centerline_rejects_inside_ray_and_excessive_shift,
    test_centerline_trim_stops_for_stale_scan_and_obstacle,
    test_centerline_trim_turn_checks_footprint_before_forward_path,
    test_centerline_nav_failure_stops,
    test_reverse_lateral_limit_stops,
    test_rear_alignment_rejects_ten_degree_error,
    test_reverse_guard_uses_dock_frame_despite_robot_yaw,
    test_reverse_guard_stops_before_near_target_correction,
    test_reverse_steering_reduces_dock_lateral_error_on_both_sides,
    test_reverse_stops_without_relocking_when_dock_detection_moves,
    test_dock_observations_use_scan_time_transform_and_skip_missing_tf,
    test_start_rejects_uncalibrated_pose,
    test_start_accepts_physically_charging_calibration,
    test_existing_controller_mode_blocks_start,
    test_start_rejects_missing_map_transform,
    test_cancel_active_nav_goal_and_locked_target_without_live_detection,
    test_persistent_dock_pose_relocks_after_three_seconds_of_change,
    test_inverse_pose_and_wrap_mean,
    test_unstable_calibration_rejected,
):
    check()
    print('PASS', check.__name__)

with TemporaryDirectory() as directory:
    test_writes_only_calibration_values(Path(directory))
    print('PASS test_writes_only_calibration_values')
