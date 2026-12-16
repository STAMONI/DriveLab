"""Small integration checks without a Nav2 server or a moving robot."""

from concurrent.futures import Future
import math
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
import rclpy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import UInt8
from std_srvs.srv import Trigger
from rclpy.time import Time
from tf2_ros import TransformException

from fishbot_auto_dock.detector import Detection
from fishbot_auto_dock.dock_node import AutoDock
from fishbot_auto_dock.dock_node import centerline_projection, compose, relative


class FakeGoal:
    accepted = True

    def __init__(self):
        self.result = Future()
        self.cancelled = False

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancelled = True
        return Future()


class FakeNav:
    def __init__(self):
        self.goal = FakeGoal()
        self.last_goal = None

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.last_goal = goal
        self.goal = FakeGoal()
        future = Future()
        future.set_result(self.goal)
        return future


def test_navigation_handoff_reverse_charge_and_cancel():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.calibrated = True
        node.target_in_dock = (-0.10, 0.0, 3.141592653589793)
        node.nav = FakeNav()
        node.map_transform_ready = lambda: True
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        staging = PoseStamped()
        staging.header.frame_id = 'map'
        staging.pose.orientation.w = 1.0
        node.on_staging(staging)
        response = node.on_start(Trigger.Request(), Trigger.Response())
        assert response.success
        assert node.state == 'NAVIGATING'
        assert not commands  # No direct velocity until Nav2 completes.
        node.nav.goal.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        assert node.state == 'SEARCHING'
        node.robot_odom = (0.0, 0.0, 0.0)
        node.odom_at = node.now_ns()
        node.latest_detection_at = node.now_ns()
        node.previous_detection = Detection(-0.40, 0.0, 3.141592653589793,
                                            (-0.42, 0.0), (-0.40, 0.04),
                                            (-0.40, -0.04), 0.001)
        node.search_detection_hits.extend(
            (node.now_ns() - int(age * 1e9),
             (-0.40, 0.0, math.pi))
            for age in (0.4, 0.2, 0.0))
        node.previous_detection = Detection(-0.40, 0.0, 3.141592653589793,
                                            (-0.42, 0.0), (-0.40, 0.04),
                                            (-0.40, -0.04), 0.001)
        node.tick()
        assert node.state == 'ALIGNING'
        node.tick()
        node.align_settled_since = node.now_ns() - int(0.5e9)
        node.tick()
        assert node.state == 'REVERSING'
        node.tick()
        assert commands[-1][0] < 0
        node.robot_odom = (-0.30, 0.0, 0.0)
        node.odom_at = node.now_ns()
        node.latest_detection_at = node.now_ns()
        node.tick()
        assert node.state == 'WAITING_FOR_CHARGE'
        battery = BatteryState()
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        node.on_battery(battery)
        node.tick()
        assert node.state == 'WAITING_FOR_CHARGE'
        node.charging_since = node.now_ns() - int(3e9)
        node.tick()
        assert node.state == 'CHARGING'
        node.on_cancel(Trigger.Request(), Trigger.Response())
        assert node.state == 'CANCELLED'
        assert commands[-1] == (0.0, 0.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_aligning_rotates_to_dock_axis_then_enters_reverse():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.state = 'ALIGNING'
        node.started_at = node.now_ns()
        node.dock_odom = (0.0, 0.0, 0.0)
        node.target_odom = (-0.10, 0.0, 2.725126881)
        node.centerline_odom = (-0.45, 0.0)
        node.target_in_dock = (-0.10, 0.0, 2.725126881)
        node.robot_odom = (-0.45, 0.0, math.pi - 0.8)
        node.odom_at = node.now_ns()
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))

        node.tick()
        assert node.state == 'ALIGNING'
        assert commands[-1][0] == 0.0
        assert commands[-1][1] > 0.0  # Target yaw minus current yaw is positive.

        node.robot_odom = (-0.45, 0.0, math.pi)
        node.odom_at = node.now_ns()
        node.tick()  # Enter stable heading/position phase.
        node.align_settled_since = node.now_ns() - int(0.5e9)
        node.tick()
        assert node.state == 'REVERSING'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_centerline_projection_both_sides_and_rotated_dock():
    for y in (-0.13, 0.13):
        x_a, y_a, forward, lateral = centerline_projection((0.0, 0.0, 0.0),
                                                             (-0.35, y, 0.0))
        assert abs(x_a + 0.35) < 1e-9
        assert abs(y_a) < 1e-9
        assert abs(forward - 0.35) < 1e-9
        assert abs(lateral + y) < 1e-9
    x_a, y_a, forward, lateral = centerline_projection(
        (1.0, 2.0, math.pi / 2), (1.13, 1.65, 0.0))
    assert abs(x_a - 1.0) < 1e-9
    assert abs(y_a - 1.65) < 1e-9
    assert abs(forward - 0.35) < 1e-9
    assert abs(lateral - 0.13) < 1e-9


def test_centerline_trim_commands_forward_on_both_sides():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.state = 'CENTERLINE_TRIMMING'
        node.started_at = node.now_ns()
        node.dock_odom = (0.0, 0.0, 0.0)
        node.centerline_odom = (-0.45, 0.0)
        node.scan_points = [(1.0, 1.0)]
        node.scan_at = node.now_ns()
        node.scan_forward_covered = True
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        for y, yaw in ((0.13, -math.pi / 2), (-0.13, math.pi / 2)):
            node.robot_odom = (-0.45, y, yaw)
            node.odom_at = node.now_ns()
            node.centerline_trim_origin = node.robot_odom
            node.tick()
            assert node.state == 'CENTERLINE_TRIMMING'
            assert commands[-1][0] > 0.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_centerline_nav_trim_turn_then_reverse():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.nav = FakeNav()
        node.state = 'SEARCHING'
        node.started_at = node.now_ns()
        node.robot_odom = (-0.35, 0.13, 0.0)
        node.odom_at = node.now_ns()
        node.target_in_dock = (-0.10, 0.0, math.pi)
        node.search_detection_hits.extend(
            (node.now_ns(), (0.0, 0.0, 0.0)) for _ in range(node.dock_lock_hit_count))
        node.tf_buffer.lookup_transform = lambda *_args, **_kwargs: SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))

        node.tick()
        assert node.state == 'CENTERING'
        assert abs(node.nav.last_goal.pose.pose.position.x + 0.35) < 1e-9
        assert abs(node.nav.last_goal.pose.pose.position.y) < 1e-9
        node.nav.goal.result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        assert node.state == 'CENTERLINE_TRIMMING'
        node.robot_odom = (-0.35, 0.02, math.pi)
        node.odom_at = node.now_ns()
        node.scan_points = [(1.0, 1.0)]
        node.scan_at = node.now_ns()
        node.scan_forward_covered = True
        node.tick()
        assert node.state == 'ALIGNING'
        node.tick()
        node.align_settled_since = node.now_ns() - int(0.5e9)
        node.tick()
        assert node.state == 'REVERSING'
        node.tick()
        assert commands[-1][0] < 0.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_centerline_rejects_inside_ray_and_excessive_shift():
    rclpy.init()
    node = AutoDock()
    try:
        node.started_at = node.now_ns()
        node.target_in_dock = (-0.10, 0.0, math.pi)
        node.odom_at = node.now_ns()
        messages = []
        original_state = node.set_state
        node.set_state = lambda state, detail='': (messages.append((state, detail)),
                                                    original_state(state, detail))
        for robot, expected in (((0.10, 0.0, 0.0), 'inside the dock'),
                                ((-0.35, 0.31, 0.0), 'exceeds')):
            node.state = 'SEARCHING'
            node.robot_odom = robot
            node.search_detection_hits.clear()
            node.search_detection_hits.extend(
                (node.now_ns(), (0.0, 0.0, 0.0))
                for _ in range(node.dock_lock_hit_count))
            node.tick()
            assert node.state == 'FAILED'
            assert expected in messages[-1][1]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_centerline_trim_stops_for_stale_scan_and_obstacle():
    rclpy.init()
    node = AutoDock()
    try:
        node.dock_odom = (0.0, 0.0, 0.0)
        node.centerline_odom = (-0.35, 0.0)
        node.robot_odom = (-0.35, 0.13, -math.pi / 2)
        node.odom_at = node.now_ns()
        node.started_at = node.now_ns()
        node.state = 'CENTERLINE_TRIMMING'
        node.tick()
        assert node.state == 'FAILED'
        node.state = 'CENTERLINE_TRIMMING'
        node.scan_at = node.now_ns()
        node.scan_points = [(0.18, 0.0)]
        node.scan_forward_covered = True
        node.tick()
        assert node.state == 'FAILED'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_centerline_trim_turn_checks_footprint_before_forward_path():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.dock_odom = (0.0, 0.0, 0.0)
        node.centerline_odom = (-0.35, 0.0)
        node.robot_odom = (-0.35, 0.13, 0.0)
        node.odom_at = node.now_ns()
        node.started_at = node.now_ns()
        node.scan_at = node.now_ns()
        node.scan_forward_covered = True
        node.state = 'CENTERLINE_TRIMMING'
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        # Obstacle ahead in the old heading, outside the rotating footprint.
        node.scan_points = [(0.35, 0.0)]
        assert not node.centerline_path_clear(0.13)
        node.tick()
        assert node.state == 'CENTERLINE_TRIMMING'
        assert commands[-1][0] == 0.0 and commands[-1][1] < 0.0
        # After turning, that same physical point is to the side.
        node.robot_odom = (-0.35, 0.13, -math.pi / 2)
        node.scan_points = [(0.0, 0.35)]
        node.tick()
        assert commands[-1][0] > 0.0
        # A real obstacle along the new forward path must still stop motion.
        node.scan_points = [(0.35, 0.0)]
        node.tick()
        assert node.state == 'FAILED'
        assert commands[-1] == (0.0, 0.0)
        # A nearby point must also prevent an in-place turn.
        node.state = 'CENTERLINE_TRIMMING'
        node.robot_odom = (-0.35, 0.13, 0.0)
        node.scan_points = [(-0.18, 0.0)]
        node.tick()
        assert node.state == 'FAILED'
        assert commands[-1] == (0.0, 0.0)
        assert 'current footprint' in node.centerline_blockage(0.0)
        assert 'x=-0.180' in node.centerline_blockage(0.0)
        node.scan_points = [None]
        assert 'no valid returns' in node.centerline_blockage(0.0)
        node.scan_forward_covered = False
        assert 'does not cover' in node.centerline_blockage(0.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_centerline_nav_failure_stops():
    rclpy.init()
    node = AutoDock()
    try:
        node.state = 'CENTERING'
        node.started_at = node.now_ns()
        node.run_id = 1
        node.nav = FakeNav()
        node.goal_handle = node.nav.goal
        future = Future()
        future.set_result(SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
        node.on_nav_result(future, 1, 'centerline')
        assert node.state == 'FAILED'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_lateral_limit_stops():
    rclpy.init()
    node = AutoDock()
    try:
        node.state = 'REVERSING'
        node.started_at = node.now_ns()
        node.robot_odom = (0.0, 0.0, 0.0)
        node.odom_at = node.now_ns()
        node.target_odom = (-0.20, 0.10, 0.0)
        node.dock_odom = (-0.30, 0.0, math.pi)
        node.reverse_origin = node.robot_odom
        node.reverse_heading = 0.0
        node.realign_done = True
        node.tick()
        assert node.state == 'FAILED'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_start_rejects_uncalibrated_pose():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.nav = FakeNav()
        node.map_transform_ready = lambda: True
        staging = PoseStamped()
        staging.header.frame_id = 'map'
        staging.pose.orientation.w = 1.0
        node.on_staging(staging)
        response = node.on_start(Trigger.Request(), Trigger.Response())
        assert not response.success
        assert 'calibrated' in response.message
        assert node.state == 'IDLE'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_cancel_active_nav_goal_and_locked_target_without_live_detection():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.calibrated = True
        node.target_in_dock = (-0.10, 0.0, 3.141592653589793)
        node.nav = FakeNav()
        node.map_transform_ready = lambda: True
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        staging = PoseStamped()
        staging.header.frame_id = 'map'
        staging.pose.orientation.w = 1.0
        node.on_staging(staging)
        assert node.on_start(Trigger.Request(), Trigger.Response()).success
        node.on_cancel(Trigger.Request(), Trigger.Response())
        assert node.nav.goal.cancelled
        assert node.state == 'CANCELLED'
        assert commands[-1] == (0.0, 0.0)
        # Once a dock pose is locked, intermittent laser detections do not
        # interrupt odometry-based alignment and reverse control.
        node.state = 'REVERSING'
        node.robot_odom = (0.0, 0.0, 0.0)
        node.odom_at = node.now_ns()
        node.started_at = node.now_ns()
        node.reverse_origin = node.robot_odom
        node.reverse_heading = 0.0
        node.target_odom = (-0.20, 0.0, 0.0)
        node.dock_odom = (-0.30, 0.0, math.pi)
        node.latest_detection_at = node.now_ns() - int(2e9)
        node.tick()
        assert node.state == 'REVERSING'
        assert commands[-1][0] < 0.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_persistent_dock_pose_relocks_after_three_seconds_of_change():
    rclpy.init()
    node = AutoDock()
    try:
        node.state = 'ALIGNING'
        node.dock_odom = (1.0, 2.0, 0.0)
        node.target_in_dock = (-0.10, 0.0, 3.141592653589793)
        node.target_odom = compose(node.dock_odom, node.target_in_dock)
        node.robot_odom = (0.0, 0.0, 0.0)
        node.odom_at = node.now_ns()
        node.dock_change_hits.extend((node.now_ns() - int(age * 1e9), (1.2, 2.0, 0.0))
                                     for age in (1.0, 0.5))
        detection = Detection(1.2, 2.0, 0.0, (1.2, 2.0), (1.2, 2.04),
                              (1.2, 1.96), 0.001)
        node.detector.detect = lambda *_args, **_kwargs: detection
        scan = SimpleNamespace(
            header=SimpleNamespace(frame_id='base_link', stamp=node.get_clock().now().to_msg()),
            ranges=[], range_min=0.0, range_max=10.0, angle_min=0.0,
            angle_increment=0.01)
        node.tf_buffer.lookup_transform = lambda *_args, **_kwargs: SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
        node.on_scan(scan)
        assert node.dock_odom == (1.2, 2.0, 0.0)
        assert node.dock_position_change_since == 0
        assert node.target_odom == compose(node.dock_odom, node.target_in_dock)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_stops_without_relocking_when_dock_detection_moves():
    rclpy.init()
    node = AutoDock()
    try:
        node.state = 'REVERSING'
        node.dock_odom = (1.0, 2.0, 0.0)
        node.target_odom = compose(node.dock_odom, node.target_in_dock)
        original_target = node.target_odom
        node.robot_odom = (0.0, 0.0, 0.0)
        node.odom_at = node.now_ns()
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        messages = []
        original_set_state = node.set_state
        node.set_state = lambda state, detail='': (
            messages.append(detail), original_set_state(state, detail))
        detection = Detection(1.2, 2.0, 0.0, (1.2, 2.0), (1.2, 2.04),
                              (1.2, 1.96), 0.001)
        node.detector.detect = lambda *_args, **_kwargs: detection
        scan = SimpleNamespace(
            header=SimpleNamespace(frame_id='base_link', stamp=node.get_clock().now().to_msg()),
            ranges=[], range_min=0.0, range_max=10.0, angle_min=0.0,
            angle_increment=0.01)
        node.tf_buffer.lookup_transform = lambda *_args, **_kwargs: SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
        for index in range(node.dock_lock_hit_count):
            node.on_scan(scan)
            if index < node.dock_lock_hit_count - 1:
                assert node.state == 'REVERSING'
        assert node.state == 'FAILED'
        assert commands[-1] == (0.0, 0.0)
        assert node.dock_odom == (1.0, 2.0, 0.0)
        assert node.target_odom == original_target
        assert 'Dock pose changed during reverse' in messages[-1]
        assert 'dock-frame delta x=0.200 m y=0.000 m' in messages[-1]
        assert 'fit RMS 0.0010 m' in messages[-1]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_dock_observations_use_scan_time_transform_and_skip_missing_tf():
    rclpy.init()
    node = AutoDock()
    try:
        dock = (1.0, 2.0, 0.0)
        scan_robot = (0.4, 0.2, 0.3)
        local = relative(scan_robot, dock)
        detection = Detection(*local, (0.0, 0.0), (0.0, 0.0),
                              (0.0, 0.0), 0.001)
        node.detector.detect = lambda *_args, **_kwargs: detection
        stamp = Time(nanoseconds=node.now_ns() - int(0.3e9)).to_msg()
        scan = SimpleNamespace(
            header=SimpleNamespace(frame_id='laser_link', stamp=stamp),
            ranges=[], range_min=0.0, range_max=10.0, angle_min=0.0,
            angle_increment=0.01)

        def transform(pose):
            return SimpleNamespace(transform=SimpleNamespace(
                translation=SimpleNamespace(x=pose[0], y=pose[1], z=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0,
                                         z=math.sin(pose[2] / 2),
                                         w=math.cos(pose[2] / 2))))

        missing_tf = False

        def lookup(target, source, time, **_kwargs):
            if target == node.odom_frame:
                assert source == node.base_frame
                assert time.nanoseconds == Time.from_msg(stamp).nanoseconds
                if missing_tf:
                    raise TransformException('Historical transform missing')
                return transform(scan_robot)
            return transform((0.0, 0.0, 0.0))

        node.tf_buffer.lookup_transform = lookup
        # The current robot has translated and turned since the scan.
        node.robot_odom = (0.9, 0.2, 0.8)
        node.odom_at = node.now_ns()
        node.state = 'SEARCHING'
        node.on_scan(scan)
        observed = node.search_detection_hits[-1][1]
        assert all(abs(a - b) < 1e-9 for a, b in zip(observed, dock))

        node.state = 'REVERSING'
        node.dock_odom = dock
        node.target_odom = compose(dock, node.target_in_dock)
        for _ in range(node.dock_lock_hit_count):
            node.on_scan(scan)
        assert node.state == 'REVERSING'
        assert not node.dock_change_hits

        # Missing historical TF must not fall back to the latest robot pose.
        missing_tf = True
        for _ in range(node.dock_lock_hit_count):
            node.on_scan(scan)
        assert node.state == 'REVERSING'
        assert not node.dock_change_hits
        node.state = 'SEARCHING'
        node.search_detection_hits.clear()
        node.on_scan(scan)
        assert not node.search_detection_hits
        assert node.pending_dock_observation is not None
        missing_tf = False
        node.process_pending_dock_observation()
        assert len(node.search_detection_hits) == 1
        assert node.pending_dock_observation is None
        node.process_pending_dock_observation()
        assert len(node.search_detection_hits) == 1  # A retry cannot count twice.

        missing_tf = True
        node.on_scan(scan)
        detection, pending_stamp, state, _ = node.pending_dock_observation
        node.pending_dock_observation = (
            detection, pending_stamp, state,
            node.now_ns() - int((node.odom_timeout + 0.1) * 1e9))
        missing_tf = False
        node.process_pending_dock_observation()
        assert node.pending_dock_observation is None
        assert len(node.search_detection_hits) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_start_accepts_physically_charging_calibration():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.calibrated = True
        node.target_in_dock = (-0.124947, -0.033746, 2.713954436)
        node.nav = FakeNav()
        node.map_transform_ready = lambda: True
        staging = PoseStamped()
        staging.header.frame_id = 'map'
        staging.pose.orientation.w = 1.0
        node.on_staging(staging)
        response = node.on_start(Trigger.Request(), Trigger.Response())
        assert response.success
        assert node.state == 'NAVIGATING'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_existing_controller_mode_blocks_start():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.calibrated = True
        node.target_in_dock = (-0.124947, -0.033746, 2.713954436)
        node.nav = FakeNav()
        node.map_transform_ready = lambda: True
        staging = PoseStamped()
        staging.header.frame_id = 'map'
        staging.pose.orientation.w = 1.0
        node.on_staging(staging)
        other_mode = UInt8()
        other_mode.data = 1
        node.on_existing_control_mode(other_mode)
        response = node.on_start(Trigger.Request(), Trigger.Response())
        assert not response.success
        assert 'owns velocity' in response.message
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_start_rejects_missing_map_transform():
    rclpy.init()
    node = AutoDock()
    try:
        node.detect_only = False
        node.calibrated = True
        node.target_in_dock = (-0.124947, -0.033746, 2.713954436)
        node.nav = FakeNav()
        node.map_transform_ready = lambda: False
        staging = PoseStamped()
        staging.header.frame_id = 'map'
        staging.pose.orientation.w = 1.0
        node.on_staging(staging)
        response = node.on_start(Trigger.Request(), Trigger.Response())
        assert not response.success
        assert 'map to base_link' in response.message
        assert node.state == 'IDLE'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_rear_alignment_rejects_ten_degree_error():
    rclpy.init()
    node = AutoDock()
    try:
        node.state = 'ALIGNING'
        node.started_at = node.now_ns()
        node.dock_odom = (0.0, 0.0, 0.0)
        node.target_odom = (-0.099634, -0.033914, 2.725126881)
        node.centerline_odom = (-0.323634, 0.0)
        node.robot_odom = (-0.323634, 0.019, math.pi + 0.179)
        node.odom_at = node.now_ns()
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        node.tick()
        assert node.state == 'ALIGNING'
        assert node.align_phase == 'HEADING'
        assert commands[-1][0] == 0.0
        assert commands[-1][1] < 0.0
        # Settling hysteresis must not accept the previous 10-degree error.
        node.align_phase = 'HEADING_SETTLED'
        node.align_settled_since = node.now_ns() - int(0.5e9)
        node.tick()
        assert node.state == 'ALIGNING'
        assert node.align_phase == 'HEADING'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_guard_uses_dock_frame_despite_robot_yaw():
    rclpy.init()
    node = AutoDock()
    try:
        node.state = 'REVERSING'
        node.max_lateral = 0.08
        node.realign_done = True
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        for dock_yaw in (0.0, 0.8):
            for yaw_error in (0.0, 0.179):
                node.dock_odom = (1.0, 2.0, dock_yaw)
                node.target_odom = compose(node.dock_odom, (-0.099634, -0.033914, math.pi))
                node.robot_odom = compose(node.dock_odom, (-0.323634, 0.019, math.pi + yaw_error))
                node.reverse_origin = node.robot_odom
                node.reverse_heading = node.robot_odom[2]
                node.odom_at = node.now_ns()
                node.started_at = node.now_ns()
                if yaw_error:
                    assert abs(relative(node.robot_odom, node.target_odom)[1]) > 0.08
                node.tick()
                assert node.state == 'REVERSING'
                assert commands[-1][0] < 0.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_steering_reduces_dock_lateral_error_on_both_sides():
    rclpy.init()
    node = AutoDock()
    try:
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        for dock_yaw in (0.0, 0.8, -2.0):
            for offset in (-0.027, 0.027):
                node.state = 'REVERSING'
                node.started_at = node.now_ns()
                node.dock_odom = (1.0, 2.0, dock_yaw)
                node.target_odom = compose(node.dock_odom, (-0.10, 0.0, math.pi))
                node.robot_odom = compose(node.dock_odom, (-0.35, offset, math.pi))
                node.reverse_origin = node.robot_odom
                node.reverse_heading = node.robot_odom[2]
                node.realign_done = False
                node.odom_at = node.now_ns()
                node.tick()
                assert node.state == 'REVERSING'
                linear, angular = commands[-1]
                assert linear < 0.0
                # Integrate the commanded differential-drive arc, then check
                # physical displacement in dock coordinates, not just a sign.
                x, y, yaw = node.robot_odom
                dt = 0.2
                moved = (x + linear / angular * (math.sin(yaw + angular * dt) - math.sin(yaw)),
                         y - linear / angular * (math.cos(yaw + angular * dt) - math.cos(yaw)),
                         yaw + angular * dt)
                assert abs(relative(node.dock_odom, moved)[1]) < abs(offset)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_reverse_guard_stops_before_near_target_correction():
    rclpy.init()
    node = AutoDock()
    try:
        node.state = 'REVERSING'
        node.started_at = node.now_ns()
        node.dock_odom = (0.0, 0.0, 0.0)
        node.target_odom = (-0.10, -0.034, math.pi - 0.4)
        node.robot_odom = (-0.25, 0.055, math.pi)
        node.odom_at = node.now_ns()
        node.reverse_origin = node.robot_odom
        node.reverse_heading = math.pi
        node.max_lateral = 0.08
        node.realign_done = False
        commands = []
        node.command = lambda linear=0.0, angular=0.0: commands.append((linear, angular))
        node.tick()
        assert node.state == 'FAILED'
        assert commands == [(0.0, 0.0)]
    finally:
        node.destroy_node()
        rclpy.shutdown()
