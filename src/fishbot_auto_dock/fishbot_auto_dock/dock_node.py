"""Nav2 handoff and guarded, rear-entry charging dock controller."""

import math
from collections import deque

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .detector import Detection, VDetector, wrap


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def compose(parent, child):
    x, y, yaw = parent
    dx, dy, dyaw = child
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * dx - s * dy, y + s * dx + c * dy, wrap(yaw + dyaw)


def relative(parent, child):
    x, y, yaw = parent
    dx, dy = child[0] - x, child[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy, wrap(child[2] - yaw)


def clamp(value, limit):
    return max(-limit, min(limit, value))


def centerline_projection(dock, robot):
    """Project the robot center onto the outward ray of the V opening."""
    x, y, yaw = dock
    outward_x, outward_y = -math.cos(yaw), -math.sin(yaw)
    longitudinal = ((robot[0] - x) * outward_x +
                    (robot[1] - y) * outward_y)
    lateral = (robot[0] - x) * -outward_y + (robot[1] - y) * outward_x
    return (x + longitudinal * outward_x,
            y + longitudinal * outward_y,
            longitudinal, lateral)


class AutoDock(Node):
    def __init__(self):
        super().__init__('fishbot_auto_dock')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.detect_only = p('detect_only', True)
        self.base_frame = p('base_frame', 'base_link')
        self.odom_frame = p('odom_frame', 'odom')
        self.map_frame = p('map_frame', 'map')
        staging_configured = p('staging_configured', False)
        staging_x = p('staging_x_m', 0.0)
        staging_y = p('staging_y_m', 0.0)
        staging_yaw = p('staging_yaw_rad', 0.0)
        self.calibrated = p('calibrated', False)
        self.target_in_dock = (
            p('target_base_x_m', 0.0), p('target_base_y_m', 0.0),
            p('target_base_yaw_rad', math.pi))
        self.max_target_yaw_offset = p('max_target_yaw_offset_rad', 0.65)
        self.stable_position = p('stable_position_m', 0.025)
        self.stable_yaw = p('stable_yaw_rad', 0.12)
        self.odom_timeout = p('odom_timeout_s', 0.5)
        self.nav_timeout = p('nav_timeout_s', 120.0)
        self.dock_timeout = p('docking_timeout_s', 120.0)
        self.search_angular_speed = abs(p('search_angular_speed_rps', 0.12))
        self.search_max_rotation = abs(p('search_max_rotation_rad', 2.0 * math.pi))
        self.charge_wait = p('charge_wait_s', 10.0)
        self.charging_stable = p('charging_stable_s', 2.0)
        self.battery_timeout = p('battery_timeout_s', 2.0)
        self.charging_status = p('charging_status_value', BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        self.heading_tol = p('heading_tolerance_rad', 0.18)
        self.heading_exit_tol = p('heading_exit_tolerance_rad', 0.22)
        self.rear_heading_tol = p('rear_heading_tolerance_rad', 0.05)
        self.rear_heading_exit_tol = p('rear_heading_exit_tolerance_rad', 0.07)
        self.align_angular_gain = p('align_angular_gain', 1.2)
        self.align_max_angular = abs(p('align_max_angular_speed_rps', 0.35))
        self.min_turn_speed = abs(p('min_turn_speed_rps', 0.30))
        self.position_tol = p('final_position_tolerance_m', 0.015)
        self.lateral_tol = p('final_lateral_tolerance_m', 0.035)
        self.max_lateral = p('max_lateral_error_m', 0.06)
        self.max_centerline_shift = p('max_centerline_shift_m', 0.30)
        self.centerline_tol = p('centerline_tolerance_m', 0.03)
        self.centerline_exit_tol = p('centerline_exit_tolerance_m', 0.04)
        self.centerline_speed = p('centerline_trim_speed_mps', 0.20)
        self.centerline_scan_timeout = p('centerline_scan_timeout_s', 0.5)
        self.robot_radius = p('robot_radius_m', 0.22)
        self.centerline_clearance = p('centerline_clearance_m', 0.05)
        self.max_reverse = p('max_reverse_distance_m', 0.45)
        self.realign_distance = p('realign_distance_m', 0.20)
        self.realign_lateral_gain = p('realign_lateral_gain', 2.5)
        self.reverse_lateral_gain = p('reverse_lateral_gain', 1.5)
        self.min_reverse_speed = p('min_reverse_speed_mps', 0.035)
        self.max_linear = p('max_linear_speed_mps', 0.20)
        self.max_angular = p('max_angular_speed_rps', 0.30)
        self.detector = VDetector(
            arm=p('arm_length_m', 0.047),
            opening=p('opening_width_m', 0.081),
            roi=(p('roi_min_x_m', -0.90), p('roi_max_x_m', 0.0),
                 p('roi_abs_y_m', 0.35)),
            gap=p('cluster_gap_m', 0.025),
            line_error=p('line_error_m', 0.005),
            arm_tol=p('arm_tolerance_m', 0.012),
            opening_tol=p('opening_tolerance_m', 0.012),
            depth_tol=p('depth_tolerance_m', 0.008),
            min_arm_points=p('min_points_per_arm', 3),
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        staging_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        locked_marker_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, p('staging_topic', '/docking/staging_pose'),
                                 self.on_staging, staging_qos)
        self.create_subscription(LaserScan, p('scan_topic', '/scan'),
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(BatteryState, p('battery_topic', '/battery'),
                                 self.on_battery, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(
            UInt8, p('existing_control_mode_topic', '/fishbot_charge/control_mode'),
            self.on_existing_control_mode,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = None if self.detect_only else self.create_publisher(
            Twist, p('cmd_topic', '/cmd_vel_nav'), 10)
        self.status_pub = self.create_publisher(
            String, '/docking/status', status_qos)
        self.pose_pub = self.create_publisher(PoseStamped, '/docking/detection', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/docking/markers', 10)
        self.locked_marker_pub = self.create_publisher(
            MarkerArray, '/docking/locked_markers', locked_marker_qos)
        self.create_service(Trigger, '/docking/start', self.on_start)
        self.create_service(Trigger, '/docking/navigate_to_staging',
                            self.on_navigate_to_staging)
        self.create_service(Trigger, '/docking/cancel', self.on_cancel)
        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self.publish_locked_dock_marker)
        self.state = 'IDLE'
        self.run_id = 0
        self.goal_handle = None
        self.staging_pose = None
        if staging_configured:
            if all(math.isfinite(value) for value in (staging_x, staging_y, staging_yaw)):
                pose = PoseStamped()
                pose.header.frame_id = self.map_frame
                pose.pose.position.x = staging_x
                pose.pose.position.y = staging_y
                pose.pose.orientation.z = math.sin(staging_yaw / 2.0)
                pose.pose.orientation.w = math.cos(staging_yaw / 2.0)
                self.staging_pose = pose
            else:
                self.get_logger().error('Stored staging pose is not finite')
        self.existing_control_mode = None
        self.robot_odom = None
        self.odom_at = 0
        self.battery_at = 0
        self.charging_since = 0
        self.battery_charging = False
        self.latest_detection_at = 0
        self.pending_dock_observation = None
        self.dock_position_change_since = 0
        self.dock_position_change_distance = p('dock_position_change_distance_m', 0.06)
        self.dock_position_change_yaw = p('dock_position_change_yaw_rad', 0.25)
        self.dock_change_candidate = None
        self.dock_change_hits = deque()
        self.dock_lock_hit_count = p('dock_lock_hit_count', 3)
        self.dock_lock_window = p('dock_lock_window_s', 3.0)
        self.search_detection_hits = deque()
        self.search_rotation = 0.0
        self.search_last_yaw = None
        self.previous_detection = None
        self.dock_odom = None
        self.target_odom = None
        self.centerline_odom = None
        self.centerline_trim_origin = None
        self.nav_started_at = 0
        self.nav_feedback = None
        self.scan_points = []
        self.scan_at = 0
        self.scan_forward_covered = False
        self.centerline_status_at = 0
        self.reverse_status_at = 0
        self.started_at = 0
        self.reverse_origin = None
        self.reverse_heading = None
        self.realign_done = False
        self.align_settled_since = 0
        self.align_phase = None
        self.last_detection_log = 0
        self.display_detection_window = p('detection_smoothing_frames', 5)
        self.display_detections = deque(maxlen=max(1, self.display_detection_window))
        self.tracking_detection = None
        self.tracking_misses = 0
        self.set_state('IDLE', 'Detection only' if self.detect_only else 'Ready')

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def age(self, stamp_ns):
        return (self.now_ns() - stamp_ns) / 1e9 if stamp_ns else math.inf

    def set_state(self, state, detail=''):
        self.state = state
        message = String()
        message.data = state + (': ' + detail if detail else '')
        self.status_pub.publish(message)
        self.get_logger().info(message.data)

    def command(self, linear=0.0, angular=0.0):
        if self.cmd_pub is not None:
            msg = Twist()
            msg.linear.x = linear
            msg.angular.z = angular
            self.cmd_pub.publish(msg)

    def stop(self):
        self.command()

    def turn_speed(self, error, gain, limit):
        speed = clamp(gain * error, limit)
        if error and abs(speed) < self.min_turn_speed:
            speed = math.copysign(min(self.min_turn_speed, limit), error)
        return speed

    def cancel_nav(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def fail(self, reason):
        self.run_id += 1
        self.cancel_nav()
        self.stop()
        self.set_state('FAILED', reason)

    def on_staging(self, msg):
        q = msg.pose.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if (msg.header.frame_id != self.map_frame or
                not all(math.isfinite(v) for v in (
                    msg.pose.position.x, msg.pose.position.y, q.x, q.y, q.z, q.w)) or
                abs(norm - 1.0) > 0.05):
            self.get_logger().warn('Rejected staging pose: expected finite, normalized map pose')
            return
        self.staging_pose = msg

    def on_existing_control_mode(self, msg):
        self.existing_control_mode = int(msg.data)
        if self.existing_control_mode != 0 and self.state in (
                'NAVIGATING', 'SEARCHING', 'CENTERING',
                'CENTERLINE_TRIMMING', 'ALIGNING', 'REVERSING',
                'WAITING_FOR_CHARGE'):
            self.fail('Another charging controller took velocity control')

    def on_battery(self, msg):
        now = self.now_ns()
        self.battery_at = now
        self.battery_charging = msg.power_supply_status == self.charging_status
        if self.battery_charging:
            if not self.charging_since:
                self.charging_since = now
        else:
            self.charging_since = 0

    def charging_confirmed(self):
        return (self.age(self.battery_at) <= self.battery_timeout and
                self.charging_since != 0 and
                self.age(self.charging_since) >= self.charging_stable)

    def map_transform_ready(self):
        try:
            return self.tf_buffer.can_transform(
                self.map_frame, self.base_frame, Time(),
                timeout=Duration(seconds=0.0))
        except TransformException:
            return False

    def on_odom(self, msg):
        if msg.header.frame_id != self.odom_frame or msg.child_frame_id != 'base_footprint':
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        self.robot_odom = (p.x, p.y, yaw_from_quaternion(q))
        self.odom_at = self.now_ns()

    def on_start(self, _request, response):
        reason = None
        if self.detect_only:
            reason = 'detect_only is enabled'
        elif self.state in ('NAVIGATING', 'SEARCHING', 'CENTERING',
                            'CENTERLINE_TRIMMING', 'ALIGNING', 'REVERSING',
                            'WAITING_FOR_CHARGE'):
            reason = 'Docking is already active'
        elif not self.calibrated or not all(math.isfinite(v) for v in self.target_in_dock):
            reason = 'Final charging pose is not calibrated'
        elif (self.target_in_dock[0] >= 0 or
              abs(wrap(self.target_in_dock[2] - math.pi)) > self.max_target_yaw_offset):
            reason = 'Calibrated pose is inconsistent with rear entry'
        elif (not all(math.isfinite(value) and value > 0.0 for value in (
                self.max_centerline_shift, self.centerline_tol,
                self.centerline_speed, self.centerline_scan_timeout,
                self.robot_radius, self.rear_heading_tol)) or
              not math.isfinite(self.rear_heading_exit_tol) or
              self.rear_heading_exit_tol < self.rear_heading_tol or
              not math.isfinite(self.heading_exit_tol) or
              self.heading_exit_tol < self.heading_tol or
              not math.isfinite(self.centerline_exit_tol) or
              self.centerline_exit_tol < self.centerline_tol or
              not math.isfinite(self.centerline_clearance) or
              self.centerline_clearance < 0.0 or
              self.centerline_tol >= self.max_centerline_shift):
            reason = 'Invalid centerline alignment parameters'
        elif not math.isfinite(self.min_turn_speed) or self.min_turn_speed <= 0.0:
            reason = 'Invalid minimum turn speed'
        elif self.staging_pose is None:
            reason = 'No valid /docking/staging_pose in map'
        elif not self.map_transform_ready():
            reason = 'map to base_link TF is unavailable; check map_server, AMCL and initial pose'
        elif self.existing_control_mode not in (None, 0):
            reason = 'Another charging controller owns velocity control'
        elif self.battery_charging and self.age(self.battery_at) <= self.battery_timeout:
            reason = 'Battery already reports charging'
        elif not self.nav.server_is_ready():
            reason = 'Nav2 navigate_to_pose server is unavailable'
        if reason:
            response.success = False
            response.message = reason
            return response
        self.run_id += 1
        current_run = self.run_id
        self.goal_handle = None
        self.dock_odom = None
        self.target_odom = None
        self.centerline_odom = None
        self.centerline_trim_origin = None
        self.align_settled_since = 0
        self.align_phase = None
        self.realign_done = False
        self.reverse_origin = None
        self.reverse_heading = None
        self.reverse_status_at = 0
        self.previous_detection = None
        self.search_detection_hits.clear()
        self.dock_change_hits.clear()
        self.nav_feedback = None
        goal = NavigateToPose.Goal()
        goal.pose = self.staging_pose
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.started_at = self.now_ns()
        self.set_state('NAVIGATING')
        self.nav_started_at = self.started_at
        future = self.nav.send_goal_async(
            goal, feedback_callback=lambda msg: self.on_nav_feedback(
                msg, current_run, 'NAVIGATING'))
        future.add_done_callback(lambda f: self.on_goal_response(f, current_run, 'staging'))
        response.success = True
        response.message = 'Navigation to staging pose requested'
        return response

    def on_goal_response(self, future, run_id, phase='staging'):
        try:
            handle = future.result()
        except Exception as exc:
            if run_id == self.run_id:
                self.fail('Nav2 goal request failed: ' + str(exc))
            return
        if run_id != self.run_id:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.fail('Nav2 rejected {} goal'.format(phase))
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.on_nav_result(f, run_id, phase))

    def on_navigate_to_staging(self, _request, response):
        """Navigate to the saved staging pose without starting precision docking."""
        active_states = (
            'NAVIGATING', 'SEARCHING', 'CENTERING', 'CENTERLINE_TRIMMING',
            'ALIGNING', 'REVERSING', 'WAITING_FOR_CHARGE', 'CHARGING')
        if self.state in active_states:
            response.message = 'Docking or navigation is already active'
        elif self.staging_pose is None:
            response.message = 'No saved staging pose; save one or publish /docking/staging_pose'
        elif not self.map_transform_ready():
            response.message = 'map to base_link TF is unavailable; initialize localization'
        elif self.existing_control_mode not in (None, 0):
            response.message = 'Another charging controller owns velocity control'
        elif not self.nav.server_is_ready():
            response.message = 'Nav2 navigate_to_pose server is unavailable'
        else:
            self.run_id += 1
            run_id = self.run_id
            self.goal_handle = None
            self.nav_feedback = None
            goal = NavigateToPose.Goal()
            goal.pose = self.staging_pose
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            self.nav_started_at = self.now_ns()
            self.set_state('NAVIGATING', 'Navigation-only test to saved staging pose')
            future = self.nav.send_goal_async(
                goal, feedback_callback=lambda msg: self.on_nav_feedback(
                    msg, run_id, 'NAVIGATING'))
            future.add_done_callback(
                lambda f: self.on_goal_response(f, run_id, 'staging_only'))
            response.success = True
            response.message = 'Navigation to saved staging pose requested; docking will not start'
            return response
        response.success = False
        return response

    def on_nav_feedback(self, message, run_id, state):
        if run_id == self.run_id and self.state == state:
            self.nav_feedback = (
                message.feedback.distance_remaining,
                message.feedback.number_of_recoveries)

    def on_nav_result(self, future, run_id, phase='staging'):
        if run_id != self.run_id:
            return
        self.goal_handle = None
        try:
            result = future.result()
        except Exception as exc:
            self.fail('Nav2 result failed: ' + str(exc))
            return
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            detail = 'Nav2 did not reach {} pose (status {})'.format(
                phase, result.status)
            if self.nav_feedback is not None:
                distance, recoveries = self.nav_feedback
                detail += ', last distance {:.2f} m, recoveries {}'.format(
                    distance, recoveries)
            self.fail(detail)
            return
        self.stop()
        if phase == 'staging_only':
            self.set_state('STAGING_REACHED', 'Nav2 reached the saved staging pose')
            return
        if phase == 'centerline':
            self.centerline_trim_origin = self.robot_odom
            self.set_state('CENTERLINE_TRIMMING',
                           'Nav2 reached A vicinity; correcting robot center to line')
            return
        self.previous_detection = None
        self.latest_detection_at = 0
        self.dock_odom = None
        self.target_odom = None
        self.dock_position_change_since = 0
        self.started_at = self.now_ns()
        self.search_rotation = 0.0
        self.search_last_yaw = self.robot_odom[2] if self.robot_odom else None
        self.set_state('SEARCHING', 'Rotating slowly while collecting V detections')

    def send_centerline_goal(self):
        x, y = self.centerline_odom
        dx, dy = x - self.robot_odom[0], y - self.robot_odom[1]
        if math.hypot(dx, dy) <= self.centerline_tol:
            self.set_state('ALIGNING', 'Robot center on dock centerline')
            return
        heading = math.atan2(dy, dx)
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.odom_frame, Time(),
                timeout=Duration(seconds=0.1))
        except TransformException as exc:
            self.fail('Cannot transform centerline point to map: ' + str(exc))
            return
        translation = transform.transform.translation
        map_pose = compose(
            (translation.x, translation.y,
             yaw_from_quaternion(transform.transform.rotation)),
            (x, y, heading))
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = map_pose[0]
        goal.pose.pose.position.y = map_pose[1]
        goal.pose.pose.orientation.z = math.sin(map_pose[2] / 2)
        goal.pose.pose.orientation.w = math.cos(map_pose[2] / 2)
        self.nav_started_at = self.now_ns()
        self.nav_feedback = None
        self.set_state('CENTERING',
                       'Nav2 moving robot center toward A ({:.3f} m offset)'.format(
                           math.hypot(dx, dy)))
        run_id = self.run_id
        future = self.nav.send_goal_async(
            goal, feedback_callback=lambda msg: self.on_nav_feedback(
                msg, run_id, 'CENTERING'))
        future.add_done_callback(lambda f: self.on_goal_response(f, run_id, 'centerline'))

    def on_cancel(self, _request, response):
        self.run_id += 1
        self.cancel_nav()
        self.stop()
        self.dock_odom = None
        self.target_odom = None
        self.centerline_odom = None
        self.set_state('CANCELLED')
        response.success = True
        response.message = 'Docking cancelled; zero velocity commanded'
        return response

    def centerline_path_clear(self, distance):
        """Check the swept circular footprint along the local forward path."""
        return self.centerline_blockage(distance) is None

    def centerline_blockage(self, distance):
        """Return a specific scan/clearance failure, or None when clear."""
        if not self.scan_forward_covered:
            return 'Centerline trim scan does not cover base_link forward direction; check scan angles and TF'
        if not self.scan_points or not any(point is not None for point in self.scan_points):
            return 'Centerline trim scan has no valid returns; check laser ranges and TF'
        radius = self.robot_radius + self.centerline_clearance
        closest = None
        for point in self.scan_points:
            if point is None:
                continue
            x, y = point
            nearest_x = max(0.0, min(distance, x))
            separation = math.hypot(x - nearest_x, y)
            if separation < radius and (closest is None or separation < closest[0]):
                closest = (separation, x, y)
        if closest is None:
            return None
        separation, x, y = closest
        zone = 'current footprint' if math.hypot(x, y) < radius else 'forward trim path'
        return ('Obstacle within {}: point in base_link x={:.3f} m y={:.3f} m; '
                'path clearance {:.3f} m < {:.3f} m '
                '(robot radius {:.3f} + margin {:.3f}); checked travel {:.3f} m').format(
                    zone, x, y, separation, radius,
                    self.robot_radius, self.centerline_clearance, distance)

    def on_scan(self, msg):
        if not math.isfinite(msg.angle_increment) or msg.angle_increment == 0.0:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.02))
        except TransformException as exc:
            if self.age(self.last_detection_log) > 5:
                self.get_logger().warn('Scan TF unavailable: ' + str(exc))
                self.last_detection_log = self.now_ns()
            return
        t = transform.transform.translation
        yaw = yaw_from_quaternion(transform.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        self.scan_forward_covered = any(
            abs(wrap(yaw + msg.angle_min + index * msg.angle_increment)) < 0.15
            for index in range(len(msg.ranges)))
        points = []
        for distance in msg.ranges:
            index = len(points)
            if not math.isfinite(distance) or distance < msg.range_min or distance > msg.range_max:
                points.append(None)
                continue
            angle = msg.angle_min + index * msg.angle_increment
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            transformed = (t.x + c*x - s*y, t.y + s*x + c*y)
            points.append(transformed if all(map(math.isfinite, transformed)) else None)
        self.scan_points = points
        self.scan_at = self.now_ns()
        detection = self.detector.detect(
            points, (t.x, t.y), previous=self.tracking_detection)
        if detection is None:
            self.tracking_misses += 1
            if self.tracking_misses >= 5:
                self.display_detections.clear()
                self.tracking_detection = None
            self.previous_detection = None
            return
        self.tracking_misses = 0
        self.tracking_detection = detection
        display_detection = self.smooth_display_detection(detection)
        self.publish_detection(display_detection, msg.header.stamp, t.z)
        if self.state not in ('SEARCHING', 'ALIGNING', 'REVERSING'):
            return
        self.process_pending_dock_observation()
        if self.state not in ('SEARCHING', 'ALIGNING', 'REVERSING'):
            return
        self.pending_dock_observation = (
            detection, msg.header.stamp, self.state, self.now_ns())
        self.process_pending_dock_observation()

    def process_pending_dock_observation(self):
        if self.pending_dock_observation is None:
            return
        detection, stamp, state, received_at = self.pending_dock_observation
        if self.state != state or self.age(received_at) > self.odom_timeout:
            self.pending_dock_observation = None
            return
        # A detection belongs to the scan timestamp, not the latest /odom
        # callback. Mixing those times makes a stationary dock appear to move
        # while the robot turns or reverses. Never fall back to current odom.
        scan_time = Time.from_msg(stamp)
        if scan_time.nanoseconds == 0:
            self.pending_dock_observation = None
            return  # TF interprets zero as "latest", not a historical sample.
        try:
            odom_transform = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, scan_time,
                timeout=Duration(seconds=0.0))
        except TransformException as exc:
            if self.age(self.last_detection_log) > 5:
                self.get_logger().warn(
                    'Dock observation waiting for odom TF at scan time: ' + str(exc))
                self.last_detection_log = self.now_ns()
            # Retry from tick once the TF subscription has received newer data.
            return
        self.pending_dock_observation = None
        odom_t = odom_transform.transform.translation
        observed = compose(
            (odom_t.x, odom_t.y,
             yaw_from_quaternion(odom_transform.transform.rotation)),
            (detection.x, detection.y, detection.yaw))
        now = self.now_ns()
        if self.state == 'SEARCHING':
            cutoff = now - int(self.dock_lock_window * 1e9)
            while self.search_detection_hits and self.search_detection_hits[0][0] < cutoff:
                self.search_detection_hits.popleft()
            if not self.search_detection_hits:
                if self.age(self.odom_at) <= self.odom_timeout and self.robot_odom is not None:
                    self.search_detection_hits.append((
                        now, observed))
            else:
                reference = self.search_detection_hits[-1][1]
                if self.age(self.odom_at) > self.odom_timeout or self.robot_odom is None:
                    self.previous_detection = detection
                    self.latest_detection_at = now
                    return
                if (math.hypot(observed[0] - reference[0], observed[1] - reference[1]) <= self.stable_position and
                        abs(wrap(observed[2] - reference[2])) <= self.stable_yaw):
                    self.search_detection_hits.append((now, observed))
                else:
                    self.search_detection_hits.clear()
                    self.search_detection_hits.append((now, observed))
            self.previous_detection = detection
            self.latest_detection_at = now
            return
        if self.state not in ('ALIGNING', 'REVERSING') or self.dock_odom is None:
            return
        # Relock only after three consistent detections arrive within 3 s.
        if self.age(self.odom_at) > self.odom_timeout or self.robot_odom is None:
            return
        locked_delta = math.hypot(observed[0] - self.dock_odom[0],
                                  observed[1] - self.dock_odom[1])
        locked_yaw_delta = abs(wrap(observed[2] - self.dock_odom[2]))
        if (locked_delta > self.dock_position_change_distance or
                locked_yaw_delta > self.dock_position_change_yaw):
            cutoff = now - int(self.dock_lock_window * 1e9)
            while self.dock_change_hits and self.dock_change_hits[0][0] < cutoff:
                self.dock_change_hits.popleft()
            candidate_matches = (not self.dock_change_hits or
                (math.hypot(observed[0] - self.dock_change_hits[-1][1][0],
                            observed[1] - self.dock_change_hits[-1][1][1]) <= self.stable_position and
                 abs(wrap(observed[2] - self.dock_change_hits[-1][1][2])) <= self.stable_yaw))
            if not candidate_matches:
                self.dock_change_hits.clear()
                self.dock_change_hits.append((now, observed))
                self.dock_change_candidate = observed
                self.dock_position_change_since = now
            else:
                self.dock_change_hits.append((now, observed))
                self.dock_change_candidate = observed
            if len(self.dock_change_hits) >= self.dock_lock_hit_count:
                samples = [pose for _, pose in self.dock_change_hits]
                if self.state == 'REVERSING':
                    # Do not move the reference underneath an active reverse
                    # maneuver. A moved dock and a bad fit both require a stop
                    # and a fresh approach rather than steering at a new pose.
                    delta_x, delta_y, _ = relative(self.dock_odom, observed)
                    self.fail('Dock pose changed during reverse '
                              '(position delta {:.3f} m; yaw delta {:.3f} rad); '
                              'locked target retained; limits {:.3f} m / {:.3f} rad; '
                              'scan age {:.3f} s; '
                              'dock-frame delta x={:.3f} m y={:.3f} m; '
                              'detected base pose x={:.3f} m y={:.3f} m yaw={:.3f} rad; '
                              'fit RMS {:.4f} m'.format(
                                  locked_delta, locked_yaw_delta,
                                  self.dock_position_change_distance,
                                  self.dock_position_change_yaw,
                                  (now - scan_time.nanoseconds) / 1e9,
                                  delta_x, delta_y,
                                  detection.x, detection.y, detection.yaw,
                                  detection.rms))
                    return
                self.dock_odom = (
                    sum(pose[0] for pose in samples) / len(samples),
                    sum(pose[1] for pose in samples) / len(samples),
                    wrap(math.atan2(sum(math.sin(pose[2]) for pose in samples),
                                    sum(math.cos(pose[2]) for pose in samples))))
                self.target_odom = compose(self.dock_odom, self.target_in_dock)
                if self.state == 'ALIGNING' and self.centerline_odom is not None:
                    point_x, point_y, forward, lateral = centerline_projection(
                        self.dock_odom, self.robot_odom)
                    if forward <= 0.0 or abs(lateral) > self.max_centerline_shift:
                        self.fail('Updated dock centerline is outside guarded approach')
                        return
                    self.centerline_odom = (point_x, point_y)
                    self.align_settled_since = 0
                    self.align_phase = None
                    if abs(lateral) > self.centerline_exit_tol:
                        self.centerline_trim_origin = self.robot_odom
                        self.set_state('CENTERLINE_TRIMMING',
                                       'Updated dock pose; recentering '
                                       '(line error {:.3f} m)'.format(lateral))
                self.dock_change_candidate = None
                self.dock_position_change_since = 0
                self.dock_change_hits.clear()
                self.publish_locked_dock_marker()
                self.get_logger().warn('Dock pose updated after 3 consistent detections')
        else:
            self.dock_change_candidate = None
            self.dock_position_change_since = 0
            self.dock_change_hits.clear()
        self.latest_detection_at = now

    def publish_locked_dock_marker(self):
        if self.dock_odom is None:
            return
        dock_x, dock_y, dock_yaw = self.dock_odom
        c, s = math.cos(dock_yaw), math.sin(dock_yaw)

        def to_odom(point):
            return (dock_x + c * point[0] - s * point[1],
                    dock_y + s * point[0] + c * point[1])

        marker = Marker()
        marker.header.frame_id = self.odom_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'locked_recess'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.012
        marker.color.g = 1.0
        marker.color.a = 1.0
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0
        # Dock-frame +x points into the recess, so its vertex is at +depth.
        apex_local = (math.sqrt(max(0.0, self.detector.arm ** 2 -
                                    (self.detector.opening / 2) ** 2)), 0.0)
        half_width = self.detector.opening / 2
        for local in ((0.0, half_width), apex_local, (0.0, -half_width)):
            x, y = to_odom(local)
            point = Point()
            point.x, point.y, point.z = x, y, 0.0
            marker.points.append(point)
        array = MarkerArray()
        array.markers.append(marker)
        self.locked_marker_pub.publish(array)

    def smooth_display_detection(self, detection):
        """Reduce per-scan fit jitter for RViz and calibration consumers.

        Motion control below continues to use the current raw scan detection, so
        this visualization/calibration filter adds no steering delay.
        """
        self.display_detections.append(detection)
        samples = tuple(self.display_detections)

        def median_point(name):
            points = [getattr(sample, name) for sample in samples]
            return tuple(float(value) for value in np.median(points, axis=0))

        # Unwrap angles around the newest fit before taking the median, so the
        # -pi/+pi boundary does not create a false mean near zero.
        reference_yaw = detection.yaw
        yaws = [reference_yaw + wrap(sample.yaw - reference_yaw)
                for sample in samples]
        return Detection(
            x=float(np.median([sample.x for sample in samples])),
            y=float(np.median([sample.y for sample in samples])),
            yaw=wrap(float(np.median(yaws))),
            apex=median_point('apex'),
            left=median_point('left'),
            right=median_point('right'),
            rms=float(np.median([sample.rms for sample in samples])),
        )

    def publish_detection(self, detection, stamp, scan_plane_z):
        pose = PoseStamped()
        pose.header.frame_id = self.base_frame
        pose.header.stamp = stamp
        pose.pose.position.x = detection.x
        pose.pose.position.y = detection.y
        pose.pose.position.z = scan_plane_z
        pose.pose.orientation.z = math.sin(detection.yaw / 2)
        pose.pose.orientation.w = math.cos(detection.yaw / 2)
        self.pose_pub.publish(pose)
        marker = Marker()
        marker.header = pose.header
        marker.ns = 'recess'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.007
        marker.color.g = 1.0
        marker.color.a = 1.0
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 500000000
        for x, y in (detection.left, detection.apex, detection.right):
            point = Point()
            point.x, point.y, point.z = x, y, scan_plane_z
            marker.points.append(point)
        markers = MarkerArray()
        markers.markers.append(marker)
        self.marker_pub.publish(markers)

    def tick(self):
        self.process_pending_dock_observation()
        if self.state in ('NAVIGATING', 'CENTERING'):
            if self.age(self.nav_started_at) > self.nav_timeout:
                self.fail('Nav2 {} timeout'.format(
                    'staging' if self.state == 'NAVIGATING' else 'centerline'))
            return
        if self.state not in ('SEARCHING', 'CENTERLINE_TRIMMING',
                              'ALIGNING', 'REVERSING', 'WAITING_FOR_CHARGE'):
            return
        if self.age(self.started_at) > self.dock_timeout:
            self.fail('Precision docking timeout')
            return
        if self.state == 'WAITING_FOR_CHARGE':
            self.stop()
            if self.charging_confirmed():
                self.set_state('CHARGING', 'Battery charging status stable')
            elif self.age(self.wait_started_at) > self.charge_wait:
                self.fail('No charging feedback at final position')
            return
        if self.age(self.odom_at) > self.odom_timeout or self.robot_odom is None:
            self.fail('Odometry unavailable or stale')
            return
        if self.state == 'SEARCHING':
            if self.search_last_yaw is None:
                self.search_last_yaw = self.robot_odom[2]
            else:
                self.search_rotation += abs(wrap(self.robot_odom[2] - self.search_last_yaw))
                self.search_last_yaw = self.robot_odom[2]
            now = self.now_ns()
            cutoff = now - int(self.dock_lock_window * 1e9)
            while self.search_detection_hits and self.search_detection_hits[0][0] < cutoff:
                self.search_detection_hits.popleft()
            if len(self.search_detection_hits) < self.dock_lock_hit_count:
                if self.search_rotation >= self.search_max_rotation:
                    self.fail('Dock not detected after bounded rotation search')
                else:
                    self.command(0.0, self.search_angular_speed)
                return
            self.stop()
            detections = [d for _, d in self.search_detection_hits]
            local_pose = (
                sum(d[0] for d in detections) / len(detections),
                sum(d[1] for d in detections) / len(detections),
                wrap(math.atan2(sum(math.sin(d[2]) for d in detections),
                                sum(math.cos(d[2]) for d in detections))))
            self.dock_odom = local_pose
            self.target_odom = compose(self.dock_odom, self.target_in_dock)
            self.dock_change_candidate = None
            self.dock_position_change_since = 0
            self.publish_locked_dock_marker()
            point_x, point_y, longitudinal, lateral = centerline_projection(
                self.dock_odom, self.robot_odom)
            if longitudinal <= 0.0:
                self.fail('Robot center projects inside the dock; '
                          'centerline approach is unsafe ({:.3f} m)'.format(longitudinal))
                return
            if abs(lateral) > self.max_centerline_shift:
                self.fail('Centerline shift {:.3f} m exceeds {:.3f} m limit'.format(
                    abs(lateral), self.max_centerline_shift))
                return
            self.centerline_odom = (point_x, point_y)
            self.send_centerline_goal()
            return
        if self.state == 'CENTERLINE_TRIMMING':
            if self.centerline_odom is None:
                self.fail('Centerline target is unavailable')
                return
            if self.age(self.scan_at) > self.centerline_scan_timeout:
                self.fail('Centerline trim laser scan is unavailable or stale')
                return
            point_x, point_y, longitudinal, lateral = centerline_projection(
                self.dock_odom, self.robot_odom)
            if longitudinal <= 0.0:
                self.fail('Robot crossed dock opening during centerline trim')
                return
            remaining_x = self.centerline_odom[0] - self.robot_odom[0]
            remaining_y = self.centerline_odom[1] - self.robot_odom[1]
            remaining = math.hypot(remaining_x, remaining_y)
            if remaining <= self.centerline_tol and abs(lateral) <= self.centerline_tol:
                self.stop()
                self.align_settled_since = 0
                self.align_phase = None
                self.set_state('ALIGNING',
                               'Robot center at A (line error {:.3f} m); turning rear to dock'.format(
                                   lateral))
                return
            if self.centerline_trim_origin is None:
                self.centerline_trim_origin = self.robot_odom
            moved = math.hypot(
                self.robot_odom[0] - self.centerline_trim_origin[0],
                self.robot_odom[1] - self.centerline_trim_origin[1])
            if moved > self.max_centerline_shift + self.centerline_tol:
                self.fail('Centerline trim travel {:.3f} m exceeded limit'.format(moved))
                return
            desired_yaw = math.atan2(remaining_y, remaining_x)
            yaw_error = wrap(desired_yaw - self.robot_odom[2])
            # An in-place turn sweeps only the circular footprint. Checking
            # a forward translation here can reject an obstacle in the old
            # heading even though the robot will turn away from it first.
            turning = abs(yaw_error) > self.heading_tol
            blockage = self.centerline_blockage(0.0 if turning else remaining)
            if blockage is not None:
                self.fail(blockage)
                return
            if turning:
                angular = self.turn_speed(yaw_error, 0.7, self.max_angular)
                self.command(0.0, angular)
            else:
                # Move at the configured cruise speed, tapering only near A
                # so the robot can settle inside the centerline tolerance.
                speed = min(self.centerline_speed,
                            max(self.min_reverse_speed, remaining * 2.0))
                self.command(speed, clamp(0.7 * yaw_error, self.max_angular))
            if self.age(self.centerline_status_at) >= 1.0:
                self.centerline_status_at = self.now_ns()
                self.set_state('CENTERLINE_TRIMMING',
                               'B to A remaining {:.3f} m; line error {:.3f} m; '
                               'yaw error {:.3f} rad'.format(
                                   remaining, lateral, yaw_error))
            return
        dx, dy, dyaw = relative(self.robot_odom, self.target_odom)
        if self.state == 'ALIGNING':
            approach_yaw = wrap(self.dock_odom[2] + math.pi - self.robot_odom[2])
            heading_limit = (self.rear_heading_exit_tol
                             if self.align_phase == 'HEADING_SETTLED'
                             else self.rear_heading_tol)
            if abs(approach_yaw) <= heading_limit:
                if self.align_phase != 'HEADING_SETTLED':
                    self.stop()
                    self.align_phase = 'HEADING_SETTLED'
                    self.align_settled_since = self.now_ns()
                    self.set_state('ALIGNING',
                                   'Rear faces dock; settling (yaw error {:.3f} rad)'.format(
                                       approach_yaw))
                    return
                if self.age(self.align_settled_since) < 0.4:
                    return
                _, _, longitudinal, lateral = centerline_projection(
                    self.dock_odom, self.robot_odom)
                if longitudinal <= 0.0:
                    self.fail('Robot center is inside dock opening before reverse')
                    return
                if abs(lateral) > self.centerline_exit_tol or math.hypot(
                        self.robot_odom[0] - self.centerline_odom[0],
                        self.robot_odom[1] - self.centerline_odom[1]) > self.centerline_exit_tol:
                    self.centerline_trim_origin = self.robot_odom
                    self.set_state('CENTERLINE_TRIMMING',
                                   'Center moved off A during rear alignment '
                                   '(line error {:.3f} m)'.format(lateral))
                    return
                target_x, target_y, _ = relative(self.dock_odom, self.target_odom)
                robot_x, robot_y, _ = relative(self.dock_odom, self.robot_odom)
                reverse_distance = target_x - robot_x
                if reverse_distance < -self.position_tol or reverse_distance > self.max_reverse:
                    self.fail('Reverse entry distance {:.3f} m outside 0–{:.3f} m'.format(
                        reverse_distance, self.max_reverse))
                    return
                if abs(target_y - robot_y) > self.max_lateral:
                    self.fail('Reverse entry lateral error {:.3f} m exceeds {:.3f} m'.format(
                        target_y - robot_y, self.max_lateral))
                    return
                self.reverse_origin = self.robot_odom
                self.reverse_heading = self.robot_odom[2]
                self.reverse_status_at = 0
                # Scope precision timeout to the final maneuver; Nav2 staging
                # and centerline navigation have their own timeout.
                self.started_at = self.now_ns()
                self.align_settled_since = 0
                self.align_phase = None
                self.set_state('REVERSING',
                               'Centered at A; reversing {:.3f} m toward dock'.format(
                                   reverse_distance))
            else:
                self.align_settled_since = 0
                if self.align_phase != 'HEADING':
                    self.set_state('ALIGNING',
                                   'Turning rear toward dock (yaw error {:.3f} rad)'.format(
                                       approach_yaw))
                self.align_phase = 'HEADING'
                # Proportional turn with a deadband near target limits
                # overshoot and prevents persistent one-way rotation.
                angular = self.turn_speed(
                    approach_yaw, self.align_angular_gain, self.align_max_angular)
                self.command(0.0, angular)
            return
        if self.state == 'REVERSING':
            if self.dock_odom is None:
                self.fail('Locked dock pose unavailable during reverse')
                return
            # Guard in the same dock frame as the ALIGNING entry check.
            # Robot-frame dy includes longitudinal distance projected by yaw
            # error, so it must not be used as physical lateral drift here.
            _, target_y, _ = relative(self.dock_odom, self.target_odom)
            _, robot_y, _ = relative(self.dock_odom, self.robot_odom)
            lateral_error = target_y - robot_y
            traveled = math.hypot(self.robot_odom[0] - self.reverse_origin[0],
                                  self.robot_odom[1] - self.reverse_origin[1])
            if abs(lateral_error) > self.max_lateral:
                self.fail('Lateral error exceeded during reverse '
                          '({:.3f} m in dock frame; limit {:.3f} m; '
                          'travelled {:.3f} m; remaining {:.3f} m; '
                          'heading hold error {:.3f} rad)'.format(
                              lateral_error, self.max_lateral, traveled, abs(dx),
                              wrap(self.reverse_heading - self.robot_odom[2])))
                return
            if self.charging_confirmed() and abs(dx) <= self.position_tol and abs(dy) <= self.lateral_tol:
                self.stop()
                self.set_state('CHARGING', 'Battery charging status stable')
                return
            if abs(dx) <= self.position_tol and abs(dy) <= self.lateral_tol:
                self.stop()
                self.wait_started_at = self.now_ns()
                self.set_state('WAITING_FOR_CHARGE')
                return
            # Pause at 20 cm from the target, correct heading and lateral
            # position, then resume the final reverse approach.
            if not self.realign_done and abs(dx) <= self.realign_distance:
                if abs(dyaw) > self.heading_tol:
                    angular = self.turn_speed(dyaw, 0.7, self.max_angular)
                    self.command(0.0, angular)
                    return
                if abs(dy) > 0.01:
                    # A differential-drive base cannot translate sideways.
                    # While reversing, steer opposite to target-relative dy:
                    # positive dy needs a negative yaw command.
                    lateral_speed = min(self.max_linear,
                                        max(self.min_reverse_speed, abs(dy) * 2.5))
                    angular = clamp(-self.realign_lateral_gain * dy,
                                    self.max_angular)
                    self.command(-lateral_speed, angular)
                    return
                self.stop()
                self.realign_done = True
                self.reverse_heading = self.robot_odom[2]
            if dx >= 0:
                self.fail('Dock target passed during reverse '
                          '(longitudinal error {:.3f} m)'.format(dx))
                return
            if traveled >= self.max_reverse:
                self.fail('Maximum reverse travel reached '
                          '({:.3f} m; limit {:.3f} m, remaining {:.3f} m)'.format(
                              traveled, self.max_reverse, abs(dx)))
                return
            # Keep reverse speed above the drivetrain dead zone. Use the
            # heading fixed at the end of ALIGNING to avoid steering toward
            # noisy per-scan dock fits while backing up.
            speed = min(self.max_linear, max(self.min_reverse_speed, 0.20))
            reverse_yaw_error = wrap(self.reverse_heading - self.robot_odom[2])
            # Rear entry faces opposite dock x. Positive yaw during reverse
            # moves toward positive dock y, so steer with dock-frame error.
            # Robot-frame dy in the near-target trim uses the opposite sign.
            angular = clamp(0.8 * reverse_yaw_error +
                            self.reverse_lateral_gain * lateral_error,
                            self.max_angular)
            self.command(-speed, angular)
            if self.age(self.reverse_status_at) >= 1.0:
                self.reverse_status_at = self.now_ns()
                self.set_state('REVERSING',
                               'Remaining {:.3f} m; dock lateral error {:.3f} m; '
                               'travelled {:.3f} m; heading hold error {:.3f} rad; '
                               'angular command {:.3f} rad/s'.format(
                                   abs(dx), lateral_error, traveled,
                                   reverse_yaw_error, angular))


def main(args=None):
    rclpy.init(args=args)
    node = AutoDock()
    try:
        rclpy.spin(node)
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
