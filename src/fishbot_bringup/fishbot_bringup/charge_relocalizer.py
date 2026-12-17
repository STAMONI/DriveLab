"""
Relocalize from the fixed charging dock pose.

While the robot sits in its dock the pose is known exactly, so accumulating
AMCL drift can be cleared for free: detect "charging and stationary", publish
that pose on ``/initialpose`` and let AMCL converge with a bounded burst of
``/request_nomotion_update`` calls.  No velocity is ever commanded.

The decision logic lives in :mod:`fishbot_bringup.charge_logic`; this module
only wires ROS topics, services and parameters to it.
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Empty, Trigger

from fishbot_bringup.charge_logic import ChargeRelocalizer


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ChargeRelocalizerNode(Node):
    """Publish the dock pose while charging and verify AMCL settled on it."""

    def __init__(self):
        super().__init__('charge_relocalizer')
        self.dock_x = float(self.declare_parameter('dock_x', 4.197).value)
        self.dock_y = float(self.declare_parameter('dock_y', 1.285).value)
        self.dock_yaw = math.radians(float(
            self.declare_parameter('dock_yaw_deg', -90.0).value))
        self.pose_std_xy = float(
            self.declare_parameter('pose_std_xy', 0.05).value)
        self.pose_std_yaw = float(
            self.declare_parameter('pose_std_yaw', 0.05).value)
        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)
        machine = ChargeRelocalizer(
            charge_status=int(self.declare_parameter('charge_status', 1).value),
            min_charge_seconds=float(
                self.declare_parameter('min_charge_seconds', 3.0).value),
            speed_epsilon=float(
                self.declare_parameter('speed_epsilon', 0.02).value),
            dock=(self.dock_x, self.dock_y, self.dock_yaw),
            tolerance_xy=float(
                self.declare_parameter('verify_tolerance_xy', 0.12).value),
            tolerance_yaw=math.radians(float(
                self.declare_parameter(
                    'verify_tolerance_yaw_deg', 10.0).value)),
            stable_samples=int(
                self.declare_parameter('stable_samples', 3).value),
            timeout=float(self.declare_parameter('timeout', 15.0).value),
            nomotion_interval=float(
                self.declare_parameter('nomotion_interval', 1.0).value),
            nomotion_max_updates=int(
                self.declare_parameter('nomotion_max_updates', 20).value),
            fallback_global=bool(
                self.declare_parameter('fallback_global', False).value),
            cooldown_seconds=float(
                self.declare_parameter('cooldown_seconds', 30.0).value),
            require_stationary=bool(
                self.declare_parameter('require_stationary', True).value))
        self.machine = machine
        self.pending = None
        self.pending_at = 0.0
        self.seeded = 0

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10)
        self.create_subscription(BatteryState, 'battery', self.on_battery, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        # nav2 AMCL publishes /amcl_pose RELIABLE + TRANSIENT_LOCAL.
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl_pose,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.nomotion_client = self.create_client(
            Empty, 'request_nomotion_update')
        self.global_client = self.create_client(
            Empty, 'reinitialize_global_localization')
        self.create_service(Trigger, '~/trigger', self.on_trigger)
        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            '充电重定位已就绪：dock=(%.3f, %.3f, %.1f°)，需静止=%s' % (
                self.dock_x, self.dock_y, math.degrees(self.dock_yaw),
                machine.require_stationary))

    def on_battery(self, msg):
        self.machine.on_battery(self.get_clock().now().nanoseconds / 1e9,
                                msg.power_supply_status)

    def on_odom(self, msg):
        linear = msg.twist.twist.linear
        self.machine.on_odom(
            self.get_clock().now().nanoseconds / 1e9,
            math.hypot(linear.x, linear.y))

    def on_amcl_pose(self, msg):
        p = msg.pose.pose
        self.machine.on_amcl_pose(
            self.get_clock().now().nanoseconds / 1e9,
            p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def on_trigger(self, request, response):
        del request
        accepted = self.machine.trigger(
            self.get_clock().now().nanoseconds / 1e9)
        response.success = accepted
        response.message = ('已排队重定位' if accepted
                            else '当前状态 %s 不接受手动请求' % self.machine.state)
        return response

    def publish_dock_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = self.dock_x
        msg.pose.pose.position.y = self.dock_y
        msg.pose.pose.orientation.z = math.sin(self.dock_yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.dock_yaw / 2.0)
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = self.pose_std_xy ** 2
        covariance[35] = self.pose_std_yaw ** 2
        msg.pose.covariance = covariance
        self.pose_pub.publish(msg)
        self.seeded += 1
        self.get_logger().info(
            '充电中，已在 %s 发布回充位姿 (%.3f, %.3f, %.1f°)' % (
                self.map_frame, self.dock_x, self.dock_y,
                math.degrees(self.dock_yaw)))

    def call(self, client, label):
        if self.pending is not None:
            return False
        if not client.service_is_ready():
            self.get_logger().warning('%s 服务未就绪，稍后重试' % label)
            return False
        self.pending = client.call_async(Empty.Request())
        self.pending_at = self.get_clock().now().nanoseconds / 1e9
        return True

    def settle_pending(self, now):
        if self.pending is None:
            return
        if self.pending.done():
            try:
                self.pending.result()
            except Exception as exc:  # noqa: BLE001 - service may vanish
                self.get_logger().warning(f'调用失败: {exc}')
            self.pending = None
        elif now - self.pending_at >= 2.0:
            try:
                self.nomotion_client.remove_pending_request(self.pending)
            except Exception:  # noqa: BLE001 - request may be on other client
                pass
            self.pending = None

    def tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        self.settle_pending(now)
        for event in self.machine.tick(now):
            if event == 'set_pose':
                self.publish_dock_pose()
            elif event == 'nomotion':
                if not self.call(self.nomotion_client, 'request_nomotion_update'):
                    # 服务未就绪或上一请求未返回：这一拍不算数，下一拍重试。
                    self.machine.nomotion_count = max(
                        0, self.machine.nomotion_count - 1)
                    self.machine.next_nomotion = now + self.machine.nomotion_interval
            elif event == 'global':
                self.get_logger().warning('回充位姿未收敛，触发全局重定位兜底')
                self.call(self.global_client, 'reinitialize_global_localization')
            elif event == 'converged':
                self.get_logger().info(
                    '回充重定位完成：AMCL 已收敛到回充位姿（第 %d 次）' % self.seeded)
            elif event == 'timeout':
                self.get_logger().warning(
                    '回充重定位超时：AMCL 未收敛到回充位姿，'
                    '请检查 dock_x/dock_y/dock_yaw_deg 与地图是否一致')


def main(args=None):
    rclpy.init(args=args)
    node = ChargeRelocalizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
