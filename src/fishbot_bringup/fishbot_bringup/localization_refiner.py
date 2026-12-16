"""Request a bounded burst of AMCL scan updates after pose initialization."""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


class LocalizationRefiner(Node):
    """Refine initial localization without commanding robot motion."""

    def __init__(self):
        super().__init__('localization_refiner')
        self.limit = int(self.declare_parameter('max_updates', 20).value)
        self.duration = float(self.declare_parameter('timeout', 30.0).value)
        self.interval = float(self.declare_parameter('update_interval', 1.0).value)
        if (self.limit < 1 or not math.isfinite(self.duration) or
                not math.isfinite(self.interval) or
                self.duration <= 0 or self.interval < 0.2):
            raise ValueError('Require max_updates >= 1, timeout > 0, update_interval >= 0.2')
        self.client = self.create_client(Empty, 'request_nomotion_update')
        self.deadline = None
        self.next_update = 0.0
        self.updates = 0
        self.pending = None
        self.pending_at = 0.0
        self.scan_at = None
        self.scan_stamp = None
        self.request_scan_stamp = None
        self.seen_pose = False
        self.create_subscription(
            PoseWithCovarianceStamped, 'initialpose', self.initial_pose, 10)
        # Receive AMCL's retained pose when joining an existing localization session.
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self.amcl_pose,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, 'scan', self.scan, qos_profile_sensor_data)
        self.create_timer(0.2, self.tick)

    def arm(self):
        now = time.monotonic()
        self.deadline = now + self.duration
        self.next_update = now + self.interval
        self.updates = 0
        self.request_scan_stamp = None
        self.get_logger().info('Initial localization: requesting bounded no-motion updates')

    def initial_pose(self, msg):
        if msg.header.frame_id != 'map':
            return
        self.seen_pose = True
        self.arm()

    def amcl_pose(self, _msg):
        if not self.seen_pose:
            self.seen_pose = True
            self.arm()

    def scan(self, msg):
        self.scan_at = time.monotonic()
        self.scan_stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)

    def tick(self):
        now = time.monotonic()
        if self.pending is not None:
            if self.pending.done():
                try:
                    self.pending.result()
                except Exception as exc:
                    self.get_logger().warning(f'AMCL update request failed: {exc}')
                self.pending = None
            elif now - self.pending_at >= 2.0:
                self.client.remove_pending_request(self.pending)
                self.pending = None
            else:
                return
        if self.deadline is None:
            return
        if now >= self.deadline or self.updates >= self.limit:
            self.get_logger().info(
                f'Initial localization update burst ended ({self.updates} requests); '
                'check scan alignment before navigation')
            self.deadline = None
            return
        # Require live scans and another scan after the preceding request.
        if (now < self.next_update or self.scan_at is None or
                now - self.scan_at > 1.5 or
                self.scan_stamp == self.request_scan_stamp or
                not self.client.service_is_ready()):
            return
        self.pending = self.client.call_async(Empty.Request())
        self.pending_at = now
        self.request_scan_stamp = self.scan_stamp
        self.updates += 1
        self.next_update = now + self.interval


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationRefiner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
