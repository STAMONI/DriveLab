#!/usr/bin/env python3
"""坡道守护：/imu 俯仰角 → 压 nav2 限速；坡上给动力不走则报“卡住”。

为什么不用「坡道地标」写死：坡道是立体的，实际坡度只有 IMU 知道；按角度限速
既不依赖地图，也不怕坡道位置改。nav2 的 ``SpeedLimit`` 是按供应商取最小值的，
所以这里只发百分比，不覆盖别的限速（比如让行/施工区）。

订阅：``/imu``、``/odom``、``/cmd_vel``
发布：``/speed_limit``（nav2_msgs/SpeedLimit，supplier=slope_guard）、``/slope/status``
"""

import math

import rclpy
from nav2_msgs.msg import SpeedLimit
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from .slope_logic import StallDetector, quat_to_pitch_deg, scale_to_percentage, speed_scale


class SlopeGuard(Node):

    def __init__(self):
        super().__init__('slope_guard')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('speed_limit_topic', '/speed_limit')
        self.declare_parameter('status_topic', '/slope/status')
        self.declare_parameter('pitch_offset_deg', 0.0)   # IMU 装歪了用它校零
        self.declare_parameter('pitch_smoothing', 0.2)    # 低通系数，0~1，越大越跟手
        self.declare_parameter('start_deg', 5.0)          # 超过这个坡度开始限速
        self.declare_parameter('full_deg', 15.0)          # 到这个坡度限到最低
        self.declare_parameter('min_scale', 0.4)          # 最低速度比例
        self.declare_parameter('stall_pitch_deg', 8.0)
        self.declare_parameter('stall_cmd_speed', 0.05)
        self.declare_parameter('stall_odom_speed', 0.02)
        self.declare_parameter('stall_hold_sec', 1.5)
        self.declare_parameter('publish_rate', 2.0)
        # Humble 的 nav2 没有 speed limit filter，/speed_limit 只对 Jazzy+ 生效；
        # 想让限速真正作用在 Humble 上，就打开这个“速度闸门”模式：
        #   input=/cmd_vel_filtered（或 /cmd_vel）→ output=/cmd_vel_slope
        # 然后把 base_driver 的 cmd_vel_topic 指到 output。
        self.declare_parameter('input_cmd_topic', '')
        self.declare_parameter('output_cmd_topic', '/cmd_vel_slope')

        self._offset = float(self.get_parameter('pitch_offset_deg').value)
        self._alpha = float(self.get_parameter('pitch_smoothing').value)
        self._start = float(self.get_parameter('start_deg').value)
        self._full = float(self.get_parameter('full_deg').value)
        self._min_scale = float(self.get_parameter('min_scale').value)

        self._pitch = 0.0
        self._cmd_speed = 0.0
        self._odom_speed = 0.0
        self._last_pct = None
        self._last_state = ''
        self._stall = StallDetector(
            pitch_deg=float(self.get_parameter('stall_pitch_deg').value),
            min_cmd=float(self.get_parameter('stall_cmd_speed').value),
            max_odom=float(self.get_parameter('stall_odom_speed').value),
            hold=float(self.get_parameter('stall_hold_sec').value))

        self.create_subscription(Imu, str(self.get_parameter('imu_topic').value),
                                 self._on_imu, 10)
        self.create_subscription(Odometry,
                                 str(self.get_parameter('odom_topic').value),
                                 self._on_odom, 10)
        self.create_subscription(Twist,
                                 str(self.get_parameter('cmd_vel_topic').value),
                                 self._on_cmd, 10)

        self._scale = 1.0
        self._vel_in = str(self.get_parameter('input_cmd_topic').value)
        if self._vel_in:
            self._vel_out_pub = self.create_publisher(
                Twist, str(self.get_parameter('output_cmd_topic').value), 10)
            self.create_subscription(Twist, self._vel_in, self._on_vel, 10)
            self.get_logger().info(
                f'速度闸门：{self._vel_in} → '
                f'{self.get_parameter("output_cmd_topic").value}（坡上限速会乘上去）')

        self._limit_pub = self.create_publisher(
            SpeedLimit, str(self.get_parameter('speed_limit_topic').value), 10)
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter('status_topic').value), 10)
        rate = float(self.get_parameter('publish_rate').value)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'slope_guard 就绪：{self._start:.0f}° 起限速，{self._full:.0f}° 限到 '
            f'{self._min_scale * 100:.0f}%，零偏 {self._offset:+.1f}°')

    # ------------------------------------------------------------------

    def _on_imu(self, msg):
        raw = quat_to_pitch_deg(msg.orientation.x, msg.orientation.y,
                                msg.orientation.z, msg.orientation.w)
        raw -= self._offset
        self._pitch = self._alpha * raw + (1.0 - self._alpha) * self._pitch

    def _on_odom(self, msg):
        v = msg.twist.twist.linear
        self._odom_speed = math.hypot(v.x, v.y)

    def _on_cmd(self, msg):
        self._cmd_speed = msg.linear.x

    def _on_vel(self, msg):
        out = Twist()
        out.linear.x = msg.linear.x * self._scale
        out.linear.y = msg.linear.y * self._scale
        out.angular.z = msg.angular.z * self._scale
        self._vel_out_pub.publish(out)

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        scale = speed_scale(self._pitch, self._start, self._full, self._min_scale)
        self._scale = scale
        stalled = self._stall.update(now, self._cmd_speed, self._odom_speed, self._pitch)

        if stalled:
            self.get_logger().error(
                f'坡上给动力不走（pitch {self._pitch:.1f}°，指令 '
                f'{self._cmd_speed:.2f} m/s，实际 {self._odom_speed:.2f} m/s）——'
                '动力不足/打滑/卡住，请人工确认')
            state = f'STALL {self._pitch:+.1f}°'
        elif abs(self._pitch) >= self._start:
            state = (f'{"上坡" if self._pitch > 0 else "下坡"} '
                     f'{abs(self._pitch):.1f}°')
        else:
            state = f'平路 {self._pitch:+.1f}°'

        limit = SpeedLimit()
        limit.header.stamp = self.get_clock().now().to_msg()
        # Humble 的字段是 bool percentage + float64 speed_limit（0 表示不限速）
        limit.percentage = True
        limit.speed_limit = float(scale_to_percentage(scale))
        self._limit_pub.publish(limit)

        text = f'{state} 限速 {limit.speed_limit:.0f}%'
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        if text != self._last_state:
            self.get_logger().info(text)
            self._last_state = text


def main(args=None):
    rclpy.init(args=args)
    node = SlopeGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()