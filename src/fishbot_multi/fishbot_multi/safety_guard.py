"""安全闸：导航/遥控输出的速度，经这里过滤后才允许到车。

两层保护，任一触发就发零速（覆盖原速度）：
  1) 雷达前方扇区出现近距离障碍物 -> STOP_OBSTACLE
  2) 红绿灯识别为 RED           -> STOP_RED_LIGHT
  3) 红绿灯识别为 YELLOW        -> SLOW_YELLOW_LIGHT（默认减速到 0，等绿灯再走）

数据流：
    nav2 controller / teleop  --/cmd_vel-->  safety_guard  --/cmd_vel_filtered-->  base_driver

base_driver 的 cmd_vel 需要 remap 到 /cmd_vel_filtered：
    ros2 launch fishbot_driver base_laser.launch.py cmd_vel_topic:=/cmd_vel_filtered
或用 fishbot_multi/launch/safety.launch.py 一键起。
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import Twist


class SafetyGuard(Node):
    """把危险速度拦在 base_driver 之前。"""

    def __init__(self):
        super().__init__('safety_guard')

        # ---- 话题 ----
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_in_topic', '/cmd_vel')
        self.declare_parameter('cmd_out_topic', '/cmd_vel_filtered')
        self.declare_parameter('light_topic', '/traffic_light')
        self.declare_parameter('state_topic', '/safety_state')

        # ---- 障碍物判定 ----
        self.declare_parameter('front_half_angle_deg', 40.0)  # 正前方 ±40°
        self.declare_parameter('block_distance', 0.45)        # 米
        self.declare_parameter('min_obstacle_points', 3)
        self.declare_parameter('obstacle_hold_sec', 0.4)      # 触发后保持时间

        # ---- 红绿灯 ----
        self.declare_parameter('stop_on_red', True)
        self.declare_parameter('red_states', ['RED', 'red', 'STOP'])
        # 黄灯：按“减速、等绿灯”处理。yellow_speed_scale=0 即停车等待，
        # 想“减速不停”就设成 0.3 之类。
        self.declare_parameter('stop_on_yellow', True)
        self.declare_parameter('yellow_states', ['YELLOW', 'yellow'])
        self.declare_parameter('yellow_speed_scale', 0.0)

        # ---- 输出 ----
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.5)  # 上游超过这个时间没发速度就发零

        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.cmd_in_topic = str(self.get_parameter('cmd_in_topic').value)
        self.cmd_out_topic = str(self.get_parameter('cmd_out_topic').value)
        self.light_topic = str(self.get_parameter('light_topic').value)
        self.state_topic = str(self.get_parameter('state_topic').value)

        self.front_half_angle = math.radians(
            float(self.get_parameter('front_half_angle_deg').value))
        self.block_distance = float(self.get_parameter('block_distance').value)
        self.min_points = int(self.get_parameter('min_obstacle_points').value)
        self.obstacle_hold = float(self.get_parameter('obstacle_hold_sec').value)

        self.stop_on_red = bool(self.get_parameter('stop_on_red').value)
        self.red_states = {str(s).upper()
                           for s in self.get_parameter('red_states').value}
        self.stop_on_yellow = bool(self.get_parameter('stop_on_yellow').value)
        self.yellow_states = {str(s).upper()
                              for s in self.get_parameter('yellow_states').value}
        self.yellow_scale = float(self.get_parameter('yellow_speed_scale').value)
        self.yellow_scale = max(0.0, min(1.0, self.yellow_scale))

        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate 必须大于 0')

        # ---- 状态 ----
        self._last_cmd = Twist()
        self._last_cmd_ns = 0
        self._obstacle_seen_ns = 0
        self._light = 'UNKNOWN'

        self._cmd_pub = self.create_publisher(Twist, self.cmd_out_topic, 10)
        self._state_pub = self.create_publisher(String, self.state_topic, 10)

        self.create_subscription(
            Twist, self.cmd_in_topic, self._on_cmd, 10)
        self.create_subscription(
            LaserScan, self.scan_topic, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            String, self.light_topic, self._on_light, 10)

        period = 1.0 / self.publish_rate
        self.create_timer(period, self._publish)
        self._prev_reason = ''

        self.get_logger().info(
            f'safety_guard: {self.cmd_in_topic} -> {self.cmd_out_topic}, '
            f'front ±{math.degrees(self.front_half_angle):.0f}° '
            f'< {self.block_distance:.2f} m, red={self.stop_on_red}, '
            f'yellow stop={self.stop_on_yellow} (scale={self.yellow_scale:.2f})')

    # ------------------------------------------------------------------ 输入
    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    def _on_cmd(self, msg: Twist):
        self._last_cmd = msg
        self._last_cmd_ns = self._now_ns()

    def _on_light(self, msg: String):
        self._light = str(msg.data).strip().upper()

    def _on_scan(self, msg: LaserScan):
        half = self.front_half_angle
        n = len(msg.ranges)
        hits = 0
        for i in range(n):
            r = msg.ranges[i]
            if not math.isfinite(r):
                continue
            if r <= msg.range_min or r >= msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            # 归一化到 [-pi, pi]，兼容 angle_min 不在 -pi 起的驱动
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(angle) <= half and r < self.block_distance:
                hits += 1
                if hits >= self.min_points:
                    self._obstacle_seen_ns = self._now_ns()
                    return

    # ------------------------------------------------------------------ 输出
    def _blocked_reason(self):
        now = self._now_ns()
        if self._obstacle_seen_ns and \
                (now - self._obstacle_seen_ns) < self.obstacle_hold * 1e9:
            return 'STOP_OBSTACLE'
        if self.stop_on_red and self._light in self.red_states:
            return 'STOP_RED_LIGHT'
        if self.stop_on_yellow and self._light in self.yellow_states:
            return 'SLOW_YELLOW_LIGHT'
        return 'CLEAR'

    def _publish(self):
        reason = self._blocked_reason()
        age = (self._now_ns() - self._last_cmd_ns) * 1e-9
        fresh = bool(self._last_cmd_ns) and age < self.cmd_timeout
        if reason == 'CLEAR':
            out = self._last_cmd if fresh else Twist()
        elif reason == 'SLOW_YELLOW_LIGHT' and fresh:
            # 黄灯：减速（scale=0 时即为零速），等绿灯恢复
            out = Twist()
            out.linear.x = self._last_cmd.linear.x * self.yellow_scale
            out.linear.y = self._last_cmd.linear.y * self.yellow_scale
            out.angular.z = self._last_cmd.angular.z * self.yellow_scale
        else:
            out = Twist()

        self._cmd_pub.publish(out)
        self._state_pub.publish(String(data=reason))

        if reason != self._prev_reason:
            if reason == 'CLEAR':
                self.get_logger().info('safety: CLEAR，恢复通行')
            elif reason == 'SLOW_YELLOW_LIGHT':
                self.get_logger().warn(
                    f'safety: 黄灯，减速到 {self.yellow_scale:.2f}，等绿灯')
            else:
                self.get_logger().warn(f'safety: {reason}，已强制零速')
            self._prev_reason = reason


def main(args=None):
    rclpy.init(args=args)
    node = SafetyGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()