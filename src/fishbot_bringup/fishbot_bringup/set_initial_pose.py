"""向 AMCL 下发初始位姿（等价于 RViz 的 2D Pose Estimate）。

车道平面图是 CAD 图，机器人上电后的姿态相对地图是已知的，
用这个节点可以省掉每次启动后在 RViz 里手动点 2D Pose Estimate：

  ros2 launch fishbot_nav2 lane_map_navigation.launch.py initial_x:=0.5 initial_y:=0.5

也可以用 ros2 run 单独发一次：
  ros2 run fishbot_bringup set_initial_pose --ros-args -p x:=0.5 -p y:=0.5 -p yaw:=0.0

参数：
  x, y      : 地图坐标系下的位置（米）
  yaw       : 朝向（弧度，逆时针为正）
  z         : 高度（米），一般保持 0
  topic     : 初始位姿话题，默认 /initialpose（Nav2 AMCL 的标准输入）
  repeats   : 重复发布的次数（AMCL 尚未激活时首条可能丢失）
  interval  : 每次发布的间隔（秒）
  delay     : 启动后的等待时间（秒），等 amcl 起来再发
"""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class SetInitialPose(Node):

    def __init__(self):
        super().__init__('set_initial_pose')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('z', 0.0)
        self.declare_parameter('topic', '/initialpose')
        self.declare_parameter('repeats', 5)
        self.declare_parameter('interval', 1.0)
        self.declare_parameter('delay', 3.0)

        self._x = float(self.get_parameter('x').value)
        self._y = float(self.get_parameter('y').value)
        self._yaw = float(self.get_parameter('yaw').value)
        self._z = float(self.get_parameter('z').value)
        for name, value in (('x', self._x), ('y', self._y),
                            ('yaw', self._yaw), ('z', self._z)):
            if not math.isfinite(value):
                raise ValueError(f'{name} must be finite')

        self._repeats = max(1, int(self.get_parameter('repeats').value))
        self._sent = 0

        topic = str(self.get_parameter('topic').value)
        self._pub = self.create_publisher(
            PoseWithCovarianceStamped, topic, 10)

        interval = float(self.get_parameter('interval').value)
        delay = float(self.get_parameter('delay').value)
        # 等 amcl 进入 active 再发，第一条只是保险
        self._status_timer = self.create_timer(
            max(delay, 0.1), self._on_ready)

    def _on_ready(self):
        self._status_timer.cancel()
        self._timer = self.create_timer(
            max(float(self.get_parameter('interval').value), 0.1),
            self._publish_once)

    def _publish_once(self):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self._x
        msg.pose.pose.position.y = self._y
        msg.pose.pose.position.z = self._z
        msg.pose.pose.orientation.z = math.sin(self._yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self._yaw / 2.0)
        # 与 RViz 2D Pose Estimate 相同的协方差
        msg.pose.covariance[0] = 0.25   # x
        msg.pose.covariance[7] = 0.25   # y
        msg.pose.covariance[35] = 0.06853891945200942  # yaw
        self._pub.publish(msg)
        self._sent += 1
        self.get_logger().info(
            f'下发初始位姿 ({self._x:.3f}, {self._y:.3f}, yaw={self._yaw:.3f}) '
            f'{self._sent}/{self._repeats}')
        if self._sent >= self._repeats:
            self._timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = SetInitialPose()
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