"""测试用假车：在没有第二台实车（或只有一台 PC）时验证整条链路。

用法：
  # 模拟 robot1 停在 (1.0, 0.0) 朝 +x
  ros2 run fishbot_multi fake_peer --ros-args -p robot_id:=robot1 -p x:=1.0 -p y:=0.0
  # 模拟 robot2 停在 (2.0, 1.0) 朝 -y
  ros2 run fishbot_multi fake_peer --ros-args -p robot_id:=robot2 -p x:=2.0 -p y:=1.0 -p yaw_deg:=-90.0
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from fishbot_msgs.msg import PeerPose, PeerPoseArray
from fishbot_multi.pose_broadcaster import peer_qos


class FakePeer(Node):
    """按固定位姿冒充一辆车，往 /peers/poses 发单条 PeerPoseArray。"""

    def __init__(self):
        super().__init__('fake_peer')

        self.declare_parameter('robot_id', 'fake1')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw_deg', 0.0)
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('peers_topic', '/peers/poses')
        self.declare_parameter('map_frame', 'map')

        self.robot_id = str(self.get_parameter('robot_id').value)
        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        yaw = math.radians(float(self.get_parameter('yaw_deg').value))
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.peers_topic = str(self.get_parameter('peers_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.qz = math.sin(yaw / 2.0)
        self.qw = math.cos(yaw / 2.0)

        self.publisher = self.create_publisher(
            PeerPoseArray, self.peers_topic, peer_qos(1))
        self.timer = self.create_timer(1.0 / self.rate_hz, self.tick)
        self.get_logger().info(
            f'fake_peer [{self.robot_id}] 在 ({self.x:.2f}, {self.y:.2f}) '
            f'yaw={math.degrees(yaw):.1f}° → {self.peers_topic}')

    def tick(self):
        now = self.get_clock().now().to_msg()
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = now
        pose.header.frame_id = self.map_frame
        pose.pose.pose.position.x = self.x
        pose.pose.pose.position.y = self.y
        pose.pose.pose.orientation.z = self.qz
        pose.pose.pose.orientation.w = self.qw
        # 平面位姿只关心 x, y, yaw 三个方向，其余留个大值表示不约束
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05
        cov[35] = 0.05
        pose.pose.covariance = cov

        peer = PeerPose()
        peer.header.stamp = now
        peer.header.frame_id = self.map_frame
        peer.robot_id = self.robot_id
        peer.pose = pose
        peer.last_seen = now

        arr = PeerPoseArray()
        arr.header.stamp = now
        arr.header.frame_id = self.map_frame
        arr.peers = [peer]
        self.publisher.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = FakePeer()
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