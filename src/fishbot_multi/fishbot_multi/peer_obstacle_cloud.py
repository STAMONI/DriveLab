"""把对车位姿画成一团点云，喂给 nav2 的 local_costmap，让本车主动绕开对方。

为什么需要这个节点：
    nav2 的代价地图只认传感器「看到」的东西——雷达扫到的是墙、桌子、腿，
    但另一台车在雷达里只是一圈薄薄的回波，车顶/车身经常被过滤掉，规划器
    很容易把对方当空气，两车同场时直接顶上去。这里不依赖任何视觉/雷达，
    直接把 /peers/poses 里拿到的对车位姿膨胀成一个实心圆盘点云
    （PointCloud2），nav2 的障碍层把圆盘内的格子标成障碍，DWB 规划时自然
    绕开，对方开走以后旧格子又会被雷达的 clearing 射线擦掉。

用法（每台车各跑一份，robot_id 不同）：
    ros2 run fishbot_multi peer_obstacle_cloud --ros-args -p robot_id:=robot1
配合 local_costmap 的参数项（本包 README 第 7 节）：

    voxel_layer:
      observation_sources: scan peer_points
      peer_points:
        topic: /peers/obstacle_cloud
        data_type: "PointCloud2"
        marking: True
        clearing: False
"""

import math
import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from fishbot_msgs.msg import PeerPoseArray
from fishbot_multi.pose_broadcaster import peer_qos


class PeerObstacleCloud(Node):
    """订阅多车位姿，把每辆对车画成实心圆盘点云。"""

    def __init__(self):
        super().__init__('peer_obstacle_cloud')

        # ---- 参数 ----
        self.declare_parameter('peers_topic', '/peers/poses')
        self.declare_parameter('cloud_topic', '/peers/obstacle_cloud')
        self.declare_parameter('map_frame', 'map')
        # 本车 id：别人发来的同 id 位姿要过滤掉，否则会把自己标成障碍
        self.declare_parameter('robot_id', '')
        self.declare_parameter('include_self', False)
        # 对车的等效半径（米）。按车身最大外廓取，宁大勿小：这是安全距离
        self.declare_parameter('peer_radius', 0.20)
        # 圆盘上点的间距（米）。越小越密、越费 CPU，0.05 够用
        self.declare_parameter('point_spacing', 0.05)
        # 点的高度（米）。只要落在 costmap 的 min/max_obstacle_height 之间即可
        self.declare_parameter('point_z', 0.10)
        self.declare_parameter('publish_rate', 5.0)
        # 超过这个时间没收到新位姿就认为对车离线，不再画它
        self.declare_parameter('stale_timeout', 0.5)

        self.peers_topic = str(self.get_parameter('peers_topic').value)
        self.cloud_topic = str(self.get_parameter('cloud_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.robot_id = str(self.get_parameter('robot_id').value)
        self.include_self = bool(self.get_parameter('include_self').value)
        self.peer_radius = float(self.get_parameter('peer_radius').value)
        self.point_spacing = float(self.get_parameter('point_spacing').value)
        self.point_z = float(self.get_parameter('point_z').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.stale_timeout = float(self.get_parameter('stale_timeout').value)

        if self.peer_radius <= 0.0:
            raise ValueError('peer_radius 必须大于 0')
        if self.point_spacing <= 0.0:
            raise ValueError('point_spacing 必须大于 0')
        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate 必须大于 0')
        if self.stale_timeout <= 0.0:
            raise ValueError('stale_timeout 必须大于 0')

        # ---- 状态 ----
        # robot_id -> (PeerPose, 收到时刻 ns)
        self._peers = {}
        # 圆盘点阵相对于 (0,0) 的偏移，对每辆车只需要旋转/平移一次
        self._disc = self._make_disc()
        self._last_summary_ns = 0
        self._frame_warned = set()
        self._empty_published = False

        # ---- 接口 ----
        # 与 pose_broadcaster / peer_monitor 用同一套 QoS，否则匹配不上
        self.create_subscription(
            PeerPoseArray, self.peers_topic, self.on_peers, peer_qos(10))
        self.publisher = self.create_publisher(
            PointCloud2, self.cloud_topic, peer_qos(5))
        self.timer = self.create_timer(1.0 / self.publish_rate, self.tick)

        self.get_logger().info(
            f'peer_obstacle_cloud 启动：订阅 {self.peers_topic}，'
            f'发布 {self.cloud_topic} @ {self.publish_rate:.1f} Hz，'
            f'对车半径 {self.peer_radius:.2f} m')

    # ------------------------------------------------------------------
    def on_peers(self, msg: PeerPoseArray):
        """收到任意一辆车的广播：同一 robot_id 只保留最新的一条。"""
        recv_ns = self.get_clock().now().nanoseconds
        for peer in msg.peers:
            rid = peer.robot_id
            if not rid:
                continue
            if not self.include_self and rid == self.robot_id:
                continue
            self._peers[rid] = (peer, recv_ns)

    # ------------------------------------------------------------------
    def tick(self):
        now = self.get_clock().now()
        now_ns = now.nanoseconds

        # 1) 剔除过期对车（_peers 里存的是 (PeerPose, 收到时刻) 元组）
        for rid in [r for r, (_, ns) in self._peers.items()
                    if (now_ns - ns) / 1e9 > self.stale_timeout]:
            del self._peers[rid]

        # 2) 生成点：每辆对车一个实心圆盘
        points = []
        alive = []
        for rid in sorted(self._peers):
            peer = self._peers[rid][0]
            frame = peer.header.frame_id or peer.pose.header.frame_id
            if frame and frame != self.map_frame:
                # 位姿不在 map 系里：不做 TF 变换（多车约定就是 map 系），只提示一次
                if rid not in self._frame_warned:
                    self._frame_warned.add(rid)
                    self.get_logger().warn(
                        f'{rid} 的位姿在 {frame} 系，和 map_frame={self.map_frame} 不一致，'
                        f'已跳过（多车约定两车都用同一张图做 AMCL）')
                continue
            p = peer.pose.pose.pose.position
            # 圆盘旋转对称，不需要用车头朝向做旋转；要改成车身矩形时再引入 yaw
            for dx, dy in self._disc:
                points.append((p.x + dx, p.y + dy))
            alive.append(rid)

        # 3) 发给 costmap：没有对车时发空点云，别让旧点一直挂在地图上
        cloud = self._make_cloud(points, now.to_msg())
        self.publisher.publish(cloud)

        if not alive and not self._empty_published:
            self._empty_published = True
            self.get_logger().info(
                f'当前没有在线的对车，向 {self.cloud_topic} 发空点云（地图上不会有额外障碍）')
        elif alive:
            self._empty_published = False

        # 4) 2 Hz 左右打印一次现场状态，便于现场调试
        if now_ns - self._last_summary_ns > 5e8:
            self._last_summary_ns = now_ns
            if alive:
                parts = []
                for rid in alive:
                    q = self._peers[rid][0].pose.pose.pose.position
                    parts.append(f'{rid}({q.x:.2f},{q.y:.2f})')
                self.get_logger().info(
                    f'障碍层：{len(alive)} 辆对车，{len(points)} 个点 — ' + '  '.join(parts))

    # ------------------------------------------------------------------
    def _make_disc(self):
        """生成实心圆盘的点偏移（圆心 + 若干同心圆环）。"""
        disc = [(0.0, 0.0)]
        r = self.point_spacing
        while r <= self.peer_radius + 1e-9:
            # 周长上按 point_spacing 采样，至少 6 个点
            n = max(6, int(round(2.0 * math.pi * r / self.point_spacing)))
            for k in range(n):
                a = 2.0 * math.pi * k / n
                disc.append((r * math.cos(a), r * math.sin(a)))
            r += self.point_spacing
        self.get_logger().info(f'对车圆盘点阵：{len(disc)} 个点（半径 {self.peer_radius:.2f} m）')
        return disc

    # ------------------------------------------------------------------
    def _make_cloud(self, points, stamp):
        """把 (x, y) 列表打包成只含 x/y/z 的 PointCloud2。"""
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = self.map_frame
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * len(points)
        cloud.is_dense = True
        buf = bytearray(12 * len(points))
        z = self.point_z
        for i, (x, y) in enumerate(points):
            struct.pack_into('<fff', buf, i * 12, x, y, z)
        cloud.data = bytes(buf)
        return cloud


def main(args=None):
    rclpy.init(args=args)
    node = PeerObstacleCloud()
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