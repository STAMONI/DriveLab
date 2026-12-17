"""聚合多车共享话题 /peers/poses，发布 RViz 能直接看的位姿集合。

每辆车各自往 /peers/poses 发「自己那一条」，本节点按 robot_id 聚合、去重、
剔除过期条目，再发成 PoseArray（RViz 的 PoseArray 显示插件直接可用），
同时为每辆车单独发一份 /peers/<id>/pose 给需要单独订阅的程序用。
"""

import re

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from fishbot_msgs.msg import PeerPoseArray
from fishbot_multi.pose_broadcaster import peer_qos


class PeerMonitor(Node):
    """多车位姿聚合器。"""

    def __init__(self):
        super().__init__('peer_monitor')

        # ---- 参数 ----
        self.declare_parameter('peers_topic', '/peers/poses')
        self.declare_parameter('viz_topic', '/peers/poses_viz')
        self.declare_parameter('per_peer_topic_prefix', '/peers')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('stale_timeout', 0.5)
        self.declare_parameter('publish_rate', 10.0)
        # 约定应有的对车 id（逗号分隔），只用于日志提醒「谁没上线」，留空则不做检查
        self.declare_parameter('expected_ids', '')
        # 自己也算一辆车时置 true，可视化里会看到自己；置 false 则过滤掉 robot_id
        self.declare_parameter('robot_id', '')
        self.declare_parameter('include_self', True)

        self.peers_topic = str(self.get_parameter('peers_topic').value)
        self.viz_topic = str(self.get_parameter('viz_topic').value)
        self.per_peer_prefix = str(self.get_parameter('per_peer_topic_prefix').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.stale_timeout = float(self.get_parameter('stale_timeout').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.robot_id = str(self.get_parameter('robot_id').value)
        self.include_self = bool(self.get_parameter('include_self').value)
        expected = str(self.get_parameter('expected_ids').value).strip()
        self.expected_ids = [x.strip() for x in expected.split(',') if x.strip()]

        # robot_id -> (PeerPose, 收到时刻 ns)
        self._peers = {}
        self._peer_pubs = {}      # robot_id -> Publisher(PoseWithCovarianceStamped)
        self._last_summary_ns = 0
        self._missing_warned = set()

        # 与 pose_broadcaster 相同的 QoS，否则匹配不上
        self.create_subscription(
            PeerPoseArray, self.peers_topic, self.on_peers, peer_qos(10))
        self.viz_pub = self.create_publisher(PoseArray, self.viz_topic, 10)
        self.timer = self.create_timer(1.0 / self.publish_rate, self.tick)

        self.get_logger().info(
            f'peer_monitor 启动：订阅 {self.peers_topic}，发布 {self.viz_topic}'
            + (f'，应有对车 {self.expected_ids}' if self.expected_ids else ''))

    # ------------------------------------------------------------------
    def on_peers(self, msg: PeerPoseArray):
        """收到任意一辆车的广播：按 robot_id 覆盖（同一 id 只保留最新）。"""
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
        now_msg = now.to_msg()

        # 1) 剔除过期对车（注意 _peers 里存的是 (PeerPose, 收到时刻)，别直接覆盖成 alive）
        expired = [rid for rid, (_, recv_ns) in self._peers.items()
                   if (now_ns - recv_ns) / 1e9 > self.stale_timeout]
        for rid in expired:
            del self._peers[rid]
            if rid in self._missing_warned:
                self._missing_warned.discard(rid)
        alive = {rid: peer for rid, (peer, _) in self._peers.items()}

        # 2) 聚合成 PoseArray 给 RViz
        arr = PoseArray()
        arr.header.stamp = now_msg
        arr.header.frame_id = self.map_frame
        for rid in sorted(alive):
            # peer.pose 是 PoseWithCovarianceStamped，.pose.pose 才是 geometry_msgs/Pose
            arr.poses.append(alive[rid].pose.pose.pose)
        self.viz_pub.publish(arr)

        # 3) 每辆车单独一个话题，方便别的节点只订某一辆
        for rid in sorted(alive):
            pub = self._get_peer_pub(rid)
            single = PoseWithCovarianceStamped()
            single.header.stamp = now_msg
            single.header.frame_id = self.map_frame
            single.pose = alive[rid].pose.pose
            pub.publish(single)

        # 4) 1 Hz 打印一下现场状态，便于现场调试
        if now_ns - self._last_summary_ns > 1e9:
            self._last_summary_ns = now_ns
            self._log_summary(alive)

    # ------------------------------------------------------------------
    def _get_peer_pub(self, rid: str):
        if rid not in self._peer_pubs:
            # 话题名只允许字母数字下划线，robot_id 里的 '-' 等要转成 '_'
            safe_rid = re.sub(r'[^0-9A-Za-z_]', '_', rid)
            self._peer_pubs[rid] = self.create_publisher(
                PoseWithCovarianceStamped, f'{self.per_peer_prefix}/{safe_rid}/pose', 10)
        return self._peer_pubs[rid]

    def _log_summary(self, alive):
        if not alive:
            self.get_logger().info('当前没有在线的对车（/peers/poses 无新鲜数据）',
                                   throttle_duration_sec=5.0)
            return
        parts = []
        for rid in sorted(alive):
            p = alive[rid].pose.pose.pose.position
            parts.append(f'{rid}({p.x:.2f},{p.y:.2f})')
        self.get_logger().info(f'在线车辆 {len(alive)} 辆：' + '  '.join(parts))

        for rid in self.expected_ids:
            if rid in alive:
                self._missing_warned.discard(rid)
            elif rid not in self._missing_warned:
                self._missing_warned.add(rid)
                self.get_logger().warn(
                    f'约定的对车 {rid} 还没出现——检查它是否在跑 pose_broadcaster、'
                    f'两端 ROS_DOMAIN_ID/RMW 是否一致、能否 ros2 multicast receive')


def main(args=None):
    rclpy.init(args=args)
    node = PeerMonitor()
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