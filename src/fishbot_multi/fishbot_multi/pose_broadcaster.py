"""把本车的 AMCL 位姿转发到多车共享话题 /peers/poses。

约定：每辆车只发布「自己那一条」PeerPose，聚合由订阅端（peer_monitor）完成。
这样任意两车互相订阅都能拿到对方位姿，不会互相覆盖，也不依赖谁先启动。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from fishbot_msgs.msg import PeerPose, PeerPoseArray
from tf2_ros import Buffer, TransformListener


def peer_qos(depth: int = 1) -> QoSProfile:
    """多车位姿统一用 best_effort（每辆车的配置里都要一致，否则匹配不上）。

    位置数据丢一帧无所谓，但不能为了可靠传输排队把实时性拖垮。
    """
    return QoSProfile(
        depth=depth,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


class PoseBroadcaster(Node):
    """订阅本车 /amcl_pose，按固定频率把「自己」广播出去。"""

    def __init__(self):
        super().__init__('pose_broadcaster')

        # ---- 参数（launch / yaml 都可覆盖，单车运行时保持默认即可）----
        self.declare_parameter('robot_id', 'robot1')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('self_pose_topic', '/amcl_pose')
        self.declare_parameter('peers_topic', '/peers/poses')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        # 超过这个时间没收到新的 /amcl_pose 就不再广播（避免别人看到过期位姿）
        self.declare_parameter('stale_timeout', 0.5)
        self.declare_parameter('use_tf_fallback', True)

        self.robot_id = str(self.get_parameter('robot_id').value)
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.self_pose_topic = str(self.get_parameter('self_pose_topic').value)
        self.peers_topic = str(self.get_parameter('peers_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.stale_timeout = float(self.get_parameter('stale_timeout').value)
        self.use_tf_fallback = bool(self.get_parameter('use_tf_fallback').value)

        if not self.robot_id:
            raise ValueError('robot_id 不能为空，两台车必须用不同的 robot_id')
        if self.rate_hz <= 0.0:
            raise ValueError('rate_hz 必须大于 0')
        if self.stale_timeout <= 0.0:
            raise ValueError('stale_timeout 必须大于 0')

        # ---- 状态 ----
        self._pose = None          # 最近一条本车定位
        self._pose_recv_ns = 0     # 收到它的时刻（node 时钟）
        self._waiting_logged = False
        self._stale_warned = False

        self._tf_buffer = Buffer() if self.use_tf_fallback else None
        self._tf_listener = TransformListener(self._tf_buffer, self) if self._tf_buffer else None

        # ---- 接口 ----
        # AMCL 发布 /amcl_pose 为 RELIABLE + TRANSIENT_LOCAL，保持一致以免后启动收不到首帧
        amcl_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, self.self_pose_topic,
            self.on_self_pose, amcl_qos)
        self.publisher = self.create_publisher(
            PeerPoseArray, self.peers_topic, peer_qos(1))
        self.timer = self.create_timer(1.0 / self.rate_hz, self.tick)

        self.get_logger().info(
            f'pose_broadcaster 启动：robot_id={self.robot_id}，'
            f'订阅 {self.self_pose_topic}，发布 {self.peers_topic} @ {self.rate_hz:.1f} Hz')

    # ------------------------------------------------------------------
    def on_self_pose(self, msg: PoseWithCovarianceStamped):
        self._pose = msg
        self._pose_recv_ns = self.get_clock().now().nanoseconds
        if not self._waiting_logged:
            self._waiting_logged = True
            self.get_logger().info(
                f'已收到本车定位（frame={msg.header.frame_id}），开始向 {self.peers_topic} 广播')

    def _lookup_tf_pose(self):
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = tf.header.stamp
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = tf.transform.translation.x
        msg.pose.pose.position.y = tf.transform.translation.y
        msg.pose.pose.position.z = tf.transform.translation.z
        msg.pose.pose.orientation = tf.transform.rotation
        return msg

    # ------------------------------------------------------------------
    def tick(self):
        """按固定频率发一条只包含自己的 PeerPoseArray。"""
        now_ns = self.get_clock().now().nanoseconds
        pose_msg = None
        seen_ns = now_ns

        if self._pose is not None:
            age = (now_ns - self._pose_recv_ns) / 1e9
            if age <= self.stale_timeout:
                pose_msg = self._pose
                seen_ns = self._pose_recv_ns

        if pose_msg is None and self.use_tf_fallback:
            pose_msg = self._lookup_tf_pose()
            if pose_msg is not None and not self._waiting_logged:
                self._waiting_logged = True
                self.get_logger().info(
                    f'已通过 TF ({self.map_frame}->{self.base_frame}) 获取本车位姿，开始向 {self.peers_topic} 广播')

        if pose_msg is None:
            if self._pose is None:
                self._log_waiting()
            else:
                age = (now_ns - self._pose_recv_ns) / 1e9
                self._log_stale(age)
            return
        self._stale_warned = False

        now = self.get_clock().now().to_msg()
        peer = PeerPose()
        peer.robot_id = self.robot_id
        peer.pose = pose_msg
        # 兼容：AMCL 有时 frame_id 为空，统一填成 map
        if not peer.pose.header.frame_id:
            peer.pose.header.frame_id = self.map_frame
        peer.last_seen = self._stamp_from_ns(seen_ns)
        peer.header.stamp = now
        peer.header.frame_id = self.map_frame

        arr = PeerPoseArray()
        arr.header.stamp = now
        arr.header.frame_id = self.map_frame
        arr.peers = [peer]
        self.publisher.publish(arr)

    # ------------------------------------------------------------------
    def _stamp_from_ns(self, ns: int):
        t = Time()
        t.sec = int(ns // 1_000_000_000)
        t.nanosec = int(ns % 1_000_000_000)
        return t

    def _log_waiting(self):
        # 每 5 秒最多提醒一次，避免刷屏
        if not hasattr(self, '_last_wait_log_ns'):
            self._last_wait_log_ns = 0
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_wait_log_ns > 5e9:
            self._last_wait_log_ns = now_ns
            self.get_logger().warn(
                f'还没收到 {self.self_pose_topic}，先不广播（请在 RViz 给初始位姿、'
                f'或确认 AMCL 正在运行）')

    def _log_stale(self, age: float):
        if not self._stale_warned:
            self._stale_warned = True
            self.get_logger().warn(
                f'本车定位已 {age:.2f}s 未更新（> {self.stale_timeout:.2f}s），暂停广播')


def main(args=None):
    rclpy.init(args=args)
    node = PoseBroadcaster()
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