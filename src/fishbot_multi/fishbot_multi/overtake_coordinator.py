"""超车协商：后车发起、前车减速让行、让行超时后缓慢加速，状态在共享 DDS 上广播。

规则（按现场约定实现）：
  1. 一般由 **后车** 发起超车：后车发现同车道正前方有对车，就在 /peers/overtake 上发
     `requesting`，target_id 指向那辆前车。
  2. 被超的车收到请求后 **减速但不横移**（保持车道）：发 `yielding`，同时通过 nav2 的
     /speed_limit 把自己的速度上限压到 yield_speed_scale。
  3. 让行有时限 yield_hold_s；到点后不是立刻放开，而是用 yield_ramp_s 从低速线性加回
     全速（"超时缓慢加速"），避免突然窜出去。
  4. 所有状态都在 /peers/overtake 上广播（和 /peers/poses 同一个 DDS 域），每辆车只发
     自己那一份，订阅方按 robot_id 合并。

谁让谁由几何决定，不做额外仲裁：一辆车只对"在自己后方同车道"的请求让行，而请求只会
发给"在正前方同车道"的车，两边不会互相让。

本节点只做协商与限速，不控制横向：横移由 nav2 自己的规划完成（对车已经通过
/peers/obstacle_cloud 进了代价地图，见 peer_obstacle_cloud.py）。
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import String

from fishbot_msgs.msg import PeerOvertake, PeerPoseArray

from fishbot_multi.pose_broadcaster import peer_qos

IDLE = 'idle'
REQUESTING = 'requesting'
YIELDING = 'yielding'
OVERTAKING = 'overtaking'

_STATE_TEXT = {
    IDLE: '正常行驶',
    REQUESTING: '请求超车',
    YIELDING: '减速让行',
    OVERTAKING: '正在超车',
}


def _yaw_of(q) -> float:
    """四元数取 yaw（只用在平面上的车）。"""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class OvertakeCoordinator(Node):
    """一个节点同时扮两个角色：想超车的后车 / 被超的前车，靠状态机切换。"""

    def __init__(self):
        super().__init__('overtake_coordinator')

        # ---- 参数 ----
        self.declare_parameter('robot_id', 'robot1')
        self.declare_parameter('self_pose_topic', '/amcl_pose')
        self.declare_parameter('peers_topic', '/peers/poses')
        self.declare_parameter('overtake_topic', '/peers/overtake')
        self.declare_parameter('command_topic', '/overtake_command')
        self.declare_parameter('speed_limit_topic', '/speed_limit')
        self.declare_parameter('use_speed_limit', True)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('stale_timeout', 1.0)
        # 前方多近/多远之间算"挡在我前面"
        self.declare_parameter('detect_range_m', 1.5)
        self.declare_parameter('detect_min_gap_m', 0.30)
        # 横向偏差在这个范围内算同一条车道
        self.declare_parameter('lane_half_width_m', 0.35)
        # 请求超车后等多久没被让行就放弃
        self.declare_parameter('request_hold_s', 3.0)
        # 超车状态最长挂多久（防止卡死在 overtaking）
        self.declare_parameter('overtake_timeout_s', 20.0)
        # 让行最长持续多久
        self.declare_parameter('yield_hold_s', 6.0)
        # 让行时把速度压到原来的多少（0.35 = 35%）
        self.declare_parameter('yield_speed_scale', 0.35)
        # 让行结束后用多少秒线性恢复到全速
        self.declare_parameter('yield_ramp_s', 3.0)
        # 对方落后自己多少算"已经超过去了"
        self.declare_parameter('pass_clearance_m', 0.40)

        self.robot_id = str(self.get_parameter('robot_id').value)
        self.self_pose_topic = str(self.get_parameter('self_pose_topic').value)
        self.peers_topic = str(self.get_parameter('peers_topic').value)
        self.overtake_topic = str(self.get_parameter('overtake_topic').value)
        self.command_topic = str(self.get_parameter('command_topic').value)
        self.speed_limit_topic = str(self.get_parameter('speed_limit_topic').value)
        self.use_speed_limit = bool(self.get_parameter('use_speed_limit').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.stale_timeout = float(self.get_parameter('stale_timeout').value)
        self.detect_range_m = float(self.get_parameter('detect_range_m').value)
        self.detect_min_gap_m = float(self.get_parameter('detect_min_gap_m').value)
        self.lane_half_width_m = float(self.get_parameter('lane_half_width_m').value)
        self.request_hold_s = float(self.get_parameter('request_hold_s').value)
        self.overtake_timeout_s = float(self.get_parameter('overtake_timeout_s').value)
        self.yield_hold_s = float(self.get_parameter('yield_hold_s').value)
        self.yield_speed_scale = float(self.get_parameter('yield_speed_scale').value)
        self.yield_ramp_s = float(self.get_parameter('yield_ramp_s').value)
        self.pass_clearance_m = float(self.get_parameter('pass_clearance_m').value)

        if not self.robot_id:
            raise ValueError('robot_id 不能为空，两台车必须用不同的 robot_id')
        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate 必须大于 0')
        if not 0.0 < self.yield_speed_scale <= 1.0:
            raise ValueError('yield_speed_scale 必须在 (0, 1] 之间')
        if self.lane_half_width_m <= 0.0:
            raise ValueError('lane_half_width_m 必须大于 0')

        # ---- 状态 ----
        self._self = None            # (x, y, yaw, recv_monotonic)
        self._peers = {}             # robot_id -> (x, y, yaw, recv_monotonic)
        self._peer_state = {}        # robot_id -> (state, target_id, request_id, recv_monotonic)
        self._state = IDLE
        self._target_id = ''
        self._request_id = 0
        self._state_since = time.monotonic()
        self._request_since = 0.0
        self._yield_until = 0.0
        self._speed_scale = 1.0
        self._ramp_from = None       # 非 None 表示正在从低速线性恢复
        self._ramp_start = 0.0
        self._last_limit = None
        self._last_limit_sent = 0.0
        self._last_report = 0.0
        self._last_wait_log = 0.0

        # ---- 接口 ----
        self.create_subscription(
            PoseWithCovarianceStamped, self.self_pose_topic,
            self._on_self_pose, 10)
        self.create_subscription(
            PeerPoseArray, self.peers_topic, self._on_peers, peer_qos(10))
        self.create_subscription(
            PeerOvertake, self.overtake_topic, self._on_peer_overtake, peer_qos(10))
        self._pub_overtake = self.create_publisher(
            PeerOvertake, self.overtake_topic, peer_qos(10))
        self.create_subscription(
            String, self.command_topic, self._on_command, 10)
        self._pub_limit = self.create_publisher(SpeedLimit, self.speed_limit_topic, 10)
        self._timer = self.create_timer(1.0 / self.publish_rate, self._tick)

        self.get_logger().info(
            f'overtake_coordinator 启动：robot_id={self.robot_id}，'
            f'广播 {self.overtake_topic}，限速发往 {self.speed_limit_topic}'
            f'（use_speed_limit={self.use_speed_limit}）')
        if not self.use_speed_limit:
            self.get_logger().warn(
                'use_speed_limit=false：只广播协商状态，不再改变本车速度')

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------
    def _on_command(self, msg: String):
        """语音/上层下发的触发命令：request 立即发起超车，cancel 取消。"""
        raw = (msg.data or '').strip()
        if not raw:
            return
        word, _, target = raw.partition(':')
        word = word.strip().lower()
        target = target.strip()
        now = time.monotonic()
        if word in ('request', 'go', 'overtake', '超车'):
            if self._state != IDLE:
                self.get_logger().warn(f'已在 {_STATE_TEXT.get(self._state)}，忽略新的超车请求')
                return
            if target:
                rel = self._relative(target)
                front = (target, rel[0] if rel is not None else 0.0)
            else:
                front = self._front_peer(now)
            if front is None:
                self.get_logger().warn('收到超车命令，但前方同车道没有车，不发起')
                return
            self._start_request(now, front)
        elif word in ('cancel', 'stop', '取消'):
            if self._state != IDLE:
                self._reset(IDLE, '收到取消超车命令')

    def _on_self_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self._self = (p.x, p.y, _yaw_of(msg.pose.pose.orientation), time.monotonic())

    def _on_peers(self, msg: PeerPoseArray):
        now = time.monotonic()
        for peer in msg.peers:
            # 层级：peer.pose=PoseWithCovarianceStamped → .pose=PoseWithCovariance → .pose=Pose
            pose = peer.pose.pose.pose
            self._peers[peer.robot_id] = (
                pose.position.x, pose.position.y,
                _yaw_of(pose.orientation), now)

    def _on_peer_overtake(self, msg: PeerOvertake):
        if msg.robot_id == self.robot_id:
            return  # 自己的广播会被自己收到（同一话题），忽略
        self._peer_state[msg.robot_id] = (
            msg.state, msg.target_id, msg.request_id, time.monotonic())

    # ------------------------------------------------------------------
    # 主循环
    # ------------------------------------------------------------------
    def _tick(self):
        now = time.monotonic()
        self._expire(now)

        if self._self is None:
            self._log_waiting(now)
            self._publish(now)
            return
        if now - self._self[3] > self.stale_timeout:
            # 定位丢了就不要再替别人做决定
            if self._state != IDLE:
                self._reset(IDLE, '本车定位中断，退出超车协商')
            self._publish(now)
            return

        if self._ramp_from is not None:
            self._tick_ramp(now)

        incoming = self._incoming_request(now)
        front = self._front_peer(now)

        if self._state == YIELDING:
            self._tick_yield(now)
        elif self._state == REQUESTING:
            self._tick_request(now, front)
        elif self._state == OVERTAKING:
            self._tick_overtake(now, front)
        elif self._state == IDLE:
            if incoming is not None:
                self._start_yield(now, incoming)
            else:
                self._start_request(now, front)

        self._report(now)
        self._publish(now)

    # ------------------------------------------------------------------
    # 几何判断
    # ------------------------------------------------------------------
    def _relative(self, rid):
        """对车在本车坐标系里的位置 (前后, 左右)，前方为正。"""
        if rid not in self._peers or self._self is None:
            return None
        x, y, _, _ = self._self
        px, py = self._peers[rid][0], self._peers[rid][1]
        dx, dy = px - x, py - y
        yaw = self._self[2]
        c, s = math.cos(yaw), math.sin(yaw)
        return (dx * c + dy * s, -dx * s + dy * c)

    def _front_peer(self, now):
        """正前方同车道、距离合适的最近一辆对车。"""
        best = None
        for rid in list(self._peers):
            if now - self._peers[rid][3] > self.stale_timeout:
                continue
            rel = self._relative(rid)
            if rel is None:
                continue
            forward, lateral = rel
            if forward <= self.detect_min_gap_m or forward > self.detect_range_m:
                continue
            if abs(lateral) > self.lane_half_width_m:
                continue
            if best is None or forward < best[1]:
                best = (rid, forward, lateral)
        return best

    def _incoming_request(self, now):
        """有没有后车在请我让行（请求来自我后方同车道，且 target 是我）。"""
        best = None
        for rid, (state, target, _req_id, ts) in list(self._peer_state.items()):
            if now - ts > self.stale_timeout:
                continue
            if state != REQUESTING or target != self.robot_id:
                continue
            rel = self._relative(rid)
            if rel is None:
                continue
            forward, lateral = rel
            if forward > 0.0:       # 对方在我前方，不该由我让行
                continue
            if abs(forward) > self.detect_range_m + 0.5:
                continue
            if abs(lateral) > self.lane_half_width_m:
                continue
            if best is None or abs(forward) < best[1]:
                best = (rid, abs(forward))
        return None if best is None else best[0]

    # ------------------------------------------------------------------
    # 状态迁移
    # ------------------------------------------------------------------
    def _start_request(self, now, front):
        if front is None:
            return
        rid = front[0]
        self._target_id = rid
        self._request_id = (self._request_id + 1) & 0xFFFFFFFF
        self._request_since = now
        self._reset(REQUESTING,
                    f'前方 {front[1]:.2f}m 有 {rid}，发起超车请求 #{self._request_id}')

    def _tick_request(self, now, front):
        rid = self._target_id
        pe = self._peer_state.get(rid)
        if pe is not None and now - pe[3] <= self.stale_timeout:
            state, target, _req, _ts = pe
            if state == YIELDING and target == self.robot_id:
                self._reset(OVERTAKING, f'{rid} 已让行，开始超车')
                return
        if front is None or front[0] != rid:
            self._reset(IDLE, f'{rid} 已不在前方同车道，放弃超车请求')
            return
        if now - self._request_since > self.request_hold_s:
            self._reset(IDLE,
                        f'超车请求等了 {now - self._request_since:.1f}s 没被让行，放弃')
            return
        # 请求中：持续以 requesting 广播（_publish 会带上）

    def _tick_overtake(self, now, front):
        rid = self._target_id
        rel = self._relative(rid)
        if rel is None or now - self._peers.get(rid, (0, 0, 0, 0))[3] > self.stale_timeout:
            self._reset(IDLE, f'{rid} 位姿丢失，结束超车')
            return
        if rel[0] < -self.pass_clearance_m:
            self._reset(IDLE, f'已超过 {rid}（落后 {abs(rel[0]):.2f}m），结束超车')
            return
        if now - self._state_since > self.overtake_timeout_s:
            self._reset(IDLE,
                        f'超车状态挂了 {now - self._state_since:.0f}s，强制结束')
            return

    def _start_yield(self, now, rid):
        self._target_id = rid
        self._yield_until = now + self.yield_hold_s
        self._ramp_from = None
        self._speed_scale = self.yield_speed_scale
        self._reset(YIELDING,
                    f'{rid} 请求超车，减速让行：限速到 {self.yield_speed_scale * 100:.0f}%，'
                    f'让行 {self.yield_hold_s:.1f}s')

    def _tick_yield(self, now):
        rid = self._target_id
        pe = self._peer_state.get(rid)
        if pe is None or now - pe[3] > self.stale_timeout:
            self._end_yield(now, f'{rid} 的协商状态消失，结束让行')
            return
        state, target, _req_id, _ts = pe
        rel = self._relative(rid)
        if state == IDLE and target != self.robot_id:
            self._end_yield(now, f'{rid} 已取消超车，结束让行')
            return
        if rel is not None and rel[0] > self.pass_clearance_m:
            self._end_yield(now, f'{rid} 已超到前面 {rel[0]:.2f}m，结束让行')
            return
        if now >= self._yield_until:
            self._end_yield(
                now,
                f'让行已满 {self.yield_hold_s:.1f}s，用 {self.yield_ramp_s:.1f}s 缓慢加速')
            return

    def _end_yield(self, now, reason):
        self._yield_until = 0.0
        if self._speed_scale < 1.0:
            self._ramp_from = self._speed_scale
            self._ramp_start = now
        self._reset(IDLE, reason + f'（从 {self._speed_scale * 100:.0f}% 慢慢回到 100%）')

    def _tick_ramp(self, now):
        span = self.yield_ramp_s if self.yield_ramp_s > 0.0 else 0.001
        frac = (now - self._ramp_start) / span
        if frac >= 1.0:
            self._speed_scale = 1.0
            self._ramp_from = None
            self.get_logger().info('速度已恢复到 100%')
            return
        self._speed_scale = self._ramp_from + (1.0 - self._ramp_from) * frac

    def _reset(self, state, reason=''):
        if state != self._state and reason:
            self.get_logger().info(f'[{_STATE_TEXT.get(self._state, self._state)} → '
                                   f'{_STATE_TEXT.get(state, state)}] {reason}')
        self._state = state
        self._state_since = time.monotonic()
        if state == IDLE:
            self._target_id = ''
            self._yield_until = 0.0
        if state == REQUESTING:
            self._yield_until = 0.0

    # ------------------------------------------------------------------
    def _expire(self, now):
        for rid in [r for r, v in self._peers.items() if now - v[3] > self.stale_timeout]:
            del self._peers[rid]
        for rid in [r for r, v in self._peer_state.items()
                    if now - v[3] > self.stale_timeout]:
            del self._peer_state[rid]

    def _publish(self, now):
        msg = PeerOvertake()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.robot_id = self.robot_id
        msg.state = self._state
        msg.target_id = self._target_id
        msg.request_id = int(self._request_id)
        msg.speed_scale = float(self._speed_scale)
        msg.yield_remaining_s = (max(0.0, self._yield_until - now)
                                 if self._state == YIELDING else 0.0)
        self._pub_overtake.publish(msg)
        self._publish_speed_limit(now)

    def _publish_speed_limit(self, now):
        if not self.use_speed_limit:
            return
        pct = max(0.0, min(100.0, self._speed_scale * 100.0))
        # 本来就在满速、也没有待恢复的限速时不发：宁愿安静，也不要去覆盖同域
        # 对车的限速（两车同一个 DDS 域时 /speed_limit 是共享话题，见 README §8）
        if pct >= 99.5 and (self._last_limit is None or self._last_limit >= 99.5):
            return
        # 变化超过 1% 或满 1 秒才发，避免每个控制周期都往 /speed_limit 里灌消息
        if (self._last_limit is not None and abs(pct - self._last_limit) < 1.0
                and now - self._last_limit_sent < 1.0):
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = True       # 按最大速度的百分比下发，不改绝对上限
        msg.speed_limit = pct
        self._pub_limit.publish(msg)
        self._last_limit = pct
        self._last_limit_sent = now

    def _report(self, now):
        if self._state == IDLE and self._ramp_from is None:
            return
        if now - self._last_report < 1.0:
            return
        self._last_report = now
        extra = ''
        if self._state == YIELDING:
            extra = f'，还需让行 {max(0.0, self._yield_until - now):.1f}s'
        elif self._ramp_from is not None:
            extra = '，正在缓慢加速'
        self.get_logger().info(
            f'协商状态：{_STATE_TEXT.get(self._state, self._state)}'
            f'（target={self._target_id or "-"}），限速 {self._speed_scale * 100:.0f}%{extra}')

    def _log_waiting(self, now):
        if now - self._last_wait_log < 5.0:
            return
        self._last_wait_log = now
        self.get_logger().warn(
            f'还没收到 {self.self_pose_topic}，暂不参与超车协商')


def main(args=None):
    rclpy.init(args=args)
    node = OvertakeCoordinator()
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