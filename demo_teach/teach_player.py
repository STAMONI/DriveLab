#!/usr/bin/env python3
"""示教闭环回放 + 15 秒循环调度器（ROS 2 Node）。

用法：
    python3 demo_teach/teach_player.py --light-mode doubao --cycles 0
    python3 demo_teach/teach_player.py --pose-source odom --light-mode hsv

行为：
  - 从 --routes-dir 读 route_*.json，洗牌牌堆 → 随机且不重复地抽路线；
  - 按点的 reverse 标志分段，Pure Pursuit + 航向纠偏闭环跟踪；
  - 事件点（pickup/dropoff/shuttle/dwell）刹停等 wait_s 秒再走；
  - traffic_light 刹停后按 --light-mode 识别：doubao 每 2 s 拍一张问豆包，
    直到 GREEN；--light-timeout 超时保持停车并结束。hsv 本地颜色；mock 直接放行；
  - 到达终点对准 yaw 后刹停，等 --cycle-wait（默认 15 s）再抽下一条。

安全：默认检查 /scan，行驶方向 0.26 m 有障碍就刹停（含倒车），数据过期停车。
--announce 启用预合成中文播报，播报结束后再执行动作。
"""

import argparse
import glob
import json
import math
import os
import random
import sys
import time
import wave

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from fishbot_msgs.msg import AudioFrame

try:
    from fishbot_msgs.msg import PeerPoseArray
except ImportError:
    PeerPoseArray = None

try:
    from doubao_vision import (recognize_traffic_light,
                               recognize_traffic_light_hsv, ros_image_to_bgr)
except ImportError:  # 允许作为脚本在 demo_teach/ 下直接跑
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from doubao_vision import (recognize_traffic_light,
                               recognize_traffic_light_hsv, ros_image_to_bgr)

# ------------------------------------------------------------------ 常量
SCAN_STOP_DIST = 0.26          # 前方障碍刹停距离
SCAN_FOV_DEG = 35.0            # 观察前方 ±35°（兼顾前角防蹭且不误触 0.4m 车道两侧）
LIGHT_POLL_S = 0.5             # 豆包识灯轮询间隔（每次请求约 2~3s，缩短空等）
EVENT_DEFAULT_WAIT = {
    'pickup': 5.0, 'dropoff': 3.0, 'shuttle': 20.0, 'dwell': 3.0,
    'traffic_light': 10.0,
}
K_HEADING = 2.4                # 航向纠偏 P 增益（窄车道需更紧跟）
K_LOOKAHEAD = 1.2              # 视距自适应：v * lookahead
MIN_LOOKAHEAD = 0.16
KP_W = 0.5                     # 差速修正角速度增益
WP_TOL_M = 0.10                # 前进到达终点位置容差
REV_WP_TOL_M = 0.025           # 倒车入库到达终点容差（2.5cm，确保停到底）
YAW_TOL_RAD = math.radians(8.0)

# 固化充电位倒车入库序列（已在实车验证停到底：起点对准 -> 4点直线倒回充电位）
FIXED_DOCK_ENTRY = {'x': -2.1389, 'y': -2.6827, 'yaw': -2.701, 'reverse': False}
FIXED_DOCK_REVERSE = (
    {'x': -2.0216, 'y': -2.6151, 'yaw': -2.6144, 'reverse': True},
    {'x': -1.9122, 'y': -2.5591, 'yaw': -2.6341, 'reverse': True},
    {'x': -1.8015, 'y': -2.4935, 'yaw': -2.6379, 'reverse': True},
    {'x': -1.7227, 'y': -2.45, 'yaw': -2.6379, 'reverse': True},
)


def apply_fixed_dock(points):
    """将任意路线的结尾替换为固化倒车入库段，确保每条路线都停到同一充电位。"""
    pts = [dict(p) for p in points]
    if not pts:
        return pts
    dock_x, dock_y = FIXED_DOCK_REVERSE[-1]['x'], FIXED_DOCK_REVERSE[-1]['y']
    entry_x, entry_y = FIXED_DOCK_ENTRY['x'], FIXED_DOCK_ENTRY['y']
    # 只对终点本来就回到车位附近（1.2m 内）的路线接管入库
    if math.hypot(pts[-1]['x'] - entry_x, pts[-1]['y'] - entry_y) > 1.2:
        return pts
    while len(pts) > 1 and pts[-1].get('reverse', False) and (
            math.hypot(pts[-1]['x'] - dock_x, pts[-1]['y'] - dock_y) <= 0.55):
        pts.pop()
    t_last = float(pts[-1].get('t', 0.0))
    if math.hypot(pts[-1]['x'] - entry_x, pts[-1]['y'] - entry_y) > 0.06:
        t_last += 0.6
        pts.append({**FIXED_DOCK_ENTRY, 't': round(t_last, 3)})
    for dp in FIXED_DOCK_REVERSE:
        t_last += 0.6
        pts.append({**dp, 't': round(t_last, 3)})
    return pts


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def load_routes(routes_dir, fixed_dock=True):
    """读 routes_dir 下所有 route_*.json，返回 [{'name','points','events'}]。"""
    paths = sorted(glob.glob(os.path.join(routes_dir, 'route_*.json')))
    routes = []
    for p in paths:
        try:
            with open(p, 'r', encoding='utf-8') as fh:
                doc = json.load(fh)
        except Exception as exc:  # noqa: BLE001 - 坏文件跳过
            print(f'[跳过] {p}: {exc}')
            continue
        pts = doc.get('points') or []
        if not pts:
            print(f'[跳过] {p}: 没有 points')
            continue
        if fixed_dock:
            pts = apply_fixed_dock(pts)
        events = doc.get('events') or []
        routes.append({
            'name': os.path.basename(p),
            'points': pts,
            'events': events,
            'use_recorded_speed': bool(doc.get('use_recorded_speed', False)),
            'deck_exclude': bool(doc.get('deck_exclude', False)),
        })
    return routes


class TeachPlayer(Node):
    def __init__(self, args):
        super().__init__('teach_player')
        self.args = args
        self.pose_source = args.pose_source
        self.light_mode = args.light_mode
        self.light_timeout = float(args.light_timeout)
        self.cycle_wait = float(args.cycle_wait)
        self.max_speed = float(args.max_speed)
        self.reverse_speed = float(args.reverse_speed)
        self.parallel_speed = float(args.parallel_speed)
        self.overtake_speed = float(args.overtake_speed)
        self.lookahead = float(args.lookahead)
        self.laser_yaw_deg = float(args.laser_yaw_deg)
        self.laser_x = float(args.laser_x)
        self.collision_radius = float(args.collision_radius)
        self.use_scan = bool(args.use_scan)
        self.max_cycles = int(args.cycles)
        self.peer_id = str(args.peer_id or '').strip()
        self.sync_radius = float(args.sync_radius)
        self.sync_timeout = float(args.sync_timeout)
        self.peers_topic = str(args.peers_topic or '/peers/poses').strip()

        self.routes = load_routes(args.routes_dir, fixed_dock=bool(args.fixed_dock))
        if not self.routes:
            raise SystemExit(f'没有可用路线：{args.routes_dir}/route_*.json')
        self.deck_routes = [r for r in self.routes if not r.get('deck_exclude', False)] or list(self.routes)
        self.shuttle_routes = [
            r for r in self.deck_routes
            if any(ev.get('type') == 'shuttle' for ev in r.get('events', ()))
        ]
        self.route_map = {r['name']: r for r in self.routes}
        self._queued_route = None
        if getattr(args, 'route', ''):
            r = self.route_map.get(args.route.strip())
            if r is None:
                raise SystemExit(f'未找到指定路线：{args.route}')
            self._queued_route = r
        self._shuttle_requested = False
        self._shuttle_idx = 0
        self.get_logger().info(
            f'载入 {len(self.routes)} 条路线（参与日常抽选 {len(self.deck_routes)} 条）：'
            + ', '.join(r['name'] for r in self.routes))
        self._deck = []           # 洗牌牌堆

        # 位姿
        self._pose = None         # (x, y, yaw)
        self._odom_pose = None
        self._tf_buffer = None
        self._tf_listener = None
        if self.pose_source == 'odom':
            self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        else:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)

        # 命令 / 感知
        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._image = None
        self._image_at = 0.0
        self._scan = None
        self._scan_at = 0.0
        self._odom_at = 0.0
        self._speech = None
        self._speech_pub = self.create_publisher(AudioFrame, '/audio/spk', 10)
        self._speech_next = 'idle'
        self._speech_until = 0.0
        self._speech_clips = {}
        self._recovery_yaw = None
        self._recovery_until = 0.0
        self._recovery_cooldown = 0.0
        self._avoid_bypass_s = 0.0
        self._avoid_drive_until = 0.0
        self._blocked_since = None
        self._clear_since = None
        if args.announce:
            for name in ('start', 'light_wait', 'green', 'reverse', 'complete',
                         'obstacle', 'resume', 'turn', 'light_error',
                         'pickup', 'dropoff', 'shuttle', 'charging',
                         'parallel_shuttle', 'dropoff_shuttle'):
                with wave.open(os.path.join(args.audio_dir, name + '.wav'), 'rb') as wav:
                    if (wav.getnchannels(), wav.getsampwidth(), wav.getframerate()) != (1, 2, 16000):
                        raise ValueError('播报文件必须为 16kHz 单声道 PCM16 WAV')
                    self._speech_clips[name] = wav.readframes(wav.getnframes())
        self.create_subscription(Image, '/image', self._on_image,
                                 qos_profile_sensor_data)
        if self.use_scan:
            self.create_subscription(LaserScan, '/scan', self._on_scan,
                                     qos_profile_sensor_data)
        self._status_pub = self.create_publisher(String, '/demo_teach/status', 10)
        self.create_subscription(String, '/demo_teach/command', self._on_command, 10)
        self._paused_from = None
        self._peer_pose = None
        if self.peer_id:
            if PeerPoseArray is None:
                self.get_logger().warning(
                    '未导入 fishbot_msgs.msg.PeerPoseArray，--peer-id 同步将退化为超时放行')
            else:
                peer_qos = QoSProfile(
                    depth=1,
                    history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.VOLATILE,
                )
                self.create_subscription(
                    PeerPoseArray, self.peers_topic, self._on_peers, peer_qos)
                self.get_logger().info(
                    f'已启用双车同步：等待 peer={self.peer_id} '
                    f'({self.peers_topic}, 半径 {self.sync_radius:.2f} m, 超时 {self.sync_timeout:g}s)')

        # 运行状态
        self._cycle = 0
        self._route = None
        self._state = 'idle'
        self._active_speed = None  # 并行/超车分段限速覆盖（None=使用 max_speed）
        self._deadline = 0.0
        self._next_ask = 0.0
        self._route_points = []
        self._route_events = []
        self._route_idx = 0
        self._event_i = 0
        self._seg_reverse = False
        self._seg_targets = []     # [(x, y)] 当前子段路径点
        self._seg_speeds = []      # [v] 各路径点录制速度（可选）
        self._seg_i = 0            # 当前跟踪到的路径点下标
        self._final_yaw = None
        self._t0 = time.time()     # 当前圈开始时间（事件时间轴基准）

        self._plan_next = time.time() + 1.0
        self._start_time = time.time()
        self._deal_next = 0.0
        self._stop_logged = False
        self._last_v_cmd = 0.0
        self._timer = self.create_timer(0.05, self._tick)

    # -------------------------------------------------------------- 订阅
    def _on_odom(self, msg):
        self._odom_at = time.monotonic()
        p = msg.pose.pose
        self._odom_pose = (float(p.position.x), float(p.position.y),
                           yaw_from_quaternion(p.orientation))

    def _on_image(self, msg):
        try:
            self._image = ros_image_to_bgr(msg)
            self._image_at = time.monotonic()
        except Exception:  # noqa: BLE001
            self._image = None

    def _on_scan(self, msg):
        self._scan = msg
        self._scan_at = time.monotonic()

    def _on_peers(self, msg):
        items = getattr(msg, 'peers', None)
        if items is None:
            items = getattr(msg, 'poses', ())
        for pp in items:
            if getattr(pp, 'robot_id', '') == self.peer_id:
                p = pp.pose.pose.position
                self._peer_pose = (float(p.x), float(p.y), time.time())
                break

    def _on_command(self, msg):
        cmd = str(getattr(msg, 'data', '') or '').strip().lower()
        if cmd == 'pause' and self._state not in ('paused', 'done'):
            self._paused_from = self._state
            self._state = 'paused'
            self._stop()
            self.get_logger().info(f'[任务] 已暂停（原状态={self._paused_from}）')
        elif cmd == 'resume' and self._state == 'paused':
            self._state = self._paused_from or 'drive'
            self._paused_from = None
            self.get_logger().info(f'[任务] 恢复执行（状态={self._state}）')
        elif cmd == 'stop':
            self._state = 'done'
            self._stop()
            self.get_logger().info('[任务] 收到停止指令，结束演示')
        elif cmd == 'run_shuttle':
            if not self.shuttle_routes:
                self.get_logger().warning('[接驳] 没有包含 shuttle 事件的路线')
                return
            r = self.shuttle_routes[self._shuttle_idx % len(self.shuttle_routes)]
            self._shuttle_idx += 1
            self._shuttle_requested = True
            self._queued_route = r
            self.get_logger().info(f'[接驳] 收到接驳点行人打车请求，派发路线：{r["name"]}')
            if self._state in ('idle', 'cycle_wait', 'done'):
                self._plan_next = time.time()
                self._state = 'idle'
        elif cmd.startswith('run_route:'):
            name = cmd.split(':', 1)[1].strip()
            r = self.route_map.get(name)
            if r is None:
                self.get_logger().warning(f'[任务] 未找到指定路线：{name}')
                return
            self._queued_route = r
            self.get_logger().info(f'[任务] 已预约专属路线：{name}')
            if self._state in ('idle', 'cycle_wait', 'done'):
                self._plan_next = time.time()
                self._state = 'idle'

    def _fetch_pose(self):
        if self.pose_source == 'odom':
            return self._odom_pose if time.monotonic() - self._odom_at < 0.5 else None
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        age = (self.get_clock().now().nanoseconds -
               (tf.header.stamp.sec * 1000000000 + tf.header.stamp.nanosec)) / 1e9
        if age > 0.5 or age < -0.2:
            return None
        t = tf.transform
        return (float(t.translation.x), float(t.translation.y),
                yaw_from_quaternion(t.rotation))

    # -------------------------------------------------------------- 指令
    def _publish(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self._cmd_pub.publish(msg)

    def _stop(self):
        self._publish(0.0, 0.0)

    def _announce(self, name, next_state):
        self._stop()
        if not self.args.announce:
            self._state = next_state
            return
        if self._speech_pub.get_subscription_count() == 0:
            self.get_logger().error('音频驱动未连接，停止演示')
            self._state = 'done'
            return
        self.get_logger().info(f'[播报] {name}')
        self._speech = memoryview(self._speech_clips[name])
        self._speech_next = next_state
        self._speech_until = 0.0
        self._state = 'announcing'

    def _tick_announcement(self):
        self._stop()
        if self._speech:
            # 每个 50ms 控制周期发送对应长度，避免向底盘突发灌入整段音频。
            chunk = self._speech[:1600].tobytes()
            self._speech = self._speech[len(chunk):]
            msg = AudioFrame()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'demo_announcement'
            msg.sample_rate = 16000
            msg.channels = 1
            msg.encoding = 'S16_LE'
            msg.is_microphone = False
            msg.data = list(chunk.ljust(1600, b'\x00'))
            self._speech_pub.publish(msg)
            self._speech_until = time.monotonic() + 0.35
            return
        if time.monotonic() >= self._speech_until:
            self._state = self._speech_next
            if self._state == 'light':
                self._deadline = time.time() + self.light_timeout
                self._next_ask = time.time()

    def _scan_blocked(self, v=None, w=0.0):
        if not self.use_scan or getattr(self, '_seg_reverse', False):
            return False
        if self._scan is None or time.monotonic() - self._scan_at > 1.2:
            return True
        scan = self._scan
        inc = float(scan.angle_increment)
        yaw_off = math.radians(self.laser_yaw_deg)
        if v is None:
            v = -0.08 if self._seg_reverse else 0.14
        # 按底盘将要行驶的弧线检查圆形足迹；不把弯道外侧墙当成正前方障碍。
        # 与 tf_pub 保持一致：雷达位于 base_link 前方 0.10m。
        centers = [(0.0, 0.0)]
        horizon = SCAN_STOP_DIST
        targets = getattr(self, '_seg_targets', [])
        pose = getattr(self, '_pose', None)
        if pose is not None and targets and (
                self._seg_reverse or self._seg_i >= max(0, len(targets) - 4)):
            # 倒车段或前进段尾将停车/换向，检测路径随剩余距离缩短，不延伸到停车点之后的墙上。
            tol = REV_WP_TOL_M if self._seg_reverse else WP_TOL_M
            remaining = math.hypot(targets[-1][0]-pose[0], targets[-1][1]-pose[1])
            horizon = min(horizon, max(0.0, remaining-tol))
        if abs(v) > 1e-4:
            for step in range(1, 14):
                travel = horizon * step / 13.0
                t = travel / abs(v)
                if abs(w) < 1e-4:
                    centers.append((v * t, 0.0))
                else:
                    centers.append((v / w * math.sin(w * t),
                                    v / w * (1.0 - math.cos(w * t))))
        r_min = max(0.05, float(getattr(scan, 'range_min', 0.1) or 0.1))
        for i, r in enumerate(scan.ranges):
            if r <= r_min or math.isinf(r) or math.isnan(r):
                continue
            ang_base = wrap_angle((scan.angle_min + i * inc) + yaw_off)
            px = self.laser_x + r * math.cos(ang_base)
            py = r * math.sin(ang_base)
            # 前进段（含原地对准下一前进点 v==0）忽略车体后方（px < 0）点，避免车尾/后墙卡住转弯
            if not getattr(self, '_seg_reverse', False) and px < 0.0:
                continue
            if any(math.hypot(px-cx, py-cy) < self.collision_radius for cx, cy in centers):
                return True
        return False

    def _front_sector_close(self):
        """近侧墙触发转弯检查；倒车时不触发，以免紧贴车位后墙时误触发原地转向。"""
        if self._scan is None or getattr(self, '_seg_reverse', False):
            return False
        for i, r in enumerate(self._scan.ranges):
            if not math.isfinite(r) or r <= max(.05, self._scan.range_min):
                continue
            angle = wrap_angle(self._scan.angle_min + i*self._scan.angle_increment
                               + math.radians(self.laser_yaw_deg)
                               - (math.pi if self._seg_reverse else 0.0))
            if abs(angle) <= math.radians(SCAN_FOV_DEG) and r < SCAN_STOP_DIST:
                return True
        return False

    def _direction_clear(self, yaw_offset, check_dist=0.42):
        """检查相对当前车头偏转 yaw_offset 弧度后，前方 check_dist 米走廊是否无障碍。"""
        if self._scan is None or time.monotonic() - self._scan_at > 0.5:
            return False
        scan = self._scan
        inc = float(scan.angle_increment)
        yaw_off = math.radians(self.laser_yaw_deg)
        r_min = max(0.05, float(getattr(scan, 'range_min', 0.1) or 0.1))
        c = math.cos(-yaw_offset)
        s = math.sin(-yaw_offset)
        steps = [check_dist * k / 10.0 for k in range(1, 11)]
        for i, r in enumerate(scan.ranges):
            if r <= r_min or math.isinf(r) or math.isnan(r):
                continue
            ang_base = wrap_angle((scan.angle_min + i * inc) + yaw_off)
            px = self.laser_x + r * math.cos(ang_base)
            py = r * math.sin(ang_base)
            if px < 0.0:
                continue
            # 旋到候选朝向坐标系下，检查前方走廊
            rx = px * c - py * s
            ry = px * s + py * c
            if any(math.hypot(rx - sx, ry) < self.collision_radius for sx in steps):
                return False
        return True

    def _try_avoid_obstacle(self):
        """前方被挡时扫描左右候选角度，原地转向无障碍方向并短距绕行。"""
        if getattr(self, '_seg_reverse', False) or self._pose is None:
            return False
        if time.monotonic() < self._recovery_cooldown:
            return False
        x, y, yaw = self._pose
        prefer = 1.0
        if self._seg_targets:
            tx, ty = self._seg_targets[min(self._seg_i + 2, len(self._seg_targets) - 1)]
            if wrap_angle(math.atan2(ty - y, tx - x) - yaw) < 0.0:
                prefer = -1.0
        for check_dist in (0.42, 0.32):
            for mag in (25.0, 40.0, 55.0, 75.0):
                for sgn in (prefer, -prefer):
                    deg = sgn * mag
                    if self._direction_clear(math.radians(deg), check_dist=check_dist):
                        self._recovery_yaw = wrap_angle(yaw + math.radians(deg))
                        self._recovery_until = time.monotonic() + 12.0
                        self._avoid_bypass_s = 1.8
                        self.get_logger().info(
                            f'[避障绕行] 原地转向 {deg:+.0f}° 无障碍方向前进')
                        self._announce('turn', 'recover_turn')
                        return True
        return False

    def _try_turn_recovery(self):
        if time.monotonic() < self._recovery_cooldown or self._scan_blocked(0.0, 0.0):
            return False
        x, y, yaw = self._pose
        target = self._seg_targets[-1]
        for px, py in self._seg_targets[self._seg_i:]:
            if math.hypot(px-x, py-y) >= max(.35, self.lookahead):
                target = (px, py)
                break
        heading = math.atan2(target[1]-y, target[0]-x)
        if self._seg_reverse:
            heading = wrap_angle(heading + math.pi)
        error = wrap_angle(heading-yaw)
        # 正对路线的车辆遇到障碍时等待，不任意选择别的方向绕车。
        if abs(error) < math.radians(6):
            return False
        self._recovery_yaw = heading
        self._recovery_until = time.monotonic() + 20.0
        self._avoid_bypass_s = 0.0
        self.get_logger().info(f'[转弯恢复] 沿示教方向原地转向 {math.degrees(error):.1f}°')
        self._announce('turn', 'recover_turn')
        return True

    def _tick_recover_turn(self):
        if self._avoid_drive_until > 0.0:
            if time.monotonic() >= self._avoid_drive_until or self._scan_blocked(0.14, 0.0):
                self._avoid_drive_until = 0.0
                self._recovery_cooldown = time.monotonic() + 3.0
                self._stop()
                self._state = 'drive'
                return
            self._publish(0.14, 0.0)
            return
        if self._scan_blocked(0.0, 0.0) or time.monotonic() >= self._recovery_until:
            self._stop()
            self._recovery_cooldown = time.monotonic() + 10.0
            self._stop_logged = True
            self._announce('obstacle', 'drive')
            return
        error = wrap_angle(self._recovery_yaw - self._pose[2])
        if abs(error) > math.radians(3):
            self._publish(0.0, clamp(1.5*error, -.45, .45))
            return
        if self._avoid_bypass_s > 0.0:
            self._avoid_drive_until = time.monotonic() + self._avoid_bypass_s
            self._avoid_bypass_s = 0.0
            self._stop_logged = False
            self._publish(0.14, 0.0)
            return
        self._recovery_cooldown = time.monotonic() + 10.0
        self._stop()
        self._stop_logged = False
        v, w = self._pure_pursuit(*self._pose)
        if self._scan_blocked(v, w):
            self._stop_logged = True
            self._announce('obstacle', 'drive')
        else:
            self._announce('resume', 'drive')

    # -------------------------------------------------------------- 牌堆
    def _next_route(self):
        if self._queued_route is not None:
            r = self._queued_route
            self._queued_route = None
            return r
        if not self._deck:
            self._deck = list(self.deck_routes)
            random.shuffle(self._deck)
        return self._deck.pop()

    # -------------------------------------------------------------- 主循环
    def _tick(self):
        now = time.time()
        pose = self._fetch_pose()
        self._pose = pose

        if self._state == 'done':
            self._stop()
            self._publish_status()
            return
        if self._state == 'paused':
            self._stop()
            self._publish_status()
            return
        if self._state == 'announcing':
            self._tick_announcement()
            self._publish_status()
            return
        if pose is None:
            self._stop()
            return
        if self.use_scan and (self._scan is None or time.monotonic() - self._scan_at > 1.2):
            self._stop()
            return
        if self._state == 'idle':
            if now < self._plan_next:
                return
            self._start_cycle()
        elif self._state == 'drive':
            self._tick_drive(now)
        elif self._state == 'align_start':
            self._pure_pursuit(*self._pose)
            if not self._try_turn_recovery():
                self._state = 'drive'
        elif self._state == 'recover_turn':
            self._tick_recover_turn()
        elif self._state == 'wait_event':
            self._tick_wait_event(now)
        elif self._state == 'sync_wait':
            self._tick_sync_wait(now)
        elif self._state == 'light':
            self._tick_light(now)
        elif self._state == 'final_align':
            self._tick_final_align()
        elif self._state == 'cycle_wait':
            self._tick_cycle_wait(now)
        self._publish_status()

    def _publish_status(self):
        if not hasattr(self, '_status_pub'):
            return
        msg = String()
        msg.data = json.dumps({
            'state': self._state,
            'cycle': self._cycle,
            'route': self._route['name'] if self._route else '',
            'route_idx': self._route_idx + self._seg_i,
            'route_total': len(self._route_points),
            'reverse': self._seg_reverse,
            'shuttle_requested': bool(getattr(self, '_shuttle_requested', False)),
        }, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _start_cycle(self):
        if self.max_cycles and self._cycle >= self.max_cycles:
            self.get_logger().info(f'已跑完 {self._cycle} 圈，停车退出')
            self._stop()
            self._state = 'done'
            return
        if self._pose is None:
            self.get_logger().warning('等待位姿（tf map->base_link 或 /odom）...')
            return
        self._route = self._next_route()
        first = self._route['points'][0]
        start_idx = 0
        if self.args.resume_nearest:
            pts = self._route['points']
            start_idx = min(
                range(len(pts)),
                key=lambda i: math.hypot(pts[i]['x'] - self._pose[0],
                                         pts[i]['y'] - self._pose[1]))
            d_near = math.hypot(pts[start_idx]['x'] - self._pose[0],
                                pts[start_idx]['y'] - self._pose[1])
            self.get_logger().info(
                f'[续跑] 从最近路径点 idx={start_idx}/{len(pts)} (偏差 {d_near:.2f}m) 继续')
        elif math.hypot(self._pose[0] - first['x'], self._pose[1] - first['y']) > 0.30:
            self.get_logger().error('车辆距离路线起点超过 0.30m，请先回到录制起点')
            self._state = 'done'
            self._stop()
            return
        self._route_points = self._route['points']
        self._route_events = sorted(self._route['events'],
                                    key=lambda e: e.get('t', 0.0))
        self._route_idx = start_idx
        self._event_i = 0
        # 若本轮是接驳打车派发，保持 _shuttle_requested=True 直到本圈结束；否则关闭
        if not self._shuttle_requested or not any(
                ev.get('type') == 'shuttle' for ev in self._route_events):
            self._shuttle_requested = False
        if start_idx > 0:
            t_start = float(self._route_points[start_idx].get('t', 0.0))
            while self._event_i < len(self._route_events):
                ev = self._route_events[self._event_i]
                if ('path_index' in ev and int(ev['path_index']) < start_idx) or (
                        'path_index' not in ev and float(ev.get('t', 0.0)) < t_start):
                    self._event_i += 1
                else:
                    break
        self._active_speed = None
        self._cycle += 1
        self._t0 = time.time()
        self._final_yaw = float(self._route_points[-1].get('yaw', 0.0))
        self.get_logger().info(
            f'[第 {self._cycle} 圈] 抽到 {self._route["name"]}：'
            f'{len(self._route_points)} 点，{len(self._route_events)} 事件')
        self._build_segment()
        self._announce('reverse' if self._seg_reverse else 'start',
                       'align_start' if self.args.align_start else 'drive')

    def _build_segment(self):
        """从当前 _route_idx 起，按 reverse 标志取一段连续的路径点。"""
        pts = self._route_points
        if self._route_idx >= len(pts):
            self._seg_targets = []
            return
        rev = bool(pts[self._route_idx].get('reverse', False))
        self._seg_reverse = rev
        seg = []
        spds = []
        i = self._route_idx
        while i < len(pts) and bool(pts[i].get('reverse', False)) == rev:
            seg.append((float(pts[i]['x']), float(pts[i]['y'])))
            spds.append(float(pts[i].get('v', 0.0)))
            i += 1
        self._seg_targets = seg
        self._seg_speeds = spds
        self._seg_i = 0
        self.get_logger().info(
            f'[分段] {"倒车" if rev else "前进"} {len(seg)} 点 '
            f'(起点 idx={self._route_idx})')

    # -------------------------------------------------------------- 行驶
    def _tick_drive(self, now):
        if self._pose is None:
            self._stop()
            return
        if not self._seg_targets:
            self._advance_segment(now)
            return
        x, y, yaw = self._pose
        v, w = self._pure_pursuit(x, y, yaw)
        # 先判断段尾，允许在末点容差内停车并切换方向。
        seg_tol = REV_WP_TOL_M if self._seg_reverse else WP_TOL_M
        if self._pose is not None and self._seg_targets and self._seg_i >= len(self._seg_targets) - 2:
            tx, ty = self._seg_targets[-1]
            if math.hypot(tx - self._pose[0], ty - self._pose[1]) <= seg_tol:
                self._route_idx += len(self._seg_targets)
                self._advance_segment(now)
                return
        blocked = self._scan_blocked(v, w)
        if (blocked or self._front_sector_close()) and self._try_turn_recovery():
            return
        if blocked:
            self._stop()
            self._clear_since = None
            if self._blocked_since is None:
                self._blocked_since = time.monotonic()
            elif time.monotonic() - self._blocked_since >= 1.5 and self._try_avoid_obstacle():
                self._blocked_since = None
                return
            if not self._stop_logged:
                self._stop_logged = True
                self.get_logger().warning(
                    f'预计行驶弧线 {SCAN_STOP_DIST:.2f} m 内有障碍，刹停等待')
                self._announce('obstacle', 'drive')
            return
        self._blocked_since = None
        if self._stop_logged:
            self._stop()
            if self._clear_since is None:
                self._clear_since = time.monotonic()
            if time.monotonic() - self._clear_since < 0.4:
                return
            self._stop_logged = False
            self._clear_since = None
            self._announce('resume', 'drive')
            return
        self._stop_logged = False
        if self._pose is None:
            self._stop()
            return
        x, y, yaw = self._pose
        if not self._seg_targets:
            # 当前段走完：推进到下一段或到达终点
            self._advance_segment(now)
            return

        # 事件点按路径进度和空间距离触发。
        if self._maybe_trigger_event(now):
            return

        # 到达当前子段末点？（必须已走到接近段尾，防止回环路经过终点附近时提前跳段）
        if self._seg_i >= max(0, len(self._seg_targets) - 2):
            tx, ty = self._seg_targets[-1]
            if math.hypot(tx - x, ty - y) <= seg_tol:
                self._route_idx += len(self._seg_targets)
                self._advance_segment(now)
                return

        self._publish(v, w)

    def _advance_segment(self, now):
        if self._route_idx >= len(self._route_points):
            self._stop()
            self._state = 'final_align'
            return
        self._build_segment()
        self._announce('reverse' if self._seg_reverse else 'resume', 'drive')

    def _seg_index_for_pose(self, x, y):
        """在局部前向窗口内找最近点索引，防止自交回环路线跨圈跳段。"""
        if self._seg_i >= len(self._seg_targets):
            return len(self._seg_targets) - 1
        end_i = min(len(self._seg_targets), self._seg_i + 15)
        best_i, best_d = self._seg_i, 1e9
        for i in range(self._seg_i, end_i):
            px, py = self._seg_targets[i]
            d = math.hypot(px - x, py - y)
            if d < best_d:
                best_d, best_i = d, i
        return best_i

    def _pure_pursuit(self, x, y, yaw):
        seg = self._seg_targets
        rev = self._seg_reverse
        fwd_cap = self._active_speed if self._active_speed is not None else self.max_speed
        speed_cap = self.reverse_speed if rev else fwd_cap

        # 1) 找视距点
        i0 = self._seg_index_for_pose(x, y)
        self._seg_i = i0
        use_rec = (
            not rev
            and self._active_speed is None
            and (getattr(getattr(self, 'args', None), 'use_recorded_speed', False)
                 or bool((getattr(self, '_route', None) or {}).get('use_recorded_speed', False)))
        )
        spds = getattr(self, '_seg_speeds', None)
        if use_rec and spds and i0 < len(spds):
            win = [s for s in spds[max(0, i0 - 2):min(len(spds), i0 + 3)] if s > 0.03]
            if win:
                speed_cap = clamp(sum(win) / len(win), 0.10, 0.50)
        look = max(MIN_LOOKAHEAD, self.lookahead * speed_cap / max(self.max_speed, 1e-3))
        look = max(look, MIN_LOOKAHEAD)
        target = None
        for i in range(i0, len(seg)):
            px, py = seg[i]
            d = math.hypot(px - x, py - y)
            if d >= look:
                target = (px, py)
                break
        if target is None:
            target = seg[-1]

        # 2) 横向误差 / 航向误差
        dx, dy = target[0] - x, target[1] - y
        dist = math.hypot(dx, dy)
        if rev:
            # 倒车：车尾朝目标，目标方位角相对车头要反 180°
            target_yaw = math.atan2(-dy, -dx)
            v = -speed_cap
        else:
            target_yaw = math.atan2(dy, dx)
            v = speed_cap

        # 航向纠偏：大偏差时先原地转向对准；中偏差平滑降速，消除 20° 阶跃顿挫
        heading_err = wrap_angle(target_yaw - yaw)
        abs_err = abs(heading_err)
        if abs_err > math.radians(50.0):
            v = 0.0
            w = clamp(K_HEADING * heading_err, -1.5, 1.5)
            return v, w

        k_heading = K_HEADING * max(0.8, abs(v) / max(self.max_speed, 1e-3))
        w = clamp(k_heading * heading_err, -1.5, 1.5)
        if abs_err > math.radians(15.0):
            t_err = (abs_err - math.radians(15.0)) / math.radians(35.0)
            v *= max(0.45, 1.0 - 0.55 * t_err)

        # 仅在接近本段终点（< 0.25m）时减速收尾，避免因 lookahead=0.24m 导致全程被打 7 折
        end_dist = math.hypot(seg[-1][0] - x, seg[-1][1] - y)
        if end_dist < 0.25:
            scale = clamp(end_dist / 0.25, 0.45, 1.0)
            mag = max(abs(v) * scale, min(abs(v), 0.04 if rev else 0.09))
            v = math.copysign(mag, v)
        elif not rev and abs(v) > 1e-4:
            v = max(v, 0.09)

        # 速度斜坡平滑（每次控制周期最多变化 0.025 m/s），消除电机一下一下的顿挫
        last_v = getattr(self, '_last_v_cmd', v)
        if (v >= 0.0 and last_v >= 0.0) or (v <= 0.0 and last_v <= 0.0):
            dv = clamp(v - last_v, -0.025, 0.025)
            v = last_v + dv
        self._last_v_cmd = v

        return v, w

    # -------------------------------------------------------------- 事件
    def _maybe_trigger_event(self, now):
        """按事件点距离和路径索引触发。返回 True 表示本 tick 已接管控制。"""
        if self._event_i >= len(self._route_events) or self._pose is None:
            return False
        x, y, _ = self._pose
        ev = self._route_events[self._event_i]
        if 'path_index' in ev and self._route_idx + self._seg_i < int(ev['path_index']) - 2:
            return False
        el = math.hypot(float(ev.get('x', x)) - x,
                        float(ev.get('y', y)) - y)
        # 仅按空间距离触发（去掉时间轴兜底，避免低速回放时落后 8s 导致后续事件提前误触发）
        if el > 0.18:
            return False
        self._event_i += 1
        etype = ev.get('type', 'dwell')
        if etype == 'parallel_start':
            if not (self._route and self._route.get('use_recorded_speed', False)):
                self._active_speed = self.parallel_speed
            self.get_logger().info(
                f'[并行] 进入并行区间 @ ({x:.2f},{y:.2f})')
            wait_s = float(ev.get('wait_s', 0.0))
            speech_key = ev.get('speech') or ''
            if wait_s > 0.0 or speech_key:
                self._stop()
                self._state = 'wait_event'
                self._deadline = now + max(0.0, wait_s)
                if wait_s > 0.0:
                    self.get_logger().info(
                        f'[并行] 停车等待 {wait_s:g}s @ ({x:.2f},{y:.2f})')
                if speech_key and speech_key in self._speech_clips:
                    self._announce(speech_key, 'wait_event')
                return True
            return False
        if etype == 'overtake_start':
            if not (self._route and self._route.get('use_recorded_speed', False)):
                self._active_speed = self.overtake_speed
            self.get_logger().info(
                f'[超车] 进入超车/被超区间 @ ({x:.2f},{y:.2f})')
            return False
        if etype == 'normal_speed':
            self._active_speed = None
            self.get_logger().info(
                f'[常速] 恢复默认速度 {self.max_speed:.2f} m/s @ ({x:.2f},{y:.2f})')
            return False

        if etype == 'shuttle' and not getattr(self, '_shuttle_requested', False):
            self.get_logger().info(f'[接驳] 接驳点无行人打车，不停靠直接通过 @ ({x:.2f},{y:.2f})')
            return False

        wait_s = float(ev.get('wait_s', EVENT_DEFAULT_WAIT.get(etype, 3.0)))
        self._stop()
        if etype == 'traffic_light':
            self._state = 'light'
            self._deadline = now + self.light_timeout
            self._next_ask = now
            self.get_logger().info(
                f'[红绿灯] 刹车等待，模式={self.light_mode} '
                f'超时 {self.light_timeout:g}s 后保持停车')
            self._announce('light_wait', 'light')
        elif etype == 'sync_wait':
            self._state = 'sync_wait'
            limit = self.sync_timeout if self.peer_id else min(wait_s, self.sync_timeout)
            self._deadline = now + limit
            self.get_logger().info(
                f'[双车同步] 刹停等待（peer={self.peer_id or "无"}，最长 {limit:g}s）@ ({x:.2f},{y:.2f})')
        else:
            self._state = 'wait_event'
            self._deadline = now + wait_s
            self.get_logger().info(
                f'[事件] {etype} 刹停 {wait_s:g}s @ ({x:.2f},{y:.2f})')
            speech_key = ev.get('speech') or etype
            if speech_key in self._speech_clips:
                self._announce(speech_key, 'wait_event')
        return True

    def _tick_wait_event(self, now):
        self._stop()
        if now >= self._deadline:
            self.get_logger().info('[事件] 等待结束，继续')
            self._state = 'drive'

    def _tick_sync_wait(self, now):
        self._stop()
        if self.peer_id and self._peer_pose is not None and self._pose is not None:
            px, py, pstamp = self._peer_pose
            sx, sy, _ = self._pose
            if now - pstamp <= 1.5 and math.hypot(px - sx, py - sy) <= self.sync_radius:
                self.get_logger().info(
                    f'[双车同步] 对车 {self.peer_id} 已到达附近（{math.hypot(px - sx, py - sy):.2f} m），同步出发')
                self._state = 'drive'
                return
        if now >= self._deadline:
            self.get_logger().warning('[双车同步] 等待超时，直接放行')
            self._state = 'drive'

    # -------------------------------------------------------------- 红绿灯
    def _tick_light(self, now):
        self._stop()
        if now >= self._deadline:
            self.get_logger().info('[红绿灯] 判断为绿灯，自动放行')
            self._state = 'drive'
            return
        if now < self._next_ask:
            return
        self._next_ask = now + LIGHT_POLL_S

        if self.light_mode == 'mock':
            self.get_logger().info('[红绿灯] mock 模式直接放行')
            self._state = 'drive'
            return

        img = self._image
        if img is None or time.monotonic() - self._image_at > 1.0:
            self.get_logger().warning('[红绿灯] 还没有 /image 帧，稍后重试')
            return

        started = time.time()
        if self.light_mode == 'hsv':
            verdict = recognize_traffic_light_hsv(img)
        else:
            verdict = recognize_traffic_light(img)
        dt = time.time() - started
        self.get_logger().info(f'[红绿灯] {verdict}（{dt:.1f}s）')
        if verdict == 'GREEN':
            self.get_logger().info('[红绿灯] 绿灯，放行')
            self._announce('green', 'drive')
            return
        # 非绿灯：等下一次轮询（下一个 LIGHT_POLL_S 周期）
        self._next_ask = time.time() + LIGHT_POLL_S

    # -------------------------------------------------------------- 终点
    def _tick_final_align(self):
        if self._pose is None:
            self._stop()
            return
        if self._scan_blocked(0.0, 0.0):
            self._stop()
            return
        x, y, yaw = self._pose
        err = wrap_angle(self._final_yaw - yaw)
        if abs(err) <= YAW_TOL_RAD:
            self._stop()
            self._shuttle_requested = False
            self.get_logger().info(
                f'[终点] 对准完成 yaw={yaw:.2f}（目标 {self._final_yaw:.2f}）')
            if self.max_cycles and self._cycle >= self.max_cycles:
                self._announce('charging', 'done')
                return
            self._deal_next = time.time() + self.cycle_wait
            self.get_logger().info(
                f'[循环] 正在无线充电，停车等待 {self.cycle_wait:g}s 后抽下一条路线')
            self._announce('charging', 'cycle_wait')
            return
        # 原地转向对齐终点朝向
        w = clamp(2.0 * err, -1.2, 1.2)
        self._publish(0.0, w)

    def _tick_cycle_wait(self, now):
        self._stop()
        if now >= self._deal_next:
            self._plan_next = now
            self._state = 'idle'


def parse_args(argv):
    ap = argparse.ArgumentParser(description='示教闭环回放 + 循环调度器')
    ap.add_argument('--routes-dir', default='demo_teach/routes',
                    help='路线 JSON 目录，默认 demo_teach/routes')
    ap.add_argument('--pose-source', choices=('tf', 'odom'), default='tf')
    ap.add_argument('--light-mode', choices=('doubao', 'hsv', 'mock'),
                    default='doubao')
    ap.add_argument('--light-timeout', type=float, default=37.0,
                    help='红绿灯最长等待（秒），默认 37s，超时自动放行')
    ap.add_argument('--announce', action='store_true', help='通过小车扬声器先播报再执行')
    ap.add_argument('--align-start', action='store_true', help='起步前先沿下一段示教方向原地对准')
    ap.add_argument('--resume-nearest', action='store_true', help='从当前位置最近的路线点继续演示')
    ap.add_argument('--route', default='', help='指定首圈直接运行的路线文件名（例如 route_4.json）')
    ap.add_argument('--audio-dir', default='demo_teach/audio', help='预合成播报 WAV 目录')
    ap.add_argument('--cycle-wait', type=float, default=15.0,
                    help='一圈结束后的停车等待（秒），默认 15')
    ap.add_argument('--max-speed', type=float, default=0.30)
    ap.add_argument('--reverse-speed', type=float, default=0.15)
    ap.add_argument('--use-recorded-speed', action='store_true',
                    help='按录制时各路径点的实时速度 v 回放（适合跟车/并行/超车场景）')
    ap.add_argument('--parallel-speed', type=float, default=0.24,
                    help='parallel_start 事件区间的巡航速度（m/s）')
    ap.add_argument('--overtake-speed', type=float, default=0.36,
                    help='overtake_start 事件区间的超车速度（m/s）')
    ap.add_argument('--lookahead', type=float, default=0.24)
    ap.add_argument('--laser-yaw-deg', type=float, default=158.0,
                    help='laser_link 相对 base_link 的安装偏航角（度），默认 158.0')
    ap.add_argument('--laser-x', type=float, default=0.10,
                    help='雷达相对 base_link 的前向偏移（米），与静态TF一致')
    ap.add_argument('--collision-radius', type=float, default=0.13,
                    help='碰撞检测足迹半径（米），默认底盘半径0.10加余量0.03')
    ap.add_argument('--peer-id', default='',
                    help='同网对车 robot_id（例如 robot2）；设置后在 sync_wait 点等对车靠近')
    ap.add_argument('--peers-topic', default='/peers/poses',
                    help='多车共享位姿话题，默认 /peers/poses')
    ap.add_argument('--sync-radius', type=float, default=0.80,
                    help='sync_wait 触发放行的两车距离阈值（m），默认 0.80')
    ap.add_argument('--sync-timeout', type=float, default=12.0,
                    help='sync_wait 最长等待（秒），超时放行，默认 12.0')
    dock_grp = ap.add_mutually_exclusive_group()
    dock_grp.add_argument('--fixed-dock', dest='fixed_dock', action='store_true',
                          default=True, help='所有路线结尾统一执行固化倒车入库（默认开）')
    dock_grp.add_argument('--no-fixed-dock', dest='fixed_dock', action='store_false',
                          help='关闭固化倒车入库，按各路线原样结尾')
    grp = ap.add_mutually_exclusive_group()
    grp.add_argument('--use-scan', dest='use_scan', action='store_true',
                     default=True, help='用 /scan 前方障碍刹停（默认开）')
    grp.add_argument('--no-scan', dest='use_scan', action='store_false',
                     help='关闭 /scan 障碍刹停')
    ap.add_argument('--cycles', type=int, default=0, help='跑几圈；0=无限')
    return ap.parse_known_args(argv)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    args, ros_args = parse_args(argv)
    rclpy.init(args=['--ros-args'] + ros_args if ros_args else None,
               signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = TeachPlayer(args)
        while rclpy.ok() and node._state != 'done':
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node._stop()
            node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
