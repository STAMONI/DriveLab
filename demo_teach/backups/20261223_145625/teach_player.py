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
    直到 GREEN 或 --light-timeout 超时放行；hsv 本地颜色；mock 直接放行；
  - 到达终点对准 yaw 后刹停，等 --cycle-wait（默认 15 s）再抽下一条。

安全：默认检查 /scan，前方 0.30 m 有障碍就刹停（--no-scan 关闭）。
"""

import argparse
import glob
import json
import math
import os
import random
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener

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
LIGHT_POLL_S = 2.0             # 豆包每 2 s 问一次
EVENT_DEFAULT_WAIT = {
    'pickup': 5.0, 'dropoff': 3.0, 'shuttle': 20.0, 'dwell': 3.0,
    'traffic_light': 10.0,
}
K_HEADING = 2.4                # 航向纠偏 P 增益（窄车道需更紧跟）
K_LOOKAHEAD = 1.2              # 视距自适应：v * lookahead
MIN_LOOKAHEAD = 0.16
KP_W = 0.5                     # 差速修正角速度增益
WP_TOL_M = 0.10                # 到达终点位置容差
YAW_TOL_RAD = math.radians(8.0)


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


def load_routes(routes_dir):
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
        events = doc.get('events') or []
        routes.append({
            'name': os.path.basename(p),
            'points': pts,
            'events': events,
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
        self.use_scan = bool(args.use_scan)
        self.max_cycles = int(args.cycles)
        self.peer_id = str(args.peer_id or '').strip()
        self.sync_radius = float(args.sync_radius)
        self.sync_timeout = float(args.sync_timeout)
        self.peers_topic = str(args.peers_topic or '/peers/poses').strip()

        self.routes = load_routes(args.routes_dir)
        if not self.routes:
            raise SystemExit(f'没有可用路线：{args.routes_dir}/route_*.json')
        self.get_logger().info(
            f'载入 {len(self.routes)} 条路线：'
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
        self._scan = None
        self.create_subscription(Image, '/image', self._on_image,
                                 qos_profile_sensor_data)
        if self.use_scan:
            self.create_subscription(LaserScan, '/scan', self._on_scan,
                                     qos_profile_sensor_data)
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
        self._seg_i = 0            # 当前跟踪到的路径点下标
        self._final_yaw = None
        self._t0 = time.time()     # 当前圈开始时间（事件时间轴基准）

        self._plan_next = time.time() + 1.0
        self._start_time = time.time()
        self._deal_next = 0.0
        self._stop_logged = False
        self._timer = self.create_timer(0.05, self._tick)

    # -------------------------------------------------------------- 订阅
    def _on_odom(self, msg):
        p = msg.pose.pose
        self._odom_pose = (float(p.position.x), float(p.position.y),
                           yaw_from_quaternion(p.orientation))

    def _on_image(self, msg):
        try:
            self._image = ros_image_to_bgr(msg)
        except Exception:  # noqa: BLE001
            self._image = None

    def _on_scan(self, msg):
        self._scan = msg

    def _on_peers(self, msg):
        items = getattr(msg, 'peers', None)
        if items is None:
            items = getattr(msg, 'poses', ())
        for pp in items:
            if getattr(pp, 'robot_id', '') == self.peer_id:
                p = pp.pose.pose.position
                self._peer_pose = (float(p.x), float(p.y), time.time())
                break

    def _fetch_pose(self):
        if self.pose_source == 'odom':
            return self._odom_pose
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
        except Exception:  # noqa: BLE001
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

    def _scan_blocked(self):
        if not self.use_scan or self._scan is None or self._seg_reverse:
            return False
        scan = self._scan
        inc = float(scan.angle_increment)
        fov = math.radians(SCAN_FOV_DEG)
        yaw_off = math.radians(self.laser_yaw_deg)
        r_min = max(0.05, float(getattr(scan, 'range_min', 0.1) or 0.1))
        for i, r in enumerate(scan.ranges):
            if r <= r_min or math.isinf(r) or math.isnan(r):
                continue
            ang_base = wrap_angle((scan.angle_min + i * inc) + yaw_off)
            if abs(ang_base) <= fov and r < SCAN_STOP_DIST:
                return True
        return False

    # -------------------------------------------------------------- 牌堆
    def _next_route(self):
        if not self._deck:
            self._deck = list(self.routes)
            random.shuffle(self._deck)
        return self._deck.pop()

    # -------------------------------------------------------------- 主循环
    def _tick(self):
        now = time.time()
        pose = self._fetch_pose()
        if pose is not None:
            self._pose = pose

        if self._state == 'done':
            self._stop()
            return
        if self._state == 'idle':
            if now < self._plan_next:
                return
            self._start_cycle()
        elif self._state == 'drive':
            self._tick_drive(now)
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
        self._route_points = self._route['points']
        self._route_events = sorted(self._route['events'],
                                    key=lambda e: e.get('t', 0.0))
        self._route_idx = 0
        self._event_i = 0
        self._active_speed = None
        self._cycle += 1
        self._t0 = time.time()
        self._final_yaw = float(self._route_points[-1].get('yaw', 0.0))
        self.get_logger().info(
            f'[第 {self._cycle} 圈] 抽到 {self._route["name"]}：'
            f'{len(self._route_points)} 点，{len(self._route_events)} 事件')
        self._build_segment()
        self._state = 'drive'

    def _build_segment(self):
        """从当前 _route_idx 起，按 reverse 标志取一段连续的路径点。"""
        pts = self._route_points
        if self._route_idx >= len(pts):
            self._seg_targets = []
            return
        rev = bool(pts[self._route_idx].get('reverse', False))
        self._seg_reverse = rev
        seg = []
        i = self._route_idx
        while i < len(pts) and bool(pts[i].get('reverse', False)) == rev:
            seg.append((float(pts[i]['x']), float(pts[i]['y'])))
            i += 1
        self._seg_targets = seg
        self._seg_i = 0
        self.get_logger().info(
            f'[分段] {"倒车" if rev else "前进"} {len(seg)} 点 '
            f'(起点 idx={self._route_idx})')

    # -------------------------------------------------------------- 行驶
    def _tick_drive(self, now):
        if self._scan_blocked():
            self._stop()
            if not self._stop_logged:
                self._stop_logged = True
                self.get_logger().warning(
                    f'前方 {SCAN_STOP_DIST:.2f} m 有障碍，刹停等待')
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

        # 事件点优先判断（到点或时间轴到点就停）
        if self._maybe_trigger_event(now):
            return

        # 到达当前子段末点？（必须已走到接近段尾，防止回环路经过终点附近时提前跳段）
        if self._seg_i >= max(0, len(self._seg_targets) - 8):
            tx, ty = self._seg_targets[-1]
            if math.hypot(tx - x, ty - y) <= WP_TOL_M:
                self._route_idx += len(self._seg_targets)
                self._advance_segment(now)
                return

        v, w = self._pure_pursuit(x, y, yaw)
        self._publish(v, w)

    def _advance_segment(self, now):
        if self._route_idx >= len(self._route_points):
            self._stop()
            self._state = 'final_align'
            return
        self._build_segment()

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
        look = max(MIN_LOOKAHEAD, self.lookahead * speed_cap / max(self.max_speed, 1e-3))
        look = max(look, MIN_LOOKAHEAD)
        i0 = self._seg_index_for_pose(x, y)
        self._seg_i = i0
        target = None
        for i in range(i0, len(seg)):
            px, py = seg[i]
            d = math.hypot(px - x, py - y)
            if d >= look:
                target = (px, py)
                self._seg_i = i
                break
        if target is None:
            target = seg[-1]
            self._seg_i = len(seg) - 1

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

        # 航向纠偏：大偏差时先原地转向对准，避免窄车道切内弯/甩外弯蹭墙
        heading_err = wrap_angle(target_yaw - yaw)
        if abs(heading_err) > math.radians(40.0):
            v = 0.0
            w = clamp(K_HEADING * heading_err, -1.5, 1.5)
            return v, w

        k_heading = K_HEADING * max(0.8, abs(v) / max(self.max_speed, 1e-3))
        w = clamp(k_heading * heading_err, -1.5, 1.5)
        if abs(heading_err) > math.radians(20.0):
            v *= 0.55

        # 距离越近越慢
        if dist < 0.35:
            scale = clamp(dist / 0.35, 0.45, 1.0)
            v = math.copysign(abs(v) * scale, v)

        return v, w

    # -------------------------------------------------------------- 事件
    def _maybe_trigger_event(self, now):
        """按事件点距离触发（时间轴只作兜底）。返回 True 表示本 tick 已接管控制。"""
        if self._event_i >= len(self._route_events) or self._pose is None:
            return False
        x, y, _ = self._pose
        ev = self._route_events[self._event_i]
        el = math.hypot(float(ev.get('x', x)) - x,
                        float(ev.get('y', y)) - y)
        # 仅按空间距离触发（去掉时间轴兜底，避免低速回放时落后 8s 导致后续事件提前误触发）
        if el > 0.35:
            return False
        self._event_i += 1
        etype = ev.get('type', 'dwell')
        if etype == 'parallel_start':
            self._active_speed = self.parallel_speed
            self.get_logger().info(
                f'[并行] 切换并行速度 {self.parallel_speed:.2f} m/s @ ({x:.2f},{y:.2f})')
            return False
        if etype == 'overtake_start':
            self._active_speed = self.overtake_speed
            self.get_logger().info(
                f'[超车] 切换超车速度 {self.overtake_speed:.2f} m/s @ ({x:.2f},{y:.2f})')
            return False
        if etype == 'normal_speed':
            self._active_speed = None
            self.get_logger().info(
                f'[常速] 恢复默认速度 {self.max_speed:.2f} m/s @ ({x:.2f},{y:.2f})')
            return False

        wait_s = float(ev.get('wait_s', EVENT_DEFAULT_WAIT.get(etype, 3.0)))
        self._stop()
        if etype == 'traffic_light':
            self._state = 'light'
            self._deadline = now + self.light_timeout
            self._next_ask = now
            self.get_logger().info(
                f'[红绿灯] 刹车等待，模式={self.light_mode} '
                f'超时 {self.light_timeout:g}s')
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
            self.get_logger().warning(
                f'[红绿灯] 超时 {self.light_timeout:g}s，放行')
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
        if img is None:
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
            self._state = 'drive'
            return
        # 非绿灯：等下一次轮询（下一个 LIGHT_POLL_S 周期）
        self._next_ask = time.time() + LIGHT_POLL_S

    # -------------------------------------------------------------- 终点
    def _tick_final_align(self):
        self._stop()
        if self._pose is None:
            return
        x, y, yaw = self._pose
        err = wrap_angle(self._final_yaw - yaw)
        if abs(err) <= YAW_TOL_RAD:
            self.get_logger().info(
                f'[终点] 对准完成 yaw={yaw:.2f}（目标 {self._final_yaw:.2f}）')
            self._state = 'cycle_wait'
            self._deal_next = time.time() + self.cycle_wait
            self.get_logger().info(
                f'[循环] 停车等待 {self.cycle_wait:g}s 后抽下一条路线')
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
    ap.add_argument('--light-timeout', type=float, default=15.0,
                    help='红绿灯最长等待（秒），超时放行')
    ap.add_argument('--cycle-wait', type=float, default=15.0,
                    help='一圈结束后的停车等待（秒），默认 15')
    ap.add_argument('--max-speed', type=float, default=0.18)
    ap.add_argument('--reverse-speed', type=float, default=0.10)
    ap.add_argument('--parallel-speed', type=float, default=0.14,
                    help='parallel_start 事件区间的巡航速度（m/s）')
    ap.add_argument('--overtake-speed', type=float, default=0.22,
                    help='overtake_start 事件区间的超车速度（m/s）')
    ap.add_argument('--lookahead', type=float, default=0.22)
    ap.add_argument('--laser-yaw-deg', type=float, default=158.0,
                    help='laser_link 相对 base_link 的安装偏航角（度），默认 158.0')
    ap.add_argument('--peer-id', default='',
                    help='同网对车 robot_id（例如 robot2）；设置后在 sync_wait 点等对车靠近')
    ap.add_argument('--peers-topic', default='/peers/poses',
                    help='多车共享位姿话题，默认 /peers/poses')
    ap.add_argument('--sync-radius', type=float, default=0.80,
                    help='sync_wait 触发放行的两车距离阈值（m），默认 0.80')
    ap.add_argument('--sync-timeout', type=float, default=12.0,
                    help='sync_wait 最长等待（秒），超时放行，默认 12.0')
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
    rclpy.init(args=['--ros-args'] + ros_args if ros_args else None)
    node = None
    try:
        node = TeachPlayer(args)
        rclpy.spin(node)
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
