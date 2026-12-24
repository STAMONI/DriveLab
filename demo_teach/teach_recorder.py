#!/usr/bin/env python3
"""遥控示教录制脚本（ROS 2 Node）。

用法：
    ros2 run ...  # 本文件独立运行：
    python3 demo_teach/teach_recorder.py --pose-source tf --dist-step 0.12
    python3 demo_teach/teach_recorder.py --out demo_teach/routes/route_3.json --pose-source odom

一边用 teleop_twist_keyboard 遥控，一边在终端按单键打事件点：
    r  红绿灯     traffic_light,  wait_s=10.0
    p  环岛取货   pickup,         wait_s=5.0
    d  送货点     dropoff,        wait_s=3.0
    s  接驳停靠   shuttle,        wait_s=20.0
    g  并行开始   parallel_start, wait_s=0.0（不停车，切并行速度）
    o  超车开始   overtake_start, wait_s=0.0（不停车，切超车速度）
    n  恢复常速   normal_speed,   wait_s=0.0（不停车，恢复默认速度）
    w  双车同步点 sync_wait,      wait_s=10.0（停车等对车靠近或超时）
    q / Ctrl+C  保存 JSON 并退出

记录的位姿来自 --pose-source（默认 tf：map -> base_link；odom 则订阅 /odom，
注意 /odom 是开机累计里程，不能当绝对位姿）。速度方向来自 /cmd_vel：
v >= -0.02 记前进（reverse=False），v < -0.02 记倒车（reverse=True）。

静止自动识别兜底：原地静止超过 2.5 秒后重新起步，且 0.35 m 内没有手动打标，
就按实际停留秒数自动补一条 dwell 事件（type=dwell, wait_s=停留秒数）。

输出 JSON：
    {
      "version": 1,
      "created_at": "...",
      "pose_source": "tf",
      "dist_step": 0.12,
      "angle_step_deg": 10.0,
      "points": [{"x":..,"y":..,"yaw":..,"reverse":bool,"t":..}, ...],
      "events": [{"type":..,"x":..,"y":..,"yaw":..,"t":..,"wait_s":..,"index":int}, ...]
    }
其中 points[i].t 是相对 t0 的秒数，events[i].t 与之同一时间轴。
"""

import argparse
import json
import math
import os
import select
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

# ------------------------------------------------------------------ 常量
REVERSE_V_THRESHOLD = -0.02      # v >= -0.02 前进；v < -0.02 倒车
STILL_DWELL_LIMIT_S = 2.5        # 静止超过 2.5 s 视为一次停留
STILL_NEAR_M = 0.35              # 自动 dwell 与手动事件的最小间距
STILL_MOVE_TOL_M = 0.05          # 位移超过该值视为“已起步”
MANUAL_EVENTS = {
    'r': ('traffic_light', 10.0),
    'p': ('pickup', 5.0),
    'd': ('dropoff', 3.0),
    's': ('shuttle', 20.0),
    'g': ('parallel_start', 0.0),
    'o': ('overtake_start', 0.0),
    'n': ('normal_speed', 0.0),
    'w': ('sync_wait', 10.0),
}


def wrap_angle(a):
    """归一化到 (-pi, pi]。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _is_windows():
    return os.name == 'nt'


def _termios_supported():
    """Linux/macOS 且有 tty 时才用 termios + select 非阻塞单键读取。"""
    if _is_windows():
        return False
    if not sys.stdin.isatty():
        return False
    try:
        import termios  # noqa: F401
        import tty  # noqa: F401
    except ImportError:
        return False
    return True


class KeyReader:
    """终端单键非阻塞读取；Windows 下做兼容降级（无 raw 模式，只读换行）。"""

    def __init__(self):
        self._fd = None
        self._old = None
        self._enabled = False

    def open(self):
        if not _termios_supported():
            return
        import termios
        import tty
        self._fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        self._enabled = True

    def close(self):
        if not self._enabled:
            return
        import termios
        try:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)
        except Exception:  # noqa: BLE001 - 恢复终端失败不影响退出
            pass
        self._enabled = False

    def poll(self):
        """返回当前可读字符（可能是空字符串）。非 tty/Windows 下返回空串。"""
        if not self._enabled:
            return ''
        try:
            ready, _, _ = select.select([sys.stdin], [], [], 0.0)
        except (ValueError, OSError):
            return ''
        if not ready:
            return ''
        try:
            return sys.stdin.read(1) or ''
        except Exception:  # noqa: BLE001
            return ''


class TeachRecorder(Node):
    def __init__(self, args):
        super().__init__('teach_recorder')
        self.args = args
        self.pose_source = args.pose_source
        self.dist_step = float(args.dist_step)
        self.angle_step = math.radians(float(args.angle_step_deg))

        self.out_path = args.out or self._auto_out_path()

        self.points = []
        self.events = []
        self._t0 = None
        self._last_point = None        # (x, y, yaw) or None
        self._last_v = 0.0
        self._last_cmd_stamp = 0.0
        self._last_odom_v = 0.0
        self._last_odom_stamp = 0.0
        self._last_pose = None         # (x, y, yaw, stamp)
        self._pose_stamp = 0.0
        self._start_wall = time.time()
        self._warned_no_pose = False

        # 静止 dwell 探测：静止起点 / 当前位置
        self._still_since = None
        self._still_pose = None

        self._cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self._on_cmd_vel, 10)
        # 无论 tf 还是 odom 模式，都订阅 /odom 以便蓝牙手柄遥控时读取真实线速度方向
        self._pose_sub = self.create_subscription(
            Odometry, '/odom', self._on_odom, 20)
        if self.pose_source == 'odom':
            self._tf_buffer = None
            self._tf_listener = None
        else:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)

        self._timer = self.create_timer(0.05, self._on_timer)
        self._keys = KeyReader()
        self._keys.open()

        self.get_logger().info(
            f'示教录制启动：pose_source={self.pose_source} '
            f'dist_step={self.dist_step:.2f}m angle_step={args.angle_step_deg:.1f}° '
            f'-> {self.out_path}')
        self.get_logger().info(
            '单键事件：r=红绿灯(10s) p=环岛取货(5s) d=送货点(3s) s=接驳停靠(20s) '
            'w=同步 g=并行 o=超车 n=常速 q=保存退出')

    # -------------------------------------------------------------- 输出路径
    def _auto_out_path(self):
        routes_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                  'routes')
        os.makedirs(routes_dir, exist_ok=True)
        for i in range(1, 6):
            path = os.path.join(routes_dir, f'route_{i}.json')
            if not os.path.exists(path):
                return path
        # 1..5 都在就继续往 6 排，不覆盖已有文件
        i = 6
        while True:
            path = os.path.join(routes_dir, f'route_{i}.json')
            if not os.path.exists(path):
                return path
            i += 1

    # -------------------------------------------------------------- 位姿
    def _now_rel(self):
        now = time.time()
        if self._t0 is None:
            self._t0 = now
        return now - self._t0

    def _fetch_pose(self):
        """返回 (x, y, yaw) 或 None。tf 源查 map->base_link，odom 源用最近一帧。"""
        if self.pose_source == 'odom':
            if self._last_pose is None:
                return None
            x, y, yaw, _ = self._last_pose
            return x, y, yaw
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
        except Exception:  # noqa: BLE001 - TF 还没到
            return None
        t = tf.transform
        return (float(t.translation.x), float(t.translation.y),
                yaw_from_quaternion(t.rotation))

    def _on_odom(self, msg):
        p = msg.pose.pose
        now = time.time()
        self._last_pose = (float(p.position.x), float(p.position.y),
                           yaw_from_quaternion(p.orientation), now)
        self._last_odom_v = float(msg.twist.twist.linear.x)
        self._last_odom_stamp = now

    # -------------------------------------------------------------- 控制速度
    def _on_cmd_vel(self, msg):
        self._last_v = float(msg.linear.x)
        self._last_cmd_stamp = time.time()

    def _reverse(self, x=None, y=None):
        """优先看近期 /cmd_vel，其次看 /odom 线速度，最后用位移朝向投影（兼容蓝牙手柄）。"""
        now = time.time()
        if now - self._last_cmd_stamp <= 0.4:
            return self._last_v < REVERSE_V_THRESHOLD
        if now - self._last_odom_stamp <= 0.4 and abs(self._last_odom_v) > 0.02:
            return self._last_odom_v < REVERSE_V_THRESHOLD
        if self._last_point is not None and x is not None and y is not None:
            lx, ly, lyaw = self._last_point
            proj = (x - lx) * math.cos(lyaw) + (y - ly) * math.sin(lyaw)
            if abs(proj) > 0.02:
                return proj < 0.0
        return False

    # -------------------------------------------------------------- 主定时器
    def _on_timer(self):
        self._handle_keys()
        self._sample_pose()

    def _handle_keys(self):
        ch = self._keys.poll()
        while ch:
            if ch in ('q', 'Q'):
                self.get_logger().info('收到 q，保存并退出')
                raise SystemExit(0)
            if ch in MANUAL_EVENTS:
                etype, wait_s = MANUAL_EVENTS[ch]
                self._mark_event(etype, wait_s, manual=True)
            ch = self._keys.poll()

    def _sample_pose(self):
        pose = self._fetch_pose()
        if pose is None:
            if not self._warned_no_pose and (time.time() - self._start_wall >= 3.0):
                self._warned_no_pose = True
                self.get_logger().warning(
                    '还没拿到位姿：tf 需等待 map->base_link，odom 需 /odom 有数据')
            return
        self._warned_no_pose = False
        x, y, yaw = pose

        # 静置探测：先判是否还在原地；不动就累计停留时长，起步时结算 dwell。
        # 若一开始就在原地，_still_since 从此刻起算，保证“静止超过 2.5 s”。
        if self._still_pose is None:
            self._still_since = time.time()
            self._still_pose = (x, y, yaw)
        else:
            sx, sy, _ = self._still_pose
            if math.hypot(x - sx, y - sy) > STILL_MOVE_TOL_M:
                self._finish_still()
                self._still_since = None
                self._still_pose = None
            elif self._still_since is None:
                self._still_since = time.time()

        if self._last_point is None:
            self.get_logger().info(
                f'已获取位姿 ({x:.2f}, {y:.2f}, yaw={yaw:.2f})，开始录制！')
            self._append_point(x, y, yaw)
            return

        lx, ly, lyaw = self._last_point
        dist = math.hypot(x - lx, y - ly)
        ang = abs(wrap_angle(yaw - lyaw))
        if dist >= self.dist_step or ang >= self.angle_step:
            self._append_point(x, y, yaw)

    def _finish_still(self):
        """起步时结算：停够 2.5 s 且 0.35 m 内无手动标，就补一条 dwell。"""
        if self._still_since is None or self._still_pose is None:
            return
        dwell = time.time() - self._still_since
        if dwell < STILL_DWELL_LIMIT_S:
            return
        sx, sy, syaw = self._still_pose
        for ev in self.events:
            if math.hypot(ev['x'] - sx, ev['y'] - sy) <= STILL_NEAR_M:
                return
        self._append_event('dwell', sx, sy, syaw, wait_s=round(dwell, 2),
                           manual=False)
        self.get_logger().info(
            f'自动 dwell：停 {dwell:.1f} s @ ({sx:.2f},{sy:.2f})')

    # -------------------------------------------------------------- 记录
    def _current_speed(self, x, y):
        now = time.time()
        if now - self._last_odom_stamp <= 0.4:
            return abs(float(self._last_odom_v))
        if self._last_point is not None and self.points:
            lx, ly, _ = self._last_point
            dt = max(0.05, self._now_rel() - float(self.points[-1].get('t', 0.0)))
            return math.hypot(x - lx, y - ly) / dt
        return 0.0

    def _append_point(self, x, y, yaw):
        rev = bool(self._reverse(x, y))
        spd = round(self._current_speed(x, y), 3)
        self._last_point = (x, y, yaw)
        self.points.append({
            'x': round(float(x), 4),
            'y': round(float(y), 4),
            'yaw': round(float(yaw), 4),
            'v': spd,
            'reverse': rev,
            't': round(self._now_rel(), 3),
        })

    def _mark_event(self, etype, wait_s, manual=True):
        pose = self._fetch_pose()
        if pose is None:
            self.get_logger().warning(f'打标 {etype} 时暂无位姿，先记录为原点')
            pose = (0.0, 0.0, 0.0)
        x, y, yaw = pose
        self._append_event(etype, x, y, yaw, wait_s=wait_s, manual=manual)
        # 手动打标会重置静置计时，避免同一位置再补 dwell
        self._still_since = time.time()
        self._still_pose = (x, y, yaw)
        self.get_logger().info(
            f'事件 {etype} @ ({x:.2f},{y:.2f}) wait_s={wait_s:g} 共 {len(self.events)} 条')

    def _append_event(self, etype, x, y, yaw, wait_s, manual=True):
        self.events.append({
            'type': etype,
            'x': round(float(x), 4),
            'y': round(float(y), 4),
            'yaw': round(float(yaw), 4),
            't': round(self._now_rel(), 3),
            'wait_s': round(float(wait_s), 2),
            'index': len(self.events),
        })

    # -------------------------------------------------------------- 保存
    def save(self):
        doc = {
            'version': 1,
            'created_at': time.strftime('%Y-%m-%d %H:%M:%S'),
            'pose_source': self.pose_source,
            'dist_step': self.dist_step,
            'angle_step_deg': float(self.args.angle_step_deg),
            'points': self.points,
            'events': self.events,
        }
        out_dir = os.path.dirname(os.path.abspath(self.out_path))
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        with open(self.out_path, 'w', encoding='utf-8') as fh:
            json.dump(doc, fh, ensure_ascii=False, indent=2)
        self.get_logger().info(
            f'已保存 {self.out_path}：{len(self.points)} 个路径点，'
            f'{len(self.events)} 个事件')

    def close(self):
        self._keys.close()


def parse_args(argv):
    ap = argparse.ArgumentParser(description='遥控示教录制（ROS 2 Node）')
    ap.add_argument('--out', default='',
                    help='输出 JSON；默认自动递增 demo_teach/routes/route_N.json')
    ap.add_argument('--pose-source', choices=('tf', 'odom'), default='tf',
                    help='位姿来源；tf 查 map->base_link，odom 订阅 /odom')
    ap.add_argument('--dist-step', type=float, default=0.12,
                    help='记录新点的位移阈值（米），默认 0.12')
    ap.add_argument('--angle-step-deg', type=float, default=10.0,
                    help='记录新点的转角阈值（度），默认 10.0')
    # 兼容 ROS 参数传递时带 --ros-args 的情况，交给 rclpy 解析
    return ap.parse_known_args(argv)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    args, ros_args = parse_args(argv)

    rclpy.init(args=['--ros-args'] + ros_args if ros_args else None)
    node = None
    try:
        node = TeachRecorder(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except SystemExit:
        pass
    except Exception as exc:  # noqa: BLE001 - 兜底保存
        if node is not None:
            node.get_logger().error(f'录制异常：{exc}')
    finally:
        if node is not None:
            try:
                node.save()
            except Exception as exc:  # noqa: BLE001
                node.get_logger().error(f'保存失败：{exc}')
            node.close()
            node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
