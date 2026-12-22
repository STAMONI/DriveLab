#!/usr/bin/env python3
"""场景任务执行器：接驳 / 取送货 / 施工区借道 / 坡道。

用法::

    # 先跑一遍看计划（不动车，不连 nav2）
    ros2 run fishbot_tasks mission_runner --ros-args \
        -p mission:=delivery -p dry_run:=true

    # 实跑（需要 driver + nav2 + AMCL 已定位）
    ros2 run fishbot_tasks mission_runner --ros-args -p mission:=delivery

    # 换任务
    ros2 run fishbot_tasks mission_runner --ros-args -p mission:=shuttle

动作语义：
- follow：沿车道点集发 ``NavigateThroughPoses``，nav2 负责避障；
- goto：单点 ``NavigateThroughPoses``；
- stop：原地停 N 秒；
- rotate / drive：用 /odom 闭环，直接发 /cmd_vel（进出车位那段，比 nav2 稳）；
- wait_light：等 /traffic_light 绿灯，超时按通行。

engine 参数：
- nav2（默认）：follow / goto 交给 nav2 的 NavigateThroughPoses（需要 AMCL 定位）；
- lidar：不依赖 nav2 / AMCL。follow 用 2D 激光在融合图上定位后沿车道点集纯追踪，
  goto 用激光定位直线靠点；rotate / drive 仍用 /odom 闭环（map 朝向用激光定位换算）。
  用法：ros2 run fishbot_tasks mission_runner --ros-args -p mission:=lap_charge         -p autostart:=true -p engine:=lidar
"""

import json
import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, LaserScan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .mission_spec import SpecError, load_landmarks_file, load_spec, merge_landmarks
from .planner import PlannerError, build_plan, load_route
from .geometry import cumulative_lengths, path_yaws
from .slope_logic import quat_to_pitch_deg

LIGHT_GREEN = ('GREEN', 'green', 'GO')


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _share(*parts):
    return os.path.join(get_package_share_directory('fishbot_tasks'), *parts)


class MissionRunner(Node):

    def __init__(self):
        super().__init__('mission_runner')
        self.declare_parameter('missions_file', '')
        self.declare_parameter('landmarks_file', '')
        self.declare_parameter('lanes_file', '')
        self.declare_parameter('mission', 'delivery')
        self.declare_parameter('autostart', False)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('frame_id', '')
        self.declare_parameter('goal_spacing', 0.0)
        self.declare_parameter('speed_scale', 1.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('amcl_topic', '/amcl_pose')
        self.declare_parameter('light_topic', '/traffic_light')
        self.declare_parameter('path_topic', '/mission/path')
        self.declare_parameter('status_topic', '/mission/status')

        self._dry_run = bool(self.get_parameter('dry_run').value)
        self._mission = str(self.get_parameter('mission').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._speed_scale = float(self.get_parameter('speed_scale').value)
        self._goal_spacing = float(self.get_parameter('goal_spacing').value or 0.0)

        missions_file = str(self.get_parameter('missions_file').value)
        if not missions_file:
            missions_file = _share('config', 'missions.yaml')
        lanes_file = str(self.get_parameter('lanes_file').value)
        if not lanes_file:
            lanes_file = os.path.join(
                get_package_share_directory('fishbot_multi'), 'config', 'lanes.yaml')

        self._spec = load_spec(missions_file)
        landmarks_file = str(self.get_parameter('landmarks_file').value)
        if landmarks_file:
            extra = load_landmarks_file(landmarks_file)
            merge_landmarks(self._spec, extra)
            self.get_logger().info(
                f'地标覆盖 {len(extra)} 个（{landmarks_file}）')
        self._route = load_route(lanes_file)
        if not self._frame_id:
            self._frame_id = self._spec['frame_id']
        if self._goal_spacing <= 0:
            self._goal_spacing = float(
                self._spec['defaults'].get('goal_spacing', 0.25))

        self._cancel = False
        self._busy = False
        self._latest_odom = None
        self._latest_xy = None
        self._latest_map = None
        self._latest_light = 'UNKNOWN'
        # 参数必须先 declare 再 get_parameter（否则 launch 传参也不会生效）
        self.declare_parameter('engine', 'nav2')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('laser_yaw_deg', 158.0)
        self.declare_parameter('lidar_speed', 0.12)
        self.declare_parameter('lookahead', 0.20)
        self.declare_parameter('stop_dist', 0.26)
        self.declare_parameter('guard_cone_deg', 25.0)
        self.declare_parameter('ramp_clear_radius', 0.75)
        self.declare_parameter('ramp_speed', 0.18)
        # 起始位姿先验 "x,y,yaw_deg"（如车被摆进充电位）：留空则全图搜索
        self.declare_parameter('init_pose', '')
        self.declare_parameter('init_span', 0.30)
        self.declare_parameter('init_yaw_span_deg', 15.0)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._engine = str(self.get_parameter('engine').value).lower()
        if self._engine not in ('nav2', 'lidar'):
            raise SpecError(f'未知 engine: {self._engine}（可选 nav2 / lidar）')
        self._lidar = None
        self._lidar_pose = None
        self._loc_odom = None
        self._scan_pts = None
        self._scan_t = 0.0
        self._pitch_deg = None
        # AMCL 静止时不会发 /amcl_pose，但 map→odom TF 始终在刷新，故用 TF 取 map 位姿。
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        qos_latched = QoSProfile(depth=1,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._cmd_pub = self.create_publisher(
            Twist, str(self.get_parameter('cmd_vel_topic').value), 10)
        self._path_pub = self.create_publisher(
            Path, str(self.get_parameter('path_topic').value), 1)
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter('status_topic').value), 10)

        self.create_subscription(Odometry,
                                 str(self.get_parameter('odom_topic').value),
                                 self._on_odom, 10)
        self.create_subscription(PoseStamped, str(self.get_parameter('amcl_topic').value),
                                 self._on_pose, qos_latched)
        self.create_subscription(String,
                                 str(self.get_parameter('light_topic').value),
                                 self._on_light, 10)

        if self._engine == 'lidar':
            from . import lidar_nav
            from .lidar_nav import LidarLocalizer
            self._ln = lidar_nav
            map_yaml = str(self.get_parameter('map_yaml').value)
            if not map_yaml:
                map_yaml = os.path.join(
                    get_package_share_directory('fishbot_nav2'),
                    'maps', 'fishbot_map.yaml')
            self._lidar_speed = float(self.get_parameter('lidar_speed').value)
            self._lookahead = float(self.get_parameter('lookahead').value)
            self._stop_dist = float(self.get_parameter('stop_dist').value)
            self._guard_cone = float(self.get_parameter('guard_cone_deg').value)
            self._ramp_clear_radius = float(
                self.get_parameter('ramp_clear_radius').value)
            self._ramp_speed = float(self.get_parameter('ramp_speed').value)
            ramp = self._spec.get('landmarks', {}).get('ramp')
            self._ramp_xy = ((float(ramp['x']), float(ramp['y']))
                             if isinstance(ramp, dict) and 'x' in ramp and 'y' in ramp
                             and self._ramp_clear_radius > 0 else None)
            self._lidar = LidarLocalizer(
                map_yaml,
                laser_yaw_deg=float(self.get_parameter('laser_yaw_deg').value))
            self.create_subscription(
                LaserScan, str(self.get_parameter('scan_topic').value),
                self._on_scan, 10)
            self.create_subscription(
                Imu, str(self.get_parameter('imu_topic').value),
                self._on_imu, 50)
            self.get_logger().info(
                f'engine=lidar，地图 {map_yaml}，限速 {self._lidar_speed} m/s')

        self.create_service(Trigger, '~/start', self._on_start)
        self.create_service(Trigger, '~/cancel', self._on_cancel)

        self._client = ActionClient(self, NavigateThroughPoses,
                                    '/navigate_through_poses')

        self.get_logger().info(
            f'任务 {self._mission}，车道 {lanes_file}，任务文件 {missions_file}，'
            f'可选任务：{sorted(self._spec["missions"])}')

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------

    def _on_odom(self, msg):
        self._latest_odom = msg
        self._latest_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_pose(self, msg):
        p = msg.pose.pose.position
        self._latest_xy = (p.x, p.y)
        self._latest_map = (p.x, p.y, quat_to_yaw(msg.pose.pose.orientation))

    def _on_light(self, msg):
        self._latest_light = msg.data.strip()

    def _on_scan(self, msg):
        if self._lidar is None:
            return
        self._scan_pts = self._lidar.scan_to_base(
            msg.ranges, msg.angle_min, msg.angle_increment)
        self._scan_t = time.monotonic()

    def _on_imu(self, msg):
        q = msg.orientation
        self._pitch_deg = quat_to_pitch_deg(q.x, q.y, q.z, q.w)

    def _on_start(self, request, response):
        if self._busy:
            response.success = False
            response.message = '已有任务在跑'
            return response
        self._cancel = False
        self._busy = True
        response.success = True
        response.message = f'开始 {self._mission}'
        return response

    def _on_cancel(self, request, response):
        self._cancel = True
        response.success = True
        response.message = '已请求取消'
        return response

    # ------------------------------------------------------------------
    # 小工具
    # ------------------------------------------------------------------

    def _status(self, text):
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        self.get_logger().info(text)

    def _zero_vel(self):
        self._cmd_pub.publish(Twist())

    def _spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def _odom_pose(self):
        if self._latest_odom is None:
            return None
        msg = self._latest_odom
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        return (p.x, p.y, yaw, speed)

    def _publish_path(self, points):
        msg = Path()
        msg.header.frame_id = self._frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        yaws = path_yaws(points)
        for (x, y), yaw in zip(points, yaws):
            msg.poses.append(self._make_pose(x, y, yaw))
        self._path_pub.publish(msg)

    def _make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self._frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def _sample_poses(self, points):
        """按弧长抽稀，返回带头朝向的 PoseStamped 列表。"""
        if len(points) < 2:
            return [self._make_pose(points[0][0], points[0][1], 0.0)]
        acc = cumulative_lengths(points)
        yaws = path_yaws(points)
        idxs = [0]
        last = 0.0
        for i in range(1, len(points) - 1):
            if acc[i] - last >= self._goal_spacing:
                idxs.append(i)
                last = acc[i]
        idxs.append(len(points) - 1)
        return [self._make_pose(points[i][0], points[i][1], yaws[i]) for i in idxs]

    # ------------------------------------------------------------------
    # nav2 动作
    # ------------------------------------------------------------------

    def _navigate(self, poses, kind):
        if self._cancel:
            raise RuntimeError('任务已取消')
        if not self._client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('等不到 /navigate_through_poses，nav2 起了吗？')
        goal = NavigateThroughPoses.Goal()
        goal.poses = poses
        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f'{kind} 目标被 nav2 拒绝')

        total = sum(
            math.hypot(poses[i + 1].pose.position.x - poses[i].pose.position.x,
                       poses[i + 1].pose.position.y - poses[i].pose.position.y)
            for i in range(len(poses) - 1))
        timeout = max(15.0, total / 0.05 + 20.0)
        deadline = time.monotonic() + timeout
        result_future = handle.get_result_async()
        while not result_future.done() and rclpy.ok():
            if self._cancel:
                self.get_logger().warn(f'{kind} 收到取消，撤目标')
                handle.cancel_goal_async()
                self._zero_vel()
                raise RuntimeError('任务已取消')
            if time.monotonic() > deadline:
                self.get_logger().error(f'{kind} 超时 {timeout:.0f}s，撤目标')
                handle.cancel_goal_async()
                self._zero_vel()
                raise RuntimeError(f'{kind} 超时（{total:.1f} m）')
            rclpy.spin_once(self, timeout_sec=0.1)
        result = result_future.result()
        if result is None:
            raise RuntimeError(f'{kind} 没有结果')
        status = result.status
        if status != 4:  # GoalStatus.STATUS_SUCCEEDED == 4
            raise RuntimeError(f'{kind} 失败，nav2 状态码 {status}')

    # ------------------------------------------------------------------
    # 原地转 / 直线
    # ------------------------------------------------------------------

    def _map_tf_pose(self):
        """TF 里 map→base 的最新位姿 (x, y, yaw)；TF 还没到就返回 None。"""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._frame_id, self._base_frame, Time())
        except Exception:  # noqa: BLE001 - TF 未就绪属正常
            return None
        t = tf.transform.translation
        return (t.x, t.y, quat_to_yaw(tf.transform.rotation))

    def _yaw_offset(self):
        """odom 系 → map 系的朝向差；map 位姿优先取 TF，其次 /amcl_pose，都没有按 0。

        engine=lidar 时 map 朝向取激光定位结果。
        """
        pose = self._odom_pose()
        if pose is None:
            return 0.0
        if self._engine == 'lidar':
            if self._lidar_pose is None:
                return 0.0
            return wrap_angle(self._lidar_pose[2] - pose[2])
        map_pose = self._map_tf_pose() or self._latest_map
        if map_pose is None:
            return 0.0
        return wrap_angle(map_pose[2] - pose[2])

    def _rotate_to(self, yaw_target_deg, tolerance_deg=3.0, timeout=15.0):
        # yaw_target_deg 是 map 系目标朝向；/odom 的 yaw 零点不可靠（驱动重启时任意），
        # 用最新 AMCL 位姿把 map 朝向换算成 odom 朝向再闭环。
        if self._engine == 'lidar':
            return self._lidar_rotate_to(yaw_target_deg, tolerance_deg, timeout)
        target = math.radians(yaw_target_deg) + self._yaw_offset()
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel:
                self._zero_vel()
                raise RuntimeError('任务已取消')
            pose = self._odom_pose()
            if pose is None:
                self._spin(0.1)
                continue
            err = wrap_angle(target - pose[2])
            if abs(err) <= math.radians(tolerance_deg):
                break
            cmd = Twist()
            cmd.angular.z = max(-0.6, min(0.6, 1.5 * err))
            self._cmd_pub.publish(cmd)
            self._spin(0.05)
        self._zero_vel()
        self._spin(0.2)
        pose = self._odom_pose()
        if pose is not None:
            err = abs(wrap_angle(target - pose[2]))
            if err > math.radians(tolerance_deg + 5.0):
                raise RuntimeError(f'原地转没到位，剩 {math.degrees(err):.1f}°')

    def _drive_distance(self, distance, speed, timeout=None):
        if self._engine == 'lidar':
            return self._lidar_drive(distance, speed, timeout)
        pose = self._odom_pose()
        if pose is None:
            raise RuntimeError('没有 /odom，无法按里程直线走')
        x0, y0, yaw0, _ = pose
        sign = 1.0 if distance > 0 else -1.0
        speed = abs(speed)
        if timeout is None:
            timeout = abs(distance) / max(speed, 0.01) * 3.0 + 5.0
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel:
                self._zero_vel()
                raise RuntimeError('任务已取消')
            pose = self._odom_pose()
            if pose is None:
                continue
            dx, dy = pose[0] - x0, pose[1] - y0
            travelled = dx * math.cos(yaw0) + dy * math.sin(yaw0)
            if sign * travelled >= abs(distance):
                break
            yaw_err = wrap_angle(yaw0 - pose[2])
            cmd = Twist()
            cmd.linear.x = sign * speed
            cmd.angular.z = max(-0.4, min(0.4, 1.2 * yaw_err))
            self._cmd_pub.publish(cmd)
            self._spin(0.05)
        self._zero_vel()
        self._spin(0.2)
        pose = self._odom_pose()
        if pose is not None:
            dx, dy = pose[0] - x0, pose[1] - y0
            travelled = dx * math.cos(yaw0) + dy * math.sin(yaw0)
            if abs(travelled) < abs(distance) - 0.05:
                raise RuntimeError(
                    f'直线走不到位：{travelled:+.2f} / {distance:+.2f} m')

    def _wait_light(self, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel:
                raise RuntimeError('任务已取消')
            if self._latest_light in LIGHT_GREEN:
                return
            self._spin(0.1)
        self.get_logger().warn(
            f'{timeout:.0f}s 没等到绿灯（当前 {self._latest_light}），按通行处理')

    # ------------------------------------------------------------------
    # 计划执行
    # ------------------------------------------------------------------

    def _wait_inputs(self, timeout=15.0):
        """等输入就绪；刚启动时 DDS 发现可能滞后几秒。"""
        if self._engine == 'lidar':
            return self._lidar_wait_inputs(max(timeout, 25.0))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not self._cancel:
            if self._latest_odom is not None and (
                    self._map_tf_pose() is not None or self._latest_map is not None):
                return
            self._spin(0.1)
        if self._latest_odom is None:
            raise RuntimeError('等待输入超时，没收到: /odom')
        if self._map_tf_pose() is None and self._latest_map is None:
            self.get_logger().warn(
                f'没拿到 map→{self._base_frame} TF，原地转按 odom 绝对朝向处理')

    def _current_map_xy(self):
        if self._engine == 'lidar':
            if self._lidar_pose is None:
                return None
            return (self._lidar_pose[0], self._lidar_pose[1])
        pose = self._map_tf_pose()
        if pose is not None:
            return (pose[0], pose[1])
        return self._latest_xy

    # ------------------------------------------------------------------
    # lidar 引擎：激光定位 + 车道纯追踪
    # ------------------------------------------------------------------

    def _odom_delta_map(self):
        """自上次定位快照以来的 odom 位移，换算成 map 系增量 (dx, dy, dt)。"""
        if self._loc_odom is None:
            return 0.0, 0.0, 0.0
        pose = self._odom_pose()
        if pose is None:
            return 0.0, 0.0, 0.0
        ox0, oy0, ot0, map_yaw0 = self._loc_odom
        off = map_yaw0 - ot0
        dx, dy = pose[0] - ox0, pose[1] - oy0
        c, s = math.cos(off), math.sin(off)
        return (c * dx - s * dy, s * dx + c * dy,
                wrap_angle(pose[2] - ot0))

    def _set_lidar_pose(self, res):
        _, x, y, t = res
        self._lidar_pose = (x, y, t)
        pose = self._odom_pose()
        if pose is not None:
            self._loc_odom = (pose[0], pose[1], pose[2], t)

    def _lidar_locate(self, reason=''):
        """用最新 /scan 更新位姿：odom 预测 + 局部精配准，失配逐级放大，最后全局。"""
        if self._lidar is None:
            raise RuntimeError('lidar 引擎没初始化')
        if self._scan_pts is None or (time.monotonic() - self._scan_t) > 2.0:
            raise RuntimeError('没收到 /scan（雷达没转？）')
        pts = self._scan_pts
        if len(pts) < 20:
            raise RuntimeError(f'/scan 点太少（{len(pts)}），雷达数据异常')
        if self._lidar_pose is None or reason == 'global':
            cands = self._lidar.global_search(pts)
            if not cands:
                raise RuntimeError('激光全局定位失败（地图里没有自由位置）')
            top = cands[0]
            self._set_lidar_pose(top)
            self.get_logger().info(
                f'激光全局定位：base=({top[1]:.3f}, {top[2]:.3f}, '
                f'{math.degrees(top[3]):.1f}°) 分 {top[0][0]:.3f} '
                f'(trim {top[0][1]:.3f} unk {top[0][2]:.2f} 净空 {top[0][3]:.2f})')
            return self._lidar_pose
        x0, y0, t0 = self._lidar_pose
        dx, dy, dt = self._odom_delta_map()
        px, py, pt = x0 + dx, y0 + dy, t0 + dt
        levels = [(0.06, 3.0, 3, 2), (0.25, 8.0, 5, 2), (0.6, 20.0, 5, 2)]
        res = self._lidar.refine(pts, px, py, pt, span=levels[0][0],
                                 dt_deg=levels[0][1], n=levels[0][2],
                                 iters=levels[0][3])
        for span, dt_deg, n, iters in levels[1:]:
            if res[0][0] <= 0.20:
                break
            res = self._lidar.refine(pts, px, py, pt, span=span,
                                     dt_deg=dt_deg, n=n, iters=iters)
        if res[0][0] > 0.30:
            self.get_logger().warn(
                f'激光配准分 {res[0][0]:.3f} 偏高，改全局定位')
            return self._lidar_locate('global')
        self._set_lidar_pose(res)
        return self._lidar_pose

    def _lidar_wait_inputs(self, timeout=25.0):
        """等 /odom + /scan，然后做一次全局激光定位。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not self._cancel:
            have_scan = (self._scan_pts is not None
                         and (time.monotonic() - self._scan_t) < 1.5)
            if self._latest_odom is not None and have_scan:
                break
            self._spin(0.1)
        if self._latest_odom is None:
            raise RuntimeError('等待输入超时，没收到: /odom')
        if self._scan_pts is None or (time.monotonic() - self._scan_t) > 2.0:
            raise RuntimeError('等待输入超时，没收到: /scan（雷达没转？）')
        init_pose = str(self.get_parameter('init_pose').value).strip()
        if init_pose:
            parts = [float(v) for v in init_pose.replace(',', ' ').split()]
            if len(parts) != 3:
                raise RuntimeError(f'init_pose 格式应为 "x,y,yaw_deg"，收到 {init_pose!r}')
            x0, y0, yaw0 = parts[0], parts[1], math.radians(parts[2])
            res = self._lidar.refine(
                self._scan_pts, x0, y0, yaw0,
                span=float(self.get_parameter('init_span').value),
                dt_deg=float(self.get_parameter('init_yaw_span_deg').value),
                n=5, iters=3)
            self._set_lidar_pose(res)
            self.get_logger().info(
                f'激光先验定位：base=({res[1]:.3f}, {res[2]:.3f}, '
                f'{math.degrees(res[3]):.1f}°) 分 {res[0][0]:.3f} '
                f'(trim {res[0][1]:.3f} unk {res[0][2]:.2f} 净空 {res[0][3]:.2f})')
            if res[0][0] > 0.30:
                self.get_logger().warn(
                    f'先验附近配准分偏高 {res[0][0]:.3f}，改全局定位')
                self._status('激光全局定位中…')
                self._lidar_locate('global')
        else:
            self._status('激光全局定位中…')
            self._lidar_locate('global')
        x, y, t = self._lidar_pose
        self._status(f'定位 base=({x:.2f}, {y:.2f}, {math.degrees(t):.1f}°)')

    def _front_clearance(self):
        if self._scan_pts is None:
            return None
        return self._lidar.front_clearance(
            self._scan_pts, cone_deg=self._guard_cone)

    def _in_ramp_zone(self, x, y):
        if self._ramp_xy is None:
            return False
        return math.hypot(x - self._ramp_xy[0],
                          y - self._ramp_xy[1]) <= self._ramp_clear_radius

    def _lidar_rotate_to(self, yaw_target_deg, tolerance_deg=3.0, timeout=15.0):
        """激光定位闭环原地转到 map 目标朝向（不依赖 odom 绝对朝向）。"""
        target = math.radians(yaw_target_deg)
        self._lidar_locate()
        deadline = time.monotonic() + timeout
        last_loc = time.monotonic()
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel:
                self._zero_vel()
                raise RuntimeError('任务已取消')
            now = time.monotonic()
            if now - last_loc >= 0.08:
                self._lidar_locate()
                last_loc = now
            err = wrap_angle(target - self._lidar_pose[2])
            if abs(err) <= math.radians(tolerance_deg):
                break
            cmd = Twist()
            cmd.angular.z = max(-0.5, min(0.5, 1.5 * err))
            self._cmd_pub.publish(cmd)
            self._spin(0.05)
        self._zero_vel()
        self._spin(0.15)
        self._lidar_locate()
        err = abs(wrap_angle(target - self._lidar_pose[2]))
        if err > math.radians(tolerance_deg + 4.0):
            raise RuntimeError(f'原地转没到位，剩 {math.degrees(err):.1f}°')

    def _lidar_drive(self, distance, speed, timeout=None):
        """激光定位闭环直线走 distance（负 = 倒车），终点是 map 系固定点。"""
        sign = 1.0 if distance > 0 else -1.0
        speed = abs(speed)
        self._lidar_locate()
        x0, y0, yaw0 = self._lidar_pose
        tx, ty = self._ln.drive_target(x0, y0, yaw0, distance)
        target = abs(distance)
        ux, uy = sign * math.cos(yaw0), sign * math.sin(yaw0)
        if timeout is None:
            timeout = target / max(speed, 0.01) * 4.0 + 8.0
        deadline = time.monotonic() + timeout
        last_loc = time.monotonic()
        blocked_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel:
                self._zero_vel()
                raise RuntimeError('任务已取消')
            now = time.monotonic()
            if now - last_loc >= 0.12:
                self._lidar_locate()
                last_loc = now
            x, y, t = self._lidar_pose
            travelled = (x - x0) * ux + (y - y0) * uy
            remaining = target - travelled
            if remaining <= 0.015:
                break
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            bearing = math.atan2(dy, dx)
            desired = bearing if sign > 0 else wrap_angle(bearing + math.pi)
            err = wrap_angle(desired - t)
            cmd = Twist()
            if abs(err) > 0.35 and dist > 0.04:
                cmd.angular.z = max(-0.5, min(0.5, 2.0 * err))
            else:
                if sign > 0:
                    front = self._front_clearance()
                    if (front is not None and front < self._stop_dist * 0.8
                            and dist > 0.06):
                        if blocked_since is None:
                            blocked_since = now
                        elif now - blocked_since > 5.0:
                            self._zero_vel()
                            raise RuntimeError(
                                f'drive 前向被挡（{front:.2f} m）')
                        self._zero_vel()
                        self._spin(0.05)
                        continue
                blocked_since = None
                cmd.linear.x = sign * min(speed, max(0.03, 0.8 * dist))
                cmd.angular.z = max(-0.4, min(0.4, 1.5 * err))
            self._cmd_pub.publish(cmd)
            self._spin(0.05)
        self._zero_vel()
        self._spin(0.15)
        self._lidar_locate()
        x, y, t = self._lidar_pose
        travelled = (x - x0) * ux + (y - y0) * uy
        if time.monotonic() >= deadline or abs(travelled - target) > 0.06:
            raise RuntimeError(
                f'直线走不到位：{travelled:.2f} / {distance:+.2f} m')
        self._status(
            f'drive {distance:+.2f} m 完成：base=({x:.2f}, {y:.2f}, '
            f'{math.degrees(t):.1f}°)')

    def _lidar_follow(self, step):
        """沿 step.points 纯追踪 + 激光定位；前向避障、坡道放行、卡住检测。"""
        pts = step.points
        if len(pts) < 2:
            return
        self._publish_path(pts)
        speed = step.speed * self._speed_scale
        if self._lidar_speed > 0:
            speed = min(speed, self._lidar_speed)
        self._lidar_locate()
        acc = cumulative_lengths(pts)
        total = acc[-1]
        x, y, _ = self._lidar_pose
        progress = min(range(len(pts)),
                       key=lambda i: (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2)
        deadline = time.monotonic() + total / 0.03 + 45.0
        last_loc = time.monotonic()
        last_log = 0.0
        blocked_since = None
        stall_from = None
        stall_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel:
                self._zero_vel()
                raise RuntimeError('任务已取消')
            now = time.monotonic()
            if now - last_loc >= 0.10:
                self._lidar_locate()
                last_loc = now
            x, y, t = self._lidar_pose
            progress, _ = self._ln.progress_index(pts, x, y, progress)
            end_dist = math.hypot(pts[-1][0] - x, pts[-1][1] - y)
            if progress >= len(pts) - 1 or (
                    end_dist < 0.05 and progress >= len(pts) - 8):
                break
            tx, ty, _ = self._ln.lookahead_point(
                pts, acc, progress, self._lookahead)
            alpha = wrap_angle(math.atan2(ty - y, tx - x) - t)
            in_ramp = self._in_ramp_zone(x, y)
            v, w = self._ln.pursuit_command(alpha, self._lookahead, speed)
            if in_ramp and v > 0:
                v = max(v, self._ramp_speed)
            if v > 0 and not in_ramp:
                front = self._front_clearance()
                if front is not None and front < self._stop_dist:
                    if blocked_since is None:
                        blocked_since = now
                        self.get_logger().warn(
                            f'前向 {front:.2f} m 有障碍，等待…')
                    elif now - blocked_since > 6.0:
                        self._zero_vel()
                        raise RuntimeError(
                            f'前向被挡（{front:.2f} m）超过 6 s，停在 {x:.2f},{y:.2f}')
                    self._zero_vel()
                    self._spin(0.05)
                    continue
            blocked_since = None
            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self._cmd_pub.publish(cmd)
            pose = self._odom_pose()
            if v > 0.02 and pose is not None:
                if stall_from is None:
                    stall_from = (pose[0], pose[1])
                    stall_since = now
                else:
                    moved = math.hypot(pose[0] - stall_from[0],
                                       pose[1] - stall_from[1])
                    if moved > 0.03:
                        stall_from = (pose[0], pose[1])
                        stall_since = now
                    elif now - stall_since > 3.0:
                        self._zero_vel()
                        raise RuntimeError(
                            f'给油门 3 s 没走（坡道/卡住？）{x:.2f},{y:.2f}')
            else:
                stall_from = None
            if now - last_log >= 1.0:
                last_log = now
                self.get_logger().info(
                    f'follow {progress}/{len(pts)} base=({x:.2f},{y:.2f},'
                    f'{math.degrees(t):.0f}°) α={math.degrees(alpha):.0f}° '
                    f'v={v:.2f} w={w:.2f}')
            self._spin(0.05)
        self._zero_vel()
        self._spin(0.2)
        if time.monotonic() >= deadline:
            raise RuntimeError('沿车道行驶超时')
        x, y, t = self._lidar_pose
        self._status(
            f'follow 完成：{progress + 1}/{len(pts)} 点，'
            f'base=({x:.2f}, {y:.2f}, {math.degrees(t):.1f}°)')

    def _lidar_goto(self, step):
        """激光定位直线靠到单点（去掉原来的 nav2 依赖）。"""
        x, y = step.points[0]
        speed = min(step.speed * self._speed_scale, self._lidar_speed) \
            if self._lidar_speed > 0 else step.speed * self._speed_scale
        self._lidar_locate()
        dist0 = math.hypot(x - self._lidar_pose[0], y - self._lidar_pose[1])
        deadline = time.monotonic() + dist0 / 0.02 + 15.0
        last_loc = 0.0
        blocked_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel:
                self._zero_vel()
                raise RuntimeError('任务已取消')
            now = time.monotonic()
            if now - last_loc >= 0.25:
                self._lidar_locate()
                last_loc = now
            px, py, pt = self._lidar_pose
            dx, dy = x - px, y - py
            dist = math.hypot(dx, dy)
            if dist < 0.06:
                break
            err = wrap_angle(math.atan2(dy, dx) - pt)
            cmd = Twist()
            if abs(err) > 0.4:
                cmd.angular.z = max(-0.5, min(0.5, 1.5 * err))
            else:
                front = self._front_clearance()
                if (front is not None and front < self._stop_dist * 0.8
                        and dist > 0.06):
                    if blocked_since is None:
                        blocked_since = now
                    elif now - blocked_since > 5.0:
                        self._zero_vel()
                        raise RuntimeError(
                            f'goto 前向被挡（{front:.2f} m）')
                    self._zero_vel()
                    self._spin(0.05)
                    continue
                blocked_since = None
                cmd.linear.x = max(0.02, min(0.06, speed, 0.8 * dist))
                cmd.angular.z = max(-0.4, min(0.4, 1.2 * err))
            self._cmd_pub.publish(cmd)
            self._spin(0.05)
        self._zero_vel()
        self._spin(0.2)
        if time.monotonic() >= deadline:
            raise RuntimeError('goto 超时')
        px, py, pt = self._lidar_pose
        self._status(
            f'goto 完成：距目标 {math.hypot(x - px, y - py):.2f} m，'
            f'base=({px:.2f}, {py:.2f}, {math.degrees(pt):.1f}°)')

    def execute(self, plan):
        total = len(plan.steps)
        self._status(json.dumps({'state': 'RUNNING', 'mission': plan.mission,
                                 'steps': total}, ensure_ascii=False))
        self._wait_inputs()
        for i, step in enumerate(plan.steps):
            if self._cancel:
                self._status('CANCELLED')
                return 'CANCELLED'
            self._status(f'[{i + 1}/{total}] {step.kind}'
                         + (f' {step.detail}' if step.detail else ''))
            if step.kind == 'follow':
                self._publish_path(step.points)
                if self._engine == 'lidar':
                    self._lidar_follow(step)
                else:
                    poses = self._sample_poses(step.points)
                    self._navigate(poses, f'section{i}')
            elif step.kind == 'goto':
                if self._engine == 'lidar':
                    self._lidar_goto(step)
                else:
                    x, y = step.points[0]
                    yaw = math.radians(step.yaw_deg)
                    self._navigate([self._make_pose(x, y, yaw)], f'goto{i}')
            elif step.kind == 'stop':
                self._zero_vel()
                self._spin(step.seconds)
            elif step.kind == 'rotate':
                self._rotate_to(step.yaw_deg)
            elif step.kind == 'drive':
                self._drive_distance(step.distance, step.speed)
            elif step.kind == 'wait_light':
                self._wait_light(step.seconds)
        self._zero_vel()
        self._status('DONE')
        return 'DONE'

    def run_mission(self):
        start = self._current_map_xy()
        plan = build_plan(self._spec, self._route, self._mission, start_pose=start)
        for line in plan.describe():
            self.get_logger().info(line)
        try:
            outcome = self.execute(plan)
        except Exception as exc:  # noqa: BLE001 - 任务层统一收口
            self._zero_vel()
            self._status(f'FAILED: {exc}')
            self.get_logger().error(f'任务失败：{exc}')
            outcome = 'FAILED'
        self._busy = False
        return outcome

    def dry_run(self):
        plan = build_plan(self._spec, self._route, self._mission,
                          start_pose=self._latest_xy)
        print(f'== 任务 {plan.mission} ==')
        for line in plan.describe():
            print(line)
        for warning in plan.warnings:
            print('警告：', warning)
        for step in plan.steps:
            if step.kind == 'follow':
                self._publish_path(step.points)
                self._spin(0.4)
        self._status('DRY_RUN_DONE')
        return plan


def main(args=None):
    rclpy.init(args=args)
    node = MissionRunner()
    try:
        if node._dry_run:
            node.dry_run()
            return
        autostart = bool(node.get_parameter('autostart').value)
        if autostart:
            node._busy = True
            node.run_mission()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node._busy:
                node.run_mission()
    except (SpecError, PlannerError) as exc:
        node.get_logger().error(str(exc))
    except KeyboardInterrupt:
        pass
    finally:
        node._zero_vel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()