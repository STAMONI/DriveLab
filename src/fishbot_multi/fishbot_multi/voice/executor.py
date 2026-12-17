"""动作执行器：把校验过的意图变成速度 / nav2 动作。

这里只处理"会动"的动作；chat / 场景描述 / 汇报由 agent_node 处理。
所有运动都经过 /cmd_vel -> safety_guard，避障和红绿灯在那一层兜底。
"""

import math
import threading
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import String

from .schema import Intent

__all__ = ['ActionError', 'Executor']


class ActionError(RuntimeError):
    """动作没法执行（缺依赖、路径没标定、超时……）。"""


class Executor:
    """串行执行运动动作，同一时间只跑一个。"""

    def __init__(self, node, state, cmd_topic='/cmd_vel', route_file='',
                 max_speed=0.35, frame_id='map', control_period=0.05,
                 overtake_cmd_topic='/overtake_command'):
        self.node = node
        self.state = state
        self.max_speed = float(max_speed)
        self.frame_id = frame_id
        self.period = float(control_period)
        self.route_file = route_file
        self._cmd_pub = node.create_publisher(Twist, cmd_topic, 10)
        # 多车调度：一句话交给 overtake_coordinator 去协商（它负责状态机）
        self._overtake_pub = node.create_publisher(
            String, overtake_cmd_topic, 10)
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._busy = False
        self._active_handle = None
        self.total_laps = 0
        self.last_action = ''

        self._safety_grace = 0.5  # 安全闸拦一次不超过 0.5 s 可以忍

    # ------------------------------------------------------------ 对外入口
    @property
    def busy(self):
        return self._busy

    def cancel(self):
        self._cancel.set()

    def run(self, intent: Intent, timeout_s=None):
        if not isinstance(intent, Intent):
            raise ActionError('run() 需要 Intent')
        handler = getattr(self, '_do_' + intent.action, None)
        if handler is None:
            raise ActionError(f'没有 {intent.action} 的执行器')

        if not self._lock.acquire(blocking=False):
            raise ActionError('正在执行上一个动作')
        self._busy = True
        self._cancel.clear()
        self.last_action = intent.action
        try:
            self._publish_stop()
            handler(intent.args, timeout_s)
            return intent.say
        finally:
            self._publish_stop()
            self._busy = False
            self._lock.release()

    # ------------------------------------------------------------ 工具函数
    def _publish_stop(self):
        try:
            self._cmd_pub.publish(Twist())
        except Exception:
            pass

    def _sleep(self, seconds):
        """可被 cancel 打断的 sleep。"""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self._cancel.is_set():
                raise ActionError('已取消')
            time.sleep(min(self.period, end - time.monotonic()) if end >
                       time.monotonic() else 0)

    def _publish(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._cmd_pub.publish(msg)

    def _safety_blocked(self):
        return str(getattr(self.state, 'safety_state', 'CLEAR')).upper() != 'CLEAR'

    def _check_stop_for_safety(self):
        """安全闸拦超过 _safety_grace 秒就让动作失败，避免死等。"""
        if not self._safety_blocked():
            return
        t0 = time.monotonic()
        while time.monotonic() - t0 < self._safety_grace:
            self._sleep(self.period)
            if not self._safety_blocked():
                return
        raise ActionError(f'安全闸拦截：{self.state.safety_state}')

    def _pose(self):
        return self.state.pose

    # ------------------------------------------------------------ 基本动作
    def _do_stop(self, args, timeout_s):
        self._publish_stop()

    def _do_forward(self, args, timeout_s):
        distance = abs(float(args.get('distance_m') or 0.5))
        speed = min(abs(float(args.get('speed') or 0.15)), self.max_speed)
        direction = 1.0 if float(args.get('distance_m') or 0.5) >= 0 else -1.0
        x0, y0, _ = self._pose()
        deadline = time.monotonic() + distance / speed * 3.0 + 5.0

        while time.monotonic() < deadline:
            x, y, yaw = self._pose()
            travelled = math.hypot(x - x0, y - y0)
            if travelled >= distance:
                break
            self._check_stop_for_safety()
            self._publish(linear=direction * speed, angular=0.0)
            self._sleep(self.period)
        else:
            raise ActionError(f'前进超时（走了 {travelled:.2f} m）')
        self._publish_stop()

    def _do_turn(self, args, timeout_s):
        angle = math.radians(float(args['angle_deg']))
        speed = abs(float(args.get('angular_speed') or 0.6))
        sign = 1.0 if angle >= 0 else -1.0
        target = abs(angle)
        _, _, yaw0 = self._pose()
        done = 0.0
        prev = yaw0
        deadline = time.monotonic() + target / speed * 3.0 + 5.0

        while done < target and time.monotonic() < deadline:
            _, _, yaw = self._pose()
            delta = _wrap(yaw - prev)
            done += abs(delta)
            prev = yaw
            self._check_stop_for_safety()
            self._publish(angular=sign * speed)
            self._sleep(self.period)
        self._publish_stop()
        if done < target - math.radians(10):
            raise ActionError(f'转向没转够（{math.degrees(done):.0f}°）')

    def _do_drive_lane(self, args, timeout_s):
        from ..lane_route import load_route, lane_path_points, to_path_msg

        lane = args.get('lane') or 'outer'
        direction = args.get('direction') or 'ccw'
        laps = max(1, int(args.get('laps') or 1))
        try:
            route = load_route(self.route_file)
        except Exception as exc:
            raise ActionError(f'车道没标定：{exc}') from exc

        points = lane_path_points(route, lane, direction)
        if len(points) < 3:
            raise ActionError('车道路径点太少')
        path_msg = to_path_msg(points, route['frame_id'],
                               self.node.get_clock().now().to_msg())

        per_lap_timeout = max(30.0, _path_length(points) / 0.10)
        for lap in range(laps):
            self.node.get_logger().info(
                f'第 {lap + 1}/{laps} 圈：{lane} 道 {direction}')
            self._follow_path(path_msg, per_lap_timeout)
            self.total_laps += 1

    def _do_u_turn(self, args, timeout_s):
        from ..lane_route import load_route, u_turn_arc, to_path_msg

        mode = args.get('mode') or 'arc'
        if mode == 'differential':
            self._publish_stop()
            self._sleep(0.3)
            self._do_turn({'angle_deg': 180.0, 'angular_speed': 0.6}, None)
            return

        radius = float(args.get('radius_m') or 0.2)
        try:
            route = load_route(self.route_file)
        except Exception as exc:
            raise ActionError(f'掉头点没标定：{exc}') from exc

        x, y, _ = self._pose()
        points = u_turn_arc(route, pose=(x, y), radius=radius)
        path_msg = to_path_msg(points, route['frame_id'],
                               self.node.get_clock().now().to_msg())
        self._follow_path(path_msg, 60.0)

    def _do_navigate(self, args, timeout_s):
        from geometry_msgs.msg import PoseStamped
        try:
            from nav2_msgs.action import NavigateToPose
        except ImportError as exc:
            raise ActionError('缺 nav2_msgs') from exc

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = float(args['x'])
        pose.pose.position.y = float(args['y'])
        yaw = math.radians(float(args.get('yaw_deg') or 0.0))
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal.pose = pose

        client = _client(self.node, NavigateToPose, 'navigate_to_pose')
        self._call_action(client, goal, timeout_s or 120.0)

    def _do_overtake(self, args, timeout_s):
        """自然地发起超车：只发一条命令，真正的让行/超车状态机在 coordinator 里。"""
        target = str(args.get('target_id') or '')
        msg = String()
        msg.data = 'request' if not target else f'request:{target}'
        self._overtake_pub.publish(msg)
        self.node.get_logger().info(f'已向 overtake_coordinator 发超车命令：{msg.data}')
        return f'已发起超车请求（目标 {target or "前方同车道车辆"}）'

    def _do_wait_green(self, args, timeout_s):
        timeout = float(args.get('timeout_s') or 60.0)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if str(getattr(self.state, 'light', 'UNKNOWN')).upper() == 'GREEN':
                return
            self._publish_stop()
            self._sleep(self.period)
        raise ActionError(f'等了 {timeout:.0f}s 还是绿灯没亮')

    # ------------------------------------------------------------ nav2
    def _follow_path(self, path_msg, timeout_s, controller_id=''):
        try:
            from nav2_msgs.action import FollowPath
        except ImportError as exc:
            raise ActionError('缺 nav2_msgs，无法跟随路径') from exc

        goal = FollowPath.Goal()
        goal.path = path_msg
        goal.controller_id = controller_id
        goal.goal_checker_id = ''
        if hasattr(goal, 'progress_checker_id'):  # Humble 之后才有
            goal.progress_checker_id = ''
        client = _client(self.node, FollowPath, 'follow_path')
        self._call_action(client, goal, timeout_s)

    def _call_action(self, client, goal, timeout_s):
        if not client.wait_for_server(timeout_sec=5.0):
            raise ActionError('nav2 动作服务器没起来（先启动导航）')
        send_future = client.send_goal_async(goal)
        t0 = time.monotonic()
        while not send_future.done():
            if time.monotonic() - t0 > 10.0:
                raise ActionError('发送目标超时')
            self._sleep(self.period)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise ActionError('目标被拒绝')
        self._active_handle = handle

        result_future = handle.get_result_async()
        deadline = time.monotonic() + timeout_s
        try:
            while not result_future.done():
                if self._cancel.is_set():
                    handle.cancel_goal_async()
                    raise ActionError('已取消')
                if time.monotonic() > deadline:
                    handle.cancel_goal_async()
                    raise ActionError('动作超时')
                self._sleep(self.period)
            status = result_future.result().status
            if status != 4:  # 4 = STATUS_SUCCEEDED
                raise ActionError(f'动作没成功（status={status}）')
        finally:
            self._active_handle = None
            self._publish_stop()


def _client(node, action_type, name):
    key = f'_client_{name}'
    client = getattr(node, key, None)
    if client is None:
        from rclpy.action import ActionClient
        client = ActionClient(node, action_type, name)
        setattr(node, key, client)
    return client


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _path_length(points):
    total = 0.0
    for i in range(len(points) - 1):
        total += math.hypot(points[i + 1][0] - points[i][0],
                            points[i + 1][1] - points[i][1])
    return total