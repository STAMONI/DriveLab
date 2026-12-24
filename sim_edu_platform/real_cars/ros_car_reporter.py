#!/usr/bin/env python3
"""
ROS 2 实车双向桥接节点（适配 STAMONI/DriveLab roscar · FishBot V2 + Nav2）

功能：
  1. 位姿与状态上报（10 Hz -> DriveCore :8099）：
     - 订阅 /amcl_pose（辅以 TF map->base_link 兜底）、/odom（线速度）、/battery（电量）
     - 上报至 POST /api/real_cars/pose
  2. 网页指令执行（Nav2 NavigateToPose + /cmd_vel 急停）：
     - 自动接收响应中的 pending_commands
     - go_pickup / go_delivery_a / patrol / sync_demo / return_home -> 调用 Nav2 NavigateToPose
     - stop / estop -> 取消当前 Nav2 目标并下发零速 /cmd_vel
     - 同时转发原始 JSON 到 /drivecore/command（供自定义节点扩展）
  3. 实时反馈回传（POST /api/real_cars/feedback）：
     - 实时向网页汇报 Nav2 目标接收、导航中、已到达、已取消或失败原因

用法（在 ROS 车或同局域网且 ROS_DOMAIN_ID 一致的电脑运行）：
  python3 ros_car_reporter.py --server http://<SERVER_IP>:8099
  python3 ros_car_reporter.py --server http://<SERVER_IP>:8099 --offset-x 0.0 --offset-y 0.0 --offset-yaw 0.0
"""

import argparse
import json
import math
import time
import urllib.request

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:
    NavigateToPose = None


# 默认目标点（已对齐 roscar 2026-12-22 实测 missions.yaml map 坐标系；
# CAD→map：绕原点逆时针转 12.4°，再平移 (0.585, -3.573)）
DEFAULT_GOALS = {
    "go_pickup": (5.260, -1.136, 0.0, "前往取货点 (cuboid)"),
    "go_delivery_a": (1.080, 0.150, 0.0, "前往送货点 A (左环岛)"),
    "go_delivery_b": (4.850, 0.940, 0.0, "前往送货点 B (右环岛)"),
    "patrol": (4.705, 0.649, 102.4, "前往 3 号接驳/充电位车道"),
    "sync_demo": (4.705, 0.649, 102.4, "联动巡航"),
    "return_home": (4.550, 1.353, 102.4, "返回 3 号充电位"),
}


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class RosCarBridgeNode(Node):
    def __init__(self, args):
        super().__init__("drivecore_ros_car_bridge")
        self.args = args
        self.base = args.server.rstrip("/")
        self.endpoint = self.base + "/api/real_cars/pose"

        self.pose = None  # (x, y, yaw)
        self.last_amcl_ts = 0.0
        self.speed = 0.0
        self.battery = None
        self.state_text = "在线待命"
        self.last_err_ts = 0.0
        self._active_goal_handle = None

        self.cmd_pub = self.create_publisher(String, args.cmd_topic, 10)
        self.vel_pub = self.create_publisher(Twist, args.vel_topic, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        if args.pose_source == "amcl":
            amcl_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(PoseWithCovarianceStamped, args.amcl_topic, self._on_amcl, amcl_qos)
            self.create_subscription(Odometry, args.odom_topic, self._on_odom_speed, 10)
        else:
            self.create_subscription(Odometry, args.odom_topic, self._on_odom_pose, 10)

        self.create_subscription(BatteryState, args.battery_topic, self._on_battery, 10)

        self.nav_client = None
        if NavigateToPose is not None:
            self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.get_logger().info("Nav2 NavigateToPose ActionClient ready.")
        else:
            self.get_logger().warning("nav2_msgs not installed; navigation commands will only forward to /drivecore/command.")

        period = 1.0 / max(1.0, float(args.rate))
        self.create_timer(period, self._tick)
        self.get_logger().info(f"DriveCore ROS Car Bridge started -> {self.endpoint}")

    def _on_amcl(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self.pose = (float(p.x), float(p.y), quat_to_yaw(msg.pose.pose.orientation))
        self.last_amcl_ts = time.time()

    def _on_odom_speed(self, msg: Odometry):
        self.speed = math.hypot(float(msg.twist.twist.linear.x), float(msg.twist.twist.linear.y))

    def _on_odom_pose(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (float(p.x), float(p.y), quat_to_yaw(msg.pose.pose.orientation))
        self._on_odom_speed(msg)

    def _on_battery(self, msg: BatteryState):
        pct = float(msg.percentage)
        if 0.0 <= pct <= 1.0:
            pct *= 100.0
        if 0.0 <= pct <= 100.0:
            self.battery = round(pct, 1)

    def _poll_tf_fallback(self):
        if self.pose is not None and (time.time() - self.last_amcl_ts) < 2.0:
            return
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            t = tf.transform.translation
            self.pose = (float(t.x), float(t.y), quat_to_yaw(tf.transform.rotation))
        except Exception:
            pass

    def _transform_to_arena(self, x: float, y: float, yaw: float):
        if self.args.map_slam_clean:
            # Verified slam_clean_map.yaml -> Yifu Hall CAD 1x [0..7.5] x [0..4.0] (mean error 14.7 cm)
            a0 = math.radians(50.96)
            c0, s0 = math.cos(a0), math.sin(a0)
            x, y, yaw = c0 * x - s0 * y + 4.146, s0 * x + c0 * y + 7.039, yaw + a0
        elif self.args.map_1222:
            # Legacy 2026-12-22 map inverse (CAD->map: rotate +12.4 deg then translate +0.585, -3.573)
            dx, dy = x - 0.585, y + 3.573
            inv_a = math.radians(-12.4)
            ci, si = math.cos(inv_a), math.sin(inv_a)
            x, y, yaw = ci * dx - si * dy, si * dx + ci * dy, yaw + inv_a
        a = math.radians(self.args.offset_yaw)
        ca, sa = math.cos(a), math.sin(a)
        sx, sy = x * self.args.scale, y * self.args.scale
        return ca * sx - sa * sy + self.args.offset_x, sa * sx + ca * sy + self.args.offset_y, yaw + a

    def _send_feedback(self, status: str, message: str, cmd_id: str = "", action: str = "", state: str = ""):
        if state:
            self.state_text = state
        data = json.dumps({
            "id": self.args.id,
            "cmd_id": cmd_id,
            "action": action,
            "status": status,
            "state": state or self.state_text,
            "message": message,
        }).encode("utf-8")
        req = urllib.request.Request(
            self.base + "/api/real_cars/feedback",
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=0.5) as resp:
                resp.read()
        except Exception:
            pass

    def _stop_car(self, cmd_id: str, action: str, label: str):
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None
        zero = Twist()
        for _ in range(3):
            self.vel_pub.publish(zero)
        st = "急停" if action == "estop" else "已停止"
        self._send_feedback("done", f"已取消导航并停止底盘：{label}", cmd_id=cmd_id, action=action, state=st)

    def _send_nav2_goal(self, gx: float, gy: float, gyaw_deg: float, cmd_id: str, action: str, label: str):
        if self.nav_client is None or not self.nav_client.wait_for_server(timeout_sec=1.0):
            self._send_feedback("error", f"Nav2 navigate_to_pose 未就绪，无法执行 {label}", cmd_id=cmd_id, action=action)
            return
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(gx)
        ps.pose.position.y = float(gy)
        rad = math.radians(gyaw_deg)
        ps.pose.orientation.z = math.sin(rad / 2.0)
        ps.pose.orientation.w = math.cos(rad / 2.0)
        goal.pose = ps

        self._send_feedback("running", f"Nav2 导航启动：{label} ({gx:.2f}, {gy:.2f})", cmd_id=cmd_id, action=action, state=label)
        fut = self.nav_client.send_goal_async(goal)

        def _on_goal_resp(f):
            try:
                gh = f.result()
            except Exception as exc:
                self._send_feedback("error", f"Nav2 下发失败：{exc}", cmd_id=cmd_id, action=action)
                return
            if not gh.accepted:
                self._send_feedback("error", f"Nav2 拒绝目标：{label}", cmd_id=cmd_id, action=action, state="导航被拒")
                return
            self._active_goal_handle = gh
            rfut = gh.get_result_async()

            def _on_result(rf):
                self._active_goal_handle = None
                try:
                    st_code = rf.result().status
                except Exception:
                    st_code = GoalStatus.STATUS_ABORTED
                if st_code == GoalStatus.STATUS_SUCCEEDED:
                    self._send_feedback("done", f"Nav2 已到达：{label}", cmd_id=cmd_id, action=action, state="已到达")
                elif st_code == GoalStatus.STATUS_CANCELED:
                    self._send_feedback("done", f"导航已取消：{label}", cmd_id=cmd_id, action=action, state="已取消")
                else:
                    self._send_feedback("error", f"Nav2 导航未完成 (status={st_code})：{label}", cmd_id=cmd_id, action=action, state="导航中断")

            rfut.add_done_callback(_on_result)

        fut.add_done_callback(_on_goal_resp)

    def _handle_command(self, cmd: dict):
        act = str(cmd.get("action") or "")
        lbl = str(cmd.get("label") or act)
        cid = str(cmd.get("cmd_id") or "")
        # Forward raw command to ROS 2 topic for any custom listener
        msg = String()
        msg.data = json.dumps(cmd, ensure_ascii=False)
        self.cmd_pub.publish(msg)

        if act in ("stop", "estop", "standby"):
            self._stop_car(cid, act, lbl)
        elif act in DEFAULT_GOALS:
            gx, gy, gyaw, desc = DEFAULT_GOALS[act]
            self._send_nav2_goal(gx, gy, gyaw, cid, act, desc)
        else:
            self._send_feedback("running", f"已转发自定义指令到 {self.args.cmd_topic}：{lbl}", cmd_id=cid, action=act)

    def _tick(self):
        self._poll_tf_fallback()
        if self.pose is None:
            return
        tx, ty, tyaw = self._transform_to_arena(*self.pose)
        local_calib = bool(
            self.args.map_slam_clean
            or self.args.map_1222
            or self.args.offset_x
            or self.args.offset_y
            or self.args.offset_yaw
            or abs(self.args.scale - 1.0) > 1e-6
        )
        payload = {
            "id": self.args.id,
            "type": "ros",
            "name": self.args.name,
            "x": round(tx, 4),
            "y": round(ty, 4),
            "yaw": round(tyaw, 4),
            "v": round(self.speed, 3),
            "state": self.state_text,
            "frame": "arena_1x",
            "calibrated": local_calib,
        }
        if self.battery is not None:
            payload["battery"] = self.battery
        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            self.endpoint, data=data, headers={"Content-Type": "application/json"}, method="POST"
        )
        try:
            with urllib.request.urlopen(req, timeout=0.4) as resp:
                res = json.loads(resp.read().decode("utf-8", errors="replace"))
            for cmd in (res.get("pending_commands") or []):
                self._handle_command(cmd)
        except Exception as exc:
            now = time.time()
            if now - self.last_err_ts > 5.0:
                self.last_err_ts = now
                self.get_logger().warning(f"POST {self.endpoint} failed: {exc}")


def main():
    parser = argparse.ArgumentParser(description="DriveCore ROS 2 (FishBot V2 + Nav2) 实车双向桥接节点")
    parser.add_argument("--server", default="http://127.0.0.1:8099", help="DriveCore 服务地址")
    parser.add_argument("--id", default="ros_car", help="车辆唯一 ID")
    parser.add_argument("--name", default="ROS车 (FishBot)", help="地图显示名称")
    parser.add_argument("--pose-source", choices=["amcl", "odom"], default="amcl", help="位姿来源")
    parser.add_argument("--amcl-topic", default="/amcl_pose", help="AMCL 话题名")
    parser.add_argument("--odom-topic", default="/odom", help="里程计话题名")
    parser.add_argument("--battery-topic", default="/battery", help="电池话题名")
    parser.add_argument("--cmd-topic", default="/drivecore/command", help="转发网页指令的 ROS 2 话题名")
    parser.add_argument("--vel-topic", default="/cmd_vel", help="急停发布零速的速度话题名")
    parser.add_argument("--rate", type=float, default=10.0, help="上报频率 Hz")
    parser.add_argument("--scale", type=float, default=1.0, help="坐标缩放系数")
    parser.add_argument("--offset-x", type=float, default=0.0, help="X 原点偏移 (m)")
    parser.add_argument("--offset-y", type=float, default=0.0, help="Y 原点偏移 (m)")
    parser.add_argument("--offset-yaw", type=float, default=0.0, help="航向角偏移 (deg)")
    parser.add_argument("--map-slam-clean", action="store_true", help="自动应用 slam_clean_map.yaml 逆变换 (map -> 逸夫楼 CAD 1x)")
    parser.add_argument("--map-1222", action="store_true", help="[旧图] 自动应用 2026-12-22 扫图逆变换 (map -> 逸夫楼 CAD 1x)")
    args = parser.parse_args()

    rclpy.init()
    node = RosCarBridgeNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
