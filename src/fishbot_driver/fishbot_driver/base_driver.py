import math
import socket
from typing import cast

import rclpy
try:
    import serial
except ImportError:
    serial = None
from geometry_msgs.msg import (
    Quaternion,
    TransformStamped,
    Twist,
    TwistWithCovariance,
    Vector3,
)
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import Float32MultiArray
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .fprotocol import FProtocol, FProtocolType
from .robot_proto import RobotProto


TRANSPORT_MODE = "udp"
PEER_IP = "192.168.4.1"
PEER_PORT = 8888
LOCAL_PORT = 8888
SERIAL_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
SERIAL_BAUDRATE = 115200
ALLOWED_BAUDRATES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
ODOM_DEBUG = 0
CMD_VEL_KEEPALIVE_RATE = 20.0
CMD_VEL_HOLD_TIMEOUT = 0.7
CMD_VEL_EPSILON = 1e-4

WHEEL_SPEED_FIELDS = (
    "left_front_wheel_speed",
    "left_back_wheel_speed",
    "right_back_wheel_speed",
    "right_front_wheel_speed",
)
CONFIG_STRING_FIELDS = {
    "comm_mode": 16,
    "wifi_sta_ssid": 33,
    "wifi_sta_pass": 64,
    "wifi_ap_ssid": 33,
    "wifi_ap_pass": 64,
    "wifi_mode": 16,
    "wifi_ssid": 33,
    "wifi_password": 64,
    "sta_ssid": 33,
    "sta_password": 64,
    "ap_ssid": 33,
    "ap_password": 64,
    "motor_mode": 16,
}
CONFIG_INT_FIELDS = {
    "odom_frequency",
    "serial_baud",
    "udp_camera_port",
    "udp_mic_port",
    "udp_spk_port",
    "udp_laser_port",
    "motor_timeout",
}
CONFIG_FLOAT_FIELDS = {
    "pid_kp",
    "pid_ki",
    "pid_kd",
    "pid_integral_up",
    "wheel_dis_2wd",
    "wheel_dis_4wd",
    "wheel_dis_a",
    "wheel_dis_b",
    "calib_mx",
    "calib_4dx",
    "calib_2dx",
    "calib_myaw",
    "calib_4dyaw",
    "calib_2dyaw",
}
CONFIG_PARAM_NAMES = tuple(CONFIG_INT_FIELDS | CONFIG_FLOAT_FIELDS | set(CONFIG_STRING_FIELDS))
CONFIG_LOG_GROUPS = (
    (
        "system",
        ("comm_mode", "motor_mode", "odom_frequency", "serial_baud", "motor_timeout"),
    ),
    ("udp", ("udp_camera_port", "udp_mic_port", "udp_spk_port", "udp_laser_port")),
    (
        "wifi current",
        ("wifi_mode", "wifi_ssid", "wifi_password"),
    ),
    (
        "wifi sta",
        ("wifi_sta_ssid", "wifi_sta_pass", "sta_ssid", "sta_password"),
    ),
    (
        "wifi ap",
        ("wifi_ap_ssid", "wifi_ap_pass", "ap_ssid", "ap_password"),
    ),
    ("pid", ("pid_kp", "pid_ki", "pid_kd", "pid_integral_up")),
    (
        "wheel",
        ("wheel_dis_2wd", "wheel_dis_4wd", "wheel_dis_a", "wheel_dis_b"),
    ),
    (
        "calibration",
        ("calib_mx", "calib_myaw", "calib_2dx", "calib_2dyaw", "calib_4dx", "calib_4dyaw"),
    ),
)


class FishBotBaseDriver(Node):
    def __init__(self):
        super().__init__("fishbot_base_driver")

        self.declare_parameter("transport_mode", TRANSPORT_MODE)
        self.declare_parameter("peer_ip", PEER_IP)
        self.declare_parameter("peer_port", PEER_PORT)
        self.declare_parameter("local_port", LOCAL_PORT)
        self.declare_parameter("serial_port", SERIAL_PORT)
        self.declare_parameter("serial_baudrate", SERIAL_BAUDRATE)
        self.declare_parameter("odom_debug", ODOM_DEBUG)
        self.declare_parameter("cmd_vel_keepalive_rate", CMD_VEL_KEEPALIVE_RATE)
        self.declare_parameter("cmd_vel_hold_timeout", CMD_VEL_HOLD_TIMEOUT)

        self.transport_mode = self._string_param("transport_mode").lower()
        self.peer_ip = self._string_param("peer_ip")
        self.peer_port = self._int_param("peer_port")
        self.local_port = self._int_param("local_port")
        self.serial_port = self._string_param("serial_port")
        self.serial_baudrate = self._int_param("serial_baudrate")
        self.odom_debug = self._int_param("odom_debug")
        self.cmd_vel_keepalive_rate = self._float_param("cmd_vel_keepalive_rate")
        self.cmd_vel_hold_timeout = self._float_param("cmd_vel_hold_timeout")

        self.sock = None
        self.serial_conn = None
        self.client_address = None
        self.current_time = 0.0
        self.last_time = 0.0
        self.udp_heartbeat_error_logged = False
        self.serial_heartbeat_error_logged = False
        self.last_cmd_vel_time = None
        self.last_cmd_vel = (0.0, 0.0, 0.0)
        self.cmd_vel_keepalive_active = False
        self.robot_config_loaded = False
        self.syncing_robot_config_params = False

        self._init_transport()

        self.handler = FProtocol(self.read_callback, self.write_callback)
        self.robot_proto = RobotProto()
        self.handler.set_self_node(0x0001, self.robot_proto)
        self.handler.add_other_node(0x0002, self.robot_proto)

        self.laser_pub = self.create_publisher(LaserScan, "scan", 10)
        self.battery_pub = self.create_publisher(BatteryState, "battery", 10)
        self.imu_pub = self.create_publisher(Imu, "imu", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.wheel_speeds_pub = self.create_publisher(
            Float32MultiArray, "wheel_speeds", 10
        )
        self.create_subscription(Twist, "cmd_vel", self.twist_callback, 10)
        self.create_subscription(
            Float32MultiArray, "wheel_speed_targets", self.wheel_speed_targets_callback, 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self.robot_proto.laser.callback = self.laser_callback
        self.robot_proto.battery.callback = self.battery_callback
        self.robot_proto.imu.callback = self.imu_callback
        self.robot_proto.odometry.callback = self.odometry_callback
        self.robot_proto.robot_config.callback = self.robot_config_callback

        self.declare_parameter("scan_mask_enabled", True)
        self.declare_parameter("scan_mask_min_deg", 16.0)
        self.declare_parameter("scan_mask_max_deg", 38.0)
        self.declare_parameter("scan_mask_max_range", 0.215)
        self.declare_parameter("cable_mask_enabled", False)
        self.declare_parameter("cable_mask_min_deg", -19.0)
        self.declare_parameter("cable_mask_max_deg", -9.0)
        self.declare_parameter("cable_mask_max_range", 0.20)
        self.scan_mask_enabled = bool(self.get_parameter("scan_mask_enabled").value)
        self.scan_mask_min_deg = float(self.get_parameter("scan_mask_min_deg").value)
        self.scan_mask_max_deg = float(self.get_parameter("scan_mask_max_deg").value)
        self.scan_mask_max_range = float(self.get_parameter("scan_mask_max_range").value)
        self.cable_mask_enabled = bool(self.get_parameter("cable_mask_enabled").value)
        self.cable_mask_min_deg = float(self.get_parameter("cable_mask_min_deg").value)
        self.cable_mask_max_deg = float(self.get_parameter("cable_mask_max_deg").value)
        self.cable_mask_max_range = float(self.get_parameter("cable_mask_max_range").value)
        if self.scan_mask_enabled:
            self.get_logger().info(
                f"已启用雷达尾部遮挡滤波: laser_link [{self.scan_mask_min_deg:.1f}°, "
                f"{self.scan_mask_max_deg:.1f}°], r <= {self.scan_mask_max_range:.2f}m"
            )
        if self.cable_mask_enabled:
            self.get_logger().info(
                f"已启用雷达走线遮挡滤波: laser_link [{self.cable_mask_min_deg:.1f}°, "
                f"{self.cable_mask_max_deg:.1f}°], r <= {self.cable_mask_max_range:.2f}m"
            )

        self._declare_robot_config_parameters()
        self.add_on_set_parameters_callback(self._robot_config_parameter_callback)

        self._publish_static_base_tf()

        self.create_timer(0.001, self.timer_cb)
        self.create_timer(1.0, self.heart_beat)
        keepalive_period = 1.0 / max(1.0, self.cmd_vel_keepalive_rate)
        self.create_timer(keepalive_period, self.cmd_vel_keepalive_cb)
        self.create_timer(0.5, self._request_robot_config_once)

        self.get_logger().info(f"transport mode: {self.transport_mode}")

    def _int_param(self, name: str) -> int:
        return int(cast(int, self.get_parameter(name).value))

    def _float_param(self, name: str) -> float:
        return float(cast(float, self.get_parameter(name).value))

    def _string_param(self, name: str) -> str:
        return str(cast(str, self.get_parameter(name).value))

    def _declare_robot_config_parameters(self):
        for name in sorted(CONFIG_INT_FIELDS):
            self.declare_parameter(name, 0)
        for name in sorted(CONFIG_FLOAT_FIELDS):
            self.declare_parameter(name, 0.0)
        for name in sorted(CONFIG_STRING_FIELDS):
            self.declare_parameter(name, "")

    def _request_robot_config_once(self):
        if self.robot_config_loaded:
            return
        self.robot_proto.read_robot_config(self.handler, 0x02)

    def _init_transport(self):
        if self.transport_mode == "udp":
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("0.0.0.0", self.local_port))
            self.sock.setblocking(False)
            self.get_logger().info(f"UDP listen on 0.0.0.0:{self.local_port}")
            return

        if self.transport_mode == "serial":
            if serial is None:
                raise RuntimeError(
                    "serial transport requires the python3-serial package"
                )
            if self.serial_baudrate not in ALLOWED_BAUDRATES:
                raise ValueError(f"unsupported serial baudrate: {self.serial_baudrate}")
            self.serial_conn = serial.Serial(
                port=self.serial_port,
                baudrate=self.serial_baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0,
                write_timeout=0,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
            self.get_logger().info(
                f"serial open: {self.serial_port} @ {self.serial_baudrate}"
            )
            return

        raise ValueError(f"unsupported transport mode: {self.transport_mode}")

    def heart_beat(self):
        if self.transport_mode == "udp" and self.sock is not None:
            try:
                self.sock.sendto(b"laser heart beat", (self.peer_ip, self.peer_port))
                self.udp_heartbeat_error_logged = False
            except OSError as exc:
                if not self.udp_heartbeat_error_logged:
                    self.get_logger().info(f"UDP heartbeat failed: {exc}")
                    self.udp_heartbeat_error_logged = True
        elif self.transport_mode == "serial" and self.serial_conn is not None:
            try:
                self.serial_conn.write(b"laser heart beat")
                self.serial_heartbeat_error_logged = False
            except Exception as exc:
                if not self.serial_heartbeat_error_logged:
                    self.get_logger().error(f"serial heartbeat failed: {exc}")
                    self.serial_heartbeat_error_logged = True
                raise SystemExit(1)

    def laser_callback(self, *_args):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "laser_link"

        laser_data = self.robot_proto.laser.to_json()
        self.current_time = laser_data["laser_s"] + laser_data["laser_ms"] / 1000.0
        scan_time = self.current_time - self.last_time
        if scan_time <= 0.0 or scan_time > 1.0:
            scan_time = 0.1
        self.last_time = self.current_time

        msg.scan_time = scan_time
        msg.angle_min = float(laser_data["angle_min"])
        msg.angle_max = float(laser_data["angle_max"])
        msg.angle_increment = float(laser_data["angle_increment"])
        msg.range_min = 0.1
        msg.range_max = 8.0

        ranges = list(laser_data["ranges"])[: laser_data["_ranges_size"]]
        normalized_ranges = []
        for value in ranges:
            if 100 <= value <= 8000:
                normalized_ranges.append(value / 1000.0)
            else:
                normalized_ranges.append(0.0)
        msg.ranges = list(reversed(normalized_ranges))

        intensities = list(laser_data["intensities"])[: laser_data["_intensities_size"]]
        msg.intensities = list(reversed([float(value) for value in intensities]))

        if (self.scan_mask_enabled or self.cable_mask_enabled) and msg.angle_increment > 0.0:
            n_int = len(msg.intensities)
            for idx, r in enumerate(msg.ranges):
                if r <= 0.0:
                    continue
                ang_deg = math.degrees(msg.angle_min + idx * msg.angle_increment)
                hit_screen = (
                    self.scan_mask_enabled
                    and r <= self.scan_mask_max_range
                    and self.scan_mask_min_deg <= ang_deg <= self.scan_mask_max_deg
                )
                hit_cable = (
                    self.cable_mask_enabled
                    and r <= self.cable_mask_max_range
                    and self.cable_mask_min_deg <= ang_deg <= self.cable_mask_max_deg
                )
                if hit_screen or hit_cable:
                    msg.ranges[idx] = 0.0
                    if idx < n_int:
                        msg.intensities[idx] = 0.0

        self.laser_pub.publish(msg)
        return 0

    def battery_callback(self, *_args):
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "battery_link"
        battery_data = self.robot_proto.battery.to_json()
        msg.voltage = battery_data["voltage"] / 1000.0
        msg.percentage = battery_data["quantity"] / 100.0
        msg.current = -battery_data["current"] / 1000.0
        msg.power_supply_status = battery_data["status"]
        self.battery_pub.publish(msg)
        return 0

    def imu_callback(self, *_args):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"

        imu_data = self.robot_proto.imu.to_json()
        quaternion = list(imu_data["quaternion"])
        linear_acceleration = list(imu_data["linear_acceleration"])
        angular_velocity = list(imu_data["angular_velocity"])

        msg.orientation.x = quaternion[0]
        msg.orientation.y = quaternion[1]
        msg.orientation.z = quaternion[2]
        msg.orientation.w = quaternion[3]

        msg.linear_acceleration = Vector3(
            x=linear_acceleration[0],
            y=linear_acceleration[1],
            z=linear_acceleration[2],
        )
        msg.angular_velocity = Vector3(
            x=angular_velocity[0],
            y=angular_velocity[1],
            z=angular_velocity[2],
        )
        self.imu_pub.publish(msg)
        return 0

    def odometry_callback(self, *_args):
        odom_data = self.robot_proto.odometry.to_json()
        position = list(odom_data["position"])
        quaternion = list(odom_data["quaternion"])
        linear = list(odom_data["linear"])
        angular = list(odom_data["angular"])

        now = self.get_clock().now().to_msg()

        msg = Odometry()
        msg.header.stamp = now
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_footprint"
        msg.pose.pose.position.x = position[0]
        msg.pose.pose.position.y = position[1]
        msg.pose.pose.position.z = position[2]
        msg.pose.pose.orientation = Quaternion(
            x=quaternion[0],
            y=quaternion[1],
            z=quaternion[2],
            w=quaternion[3],
        )
        msg.twist = TwistWithCovariance(
            twist=Twist(
                linear=Vector3(x=linear[0], y=linear[1], z=linear[2]),
                angular=Vector3(x=angular[0], y=angular[1], z=angular[2]),
            )
        )
        self.odom_pub.publish(msg)

        wheel_msg = Float32MultiArray()
        wheel_msg.data = [float(odom_data[name]) for name in WHEEL_SPEED_FIELDS]
        self.wheel_speeds_pub.publish(wheel_msg)

        transform = TransformStamped()
        transform.header.stamp = now
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_footprint"
        transform.transform.translation.x = position[0]
        transform.transform.translation.y = position[1]
        transform.transform.translation.z = position[2]
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

        if self.odom_debug:
            yaw = math.degrees(2.0 * math.asin(msg.pose.pose.orientation.z))
            self.get_logger().info(
                f"odom yaw={yaw:.2f} x={position[0]:.2f} y={position[1]:.2f}"
            )
        return 0

    def _publish_static_base_tf(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_footprint"
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = 0.0
        transform.transform.translation.y = 0.0
        transform.transform.translation.z = 0.0
        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = 0.0
        transform.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(transform)

    def twist_callback(self, msg):
        self.last_cmd_vel = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd_vel_time = self.get_clock().now()
        self.cmd_vel_keepalive_active = self._cmd_vel_nonzero(self.last_cmd_vel)
        self._write_twist(*self.last_cmd_vel)

    def cmd_vel_keepalive_cb(self):
        if not self.cmd_vel_keepalive_active or self.last_cmd_vel_time is None:
            return

        elapsed = (
            self.get_clock().now() - self.last_cmd_vel_time
        ).nanoseconds / 1_000_000_000.0
        if elapsed > self.cmd_vel_hold_timeout:
            self.cmd_vel_keepalive_active = False
            self.last_cmd_vel = (0.0, 0.0, 0.0)
            self._write_twist(0.0, 0.0, 0.0)
            return

        self._write_twist(*self.last_cmd_vel)

    def _cmd_vel_nonzero(self, values):
        return any(abs(value) > CMD_VEL_EPSILON for value in values)

    def _write_twist(self, linear_x, linear_y, angular_z):
        self.robot_proto.twist.linear_x = linear_x
        self.robot_proto.twist.linear_y = linear_y
        self.robot_proto.twist.angular_z = angular_z
        # 底盘固件在四轮速度字段非零时会优先执行"直接轮速"，导致 /cmd_vel
        # 的线速度/角速度被上一次 /wheel_speed_targets 的残留值覆盖（表现为
        # 只走直线、不会转、且一直保持旧速度）。这里清空四个轮速字段，让
        # /cmd_vel 成为唯一的控制来源；需要直接控轮时再发 /wheel_speed_targets。
        for field in WHEEL_SPEED_FIELDS:
            setattr(self.robot_proto.twist, field, 0.0)
        self.robot_proto.write_twist(self.handler, FProtocolType.TRANSPORT_DATA, 0x02)

    def wheel_speed_targets_callback(self, msg):
        if len(msg.data) < 4:
            self.get_logger().warn(
                "wheel_speed_targets requires 4 values: "
                "[left_front, left_back, right_back, right_front] in m/s"
            )
            return
        for field, value in zip(WHEEL_SPEED_FIELDS, msg.data[:4]):
            setattr(self.robot_proto.twist, field, float(value))
        # 直接控轮时清空线速度/角速度，避免残留的 /cmd_vel 值一起下发。
        self.robot_proto.twist.linear_x = 0.0
        self.robot_proto.twist.linear_y = 0.0
        self.robot_proto.twist.angular_z = 0.0
        self.robot_proto.write_twist(self.handler, FProtocolType.TRANSPORT_DATA, 0x02)

    def robot_config_callback(self, *_args):
        self.robot_config_loaded = True
        config = self._robot_config_to_params()
        self._log_robot_config(config)
        self._sync_robot_config_parameters(config)
        return 0

    def _robot_config_to_params(self):
        data = self.robot_proto.robot_config.to_json()
        config = {}
        for name in CONFIG_INT_FIELDS:
            config[name] = int(data[name])
        for name in CONFIG_FLOAT_FIELDS:
            config[name] = float(data[name])
        for name in CONFIG_STRING_FIELDS:
            config[name] = self._bytes_to_string(data[name])
        return config

    def _sync_robot_config_parameters(self, config):
        self.syncing_robot_config_params = True
        try:
            self.set_parameters(
                [Parameter(name, value=value) for name, value in sorted(config.items())]
            )
        finally:
            self.syncing_robot_config_params = False

    def _robot_config_parameter_callback(self, parameters):
        if self.syncing_robot_config_params or not self.robot_config_loaded:
            return SetParametersResult(successful=True)
        changed = False
        for parameter in parameters:
            name = parameter.name
            if name not in CONFIG_PARAM_NAMES:
                continue
            if name in CONFIG_INT_FIELDS:
                if parameter.type_ != Parameter.Type.INTEGER:
                    return SetParametersResult(
                        successful=False, reason=f"{name} must be an integer"
                    )
                setattr(self.robot_proto.robot_config, name, int(parameter.value))
            elif name in CONFIG_FLOAT_FIELDS:
                if parameter.type_ not in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    return SetParametersResult(
                        successful=False, reason=f"{name} must be a number"
                    )
                setattr(self.robot_proto.robot_config, name, float(parameter.value))
            elif name in CONFIG_STRING_FIELDS:
                if parameter.type_ != Parameter.Type.STRING:
                    return SetParametersResult(
                        successful=False, reason=f"{name} must be a string"
                    )
                self._set_robot_config_string(name, str(parameter.value))
            changed = True
        if changed:
            self.robot_proto.write_robot_config(
                self.handler, FProtocolType.SERVICE_REQUEST_WRITE, 0x02
            )
            self.get_logger().info("robot_config parameter update written to device")
        return SetParametersResult(successful=True)

    def _set_robot_config_string(self, name, value):
        size = CONFIG_STRING_FIELDS[name]
        encoded = value.encode("utf-8")[: size - 1]
        padded = list(encoded) + [0] * (size - len(encoded))
        setattr(self.robot_proto.robot_config, f"_{name}_size", size)
        setattr(self.robot_proto.robot_config, name, padded)

    @staticmethod
    def _bytes_to_string(value):
        raw = bytes(list(value))
        return raw.split(b"\x00", 1)[0].decode("utf-8", errors="ignore")

    def _log_robot_config(self, config):
        lines = ["robot_config from device:"]
        for title, names in CONFIG_LOG_GROUPS:
            values = ", ".join(f"{name}={config[name]}" for name in names)
            lines.append(f"  {title}: {values}")
        self.get_logger().info("\n".join(lines))

    def read_callback(self):
        if self.transport_mode == "udp":
            if self.sock is None:
                return None
            try:
                data, addr = self.sock.recvfrom(1400)
                self.client_address = addr
                return data
            except BlockingIOError:
                return None
            except OSError as exc:
                self.get_logger().error(f"UDP read failed: {exc}")
                return None

        if self.serial_conn is None:
            return None
        try:
            data = self.serial_conn.read(1400)
            return data or None
        except Exception as exc:
            self.get_logger().error(f"serial read failed: {exc}")
            raise SystemExit(1)

    def write_callback(self, data):
        if self.transport_mode == "udp":
            if self.sock is None:
                return
            try:
                self.sock.sendto(data, (self.peer_ip, self.peer_port))
            except OSError as exc:
                self.get_logger().error(f"UDP write failed: {exc}")
            return

        if self.serial_conn is None:
            return
        try:
            self.serial_conn.write(data)
        except Exception as exc:
            self.get_logger().error(f"serial write failed: {exc}")

    def timer_cb(self):
        self.handler.tick()

    def destroy_node(self):
        if self.sock is not None:
            self.sock.close()
        if self.serial_conn is not None:
            self.serial_conn.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FishBotBaseDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
