import json
import math
import statistics
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from fishbot_odom_calibration.calibration_values import (
    build_driver_calibration_values,
)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def rel_diff(a: float, b: float) -> float:
    denominator = max(abs(a), abs(b), 1e-9)
    return abs(a - b) / denominator


def safe_ratio(numerator: float, denominator: float) -> float:
    if abs(denominator) < 1e-9:
        return float("inf")
    return numerator / denominator


DRIVER_PARAM_NAMES = [
    "motor_mode",
    "calib_2dx",
    "calib_2dyaw",
    "calib_4dx",
    "calib_4dyaw",
    "calib_mx",
    "calib_myaw",
    "wheel_dis_2wd",
    "wheel_dis_4wd",
    "wheel_dis_a",
    "wheel_dis_b",
]


@dataclass
class PoseSample:
    x: float
    y: float
    yaw: float
    msg_stamp: float
    rx_time: float


@dataclass
class Accumulator:
    last: Optional[PoseSample] = None
    accum_yaw: float = 0.0
    distance: float = 0.0
    drift_x: float = 0.0
    drift_y: float = 0.0

    def reset(self, sample: PoseSample):
        self.last = sample
        self.accum_yaw = 0.0
        self.distance = 0.0
        self.drift_x = 0.0
        self.drift_y = 0.0

    def update(self, sample: PoseSample):
        if self.last is None:
            self.reset(sample)
            return
        dx = sample.x - self.last.x
        dy = sample.y - self.last.y
        self.distance += math.hypot(dx, dy)
        self.drift_x += dx
        self.drift_y += dy
        self.accum_yaw += normalize_angle(sample.yaw - self.last.yaw)
        self.last = sample

    @property
    def drift(self) -> float:
        return math.hypot(self.drift_x, self.drift_y)


@dataclass
class ImuAccumulator:
    last_yaw: Optional[float] = None
    accum_yaw: float = 0.0

    def reset(self, yaw: Optional[float]):
        self.last_yaw = yaw
        self.accum_yaw = 0.0

    def update(self, yaw: float):
        if self.last_yaw is None:
            self.last_yaw = yaw
            return
        self.accum_yaw += normalize_angle(yaw - self.last_yaw)
        self.last_yaw = yaw


@dataclass
class TrialResult:
    left_wheel_yaw: float
    left_laser_yaw: float
    left_imu_yaw: Optional[float]
    left_laser_drift: float
    right_wheel_yaw: float
    right_laser_yaw: float
    right_imu_yaw: Optional[float]
    right_laser_drift: float
    forward_wheel_distance: float
    forward_laser_distance: float
    backward_wheel_distance: float
    backward_laser_distance: float
    stamp_delta_max: float
    warnings: list[str] = field(default_factory=list)

    @property
    def yaw_scale_left(self) -> float:
        return safe_ratio(abs(self.left_laser_yaw), abs(self.left_wheel_yaw))

    @property
    def yaw_scale_right(self) -> float:
        return safe_ratio(abs(self.right_laser_yaw), abs(self.right_wheel_yaw))

    @property
    def forward_distance_scale(self) -> float:
        return safe_ratio(self.forward_laser_distance, self.forward_wheel_distance)

    @property
    def backward_distance_scale(self) -> float:
        return safe_ratio(self.backward_laser_distance, self.backward_wheel_distance)

    @property
    def distance_scale(self) -> float:
        return statistics.median(
            [self.forward_distance_scale, self.backward_distance_scale]
        )


class Rf2oOdomCalibrator(Node):
    def __init__(self):
        super().__init__("rf2o_odom_calibrator")
        self._declare_parameters()
        self._load_parameters()

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.create_subscription(Odometry, self.wheel_odom_topic, self._wheel_cb, 30)
        self.create_subscription(Odometry, self.laser_odom_topic, self._laser_cb, 30)
        if self.use_imu:
            self.create_subscription(Imu, self.imu_topic, self._imu_cb, 30)
        self.get_params_client = self.create_client(
            GetParameters, f"{self.base_driver_node}/get_parameters"
        )
        self.set_params_client = self.create_client(
            SetParameters, f"{self.base_driver_node}/set_parameters"
        )
        self.create_service(Trigger, "~/start", self._start_srv)
        self.create_service(Trigger, "~/stop", self._stop_srv)

        self.wheel_sample: Optional[PoseSample] = None
        self.laser_sample: Optional[PoseSample] = None
        self.imu_yaw: Optional[float] = None
        self.wheel_acc = Accumulator()
        self.laser_acc = Accumulator()
        self.imu_acc = ImuAccumulator()
        self.trials: list[TrialResult] = []
        self.trial_index = 0
        self.phase = "idle"
        self.phase_started = self._now()
        self.settle_until = 0.0
        self.left_result = None
        self.right_result = None
        self.forward_result = None
        self.backward_result = None
        self.max_stamp_delta_seen = 0.0
        self.recovery_phase = None
        self.recovery_started = 0.0
        self.recovery_reason = ""
        self.pending_autostart = self.start_on_launch
        self.config_future = None
        self.write_future = None
        self.pending_report = None

        self.timer = self.create_timer(1.0 / self.control_rate, self._tick)
        self.get_logger().info(
            "RF2O odom calibrator is idle. Call ~/start or set start_on_launch:=true."
        )

    def _declare_parameters(self):
        defaults = {
            "wheel_odom_topic": "/odom",
            "laser_odom_topic": "/odom_rf2o",
            "imu_topic": "/imu",
            "cmd_vel_topic": "/cmd_vel",
            "base_driver_node": "/fishbot_base_driver",
            "use_imu": False,
            "start_on_launch": True,
            "write_robot_config": True,
            "motor_mode": "diff_2wd",
            "turns_per_trial": 2.0,
            "trial_count": 2,
            "angular_speed": 0.35,
            "linear_speed": 0.12,
            "straight_distance": 0.5,
            "backward_distance": 0.5,
            "settle_time": 2.0,
            "control_rate": 20.0,
            "phase_timeout": 60.0,
            "max_topic_age": 0.5,
            "topic_recovery_timeout": 3.0,
            "max_stamp_delta": 0.3,
            "yaw_lr_tolerance": 0.05,
            "imu_yaw_tolerance": 0.05,
            "max_rotation_xy_drift": 0.35,
            "min_yaw": 0.9 * 4.0 * math.pi,
            "min_distance": 0.2,
            "calib_2dx_old": 1.0,
            "calib_2dyaw_old": 1.0,
            "calib_4dx_old": 1.0,
            "calib_4dyaw_old": 1.0,
            "calib_mx_old": 1.0,
            "calib_myaw_old": 1.0,
            "wheel_dis_2wd_old": 165.0,
            "wheel_dis_4wd_old": 330.0,
            "report_path": "/tmp/fishbot_odom_calibration_report.json",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _load_parameters(self):
        self.wheel_odom_topic = self._param("wheel_odom_topic")
        self.laser_odom_topic = self._param("laser_odom_topic")
        self.imu_topic = self._param("imu_topic")
        self.cmd_vel_topic = self._param("cmd_vel_topic")
        self.base_driver_node = str(self._param("base_driver_node"))
        self.use_imu = bool(self._param("use_imu"))
        self.start_on_launch = bool(self._param("start_on_launch"))
        self.write_robot_config = bool(self._param("write_robot_config"))
        self.motor_mode = str(self._param("motor_mode"))
        self.turns_per_trial = float(self._param("turns_per_trial"))
        self.trial_count = int(self._param("trial_count"))
        self.angular_speed = abs(float(self._param("angular_speed")))
        self.linear_speed = abs(float(self._param("linear_speed")))
        self.straight_distance = float(self._param("straight_distance"))
        self.backward_distance = float(self._param("backward_distance"))
        self.settle_time = float(self._param("settle_time"))
        self.control_rate = float(self._param("control_rate"))
        self.phase_timeout = float(self._param("phase_timeout"))
        self.max_topic_age = float(self._param("max_topic_age"))
        self.topic_recovery_timeout = float(self._param("topic_recovery_timeout"))
        self.max_stamp_delta = float(self._param("max_stamp_delta"))
        self.yaw_lr_tolerance = float(self._param("yaw_lr_tolerance"))
        self.imu_yaw_tolerance = float(self._param("imu_yaw_tolerance"))
        self.max_rotation_xy_drift = float(self._param("max_rotation_xy_drift"))
        self.min_yaw = float(self._param("min_yaw"))
        self.min_distance = float(self._param("min_distance"))
        self.report_path = str(self._param("report_path"))
        self.old_calibs = {
            "calib_2dx": float(self._param("calib_2dx_old")),
            "calib_2dyaw": float(self._param("calib_2dyaw_old")),
            "calib_4dx": float(self._param("calib_4dx_old")),
            "calib_4dyaw": float(self._param("calib_4dyaw_old")),
            "calib_mx": float(self._param("calib_mx_old")),
            "calib_myaw": float(self._param("calib_myaw_old")),
            "wheel_dis_2wd": float(self._param("wheel_dis_2wd_old")),
            "wheel_dis_4wd": float(self._param("wheel_dis_4wd_old")),
        }

    def _param(self, name: str):
        return self.get_parameter(name).value

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _wheel_cb(self, msg: Odometry):
        self.wheel_sample = self._pose_sample(msg)
        if self._collecting():
            self.wheel_acc.update(self.wheel_sample)
            self._record_stamp_delta()

    def _laser_cb(self, msg: Odometry):
        self.laser_sample = self._pose_sample(msg)
        if self._collecting():
            self.laser_acc.update(self.laser_sample)
            self._record_stamp_delta()

    def _imu_cb(self, msg: Imu):
        self.imu_yaw = yaw_from_quaternion(msg.orientation)
        if self._collecting():
            self.imu_acc.update(self.imu_yaw)

    def _pose_sample(self, msg: Odometry) -> PoseSample:
        pose = msg.pose.pose
        return PoseSample(
            x=float(pose.position.x),
            y=float(pose.position.y),
            yaw=yaw_from_quaternion(pose.orientation),
            msg_stamp=stamp_to_sec(msg.header.stamp),
            rx_time=self._now(),
        )

    def _collecting(self) -> bool:
        return self.phase in ("left", "right", "forward", "backward")

    def _record_stamp_delta(self):
        if self.wheel_sample is None or self.laser_sample is None:
            return
        delta = abs(self.wheel_sample.msg_stamp - self.laser_sample.msg_stamp)
        self.max_stamp_delta_seen = max(self.max_stamp_delta_seen, delta)

    def _start_srv(self, _request, response):
        ok, message = self._start()
        response.success = ok
        response.message = message
        return response

    def _stop_srv(self, _request, response):
        self._finish("Stopped by service request", aborted=True)
        response.success = True
        response.message = "calibration stopped"
        return response

    def _start(self):
        if self.phase != "idle":
            return False, f"calibration already running in phase {self.phase}"
        ok, reason = self._topics_ready()
        if not ok:
            return False, reason
        ok, reason = self._request_driver_parameters()
        if not ok:
            return False, reason
        self.phase = "loading_config"
        self.get_logger().info(f"Reading current robot config from {self.base_driver_node}")
        return True, "calibration will start after reading robot config"

    def _begin_calibration(self):
        self.trials = []
        self.trial_index = 1
        self.left_result = None
        self.right_result = None
        self.forward_result = None
        self.backward_result = None
        self.get_logger().info(
            f"Starting odom calibration: {self.trial_count} trials, "
            f"{self.turns_per_trial:.1f} turns each direction, "
            f"{self.straight_distance:.2f} m forward, "
            f"{self.backward_distance:.2f} m backward."
        )
        self._enter_phase("left")

    def _request_driver_parameters(self):
        if not self.get_params_client.service_is_ready():
            self.get_params_client.wait_for_service(timeout_sec=0.1)
        if not self.get_params_client.service_is_ready():
            return False, f"waiting for {self.base_driver_node}/get_parameters"
        request = GetParameters.Request()
        request.names = DRIVER_PARAM_NAMES
        self.config_future = self.get_params_client.call_async(request)
        return True, "ok"

    def _tick(self):
        if self.pending_autostart and self.phase == "idle":
            ok, message = self._start()
            if ok:
                self.pending_autostart = False
            else:
                self.get_logger().info(message)
            return
        if self.phase == "idle":
            return
        if self.phase == "loading_config":
            self._check_config_load()
            return
        if self.phase == "writing_config":
            self._check_config_write()
            return
        if self.phase == "waiting_for_topics":
            self._check_topic_recovery()
            return
        if self.phase == "settle":
            self._publish_stop()
            if self._now() >= self.settle_until:
                self._after_settle()
            return
        ok, reason = self._topics_ready()
        if not ok:
            self._start_topic_recovery(reason)
            return
        if self._now() - self.phase_started > self.phase_timeout:
            self._finish(f"Phase {self.phase} timed out", aborted=True)
            return
        if self.phase == "left":
            self._publish_cmd(0.0, self.angular_speed)
            if abs(self.laser_acc.accum_yaw) >= self._target_yaw():
                self.left_result = self._capture_rotation_result()
                self._log_segment_diff(
                    "left turn",
                    abs(self.left_result["wheel_yaw"]),
                    abs(self.left_result["laser_yaw"]),
                    "rad",
                )
                self._enter_settle("right")
        elif self.phase == "right":
            self._publish_cmd(0.0, -self.angular_speed)
            if abs(self.laser_acc.accum_yaw) >= self._target_yaw():
                self.right_result = self._capture_rotation_result()
                self._log_segment_diff(
                    "right turn",
                    abs(self.right_result["wheel_yaw"]),
                    abs(self.right_result["laser_yaw"]),
                    "rad",
                )
                self._enter_settle("forward")
        elif self.phase == "forward":
            self._publish_cmd(self.linear_speed, 0.0)
            if self.laser_acc.distance >= self.straight_distance:
                self.forward_result = self._capture_distance_result()
                self._log_segment_diff(
                    "forward",
                    self.forward_result["wheel_distance"],
                    self.forward_result["laser_distance"],
                    "m",
                )
                self._enter_settle("backward")
        elif self.phase == "backward":
            self._publish_cmd(-self.linear_speed, 0.0)
            if self.laser_acc.distance >= self.backward_distance:
                self.backward_result = self._capture_distance_result()
                self._log_segment_diff(
                    "backward",
                    self.backward_result["wheel_distance"],
                    self.backward_result["laser_distance"],
                    "m",
                )
                self._finish_trial()
                if self.trial_index >= self.trial_count:
                    self._finish("Calibration complete", aborted=False)
                else:
                    self.trial_index += 1
                    self._enter_settle("left")

    def _start_topic_recovery(self, reason: str):
        self._publish_stop()
        if self.topic_recovery_timeout <= 0.0:
            self._finish(reason, aborted=True)
            return
        self.recovery_phase = self.phase
        self.recovery_started = self._now()
        self.recovery_reason = reason
        self.phase = "waiting_for_topics"
        self.get_logger().warn(
            f"{reason}; robot stopped, waiting up to "
            f"{self.topic_recovery_timeout:.1f}s for topic recovery"
        )

    def _check_topic_recovery(self):
        self._publish_stop()
        ok, reason = self._topics_ready()
        if ok:
            phase = self.recovery_phase
            self.recovery_phase = None
            self.recovery_reason = ""
            self.get_logger().warn(
                f"Topics recovered; restarting trial {self.trial_index} "
                f"phase {phase}"
            )
            self._enter_phase(phase)
            return
        if self._now() - self.recovery_started > self.topic_recovery_timeout:
            original_reason = self.recovery_reason or reason
            self._finish(
                f"{original_reason}; topic recovery timed out after "
                f"{self.topic_recovery_timeout:.1f}s",
                aborted=True,
            )

    def _topics_ready(self):
        now = self._now()
        missing = []
        if self.wheel_sample is None:
            missing.append(self.wheel_odom_topic)
        if self.laser_sample is None:
            missing.append(self.laser_odom_topic)
        if self.use_imu and self.imu_yaw is None:
            missing.append(self.imu_topic)
        if missing:
            return False, f"Waiting for topics: {', '.join(missing)}"
        if now - self.wheel_sample.rx_time > self.max_topic_age:
            return False, f"{self.wheel_odom_topic} timed out"
        if now - self.laser_sample.rx_time > self.max_topic_age:
            return False, f"{self.laser_odom_topic} timed out"
        return True, "ok"

    def _target_yaw(self) -> float:
        return abs(self.turns_per_trial) * 2.0 * math.pi

    def _check_config_load(self):
        if self.config_future is None or not self.config_future.done():
            self._publish_stop()
            return
        try:
            response = self.config_future.result()
        except Exception as exc:
            self._finish(f"Failed to read robot config: {exc}", aborted=True)
            return
        if len(response.values) != len(DRIVER_PARAM_NAMES):
            self._finish("Failed to read robot config: invalid response size", aborted=True)
            return
        try:
            values = {
                name: self._parameter_value_to_python(value)
                for name, value in zip(DRIVER_PARAM_NAMES, response.values)
            }
            self.motor_mode = str(values["motor_mode"])
            self.old_calibs = {
                "calib_2dx": float(values["calib_2dx"]),
                "calib_2dyaw": float(values["calib_2dyaw"]),
                "calib_4dx": float(values["calib_4dx"]),
                "calib_4dyaw": float(values["calib_4dyaw"]),
                "calib_mx": float(values["calib_mx"]),
                "calib_myaw": float(values["calib_myaw"]),
                "wheel_dis_2wd": float(values["wheel_dis_2wd"]),
                "wheel_dis_4wd": float(values["wheel_dis_4wd"]),
                "wheel_dis_a": float(values["wheel_dis_a"]),
                "wheel_dis_b": float(values["wheel_dis_b"]),
            }
        except (TypeError, ValueError) as exc:
            self._finish(f"Failed to parse robot config parameters: {exc}", aborted=True)
            return
        self.config_future = None
        self.get_logger().info(
            "Current robot config loaded: "
            f"motor_mode={self.motor_mode}, "
            + ", ".join(f"{name}={value:.6g}" for name, value in self.old_calibs.items())
        )
        self._begin_calibration()

    @staticmethod
    def _parameter_value_to_python(value):
        if value.type == ParameterType.PARAMETER_BOOL:
            return value.bool_value
        if value.type == ParameterType.PARAMETER_INTEGER:
            return value.integer_value
        if value.type == ParameterType.PARAMETER_DOUBLE:
            return value.double_value
        if value.type == ParameterType.PARAMETER_STRING:
            return value.string_value
        return None

    def _enter_phase(self, phase: str):
        self.phase = phase
        self.phase_started = self._now()
        self.max_stamp_delta_seen = 0.0
        self.wheel_acc.reset(self.wheel_sample)
        self.laser_acc.reset(self.laser_sample)
        self.imu_acc.reset(self.imu_yaw if self.use_imu else None)
        self.get_logger().info(f"Trial {self.trial_index}/{self.trial_count}: {phase}")

    def _enter_settle(self, next_phase: str):
        self._publish_stop()
        self.phase = "settle"
        self.next_phase = next_phase
        self.settle_until = self._now() + self.settle_time
        self.get_logger().info(f"Settling for {self.settle_time:.1f}s")

    def _after_settle(self):
        self._enter_phase(self.next_phase)

    def _capture_rotation_result(self):
        return {
            "wheel_yaw": self.wheel_acc.accum_yaw,
            "laser_yaw": self.laser_acc.accum_yaw,
            "imu_yaw": self.imu_acc.accum_yaw if self.use_imu else None,
            "laser_drift": self.laser_acc.drift,
            "stamp_delta_max": self.max_stamp_delta_seen,
        }

    def _capture_distance_result(self):
        return {
            "wheel_distance": self.wheel_acc.distance,
            "laser_distance": self.laser_acc.distance,
            "stamp_delta_max": self.max_stamp_delta_seen,
        }

    def _log_segment_diff(self, name: str, wheel_value: float, laser_value: float, unit: str):
        scale = safe_ratio(laser_value, wheel_value)
        diff_percent = rel_diff(wheel_value, laser_value) * 100.0
        self.get_logger().info(
            f"Trial {self.trial_index}/{self.trial_count} {name}: "
            f"wheel={wheel_value:.4f}{unit}, rf2o={laser_value:.4f}{unit}, "
            f"scale={scale:.4f}, diff={diff_percent:.2f}%"
        )

    def _finish_trial(self):
        warnings = []
        trial = TrialResult(
            left_wheel_yaw=self.left_result["wheel_yaw"],
            left_laser_yaw=self.left_result["laser_yaw"],
            left_imu_yaw=self.left_result["imu_yaw"],
            left_laser_drift=self.left_result["laser_drift"],
            right_wheel_yaw=self.right_result["wheel_yaw"],
            right_laser_yaw=self.right_result["laser_yaw"],
            right_imu_yaw=self.right_result["imu_yaw"],
            right_laser_drift=self.right_result["laser_drift"],
            forward_wheel_distance=self.forward_result["wheel_distance"],
            forward_laser_distance=self.forward_result["laser_distance"],
            backward_wheel_distance=self.backward_result["wheel_distance"],
            backward_laser_distance=self.backward_result["laser_distance"],
            stamp_delta_max=max(
                self.left_result["stamp_delta_max"],
                self.right_result["stamp_delta_max"],
                self.forward_result["stamp_delta_max"],
                self.backward_result["stamp_delta_max"],
                self.max_stamp_delta_seen,
            ),
            warnings=warnings,
        )
        self._validate_trial(trial)
        self.trials.append(trial)
        self.get_logger().info(
            "Trial result: "
            f"yaw_scale_left={trial.yaw_scale_left:.4f}, "
            f"yaw_scale_right={trial.yaw_scale_right:.4f}, "
            f"forward_scale={trial.forward_distance_scale:.4f}, "
            f"backward_scale={trial.backward_distance_scale:.4f}, "
            f"distance_scale={trial.distance_scale:.4f}"
        )
        for warning in warnings:
            self.get_logger().warn(warning)

    def _validate_trial(self, trial: TrialResult):
        if abs(trial.left_wheel_yaw) < self.min_yaw:
            trial.warnings.append("left wheel yaw accumulation is too small")
        if abs(trial.right_wheel_yaw) < self.min_yaw:
            trial.warnings.append("right wheel yaw accumulation is too small")
        if trial.forward_wheel_distance < self.min_distance:
            trial.warnings.append("forward wheel distance is too small")
        if trial.backward_wheel_distance < self.min_distance:
            trial.warnings.append("backward wheel distance is too small")
        if (
            math.copysign(1.0, trial.left_wheel_yaw)
            != math.copysign(1.0, trial.left_laser_yaw)
        ):
            trial.warnings.append("left turn wheel yaw and RF2O yaw signs differ")
        if (
            math.copysign(1.0, trial.right_wheel_yaw)
            != math.copysign(1.0, trial.right_laser_yaw)
        ):
            trial.warnings.append("right turn wheel yaw and RF2O yaw signs differ")
        if rel_diff(trial.yaw_scale_left, trial.yaw_scale_right) > self.yaw_lr_tolerance:
            trial.warnings.append("left/right yaw scales differ by more than tolerance")
        if trial.left_laser_drift > self.max_rotation_xy_drift:
            trial.warnings.append("RF2O drift during left rotation is too large")
        if trial.right_laser_drift > self.max_rotation_xy_drift:
            trial.warnings.append("RF2O drift during right rotation is too large")
        if trial.stamp_delta_max > self.max_stamp_delta:
            trial.warnings.append("wheel odom and RF2O message stamps differ too much")
        if self.use_imu:
            left_imu_diff = rel_diff(
                abs(trial.left_laser_yaw),
                abs(trial.left_imu_yaw or 0.0),
            )
            if left_imu_diff > self.imu_yaw_tolerance:
                trial.warnings.append(
                    "left RF2O yaw and IMU yaw differ by more than tolerance"
                )
            right_imu_diff = rel_diff(
                abs(trial.right_laser_yaw),
                abs(trial.right_imu_yaw or 0.0),
            )
            if right_imu_diff > self.imu_yaw_tolerance:
                trial.warnings.append(
                    "right RF2O yaw and IMU yaw differ by more than tolerance"
                )

    def _finish(self, message: str, aborted: bool):
        self._publish_stop()
        self.recovery_phase = None
        self.recovery_reason = ""
        if aborted:
            self.get_logger().error(message)
        elif self.trials:
            report = self._build_report(message)
            self._write_report(report)
            self._log_report(report)
            if self.write_robot_config:
                if self._start_config_write(report):
                    self.phase = "writing_config"
                    return
            self.phase = "idle"
            return
        self.phase = "idle"

    def _build_report(self, message: str):
        left_scales = [trial.yaw_scale_left for trial in self.trials]
        right_scales = [trial.yaw_scale_right for trial in self.trials]
        distance_scales = [trial.distance_scale for trial in self.trials]
        forward_scales = [trial.forward_distance_scale for trial in self.trials]
        backward_scales = [trial.backward_distance_scale for trial in self.trials]
        yaw_scale_left = statistics.median(left_scales)
        yaw_scale_right = statistics.median(right_scales)
        yaw_scale_avg = (yaw_scale_left + yaw_scale_right) / 2.0
        distance_scale = statistics.median(distance_scales)
        left_right_diff = rel_diff(yaw_scale_left, yaw_scale_right)
        reliable = left_right_diff <= self.yaw_lr_tolerance
        warnings = []
        for index, trial in enumerate(self.trials, start=1):
            warnings.extend([f"trial {index}: {warning}" for warning in trial.warnings])
        if warnings:
            reliable = False
        suggested = self._suggest_driver_values(yaw_scale_avg, distance_scale)
        return {
            "message": message,
            "motor_mode": self.motor_mode,
            "trial_count": len(self.trials),
            "yaw_scale_left": yaw_scale_left,
            "yaw_scale_right": yaw_scale_right,
            "yaw_scale_avg": yaw_scale_avg,
            "forward_distance_scale": statistics.median(forward_scales),
            "backward_distance_scale": statistics.median(backward_scales),
            "distance_scale": distance_scale,
            "left_right_yaw_scale_diff_percent": left_right_diff * 100.0,
            "reliable": reliable,
            "old_driver_values": self.old_calibs,
            "suggested_driver_values": suggested,
            "trials": [self._trial_to_dict(trial) for trial in self.trials],
            "warnings": warnings,
        }

    def _suggest_driver_values(self, yaw_scale: float, distance_scale: float):
        return build_driver_calibration_values(
            self.motor_mode,
            self.old_calibs,
            yaw_scale,
            distance_scale,
        )

    def _config_values_to_write(self, report):
        suggested = report["suggested_driver_values"]
        if self.motor_mode == "diff_2wd":
            names = ("calib_2dx", "calib_2dyaw")
        elif self.motor_mode == "diff_4wd":
            names = ("calib_4dx", "calib_4dyaw")
        else:
            names = ("calib_mx", "calib_myaw")
        return {name: float(suggested[name]) for name in names}

    def _start_config_write(self, report) -> bool:
        values = self._config_values_to_write(report)
        if not values:
            self.get_logger().warn("No calibration parameters to write")
            return False
        if not self.set_params_client.service_is_ready():
            self.set_params_client.wait_for_service(timeout_sec=0.1)
        if not self.set_params_client.service_is_ready():
            self.get_logger().error(f"{self.base_driver_node}/set_parameters is not available")
            return False

        write_preview = []
        request = SetParameters.Request()
        for name, new_value in values.items():
            old_value = float(self.old_calibs[name])
            delta = new_value - old_value
            delta_percent = safe_ratio(delta, old_value) * 100.0
            write_preview.append(
                {
                    "name": name,
                    "old": old_value,
                    "new": new_value,
                    "delta": delta,
                    "delta_percent": delta_percent,
                }
            )
            self.get_logger().info(
                f"Writing calibration {name}: old={old_value:.6g}, "
                f"new={new_value:.6g}, delta={delta:.6g} ({delta_percent:.2f}%)"
            )
            request.parameters.append(
                Parameter(name=name, value=float(new_value)).to_parameter_msg()
            )

        report["write_preview"] = write_preview
        self.pending_report = report
        self.write_future = self.set_params_client.call_async(request)
        self.get_logger().info(f"Writing calibration parameters to {self.base_driver_node}")
        return True

    def _check_config_write(self):
        if self.write_future is None or not self.write_future.done():
            self._publish_stop()
            return
        report = self.pending_report or {}
        try:
            response = self.write_future.result()
            results = []
            all_ok = True
            for preview, result in zip(report.get("write_preview", []), response.results):
                item = dict(preview)
                item["successful"] = bool(result.successful)
                item["reason"] = result.reason
                results.append(item)
                all_ok = all_ok and bool(result.successful)
                if result.successful:
                    self.get_logger().info(f"Calibration parameter written: {item['name']}")
                else:
                    self.get_logger().error(
                        f"Failed to write {item['name']}: {result.reason}"
                    )
            report["write_results"] = results
            report["write_successful"] = all_ok
            self._write_report(report)
        except Exception as exc:
            self.get_logger().error(f"Failed to write calibration parameters: {exc}")
            report["write_successful"] = False
            report["write_error"] = str(exc)
            self._write_report(report)
        finally:
            self.write_future = None
            self.pending_report = None
            self.phase = "idle"

    def _trial_to_dict(self, trial: TrialResult):
        return {
            "yaw_scale_left": trial.yaw_scale_left,
            "yaw_scale_right": trial.yaw_scale_right,
            "distance_scale": trial.distance_scale,
            "left_wheel_yaw": trial.left_wheel_yaw,
            "left_laser_yaw": trial.left_laser_yaw,
            "left_imu_yaw": trial.left_imu_yaw,
            "left_laser_drift": trial.left_laser_drift,
            "right_wheel_yaw": trial.right_wheel_yaw,
            "right_laser_yaw": trial.right_laser_yaw,
            "right_imu_yaw": trial.right_imu_yaw,
            "right_laser_drift": trial.right_laser_drift,
            "forward_wheel_distance": trial.forward_wheel_distance,
            "forward_laser_distance": trial.forward_laser_distance,
            "backward_wheel_distance": trial.backward_wheel_distance,
            "backward_laser_distance": trial.backward_laser_distance,
            "stamp_delta_max": trial.stamp_delta_max,
            "warnings": trial.warnings,
        }

    def _write_report(self, report):
        path = Path(self.report_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(report, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        self.get_logger().info(f"Calibration report written to {path}")

    def _log_report(self, report):
        suggested = report["suggested_driver_values"]
        self.get_logger().info(
            "Calibration report: "
            f"yaw_scale_left={report['yaw_scale_left']:.4f}, "
            f"yaw_scale_right={report['yaw_scale_right']:.4f}, "
            f"yaw_scale_avg={report['yaw_scale_avg']:.4f}, "
            f"forward_scale={report['forward_distance_scale']:.4f}, "
            f"backward_scale={report['backward_distance_scale']:.4f}, "
            f"distance_scale={report['distance_scale']:.4f}, "
            f"left/right diff={report['left_right_yaw_scale_diff_percent']:.2f}%, "
            f"reliable={report['reliable']}"
        )
        self.get_logger().info(f"Suggested driver values: {suggested}")
        for warning in report["warnings"]:
            self.get_logger().warn(warning)

    def _publish_cmd(self, linear_x: float, angular_z: float):
        msg = Twist()
        msg.linear.x = linear_x
        msg.angular.z = angular_z
        self.cmd_pub.publish(msg)

    def _publish_stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = Rf2oOdomCalibrator()
    try:
        rclpy.spin(node)
    finally:
        node._publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
