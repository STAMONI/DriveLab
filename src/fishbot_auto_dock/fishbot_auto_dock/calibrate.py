"""Measure the final base_link pose from a robot already charging in its dock."""

import argparse
import math
import os
import re
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from .detector import wrap
from .dock_node import yaw_from_quaternion


def base_in_dock(dock_x, dock_y, dock_yaw):
    """Invert the detected dock pose (dock in base) to get base in dock."""
    c, s = math.cos(dock_yaw), math.sin(dock_yaw)
    return (-c * dock_x - s * dock_y,
            s * dock_x - c * dock_y,
            wrap(-dock_yaw))


def summarize(samples):
    """Return mean pose and maximum deviations; raises on an unstable target."""
    n = len(samples)
    x = sum(sample[0] for sample in samples) / n
    y = sum(sample[1] for sample in samples) / n
    yaw = math.atan2(sum(math.sin(sample[2]) for sample in samples),
                     sum(math.cos(sample[2]) for sample in samples))
    max_position_error = max(math.hypot(sample[0] - x, sample[1] - y)
                             for sample in samples)
    max_yaw_error = max(abs(wrap(sample[2] - yaw)) for sample in samples)
    if max_position_error > 0.015 or max_yaw_error > 0.10:
        raise ValueError('Detection is unstable: max position {:.3f} m, yaw {:.3f} rad'.format(
            max_position_error, max_yaw_error))
    return x, y, yaw, max_position_error, max_yaw_error


def write_config(path, pose):
    """Update only the four calibration values, preserving the rest of YAML."""
    with open(path, encoding='utf-8') as stream:
        contents = stream.read()
    values = {
        'calibrated': 'true',
        'target_base_x_m': '{:.6f}'.format(pose[0]),
        'target_base_y_m': '{:.6f}'.format(pose[1]),
        'target_base_yaw_rad': '{:.9f}'.format(pose[2]),
    }
    for key, value in values.items():
        pattern = r'(?m)^([ \t]*' + re.escape(key) + r':[ \t]*)([^#\n]*)(.*)$'
        contents, count = re.subn(
            pattern,
            lambda match: match[1] + value + match[2][len(match[2].rstrip()):] + match[3],
            contents)
        if count != 1:
            raise ValueError('Expected exactly one {} in {}'.format(key, path))
    directory = os.path.dirname(os.path.abspath(path))
    descriptor, temporary = tempfile.mkstemp(prefix='.dock_calibration_', dir=directory)
    try:
        os.chmod(temporary, os.stat(path).st_mode)
        with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
            stream.write(contents)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


class Calibrator(Node):
    def __init__(self, sample_count, charging_status, require_charging=True):
        super().__init__('fishbot_dock_calibrator')
        self.sample_count = sample_count
        self.charging_status = charging_status
        self.require_charging = require_charging
        self.samples = []
        self.battery_status = None
        self.battery_current = None
        self.battery_at = 0.0
        self.charging_since = 0.0
        self.detections_seen = 0
        self.last_detection_at = 0.0
        self.create_subscription(BatteryState, '/battery', self.on_battery, 10)
        self.create_subscription(PoseStamped, '/docking/detection', self.on_detection, 10)

    def on_battery(self, msg):
        now = time.monotonic()
        self.battery_status = msg.power_supply_status
        self.battery_current = msg.current
        self.battery_at = now
        if self.battery_status == self.charging_status:
            if not self.charging_since:
                self.charging_since = now
        else:
            self.charging_since = 0.0
            if self.require_charging:
                self.samples.clear()

    def on_detection(self, msg):
        now = time.monotonic()
        self.detections_seen += 1
        self.last_detection_at = now
        if (msg.header.frame_id != 'base_link' or
                (self.require_charging and (
                    now - self.battery_at > 1.0 or not self.charging_since or
                    now - self.charging_since < 2.0)) or
                len(self.samples) >= self.sample_count):
            return
        p, q = msg.pose.position, msg.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        self.samples.append(base_in_dock(p.x, p.y, yaw_from_quaternion(q)))


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=int, default=30)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--charging-status', type=int, default=1)
    parser.add_argument('--geometry-only', action='store_true',
                        help='Inspect V detection without charging; cannot write calibration')
    parser.add_argument('--config', help='Source config/dock.yaml to update')
    parser.add_argument('--write', action='store_true', help='Write verified values into --config')
    options, ros_args = parser.parse_known_args(args)
    if (options.samples < 5 or options.timeout <= 0 or
            (options.write and (not options.config or options.geometry_only))):
        parser.error('Need at least 5 samples, positive timeout, and --config with '
                     '--write; --geometry-only cannot write')
    rclpy.init(args=ros_args)
    node = Calibrator(options.samples, options.charging_status,
                      require_charging=not options.geometry_only)
    deadline = time.monotonic() + options.timeout
    next_report = time.monotonic() + 5.0
    try:
        while rclpy.ok() and time.monotonic() < deadline and len(node.samples) < options.samples:
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() >= next_report:
                print('Waiting: battery status={}, current={} A, detections={}, accepted={}/{}'.format(
                    node.battery_status, node.battery_current, node.detections_seen,
                    len(node.samples), options.samples), flush=True)
                next_report += 5.0
        if len(node.samples) < options.samples:
            required = ('live V detections' if options.geometry_only else
                        'live V detections and confirmed charging status {}'.format(
                            options.charging_status))
            raise RuntimeError(
                'Timed out: {} accepted samples; battery status={}, current={} A, '
                'detections={}. Need {}.'.format(
                    len(node.samples), node.battery_status, node.battery_current,
                    node.detections_seen, required))
        result = summarize(node.samples)
        print('Samples: {}  max position spread: {:.3f} m  max yaw spread: {:.3f} rad'.format(
            len(node.samples), result[3], result[4]))
        print('target_base_x_m: {:.6f}\ntarget_base_y_m: {:.6f}\ntarget_base_yaw_rad: {:.9f}'.format(
            *result[:3]))
        if options.geometry_only:
            print('Geometry-only result: diagnostic pose, NOT a final charging calibration.')
        if options.write:
            write_config(options.config, result)
            print('Calibration saved to ' + options.config)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
