"""Save the robot's current map pose as the persistent docking staging goal."""

import argparse
import math
import os
import re
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .dock_node import yaw_from_quaternion
from .detector import wrap


def write_staging_config(path, pose):
    """Replace only the staging parameters and preserve all other YAML text."""
    with open(path, encoding='utf-8') as stream:
        contents = stream.read()
    values = {
        'staging_configured': 'true',
        'staging_x_m': '{:.6f}'.format(pose[0]),
        'staging_y_m': '{:.6f}'.format(pose[1]),
        'staging_yaw_rad': '{:.9f}'.format(pose[2]),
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
    descriptor, temporary = tempfile.mkstemp(prefix='.dock_staging_', dir=directory)
    try:
        os.chmod(temporary, os.stat(path).st_mode)
        with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
            stream.write(contents)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--config',
        default=os.path.join(os.getcwd(), 'src', 'fishbot_auto_dock', 'config', 'dock.yaml'),
        help='Source config/dock.yaml to update (defaults to this workspace)')
    parser.add_argument('--timeout', type=float, default=10.0)
    options, ros_args = parser.parse_known_args(args)
    if options.timeout <= 0:
        parser.error('--timeout must be positive')
    if not os.path.isfile(options.config):
        parser.error('Config not found: {}; run from workspace root or pass --config'.format(
            options.config))

    rclpy.init(args=ros_args)
    node = Node('fishbot_save_staging_pose')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    samples = []
    last_stamp = None
    deadline = time.monotonic() + options.timeout
    try:
        while rclpy.ok() and time.monotonic() < deadline and len(samples) < 5:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                transform = buffer.lookup_transform('map', 'base_link', Time())
            except TransformException:
                continue
            stamp = transform.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            age_s = (node.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if stamp_ns == last_stamp or age_s > 1.0 or age_s < -1.5:
                continue
            last_stamp = stamp_ns
            position = transform.transform.translation
            rotation = transform.transform.rotation
            sample = (position.x, position.y, yaw_from_quaternion(rotation))
            if not all(math.isfinite(value) for value in sample):
                continue
            samples.append(sample)

        if len(samples) < 5:
            raise RuntimeError('Need five fresh map → base_link transforms; check AMCL and TF')
        x = sum(sample[0] for sample in samples) / len(samples)
        y = sum(sample[1] for sample in samples) / len(samples)
        yaw = math.atan2(sum(math.sin(sample[2]) for sample in samples),
                         sum(math.cos(sample[2]) for sample in samples))
        spread = max(math.hypot(sample[0] - x, sample[1] - y) for sample in samples)
        yaw_spread = max(abs(wrap(sample[2] - yaw)) for sample in samples)
        if spread > 0.03 or yaw_spread > 0.10:
            raise RuntimeError('Pose is moving or unstable: {:.3f} m, {:.3f} rad'.format(
                spread, yaw_spread))

        write_staging_config(options.config, (x, y, yaw))
        installed_config = os.path.join(
            get_package_share_directory('fishbot_auto_dock'), 'config', 'dock.yaml')
        if os.path.realpath(installed_config) != os.path.realpath(options.config):
            write_staging_config(installed_config, (x, y, yaw))
        print('Saved staging pose to source and installed config: '
              'x={:.3f} m, y={:.3f} m, yaw={:.3f} rad'.format(x, y, yaw), flush=True)

        publisher = node.create_publisher(PoseStamped, '/docking/staging_pose', 10)
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        for _ in range(10):
            pose.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(pose)
            rclpy.spin_once(node, timeout_sec=0.1)
        if publisher.get_subscription_count():
            print('Also sent staging pose to the running docking node', flush=True)
        else:
            print('Docking node is not running; the saved pose loads on next start', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
