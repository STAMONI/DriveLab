"""Compatibility entry point for the charging launch moved to fishbot_auto_dock.

Requires the optional fishbot_auto_dock package; arguments are forwarded by
the launch context, including map, params_file, device_ip and detect_only.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('fishbot_auto_dock'),
            'launch', 'auto_dock_test.launch.py'))),
    ])
