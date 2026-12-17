"""Start the charging-triggered relocalizer."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('fishbot_bringup')
    default_params = os.path.join(share, 'config', 'charge_relocalizer.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='fishbot_bringup',
            executable='charge_relocalizer',
            name='charge_relocalizer',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
