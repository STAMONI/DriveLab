"""Start the charging-triggered relocalizer (and optional dock cold start).

The same YAML drives both nodes:

* ``charge_relocalizer`` waits for charging + stationary and then overwrites
  AMCL with the dock pose (clears drift between trips).
* ``set_initial_pose`` (``cold_start:=true``) publishes that same dock pose
  right after startup, so a robot that always boots in its dock needs no
  manual 2D Pose Estimate in RViz.
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DOCK_DEFAULTS = {'dock_x': 4.197, 'dock_y': 1.285, 'dock_yaw_deg': -90.0}


def load_dock(params_file):
    """Read the dock pose from the parameter file, falling back to defaults."""
    dock = dict(DOCK_DEFAULTS)
    try:
        with open(params_file, encoding='utf-8') as stream:
            document = yaml.safe_load(stream) or {}
        values = document.get('charge_relocalizer', {}).get(
            'ros__parameters', {})
        for key in dock:
            if key in values:
                dock[key] = float(values[key])
    except (OSError, ValueError, yaml.YAMLError):
        pass
    return dock


def launch_setup(context):
    params_file = LaunchConfiguration('params_file').perform(context)
    dock = load_dock(params_file)
    cold_start = LaunchConfiguration('cold_start').perform(
        context).strip().lower() in ('1', 'true', 'yes')
    nodes = [Node(
        package='fishbot_bringup',
        executable='charge_relocalizer',
        name='charge_relocalizer',
        output='screen',
        parameters=[params_file],
    )]
    if cold_start:
        nodes.append(Node(
            package='fishbot_bringup',
            executable='set_initial_pose',
            name='dock_cold_start',
            output='screen',
            parameters=[{
                'x': float(dock['dock_x']),
                'y': float(dock['dock_y']),
                'yaw': float(math.radians(dock['dock_yaw_deg'])),
                'delay': ParameterValue(
                    LaunchConfiguration('cold_start_delay'), value_type=float),
                'repeats': 5,
            }],
        ))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('fishbot_bringup')
    default_params = os.path.join(share, 'config', 'charge_relocalizer.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument(
            'cold_start', default_value='true',
            description='车每次从回充位起步时，启动即用回充位姿做初始定位'),
        DeclareLaunchArgument(
            'cold_start_delay', default_value='3.0',
            description='等 AMCL 起来后再发初始位姿的秒数'),
        OpaqueFunction(function=launch_setup),
    ])
