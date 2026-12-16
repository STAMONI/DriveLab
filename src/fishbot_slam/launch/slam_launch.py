"""
建图启动命令：
source /opt/ros/humble/setup.bash
source ~/fishbot_v2_slam_ros2/install/setup.bash
ROS_LOG_DIR=/tmp/fishbot_ros_log ros2 launch fishbot_slam slam_launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # 获取配置文件的路径
    config_dir = os.path.join(get_package_share_directory('fishbot_slam'), 'config')
    config_file = os.path.join(config_dir, 'mapper_params_online_async.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'laser_yaw_deg', default_value='158.0',
            description='LaserScan frame yaw relative to base_link in degrees'),

        Node(
            package='fishbot_bringup',
            executable='tf_pub',
            name='tf_pub',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'laser_yaw_deg': ParameterValue(
                    LaunchConfiguration('laser_yaw_deg'), value_type=float),
            }]
        ),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                config_file,
                {'use_sim_time': use_sim_time}
            ],
        ),
    ])
