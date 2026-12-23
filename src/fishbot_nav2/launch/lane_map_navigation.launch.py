"""启动 fishbot 导航（带初始位姿参数），默认加载融合地图。

地图文件为 maps/fishbot_map.yaml = 「SLAM 实测挡板 + CAD 车道内容」融合图；
fishbot_navigation.launch.py 默认也用这张图，本文件额外负责把
initial_x/y/yaw 透传给 set_initial_pose。

地图规格：423 x 307 px，0.02 m/px，origin (-0.680, -3.840)
          → 覆盖 8.46 m x 6.14 m；场地本体 7.00 m x 4.20 m，
            挡板中心线 7.366 m x 4.326 m（实测旋转 +12.40°，图上画 0.10 m 实墙）。
生成工具与说明见包目录 map/ 下的 README.md §12。

用法（只启动 Nav2 + 定位）：
  ros2 launch fishbot_nav2 lane_map_navigation.launch.py
      # 另开终端先启动底盘驱动：
      # ros2 launch fishbot_driver fishbot_driver.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('fishbot_nav2')
    map_yaml = os.path.join(pkg_share, 'maps', 'slam_clean_map.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='False')
    rviz = LaunchConfiguration('rviz', default='true')
    # 初始位姿（RViz 里 2D Pose Estimate 等价参数），默认固定在起点车位
    initial_x = LaunchConfiguration('initial_x', default='-1.762')
    initial_y = LaunchConfiguration('initial_y', default='-2.474')
    initial_yaw = LaunchConfiguration('initial_yaw', default='-2.247')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='False',
            description='实车用 False；仿真时用 True'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否随导航启动 RViz'),
        DeclareLaunchArgument(
            'initial_x', default_value='-1.762',
            description='AMCL 初始位姿 x（米），默认固定起点车位'),
        DeclareLaunchArgument(
            'initial_y', default_value='-2.474',
            description='AMCL 初始位姿 y（米），默认固定起点车位'),
        DeclareLaunchArgument(
            'initial_yaw', default_value='-2.247',
            description='AMCL 初始位姿 yaw（弧度），默认固定起点车位'),

        # 主导航：map_server + amcl + Nav2 全套 + tf_pub + rviz
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch',
                             'fishbot_navigation.launch.py')),
            launch_arguments={
                'map': map_yaml,
                'use_sim_time': use_sim_time,
                'rviz': rviz,
                'initial_x': initial_x,
                'initial_y': initial_y,
                'initial_yaw': initial_yaw,
            }.items(),
        ),
    ])