#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""启动 nav2_map_server 加载本包内置的静态地图（默认 lane_map.yaml）。

用法：
  ros2 launch lane_map_ros2 lane_map.launch.py
  ros2 launch lane_map_ros2 lane_map.launch.py map:=/abs/path/to/lane_map_markings.yaml
  ros2 launch lane_map_ros2 lane_map.launch.py use_sim_time:=true
  ros2 launch lane_map_ros2 lane_map.launch.py autostart:=false   # 只启动、不自动 configure/activate

启动后：
  生命周期节点 /map_server 由 /lifecycle_manager_map 自动 configure + activate，
  地图发布在 /map（nav_msgs/msg/OccupancyGrid，frame_id=map）。
  检查：ros2 lifecycle get /map_server ；ros2 topic echo /map --once
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description() -> LaunchDescription:
    # 源码树：lane_map_ros2/launch/x.py -> parents[1]=lane_map_ros2
    # install：share/lane_map_ros2/launch/x.py -> parents[1]=share/lane_map_ros2
    pkg_share = Path(__file__).resolve().parents[1]
    default_map = str(pkg_share / "maps" / "lane_map.yaml")

    map_yaml = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    map_server = LifecycleNode(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        namespace="",
        output="screen",
        parameters=[{
            "yaml_filename": map_yaml,
            "topic_name": "map",
            "frame_id": "map",
            "use_sim_time": use_sim_time,
        }],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": autostart,
            "node_names": ["map_server"],
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map", default_value=default_map,
            description="地图 yaml 的绝对路径（默认本包 maps/lane_map.yaml）"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="是否使用仿真时间"),
        DeclareLaunchArgument(
            "autostart", default_value="true",
            description="是否由 lifecycle_manager 自动 configure+activate map_server"),
        map_server,
        lifecycle_manager,
    ])