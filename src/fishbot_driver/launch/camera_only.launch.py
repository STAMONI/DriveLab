"""
相机启动命令：
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver camera_only.launch.py device_ip:=192.168.4.1 port:=8887
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device_ip = LaunchConfiguration("device_ip")
    port = LaunchConfiguration("port")

    return LaunchDescription(
        [
            DeclareLaunchArgument("device_ip", default_value="192.168.4.1"),
            DeclareLaunchArgument("port", default_value="8887"),
            Node(
                package="fishbot_driver",
                executable="camera_driver",
                name="fishbot_camera_driver",
                output="screen",
                parameters=[
                    {
                        "peer_ip": device_ip,
                        "peer_port": port,
                    }
                ],
            ),
        ]
    )
