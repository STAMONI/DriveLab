"""
雷达/控制节点启动命令：
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver base_laser.launch.py device_ip:=192.168.4.1 port:=8888 odom_debug:=1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device_ip = LaunchConfiguration("device_ip")
    port = LaunchConfiguration("port")
    odom_debug = LaunchConfiguration("odom_debug")

    return LaunchDescription(
        [
            DeclareLaunchArgument("device_ip", default_value="192.168.4.1"),
            DeclareLaunchArgument("port", default_value="8888"),
            DeclareLaunchArgument("odom_debug", default_value="0"),
            Node(
                package="fishbot_driver",
                executable="base_driver",
                name="fishbot_base_driver",
                output="screen",
                parameters=[
                    {
                        "transport_mode": "udp",
                        "peer_ip": device_ip,
                        "peer_port": port,
                        "local_port": port,
                        "odom_debug": odom_debug,
                    }
                ],
            ),
        ]
    )
