"""安全闸 + 红绿灯识别一键启动。

典型用法：
    # 1. 车端（让 base_driver 的 cmd_vel 走过滤话题）
    ros2 launch fishbot_driver base_laser.launch.py cmd_vel_topic:=/cmd_vel_filtered
    # 2. 本机
    ros2 launch fishbot_multi safety.launch.py camera:=true device_ip:=192.168.4.1

数据流：
    nav2 / 遥控 --/cmd_vel--> safety_guard --/cmd_vel_filtered--> base_driver
    camera --/image--> traffic_light_detector --/traffic_light--> safety_guard
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    scan_topic = LaunchConfiguration('scan_topic')
    cmd_in = LaunchConfiguration('cmd_in_topic')
    cmd_out = LaunchConfiguration('cmd_out_topic')
    block_distance = LaunchConfiguration('block_distance')
    front_angle = LaunchConfiguration('front_half_angle_deg')
    stop_on_red = LaunchConfiguration('stop_on_red')
    camera = LaunchConfiguration('camera')
    device_ip = LaunchConfiguration('device_ip')
    camera_port = LaunchConfiguration('camera_port')

    return LaunchDescription([
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('cmd_in_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument(
            'cmd_out_topic', default_value='/cmd_vel_filtered',
            description='必须与 base_driver 的 cmd_vel_topic 一致'),
        DeclareLaunchArgument(
            'block_distance', default_value='0.45',
            description='前方障碍物小于该距离（米）就停车'),
        DeclareLaunchArgument('front_half_angle_deg', default_value='40.0'),
        DeclareLaunchArgument('stop_on_red', default_value='true'),
        DeclareLaunchArgument(
            'camera', default_value='false',
            description='是否同时启动相机驱动（相机会占用 UDP 8887）'),
        DeclareLaunchArgument('device_ip', default_value='192.168.4.1'),
        DeclareLaunchArgument('camera_port', default_value='8887'),

        Node(
            package='fishbot_multi',
            executable='safety_guard',
            name='safety_guard',
            output='screen',
            parameters=[{
                'scan_topic': scan_topic,
                'cmd_in_topic': cmd_in,
                'cmd_out_topic': cmd_out,
                'block_distance': block_distance,
                'front_half_angle_deg': ParameterValue(
                    front_angle, value_type=float),
                'stop_on_red': stop_on_red,
            }],
        ),

        Node(
            package='fishbot_multi',
            executable='traffic_light_detector',
            name='traffic_light_detector',
            output='screen',
        ),

        Node(
            package='fishbot_driver',
            executable='camera_driver',
            name='fishbot_camera_driver',
            output='screen',
            condition=IfCondition(camera),
            parameters=[{
                'peer_ip': device_ip,
                'peer_port': camera_port,
            }],
        ),
    ])