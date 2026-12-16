"""
播放音频启动命令：
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver audio_file_player.launch.py device_ip:=192.168.4.1 port:=8885 audio_file:=/path/to/file.mp3
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device_ip = LaunchConfiguration("device_ip")
    port = LaunchConfiguration("port")
    audio_file = LaunchConfiguration("audio_file")
    mic_suppress_ms_after_spk = LaunchConfiguration("mic_suppress_ms_after_spk")
    speaker_auto_gain = LaunchConfiguration("speaker_auto_gain")
    speaker_auto_gain_target_peak = LaunchConfiguration("speaker_auto_gain_target_peak")

    return LaunchDescription(
        [
            DeclareLaunchArgument("device_ip", default_value="192.168.4.1"),
            DeclareLaunchArgument("port", default_value="8885"),
            DeclareLaunchArgument("audio_file"),
            DeclareLaunchArgument("mic_suppress_ms_after_spk", default_value="250"),
            DeclareLaunchArgument("speaker_auto_gain", default_value="false"),
            DeclareLaunchArgument("speaker_auto_gain_target_peak", default_value="32767"),
            Node(
                package="fishbot_driver",
                executable="audio_driver",
                name="fishbot_audio_driver",
                output="screen",
                parameters=[
                    {
                        "device_ip": device_ip,
                        "spk_port": port,
                        "mic_suppress_ms_after_spk": mic_suppress_ms_after_spk,
                        "speaker_auto_gain": speaker_auto_gain,
                        "speaker_auto_gain_target_peak": speaker_auto_gain_target_peak,
                    }
                ],
            ),
            Node(
                package="fishbot_driver",
                executable="audio_file_player",
                name="fishbot_audio_file_player",
                output="screen",
                parameters=[{"audio_file": audio_file}],
            ),
        ]
    )
