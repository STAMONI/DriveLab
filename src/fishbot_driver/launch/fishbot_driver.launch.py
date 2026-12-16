from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    transport_mode = LaunchConfiguration("transport_mode")
    peer_ip = LaunchConfiguration("peer_ip")
    base_port = LaunchConfiguration("base_port")
    camera_port = LaunchConfiguration("camera_port")
    mic_port = LaunchConfiguration("mic_port")
    spk_port = LaunchConfiguration("spk_port")
    local_mic_port = LaunchConfiguration("local_mic_port")
    device_audio_rate = LaunchConfiguration("device_audio_rate")
    ros_audio_rate = LaunchConfiguration("ros_audio_rate")
    speaker_auto_gain = LaunchConfiguration("speaker_auto_gain")
    speaker_auto_gain_target_peak = LaunchConfiguration("speaker_auto_gain_target_peak")
    serial_port = LaunchConfiguration("serial_port")
    serial_baudrate = LaunchConfiguration("serial_baudrate")
    odom_debug = LaunchConfiguration("odom_debug")

    return LaunchDescription(
        [
            DeclareLaunchArgument("transport_mode", default_value="udp"),
            DeclareLaunchArgument("peer_ip", default_value="192.168.4.1"),
            DeclareLaunchArgument("base_port", default_value="8888"),
            DeclareLaunchArgument("camera_port", default_value="8887"),
            DeclareLaunchArgument("mic_port", default_value="8886"),
            DeclareLaunchArgument("spk_port", default_value="8885"),
            DeclareLaunchArgument("local_mic_port", default_value="8886"),
            DeclareLaunchArgument("device_audio_rate", default_value="8000"),
            DeclareLaunchArgument("ros_audio_rate", default_value="16000"),
            DeclareLaunchArgument("speaker_auto_gain", default_value="false"),
            DeclareLaunchArgument("speaker_auto_gain_target_peak", default_value="32767"),
            DeclareLaunchArgument(
                "serial_port",
                default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
            ),
            DeclareLaunchArgument("serial_baudrate", default_value="115200"),
            DeclareLaunchArgument("odom_debug", default_value="0"),
            Node(
                package="fishbot_driver",
                executable="base_driver",
                name="fishbot_base_driver",
                output="screen",
                parameters=[
                    {
                        "transport_mode": transport_mode,
                        "peer_ip": peer_ip,
                        "peer_port": base_port,
                        "local_port": base_port,
                        "serial_port": serial_port,
                        "serial_baudrate": serial_baudrate,
                        "odom_debug": odom_debug,
                    }
                ],
            ),
            Node(
                package="fishbot_driver",
                executable="camera_driver",
                name="fishbot_camera_driver",
                output="screen",
                parameters=[
                    {
                        "peer_ip": peer_ip,
                        "peer_port": camera_port,
                    }
                ],
            ),
            Node(
                package="fishbot_driver",
                executable="audio_driver",
                name="fishbot_audio_driver",
                output="screen",
                parameters=[
                    {
                        "device_ip": peer_ip,
                        "mic_port": mic_port,
                        "spk_port": spk_port,
                        "local_mic_port": local_mic_port,
                        "device_audio_rate": device_audio_rate,
                        "ros_audio_rate": ros_audio_rate,
                        "speaker_auto_gain": speaker_auto_gain,
                        "speaker_auto_gain_target_peak": speaker_auto_gain_target_peak,
                    }
                ],
            ),
        ]
    )
