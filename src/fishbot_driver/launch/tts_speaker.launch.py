"""
TTS启动命令：
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver tts_speaker.launch.py device_ip:=192.168.4.1 port:=8885

TTS输出命令：
ros2 topic pub --once /speech/tts/input std_msgs/msg/String "{data: '你好，现在开始语音合成测试。'}"
"""


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    device_ip = LaunchConfiguration("device_ip")
    port = LaunchConfiguration("port")
    mic_suppress_ms_after_spk = LaunchConfiguration("mic_suppress_ms_after_spk")
    speaker_auto_gain = LaunchConfiguration("speaker_auto_gain")
    speaker_auto_gain_target_peak = LaunchConfiguration("speaker_auto_gain_target_peak")
    sherpa_share = FindPackageShare("sherpa_onnx_ros2")
    models_dir = PathJoinSubstitution([sherpa_share, "models"])

    return LaunchDescription(
        [
            DeclareLaunchArgument("device_ip", default_value="192.168.4.1"),
            DeclareLaunchArgument("port", default_value="8885"),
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
                package="sherpa_onnx_ros2",
                executable="tts_node",
                name="sherpa_tts_node",
                output="screen",
                parameters=[
                    PathJoinSubstitution([sherpa_share, "config", "tts.yaml"]),
                    {
                        "model": PathJoinSubstitution(
                            [models_dir, "tts", "model.onnx"]
                        ),
                        "lexicon": PathJoinSubstitution(
                            [models_dir, "tts", "lexicon.txt"]
                        ),
                        "tokens": PathJoinSubstitution(
                            [models_dir, "tts", "tokens.txt"]
                        ),
                        "rule_fsts": [
                            PathJoinSubstitution([models_dir, "tts", "phone.fst"]),
                            ",",
                            PathJoinSubstitution([models_dir, "tts", "date.fst"]),
                            ",",
                            PathJoinSubstitution([models_dir, "tts", "number.fst"]),
                        ],
                    },
                ],
            ),
        ]
    )
