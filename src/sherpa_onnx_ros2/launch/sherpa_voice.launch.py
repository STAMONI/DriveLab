from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("sherpa_onnx_ros2")
    models_dir = PathJoinSubstitution([pkg_share, "models"])
    return LaunchDescription(
        [
            Node(
                package="sherpa_onnx_ros2",
                executable="kws_node",
                name="sherpa_kws_node",
                output="screen",
                parameters=[
                    PathJoinSubstitution([pkg_share, "config", "kws.yaml"]),
                    {
                        "tokens": PathJoinSubstitution(
                            [models_dir, "kws", "tokens.txt"]
                        ),
                        "encoder": PathJoinSubstitution(
                            [
                                models_dir,
                                "kws",
                                "encoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx",
                            ]
                        ),
                        "decoder": PathJoinSubstitution(
                            [
                                models_dir,
                                "kws",
                                "decoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx",
                            ]
                        ),
                        "joiner": PathJoinSubstitution(
                            [
                                models_dir,
                                "kws",
                                "joiner-epoch-12-avg-2-chunk-16-left-64.int8.onnx",
                            ]
                        ),
                        "keywords_file": PathJoinSubstitution(
                            [models_dir, "wake_words.txt"]
                        ),
                    },
                ],
            ),
            Node(
                package="sherpa_onnx_ros2",
                executable="vad_node",
                name="sherpa_vad_node",
                output="screen",
                parameters=[
                    PathJoinSubstitution([pkg_share, "config", "vad.yaml"]),
                    {"model": PathJoinSubstitution([models_dir, "vad.onnx"])},
                ],
            ),
            Node(
                package="sherpa_onnx_ros2",
                executable="asr_node",
                name="sherpa_asr_node",
                output="screen",
                parameters=[
                    PathJoinSubstitution([pkg_share, "config", "asr.yaml"]),
                    {
                        "model": PathJoinSubstitution(
                            [models_dir, "asr", "model.int8.onnx"]
                        ),
                        "tokens": PathJoinSubstitution(
                            [models_dir, "asr", "tokens.txt"]
                        ),
                    },
                ],
            ),
            Node(
                package="sherpa_onnx_ros2",
                executable="tts_node",
                name="sherpa_tts_node",
                output="screen",
                parameters=[
                    PathJoinSubstitution([pkg_share, "config", "tts.yaml"]),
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
