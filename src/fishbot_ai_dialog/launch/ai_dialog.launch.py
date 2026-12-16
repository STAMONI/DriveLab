from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("fishbot_ai_dialog")
    return LaunchDescription(
        [
            Node(
                package="fishbot_ai_dialog",
                executable="llm_dialog_node",
                name="llm_dialog_node",
                output="screen",
                parameters=[
                    PathJoinSubstitution([pkg_share, "config", "llm_dialog.yaml"]),
                ],
            ),
        ]
    )
