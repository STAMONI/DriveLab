from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('fishbot_auto_dock'), 'config', 'dock.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('detect_only', default_value='true'),
        Node(
            package='fishbot_auto_dock', executable='dock_node',
            name='fishbot_auto_dock', output='screen',
            parameters=[config, {'detect_only': LaunchConfiguration('detect_only')}],
        ),
    ])
