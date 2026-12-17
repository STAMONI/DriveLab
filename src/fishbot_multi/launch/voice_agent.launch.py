"""语音智能体一键启动（默认 mock，不联网也能演示）。"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('fishbot_multi')

    args = [
        DeclareLaunchArgument('provider', default_value='mock',
                              description='mock / doubao / openai（豆包走 OpenAI 兼容协议）'),
        DeclareLaunchArgument('base_url', default_value=''),
        DeclareLaunchArgument('model', default_value=''),
        DeclareLaunchArgument('api_key', default_value=''),
        # 默认用示例车道，开箱就能演示；真车标定后传 route_file:=.../config/lanes.yaml
        DeclareLaunchArgument('route_file',
                              default_value=share + '/config/lanes.example.yaml'),
        DeclareLaunchArgument('knowledge_dir',
                              default_value=share + '/knowledge'),
        DeclareLaunchArgument('interactive', default_value='false'),
        DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel'),
    ]

    agent = Node(
        package='fishbot_multi',
        executable='voice_agent',
        name='voice_agent',
        output='screen',
        parameters=[{
            'provider': LaunchConfiguration('provider'),
            'base_url': LaunchConfiguration('base_url'),
            'model': LaunchConfiguration('model'),
            'api_key': LaunchConfiguration('api_key'),
            'route_file': LaunchConfiguration('route_file'),
            'knowledge_dir': LaunchConfiguration('knowledge_dir'),
            'interactive': LaunchConfiguration('interactive'),
            'cmd_topic': LaunchConfiguration('cmd_topic'),
        }],
    )
    return LaunchDescription(args + [agent])
