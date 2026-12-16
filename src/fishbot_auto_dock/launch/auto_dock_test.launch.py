import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    nav_share = get_package_share_directory('fishbot_nav2')
    dock_share = get_package_share_directory('fishbot_auto_dock')
    nav2_share = get_package_share_directory('nav2_bringup')

    device_ip = LaunchConfiguration('device_ip')
    port = LaunchConfiguration('port')
    odom_debug = LaunchConfiguration('odom_debug')
    map_file = LaunchConfiguration(
        'map', default=os.path.join(nav_share, 'maps', 'fishbot_map.yaml'))
    params_file = LaunchConfiguration(
        'params_file',
        default=os.path.join(dock_share, 'config', 'nav2_dock.yaml'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    detect_only = LaunchConfiguration('detect_only', default='false')
    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('fishbot_driver'), 'launch',
            'base_laser.launch.py')),
        launch_arguments={
            'device_ip': device_ip,
            'port': port,
            'odom_debug': odom_debug,
        }.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            nav2_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': use_namespace,
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
        }.items())

    rviz_config = os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('device_ip', default_value='192.168.4.1'),
        DeclareLaunchArgument('port', default_value='8888'),
        DeclareLaunchArgument('odom_debug', default_value='1'),
        DeclareLaunchArgument('map', default_value=os.path.join(
            nav_share, 'maps', 'fishbot_map.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            dock_share, 'config', 'nav2_dock.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('detect_only', default_value='false'),
        driver,
        Node(package='fishbot_bringup', executable='tf_pub', name='tf_pub',
             output='screen', parameters=[{'use_sim_time': use_sim_time}]),
        navigation,
        GroupAction(actions=[
            PushRosNamespace(namespace, condition=IfCondition(use_namespace)),
            Node(package='fishbot_bringup', executable='localization_refiner',
                 output='screen', parameters=[{'use_sim_time': use_sim_time}]),
        ]),
        rviz,
        Node(package='fishbot_auto_dock', executable='dock_node',
             name='fishbot_auto_dock', output='screen',
             parameters=[os.path.join(
                 dock_share, 'config', 'dock.yaml'),
                 {'detect_only': detect_only}]),
    ])
