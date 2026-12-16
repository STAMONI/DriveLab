"""两车（或多车）位置互发的启动文件。

每台车上各跑一份，robot_id 不同：
  # 车上 A
  ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot1 peer_ids:=robot1,robot2
  # 车上 B
  ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot2 peer_ids:=robot1,robot2

同一台 PC 上想同时验证两台（用 fake_peer 或双实例）时，请把第二份的
with_monitor 设为 false，避免两个 monitor 重复聚合。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    robot_id = LaunchConfiguration('robot_id')
    peer_ids = LaunchConfiguration('peer_ids')
    peers_topic = LaunchConfiguration('peers_topic')
    self_pose_topic = LaunchConfiguration('self_pose_topic')
    with_monitor = LaunchConfiguration('with_monitor')
    with_broadcaster = LaunchConfiguration('with_broadcaster')
    with_obstacle_cloud = LaunchConfiguration('with_obstacle_cloud')
    with_overtake = LaunchConfiguration('with_overtake')
    peer_radius = LaunchConfiguration('peer_radius')
    rate_hz = LaunchConfiguration('rate_hz')
    stale_timeout = LaunchConfiguration('stale_timeout')
    map_frame = LaunchConfiguration('map_frame')
    yield_speed_scale = LaunchConfiguration('yield_speed_scale')
    yield_hold_s = LaunchConfiguration('yield_hold_s')
    yield_ramp_s = LaunchConfiguration('yield_ramp_s')
    lane_half_width_m = LaunchConfiguration('lane_half_width_m')
    speed_limit_topic = LaunchConfiguration('speed_limit_topic')
    use_speed_limit = LaunchConfiguration('use_speed_limit')

    declare = [
        DeclareLaunchArgument('robot_id', description='本车唯一标识，如 robot1'),
        DeclareLaunchArgument('peer_ids', default_value='',
                              description='场上应有的车 id（逗号分隔），用于日志提醒'),
        DeclareLaunchArgument('peers_topic', default_value='/peers/poses',
                              description='多车位姿共享话题'),
        DeclareLaunchArgument('self_pose_topic', default_value='/amcl_pose',
                              description='本车定位话题（同一 PC 起两份时改成各自的）'),
        DeclareLaunchArgument('with_broadcaster', default_value='true',
                              description='是否启动本车位姿广播'),
        DeclareLaunchArgument('with_monitor', default_value='true',
                              description='是否启动位姿聚合器（单机双实例时第二份建议 false）'),
        DeclareLaunchArgument('with_obstacle_cloud', default_value='true',
                              description='是否把对车画进 local_costmap 的障碍层（代价地图避让）'),
        DeclareLaunchArgument('with_overtake', default_value='true',
                              description='是否启动超车协商（后车发起、前车减速让行）'),
        DeclareLaunchArgument('yield_speed_scale', default_value='0.35',
                              description='让行时把速度压到原来的比例（0.35 = 35%）'),
        DeclareLaunchArgument('yield_hold_s', default_value='6.0',
                              description='让行最长持续秒数，超时后缓慢加速'),
        DeclareLaunchArgument('yield_ramp_s', default_value='3.0',
                              description='让行结束后用多少秒恢复全速'),
        DeclareLaunchArgument('lane_half_width_m', default_value='0.35',
                              description='横向偏差在这个范围内算同一条车道（米）'),
        DeclareLaunchArgument('speed_limit_topic', default_value='/speed_limit',
                              description='让行限速的话题；两车同一个 DDS 域时必须改成 /<robot_id>/speed_limit'),
        DeclareLaunchArgument('use_speed_limit', default_value='true',
                              description='是否真的发限速控车；false 时只走协商流程、不动速度'),
        DeclareLaunchArgument('peer_radius', default_value='0.20',
                              description='对车在代价地图里的等效半径（米），宁大勿小'),
        DeclareLaunchArgument('rate_hz', default_value='10.0',
                              description='广播/聚合频率'),
        DeclareLaunchArgument('stale_timeout', default_value='0.5',
                              description='多久没有新位姿就认为对车离线（秒）'),
        DeclareLaunchArgument('map_frame', default_value='map',
                              description='位姿所在坐标系，两车必须一致'),
    ]

    log_hint = LogInfo(
        msg=['fishbot_multi: robot_id=', robot_id,
             '，共享话题 ', peers_topic,
             '（两车必须能互相收到 DDS 广播）'])

    # 节点名带上 robot_id：同一台 PC 起两份时不会重名
    broadcaster = Node(
        package='fishbot_multi',
        executable='pose_broadcaster',
        name=['pose_broadcaster_', robot_id],
        output='screen',
        condition=IfCondition(with_broadcaster),
        parameters=[{
            'robot_id': robot_id,
            'self_pose_topic': self_pose_topic,
            'rate_hz': ParameterValue(rate_hz, value_type=float),
            'peers_topic': peers_topic,
            'map_frame': map_frame,
            'stale_timeout': ParameterValue(stale_timeout, value_type=float),
        }],
    )

    monitor = Node(
        package='fishbot_multi',
        executable='peer_monitor',
        name=['peer_monitor_', robot_id],
        output='screen',
        condition=IfCondition(with_monitor),
        parameters=[{
            'robot_id': robot_id,
            'peers_topic': peers_topic,
            'expected_ids': peer_ids,
            'map_frame': map_frame,
            'stale_timeout': ParameterValue(stale_timeout, value_type=float),
            'publish_rate': ParameterValue(rate_hz, value_type=float),
        }],
    )

    # 把对车画进 local_costmap：nav2 的障碍层订阅 /peers/obstacle_cloud，
    # 没有对车时发空点云，不影响单车运行。
    obstacle_cloud = Node(
        package='fishbot_multi',
        executable='peer_obstacle_cloud',
        name=['peer_obstacle_cloud_', robot_id],
        output='screen',
        condition=IfCondition(with_obstacle_cloud),
        parameters=[{
            'robot_id': robot_id,
            'peers_topic': peers_topic,
            'map_frame': map_frame,
            'stale_timeout': ParameterValue(stale_timeout, value_type=float),
            'peer_radius': ParameterValue(peer_radius, value_type=float),
            'publish_rate': ParameterValue(rate_hz, value_type=float),
        }],
    )

    # 超车协商：后车在 /peers/overtake 上请求，前车减速让行（发 /speed_limit），
    # 让行超时后按 yield_ramp_s 缓慢加速回全速。
    overtake = Node(
        package='fishbot_multi',
        executable='overtake_coordinator',
        name=['overtake_coordinator_', robot_id],
        output='screen',
        condition=IfCondition(with_overtake),
        parameters=[{
            'robot_id': robot_id,
            'peers_topic': peers_topic,
            'self_pose_topic': self_pose_topic,
            'speed_limit_topic': speed_limit_topic,
            'use_speed_limit': ParameterValue(use_speed_limit, value_type=bool),
            'map_frame': map_frame,
            'stale_timeout': ParameterValue(stale_timeout, value_type=float),
            'publish_rate': ParameterValue(rate_hz, value_type=float),
            'lane_half_width_m': ParameterValue(lane_half_width_m, value_type=float),
            'yield_hold_s': ParameterValue(yield_hold_s, value_type=float),
            'yield_speed_scale': ParameterValue(yield_speed_scale, value_type=float),
            'yield_ramp_s': ParameterValue(yield_ramp_s, value_type=float),
        }],
    )

    return LaunchDescription(
        declare + [log_hint, broadcaster, monitor, obstacle_cloud, overtake])