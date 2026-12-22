"""场景任务启动：

    # 只看计划（不连 nav2、不动机器人）
    ros2 launch fishbot_tasks tasks.launch.py mission:=delivery dry_run:=true

    # 实跑取送货
    ros2 launch fishbot_tasks tasks.launch.py mission:=delivery

    # 施工区借道预览（RViz 里看绕行路径和锥体范围）
    ros2 launch fishbot_tasks tasks.launch.py preview:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('mission', default_value='delivery',
                              description='shuttle / delivery / construction / slope ...'),
        DeclareLaunchArgument('missions_file', default_value='',
                              description='任务 YAML，留空用包内 config/missions.yaml'),
        DeclareLaunchArgument('landmarks_file', default_value='',
                              description='RViz 采集的地标覆盖文件，可留空'),
        DeclareLaunchArgument('lanes_file', default_value='',
                              description='车道中心线，留空用 fishbot_multi 的 lanes.yaml'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('goal_spacing', default_value='0.25'),
        DeclareLaunchArgument('speed_scale', default_value='1.0'),
        DeclareLaunchArgument('with_slope_guard', default_value='true'),
        DeclareLaunchArgument('slope_gate_input', default_value='',
                              description='Humble 下真正限速：填 /cmd_vel 或 /cmd_vel_filtered'),
        DeclareLaunchArgument('slope_gate_output', default_value='/cmd_vel_slope'),
        DeclareLaunchArgument('preview', default_value='false'),
        DeclareLaunchArgument('preview_mission', default_value='construction',
                              description='预览哪个任务（默认 construction）'),
        DeclareLaunchArgument('engine', default_value='lidar',
                              description='lidar（激光定位+车道纯追踪）或 nav2'),
        DeclareLaunchArgument('init_pose', default_value='',
                              description='起始位姿先验 "x,y,yaw_deg"，留空则全图搜索'),
        DeclareLaunchArgument('init_span', default_value='0.30'),
        DeclareLaunchArgument('init_yaw_span_deg', default_value='15.0'),
        DeclareLaunchArgument('map_yaml', default_value='',
                              description='定位地图，留空用 fishbot_nav2 的融合图'),
        DeclareLaunchArgument('laser_yaw_deg', default_value='158.0'),
        DeclareLaunchArgument('lidar_speed', default_value='0.12'),
        DeclareLaunchArgument('lookahead', default_value='0.20'),
        DeclareLaunchArgument('stop_dist', default_value='0.26'),
        DeclareLaunchArgument('guard_cone_deg', default_value='25.0'),
        DeclareLaunchArgument('ramp_clear_radius', default_value='0.75'),
        DeclareLaunchArgument('ramp_speed', default_value='0.18'),
    ]

    mission = LaunchConfiguration('mission')
    runner = Node(
        package='fishbot_tasks',
        executable='mission_runner',
        name='mission_runner',
        output='screen',
        parameters=[{
            'mission': mission,
            'missions_file': LaunchConfiguration('missions_file'),
            'landmarks_file': LaunchConfiguration('landmarks_file'),
            'lanes_file': LaunchConfiguration('lanes_file'),
            'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
            'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
            'goal_spacing': ParameterValue(LaunchConfiguration('goal_spacing'),
                                           value_type=float),
            'speed_scale': ParameterValue(LaunchConfiguration('speed_scale'),
                                          value_type=float),
            'engine': LaunchConfiguration('engine'),
            'init_pose': LaunchConfiguration('init_pose'),
            'init_span': ParameterValue(LaunchConfiguration('init_span'),
                                        value_type=float),
            'init_yaw_span_deg': ParameterValue(LaunchConfiguration('init_yaw_span_deg'),
                                                value_type=float),
            'map_yaml': LaunchConfiguration('map_yaml'),
            'laser_yaw_deg': ParameterValue(LaunchConfiguration('laser_yaw_deg'),
                                            value_type=float),
            'lidar_speed': ParameterValue(LaunchConfiguration('lidar_speed'),
                                          value_type=float),
            'lookahead': ParameterValue(LaunchConfiguration('lookahead'),
                                        value_type=float),
            'stop_dist': ParameterValue(LaunchConfiguration('stop_dist'),
                                        value_type=float),
            'guard_cone_deg': ParameterValue(LaunchConfiguration('guard_cone_deg'),
                                             value_type=float),
            'ramp_clear_radius': ParameterValue(LaunchConfiguration('ramp_clear_radius'),
                                                value_type=float),
            'ramp_speed': ParameterValue(LaunchConfiguration('ramp_speed'),
                                         value_type=float),
        }],
    )

    slope_guard = Node(
        package='fishbot_tasks',
        executable='slope_guard',
        name='slope_guard',
        output='screen',
        condition=IfCondition(LaunchConfiguration('with_slope_guard')),
        parameters=[{
            'input_cmd_topic': LaunchConfiguration('slope_gate_input'),
            'output_cmd_topic': LaunchConfiguration('slope_gate_output'),
        }],
    )

    preview = Node(
        package='fishbot_tasks',
        executable='construction_preview',
        name='construction_preview',
        output='screen',
        condition=IfCondition(LaunchConfiguration('preview')),
        parameters=[{
            'mission': LaunchConfiguration('preview_mission'),
            'missions_file': LaunchConfiguration('missions_file'),
            'lanes_file': LaunchConfiguration('lanes_file'),
        }],
    )

    return LaunchDescription(args + [runner, slope_guard, preview])