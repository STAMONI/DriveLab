import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, LogInfo)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

# 默认地图 = SLAM 实测挡板 + CAD 车道内容的融合图：maps/fishbot_map.yaml
#   规格：423 × 307 px，0.02 m/px，origin (-0.680, -3.840)
#         → 世界范围 8.46 m × 6.14 m，坐标基准 = 那次扫图的世界系
#   挡板：拟合中心线 7.366 m × 4.326 m，实测旋转 +12.40°，图上画 0.10 m 实墙
#   场地：CAD 7.00 m × 4.20 m 居中贴入（离挡板内侧左/右 13.3 cm、上/下 1.3 cm）
#   生成：map/scripts/merge_barrier_map.py，说明见 map/README.md §12
# 因此下面两种写法加载的是同一张图：
#   ① ros2 launch fishbot_nav2 fishbot_navigation.launch.py
#   ② ros2 launch fishbot_nav2 fishbot_navigation.launch.py \
#        map:="$PWD/src/fishbot_nav2/maps/fishbot_map.yaml"
# install 下的 maps/ 与 params/ 都是指向 src 的软链接，改 src 里的文件立即生效。
map_file_name = 'slam_clean_map.yaml'

def generate_launch_description():
    # 1. 定义包名和路径
    package_name = 'fishbot_nav2'
    pkg_share = get_package_share_directory(package_name)
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    rviz_config_dir = os.path.join(
        nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')
    # 2. 声明参数
    # 默认值：这里给内联 default 保证 LaunchConfiguration 先可用，
    # 下面再 DeclareLaunchArgument 声明一遍让 `--show-args` 能列出默认地图；
    # 命令行 map:=/params_file:= 会覆盖两者。
    default_params_file = os.path.join(pkg_share, 'params', 'fishbot_nav2.yaml')
    default_map_yaml = os.path.join(pkg_share, 'maps', map_file_name)
    params_file = LaunchConfiguration('params_file', default=default_params_file)
    map_yaml_file = LaunchConfiguration('map', default=default_map_yaml)

    # 启动时把真正加载的地图打印出来，避免 RViz 显示旧地图时看不出原因
    log_map_file = LogInfo(
        msg=['fishbot_nav2: map_server 将加载地图 -> ', map_yaml_file])
    
    # 实车一定要设为 False
    use_sim_time = LaunchConfiguration('use_sim_time', default='False')
    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    rviz = LaunchConfiguration('rviz', default='true')
    # AMCL 初始位姿：参数留空时由 RViz 的 2D Pose Estimate 决定
    initial_x = LaunchConfiguration('initial_x', default='')
    # 空字符串也视为未指定（兼容外部 launch 透传空值）
    initial_x_value = PythonExpression(
        ["'0.0' if not '", initial_x, "' else '", initial_x, "'"])
    initial_y = LaunchConfiguration('initial_y', default='0.0')
    initial_yaw = LaunchConfiguration('initial_yaw', default='0.0')

    # 3. 引用 Nav2 官方的 bringup launch
    # 这会启动 map_server, amcl, planner, controller, bt_navigator 等所有节点
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': use_namespace,
            'map': map_yaml_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'True',  # 自动进入激活状态
        }.items()
    )

    # 4. 启动 Rviz2 (可选，方便观察)
    # 你需要自己保存一个配置好的 .rviz 文件，或者暂时先用空配置
    rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
            output='screen')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=default_map_yaml,
            description='静态地图 yaml；默认 = 融合图（SLAM 实测挡板 + CAD 车道）'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params_file,
            description='Nav2 参数文件 yaml'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='False',
            description='实车用 False；仿真用 True'),
        # 放在声明之后：动作按顺序执行，先声明再求值才不会报
        # "launch configuration 'map' does not exist"
        log_map_file,
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否随导航启动 RViz'),
        DeclareLaunchArgument(
            'initial_x', default_value='',
            description='AMCL 初始位姿 x（米）；留空则由 RViz 给 2D Pose Estimate'),
        DeclareLaunchArgument(
            'initial_y', default_value='0.0',
            description='AMCL 初始位姿 y（米）'),
        DeclareLaunchArgument(
            'initial_yaw', default_value='0.0',
            description='AMCL 初始位姿 yaw（弧度）'),
        DeclareLaunchArgument(
            'laser_yaw_deg', default_value='158.0',
            description='LaserScan frame yaw relative to base_link in degrees'),

        Node(
            package='fishbot_bringup',
            executable='tf_pub',
            name='tf_pub',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'laser_yaw_deg': ParameterValue(
                    LaunchConfiguration('laser_yaw_deg'), value_type=float),
            }]
        ),

        nav2_launch,
        GroupAction(actions=[
            PushRosNamespace(namespace, condition=IfCondition(use_namespace)),
            Node(
                package='fishbot_bringup',
                executable='localization_refiner',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}]
            ),
        ]),
        # 给定 initial_x/y 时，用 Nav2 的 InitialPoseSubscriber 等价方式下发初始位姿
        Node(
            package='fishbot_bringup',
            executable='set_initial_pose',
            name='set_initial_pose',
            output='screen',
            condition=IfCondition(PythonExpression(
                ["'", initial_x, "' != ''"])),
            parameters=[{
                'use_sim_time': use_sim_time,
                'x': ParameterValue(initial_x_value, value_type=float),
                'y': ParameterValue(
                    initial_y, value_type=float),
                'yaw': ParameterValue(
                    initial_yaw, value_type=float),
            }]
        ),
        rviz_node # 如需不自动启动rviz：rviz:=false
    ])
