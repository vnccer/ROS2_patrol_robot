"""FishBot Gazebo 3D 宿舍全链路仿真启动（Gazebo 物理世界 + Nav2 + AMCL + 上层巡检闭环）。

常用启动方式（也可直接用 bash scripts/gazebo.sh help）：
- 全自动巡检（默认 bypass 绕障）：ros2 launch patrol_bringup gazebo_patrol.launch.py
- 安全撤离模式（retreat 抢占）：  ros2 launch patrol_bringup gazebo_patrol.launch.py patrol_mode:=retreat
- 手动点测 / 熟悉界面模式：       ros2 launch patrol_bringup gazebo_patrol.launch.py auto_patrol:=false
- 无界面加速验收模式：            ros2 launch patrol_bringup gazebo_patrol.launch.py gui:=false rviz:=false
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def parse_safe_points(raw: str) -> list[float]:
    text = raw.strip()
    if not text:
        return []
    values = [float(item.strip()) for item in text.split(',') if item.strip()]
    if len(values) % 2 != 0:
        raise ValueError(f'safe_points 必须是成对的 x,y 坐标，当前输入: {raw!r}')
    return values


def setup(context):
    root = Path(share('patrol_bringup'))
    world_path = LaunchConfiguration('world').perform(context)
    map_path = LaunchConfiguration('map').perform(context)
    nav_params = LaunchConfiguration('nav_params').perform(context)
    bt_xml = LaunchConfiguration('bt_xml').perform(context)
    mission_path = LaunchConfiguration('mission').perform(context)
    gui = LaunchConfiguration('gui').perform(context)
    use_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    auto_patrol = LaunchConfiguration('auto_patrol').perform(context).lower() == 'true'
    patrol_mode = LaunchConfiguration('patrol_mode').perform(context)
    enable_obstacle = LaunchConfiguration('enable_obstacle_reporter').perform(context).lower() == 'true'
    threshold_m = float(LaunchConfiguration('obstacle_threshold_m').perform(context))
    safe_points = parse_safe_points(LaunchConfiguration('safe_points').perform(context))
    retreat_x = float(LaunchConfiguration('retreat_x').perform(context))
    retreat_y = float(LaunchConfiguration('retreat_y').perform(context))
    nav_log_level = LaunchConfiguration('nav_log_level').perform(context)
    mission_log_level = LaunchConfiguration('mission_log_level').perform(context)

    is_retreat = (patrol_mode == 'retreat')
    cmd_out = 'nav_cmd_vel' if auto_patrol else 'cmd_vel'

    if not auto_patrol:
        banner = (
            '[gazebo_patrol] 手动探索/点测模式（auto_patrol=false）：已关闭自动巡检与门禁，'
            '可用键盘遥控或直接在 RViz2 点击 2D Goal Pose 导航！'
        )
    elif is_retreat:
        banner = (
            f'[gazebo_patrol] 自动巡检模式: retreat（安全撤离，前方 <={threshold_m:.2f}m 触发高优抢占撤离）；'
            '可在 Gazebo 中拖动 cardboard_box 到过道中间实测！'
        )
    else:
        banner = (
            f'[gazebo_patrol] 自动巡检模式: bypass（全点绕障，前方 <={threshold_m:.2f}m 告警并由 Nav2 后退重规划）；'
            '可在 Gazebo 中拖动 cardboard_box 到过道中间实测！'
        )

    def nav_node(pkg, exe, parameters=None, remappings=None):
        return Node(
            package=pkg,
            executable=exe,
            name=exe,
            parameters=parameters or [nav_params],
            remappings=remappings or [],
            output='screen',
            ros_arguments=['--log-level', nav_log_level],
        )

    components = [
        ('nav2_amcl', 'amcl', None, None),
        ('nav2_controller', 'controller_server', None, [('cmd_vel', 'raw_cmd_vel')]),
        ('nav2_planner', 'planner_server', None, None),
        ('nav2_behaviors', 'behavior_server', None, [('cmd_vel', 'raw_cmd_vel')]),
        ('nav2_bt_navigator', 'bt_navigator', [nav_params, {'default_nav_to_pose_bt_xml': bt_xml}], None),
        ('nav2_velocity_smoother', 'velocity_smoother', None, [('cmd_vel', 'raw_cmd_vel'), ('cmd_vel_smoothed', cmd_out)]),
    ]

    nav_nodes = [
        nav_node(
            'nav2_map_server',
            'map_server',
            parameters=[{'yaml_filename': map_path, 'use_sim_time': True}],
        ),
        *(nav_node(pkg, exe, parameters=params, remappings=remaps) for pkg, exe, params, remaps in components),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            ros_arguments=['--log-level', nav_log_level],
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'bond_timeout': 20.0,
                'node_names': ['map_server', *(exe for _, exe, _, _ in components)],
            }],
        ),
    ]

    delayed_nodes = list(nav_nodes)

    if auto_patrol:
        delayed_nodes += [
            Node(
                package='patrol_safety',
                executable='velocity_guard',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'max_linear': 0.38,
                    'max_angular': 1.45,
                    # 兼顾 VMware 虚拟机 Gazebo RTF 波动，断流时仍会立即急停
                    'watchdog_sec': 1.5,
                }],
            ),
            Node(
                package='patrol_manager',
                executable='mission_manager',
                output='screen',
                ros_arguments=['--log-level', mission_log_level],
                # 放宽 Gazebo 场景里程计超时至 15s，短暂停顿或拖动界面不会误锁存故障
                parameters=[mission_path, {'use_sim_time': True, 'odom_timeout_sec': 15.0}],
            ),
        ]
        if enable_obstacle:
            obstacle_params = {
                'use_sim_time': True,
                'publish_incident': is_retreat,
                # 与真机鱼香 MiniV1 保持一致的 180° 水平反装补偿
                'angle_offset_rad': 3.141592653589793,
                'threshold_m': threshold_m,
                'half_angle_rad': 0.18,
                'rear_half_angle_rad': 0.26,
                'min_valid_range_m': 0.10,
                'min_close_rays': 5,
                'required_hits': 3,
                'cooldown_sec': 25.0 if is_retreat else 10.0,
                'global_frame': 'map',
                'robot_base_frame': 'base_link',
                'min_safe_point_dist_m': 0.50,
                'min_rear_cos': 0.25,
                'enable_dynamic_retreat': True,
                'dynamic_retreat_dist_m': 0.90,
                'min_dynamic_retreat_m': 0.35,
                'rear_clearance_margin_m': 0.35,
                'retreat_x': retreat_x,
                'retreat_y': retreat_y,
            }
            if safe_points:
                obstacle_params['safe_points'] = safe_points
            delayed_nodes.append(
                Node(
                    package='patrol_manager',
                    executable='obstacle_reporter_node',
                    output='screen',
                    ros_arguments=['--log-level', 'warn'],
                    parameters=[obstacle_params],
                )
            )

    if use_rviz:
        delayed_nodes.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', str(root / 'rviz/gazebo/gazebo_dorm.rviz')],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )

    return [
        LogInfo(msg=banner),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(root / 'launch/include/gazebo_sim.launch.py')),
            launch_arguments={
                'world': world_path,
                'gui': gui,
            }.items(),
        ),
        # 等待 Gazebo 完成世界加载、发布 /clock 并生成 FishBot 后再拉起 Nav2 与上层节点
        TimerAction(period=3.5, actions=delayed_nodes),
    ]


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(root / 'worlds/dorm_corridor.world')),
        DeclareLaunchArgument('map', default_value=str(root / 'maps/real/corridor.yaml')),
        DeclareLaunchArgument('nav_params', default_value=str(root / 'config/gazebo/nav2.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=str(root / 'config/real/bt_bypass.xml')),
        DeclareLaunchArgument('mission', default_value=str(root / 'config/real/mission.yaml')),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('auto_patrol', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('patrol_mode', default_value='bypass', choices=['bypass', 'retreat']),
        DeclareLaunchArgument('enable_obstacle_reporter', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('obstacle_threshold_m', default_value='0.35'),
        DeclareLaunchArgument('safe_points', default_value='-1.09,0.02,2.80,-0.44'),
        DeclareLaunchArgument('retreat_x', default_value='-1.09'),
        DeclareLaunchArgument('retreat_y', default_value='0.02'),
        DeclareLaunchArgument('nav_log_level', default_value='warn', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('mission_log_level', default_value='info', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        OpaqueFunction(function=setup),
    ])
