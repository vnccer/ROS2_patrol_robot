"""FishBot 真机上层巡检闭环独立启动（香橙派端）。

推荐流程（避免 AMCL 尚未 2D Pose Estimate 定位时 mission_manager 提前发车）：
  1. 终端 1：ros2 launch patrol_bringup real_hardware.launch.py
  2. 终端 2：ros2 launch patrol_bringup real_nav2.launch.py（默认 use_guard:=true）
  3. VM RViz2：点击 2D Pose Estimate 让激光点云与宿舍墙面完全重合
  4. 终端 3：ros2 launch patrol_bringup real_patrol.launch.py
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    mission_path = LaunchConfiguration('mission').perform(context)
    mission_log_level = LaunchConfiguration('mission_log_level').perform(context)
    enable_obstacle = LaunchConfiguration('enable_obstacle_reporter').perform(context).lower() == 'true'

    max_linear = float(LaunchConfiguration('max_linear').perform(context))
    max_angular = float(LaunchConfiguration('max_angular').perform(context))
    watchdog_sec = float(LaunchConfiguration('watchdog_sec').perform(context))

    threshold_m = float(LaunchConfiguration('obstacle_threshold_m').perform(context))
    half_angle_rad = float(LaunchConfiguration('obstacle_half_angle_rad').perform(context))
    cooldown_sec = float(LaunchConfiguration('obstacle_cooldown_sec').perform(context))
    retreat_x = float(LaunchConfiguration('retreat_x').perform(context))
    retreat_y = float(LaunchConfiguration('retreat_y').perform(context))

    nodes = [
        Node(
            package='patrol_sim',
            executable='velocity_guard',
            name='velocity_guard',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'max_linear': max_linear,
                'max_angular': max_angular,
                'watchdog_sec': watchdog_sec,
            }],
        ),
        Node(
            package='patrol_manager',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
            ros_arguments=['--log-level', mission_log_level],
            parameters=[mission_path, {'use_sim_time': False}],
        ),
    ]

    if enable_obstacle:
        nodes.append(
            Node(
                package='patrol_manager',
                executable='obstacle_reporter_node',
                name='obstacle_reporter_node',
                output='screen',
                ros_arguments=['--log-level', 'warn'],
                parameters=[{
                    'use_sim_time': False,
                    # 实测雷达水平反装 180°，必须补偿 pi 才能检测车头正前方
                    'angle_offset_rad': 3.141592653589793,
                    'threshold_m': threshold_m,
                    'half_angle_rad': half_angle_rad,
                    'min_valid_range_m': 0.10,
                    'required_hits': 4,
                    'cooldown_sec': cooldown_sec,
                    'retreat_x': retreat_x,
                    'retreat_y': retreat_y,
                }],
            )
        )

    return nodes


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'mission',
            default_value=str(root / 'config/mission_real.yaml'),
            description='Mission waypoint config for real arena',
        ),
        DeclareLaunchArgument(
            'mission_log_level',
            default_value='info',
            choices=['debug', 'info', 'warn', 'error', 'fatal'],
        ),
        DeclareLaunchArgument(
            'enable_obstacle_reporter',
            default_value='true',
            choices=['true', 'false'],
            description='Enable front obstacle reporter node',
        ),
        # velocity_guard 安全限幅与 Wi-Fi 传感器看门狗（略高于 Nav2 上限 0.19 / 1.35 留余量）
        DeclareLaunchArgument('max_linear', default_value='0.22'),
        DeclareLaunchArgument('max_angular', default_value='1.45'),
        DeclareLaunchArgument('watchdog_sec', default_value='0.8'),
        # 宿舍小场地前方异物报警参数（阈值 0.12m 低于四角实停正前净空 ~0.15m，防贴墙误报；retreat 指向通道中心）
        DeclareLaunchArgument('obstacle_threshold_m', default_value='0.12'),
        DeclareLaunchArgument('obstacle_half_angle_rad', default_value='0.22'),
        DeclareLaunchArgument('obstacle_cooldown_sec', default_value='15.0'),
        DeclareLaunchArgument('retreat_x', default_value='0.26'),
        DeclareLaunchArgument('retreat_y', default_value='-0.25'),
        OpaqueFunction(function=setup),
    ])
