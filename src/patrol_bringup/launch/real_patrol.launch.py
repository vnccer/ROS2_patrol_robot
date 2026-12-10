"""FishBot 真机上层巡检闭环启动（香橙派端，AMCL 2D Pose Estimate 对齐墙面后启动）。"""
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

    nodes = [
        Node(
            package='patrol_sim',
            executable='velocity_guard',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'max_linear': 0.38,
                'max_angular': 1.45,
                'watchdog_sec': 0.8,
            }],
        ),
        Node(
            package='patrol_manager',
            executable='mission_manager',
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
                output='screen',
                ros_arguments=['--log-level', 'warn'],
                parameters=[{
                    'use_sim_time': False,
                    # 实测雷达水平反装 180°，补偿 pi 对齐车头正前方
                    'angle_offset_rad': 3.141592653589793,
                    'threshold_m': float(LaunchConfiguration('obstacle_threshold_m').perform(context)),
                    # 收窄至正前方 ±10° 并要求至少 5 根光束同时命中，过滤细椅子腿与墙角擦边误报
                    'half_angle_rad': 0.18,
                    'min_valid_range_m': 0.10,
                    'min_close_rays': 5,
                    'required_hits': 5,
                    'cooldown_sec': 25.0,
                    'retreat_x': float(LaunchConfiguration('retreat_x').perform(context)),
                    'retreat_y': float(LaunchConfiguration('retreat_y').perform(context)),
                }],
            )
        )

    return nodes


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value=str(root / 'config/mission_real.yaml')),
        DeclareLaunchArgument('mission_log_level', default_value='info', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('enable_obstacle_reporter', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('obstacle_threshold_m', default_value='0.25'),
        DeclareLaunchArgument('retreat_x', default_value='0.0'),
        DeclareLaunchArgument('retreat_y', default_value='0.0'),
        OpaqueFunction(function=setup),
    ])
