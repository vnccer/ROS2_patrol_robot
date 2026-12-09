"""FishBot 真机一键全栈启动（Nav2+AMCL + 上层巡检闭环，可选同时拉起底层硬件）。

默认 launch_hardware:=false（复用已启动的 real_hardware.launch.py），patrol_start_delay:=12.0
留出时间让 AMCL 启动并在 RViz2 中完成 2D Pose Estimate 初始定位；也可按需设为 launch_hardware:=true 全栈一键启。
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    root = Path(share('patrol_bringup'))
    patrol_delay = float(LaunchConfiguration('patrol_start_delay').perform(context))

    nav2_inc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(root / 'launch/real_nav2.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'nav_params': LaunchConfiguration('nav_params'),
            'use_guard': 'true',
            'launch_hardware': LaunchConfiguration('launch_hardware'),
            'nav_log_level': LaunchConfiguration('nav_log_level'),
        }.items(),
    )

    patrol_inc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(root / 'launch/real_patrol.launch.py')),
        launch_arguments={
            'mission': LaunchConfiguration('mission'),
            'mission_log_level': LaunchConfiguration('mission_log_level'),
            'enable_obstacle_reporter': LaunchConfiguration('enable_obstacle_reporter'),
            'obstacle_threshold_m': LaunchConfiguration('obstacle_threshold_m'),
            'retreat_x': LaunchConfiguration('retreat_x'),
            'retreat_y': LaunchConfiguration('retreat_y'),
        }.items(),
    )

    if patrol_delay > 0.0:
        patrol_action = TimerAction(period=patrol_delay, actions=[patrol_inc])
    else:
        patrol_action = patrol_inc

    return [nav2_inc, patrol_action]


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(root / 'maps/dorm.yaml')),
        DeclareLaunchArgument('nav_params', default_value=str(root / 'config/nav2_real.yaml')),
        DeclareLaunchArgument('mission', default_value=str(root / 'config/mission_real.yaml')),
        DeclareLaunchArgument('launch_hardware', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('nav_log_level', default_value='warn', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('mission_log_level', default_value='info', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('enable_obstacle_reporter', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('obstacle_threshold_m', default_value='0.12'),
        DeclareLaunchArgument('retreat_x', default_value='0.26'),
        DeclareLaunchArgument('retreat_y', default_value='-0.25'),
        DeclareLaunchArgument(
            'patrol_start_delay',
            default_value='12.0',
            description='Seconds to wait before starting mission_manager (for Nav2 activation & 2D Pose Estimate)',
        ),
        OpaqueFunction(function=setup),
    ])
