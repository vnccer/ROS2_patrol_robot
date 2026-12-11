"""FishBot 真机巡检准备底座一键启动（香橙派端：硬件底座 + Nav2，use_guard:=true）。

启动后小车保持静止，待 VM 端 RViz2 使用 2D Pose Estimate 对齐墙面后，
再另开终端执行 ros2 launch patrol_bringup real_patrol.launch.py 发车。
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    root = Path(share('patrol_bringup'))
    map_path = LaunchConfiguration('map').perform(context)
    nav_params = LaunchConfiguration('nav_params').perform(context)
    nav_log_level = LaunchConfiguration('nav_log_level').perform(context)
    nav_delay = float(LaunchConfiguration('nav_start_delay').perform(context))

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(root / 'launch/include/real_hardware.launch.py'))
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(root / 'launch/include/real_nav2.launch.py')),
        launch_arguments={
            'map': map_path,
            'nav_params': nav_params,
            'use_guard': 'true',
            'nav_log_level': nav_log_level,
        }.items(),
    )

    return [
        hardware,
        TimerAction(period=nav_delay, actions=[nav2]) if nav_delay > 0.0 else nav2,
    ]


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(root / 'maps/corridor.yaml')),
        DeclareLaunchArgument('nav_params', default_value=str(root / 'config/nav2_real.yaml')),
        DeclareLaunchArgument('nav_log_level', default_value='warn', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('nav_start_delay', default_value='4.0'),
        OpaqueFunction(function=setup),
    ])
