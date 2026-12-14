"""FishBot 真机共享导航底座（硬件底座 + 延时启动 Nav2），供手动点测与自动巡检底座复用。"""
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
    bt_xml = LaunchConfiguration('bt_xml').perform(context)
    use_guard = LaunchConfiguration('use_guard').perform(context)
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
            'bt_xml': bt_xml,
            'use_guard': use_guard,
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
        DeclareLaunchArgument('map', default_value=str(root / 'maps/real/corridor.yaml')),
        DeclareLaunchArgument('nav_params', default_value=str(root / 'config/real/nav2.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=str(root / 'config/real/bt_bypass.xml')),
        DeclareLaunchArgument('use_guard', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('nav_log_level', default_value='warn', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('nav_start_delay', default_value='4.0'),
        OpaqueFunction(function=setup),
    ])
