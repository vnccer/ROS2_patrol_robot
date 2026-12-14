"""FishBot 真机打点与手动导航一键启动（香橙派端：硬件底座 + Nav2，use_guard:=false）。

适用于：
- 在 RViz2 中使用 Publish Point 采集巡逻点坐标
- 在 RViz2 中直接用 2D Goal Pose 手动点到点导航测试与调参（勿同时启动 real_patrol）
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(root / 'maps/real/corridor.yaml')),
        DeclareLaunchArgument('nav_params', default_value=str(root / 'config/real/nav2.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=str(root / 'config/real/bt_bypass.xml')),
        DeclareLaunchArgument('nav_log_level', default_value='warn', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('nav_start_delay', default_value='4.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(root / 'launch/include/real_base.launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'nav_params': LaunchConfiguration('nav_params'),
                'bt_xml': LaunchConfiguration('bt_xml'),
                'use_guard': 'false',
                'nav_log_level': LaunchConfiguration('nav_log_level'),
                'nav_start_delay': LaunchConfiguration('nav_start_delay'),
            }.items(),
        ),
    ])
