"""FishBot 真机 Nav2 + AMCL 导航启动（香橙派端）。

支持两种模式：
  - 阶段 3 接入上层巡检（默认 use_guard:=true）：速度重映射到 /nav_cmd_vel，由 velocity_guard 统一把关后输出 /cmd_vel。
  - 纯 Nav2 手动操控（需显式传 use_guard:=false，且不启动 real_patrol）：velocity_smoother / behavior_server 直通 /cmd_vel，
    在 RViz2 用 2D Pose Estimate 定位后即可直接用 2D Goal Pose（Nav2 Goal）指哪走哪。
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root = Path(share('patrol_bringup'))
    map_path = LaunchConfiguration('map').perform(context)
    params_path = LaunchConfiguration('nav_params').perform(context)
    use_guard = LaunchConfiguration('use_guard').perform(context).lower() == 'true'
    launch_hardware = LaunchConfiguration('launch_hardware').perform(context).lower() == 'true'
    nav_log_level = LaunchConfiguration('nav_log_level').perform(context)

    actions = []
    if launch_hardware:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(root / 'launch/real_hardware.launch.py'))
            )
        )

    def nav_node(pkg, executable, name=None, parameters=None, remappings=None):
        return Node(
            package=pkg,
            executable=executable,
            name=name or executable,
            parameters=parameters or [params_path],
            remappings=remappings or [],
            output='screen',
            ros_arguments=['--log-level', nav_log_level],
        )

    cmd_out = 'nav_cmd_vel' if use_guard else 'cmd_vel'

    actions += [
        nav_node(
            'nav2_map_server',
            'map_server',
            parameters=[{'yaml_filename': map_path, 'use_sim_time': False}],
        ),
        nav_node('nav2_amcl', 'amcl'),
        nav_node(
            'nav2_controller',
            'controller_server',
            remappings=[('cmd_vel', 'raw_cmd_vel')],
        ),
        nav_node('nav2_smoother', 'smoother_server'),
        nav_node('nav2_planner', 'planner_server'),
        nav_node(
            'nav2_behaviors',
            'behavior_server',
            remappings=[('cmd_vel', cmd_out)],
        ),
        nav_node('nav2_bt_navigator', 'bt_navigator'),
        nav_node(
            'nav2_velocity_smoother',
            'velocity_smoother',
            remappings=[('cmd_vel', 'raw_cmd_vel'), ('cmd_vel_smoothed', cmd_out)],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            ros_arguments=['--log-level', nav_log_level],
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'bond_timeout': 10.0,
                'node_names': [
                    'map_server',
                    'amcl',
                    'controller_server',
                    'smoother_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'velocity_smoother',
                ],
            }],
        ),
    ]
    return actions


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=str(root / 'maps/dorm.yaml'),
            description='Absolute path to map yaml file',
        ),
        DeclareLaunchArgument(
            'nav_params',
            default_value=str(root / 'config/nav2_real.yaml'),
            description='Nav2 & AMCL parameter file for real FishBot',
        ),
        DeclareLaunchArgument(
            'use_guard',
            default_value='true',
            choices=['true', 'false'],
            description='true (default): remap velocity output to /nav_cmd_vel for velocity_guard; false: direct /cmd_vel for manual RViz 2D Goal Pose',
        ),
        DeclareLaunchArgument(
            'launch_hardware',
            default_value='false',
            choices=['true', 'false'],
            description='Set true to also start real_hardware.launch.py in the same process',
        ),
        DeclareLaunchArgument(
            'nav_log_level',
            default_value='warn',
            choices=['debug', 'info', 'warn', 'error', 'fatal'],
        ),
        OpaqueFunction(function=setup),
    ])
