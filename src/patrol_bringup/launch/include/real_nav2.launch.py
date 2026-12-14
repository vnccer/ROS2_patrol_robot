"""FishBot 真机 Nav2 + AMCL 导航启动（香橙派端，需先运行 real_hardware.launch.py）。

- 默认 use_guard:=true：输出 /nav_cmd_vel，由 velocity_guard 统一把关转发至 /cmd_vel（配合 real_patrol）。
- 手动操控模式 use_guard:=false：直通 /cmd_vel，可在 RViz2 直接 2D Goal Pose（勿同时启 real_patrol）。
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    map_path = LaunchConfiguration('map').perform(context)
    params_path = LaunchConfiguration('nav_params').perform(context)
    bt_xml = LaunchConfiguration('bt_xml').perform(context)
    use_guard = LaunchConfiguration('use_guard').perform(context).lower() == 'true'
    nav_log_level = LaunchConfiguration('nav_log_level').perform(context)
    cmd_out = 'nav_cmd_vel' if use_guard else 'cmd_vel'

    def nav_node(pkg, exe, parameters=None, remappings=None):
        return Node(
            package=pkg,
            executable=exe,
            name=exe,
            parameters=parameters or [params_path],
            remappings=remappings or [],
            output='screen',
            ros_arguments=['--log-level', nav_log_level],
        )

    # 控制器与恢复行为统一汇入 raw_cmd_vel 经 velocity_smoother 单出口平滑，消除 BackUp 启动首秒双发布者打架；
    # 真机 config/real/bt_bypass.xml 未调用 SmoothPath，省去 smoother_server 常驻进程以节省香橙派内存。
    components = [
        ('nav2_amcl', 'amcl', None, None),
        ('nav2_controller', 'controller_server', None, [('cmd_vel', 'raw_cmd_vel')]),
        ('nav2_planner', 'planner_server', None, None),
        ('nav2_behaviors', 'behavior_server', None, [('cmd_vel', 'raw_cmd_vel')]),
        ('nav2_bt_navigator', 'bt_navigator', [params_path, {'default_nav_to_pose_bt_xml': bt_xml}], None),
        ('nav2_velocity_smoother', 'velocity_smoother', None, [('cmd_vel', 'raw_cmd_vel'), ('cmd_vel_smoothed', cmd_out)]),
    ]

    nodes = [
        nav_node('nav2_map_server', 'map_server', parameters=[{'yaml_filename': map_path, 'use_sim_time': False}]),
        *(nav_node(pkg, exe, parameters=params, remappings=remaps) for pkg, exe, params, remaps in components),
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
                'node_names': ['map_server', *(exe for _, exe, _, _ in components)],
            }],
        ),
    ]
    return nodes


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(root / 'maps/real/corridor.yaml')),
        DeclareLaunchArgument('nav_params', default_value=str(root / 'config/real/nav2.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=str(root / 'config/real/bt_bypass.xml')),
        DeclareLaunchArgument('use_guard', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('nav_log_level', default_value='warn', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        OpaqueFunction(function=setup),
    ])
