"""Humble launch: lightweight 2D simulator, real Nav2, mission manager and velocity guard."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root = Path(share('patrol_bringup'))
    mission_path = LaunchConfiguration('mission').perform(context)
    params_path = LaunchConfiguration('nav_params').perform(context)

    def node(pkg, executable, name=None, parameters=None, **kw):
        node_name = name or executable
        # 主终端保留任务进展；Nav2 默认显示错误，诊断时可开启警告。
        if node_name == 'mission_manager':
            log_level = LaunchConfiguration('mission_log_level').perform(context)
        elif pkg.startswith('nav2_'):
            log_level = LaunchConfiguration('nav_log_level').perform(context)
        else:
            log_level = 'warn'

        return Node(
            package=pkg,
            executable=executable,
            name=node_name,
            parameters=parameters or [],
            output='screen',
            ros_arguments=['--log-level', log_level],
            **kw,
        )

    nodes = [
        node('patrol_sim', 'lightweight_sim'),
        node(
            'tf2_ros',
            'static_transform_publisher',
            name='map_to_odom',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'map', '--child-frame-id', 'odom',
            ],
        ),
        node(
            'robot_state_publisher',
            'robot_state_publisher',
            parameters=[{
                'robot_description': (root / 'urdf/sim/patrol.urdf').read_text(encoding='utf-8'),
                'use_sim_time': False,
            }],
        ),
        node(
            'nav2_map_server',
            'map_server',
            parameters=[{
                'yaml_filename': str(root / 'maps/sim/indoor.yaml'),
                'use_sim_time': False,
            }],
        ),
    ]

    lifecycle = ['map_server']
    components = [
        ('nav2_controller', 'controller_server'),
        ('nav2_smoother', 'smoother_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
    ]
    for pkg, name in components:
        remaps = []
        if name in ('controller_server', 'behavior_server'):
            # 控制器与恢复行为统一经 velocity_smoother 输出到 nav_cmd_vel，避免恢复瞬间双发布者抢控。
            remaps = [('cmd_vel', 'raw_cmd_vel')]
        elif name == 'velocity_smoother':
            remaps = [('cmd_vel', 'raw_cmd_vel'), ('cmd_vel_smoothed', 'nav_cmd_vel')]
        # 整份参数文件保证 global/local costmap 子节点能拿到各自配置。
        nodes.append(node(pkg, name, parameters=[params_path], remappings=remaps))
        lifecycle.append(name)

    nodes += [
        node(
            'nav2_lifecycle_manager',
            'lifecycle_manager',
            name='lifecycle_manager_patrol',
            parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': lifecycle}],
        ),
        node('patrol_manager', 'mission_manager', parameters=[mission_path, {'use_sim_time': False}]),
        node('patrol_safety', 'velocity_guard', parameters=[{'use_sim_time': False}]),
    ]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        nodes.append(
            node(
                'patrol_sim',
                'scene_visualizer',
                parameters=[{
                    'mission_file': mission_path,
                    'use_sim_time': False,
                }],
            )
        )
        nodes.append(
            node(
                'rviz2',
                'rviz2',
                arguments=['-d', str(root / 'rviz/sim/patrol.rviz')],
                parameters=[{'use_sim_time': False}],
            )
        )
    return nodes


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'mission_log_level',
            default_value='info',
            choices=['debug', 'info', 'warn', 'error', 'fatal'],
            description='Mission logs; debug includes receipt counts and patrol completion',
        ),
        DeclareLaunchArgument(
            'nav_log_level',
            default_value='error',
            choices=['debug', 'info', 'warn', 'error', 'fatal'],
            description='Nav2 logs; warn includes timing and recovery warnings',
        ),
        DeclareLaunchArgument('mission', default_value=str(root / 'config/sim/mission.yaml')),
        DeclareLaunchArgument('nav_params', default_value=str(root / 'config/sim/nav2.yaml')),
        OpaqueFunction(function=setup),
    ])
