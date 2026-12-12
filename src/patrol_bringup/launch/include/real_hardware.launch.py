"""FishBot 真机硬件底座一键启动（Agent 端口自检 + URDF/静态TF + 动态odom TF + 无线雷达TCP桥接 + YDLIDAR + 断流看门狗）。"""
import os
import sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_udp_port_listening(port: int) -> bool:
    """读取 /proc/net/udp{,6} 检查本机指定 UDP 端口是否处于监听状态（无需 sudo 或外部命令）。"""
    target_hex = f'{port:04X}'
    for proc_file in ('/proc/net/udp', '/proc/net/udp6'):
        try:
            lines = Path(proc_file).read_text(encoding='utf-8').splitlines()[1:]
        except OSError:
            continue
        for line in lines:
            parts = line.split()
            if len(parts) < 4 or ':' not in parts[1]:
                continue
            if parts[1].rsplit(':', 1)[1].upper() == target_hex:
                return True
    return False


def setup(context):
    root = Path(share('patrol_bringup'))
    tcp_port = int(LaunchConfiguration('tcp_port').perform(context))
    serial_port = LaunchConfiguration('serial_port').perform(context)
    lidar_delay = float(LaunchConfiguration('lidar_start_delay').perform(context))
    enable_watchdog = LaunchConfiguration('enable_lidar_watchdog').perform(context).lower() == 'true'
    watchdog_timeout = LaunchConfiguration('lidar_watchdog_timeout_sec').perform(context)
    watchdog_cooldown = LaunchConfiguration('lidar_watchdog_cooldown_sec').perform(context)
    check_agent = LaunchConfiguration('check_agent').perform(context).lower() == 'true'
    agent_udp_port = int(LaunchConfiguration('agent_udp_port').perform(context))

    if check_agent:
        logger = get_logger('real_hardware')
        if _is_udp_port_listening(agent_udp_port):
            logger.info(f'micro-ROS Agent 自检通过：本机 UDP {agent_udp_port} 已监听。')
        else:
            logger.error(
                f'未检测到本机 UDP {agent_udp_port} 监听（microros-agent 未运行或陷入重启循环），'
                '小车 ESP32 将提示 wifi: ping timeout！请在香橙派执行：bash scripts/real.sh fix-agent'
            )

    # 清理残留悬空软链接，避免 ros_serial2wifi 创建虚拟串口报 FileExistsError
    if os.path.islink(serial_port):
        os.unlink(serial_port)

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': (root / 'urdf/fishbot.urdf').read_text(encoding='utf-8'),
                'use_sim_time': False,
            }],
        ),
        Node(
            package='patrol_manager',
            executable='odom_tf_broadcaster',
            output='screen',
        ),
        Node(
            package='ros_serial2wifi',
            executable='tcp_server',
            name='tcp_socket_server_node',
            output='screen',
            parameters=[{'tcp_port': tcp_port, 'serial_port': serial_port}],
        ),
        TimerAction(
            period=lidar_delay,
            actions=[
                Node(
                    package='ydlidar',
                    executable='ydlidar_node',
                    output='screen',
                    parameters=[str(root / 'config/ydlidar_real.yaml'), {'port': serial_port}],
                    respawn=True,
                    respawn_delay=2.0,
                )
            ],
        ),
    ]

    if enable_watchdog:
        watchdog_script = str(Path(__file__).resolve().parent / 'lidar_watchdog.py')
        actions.append(
            ExecuteProcess(
                cmd=[
                    sys.executable, '-u', watchdog_script,
                    '--startup-grace', f'{max(15.0, lidar_delay + 12.0):.1f}',
                    '--timeout', watchdog_timeout,
                    '--cooldown', watchdog_cooldown,
                ],
                name='lidar_watchdog',
                output='screen',
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tcp_port', default_value='8889'),
        DeclareLaunchArgument('serial_port', default_value='/tmp/fishbot_laser'),
        DeclareLaunchArgument('lidar_start_delay', default_value='3.0'),
        DeclareLaunchArgument('enable_lidar_watchdog', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_watchdog_timeout_sec', default_value='3.0'),
        # 冷却须覆盖 ydlidar_node 完整自愈周期（停止 2.5s + respawn 2s + 握手起转出首帧 ~7s），避免误杀新拉起的雷达
        DeclareLaunchArgument('lidar_watchdog_cooldown_sec', default_value='18.0'),
        DeclareLaunchArgument('check_agent', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('agent_udp_port', default_value='8888'),
        OpaqueFunction(function=setup),
    ])
