"""FishBot 真机硬件底层一键启动（香橙派端：URDF/静态TF + 动态odom TF + 无线雷达TCP桥接 + YDLIDAR驱动）。"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root = Path(share('patrol_bringup'))
    urdf_text = (root / 'urdf/fishbot.urdf').read_text(encoding='utf-8')
    ydlidar_params = str(root / 'config/ydlidar_real.yaml')

    tcp_port = int(LaunchConfiguration('tcp_port').perform(context))
    serial_port = LaunchConfiguration('serial_port').perform(context)
    lidar_delay = float(LaunchConfiguration('lidar_start_delay').perform(context))

    # 清理上次退出残留的悬空软链接，避免 ros_serial2wifi 的 os.path.exists 误判导致 os.symlink 报 FileExistsError
    if os.path.islink(serial_port):
        os.unlink(serial_port)

    # 1. 真机 URDF（自动发布 base_footprint -> base_link -> laser_frame 静态 TF 与 /robot_description）
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': urdf_text,
            'use_sim_time': False,
        }],
    )

    # 2. 动态 TF 桥接（订阅 /odom BEST_EFFORT -> 广播 odom -> base_footprint）
    odom_tf = Node(
        package='patrol_manager',
        executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster',
        output='screen',
    )

    # 3. ESP-12F 无线雷达 TCP 8889 -> 本地虚拟串口
    serial2wifi = Node(
        package='ros_serial2wifi',
        executable='tcp_server',
        name='tcp_socket_server_node',
        output='screen',
        parameters=[{
            'tcp_port': tcp_port,
            'serial_port': serial_port,
        }],
    )

    # 4. YDLIDAR 驱动节点（延时等虚拟串口建好，并开启自动重启以兼容 ESP-12F 5~15s 慢重连）
    ydlidar = TimerAction(
        period=lidar_delay,
        actions=[
            Node(
                package='ydlidar',
                executable='ydlidar_node',
                name='ydlidar_node',
                output='screen',
                parameters=[ydlidar_params, {'port': serial_port}],
                respawn=True,
                respawn_delay=2.0,
            )
        ],
    )

    return [robot_state_publisher, odom_tf, serial2wifi, ydlidar]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tcp_port', default_value='8889'),
        DeclareLaunchArgument('serial_port', default_value='/tmp/fishbot_laser'),
        DeclareLaunchArgument('lidar_start_delay', default_value='3.0'),
        OpaqueFunction(function=setup),
    ])
