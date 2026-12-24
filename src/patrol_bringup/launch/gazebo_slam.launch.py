"""FishBot Gazebo 3D 宿舍 SLAM 建图启动（Gazebo 物理世界 + slam_toolbox + RViz2）。

操作流程：
1. 终端 1 启动本文件（或执行 bash scripts/gazebo.sh slam）；
2. 终端 2 运行键盘遥控慢速绕行宿舍：ros2 run teleop_twist_keyboard teleop_twist_keyboard；
3. 建完图后在终端 2 保存地图：ros2 run nav2_map_server map_saver_cli -f ~/my_gazebo_dorm
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root = Path(share('patrol_bringup'))
    world_path = LaunchConfiguration('world').perform(context)
    slam_params = LaunchConfiguration('slam_params').perform(context)
    gui = LaunchConfiguration('gui').perform(context)
    use_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'

    delayed = [
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params, {'use_sim_time': True}],
        ),
    ]
    if use_rviz:
        delayed.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', str(root / 'rviz/gazebo/gazebo_dorm.rviz')],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )

    return [
        LogInfo(
            msg=(
                '[gazebo_slam] Gazebo 3D 宿舍建图已启动！另开终端运行 '
                'ros2 run teleop_twist_keyboard teleop_twist_keyboard 遥控建图。'
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(root / 'launch/include/gazebo_sim.launch.py')),
            launch_arguments={
                'world': world_path,
                'gui': gui,
            }.items(),
        ),
        TimerAction(period=3.5, actions=delayed),
    ]


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(root / 'worlds/dorm_corridor.world')),
        DeclareLaunchArgument('slam_params', default_value=str(root / 'config/gazebo/slam.yaml')),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
