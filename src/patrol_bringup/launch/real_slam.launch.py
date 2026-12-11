"""FishBot 真机 SLAM 建图一键启动（香橙派端：硬件底座 + slam_toolbox 异步建图）。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    root = Path(share('patrol_bringup'))
    slam_params = LaunchConfiguration('slam_params_file').perform(context)
    slam_delay = float(LaunchConfiguration('slam_start_delay').perform(context))
    slam_launch = Path(share('slam_toolbox')) / 'launch/online_async_launch.py'

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(root / 'launch/include/real_hardware.launch.py'))
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam_launch)),
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': slam_params,
        }.items(),
    )

    return [
        hardware,
        TimerAction(period=slam_delay, actions=[slam]) if slam_delay > 0.0 else slam,
    ]


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('slam_params_file', default_value=str(root / 'config/slam_real.yaml')),
        DeclareLaunchArgument('slam_start_delay', default_value='4.0'),
        OpaqueFunction(function=setup),
    ])
