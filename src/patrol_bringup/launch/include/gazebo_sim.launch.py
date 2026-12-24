"""Gazebo Classic 11 底层物理仿真底座（替代真机底盘 + 宿舍空间 + 激光雷达）。

职责：
1. 启动 gzserver（物理引擎 + 发布 /clock）及可选的 gzclient（3D 图形界面）；
2. 加载基于真机地图生成的 3D 宿舍世界 worlds/dorm_corridor.world；
3. 启动 robot_state_publisher（解析 urdf/gazebo/fishbot_gazebo.urdf，启用 use_sim_time）；
4. 通过 spawn_entity.py 在指定坐标生成虚拟 FishBot（自动激活差速驱动、轮关节与激光插件）。
"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root = Path(share('patrol_bringup'))
    gazebo_ros_launch = Path(share('gazebo_ros')) / 'launch'

    world_path = LaunchConfiguration('world').perform(context)
    urdf_path = Path(LaunchConfiguration('urdf').perform(context))
    use_gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    verbose = LaunchConfiguration('verbose').perform(context)
    spawn_x = LaunchConfiguration('spawn_x').perform(context)
    spawn_y = LaunchConfiguration('spawn_y').perform(context)
    spawn_z = LaunchConfiguration('spawn_z').perform(context)
    spawn_yaw = LaunchConfiguration('spawn_yaw').perform(context)

    model_dir = str(root / 'worlds/models')
    existing_models = os.environ.get('GAZEBO_MODEL_PATH', '')
    merged_model_path = f'{model_dir}:{existing_models}' if existing_models else model_dir

    actions = [
        # 关闭 Gazebo Classic 在线模型库查询，并注册本地合并 STL 宿舍模型目录
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', merged_model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_ros_launch / 'gzserver.launch.py')),
            launch_arguments={
                'world': world_path,
                'verbose': verbose,
            }.items(),
        ),
    ]

    if use_gui:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(gazebo_ros_launch / 'gzclient.launch.py')),
                launch_arguments={'verbose': verbose}.items(),
            )
        )

    actions += [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': urdf_path.read_text(encoding='utf-8'),
                'use_sim_time': True,
            }],
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_fishbot',
            output='screen',
            arguments=[
                '-entity', 'fishbot',
                '-topic', 'robot_description',
                '-x', spawn_x,
                '-y', spawn_y,
                '-z', spawn_z,
                '-Y', spawn_yaw,
                '-timeout', '60',
            ],
        ),
    ]
    return actions


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=str(root / 'worlds/dorm_corridor.world'),
            description='Gazebo 3D 宿舍世界文件',
        ),
        DeclareLaunchArgument(
            'urdf',
            default_value=str(root / 'urdf/gazebo/fishbot_gazebo.urdf'),
            description='Gazebo 版 FishBot URDF 路径',
        ),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('verbose', default_value='false', choices=['true', 'false']),
        # 默认出生在真机过道巡检起点 WP1 (-1.09, 0.022, yaw=0.01)
        DeclareLaunchArgument('spawn_x', default_value='-1.09'),
        DeclareLaunchArgument('spawn_y', default_value='0.022'),
        DeclareLaunchArgument('spawn_z', default_value='0.015'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.01'),
        OpaqueFunction(function=setup),
    ])
