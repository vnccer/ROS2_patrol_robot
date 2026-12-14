"""FishBot 真机上层巡检闭环启动（香橙派端，AMCL 2D Pose Estimate 对齐墙面后启动）。

支持两种巡检模式（patrol_mode）：
- bypass（默认，全点绕障巡检）：遇障终端报警，不抢占取消巡逻，由 Nav2 先后退 0.30 m 再重规划绕行，完成全部巡检点；
- retreat（安全撤离抢占）：遇障终端报警并向 /patrol/incidents 发高优工单，优先选车后方安全点（safe_points），
  无合适后方安全点时结合后向激光净空沿车尾动态退避，均不可用时回退至静态撤离点 (retreat_x, retreat_y)。
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def parse_safe_points(raw: str) -> list[float]:
    text = raw.strip()
    if not text:
        return []
    values = [float(item.strip()) for item in text.split(',') if item.strip()]
    if len(values) % 2 != 0:
        raise ValueError(f'safe_points 必须是成对的 x,y 坐标，当前输入: {raw!r}')
    return values


def format_point_pairs(values: list[float]) -> str:
    if not values:
        return '[]'
    pairs = [f'({values[i]:.2f}, {values[i + 1]:.2f})' for i in range(0, len(values), 2)]
    return '[' + ', '.join(pairs) + ']'


def setup(context):
    mission_path = LaunchConfiguration('mission').perform(context)
    mission_log_level = LaunchConfiguration('mission_log_level').perform(context)
    patrol_mode = LaunchConfiguration('patrol_mode').perform(context)
    enable_obstacle = LaunchConfiguration('enable_obstacle_reporter').perform(context).lower() == 'true'
    threshold_m = float(LaunchConfiguration('obstacle_threshold_m').perform(context))
    retreat_x = float(LaunchConfiguration('retreat_x').perform(context))
    retreat_y = float(LaunchConfiguration('retreat_y').perform(context))
    safe_points = parse_safe_points(LaunchConfiguration('safe_points').perform(context))
    enable_dynamic_retreat = LaunchConfiguration('enable_dynamic_retreat').perform(context).lower() == 'true'
    dynamic_retreat_dist_m = float(LaunchConfiguration('dynamic_retreat_dist_m').perform(context))
    is_retreat = (patrol_mode == 'retreat')

    if not enable_obstacle:
        mode_banner = (
            f'[real_patrol] 巡检模式: {patrol_mode}（已关闭前向报警节点，'
            '纯 Nav2 后退 0.30m 重规划绕障；retreat 自动撤离不会触发）'
        )
    elif is_retreat:
        dyn_desc = f'动态后退 {dynamic_retreat_dist_m:.2f}m(含后向激光校验)' if enable_dynamic_retreat else '关闭动态后退'
        mode_banner = (
            f'[real_patrol] 巡检模式: retreat（安全撤离：前方 <={threshold_m:.2f}m 报警并高优抢占，'
            f'优先后方安全点 {format_point_pairs(safe_points)} -> {dyn_desc} -> 兜底 ({retreat_x:.2f}, {retreat_y:.2f})）'
        )
    else:
        mode_banner = (
            f'[real_patrol] 巡检模式: bypass（全点绕障：前方 <={threshold_m:.2f}m 终端报警，不抢占，'
            '由 Nav2 后退 0.30m 重规划绕过障碍物）'
        )

    nodes = [
        LogInfo(msg=mode_banner),
        Node(
            package='patrol_safety',
            executable='velocity_guard',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'max_linear': 0.38,
                'max_angular': 1.45,
                'watchdog_sec': 0.8,
            }],
        ),
        Node(
            package='patrol_manager',
            executable='mission_manager',
            output='screen',
            ros_arguments=['--log-level', mission_log_level],
            parameters=[mission_path, {'use_sim_time': False}],
        ),
    ]

    if enable_obstacle:
        obstacle_params = {
            'use_sim_time': False,
            'publish_incident': is_retreat,
            # 实测雷达水平反装 180°，补偿 pi 对齐车头正前方
            'angle_offset_rad': 3.141592653589793,
            'threshold_m': threshold_m,
            # 收窄至正前方 ±10° 并要求至少 5 根光束同时命中，过滤细椅子腿与墙角擦边误报
            'half_angle_rad': 0.18,
            # 车尾 ±15° 后向激光净空检测扇区（用于策略 2 动态退避防撞后墙）
            'rear_half_angle_rad': 0.26,
            'min_valid_range_m': 0.10,
            'min_close_rays': 5,
            # 连续 3 帧（~0.38s）确认，确保在 Nav2 碰撞停顿（0.5s）前及时输出终端报警或抢占撤离
            'required_hits': 3,
            'cooldown_sec': 25.0 if is_retreat else 10.0,
            'global_frame': 'map',
            'robot_base_frame': 'base_link',
            'min_safe_point_dist_m': 0.50,
            'min_rear_cos': 0.25,
            'enable_dynamic_retreat': enable_dynamic_retreat,
            'dynamic_retreat_dist_m': dynamic_retreat_dist_m,
            'min_dynamic_retreat_m': 0.35,
            'rear_clearance_margin_m': 0.35,
            'retreat_x': retreat_x,
            'retreat_y': retreat_y,
        }
        # ROS2 Humble launch 传入空 list [] 会被序列化为 BYTE_ARRAY，因此仅非空时传入 safe_points
        if safe_points:
            obstacle_params['safe_points'] = safe_points

        nodes.append(
            Node(
                package='patrol_manager',
                executable='obstacle_reporter_node',
                output='screen',
                ros_arguments=['--log-level', 'warn'],
                parameters=[obstacle_params],
            )
        )

    return nodes


def generate_launch_description():
    root = Path(share('patrol_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value=str(root / 'config/real/mission.yaml')),
        DeclareLaunchArgument('mission_log_level', default_value='info', choices=['debug', 'info', 'warn', 'error', 'fatal']),
        DeclareLaunchArgument('patrol_mode', default_value='bypass', choices=['bypass', 'retreat']),
        DeclareLaunchArgument('enable_obstacle_reporter', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('obstacle_threshold_m', default_value='0.35'),
        # 策略 1：过道两端候选安全点（点 1 与点 4），触发时按 TF 车头朝向自动挑车后方的安全点
        DeclareLaunchArgument('safe_points', default_value='-1.09,0.02,2.80,-0.44'),
        # 策略 2：无合适后方安全点时，结合后向激光净空动态计算车尾反方向退避点
        DeclareLaunchArgument('enable_dynamic_retreat', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('dynamic_retreat_dist_m', default_value='0.90'),
        # 最终静态兜底撤离点（TF 不可用或后方空间不足时使用）
        DeclareLaunchArgument('retreat_x', default_value='-1.09'),
        DeclareLaunchArgument('retreat_y', default_value='0.02'),
        OpaqueFunction(function=setup),
    ])
