#!/usr/bin/env bash
# FishBot Gazebo 3D 宿舍仿真一键启动与快捷操作脚本
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

usage() {
  cat <<'EOF'
FishBot Gazebo 3D 宿舍仿真快捷命令：
  bash scripts/gazebo.sh patrol   [额外launch参数]   # 全自动 6 点巡检（默认 bypass 遇障后退绕行）
  bash scripts/gazebo.sh retreat  [额外launch参数]   # 全自动巡检（retreat 遇障高优抢占后向撤离）
  bash scripts/gazebo.sh manual   [额外launch参数]   # 手动点测/探索（关闭自动巡检，可键盘遥控或 RViz 2D Goal Pose）
  bash scripts/gazebo.sh slam     [额外launch参数]   # 在 3D 宿舍里练习 slam_toolbox 建图
  bash scripts/gazebo.sh teleop                      # 键盘遥控虚拟 FishBot（配合 manual 或 slam 使用）
  bash scripts/gazebo.sh box      [x] [y]            # 在过道空投快递纸箱障碍物（默认 0.90 -0.08，WP2~WP3 之间）
  bash scripts/gazebo.sh unbox                       # 移除空投的快递纸箱 drop_box
  bash scripts/gazebo.sh recover                     # 长时间暂停 Gazebo 触发故障锁存后，一键解除恢复巡检
  bash scripts/gazebo.sh rebuild-world               # 从 maps/real/corridor.yaml 重新生成 3D 宿舍世界

常用附加参数示例：
  bash scripts/gazebo.sh patrol rviz:=false          # 只开 Gazebo，不开 RViz2（VMware 更省资源）
  bash scripts/gazebo.sh patrol gui:=false rviz:=false  # 无界面纯后台跑仿真
EOF
}

load_ros() {
  # 首次运行时关闭 Ignition Fuel 外网连接，避免 gzclient 卡在 fuel.ignitionrobotics.org 超时 133 秒
  local fuel_cfg="$HOME/.ignition/fuel/config.yaml"
  if [[ ! -f "$fuel_cfg" ]]; then
    mkdir -p "$(dirname "$fuel_cfg")"
    printf 'servers: []\n' > "$fuel_cfg"
  fi
  # shellcheck disable=SC1091
  set +u
  source /opt/ros/humble/setup.bash
  source "$ROOT/install/setup.bash"
  set -u
}

cmd="${1:-help}"
if [[ $# -gt 0 ]]; then
  shift
fi

case "$cmd" in
  help|-h|--help)
    usage
    ;;
  patrol)
    load_ros
    exec ros2 launch patrol_bringup gazebo_patrol.launch.py patrol_mode:=bypass "$@"
    ;;
  retreat)
    load_ros
    exec ros2 launch patrol_bringup gazebo_patrol.launch.py patrol_mode:=retreat "$@"
    ;;
  manual)
    load_ros
    exec ros2 launch patrol_bringup gazebo_patrol.launch.py auto_patrol:=false "$@"
    ;;
  slam)
    load_ros
    exec ros2 launch patrol_bringup gazebo_slam.launch.py "$@"
    ;;
  teleop)
    load_ros
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.25 -p turn:=0.8
    ;;
  box)
    load_ros
    x="${1:-0.90}"
    y="${2:--0.08}"
    echo "[gazebo.sh] 在 ($x, $y) 空投快递纸箱 drop_box..."
    exec ros2 run gazebo_ros spawn_entity.py \
      -entity drop_box \
      -file "$ROOT/src/patrol_bringup/worlds/cardboard_box.sdf" \
      -x "$x" -y "$y" -z 0.15
    ;;
  unbox)
    load_ros
    name="${1:-drop_box}"
    echo "[gazebo.sh] 移除纸箱实体 $name..."
    exec python3 - "$name" <<'PY'
import sys, time, rclpy
from gazebo_msgs.srv import DeleteEntity

name = sys.argv[1]
rclpy.init()
node = rclpy.create_node('gazebo_unbox_cli')
client = node.create_client(DeleteEntity, '/delete_entity')
if not client.wait_for_service(timeout_sec=5.0):
    print('[gazebo.sh] 未找到 /delete_entity 服务（请确认 Gazebo 正在运行）', file=sys.stderr)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(1)
# 给 FastDDS 服务端发现留 0.3s，避免一次性短生命周期客户端丢回复
time.sleep(0.3)
req = DeleteEntity.Request()
req.name = name
fut = client.call_async(req)
rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
ok = bool(fut.done() and fut.result() and fut.result().success)
msg = fut.result().status_message if (fut.done() and fut.result()) else 'service call timed out'
print(f'[gazebo.sh] delete_entity({name}): success={ok}, msg={msg}')
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
PY
    ;;
  recover)
    load_ros
    echo "[gazebo.sh] 尝试解除 mission_manager 故障锁存（请先确保 Gazebo 已点击播放 ▶）..."
    exec ros2 service call /patrol/recover std_srvs/srv/Trigger '{}'
    ;;
  rebuild-world)
    exec python3 "$ROOT/tools/pgm_to_gazebo_world.py"
    ;;
  *)
    echo "未知子命令: $cmd" >&2
    usage >&2
    exit 1
    ;;
esac
