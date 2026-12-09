#!/usr/bin/env bash
# FishBot 真机运维辅助脚本（仅收口跨机同步与排错杂活；ROS 2 与 RViz2 均直接用原生命令）。
set -eo pipefail

TASK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PI_HOST="${PI_HOST:-orangepi@orangepi3b.local}"
PI_DIR="${PI_DIR:-~/ROS2_patrol_robot}"

usage() {
  cat <<'EOF'
用法: bash scripts/real.sh <命令> [参数]

运维辅助
  sync            同步本地仓库到香橙派（VM 端）
  pull-map [名]   从香橙派拉回地图到 maps/（VM 端，默认 dorm）
  fix-lidar       重启卡死的 ydlidar_node（香橙派）
  records         查看最新巡检审计 records.csv（香橙派）

原生 ROS 2 命令
  香橙派 1: ros2 launch patrol_bringup real_hardware.launch.py
  香橙派 2: ros2 launch patrol_bringup real_nav2.launch.py
            (纯 RViz 手动 2D Goal Pose 且不启 real_patrol 时加 use_guard:=false)
  VM 端:    rviz2 -d ~/ROS2_patrol_robot/src/patrol_bringup/rviz/real_robot.rviz
            (或直接 rviz2 -> File -> Recent Configs 加载 real_robot.rviz，二选一)
  香橙派 3: ros2 launch patrol_bringup real_patrol.launch.py
  验收控制: ros2 topic echo /patrol/status
            ros2 service call /patrol/emergency_stop std_srvs/srv/Trigger
            ros2 service call /patrol/recover std_srvs/srv/Trigger
EOF
}

cmd="${1:-help}"
if [[ $# -gt 0 ]]; then
  shift
fi

case "$cmd" in
  help|-h|--help)
    usage
    ;;
  sync)
    exec rsync -av \
      --exclude='build' --exclude='install' --exclude='log' --exclude='.git' \
      "$TASK_ROOT/" "$PI_HOST:$PI_DIR/"
    ;;
  pull-map)
    map_name="${1:-dorm}"
    mkdir -p "$TASK_ROOT/src/patrol_bringup/maps"
    exec scp "$PI_HOST:$PI_DIR/src/patrol_bringup/maps/${map_name}.*" \
      "$TASK_ROOT/src/patrol_bringup/maps/"
    ;;
  fix-lidar)
    if pkill -f ydlidar_node; then
      echo "已结束 ydlidar_node，real_hardware.launch.py 将在 2 秒后自动拉起。"
    else
      echo "未检测到运行中的 ydlidar_node。"
    fi
    ;;
  records)
    latest="$(ls -1t "$HOME"/.ros/patrol_runs/*/records.csv 2>/dev/null | head -n 1 || true)"
    if [[ -z "$latest" ]]; then
      echo "未找到 ~/.ros/patrol_runs/*/records.csv（请在香橙派端执行）。" >&2
      exit 1
    fi
    echo "=== $latest ==="
    tail -n 30 "$latest"
    ;;
  *)
    echo "未知命令: $cmd" >&2
    echo >&2
    usage >&2
    exit 2
    ;;
esac
