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
  pull-map [名]   从香橙派拉回地图到 maps/real/（VM 端，默认 corridor）
  fix-agent       重建防 stdin EOF 退出的常驻 microros-agent（香橙派）
  fix-lidar       重启卡死的 ydlidar_node（香橙派）
  records         查看最新巡检审计 records.csv（香橙派）

原生 ROS 2 快捷命令
  VM 看图:  rviz2 -d ~/ROS2_patrol_robot/src/patrol_bringup/rviz/real/real_robot.rviz

  [场景 1: SLAM 建图（无需 2D Pose Estimate）]
  一键启动: ros2 launch patrol_bringup real_slam.launch.py
  键盘遥控: ros2 run teleop_twist_keyboard teleop_twist_keyboard
  保存地图: ros2 run nav2_map_server map_saver_cli -f ~/ROS2_patrol_robot/src/patrol_bringup/maps/real/corridor

  [场景 2: 巡逻点打点 / 手动 2D Goal Pose 测试]
  一键启动: ros2 launch patrol_bringup real_nav_manual.launch.py
  采点打印: ros2 topic echo /clicked_point --field point

  [场景 3: 自动巡检（先 RViz2 点 2D Pose Estimate 粗定位再发车）]
  香橙派 1: ros2 launch patrol_bringup real_patrol_base.launch.py
  香橙派 2: ros2 launch patrol_bringup real_patrol.launch.py
            （默认 patrol_mode:=bypass 全点绕障：遇障终端报警，后退 0.30m 重规划绕行完成所有巡检点；
              安全撤离模式加 patrol_mode:=retreat：按 TF 朝向优先撤回后方安全点 safe_points
              [默认点 1(-1.09,0.02) / 点 4(2.80,-0.44)] -> 无则按后向激光净空动态退避 0.90m -> 兜底 retreat_x/y）
  验收控制: ros2 topic echo /patrol/status
            ros2 service call /patrol/emergency_stop std_srvs/srv/Trigger
            ros2 service call /patrol/recover std_srvs/srv/Trigger

  [单层排查与运维兜底]
  全局定位: ros2 service call /reinitialize_global_localization std_srvs/srv/Empty {}
            （无 RViz2 或定位跑飞时兜底：调完用 teleop_twist_keyboard 原地慢转 1~2 圈收敛，对齐后关掉键盘）
  纯硬件:   ros2 launch patrol_bringup real_hardware.launch.py
  纯 Nav2:  ros2 launch patrol_bringup real_nav2.launch.py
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
    exec rsync -av --delete \
      --filter='P /src/patrol_bringup/maps/**' \
      --exclude='build' --exclude='install' --exclude='log' --exclude='.git' \
      --exclude='__pycache__' --exclude='*.pyc' --exclude='.vscode' --exclude='test_results' \
      "$TASK_ROOT/" "$PI_HOST:$PI_DIR/"
    ;;
  pull-map)
    map_name="${1:-corridor}"
    mkdir -p "$TASK_ROOT/src/patrol_bringup/maps/real"
    exec scp "$PI_HOST:$PI_DIR/src/patrol_bringup/maps/real/${map_name}.*" \
      "$TASK_ROOT/src/patrol_bringup/maps/real/"
    ;;
  fix-agent)
    force=false
    if [[ "${1:-}" == "--force" ]]; then
      force=true
    fi
    host_now="$(hostname)"
    expected_host="${PI_EXPECTED_HOST:-orangepi3b}"
    if [[ "$force" != true && "$host_now" != "$expected_host" ]]; then
      echo "错误: 当前主机为 '${host_now}'（预期香橙派 '${expected_host}'），已阻止误在开发机启动 microros-agent。" >&2
      echo "请先执行 ssh ${PI_HOST} 登录香橙派后再运行；如确需在当前主机强制执行，请加 --force。" >&2
      exit 1
    fi
    agent_port="${AGENT_UDP_PORT:-8888}"
    domain_id="${ROS_DOMAIN_ID:-42}"
    sudo systemctl enable --now docker >/dev/null 2>&1 || true
    sudo docker rm -f microros-agent >/dev/null 2>&1 || true
    sudo docker run -d --name microros-agent --restart=unless-stopped \
      --net=host -e "ROS_DOMAIN_ID=${domain_id}" \
      --entrypoint /bin/sh microros/micro-ros-agent:humble \
      -c "rm -f /tmp/keep_stdin && mkfifo /tmp/keep_stdin && exec 0<>/tmp/keep_stdin && exec /bin/sh /micro-ros_entrypoint.sh udp4 --port ${agent_port} -v4" >/dev/null
    sleep 2
    port_hex="$(printf '%04X' "$agent_port")"
    udp_listening=false
    for proc_udp in /proc/net/udp /proc/net/udp6; do
      if [[ -r "$proc_udp" ]] && awk -v p="$port_hex" 'NR>1 {n=split($2,a,":"); if (toupper(a[n])==p) {found=1; exit}} END {exit !found}' "$proc_udp"; then
        udp_listening=true
        break
      fi
    done
    if [[ "$udp_listening" == true ]]; then
      status="$(sudo docker ps --filter name='^/microros-agent$' --format '{{.Status}}')"
      echo "microros-agent 已就绪（状态: ${status}，UDP ${agent_port} 已监听，ROS_DOMAIN_ID=${domain_id}）。"
      echo "若小车屏幕仍显示 wifi: ping timeout，请按一下 ESP32 的 RST 键。"
    else
      echo "错误: microros-agent 启动后未检测到 UDP ${agent_port} 监听，最近日志如下：" >&2
      sudo docker logs --tail 25 microros-agent >&2 || true
      exit 1
    fi
    ;;
  fix-lidar)
    if pkill -x ydlidar_node; then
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
