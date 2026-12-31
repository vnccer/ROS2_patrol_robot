#!/usr/bin/env bash
# systemd 服务统一入口：加载 ROS2 / 雷达 / 项目工作空间并 exec 拉起 launch，
# 确保 systemd 的 KillSignal=SIGINT 直达 ros2 launch 并触发优雅零速停机。
set -eo pipefail

MODE="${1:-}"
if [[ "$MODE" != "base" && "$MODE" != "app" ]]; then
  echo "Usage: $0 <base|app>" >&2
  exit 2
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PATROL_WS="${PATROL_WS:-$(cd -- "${SCRIPT_DIR}/../.." && pwd)}"
LASER_WS="${LASER_WS:-}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[patrol-systemd] ERROR: /opt/ros/humble/setup.bash not found" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash

if [[ -n "$LASER_WS" && -f "${LASER_WS}/install/setup.bash" ]]; then
  source "${LASER_WS}/install/setup.bash"
fi

if [[ ! -f "${PATROL_WS}/install/setup.bash" ]]; then
  echo "[patrol-systemd] ERROR: ${PATROL_WS}/install/setup.bash not found; build workspace first." >&2
  exit 1
fi
source "${PATROL_WS}/install/setup.bash"

if [[ "$MODE" == "base" ]]; then
  exec ros2 launch patrol_bringup real_patrol_base.launch.py \
    "nav_log_level:=${NAV_LOG_LEVEL:-warn}"
else
  exec ros2 launch patrol_bringup real_patrol.launch.py \
    "patrol_mode:=${PATROL_MODE:-bypass}" \
    "mission_log_level:=${MISSION_LOG_LEVEL:-info}"
fi
