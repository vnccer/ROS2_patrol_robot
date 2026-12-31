#!/usr/bin/env bash
# 安装/卸载香橙派板端 systemd 无人值守服务（支持 --dry-run 本地校验）。
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_WS="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
PATROL_USER="${SUDO_USER:-$(id -un)}"
PATROL_GROUP=""
PATROL_WS="$DEFAULT_WS"
LASER_WS=""
DRY_RUN=false
UNINSTALL=false

usage() {
  cat <<'EOF'
用法: bash deploy/systemd/install_systemd.sh [选项]

选项:
  --user <用户名>       运行服务的 Linux 用户（默认当前用户或 SUDO_USER）
  --ws <路径>           ROS2_patrol_robot 工作空间路径（默认当前仓库根目录）
  --laser-ws <路径>     真机雷达驱动工作空间路径（默认 /home/<user>/fishbot_laser_ws）
  --dry-run             仅在临时目录渲染服务文件并用 systemd-analyze 校验，不写入系统目录
  --uninstall           停止并卸载 patrol-app.service 与 patrol-base.service
  -h, --help            显示帮助
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --user) PATROL_USER="$2"; shift 2 ;;
    --ws) PATROL_WS="$2"; shift 2 ;;
    --laser-ws) LASER_WS="$2"; shift 2 ;;
    --dry-run) DRY_RUN=true; shift ;;
    --uninstall) UNINSTALL=true; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
done

PATROL_GROUP="$(id -gn "$PATROL_USER")"
if [[ -z "$LASER_WS" ]]; then
  USER_HOME="$(getent passwd "$PATROL_USER" | cut -d: -f6)"
  LASER_WS="${USER_HOME:-/home/${PATROL_USER}}/fishbot_laser_ws"
fi

if [[ "$UNINSTALL" == true ]]; then
  sudo systemctl disable --now patrol-app.service patrol-base.service 2>/dev/null || true
  sudo rm -f /etc/systemd/system/patrol-app.service /etc/systemd/system/patrol-base.service
  sudo systemctl daemon-reload
  echo "已卸载 patrol-base.service 与 patrol-app.service（保留 /etc/patrol-robot/patrol.env）。"
  exit 0
fi

render_unit() {
  local src="$1"
  local dst="$2"
  sed \
    -e "s|@PATROL_USER@|${PATROL_USER}|g" \
    -e "s|@PATROL_GROUP@|${PATROL_GROUP}|g" \
    -e "s|@PATROL_WS@|${PATROL_WS}|g" \
    "$src" > "$dst"
  chmod 644 "$dst"
}

TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/patrol_systemd.XXXXXX")"
trap 'rm -rf "$TMP_DIR"' EXIT

render_unit "${SCRIPT_DIR}/patrol-base.service" "${TMP_DIR}/patrol-base.service"
render_unit "${SCRIPT_DIR}/patrol-app.service" "${TMP_DIR}/patrol-app.service"

if [[ "$DRY_RUN" == true ]]; then
  echo "=== [dry-run] Rendered patrol-base.service ==="
  cat "${TMP_DIR}/patrol-base.service"
  echo "=== [dry-run] Rendered patrol-app.service ==="
  cat "${TMP_DIR}/patrol-app.service"
  if command -v systemd-analyze >/dev/null 2>&1; then
    echo "=== [dry-run] systemd-analyze verify ==="
    # Verify unit syntax against rendered directory (ignore missing external services in dry-run).
    systemd-analyze verify "${TMP_DIR}/patrol-base.service" "${TMP_DIR}/patrol-app.service" || true
  fi
  exit 0
fi

chmod +x "${PATROL_WS}/deploy/systemd/run_launch.sh"
sudo install -d -m 755 /etc/patrol-robot
if [[ ! -f /etc/patrol-robot/patrol.env ]]; then
  sed \
    -e "s|^PATROL_WS=.*|PATROL_WS=${PATROL_WS}|" \
    -e "s|^LASER_WS=.*|LASER_WS=${LASER_WS}|" \
    "${SCRIPT_DIR}/patrol.env.example" > "${TMP_DIR}/patrol.env"
  sudo install -m 644 "${TMP_DIR}/patrol.env" /etc/patrol-robot/patrol.env
  echo "已创建默认环境配置: /etc/patrol-robot/patrol.env"
else
  echo "保留已有环境配置: /etc/patrol-robot/patrol.env"
fi

sudo install -m 644 "${TMP_DIR}/patrol-base.service" /etc/systemd/system/patrol-base.service
sudo install -m 644 "${TMP_DIR}/patrol-app.service" /etc/systemd/system/patrol-app.service
sudo systemctl daemon-reload

cat <<'EOF'
systemd 服务安装完成！常用运维命令：
  1. 开机自启底座（安全保持静止，待初始定位后再启巡检）：
     sudo systemctl enable --now patrol-base.service
  2. 启动 / 重启上层巡检（如已配合自动定位也可 enable）：
     sudo systemctl start patrol-app.service
  3. 查看服务状态与实时日志：
     systemctl status patrol-base.service patrol-app.service
     journalctl -u patrol-base -u patrol-app -f
  4. 修改巡检模式（bypass / retreat）：
     sudo vim /etc/patrol-robot/patrol.env && sudo systemctl restart patrol-app.service
EOF
