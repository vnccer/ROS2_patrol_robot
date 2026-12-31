# 标准交付、板端托管与可观测性指南

本目录提供面向机器人工程落地的三项产品化交付能力：**ROS2 标准 `/diagnostics` 健康诊断总线**、**香橙派板端 `systemd` 无人值守服务编排**，以及 **标准化 `Dockerfile` 容器交付**。

---

## 1. ROS2 标准 `/diagnostics` 健康诊断总线

`mission_manager` 以 **1 Hz** 向标准全局话题 `/diagnostics`（`diagnostic_msgs/msg/DiagnosticArray`）聚合发布 3 组结构化健康状态（纯 C++17 核心判定位于 [system_diagnostics.hpp](../src/patrol_manager/include/patrol_manager/system_diagnostics.hpp)），可直接对接 `rqt_robot_monitor` 或上层运维告警网关：

| 诊断项 (`name`) | 关键指标 (`values`) | `WARN` 触发条件 | `ERROR` / `STALE` 触发条件 |
|---|---|---|---|
| `patrol_manager: mission_state` | `state`、`fault`、`paused`、`active_id`、`queue_size`、`known_ids`、`audit_healthy/written/dropped/rotations` | 人工暂停、审计队列丢包、事件队列占比 `>= 80%` | 存在锁存 `FAULT`、或审计日志写盘异常 |
| `patrol_manager: nav_and_sensors` | `seen_odom`、`odom_age_sec`、`odom_hz`、`nav_ready`、`bt_navigator_active`、`action_server_ready` | `/odom` 间隔达到超时阈值 `60%` | 启动前无数据报 `STALE`；`/odom` 超时或 Nav2 失活报 `ERROR` |
| `patrol_manager: host_resources` | `process_rss_mb`、`mem_used_pct`、`disk_used_pct`、`disk_free_mb`、`cpu_temp_c`、`load_avg_1m` | 内存/磁盘 `>= 85%` 或 SoC 温度 `>= 75°C` | 内存/磁盘 `>= 95%` 或 SoC 温度 `>= 85°C` |

实时观测命令：

```bash
# 命令行实时查看健康聚合流
ros2 topic echo /diagnostics

# 或在开发机用标准 ROS2 监控面板可视化查看（绿/黄/红灯）
ros2 run rqt_robot_monitor rqt_robot_monitor
```

---

## 2. 香橙派 ARM64 板端 `systemd` 无人值守部署

通过将底座与上层拆分为两个带强依赖关系的 systemd 单元，告别“SSH 开终端手动 `ros2 launch`、断开即挂”的开发态做法：

- **`patrol-base.service`**：开机自启 FishBot 硬件底座 + 雷达自愈看门狗 + Nav2（`use_guard:=true`），启动后安全保持底盘静止；
- **`patrol-app.service`**：`After=patrol-base.service` + `Requires=` + `PartOf=`，拉起 C++17 `velocity_guard`、`mission_manager` 与 `obstacle_reporter_node`；
- **关键工程配置**：
  - `exec ros2 launch` + **`KillSignal=SIGINT`** + `TimeoutStopSec=20`：停止或重启服务时触发 `mission_manager` 取消在途导航、异步日志排空刷盘及 `velocity_guard` 补发零速；
  - `Restart=on-failure` + `StartLimitBurst=5`（120 s 内防崩溃死循环）；
  - `MemoryMax` 限制单服务内存上限（防开发板 OOM 卡死）+ `journald` 统一托管日志。

### 安装与运维

```bash
# 本地先 dry-run 预览渲染结果与语法检查（无需 sudo）
bash deploy/systemd/install_systemd.sh --dry-run

# 香橙派板端正式安装（自动写入 /etc/patrol-robot/patrol.env 与 /etc/systemd/system/）
bash deploy/systemd/install_systemd.sh --user orangepi --ws /home/orangepi/ROS2_patrol_robot

# 启用底座开机自启（常驻）
sudo systemctl enable --now patrol-base.service

# 完成 2D Pose Estimate 初始对齐后启动上层巡检（如已接自动定位亦可 enable）
sudo systemctl start patrol-app.service

# 查看服务状态与实时结构化日志
systemctl status patrol-base.service patrol-app.service
journalctl -u patrol-base -u patrol-app -f --since "10 minutes ago"

# 切换巡检模式（bypass <-> retreat）并平滑重启
sudo sed -i 's/^PATROL_MODE=.*/PATROL_MODE=retreat/' /etc/patrol-robot/patrol.env
sudo systemctl restart patrol-app.service

# 卸载服务
bash deploy/systemd/install_systemd.sh --uninstall
```

---

## 3. 标准化 `Dockerfile` 容器交付

仓库根目录提供基于 `ros:humble-ros-base-jammy` 的 [Dockerfile](../Dockerfile)，内置全量编译与单测验收，支持一行复现无界面仿真、15 项黑盒回归验收与 ASan/UBSan 内存安全检测：

```bash
# 1. 构建镜像（国内网络可加 --build-arg USE_USTC_MIRROR=true）
docker build -t ros2-patrol-robot:humble .

# 2. 启动无界面完整 Nav2 仿真系统（默认 CMD）
docker run --rm -it ros2-patrol-robot:humble

# 3. 在容器内一键运行 15 项真实 Nav2 黑盒端到端验收
docker run --rm ros2-patrol-robot:humble bash -c \
  'bash scripts/run.sh rviz:=false > /tmp/launch.log 2>&1 & PID=$!; trap "kill -INT $PID; wait $PID || true" EXIT; python3 tools/ros_acceptance.py'

# 4. 在容器内运行 C++17 ASan/UBSan（无 SYS_PTRACE 时可关闭 LSan）
docker run --rm -e ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 \
  ros2-patrol-robot:humble bash scripts/run_sanitizers.sh
```
