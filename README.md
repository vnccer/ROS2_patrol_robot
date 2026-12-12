# ROS2 移动机器人自主巡检与事件响应系统

基于 **Ubuntu 22.04 + ROS2 Humble + C++17 + Nav2** 的移动机器人巡检与任务调度系统，围绕「核心任务调度 → 激光感知闭环 → 轻量仿真验证 → FishBot + 香橙派真机落地」设计。

## 1. 系统架构与核心能力

```text
/scan ──▶ obstacle_reporter_node (C++17: 雷达前向异物检测 / 防抖冷却 / 绕障或动态撤离)
                    │ /patrol/incidents
                    ▼
ROS2 Topic / Service (/patrol/incidents, /patrol/set_paused, /patrol/cancel_pending ...)
                    │
                    ▼
mission_manager (C++17: 状态机 / 优先队列 / 取消屏障 / 恢复 / 审计日志)
                    │ NavigateToPose Action + /patrol/motion_permit
                    ▼
              Nav2 (全局规划 / 局部控制 / 恢复行为)
                    │ /nav_cmd_vel
                    ▼
              velocity_guard (运动许可 + 4 路 0.5 s 断流看门狗 + 速度限幅)
                    │ /cmd_vel (唯一速度出口)
                    ▼
       轻量底盘仿真 (lightweight_sim) / FishBot + 香橙派真机底盘与雷达
                    │ /odom, /scan, TF
                    ▼
              Nav2 + mission_manager + obstacle_reporter_node + RViz2
```

- **解耦的 C++17 核心调度（`mission.hpp`）**：与 ROS2 通信层解耦，可直接独立单元测试；支持多点循环巡逻、事件优先级抢占（1～100，同级 FIFO）、嵌套抢占、显式取消屏障（等待旧 Action 终结再派发）、递增 `token` 防旧回调污染、巡逻点断点恢复、进程内 ID 去重、队列 TTL 过期、排队报警撤销、有限重试与故障锁存。
- **导航进度估算（`feedback_path.hpp`）**：基于当前目标派发后匹配坐标系与终点的 `/plan` 估算剩余路径长度，避免目标切换首帧读取旧路径残留距离。
- **激光异物感知与撤离决策（`obstacle_reporter_node.cpp` + `retreat_selector.hpp`）**：使用 `SensorDataQoS` 订阅 `/scan`，经角度归一、近距盲区过滤、多光束同时命中确认（`min_close_rays`）、连续帧防抖与单调时钟冷却后，按模式输出终端报警（`bypass` 交由 Nav2 后退绕行）或结合 TF 朝向与后向激光净空动态选择后方撤离点上报 `/patrol/incidents`（`retreat`）；全部核心检测与撤离参数外置，仿真与真机免重编调参。
- **运动安全看门狗（`velocity_guard`）**：统一接管 `/cmd_vel` 出口，持续校验运动许可、速度指令、里程计和激光数据新鲜度，任一超时自动输出零速度并做速度限幅，仿真与真机均可复用。
- **轻量仿真与真机解耦**：默认使用轻量二维差速/激光仿真流畅运行真实 Nav2；迁移到 FishBot + 香橙派真机时仅需替换最底层驱动、定位（AMCL / `slam_toolbox`）与 URDF，上层核心零代码重写。

## 2. 目录结构

```text
ROS2_patrol_robot/
├── src/
│   ├── patrol_interfaces/   # 自定义 ROS2 消息与服务 (Incident / MissionStatus / TaskRecord / CancelPending)
│   ├── patrol_manager/      # 核心 C++17 节点 (mission_manager, obstacle_reporter_node, odom_tf_broadcaster) 与单元测试
│   ├── patrol_sim/          # 轻量 2D 仿真底盘 (lightweight_sim)、速度看门狗 (velocity_guard) 与 RViz 场景标注 (scene_visualizer)
│   └── patrol_bringup/      # 仿真与真机 launch、Nav2/SLAM/任务参数、地图、URDF 与 RViz 配置
├── scripts/
│   ├── setup_ubuntu.sh      # Ubuntu 22.04 依赖安装、编译与 C++ 单元测试
│   ├── run.sh               # 仿真统一启动入口（含 Ctrl+C 优雅停止 Nav2 生命周期）
│   ├── run_system.py        # 仿真启动与有序退出监管脚本
│   └── real.sh              # FishBot + 香橙派真机跨机同步、地图拉取与排错辅助脚本
├── tools/
│   └── ros_acceptance.py    # 真实 ROS2 + Nav2 黑盒端到端验收脚本
├── docs/                    # 推进路线、真机部署记录、面试与架构速查、ROS2 环境配置
└── .github/workflows/ci.yml # ROS2 Humble 自动构建、单元测试与黑盒验收 CI
```

## 3. ROS2 核心接口

| 类型 | 名称 | 说明 |
|---|---|---|
| Topic (`patrol_interfaces/msg/Incident`) | `/patrol/incidents` | 注入报警事件（`map` 坐标系、归一化四元数，ID 不得以 `patrol/` 开头） |
| Topic (`patrol_interfaces/msg/MissionStatus`) | `/patrol/status` | 发布任务状态、当前任务 ID/优先级、队列长度、完成计数与故障 |
| Topic (`patrol_interfaces/msg/TaskRecord`) | `/patrol/records` | 发布任务审计事件（同时写入 `~/.ros/patrol_runs/<run>/records.csv`） |
| Topic (`std_msgs/msg/Bool`) | `/patrol/motion_permit` | 心跳式运动许可，驱动 `velocity_guard` 放行或停车 |
| Action (`nav2_msgs/action/NavigateToPose`) | `/navigate_to_pose` | 发送/取消 Nav2 导航目标并接收反馈与结果 |
| Service (`std_srvs/srv/SetBool`) | `/patrol/set_paused` | 暂停 / 恢复巡检任务 |
| Service (`patrol_interfaces/srv/CancelPending`) | `/patrol/cancel_pending` | 按 ID 撤销等待队列中的报警任务 |
| Service (`std_srvs/srv/Trigger`) | `/patrol/emergency_stop` | 触发急停并锁存故障 |
| Service (`std_srvs/srv/Trigger`) | `/patrol/recover` | 传感器与 Nav2 恢复健康后解除故障 |
| Service (`std_srvs/srv/Trigger`) | `/patrol/prepare_shutdown` | 暂停并确认旧导航终结，供退出流程安全关闭 Nav2 |
| Service (`std_srvs/srv/SetBool`) | `/patrol/sim/{drop_odom,drop_scan,blocked}` | 轻量仿真故障注入开关 |
| Topic (`MarkerArray` / `Path`) | `/patrol/{walls,mission_markers,trail}` | 轻量 3D 墙体、矢量巡逻标注、报警柱与行驶拖尾（仅 `rviz:=true` 启动） |

## 4. 快速开始（Ubuntu 22.04 + ROS2 Humble）

### 4.1 安装依赖并编译

先完成 ROS2 Humble 基础环境安装（见 [docs/ROS2环境配置humble.md](docs/ROS2环境配置humble.md)），随后在工作空间根目录执行：

```bash
bash scripts/setup_ubuntu.sh
```

日常修改源码后增量编译：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

### 4.2 启动仿真

```bash
# 默认：真实 Nav2 + 轻量底盘仿真 + RViz2（含 3D 墙体、巡逻矢量标注与行驶轨迹）
bash scripts/run.sh

# 虚拟机低负载模式（关闭 RViz2 与 scene_visualizer）
bash scripts/run.sh rviz:=false

# 调试日志模式（查看 Nav2 警告与任务管理器 DEBUG 日志）
bash scripts/run.sh rviz:=false nav_log_level:=warn mission_log_level:=debug

# 可选：另一终端启动激光前向异物感知节点（触发后自动向 /patrol/incidents 报警）
ros2 run patrol_manager obstacle_reporter_node
```

按一次 `Ctrl+C` 退出：`scripts/run.sh` 会先暂停任务、等待当前导航终结，再通过生命周期管理器关闭 Nav2。

### 4.3 命令行操控与观察

在新的 Ubuntu 终端加载环境后运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 发送报警事件（优先级 1~100，越大越优先）
ros2 topic pub --once /patrol/incidents patrol_interfaces/msg/Incident \
  '{id: alarm-001, priority: 80, target: {header: {frame_id: map}, pose: {position: {x: 6.5, y: 6.5}, orientation: {w: 1.0}}}, ttl_sec: 180.0, handling_sec: 3.0}'

# 暂停 / 恢复 / 撤销排队报警
ros2 service call /patrol/set_paused std_srvs/srv/SetBool '{data: true}'
ros2 service call /patrol/cancel_pending patrol_interfaces/srv/CancelPending '{id: alarm-001}'
ros2 service call /patrol/set_paused std_srvs/srv/SetBool '{data: false}'

# 查看状态与任务记录
ros2 topic echo /patrol/status
ros2 topic echo /patrol/records
```

### 4.4 单元测试与黑盒验收

```bash
# 1. C++ 核心单元测试（mission_core + feedback_path + retreat_selector）
colcon test --packages-select patrol_manager --event-handlers console_direct+
colcon test-result --verbose

# 2. 真实 Nav2 端到端黑盒验收（终端 1 先运行 bash scripts/run.sh rviz:=false）
python3 tools/ros_acceptance.py
```

## 5. FishBot + 香橙派真机部署（已完成实景落地）

上层调度（`patrol_manager`）、激光感知（`obstacle_reporter_node`）、自定义接口（`patrol_interfaces`）和速度安全门禁（`velocity_guard`）已完整迁移至 **FishBot 二驱 + 香橙派 OPI3B + MiniV1 激光雷达** 真机并跑通宿舍过道 6 点往返巡检与异物抢占闭环：

1. **硬件底座**：`real_hardware.launch.py` 收编真机 URDF（`fishbot.urdf`）、`odom_tf_broadcaster`（`/odom_reliable` 与时钟对齐）、雷达 TCP 桥接、`ydlidar_node` 与 `/scan` 断流看门狗；
2. **场景一键启动**：建图（`real_slam.launch.py`）、打点/手动点测（`real_nav_manual.launch.py`）、巡检准备底座（`real_patrol_base.launch.py` + `bt_real_bypass.xml` 绕障行为树）与上层发车（`real_patrol.launch.py` 默认 `patrol_mode:=bypass` 遇障报警并由 Nav2 后退 `0.30 m` 重规划绕行，传 `patrol_mode:=retreat` 切换至三层动态后向安全撤离抢占）；
3. **运维与详细步骤**：执行 `bash scripts/real.sh help` 或查阅 [docs/真机部署记录.md](docs/真机部署记录.md)。

## 6. 个人学习与开发文档

- [学习与项目落地路线](docs/学习与落地路线.md)（进度看板与推进规划）
- [真机部署记录](docs/真机部署记录.md)（FishBot + 香橙派 OPI3B 硬件基线、适配清单、联调步骤与踩坑记录）
- [面试与架构速查](docs/面试与架构速查.md)（五层解耦架构、接口速记、真机排错问答与 60 秒口述稿）
- [ROS2 环境配置（Humble）](docs/ROS2环境配置humble.md)
