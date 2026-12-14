# ROS2 移动机器人自主巡检与事件响应系统

[![CI](https://github.com/vnccer/ROS2_patrol_robot/actions/workflows/ci.yml/badge.svg)](https://github.com/vnccer/ROS2_patrol_robot/actions/workflows/ci.yml)
![Platform](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?logo=ros&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
[![License](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

基于 **ROS2 Humble + C++17 + Nav2** 构建的自主巡检与突发事件抢占调度系统，完整跑通 **「C++17 核心调度 → 激光感知闭环 → 运动安全门禁 → 轻量仿真与 CI 验收 → FishBot + 香橙派真机落地」** 工程闭环。

## 效果演示

| 轻量仿真（Nav2 + RViz2 巡检与事件抢占） | 真机实跑（FishBot + 香橙派过道巡检与避障） |
| :---: | :---: |
| *待补充：RViz2 仿真演示 GIF / 截图* | *待补充：FishBot 真机实跑 GIF / 截图* |

<!-- 准备好演示素材后，可将上面占位行替换为：
| ![RViz2 仿真演示](docs/media/sim_demo.gif) | ![FishBot 真机演示](docs/media/real_demo.gif) |
-->

## 核心工程亮点

- **解耦的 C++17 任务调度内核（`mission.hpp`）**：纯 C++ 状态机与 ROS2 通信层解耦，支持多点循环巡逻、优先级抢占（1~100，同级 FIFO）、嵌套抢占与巡逻断点恢复；通过**显式取消屏障**与**递增 `token`** 消除异步 Action 切换竞态，并支持 ID 去重、队列 TTL、撤销、有限重试与审计日志落盘。
- **激光异物感知与双策略响应（`obstacle_reporter_node` + `retreat_selector.hpp`）**：基于 `SensorDataQoS` 订阅 `/scan`，经盲区过滤、多光束命中确认、连续帧防抖与冷却控制后，支持 **`bypass`（报警并由 Nav2 后退绕障）** 与 **`retreat`（结合 TF 与后向激光净空动态选点抢占撤离）** 两种模式，参数全部外置免重编。
- **集中式运动安全看门狗（`velocity_guard`）**：独占 `/cmd_vel` 出口，持续校验运动许可、速度指令、里程计与激光雷达 4 路数据新鲜度（0.5 s 超时）；任一异常立即归零停车并执行速度限幅，防“幽灵速度”与传感器断流失控。
- **仿真到真机零代码改写（Sim-to-Real）**：基于标准 ROS2 接口分层解耦；默认以自研轻量 2D 差速/激光仿真驱动真实 Nav2，迁移至 **FishBot + 香橙派 OPI3B + 激光雷达** 真机时仅替换底层驱动、AMCL/SLAM 与 URDF，上层业务与安全节点零重写。
- **全链路自动化验证**：覆盖 C++ 核心单元测试、15 项真实 Nav2 黑盒端到端验收与 GitHub Actions CI 自动构建验收。

## 系统架构

```mermaid
flowchart TD
    subgraph CORE["上层核心（标准 ROS2 接口解耦，仿真 ⇄ 真机零代码改写）"]
        direction TB
        OPS["外部控制 Service：set_paused · cancel_pending · emergency_stop · recover"]
        EYE["激光感知 obstacle_reporter_node (C++17)：前向异物检测 · 防抖冷却 · bypass/retreat"]
        MGR["任务调度 mission_manager (C++17)：状态机 · 优先队列 · 取消屏障 · 递增 token"]
        NAV["自主导航 Nav2：全局规划 · 局部控制 · 恢复行为"]
        GUARD["安全门禁 velocity_guard：运动许可 · 4 路 0.5 s 看门狗 · 速度限幅"]

        OPS -->|"Service"| MGR
        EYE -->|"/patrol/incidents"| MGR
        MGR <-->|"NavigateToPose Action"| NAV
        MGR -->|"/patrol/motion_permit"| GUARD
        NAV -->|"/nav_cmd_vel"| GUARD
    end

    subgraph HAL["底层替换层（迁移真机仅替换此层）"]
        BODY["lightweight_sim 轻量 2D 仿真  ⇄  FishBot + 香橙派 OPI3B + 激光雷达 + AMCL"]
    end

    GUARD -->|"/cmd_vel（唯一速度出口）"| BODY
    BODY -.->|"/scan · /odom · TF 回流至感知 / 调度 / Nav2 / 看门狗"| EYE
```

## 快速开始

### 1. 环境准备与编译

环境要求：**Ubuntu 22.04 + ROS2 Humble**（基础安装见 [ROS2 环境配置](docs/ROS2环境配置humble.md)）。

```bash
git clone https://github.com/vnccer/ROS2_patrol_robot.git
cd ROS2_patrol_robot

# 一键安装依赖、编译并运行 C++ 单元测试（国内网络可附加 --rosdep-mirror 使用 USTC 镜像）
bash scripts/setup_ubuntu.sh
```

### 2. 启动仿真与交互体验

```bash
# 终端 1：启动真实 Nav2 + 轻量 2D 仿真 + RViz2（支持 Ctrl+C 优雅停止 Nav2）
# 预期：RViz2 弹出并显示 3D 墙体与巡逻点，机器人自动开始多点循环巡检
bash scripts/run.sh
```

另开终端加载环境后，可依次注入低/高优先级报警，验证抢占、嵌套抢占与断点恢复（默认带 RViz 启动时有 `mission_manager` 与 `scene_visualizer` 两个订阅者，加 `-w 2` 等两者都匹配后再发送；若 `rviz:=false` 可去掉 `-w 2`）：

```bash
# 终端 2：加载环境
source /opt/ros/humble/setup.bash
source install/setup.bash

# 1. 先注入低优先级报警（优先级 1~100，越大越优先；触发后立即中断巡逻前往 (6.5, 6.5)）
ros2 topic pub --once -w 2 --keep-alive 0.5 /patrol/incidents patrol_interfaces/msg/Incident \
  '{id: alarm-low-1, priority: 30, target: {header: {frame_id: map}, pose: {position: {x: 6.5, y: 6.5}, orientation: {w: 1.0}}}, ttl_sec: 180.0, handling_sec: 3.0}'

# 2. 前往途中再注入高优先级报警（触发嵌套抢占转去 (3.0, 3.0)，处置完自动补完 alarm-low-1 后恢复巡逻）
ros2 topic pub --once -w 2 --keep-alive 0.5 /patrol/incidents patrol_interfaces/msg/Incident \
  '{id: alarm-high-1, priority: 90, target: {header: {frame_id: map}, pose: {position: {x: 3.0, y: 3.0}, orientation: {w: 1.0}}}, ttl_sec: 180.0, handling_sec: 3.0}'

# 实时观测状态机与任务审计流
ros2 topic echo /patrol/status
ros2 topic echo /patrol/records
```

<details>
<summary>更多仿真启动与控制命令（低负载模式、调试日志、感知节点、暂停/撤销）</summary>

```bash
# 低负载无界面模式（适合虚拟机或服务器）
bash scripts/run.sh rviz:=false

# 调试日志模式
bash scripts/run.sh rviz:=false nav_log_level:=warn mission_log_level:=debug

# 单独启动激光前向异物感知节点（需先 source 环境）
ros2 run patrol_manager obstacle_reporter_node

# 暂停 / 撤销排队报警 / 恢复
ros2 service call /patrol/set_paused std_srvs/srv/SetBool '{data: true}'
ros2 service call /patrol/cancel_pending patrol_interfaces/srv/CancelPending '{id: alarm-low-1}'
ros2 service call /patrol/set_paused std_srvs/srv/SetBool '{data: false}'

# 日常增量编译
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

</details>

## 测试验证与 CI

项目在 GitHub Actions（[.github/workflows/ci.yml](.github/workflows/ci.yml)）中每次推送自动执行完整构建、单测与真实 Nav2 黑盒验收：

- **核心单元测试**：
  - **C++17 核心单测（3 组，126 项断言）**：覆盖状态机抢占/取消屏障/重试/去重（`mission_core`）、路径剩余距离估算（`feedback_path`）与后向安全撤离选点（`retreat_selector`）。
  - **Python 核心单测（2 组，17 项用例）**：覆盖速度安全门禁 4 路看门狗/限幅/非有限数拦截（`patrol_safety`）与真机雷达断流重启/冷却/升级策略（`patrol_hardware`）。
- **真实 Nav2 端到端黑盒验收（15 项用例）**：自动验证启动巡检、嵌套高优抢占、重复报警去重、巡逻恢复、排队撤销与 FIFO 保序、里程计断流触发急停锁存与故障恢复等闭环场景。

```bash
# 1. 运行全部单元测试（C++ + Python）
colcon test --event-handlers console_direct+
colcon test-result --verbose

# 2. 运行真实 Nav2 端到端黑盒验收（需先在终端 1 启动 bash scripts/run.sh rviz:=false）
python3 tools/ros_acceptance.py
```

## 真机实景落地（FishBot + 香橙派 OPI3B）

上层核心节点已完整部署至 **FishBot 二驱底盘 + 香橙派 OPI3B + MiniV1 激光雷达** 真机，跑通宿舍过道 6 点往返巡检与突发异物响应闭环：

1. **硬件抽象与稳定性适配**：`patrol_hardware` 与 `real_hardware.launch.py` 统一收编真机 URDF、里程计转发与时钟对齐（`odom_tf_broadcaster`）、雷达 TCP 桥接及 `/scan` 断流看门狗节点（`lidar_watchdog`）；香橙派端编译可直接 `--packages-ignore patrol_sim` 零仿真依赖上板。
2. **场景化 Launch 分层**：提供建图（`real_slam.launch.py`）、手动点测（`real_nav_manual.launch.py`）、巡检底座（`real_patrol_base.launch.py` + 定制绕障行为树 `config/real/bt_bypass.xml`）与一键发车（`real_patrol.launch.py`，支持 `patrol_mode:=bypass` / `retreat` 切换）。
3. **跨机同步与排错脚本**：通过 `bash scripts/real.sh help` 完成跨机同步、地图拉取与状态排查，完整步骤与踩坑记录见 [真机部署记录](docs/真机部署记录.md)。

## 项目结构与接口参考

```text
ROS2_patrol_robot/
├── src/
│   ├── patrol_interfaces/   # 自定义 ROS2 消息与服务 (Incident / MissionStatus / TaskRecord / CancelPending)
│   ├── patrol_manager/      # 上层 C++17 核心节点 (mission_manager / obstacle_reporter_node) 与 C++ 单测
│   ├── patrol_safety/       # 仿真与真机共用安全门禁 (velocity_guard / guard_logic) 与 pytest 单测
│   ├── patrol_sim/          # 纯仿真包：轻量 2D 仿真底盘 (lightweight_sim) 与 RViz 场景标注 (scene_visualizer)
│   ├── patrol_hardware/     # 纯真机适配包：里程计桥接 (odom_tf_broadcaster) 与雷达看门狗 (lidar_watchdog) 及单测
│   └── patrol_bringup/      # Launch 装配与按 sim/、real/ 物理隔离的 Nav2/SLAM/任务参数、地图、URDF、行为树与 RViz 配置
├── scripts/                 # 环境安装 (setup_ubuntu.sh)、仿真监管启动 (run.sh / run_system.py) 与真机运维 (real.sh)
├── tools/                   # 真实 ROS2 + Nav2 黑盒端到端验收脚本 (ros_acceptance.py)
├── docs/                    # 环境配置、真机部署记录与架构设计文档
└── .github/workflows/ci.yml # ROS2 Humble 自动构建、单测与端到端验收 CI
```

<details>
<summary>展开完整 ROS2 核心接口表（12 项）</summary>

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

</details>

## 相关文档

- [真机部署记录](docs/真机部署记录.md) — FishBot + 香橙派 OPI3B 硬件基线、适配清单、联调流程与排错记录
- [ROS2 环境配置（Humble）](docs/ROS2环境配置humble.md) — Ubuntu 22.04 + ROS2 Humble 基础安装步骤
- [落地路线](docs/落地路线.md) — 阶段里程碑与迭代规划

## License

本项目采用 [Apache License 2.0](LICENSE) 开源协议。
