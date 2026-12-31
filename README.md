# ROS2 移动机器人自主巡检与事件响应系统

[![CI](https://github.com/vnccer/ROS2_patrol_robot/actions/workflows/ci.yml/badge.svg)](https://github.com/vnccer/ROS2_patrol_robot/actions/workflows/ci.yml)
![Platform](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?logo=ros&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
[![License](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

基于 **ROS2 Humble + C++17 + Nav2** 构建的自主巡检与突发事件抢占调度系统，完整跑通 **「C++17 核心调度 → 激光感知闭环 → 运动安全门禁 → 轻量仿真与 CI 验收 → FishBot + 香橙派真机落地」** 工程闭环。

## 效果演示

### 1. 轻量仿真：多点巡逻 · 嵌套高优抢占 · 断点续巡
> 四角巡逻途中先注入低优报警（`P30`），在途再注入高优报警（`P90`）触发 **0.10 s 取消屏障** 嵌套抢占（`P30` 入队等待）；处置完成后自动出队恢复 `P30`，全部清空后回到断点 `WP4` 续巡。

<p align="center">
  <img src="docs/media/sim_demo.gif" alt="轻量仿真：多点巡逻与嵌套抢占" width="760" />
</p>

### 2. 真机 `bypass` 模式：激光告警 → 后退 0.30 m → 重规划绕障
> FishBot 宿舍过道巡检遇突发纸箱阻塞：`obstacle_reporter_node` 检测到前方 `0.25 m` 障碍仅终端告警、不打断巡检，定制行为树 `bt_bypass.xml` 优先平稳后退 `0.30 m` 并由 Nav2 重新规划绕过障碍（左：实拍，右：同步 RViz2）。

<p align="center">
  <img src="docs/media/real_bypass.gif" alt="真机 bypass 模式：后退绕障实拍与同步 RViz2" width="760" />
</p>

### 3. 真机 `retreat` 模式：激光感知 → 0.15 s 抢占 → 动态后向安全撤离
> 遇障触发 `retreat` 高优抢占（`0.15 s` 取消巡逻），结合 TF 朝向动态选定**车后方**安全点 `(2.80, -0.44)` 掉头撤离，抵达停留确认后自动恢复巡检（左：实拍，右：同步 RViz2）。

<p align="center">
  <img src="docs/media/real_retreat.gif" alt="真机 retreat 模式：安全撤离实拍与同步 RViz2" width="760" />
</p>

## 核心工程亮点

- **解耦的 C++17 任务调度内核与异步审计日志（`mission.hpp` + `async_audit_logger.hpp`）**：纯 C++ 状态机与 ROS2 通信层解耦，支持多点循环巡逻、优先级抢占（1~100，同级 FIFO）、嵌套抢占与巡逻断点恢复；通过**显式取消屏障**与**递增 `token`** 消除异步 Action 切换竞态，具备活跃受保护的有界 FIFO ID 去重淘汰、队列 TTL、撤销、有限重试，以及独立后台线程有界队列**异步轮转审计落盘**（防 SD 卡 I/O 阻塞 20 Hz 心跳与爆盘）。
- **激光异物感知与双策略响应（`obstacle_reporter_node` + `retreat_selector.hpp`）**：基于 `SensorDataQoS` 订阅 `/scan`，经盲区过滤、多光束命中确认、连续帧防抖与冷却控制后，支持 **`bypass`（报警并由 Nav2 后退绕障）** 与 **`retreat`（结合 TF 与后向激光净空动态选点抢占撤离）** 两种模式，参数全部外置免重编。
- **集中式运动安全看门狗（`velocity_guard`）**：基于 C++17 实现且核心策略（`guard_policy.hpp`）与 ROS2 解耦，独占 `/cmd_vel` 出口，持续校验运动许可、速度指令、里程计与激光雷达 4 路数据新鲜度（0.5 s 超时）；任一异常立即归零停车并执行速度限幅，防“幽灵速度”与传感器断流失控。
- **仿真到真机零代码改写（Sim-to-Real）**：基于标准 ROS2 接口分层解耦；默认以自研轻量 2D 差速/激光仿真驱动真实 Nav2，迁移至 **FishBot + 香橙派 OPI3B + 激光雷达** 真机时仅替换底层驱动、AMCL/SLAM 与 URDF，上层业务与安全节点零重写。
- **全链路自动化验证、长稳压测与标准交付**：覆盖 6 组 C++17 核心单元测试（312 项断言）、CI 并行 **ASan / LSan / UBSan** 内存安全门禁、15 项真实 Nav2 黑盒端到端验收、30 分钟连续混合长稳压测，以及 **ROS2 标准 `/diagnostics` 健康总线**、香橙派 **`systemd` 无人值守托管**与 **`Dockerfile` 容器交付**。

## 系统架构

<p align="center">
  <img src="docs/media/architecture_readme.png" alt="ROS2 自主巡检与事件响应系统核心架构图" width="860" />
</p>

> 完整接口全景图与逐模块速查见 [架构速查](docs/架构速查.md)。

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

## 测试验证、CI 与 30 分钟长稳压测

项目在 GitHub Actions（[.github/workflows/ci.yml](.github/workflows/ci.yml)）中每次推送自动并行执行 **C++17 ASan/LSan/UBSan 门禁** 与 **ROS2 Humble 完整构建、单测及真实 Nav2 黑盒验收**：

- **核心单元测试 + Sanitizer 内存安全门禁**：
  - **C++17 核心单测（6 组，312 项断言）**：覆盖状态机抢占/取消屏障/重试/有界 FIFO 去重（`mission_core`，78）、路径剩余距离估算（`feedback_path`，41）、后向安全撤离选点（`retreat_selector`，24）、多线程异步轮转审计日志（`async_audit_logger`，54）、系统与宿主健康诊断（`system_diagnostics`，24）与速度安全门禁 4 路看门狗/限幅/非有限数拦截（`guard_policy`，91）；全部通过 **`-Werror -fsanitize=address,undefined`**（含 LeakSanitizer）零报错检测。
  - **Python 核心单测（1 组，5 项用例）**：覆盖真机雷达断流重启/冷却/升级策略（`patrol_hardware`）。
- **真实 Nav2 端到端黑盒验收（15 项用例）**：自动验证启动巡检、嵌套高优抢占、重复报警去重、巡逻恢复、排队撤销与 FIFO 保序、里程计断流触发急停锁存与故障恢复等闭环场景。
- **30 分钟混合长稳压测实测摘要**（完整数据与采样方法见 [长稳压测报告](docs/长稳压测报告.md)）：连续运行 `1800.4 s`（混合 4 点巡逻 + 36 次直接抢占 + 12 次嵌套抢占 + 9 轮 12 警突发洪峰去重撤销 + 7 轮 `/odom` & `/scan` 断流故障注入与恢复），全程 **0 崩溃、0 重启、0 失败任务、657 行异步 CSV 零残缺**：

| 维度 | 关键实测指标 |
|---|---|
| `mission_manager`（C++17 + 异步日志线程） | RSS `29.41 → 29.77 MB`（稳态净变化 **`+0.12 MB`**），CPU 均值 `1.50%`，FD 恒定 `20` |
| `velocity_guard`（C++17 安全门控） | RSS `26.96 → 26.99 MB`（稳态净变化 **`+0.03 MB`**），CPU 均值 `1.42%`，FD 恒定 `19` |
| `/cmd_vel` 20 Hz 稳态输出（36,008 帧） | 实测 **`20.00 Hz`**，周期 `P50 = 50.00 ms` / **`P99 = 50.34 ms`**，超时 >100 ms 次数 **`0`** |
| 抢占与故障恢复延迟 | 直接抢占 `P50 = 99.35 ms` / `P99 = 199.18 ms`；嵌套抢占 `P99 = 99.23 ms`；`/odom` 恢复 MTTR `P50 = 28.57 ms` |

```bash
# 1. 运行全部单元测试（C++ + Python）
colcon test --event-handlers console_direct+
colcon test-result --verbose

# 2. 运行全部 6 组纯 C++17 核心单测的 ASan + LSan + UBSan 检测
bash scripts/run_sanitizers.sh

# 3. 运行真实 Nav2 端到端黑盒验收（需先在终端 1 启动 bash scripts/run.sh rviz:=false）
python3 tools/ros_acceptance.py

# 4. 运行 30 分钟长稳压测并生成报告（需先启动 bash scripts/run.sh rviz:=false）
python3 tools/soak_benchmark.py --duration-sec 1800 --output-md docs/长稳压测报告.md
```

## 真机实景落地（FishBot + 香橙派 OPI3B）

上层核心节点已完整部署至 **FishBot 二驱底盘 + 香橙派 OPI3B + MiniV1 激光雷达** 真机，跑通宿舍过道 6 点往返巡检与突发异物响应闭环：

1. **硬件抽象与稳定性适配**：`patrol_hardware` 与 `real_hardware.launch.py` 统一收编真机 URDF、里程计转发与时钟对齐（`odom_tf_broadcaster`）、雷达 TCP 桥接及 `/scan` 断流看门狗节点（`lidar_watchdog`）；香橙派端编译可直接 `--packages-ignore patrol_sim` 零仿真依赖上板。
2. **场景化 Launch 分层**：提供建图（`real_slam.launch.py`）、手动点测（`real_nav_manual.launch.py`）、巡检底座（`real_patrol_base.launch.py` + 定制绕障行为树 `config/real/bt_bypass.xml`）与一键发车（`real_patrol.launch.py`，支持 `patrol_mode:=bypass` / `retreat` 切换）。
3. **跨机同步、板端无人值守与可观测性**：通过 `bash scripts/real.sh help` 完成跨机同步与排错；提供 **`deploy/systemd/`** 板端开机自启与 `journald` 托管模板、根目录 **`Dockerfile`** 标准容器镜像，以及 1 Hz 标准 **`/diagnostics`**（`DiagnosticArray`）健康聚合总线（对接 `rqt_robot_monitor`），详见 [标准交付与可观测性指南](deploy/README.md) 与 [真机部署记录](docs/真机部署记录.md)。

## 项目结构与接口参考

```text
ROS2_patrol_robot/
├── src/
│   ├── patrol_interfaces/   # 自定义 ROS2 消息与服务 (Incident / MissionStatus / TaskRecord / CancelPending)
│   ├── patrol_manager/      # 上层 C++17 核心节点 (mission_manager / obstacle_reporter_node) 与 C++ 单测
│   ├── patrol_safety/       # 仿真与真机共用 C++17 安全门禁 (velocity_guard / guard_policy.hpp) 与 C++ 单测
│   ├── patrol_sim/          # 纯仿真包：轻量 2D 仿真底盘 (lightweight_sim) 与 RViz 场景标注 (scene_visualizer)
│   ├── patrol_hardware/     # 纯真机适配包：里程计桥接 (odom_tf_broadcaster) 与雷达看门狗 (lidar_watchdog) 及单测
│   └── patrol_bringup/      # Launch 装配与按 sim/、real/ 物理隔离的 Nav2/SLAM/任务参数、地图、URDF、行为树与 RViz 配置
├── deploy/                  # 板端 systemd 无人值守服务模板/安装脚本与标准交付运维指南
├── Dockerfile               # ROS2 Humble 标准化构建、单测与无界面仿真交付镜像
├── scripts/                 # 环境安装 (setup_ubuntu.sh)、ASan/UBSan 检测 (run_sanitizers.sh)、仿真监管启动 (run.sh / run_system.py) 与真机运维 (real.sh)
├── tools/                   # 真实 ROS2 + Nav2 黑盒验收 (ros_acceptance.py) 与 30 分钟长稳压测脚本 (soak_benchmark.py)
├── docs/                    # 环境配置、真机部署记录、架构设计文档与长稳压测报告
└── .github/workflows/ci.yml # C++17 ASan/UBSan 与 ROS2 Humble 自动构建、单测及端到端验收 CI
```

<details>
<summary>展开完整 ROS2 核心接口表（12 项）</summary>

| 类型 | 名称 | 说明 |
|---|---|---|
| Topic (`patrol_interfaces/msg/Incident`) | `/patrol/incidents` | 注入报警事件（`map` 坐标系、归一化四元数，ID 不得以 `patrol/` 开头） |
| Topic (`patrol_interfaces/msg/MissionStatus`) | `/patrol/status` | 发布任务状态、当前任务 ID/优先级、队列长度、完成计数与故障 |
| Topic (`patrol_interfaces/msg/TaskRecord`) | `/patrol/records` | 发布任务审计事件（同时写入 `~/.ros/patrol_runs/<run>/records.csv`） |
| Topic (`diagnostic_msgs/msg/DiagnosticArray`) | `/diagnostics` | 1 Hz 聚合上报状态机、审计日志、Nav2/里程计与主机 RSS/内存/磁盘/温度健康（兼容 `rqt_robot_monitor`） |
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

- [标准交付与可观测性指南](deploy/README.md) — `/diagnostics` 健康总线、香橙派 `systemd` 无人值守部署与 `Dockerfile` 容器交付
- [长稳压测报告](docs/长稳压测报告.md) — 30 分钟真实 Nav2 混合长稳压测实测数据（RSS/CPU/FD、P99 延迟、MTTR 与 CSV 完整性）
- [真机部署记录](docs/真机部署记录.md) — FishBot + 香橙派 OPI3B 硬件基线、适配清单、联调流程与排错记录
- [ROS2 环境配置（Humble）](docs/ROS2环境配置humble.md) — Ubuntu 22.04 + ROS2 Humble 基础安装步骤
- [落地路线](docs/落地路线.md) — 阶段里程碑与迭代规划

## License

本项目采用 [Apache License 2.0](LICENSE) 开源协议。
