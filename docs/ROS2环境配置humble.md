# ROS2 环境配置（Ubuntu 22.04 + Humble）

> 适用于在全新 **Ubuntu 22.04 LTS（Jammy）** 主机或 VMware 虚拟机中从零安装 ROS2 Humble（清华镜像源）。若希望免配置直接复现仿真与验收，可使用根目录 [Dockerfile](../Dockerfile)（说明见 [标准交付指南](../deploy/README.md)）。

---

## 1. 虚拟机前置配置（仅 VMware 桌面环境）

1. **镜像与资源基线**：建议使用 [Ubuntu 22.04 LTS (Jammy Jellyfish)](https://releases.ubuntu.com/22.04/)；运行 Nav2 + RViz2 仿真建议分配 **`>= 2~4` 核 CPU 与 `4~8 GB` 内存**。
2. **安装 VMware Tools（剪贴板与自适应分辨率）**：
   ```bash
   sudo apt update && sudo apt upgrade -y
   sudo apt install -y open-vm-tools open-vm-tools-desktop
   sudo systemctl enable --now open-vm-tools.service
   ```
3. **可选：虚拟机键盘输入延迟排查**：若遇到按键连击或输入延迟，可在虚拟机对应 `.vmx` 配置文件中追加：
   ```text
   keyboard.vusb.enable = "TRUE"
   ```
4. **可选：终端临时代理开关**（如需通过宿主机代理访问外网，按需写入 `~/.bashrc`）：
   ```bash
   proxyon() {
       export http_proxy=http://127.0.0.1:7890
       export https_proxy=http://127.0.0.1:7890
       export HTTP_PROXY="$http_proxy"
       export HTTPS_PROXY="$https_proxy"
       echo "Proxy ON"
   }
   proxyoff() {
       unset http_proxy https_proxy HTTP_PROXY HTTPS_PROXY
       echo "Proxy OFF"
   }
   ```

---

## 2. Ubuntu 22.04 换源与 ROS2 Humble 安装（清华镜像）

```bash
# 1. 安装基础工具并启用 universe 源
sudo apt update
sudo apt install -y curl gnupg software-properties-common
sudo add-apt-repository -y universe

# 2. 下载 ROS2 仓库签名公钥（直连清华源，无需代理）
sudo curl -fsSL https://mirrors.tuna.tsinghua.edu.cn/rosdistro/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

# 3. 添加清华 ROS2 镜像源
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list

# 4. 备份并切换 Ubuntu 软件源至清华镜像（保留官方安全更新源）
sudo cp -n /etc/apt/sources.list /etc/apt/sources.list.bak
sudo sed -i -E 's|https?://([a-zA-Z0-9.-]+\.)?archive\.ubuntu\.com/ubuntu/?|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|g' /etc/apt/sources.list

# 5. 更新软件索引并升级系统基础包
sudo apt update
sudo apt upgrade -y

# 6. 安装 ROS2 Humble 桌面版、开发工具与基础示例包
sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-turtlesim

# 7. 加载 ROS2 环境并写入 ~/.bashrc（避免重复追加）
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"  # 应输出 humble
grep -qxF 'source /opt/ros/humble/setup.bash' ~/.bashrc \
  || echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
```

---

## 3. 通信验证与接入本项目

1. **验证 ROS2 基础通信**（开两个终端分别运行，看到 `Publishing` 与 `I heard` 后按 `Ctrl+C` 退出）：
   ```bash
   # 终端 1
   source /opt/ros/humble/setup.bash
   ros2 run demo_nodes_cpp talker

   # 终端 2
   source /opt/ros/humble/setup.bash
   ros2 run demo_nodes_cpp listener
   ```
2. **一键编译并验证本项目**（回到仓库根目录执行）：
   ```bash
   bash scripts/setup_ubuntu.sh --rosdep-mirror
   bash scripts/run.sh
   ```

> 参考：[清华 ROS2 镜像配置](https://mirrors.tuna.tsinghua.edu.cn/help/ros2/) · [清华 Ubuntu 镜像配置](https://mirrors.tuna.tsinghua.edu.cn/help/ubuntu/) · [ROS2 Humble 官方安装文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
