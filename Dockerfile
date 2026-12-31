# ROS2 Humble 标准化构建与无界面仿真交付镜像
# 构建示例：
#   docker build -t ros2-patrol-robot:humble .
#   docker build --build-arg USE_USTC_MIRROR=true -t ros2-patrol-robot:humble .
FROM ros:humble-ros-base-jammy

ARG DEBIAN_FRONTEND=noninteractive
ARG USE_USTC_MIRROR=false

WORKDIR /ws

RUN if [ "$USE_USTC_MIRROR" = "true" ]; then \
      sed -i 's|http://archive.ubuntu.com/ubuntu|https://mirrors.ustc.edu.cn/ubuntu|g; s|http://security.ubuntu.com/ubuntu|https://mirrors.ustc.edu.cn/ubuntu|g' /etc/apt/sources.list; \
    fi && \
    apt-get update && \
    apt-get install -y --no-install-recommends \
      build-essential \
      curl \
      python3-colcon-common-extensions \
      python3-pytest \
      python3-rosdep \
      ros-humble-diagnostic-msgs \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-robot-state-publisher && \
    rm -rf /var/lib/apt/lists/*

COPY src/ /ws/src/
COPY scripts/ /ws/scripts/
COPY tools/ /ws/tools/
COPY deploy/ /ws/deploy/

RUN chmod +x /ws/deploy/docker-entrypoint.sh /ws/scripts/*.sh /ws/tools/*.py && \
    bash -c 'set -eo pipefail; \
      source /opt/ros/humble/setup.bash; \
      if [ "$USE_USTC_MIRROR" = "true" ]; then \
        sed -i "s|https\?://raw.githubusercontent.com/ros/rosdistro/master|https://mirrors.ustc.edu.cn/rosdistro|g" /etc/ros/rosdep/sources.list.d/20-default.list; \
        export ROSDISTRO_INDEX_URL=https://mirrors.ustc.edu.cn/rosdistro/index-v4.yaml; \
      fi; \
      sed -i -E "/^[[:space:]]*gbpdistro[[:space:]].*fuerte[.]yaml([[:space:]]|$)/s/^/# Disabled for Humble: /" /etc/ros/rosdep/sources.list.d/20-default.list; \
      apt-get update; \
      rosdep update --rosdistro humble; \
      rosdep install --from-paths src --ignore-src --rosdistro humble -r -y; \
      colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON; \
      colcon test --event-handlers console_direct+; \
      colcon test-result --verbose; \
      rm -rf /var/lib/apt/lists/*'

ENTRYPOINT ["/ws/deploy/docker-entrypoint.sh"]
CMD ["bash", "scripts/run.sh", "rviz:=false"]
