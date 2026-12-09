ARG ISAAC_LAB_BASE_IMAGE=nvcr.io/nvidia/isaac-lab:3.0.0
FROM ${ISAAC_LAB_BASE_IMAGE}

USER root

ARG ROS_DISTRO=jazzy

ENV DEBIAN_FRONTEND=noninteractive
ENV ISAACSIM_PATH=/isaac-sim
ENV PROJECT_PATH=/workspace/ToPoDualArm_Isaac
ENV ROS_DISTRO=${ROS_DISTRO}

# 基本ツール・ROS 2 リポジトリ登録用パッケージ
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    gnupg2 \
    lsb-release \
    software-properties-common \
    git \
    vim \
    tmux \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 Jazzy インストール
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo ${UBUNTU_CODENAME}) main" \
      > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRO}-ros-base \
    ros-${ROS_DISTRO}-rmw-fastrtps-cpp \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    ros-${ROS_DISTRO}-joint-state-publisher \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-tf2-ros \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# シェル設定
RUN cat <<'EOF' >> /root/.bashrc
alias isaac_python='/opt/isaaclab-venv/bin/python'
if [ -x /workspace/isaaclab/isaaclab.sh ]; then
    alias isaaclab='/workspace/isaaclab/isaaclab.sh'
fi

# Isaac Sim 内蔵の ROS 2 Bridge 用ライブラリパス
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+${LD_LIBRARY_PATH}:}/isaac-sim/exts/isaacsim.ros2.core/${ROS_DISTRO}/lib"

# システム側の ros2 CLI を使うターミナル用（内蔵ライブラリパスを外してから source）
use_ros2() {
    export LD_LIBRARY_PATH=$(echo "${LD_LIBRARY_PATH}" | tr ':' '\n' | grep -v "/isaac-sim/exts/isaacsim.ros2.core" | paste -sd ':' -)
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    echo "[ROS 2] sourced /opt/ros/${ROS_DISTRO}/setup.bash (DOMAIN_ID=${ROS_DOMAIN_ID}, RMW=${RMW_IMPLEMENTATION})"
}
EOF

# Isaac Sim 起動スクリプトをどこからでも呼べるようにリンク作成
RUN ln -sf /isaac-sim/runapp.sh /usr/local/bin/runapp.sh \
    && ln -sf /isaac-sim/runheadless.sh /usr/local/bin/runheadless.sh \
    && ln -sf /isaac-sim/runapp.sh /usr/local/bin/isaac-sim \
    && ln -sf /isaac-sim/runheadless.sh /usr/local/bin/isaac-sim-headless

COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

WORKDIR ${PROJECT_PATH}
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["sleep", "infinity"]

