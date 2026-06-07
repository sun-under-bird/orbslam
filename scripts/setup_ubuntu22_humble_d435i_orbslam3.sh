#!/usr/bin/env bash
set -euo pipefail

# 该脚本面向 Ubuntu 22.04 + ROS2 Humble 虚拟机。
# 用法：在仓库根目录运行 bash scripts/setup_ubuntu22_humble_d435i_orbslam3.sh

ORB_SLAM3_ROOT_DIR="${ORB_SLAM3_ROOT_DIR:-$HOME/ORB_SLAM3}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# 安装 ROS2、RealSense、ORB-SLAM3 wrapper 需要的基础依赖。
install_apt_dependencies() {
  sudo apt update
  sudo apt install -y \
    build-essential \
    cmake \
    git \
    libboost-all-dev \
    libeigen3-dev \
    libglew-dev \
    libgl1-mesa-dev \
    libgtk2.0-dev \
    libopencv-dev \
    libssl-dev \
    pkg-config \
    python3-colcon-common-extensions \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-message-filters \
    ros-humble-realsense2-camera \
    ros-humble-rviz2 \
    ros-humble-sensor-msgs \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-ros
}

# ORB-SLAM3 依赖 Pangolin 显示和矩阵工具；Ubuntu 包不可用时从源码安装 v0.6。
install_pangolin_if_needed() {
  if pkg-config --exists pangolin || ldconfig -p | grep -q libpangolin; then
    echo "Pangolin 已存在，跳过安装。"
    return
  fi

  local pangolin_dir="$HOME/Pangolin"
  if [ ! -d "$pangolin_dir/.git" ]; then
    git clone --branch v0.6 --depth 1 https://github.com/stevenlovegrove/Pangolin.git "$pangolin_dir"
  fi

  cmake -S "$pangolin_dir" -B "$pangolin_dir/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$pangolin_dir/build" --parallel "$(nproc)"
  sudo cmake --install "$pangolin_dir/build"
  sudo ldconfig
}

# 拉取并编译 ORB-SLAM3；build.sh 会同时解压 ORB 词袋文件。
build_orbslam3_if_needed() {
  if [ ! -d "$ORB_SLAM3_ROOT_DIR/.git" ]; then
    git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$ORB_SLAM3_ROOT_DIR"
  fi

  cmake --version
  pushd "$ORB_SLAM3_ROOT_DIR" >/dev/null
  chmod +x build.sh
  ./build.sh
  popd >/dev/null
}

# 编译当前 ROS2 工作区；本包通过 ORB_SLAM3_ROOT_DIR 找到 ORB-SLAM3 的库和头文件。
build_ros2_workspace() {
  source /opt/ros/humble/setup.bash
  export ORB_SLAM3_ROOT_DIR
  cd "$REPO_ROOT"
  colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
}

install_apt_dependencies
install_pangolin_if_needed
build_orbslam3_if_needed
build_ros2_workspace

cat <<EOF

安装和编译流程已结束。

后续每个新终端请执行：
  source /opt/ros/humble/setup.bash
  source "$REPO_ROOT/install/setup.bash"
  export ORB_SLAM3_ROOT_DIR="$ORB_SLAM3_ROOT_DIR"

如果你在虚拟机中看不到 D435i，请先检查 USB 3.0 直通和权限：
  rs-enumerate-devices
  ros2 launch d435i_orbslam3 d435i_camera.launch.py
EOF
