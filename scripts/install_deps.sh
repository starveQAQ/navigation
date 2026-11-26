#!/usr/bin/env bash
# ============================================================================
# 一键安装本项目依赖（Ubuntu 22.04 + ROS 2 Humble 已安装的前提下）
#
# 用法：
#   bash scripts/install_deps.sh
#
# 说明：
#   - 只安装"本项目额外需要"的包，ROS 2 Humble 本体请参考 docs/01_环境搭建.md
#   - 会用到 apt，需要 sudo 权限
# ============================================================================
set -e

echo "=============================================================="
echo " nav_bot 依赖安装"
echo "=============================================================="

# ---------- 0. 环境检查 ----------
if [ -f /etc/os-release ]; then
  . /etc/os-release
  echo "[信息] 当前系统: $PRETTY_NAME"
  if [ "$VERSION_ID" != "22.04" ]; then
    echo "[警告] 本项目在 Ubuntu 22.04 + ROS 2 Humble 上验证；"
    echo "       24.04 的 ROS 2 Jazzy 配套新版 Gazebo，Gazebo Classic 插件用法不同。"
  fi
else
  echo "[警告] 未识别系统版本"
fi

if [ "$ROS_DISTRO" != "humble" ]; then
  echo "[警告] 当前 ROS_DISTRO=${ROS_DISTRO:-未设置}，本项目按 humble 编写。"
fi

# ---------- 1. 安装依赖 ----------
echo
echo "[步骤1] apt update"
sudo apt update

echo
echo "[步骤2] 安装 Gazebo Classic + Nav2 + SLAM + 工具"
sudo apt install -y \
  gazebo \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-rviz2 \
  ros-humble-teleop-twist-keyboard \
  ros-humble-tf2-tools \
  ros-humble-rqt-graph \
  ros-humble-rqt-common-plugins \
  python3-colcon-common-extensions

echo
echo "[可选] 无显示器/虚拟机截图需要的工具（不需要可忽略失败）"
sudo apt install -y xvfb imagemagick poppler-utils || true

echo
echo "=============================================================="
echo " 安装完成。下一步："
echo "   cd $(cd "$(dirname "$0")/.." && pwd)"
echo "   colcon build --symlink-install"
echo "   source install/setup.bash"
echo "   ros2 launch nav_bot_bringup bringup.launch.py"
echo "=============================================================="
