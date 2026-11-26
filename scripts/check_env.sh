#!/usr/bin/env bash
# ============================================================================
# 环境自检脚本：编译前后都可以跑，逐项告诉你还缺什么
#
# 用法：
#   source /opt/ros/humble/setup.bash
#   bash scripts/check_env.sh
# ============================================================================

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
ok()   { echo -e "  ${GREEN}[OK]${NC}   $1"; }
bad()  { echo -e "  ${RED}[缺失]${NC} $1"; FAIL=$((FAIL+1)); }
warn() { echo -e "  ${YELLOW}[注意]${NC} $1"; }

FAIL=0
echo "=============================================================="
echo " nav_bot 环境自检"
echo "=============================================================="

# ---------- 1. 操作系统 ----------
echo
echo "[1] 操作系统"
if [ -f /etc/os-release ]; then
  . /etc/os-release
  echo "  发行版: $PRETTY_NAME"
  [ "$VERSION_ID" = "22.04" ] && ok "Ubuntu 22.04" || warn "推荐 Ubuntu 22.04（当前 $VERSION_ID）"
else
  warn "无法识别系统版本"
fi

# ---------- 2. ROS 2 ----------
echo
echo "[2] ROS 2"
if [ -n "$ROS_DISTRO" ]; then
  ok "ROS_DISTRO=$ROS_DISTRO"
else
  bad "未 source ROS 环境，请执行: source /opt/ros/humble/setup.bash"
fi
command -v ros2 >/dev/null && ok "ros2 命令可用" || bad "找不到 ros2 命令"
command -v colcon >/dev/null && ok "colcon 可用" || bad "缺少 colcon（sudo apt install python3-colcon-common-extensions）"

# ---------- 3. 仿真器 ----------
echo
echo "[3] Gazebo Classic"
command -v gazebo >/dev/null && ok "gazebo 可用 ($(gazebo --version 2>/dev/null | head -1))" \
  || bad "缺少 gazebo（sudo apt install gazebo）"
command -v gzserver >/dev/null && ok "gzserver 可用" || bad "缺少 gzserver"

# ---------- 4. 关键 ROS 包 ----------
echo
echo "[4] 关键 ROS 2 包"
for pkg in nav2_bringup nav2_bt_navigator nav2_controller nav2_planner \
           nav2_amcl nav2_map_server slam_toolbox xacro robot_state_publisher \
           gazebo_ros gazebo_plugins rviz2 teleop_twist_keyboard tf2_tools; do
  if ros2 pkg list 2>/dev/null | grep -qx "$pkg"; then
    ok "$pkg"
  else
    bad "$pkg"
  fi
done

# ---------- 5. 工作空间 ----------
echo
echo "[5] 工作空间"
WS_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
if [ -d "$WS_ROOT/install" ]; then
  ok "已编译（找到 $WS_ROOT/install）"
  if ros2 pkg list 2>/dev/null | grep -q nav_bot_bringup; then
    ok "nav_bot_bringup 已注册到 ROS 环境"
  else
    warn "找不到 nav_bot 包，请先: source $WS_ROOT/install/setup.bash"
  fi
else
  bad "尚未编译，请执行: cd $WS_ROOT && colcon build --symlink-install"
fi
for f in urdf/robot.urdf.xacro worlds/nav_demo.world \
         config/nav2_params.yaml behavior_trees/navigate_to_pose_custom.xml; do
  [ -f "$WS_ROOT/src"/nav_bot_*/"$f" ] && ok "存在 $f" || warn "没找到 $f（请确认仓库完整）"
done

# ---------- 6. 项目文件完整性 ----------
echo
echo "[6] 项目文件"
for p in src/nav_bot_description/package.xml \
         src/nav_bot_gazebo/package.xml \
         src/nav_bot_bringup/package.xml \
         src/nav_bot_patrol/package.xml \
         src/nav_bot_bringup/maps/nav_demo_map.yaml \
         src/nav_bot_bringup/rviz/nav2_view.rviz \
         README.md; do
  [ -e "$WS_ROOT/$p" ] && ok "$p" || bad "$p"
done

# ---------- 7. 虚拟机提示 ----------
echo
echo "[7] 运行环境提示"
if [ -n "$WSL_DISTRO_NAME" ]; then
  warn "当前在 WSL 中：Gazebo GUI 需要 WSLg（Win11）或额外 X server；建议 gui:=false"
fi
if systemd-detect-virt >/dev/null 2>&1 && [ "$(systemd-detect-virt)" != "none" ]; then
  warn "当前在虚拟机中（$(systemd-detect-virt)）：3D 渲染可能很慢，建议 gui:=false"
fi
if [ -d /dev/shm ] && [ "$(ls /dev/shm | grep -c fastrtps)" -gt 20 ]; then
  warn "检测到较多 /dev/shm/fastrtps_* 残留，如遇通信问题可清理：
         sudo rm -rf /dev/shm/fastrtps_* /dev/shm/sem.fastrtps*"
fi

echo
echo "=============================================================="
if [ "$FAIL" -eq 0 ]; then
  echo -e " 全部关键项通过 ${GREEN}✔${NC}"
else
  echo -e " 有 ${RED}$FAIL${NC} 项缺失，请按上面提示安装"
fi
echo "=============================================================="
exit 0
