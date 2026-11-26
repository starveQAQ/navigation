#!/usr/bin/env bash
# ============================================================================
# 一键保存 SLAM 建图结果
#
# 用法：
#   bash scripts/save_map.sh                # 保存为 maps/slam_map_<时间戳>
#   bash scripts/save_map.sh my_map         # 保存为 maps/my_map
#
# 注意：必须在"建图模式"运行中执行（slam_toolbox 正在发 /map）。
# ============================================================================
set -e

source /opt/ros/humble/setup.bash 2>/dev/null || true
WS_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MAP_DIR="$WS_ROOT/src/nav_bot_bringup/maps"
mkdir -p "$MAP_DIR"

NAME="${1:-slam_map_$(date +%Y%m%d_%H%M%S)}"
OUT="$MAP_DIR/$NAME"

echo "=============================================================="
echo " 保存地图 -> $OUT.pgm / .yaml"
echo "=============================================================="
echo "提示：如果提示没有 /map 话题，请确认建图模式正在运行："
echo "      ros2 launch nav_bot_bringup bringup.launch.py mode:=mapping"
echo

ros2 run nav2_map_server map_saver_cli -f "$OUT"

if [ -f "$OUT.pgm" ] && [ -f "$OUT.yaml" ]; then
  echo
  echo "保存成功："
  ls -lh "$OUT.pgm" "$OUT.yaml"
  echo
  echo "用这张地图导航："
  echo "  ros2 launch nav_bot_bringup bringup.launch.py map:=$OUT.yaml"
else
  echo "保存失败，请检查 /map 话题：ros2 topic list | grep map"
  exit 1
fi
