#!/usr/bin/env bash
# 将各检测工程中「包名唯一」的 subscriber + 仅一份 carpet_detect_msgs
# 链入本工作空间 src/，供设备端一次 catkin_make install。
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "${SCRIPT_DIR}/.." && pwd)
SRC="${SCRIPT_DIR}/src"

rm -rf "${SRC}"
mkdir -p "${SRC}"

# catkin 顶层
if [ ! -f "${SRC}/CMakeLists.txt" ]; then
  if [ -f /opt/ros/noetic/share/catkin/cmake/toplevel.cmake ]; then
    ln -s /opt/ros/noetic/share/catkin/cmake/toplevel.cmake "${SRC}/CMakeLists.txt"
  else
    echo "WARN: toplevel.cmake not found; copy one from a normal catkin src/" >&2
  fi
fi

link_pkg() {
  local src_path="$1"
  local name
  name=$(basename "$src_path")
  if [ ! -d "$src_path" ]; then
    echo "SKIP missing: $src_path" >&2
    return 0
  fi
  ln -sfn "$src_path" "${SRC}/${name}"
  echo "link ${name}"
}

# 1) 消息包：全局只保留一份标准结果消息（控制侧类型稳定）
link_pkg "${ROOT}/CarpetSegmentProject/src/carpet_detect_msgs"
link_pkg "${ROOT}/WireSegmentProject/src/wire_detect_msgs"
# Tracker 额外字段 track_id，单独保留
link_pkg "${ROOT}/WireSegmentTrackerProject/src/wire_tracker_detect_msgs"

# 2) 各任务 subscriber（包名已唯一）
link_pkg "${ROOT}/CarpetSegmentProject/src/carpet_detect_subscriber"
link_pkg "${ROOT}/WireSegmentProject/src/wire_detect_subscriber"
link_pkg "${ROOT}/LiquidSegmentProject/src/liquid_detect_subscriber"
link_pkg "${ROOT}/BaseSegmentProject/src/base_segment_detect_subscriber"
link_pkg "${ROOT}/GlassobstacleSegmentProject/src/glassobstacle_detect_subscriber"
link_pkg "${ROOT}/StandbaseSegmentProject/src/standbase_detect_subscriber"
link_pkg "${ROOT}/RobotAiSegmentProject/src/robotai_detect_subscriber"
link_pkg "${ROOT}/WireSegmentTrackerProject/src/wire_tracker_detect_subscriber"
link_pkg "${ROOT}/HandDetectProject/src/hand_detect_subscriber"
link_pkg "${ROOT}/CarpetDetectProject/src/carpet_bbox_detect_subscriber"
link_pkg "${ROOT}/DetectModelCollectSampleProject/src/sample_collect_detect_subscriber"

echo
echo "Unified src ready: ${SRC}"
echo "Build example:"
echo "  cd ${SCRIPT_DIR}"
echo "  source /opt/ros/noetic/setup.bash"
echo "  catkin_make install"
echo
echo "Note: do NOT also copy each project's local carpet_detect_msgs into this src/"
echo "      (duplicates would break catkin). This script already links one copy."
