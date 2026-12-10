#!/usr/bin/env bash
# 将各检测工程「各自独立」的 *_msgs + *_subscriber 链入统一工作空间，
# 仿照 CarpetSegmentProject / WireSegmentProject：每项目自带消息包与节点包，包名互不冲突。
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "${SCRIPT_DIR}/.." && pwd)
SRC="${SCRIPT_DIR}/src"

rm -rf "${SRC}"
mkdir -p "${SRC}"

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

# Carpet / Wire（参考形态，勿改其源码结构）
link_pkg "${ROOT}/CarpetSegmentProject/src/carpet_detect_msgs"
link_pkg "${ROOT}/CarpetSegmentProject/src/carpet_detect_subscriber"
link_pkg "${ROOT}/WireSegmentProject/src/wire_detect_msgs"
link_pkg "${ROOT}/WireSegmentProject/src/wire_detect_subscriber"

# 其它任务：各自独立 msgs + subscriber
link_pkg "${ROOT}/BaseSegmentProject/src/base_segment_detect_msgs"
link_pkg "${ROOT}/BaseSegmentProject/src/base_segment_detect_subscriber"
link_pkg "${ROOT}/LiquidSegmentProject/src/liquid_detect_msgs"
link_pkg "${ROOT}/LiquidSegmentProject/src/liquid_detect_subscriber"
link_pkg "${ROOT}/GlassobstacleSegmentProject/src/glassobstacle_detect_msgs"
link_pkg "${ROOT}/GlassobstacleSegmentProject/src/glassobstacle_detect_subscriber"
link_pkg "${ROOT}/StandbaseSegmentProject/src/standbase_detect_msgs"
link_pkg "${ROOT}/StandbaseSegmentProject/src/standbase_detect_subscriber"
link_pkg "${ROOT}/RobotAiSegmentProject/src/robotai_detect_msgs"
link_pkg "${ROOT}/RobotAiSegmentProject/src/robotai_detect_subscriber"
link_pkg "${ROOT}/WireSegmentTrackerProject/src/wire_tracker_detect_msgs"
link_pkg "${ROOT}/WireSegmentTrackerProject/src/wire_tracker_detect_subscriber"
link_pkg "${ROOT}/HandDetectProject/src/hand_detect_msgs"
link_pkg "${ROOT}/HandDetectProject/src/hand_detect_subscriber"
link_pkg "${ROOT}/CarpetDetectProject/src/carpet_bbox_detect_msgs"
link_pkg "${ROOT}/CarpetDetectProject/src/carpet_bbox_detect_subscriber"
link_pkg "${ROOT}/DetectModelCollectSampleProject/src/sample_collect_detect_msgs"
link_pkg "${ROOT}/DetectModelCollectSampleProject/src/sample_collect_detect_subscriber"

echo
echo "Unified src ready: ${SRC}"
echo "Build example:"
echo "  cd ${SCRIPT_DIR}"
echo "  source /opt/ros/noetic/setup.bash"
echo "  catkin_make install"
echo
echo "Each project keeps its own *_detect_msgs / *_detect_subscriber (no shared msg package name)."
