#!/usr/bin/env bash
# 将 EMdoor 侧 Project_Release_Folder 的「源码」同步到本目录（develop_program）。
# 可选：把 install/rk3588_linux_aarch64 里编译好的「接口」.so 同步到
#   1) 本目录 (develop_program/.../Project_Release_Folder)
#   2) EMdoor/.../Project_Release_Folder
# 对应项目的 subscriber/lib/ 下（默认只拷接口库，不覆盖 librga/librknnrt）。
#
# 用法:
#   ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh                              # 干跑源码同步
#   ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh --apply                      # 真正同步源码
#   ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh --with-libs                  # 干跑：源码 + 接口库
#   ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh --apply --with-libs          # 同步源码 + 拷贝接口库到两侧
#   ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh --libs-only --apply          # 只拷贝接口库到两侧
#   ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh --apply --with-libs CarpetSegmentProject
#   ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh --apply --with-cfg WireSegmentProject
#

# ./catkin_ws/Project_Release_Folder/sync_src_from_emdoor.sh --libs-only --apply          # 只拷贝接口库到两侧


set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
DST="${SCRIPT_DIR}"
SRC="${SRC_OVERRIDE:-/home/chenkejing/RKNNProjects/rknn_model_zoo_EMdoor/catkin_ws/Project_Release_Folder}"
INSTALL_ROOT="${INSTALL_OVERRIDE:-/home/chenkejing/RKNNProjects/rknn_model_zoo_EMdoor/install/rk3588_linux_aarch64}"

DRY_RUN=1
DO_DELETE=0
WITH_CFG=0
WITH_LIBS=0
LIBS_ONLY=0
DO_SYNC=1
PROJECTS=()

usage() {
  cat <<'EOF'
sync_src_from_emdoor.sh — sync ROS package sources, optionally deploy interface .so

Options:
  --apply           Actually write (default is dry-run)
  --delete          Also delete DST files missing in SRC (within synced patterns)
  --with-cfg        Also sync config/*.txt (cfg.txt etc.); off by default
  --with-libs       Also copy interface .so from install/rk3588_linux_aarch64
                    into BOTH develop + EMdoor Project_Release_Folder lib dirs
  --libs-only       Skip source sync; only copy interface .so (implies --with-libs)
  -h, --help        Show this help

Args:
  [ProjectName ...] Optional project dirs (default: common projects)

Env:
  SRC_OVERRIDE=/path/to/EMdoor/Project_Release_Folder
  INSTALL_OVERRIDE=/path/to/install/rk3588_linux_aarch64
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --apply) DRY_RUN=0; shift ;;
    --delete) DO_DELETE=1; shift ;;
    --with-cfg) WITH_CFG=1; shift ;;
    --with-libs) WITH_LIBS=1; shift ;;
    --libs-only) LIBS_ONLY=1; WITH_LIBS=1; DO_SYNC=0; shift ;;
    -h|--help) usage; exit 0 ;;
    -*)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
    *)
      PROJECTS+=("$1")
      shift
      ;;
  esac
done

if [[ "$DO_SYNC" -eq 1 && ! -d "$SRC" ]]; then
  echo "ERROR: source not found: $SRC" >&2
  exit 1
fi
if [[ ! -d "$DST" ]]; then
  echo "ERROR: destination not found: $DST" >&2
  exit 1
fi
if [[ "$WITH_LIBS" -eq 1 && ! -d "$INSTALL_ROOT" ]]; then
  echo "ERROR: install root not found: $INSTALL_ROOT" >&2
  exit 1
fi

# Default: projects that exist on both sides (skip EMdoor-only trees unless named).
DEFAULT_PROJECTS=(
  BaseSegmentProject
  CarpetDetectProject
  CarpetSegmentProject
  DetectModelCollectSampleProject
  GlassobstacleSegmentProject
  HandDetectProject
  LiquidSegmentProject
  RobotAiSegmentProject
  StandbaseSegmentProject
  WireSegmentProject
  WireSegmentTrackerProject
)

if [[ ${#PROJECTS[@]} -eq 0 ]]; then
  PROJECTS=("${DEFAULT_PROJECTS[@]}")
fi

# ---------------------------------------------------------------------------
# Interface .so mapping:
#   project|relative_lib_dir|install_demo_dir|src_so_name|dst_so_name
# dst_so_name may differ when install artifact name != ROS package link name.
# ---------------------------------------------------------------------------
LIB_MAP_ROWS=(
  "BaseSegmentProject|src/base_segment_detect_subscriber/lib|rknn_yolov8_baseSegmentProject_demo|librknn_base_detect.so|librknn_base_detect.so"
  "CarpetSegmentProject|src/carpet_detect_subscriber/lib|rknn_yolov8_CarpetSegmentProject_demo|librknn_carpet_detect.so|librknn_carpet_detect.so"
  "WireSegmentProject|src/wire_detect_subscriber/lib|rknn_yolov8_WireSegmentProject_demo|librknn_wire_detect.so|librknn_wire_detect.so"
  "WireSegmentProject_standbase|src/wire_detect_subscriber/lib|rknn_yolov8_WireSegmentProject_demo|librknn_wire_detect.so|librknn_wire_detect.so"
  "WireSegmentTrackerProject|src/wire_tracker_detect_subscriber/lib|rknn_yolov8_WireSegmentTrackerProject_demo|librknn_wire_detect.so|librknn_wire_detect.so"
  "StandbaseSegmentProject|src/standbase_detect_subscriber/lib|rknn_yolov8_StandbaseSegmentProject_demo|librknn_carpet_detect.so|librknn_carpet_detect.so"
  "GlassobstacleSegmentProject|src/glassobstacle_detect_subscriber/lib|rknn_yolov8_glassobstacleSegmentProject_demo|librknn_glassobstacle_detect.so|librknn_glassobstacle_detect.so"
  "RobotAiSegmentProject|src/robotai_detect_subscriber/lib|rknn_yolov8_RobotAISegment_demo|librknn_robotai_detect.so|librknn_robotai_detect.so"
  "LiquidSegmentProject|src/liquid_detect_subscriber/lib|rknn_yolov8_LiquidSegmentProject_demo|librknn_liquid_detect.so|librknn_liquid_detect.so"
  "DetectModelCollectSampleProject|src/sample_collect_detect_subscriber/lib|rknn_yolov8_DetectModelCollectSampleProject_demo|librknn_carpet_detect.so|librknn_carpet_detect.so"
  # Hand: install interface is libhand_detect_interface.so; ROS package links librknn_hand_detect.so
  "HandDetectProject|src/hand_detect_subscriber/lib|rknn_yolov8_HandDetectProject_RK3588_demo|libhand_detect_interface.so|librknn_hand_detect.so"
  # CarpetDetect bbox: no dedicated install demo; reuse CollectSample carpet interface build if present
  "CarpetDetectProject|src/carpet_bbox_detect_subscriber/lib|rknn_yolov8_DetectModelCollectSampleProject_demo|librknn_carpet_detect.so|librknn_carpet_detect.so"
)

lookup_lib_map() {
  local proj="$1"
  local row
  for row in "${LIB_MAP_ROWS[@]}"; do
    local p="${row%%|*}"
    if [[ "$p" == "$proj" ]]; then
      echo "$row"
      return 0
    fi
  done
  return 1
}

copy_one_lib() {
  local src_file="$1"
  local dst_file="$2"
  local label="$3"

  if [[ ! -f "$src_file" ]]; then
    echo "  SKIP missing install so: $src_file"
    return 1
  fi

  mkdir -p "$(dirname "$dst_file")"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    local src_sz dst_sz="(missing)"
    src_sz=$(stat -c%s "$src_file" 2>/dev/null || echo "?")
    if [[ -f "$dst_file" ]]; then
      dst_sz=$(stat -c%s "$dst_file" 2>/dev/null || echo "?")
    fi
    echo "  WOULD_COPY [$label] $(basename "$src_file") -> $dst_file  (${src_sz} bytes; dst=${dst_sz})"
  else
    cp -f "$src_file" "$dst_file"
    chmod a+r "$dst_file" || true
    echo "  COPIED [$label] $(basename "$src_file") -> $dst_file"
  fi
  return 0
}

sync_interface_libs_for_project() {
  local proj="$1"
  local row
  if ! row=$(lookup_lib_map "$proj"); then
    echo "  SKIP no install mapping for: $proj"
    return 0
  fi

  IFS='|' read -r _map_proj rel_lib demo src_so dst_so <<<"$row"
  local src_file="${INSTALL_ROOT}/${demo}/lib/${src_so}"

  # Prefer exact-named artifact if present (e.g. Hand SaveImage builds librknn_hand_detect.so)
  if [[ "$src_so" != "$dst_so" && -f "${INSTALL_ROOT}/${demo}/lib/${dst_so}" ]]; then
    src_file="${INSTALL_ROOT}/${demo}/lib/${dst_so}"
  elif [[ "$src_so" != "$dst_so" && -f "${INSTALL_ROOT}/rknn_yolov8_HandDetectProjectSaveImage_demo/lib/${dst_so}" && "$proj" == "HandDetectProject" ]]; then
    # fallback: SaveImage demo already uses ROS link name
    if [[ ! -f "$src_file" ]]; then
      src_file="${INSTALL_ROOT}/rknn_yolov8_HandDetectProjectSaveImage_demo/lib/${dst_so}"
    fi
  fi

  local copied=0
  # Always try develop DST
  local dst_lib="${DST}/${proj}/${rel_lib}/${dst_so}"
  if [[ -d "${DST}/${proj}" ]]; then
    if copy_one_lib "$src_file" "$dst_lib" "develop"; then
      copied=$((copied + 1))
    fi
  else
    echo "  SKIP develop tree missing project: $proj"
  fi

  # Always try EMdoor SRC tree (release folder on EMdoor side)
  local em_lib="${SRC}/${proj}/${rel_lib}/${dst_so}"
  if [[ -d "${SRC}/${proj}" ]]; then
    if copy_one_lib "$src_file" "$em_lib" "emdoor"; then
      copied=$((copied + 1))
    fi
  else
    echo "  SKIP emdoor tree missing project: $proj"
  fi

  return 0
}

RSYNC_FLAGS=(-a -v -u --human-readable)
if [[ "$DRY_RUN" -eq 1 ]]; then
  RSYNC_FLAGS+=(-n)
fi
if [[ "$DO_DELETE" -eq 1 ]]; then
  RSYNC_FLAGS+=(--delete)
fi

# Only source / package metadata. Never pull models, libs, scripts, tarballs via rsync.
FILTER=(
  --include='*/'
  --include='*.cpp'
  --include='*.cc'
  --include='*.c'
  --include='*.h'
  --include='*.hpp'
  --include='*.hxx'
  --include='CMakeLists.txt'
  --include='package.xml'
  --include='*.msg'
  --include='*.srv'
  --include='*.action'
  --include='*.cmake'
  --include='*.launch'
  --include='*.yaml'
  --include='*.yml'
)
if [[ "$WITH_CFG" -eq 1 ]]; then
  FILTER+=(--include='*.txt')
fi
FILTER+=(--exclude='*')

echo "SRC: $SRC"
echo "DST: $DST"
echo "INSTALL: $INSTALL_ROOT"
if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "MODE: dry-run (pass --apply to write)"
else
  echo "MODE: apply"
fi
echo "SYNC_SRC: $([[ "$DO_SYNC" -eq 1 ]] && echo on || echo off)"
echo "WITH_LIBS: $([[ "$WITH_LIBS" -eq 1 ]] && echo on || echo off)"
[[ "$DO_DELETE" -eq 1 ]] && echo "DELETE: on"
[[ "$WITH_CFG" -eq 1 ]] && echo "WITH_CFG: on"
echo

synced=0
skipped=0

if [[ "$DO_SYNC" -eq 1 ]]; then
  for proj in "${PROJECTS[@]}"; do
    src_proj="${SRC}/${proj}"
    dst_proj="${DST}/${proj}"
    if [[ ! -d "$src_proj" ]]; then
      echo "SKIP missing SRC project: $proj"
      skipped=$((skipped + 1))
      continue
    fi
    if [[ ! -d "$dst_proj" ]]; then
      echo "SKIP missing DST project (not creating new trees): $proj"
      skipped=$((skipped + 1))
      continue
    fi

    echo "==== sync src ${proj} ===="
    rsync "${RSYNC_FLAGS[@]}" "${FILTER[@]}" \
      "${src_proj}/" "${dst_proj}/"
    synced=$((synced + 1))
    echo
  done
  echo "Source sync done. projects_synced=${synced} skipped=${skipped}"
fi

if [[ "$WITH_LIBS" -eq 1 ]]; then
  echo
  echo "==== sync interface libs ===="
  LIB_PROJECTS=("${PROJECTS[@]}")
  # When syncing the full default set, also deploy EMdoor-only WireSegmentProject_standbase.
  if [[ "${PROJECTS[*]}" == "${DEFAULT_PROJECTS[*]}" ]]; then
    if [[ -d "${SRC}/WireSegmentProject_standbase" || -d "${DST}/WireSegmentProject_standbase" ]]; then
      LIB_PROJECTS+=("WireSegmentProject_standbase")
    fi
  fi

  for proj in "${LIB_PROJECTS[@]}"; do
    echo "---- ${proj} ----"
    sync_interface_libs_for_project "$proj"
  done
  echo "Interface lib sync done."
fi

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo
  echo "No files written. Re-run with --apply when the dry-run looks right."
  echo "Examples:"
  echo "  $0 --apply --with-libs"
  echo "  $0 --libs-only --apply"
  echo "  $0 --apply --with-libs CarpetSegmentProject"
fi

# UnifiedAiDetectWs uses symlinks into local projects; rebuild if present.
if [[ -x "${DST}/UnifiedAiDetectWs/setup_unified_src.sh" ]]; then
  echo
  echo "Note: UnifiedAiDetectWs is symlink-based. After applying source sync you may run:"
  echo "  ${DST}/UnifiedAiDetectWs/setup_unified_src.sh"
fi
