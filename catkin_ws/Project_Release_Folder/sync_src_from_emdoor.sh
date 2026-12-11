#!/usr/bin/env bash
# 将 EMdoor 侧 Project_Release_Folder 的「源码」同步到本目录（develop_program）。
# 默认只同步代码/构建描述，不同步模型、.so、cfg、脚本、tar 等运行时资产。
#
# 用法:
#   ./sync_src_from_emdoor.sh                 # 干跑，只打印将要变更的文件
#   ./sync_src_from_emdoor.sh --apply         # 真正同步
#   ./sync_src_from_emdoor.sh --apply CarpetSegmentProject
#   ./sync_src_from_emdoor.sh --apply --delete WireSegmentProject
#   ./sync_src_from_emdoor.sh --apply --with-cfg CarpetSegmentProject
#
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
DST="${SCRIPT_DIR}"
SRC="${SRC_OVERRIDE:-/home/chenkejing/RKNNProjects/rknn_model_zoo_EMdoor/catkin_ws/Project_Release_Folder}"

DRY_RUN=1
DO_DELETE=0
WITH_CFG=0
PROJECTS=()

usage() {
  cat <<'EOF'
sync_src_from_emdoor.sh — sync source from EMdoor Project_Release_Folder

Options:
  --apply         Actually copy (default is dry-run / rsync -n)
  --delete        Also delete DST files missing in SRC (only within synced patterns)
  --with-cfg      Also sync config/*.txt (cfg.txt etc.); off by default
  -h, --help      Show this help

Args:
  [ProjectName ...]   Optional project dirs to sync (default: all common projects)

Env:
  SRC_OVERRIDE=/path/to/EMdoor/Project_Release_Folder
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --apply) DRY_RUN=0; shift ;;
    --delete) DO_DELETE=1; shift ;;
    --with-cfg) WITH_CFG=1; shift ;;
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

if [[ ! -d "$SRC" ]]; then
  echo "ERROR: source not found: $SRC" >&2
  exit 1
fi
if [[ ! -d "$DST" ]]; then
  echo "ERROR: destination not found: $DST" >&2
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

RSYNC_FLAGS=(-a -v -u --human-readable)
if [[ "$DRY_RUN" -eq 1 ]]; then
  RSYNC_FLAGS+=(-n)
fi
if [[ "$DO_DELETE" -eq 1 ]]; then
  RSYNC_FLAGS+=(--delete)
fi

# Only source / package metadata. Never pull models, libs, scripts, tarballs.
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
if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "MODE: dry-run (pass --apply to write)"
else
  echo "MODE: apply"
fi
[[ "$DO_DELETE" -eq 1 ]] && echo "DELETE: on"
[[ "$WITH_CFG" -eq 1 ]] && echo "WITH_CFG: on"
echo

synced=0
skipped=0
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

  echo "==== ${proj} ===="
  # Trailing slashes: sync contents into existing project dir.
  rsync "${RSYNC_FLAGS[@]}" "${FILTER[@]}" \
    "${src_proj}/" "${dst_proj}/"
  synced=$((synced + 1))
  echo
done

echo "Done. projects_synced=${synced} skipped=${skipped}"
if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "No files written. Re-run with --apply when the dry-run looks right."
fi

# UnifiedAiDetectWs uses symlinks into local projects; rebuild if present.
if [[ -x "${DST}/UnifiedAiDetectWs/setup_unified_src.sh" ]]; then
  echo
  echo "Note: UnifiedAiDetectWs is symlink-based. After applying source sync you may run:"
  echo "  ${DST}/UnifiedAiDetectWs/setup_unified_src.sh"
fi
