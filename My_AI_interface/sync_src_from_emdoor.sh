#!/usr/bin/env bash
# 将 EMdoor 侧 My_AI_interface 的源码同步到本目录（develop_program 发布仓）。
# 默认同步后会对本目录做「发布向清理」：去掉注释掉的死代码、装饰分隔注释、#if 0 块等。
# 开发仓 EMdoor/My_AI_interface 不会被改动。
#
# 用法:
#   ./My_AI_interface/sync_src_from_emdoor.sh                              # 干跑同步（不写盘、不清理）
#   ./My_AI_interface/sync_src_from_emdoor.sh --apply                      # 同步 + 默认清理
#   ./My_AI_interface/sync_src_from_emdoor.sh --apply --strip-all-comments # 同步 + 更强清理（去掉大部分注释，保留许可证头）
#   ./My_AI_interface/sync_src_from_emdoor.sh --apply --no-cleanup         # 只同步，不清理
#   ./My_AI_interface/sync_src_from_emdoor.sh --cleanup-only               # 不同步，只对当前树做清理干跑
#   ./My_AI_interface/sync_src_from_emdoor.sh --cleanup-only --apply       # 不同步，只清理并写盘
#   ./My_AI_interface/sync_src_from_emdoor.sh --apply yolov8_CarpetSegmentProject
#
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
DST="${SCRIPT_DIR}"
SRC="${SRC_OVERRIDE:-/home/chenkejing/RKNNProjects/rknn_model_zoo_EMdoor/My_AI_interface}"
CLEANUP_PY="${SCRIPT_DIR}/cleanup_release_sources.py"

DRY_RUN=1
DO_DELETE=0
DO_SYNC=1
DO_CLEANUP=1
STRIP_ALL_COMMENTS=0
PROJECTS=()

usage() {
  cat <<'EOF'
sync_src_from_emdoor.sh — sync My_AI_interface sources from EMdoor, then release-cleanup

Options:
  --apply                 Actually write (default is dry-run)
  --delete                Also delete DST files missing in SRC (within synced patterns)
  --no-cleanup            Skip post-sync cleanup
  --cleanup-only          Skip rsync; only run cleanup on DST
  --strip-all-comments    Cleanup also strips remaining // and /* */ (keeps license headers)
  -h, --help              Show help

Args:
  [ProjectName ...]       Optional yolov8_* project dirs (default: intersection of SRC/DST)

Env:
  SRC_OVERRIDE=/path/to/EMdoor/My_AI_interface
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --apply) DRY_RUN=0; shift ;;
    --delete) DO_DELETE=1; shift ;;
    --no-cleanup) DO_CLEANUP=0; shift ;;
    --cleanup-only) DO_SYNC=0; DO_CLEANUP=1; shift ;;
    --strip-all-comments) STRIP_ALL_COMMENTS=1; shift ;;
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

if [[ ! -d "$DST" ]]; then
  echo "ERROR: destination not found: $DST" >&2
  exit 1
fi

if [[ "$DO_SYNC" -eq 1 && ! -d "$SRC" ]]; then
  echo "ERROR: source not found: $SRC" >&2
  exit 1
fi

# Default projects: dirs present on both sides (do not create EMdoor-only trees like PlasticBag).
mapfile -t DEFAULT_PROJECTS < <(
  comm -12 \
    <(cd "$SRC" 2>/dev/null && ls -d yolov8_* 2>/dev/null | sort || true) \
    <(cd "$DST" && ls -d yolov8_* 2>/dev/null | sort || true)
)

if [[ ${#PROJECTS[@]} -eq 0 ]]; then
  PROJECTS=("${DEFAULT_PROJECTS[@]}")
fi

if [[ ${#PROJECTS[@]} -eq 0 ]]; then
  echo "ERROR: no projects to process" >&2
  exit 1
fi

RSYNC_FLAGS=(-a -v -u --human-readable)
if [[ "$DRY_RUN" -eq 1 ]]; then
  RSYNC_FLAGS+=(-n)
fi
if [[ "$DO_DELETE" -eq 1 ]]; then
  RSYNC_FLAGS+=(--delete)
fi

# Sync sources + build metadata only. Keep local models/libs/cfg unless user opts in later.
FILTER=(
  --include='*/'
  --include='*.c'
  --include='*.cc'
  --include='*.cpp'
  --include='*.cxx'
  --include='*.h'
  --include='*.hpp'
  --include='*.hxx'
  --include='CMakeLists.txt'
  --include='*.cmake'
  --include='Makefile'
  --include='*.mk'
  --include='*.launch'
  --include='*.yaml'
  --include='*.yml'
  --exclude='*'
)

echo "SRC: $SRC"
echo "DST: $DST"
if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "MODE: dry-run (pass --apply to write)"
else
  echo "MODE: apply"
fi
echo "SYNC: $([[ "$DO_SYNC" -eq 1 ]] && echo on || echo off)"
echo "CLEANUP: $([[ "$DO_CLEANUP" -eq 1 ]] && echo on || echo off)"
[[ "$STRIP_ALL_COMMENTS" -eq 1 ]] && echo "STRIP_ALL_COMMENTS: on"
[[ "$DO_DELETE" -eq 1 ]] && echo "DELETE: on"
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

    echo "==== sync ${proj} ===="
    rsync "${RSYNC_FLAGS[@]}" "${FILTER[@]}" \
      "${src_proj}/" "${dst_proj}/"
    synced=$((synced + 1))
    echo
  done
  echo "Sync done. projects_synced=${synced} skipped=${skipped}"
fi

if [[ "$DO_CLEANUP" -eq 1 ]]; then
  if [[ ! -f "$CLEANUP_PY" ]]; then
    echo "ERROR: cleanup script missing: $CLEANUP_PY" >&2
    exit 1
  fi
  echo
  echo "==== release cleanup ===="
  CLEAN_ARGS=(--project)
  # rebuild args for python: one --project per name
  PY_ARGS=("$CLEANUP_PY" "$DST")
  for proj in "${PROJECTS[@]}"; do
    PY_ARGS+=(--project "$proj")
  done
  if [[ "$STRIP_ALL_COMMENTS" -eq 1 ]]; then
    PY_ARGS+=(--strip-all-comments)
  fi
  if [[ "$DRY_RUN" -eq 0 ]]; then
    PY_ARGS+=(--apply)
  fi
  python3 "${PY_ARGS[@]}"
fi

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo
  echo "No files written. Re-run with --apply when the dry-run looks right."
  echo "Examples:"
  echo "  $0 --apply"
  echo "  $0 --apply --strip-all-comments"
  echo "  $0 --apply --no-cleanup"
fi
