#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cleanup C/C++ sources for the release-oriented My_AI_interface tree.

Default (safe for publish):
  - drop commented-out code lines (// that look like disabled statements)
  - drop decorative // ==== / /* ==== */ section banners
  - drop #if 0 ... #endif dead blocks
  - collapse excess blank lines, strip trailing whitespace

With --strip-all-comments:
  - additionally remove remaining // and /* */ comments
  - keep top-of-file license/copyright headers
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

SOURCE_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hpp", ".hxx"}

CODEISH_RE = re.compile(
    r"^\s*//\s*"
    r"("
    r"[#{}();=<>]|return\b|if\b|else\b|for\b|while\b|switch\b|case\b|break\b|"
    r"continue\b|goto\b|printf\b|std::|cv::|new\b|delete\b|bool\b|int\b|void\b|"
    r"float\b|double\b|auto\b|const\b|static\b|class\b|struct\b|namespace\b|"
    r"using\b|template\b|sizeof\b|nullptr\b|true\b|false\b|g_ctx\b|"
    r"include\b|define\b|ifdef\b|ifndef\b|endif\b|"
    r"[A-Za-z_][A-Za-z0-9_]*\s*(\(|\.|->|=)"
    r")"
)

BANNER_RE = re.compile(
    r"^\s*(//|/\*)\s*[-=*]{4,}.*$|^\s*[-=*]{4,}.*(\*/)?\s*$"
)

LICENSE_HINT_RE = re.compile(
    r"(?i)\b(copyright|license|apache|spdx|all rights reserved|by rockchip)\b"
)


def is_source(path: Path) -> bool:
    return path.suffix.lower() in SOURCE_SUFFIXES


def collapse_blank_lines(lines: list[str]) -> list[str]:
    out: list[str] = []
    blank = 0
    for ln in lines:
        if ln.strip() == "":
            blank += 1
            if blank <= 2:
                out.append("")
        else:
            blank = 0
            out.append(ln)
    # trim leading/trailing blanks
    while out and out[0] == "":
        out.pop(0)
    while out and out[-1] == "":
        out.pop()
    return out


def drop_if0_blocks(text: str) -> str:
    """Remove #if 0 / #ifdef 0 style dead blocks (non-nested-aware enough for release cleanup)."""
    lines = text.splitlines()
    out: list[str] = []
    i = 0
    while i < len(lines):
        ln = lines[i]
        if re.match(r"^\s*#\s*if\s+0\b", ln) or re.match(r"^\s*#\s*ifdef\s+0\b", ln):
            depth = 1
            i += 1
            while i < len(lines) and depth > 0:
                cur = lines[i]
                if re.match(r"^\s*#\s*if(n?def)?\b", cur):
                    depth += 1
                elif re.match(r"^\s*#\s*endif\b", cur):
                    depth -= 1
                i += 1
            continue
        out.append(ln)
        i += 1
    return "\n".join(out)


def strip_comments_keep_license(text: str) -> str:
    """State-machine strip of // and /* */ outside string/char literals; keep leading license."""
    lines = text.splitlines(keepends=True)
    license_end = 0
    # Keep contiguous header comments / blank / #include guards at top if license-like
    saw_license = False
    for idx, ln in enumerate(lines[:80]):
        s = ln.strip()
        if LICENSE_HINT_RE.search(ln):
            saw_license = True
        if idx == 0 and (s.startswith("/*") or s.startswith("//") or s.startswith("#")):
            license_end = idx + 1
            continue
        if saw_license and (
            s.startswith("*")
            or s.startswith("/*")
            or s.startswith("//")
            or s.startswith("#")
            or s == ""
            or s.endswith("*/")
        ):
            license_end = idx + 1
            continue
        if saw_license:
            break
        # no license: don't specially keep header
        if not saw_license and idx > 5:
            license_end = 0
            break

    header = "".join(lines[:license_end]) if saw_license else ""
    body = "".join(lines[license_end:]) if saw_license else text

    out = []
    i = 0
    n = len(body)
    in_sl_comment = False
    in_ml_comment = False
    in_str = False
    in_char = False
    str_quote = ""

    while i < n:
        ch = body[i]
        nxt = body[i + 1] if i + 1 < n else ""

        if in_sl_comment:
            if ch == "\n":
                in_sl_comment = False
                out.append(ch)
            i += 1
            continue

        if in_ml_comment:
            if ch == "*" and nxt == "/":
                in_ml_comment = False
                i += 2
            else:
                # preserve newlines to keep line numbers roughly stable for diffs? drop content.
                if ch == "\n":
                    out.append("\n")
                i += 1
            continue

        if in_str:
            out.append(ch)
            if ch == "\\" and i + 1 < n:
                out.append(body[i + 1])
                i += 2
                continue
            if ch == str_quote:
                in_str = False
            i += 1
            continue

        if in_char:
            out.append(ch)
            if ch == "\\" and i + 1 < n:
                out.append(body[i + 1])
                i += 2
                continue
            if ch == "'":
                in_char = False
            i += 1
            continue

        if ch == '"' :
            in_str = True
            str_quote = '"'
            out.append(ch)
            i += 1
            continue
        if ch == "'":
            in_char = True
            out.append(ch)
            i += 1
            continue
        if ch == "/" and nxt == "/":
            in_sl_comment = True
            i += 2
            continue
        if ch == "/" and nxt == "*":
            in_ml_comment = True
            i += 2
            continue

        out.append(ch)
        i += 1

    cleaned = header + "".join(out)
    # remove lines that became whitespace-only after comment strip (except keep single blanks)
    cleaned_lines = [ln.rstrip() for ln in cleaned.splitlines()]
    return "\n".join(collapse_blank_lines(cleaned_lines))


def cleanup_default(text: str) -> str:
    text = drop_if0_blocks(text)
    lines = [ln.rstrip() for ln in text.splitlines()]
    out: list[str] = []
    for ln in lines:
        if CODEISH_RE.match(ln):
            continue
        if BANNER_RE.match(ln):
            continue
        # pure empty // comment lines used as spacers
        if re.match(r"^\s*//\s*$", ln):
            continue
        out.append(ln)
    return "\n".join(collapse_blank_lines(out))


def process_file(path: Path, strip_all: bool, dry_run: bool) -> tuple[bool, int, int]:
    raw = path.read_text(encoding="utf-8", errors="replace")
    if strip_all:
        new = strip_comments_keep_license(raw)
        # still drop if0 / banners leftovers
        new = cleanup_default(new)
    else:
        new = cleanup_default(raw)

    if not new.endswith("\n"):
        new += "\n"

    if new == raw if raw.endswith("\n") else (new == raw + "\n"):
        # normalize comparison
        raw_norm = raw if raw.endswith("\n") else raw + "\n"
        if new == raw_norm:
            return False, len(raw.splitlines()), len(new.splitlines())

    if not dry_run:
        path.write_text(new, encoding="utf-8")
    return True, len(raw.splitlines()), len(new.splitlines())


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "root",
        nargs="?",
        default=".",
        help="My_AI_interface root to clean (default: .)",
    )
    ap.add_argument("--apply", action="store_true", help="Write files (default dry-run)")
    ap.add_argument(
        "--strip-all-comments",
        action="store_true",
        help="Also strip remaining // and /* */ (keep license headers)",
    )
    ap.add_argument(
        "--project",
        action="append",
        default=[],
        help="Only clean this project dir (repeatable)",
    )
    args = ap.parse_args()

    root = Path(args.root).resolve()
    if not root.is_dir():
        print(f"ERROR: not a directory: {root}", file=sys.stderr)
        return 1

    dry_run = not args.apply
    projects = set(args.project)

    files: list[Path] = []
    for p in sorted(root.glob("yolov8_*")):
        if not p.is_dir():
            continue
        if projects and p.name not in projects:
            continue
        cpp = p / "cpp"
        if not cpp.is_dir():
            continue
        for f in cpp.rglob("*"):
            if f.is_file() and is_source(f):
                # skip obvious vendored/third_party if any
                if any(x in f.parts for x in ("3rdparty", "third_party", "build", ".git")):
                    continue
                files.append(f)

    changed = 0
    saved_lines = 0
    for f in files:
        ok, before, after = process_file(f, args.strip_all_comments, dry_run)
        if ok:
            changed += 1
            saved_lines += max(0, before - after)
            rel = f.relative_to(root)
            mode = "WOULD_CLEAN" if dry_run else "CLEANED"
            print(f"{mode}: {rel} ({before} -> {after} lines)")

    print(
        f"Done. files_changed={changed} lines_removed~={saved_lines} "
        f"mode={'dry-run' if dry_run else 'apply'} "
        f"strip_all={args.strip_all_comments}"
    )
    if dry_run:
        print("No files written. Re-run with --apply to write.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
