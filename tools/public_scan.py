#!/usr/bin/env python3
"""扫描公开仓库中的私有命名、绝对路径、邮箱、采集时间戳和超大文件。"""

from __future__ import annotations

import argparse
import re
from pathlib import Path


IGNORED_PARTS = {".git", "build", "output", "__pycache__"}
TEXT_SUFFIXES = {
    "", ".cpp", ".hpp", ".h", ".c", ".py", ".sh", ".md", ".txt",
    ".yaml", ".yml", ".json", ".cmake", ".gitignore", ".editorconfig",
}
FORBIDDEN_TERMS = (
    "Fal" + "con_Calib",
    "fast" + "_calib",
    "ARR" + "IZO",
    "CHE" + "RY",
    "CAM_" + "PBQ",
    "Q" + "3720",
)
ABSOLUTE_PATH_PATTERN = re.compile(r"/(?:home|Users)/[^\s\"']+")
EMAIL_PATTERN = re.compile(r"\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b")
CAPTURE_TIMESTAMP_PATTERN = re.compile(r"(?<![0-9.])1[67]\d{8,}(?:\.\d+)?\b")


def parse_args() -> argparse.Namespace:
    """解析仓库根目录和单文件大小限制。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", nargs="?", type=Path, default=Path("."))
    parser.add_argument("--max-file-mb", type=float, default=25.0)
    return parser.parse_args()


def should_scan(path: Path) -> bool:
    """判断路径是否属于公开扫描范围。"""
    return not any(part in IGNORED_PARTS or part.startswith("build_") for part in path.parts)


def main() -> int:
    """执行内容和文件大小扫描。"""
    args = parse_args()
    root = args.root.resolve()
    max_bytes = int(args.max_file_mb * 1024 * 1024)
    failures: list[str] = []

    for path in sorted(candidate for candidate in root.rglob("*") if candidate.is_file()):
        relative = path.relative_to(root)
        if not should_scan(relative):
            continue
        if path.stat().st_size > max_bytes:
            failures.append(f"单文件超过 {args.max_file_mb:g} MB: {relative}")
        if path.suffix not in TEXT_SUFFIXES and path.name not in {"CMakeLists.txt", "LICENSE"}:
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue
        lower = text.lower()
        for term in FORBIDDEN_TERMS:
            if term.lower() in lower:
                failures.append(f"发现私有命名 {term}: {relative}")
        if ABSOLUTE_PATH_PATTERN.search(text):
            failures.append(f"发现本机绝对路径: {relative}")
        if EMAIL_PATTERN.search(text):
            failures.append(f"发现邮箱地址: {relative}")
        if CAPTURE_TIMESTAMP_PATTERN.search(text):
            failures.append(f"发现疑似采集时间戳: {relative}")

    if failures:
        for failure in failures:
            print(f"[失败] {failure}")
        return 1
    print("公开内容扫描通过。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
