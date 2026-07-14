#!/usr/bin/env python3
"""
@file jpgtobmp.py
@brief 递归将目录中的 JPG/JPEG 图片转换为 BMP。
@details 支持指定目标目录，并可在转换成功后删除原始 JPG/JPEG 文件。
"""

import argparse
from pathlib import Path

from PIL import Image


def convert_jpg_to_bmp(input_path: Path, delete_original: bool = False) -> bool:
    """将单张 JPG/JPEG 图片转换为 BMP。

    参数:
        input_path: 待转换图片路径。
        delete_original: 转换成功后是否删除原始 JPG/JPEG 文件。

    返回:
        bool: 转换成功返回 True，否则返回 False。
    """
    # BMP 输出文件与原图同目录，仅替换扩展名。
    output_path = input_path.with_suffix(".bmp")

    try:
        with Image.open(input_path) as img:
            # 统一转为 RGB，避免源图模式差异导致 BMP 写入异常。
            img.convert("RGB").save(output_path, "BMP")

        if delete_original:
            input_path.unlink()

        print(f"SUCCESS {input_path} -> {output_path}")
        return True
    except Exception as exc:
        print(f"FAILED {input_path}: {exc}")
        return False


def process_directory(directory: Path, delete_original: bool = False) -> tuple[int, int]:
    """递归处理目录中的所有 JPG/JPEG 图片。

    参数:
        directory: 待扫描目录。
        delete_original: 转换成功后是否删除原始 JPG/JPEG 文件。

    返回:
        tuple[int, int]: (成功数量, 失败数量)
    """
    if not directory.exists():
        print(f"Directory not found: {directory}")
        return 0, 0

    success_count = 0
    failure_count = 0

    print(f"Scanning directory: {directory}")
    # 递归扫描目录，兼容 .jpg 与 .jpeg 两种扩展名。
    for image_path in sorted(directory.rglob("*")):
        if not image_path.is_file():
            continue
        if image_path.suffix.lower() not in {".jpg", ".jpeg"}:
            continue

        if convert_jpg_to_bmp(image_path, delete_original=delete_original):
            success_count += 1
        else:
            failure_count += 1

    print(f"SUMMARY success={success_count} failure={failure_count}")
    return success_count, failure_count


def build_arg_parser() -> argparse.ArgumentParser:
    """构建命令行参数解析器。"""
    parser = argparse.ArgumentParser(description="递归将目录中的 JPG/JPEG 转换为 BMP。")
    parser.add_argument(
        "directory",
        nargs="?",
        default=str(Path(__file__).resolve().parents[1] / "data"),
        help="待转换的目标目录，默认值为项目下的 data 根目录。",
    )
    parser.add_argument(
        "--delete-original",
        action="store_true",
        help="转换成功后删除原始 JPG/JPEG 文件。",
    )
    return parser


def main() -> int:
    """程序入口。"""
    parser = build_arg_parser()
    args = parser.parse_args()

    target_dir = Path(args.directory).resolve()
    success_count, failure_count = process_directory(
        target_dir,
        delete_original=args.delete_original,
    )

    # 目录不存在时 process_directory 返回 0,0，这里由路径存在性决定退出码。
    if not target_dir.exists():
        return 1
    if failure_count > 0:
        return 2
    return 0 if success_count >= 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
