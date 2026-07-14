#!/usr/bin/env python3
"""校验公开样例外参文件中的 RMSE 是否为有限值并落在保存基线容差内。"""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

import yaml


RMSE_PATTERN = re.compile(r"^RMSE \(m\):\s*([-+0-9.eE]+)$", re.MULTILINE)
REPROJECTION_PATTERN = re.compile(r"^Reprojection RMSE \(px\):\s*([-+0-9.eE]+)$", re.MULTILINE)


def parse_args() -> argparse.Namespace:
    """解析基线文件、车型和外参输出目录参数。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True, help="RMSE 基线 YAML")
    parser.add_argument("--vehicle", required=True, help="匿名车型名称")
    parser.add_argument("--output", type=Path, required=True, help="外参结果目录")
    return parser.parse_args()


def read_metrics(path: Path) -> tuple[float, float]:
    """从单个外参文本中读取三维和像素 RMSE。"""
    text = path.read_text(encoding="utf-8")
    rmse_match = RMSE_PATTERN.search(text)
    reprojection_match = REPROJECTION_PATTERN.search(text)
    if not rmse_match or not reprojection_match:
        raise ValueError(f"结果文件缺少 RMSE 字段: {path}")
    return float(rmse_match.group(1)), float(reprojection_match.group(1))


def main() -> int:
    """逐相机执行有限值和容差检查。"""
    args = parse_args()
    config = yaml.safe_load(args.baseline.read_text(encoding="utf-8"))
    expected = config.get(args.vehicle)
    if not expected:
        raise KeyError(f"基线中不存在车型: {args.vehicle}")

    failures: list[str] = []
    for camera, limits in sorted(expected.items()):
        result_path = args.output / f"extrinsics_LDR_CENTER_to_{camera}.txt"
        if not result_path.is_file():
            failures.append(f"缺少结果文件: {result_path}")
            continue
        rmse_m, rmse_px = read_metrics(result_path)
        if not math.isfinite(rmse_m) or not math.isfinite(rmse_px):
            failures.append(f"{camera}: RMSE 非有限值")
            continue
        if abs(rmse_m - float(limits["rmse_m"])) > float(limits["tolerance_m"]):
            failures.append(f"{camera}: rmse_m={rmse_m:.6f} 超出基线容差")
        if abs(rmse_px - float(limits["rmse_px"])) > float(limits["tolerance_px"]):
            failures.append(f"{camera}: rmse_px={rmse_px:.6f} 超出基线容差")
        print(f"[通过] {args.vehicle}/{camera}: rmse_m={rmse_m:.6f}, rmse_px={rmse_px:.6f}")

    if failures:
        for failure in failures:
            print(f"[失败] {failure}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
