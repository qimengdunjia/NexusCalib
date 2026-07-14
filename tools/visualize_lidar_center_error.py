#!/usr/bin/env python3
"""LiDAR 圆心误差 3D 交互式可视化脚本。

功能与用途：
1. 读取 `output/extrinsics/centers` 目录下的中心误差 CSV。
2. 按 LiDAR 分组统计圆心变换误差的均值、RMSE 与最大值。
3. 在单个 Matplotlib 交互窗口中展示每个 LiDAR 的 3D 误差分布。

本脚本只负责交互可视化，不再保存任何 PNG 图片。
"""

import argparse
import csv
import glob
import math
import os
import sys
from collections import defaultdict
from typing import Any

try:
    import matplotlib.pyplot as plt
except ImportError as exc:  # pragma: no cover
    print(f"[ERROR] matplotlib 未安装: {exc}", file=sys.stderr)
    print("请先执行: pip install matplotlib", file=sys.stderr)
    sys.exit(1)


def parse_args() -> argparse.Namespace:
    """解析命令行参数。

    返回值：
        argparse.Namespace: 包含输入目录与 LiDAR 过滤条件。
    """

    parser = argparse.ArgumentParser(
        description="以 3D 交互窗口可视化 LiDAR 圆心变换误差（body_est - body_gt）"
    )
    parser.add_argument(
        "--input-dir",
        default="output/extrinsics/centers",
        help="中心诊断 CSV 所在目录（默认: output/extrinsics/centers）",
    )
    parser.add_argument(
        "--lidar",
        nargs="*",
        default=[],
        help="仅可视化指定雷达名称，可传多个",
    )
    return parser.parse_args()


def lidar_name_from_csv(path: str) -> str:
    """从 CSV 文件名中提取 LiDAR 名称。

    参数：
        path: CSV 文件路径。

    返回值：
        str: 提取出的 LiDAR 名称；若文件名不匹配约定格式，则返回空字符串。
    """

    name = os.path.basename(path)
    prefix = "centers_"
    suffix = "_error.csv"
    if not (name.startswith(prefix) and name.endswith(suffix)):
        return ""
    return name[len(prefix):-len(suffix)]


def read_csv_rows(csv_path: str) -> list[dict[str, Any]]:
    """读取单个中心误差 CSV 并完成基础类型转换。

    参数：
        csv_path: 中心误差 CSV 路径。

    返回值：
        list[dict[str, Any]]: 每行对应一个字典，关键数值字段已转换为数值类型。
    """

    rows: list[dict[str, Any]] = []
    with open(csv_path, "r", encoding="utf-8") as file_obj:
        reader = csv.DictReader(file_obj)
        for row in reader:
            row["hole_id"] = int(row["hole_id"])
            for key in (
                "lidar_x", "lidar_y", "lidar_z",
                "body_est_x", "body_est_y", "body_est_z",
                "body_gt_x", "body_gt_y", "body_gt_z",
                "dx", "dy", "dz", "error_m",
            ):
                row[key] = float(row[key])
            rows.append(row)
    return rows


def compute_error_stats(lidar_name: str, rows: list[dict[str, Any]]) -> dict[str, float | int | str]:
    """计算单个 LiDAR 的误差统计量。

    参数：
        lidar_name: LiDAR 名称。
        rows: 该 LiDAR 对应的全部中心误差记录。

    返回值：
        dict[str, float | int | str]: 统计结果字典，包含数量、均值、RMSE 与最大误差。
    """

    errors_m = [float(row["error_m"]) for row in rows]
    mean_err = sum(errors_m) / len(errors_m)
    max_err = max(errors_m)
    rmse = math.sqrt(sum(value * value for value in errors_m) / len(errors_m))
    return {
        "lidar": lidar_name,
        "count": len(rows),
        "mean_m": mean_err,
        "rmse_m": rmse,
        "max_m": max_err,
    }


def set_axes_equal_3d(ax, xs: list[float], ys: list[float], zs: list[float]) -> None:
    """将 3D 坐标轴设置为等比例显示。

    参数：
        ax: Matplotlib 3D 坐标轴对象。
        xs: X 方向坐标集合。
        ys: Y 方向坐标集合。
        zs: Z 方向坐标集合。

    返回值：
        None
    """

    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    z_min, z_max = min(zs), max(zs)
    x_mid = 0.5 * (x_min + x_max)
    y_mid = 0.5 * (y_min + y_max)
    z_mid = 0.5 * (z_min + z_max)
    half = 0.5 * max(
        max(x_max - x_min, 1e-6),
        max(y_max - y_min, 1e-6),
        max(z_max - z_min, 1e-6),
    )

    # 为什么必须做等比例：如果三个坐标轴比例不一致，误差箭头在视觉上会被拉伸，
    # 用户会误判误差方向与幅值，这对外参诊断是有误导性的。
    ax.set_xlim(x_mid - half, x_mid + half)
    ax.set_ylim(y_mid - half, y_mid + half)
    ax.set_zlim(z_mid - half, z_mid + half)


def plot_lidar_3d_error(ax, fig, lidar_name: str, rows: list[dict[str, Any]]) -> None:
    """在指定 3D 子图上绘制单个 LiDAR 的误差分布。

    参数：
        ax: 目标 3D 坐标轴。
        fig: 当前 Figure 对象，用于挂接颜色条。
        lidar_name: LiDAR 名称。
        rows: 该 LiDAR 的中心误差记录。

    返回值：
        None
    """

    gt_x = [float(row["body_gt_x"]) for row in rows]
    gt_y = [float(row["body_gt_y"]) for row in rows]
    gt_z = [float(row["body_gt_z"]) for row in rows]
    est_x = [float(row["body_est_x"]) for row in rows]
    est_y = [float(row["body_est_y"]) for row in rows]
    est_z = [float(row["body_est_z"]) for row in rows]
    dx = [float(row["dx"]) for row in rows]
    dy = [float(row["dy"]) for row in rows]
    dz = [float(row["dz"]) for row in rows]
    errors_cm = [float(row["error_m"]) * 100.0 for row in rows]

    scatter_gt = ax.scatter(
        gt_x,
        gt_y,
        gt_z,
        c=errors_cm,
        cmap="viridis",
        s=55,
        label="Body GT",
    )
    ax.scatter(
        est_x,
        est_y,
        est_z,
        c="tab:red",
        s=22,
        alpha=0.85,
        label="Transformed Center",
    )
    ax.quiver(
        gt_x,
        gt_y,
        gt_z,
        dx,
        dy,
        dz,
        color="tab:red",
        linewidth=1.0,
        arrow_length_ratio=0.12,
        alpha=0.75,
    )

    # 为什么每个子图单独挂颜色条：不同 LiDAR 的误差范围可能差异较大，
    # 若强行共享颜色映射，局部变化会被压缩，不利于快速发现单雷达异常点。
    color_bar = fig.colorbar(scatter_gt, ax=ax, fraction=0.046, pad=0.08)
    color_bar.set_label("Error (cm)")

    ax.set_title(f"{lidar_name} 3D Error Vectors")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.legend(loc="upper left")
    set_axes_equal_3d(ax, gt_x + est_x, gt_y + est_y, gt_z + est_z)


def build_interactive_3d_figure(grouped_rows: dict[str, list[dict[str, Any]]]):
    """构建单窗口多子图的 3D 交互界面。

    参数：
        grouped_rows: 按 LiDAR 名称分组后的中心误差记录。

    返回值：
        matplotlib.figure.Figure: 已经填充完成的交互式 Figure。
    """

    lidar_names = sorted(grouped_rows.keys())
    lidar_count = len(lidar_names)
    columns = 1 if lidar_count == 1 else 2
    rows = math.ceil(lidar_count / columns)

    # 为什么采用单窗口多子图：用户要对多个雷达做横向比较时，
    # 一个窗口内完成旋转与切换更直接，也能避免同时弹出多个 3D 窗口造成操作干扰。
    figure = plt.figure(
        figsize=(7.8 * columns, 6.6 * rows),
        constrained_layout=True,
    )
    figure.suptitle("LiDAR Center Error 3D Interactive View", fontsize=14)

    for index, lidar_name in enumerate(lidar_names, start=1):
        axis = figure.add_subplot(rows, columns, index, projection="3d")
        plot_lidar_3d_error(axis, figure, lidar_name, grouped_rows[lidar_name])

    return figure


def ensure_gui_backend() -> None:
    """检查当前 Matplotlib 后端是否支持桌面交互显示。

    异常：
        RuntimeError: 当后端不支持本地 GUI 窗口时抛出。
    """

    backend = str(plt.get_backend()).lower()
    non_gui_backends = {"agg", "inline", "pdf", "svg", "ps", "cairo", "template"}
    if backend in non_gui_backends:
        raise RuntimeError(
            f"当前 Matplotlib 后端为非 GUI 模式（{backend}），无法启动 3D 交互窗口。"
            "请在桌面图形环境运行，或确认当前 Python 进程具备显示权限。"
        )


def main() -> int:
    """脚本主入口。

    返回值：
        int: 成功返回 0，失败返回非 0。
    """

    args = parse_args()
    input_dir = args.input_dir

    try:
        ensure_gui_backend()
    except RuntimeError as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1

    csv_paths = sorted(glob.glob(os.path.join(input_dir, "centers_*_error.csv")))
    if not csv_paths:
        print(f"[ERROR] 未找到 CSV: {input_dir}/centers_*_error.csv", file=sys.stderr)
        return 1

    requested = set(args.lidar)
    grouped: defaultdict[str, list[dict[str, Any]]] = defaultdict(list)
    for csv_path in csv_paths:
        lidar_name = lidar_name_from_csv(csv_path)
        if not lidar_name:
            continue
        if requested and lidar_name not in requested:
            continue
        grouped[lidar_name].extend(read_csv_rows(csv_path))

    if not grouped:
        print("[ERROR] 没有可视化数据（可能是 --lidar 过滤后为空）", file=sys.stderr)
        return 1

    stats = []
    for lidar_name in sorted(grouped.keys()):
        rows = grouped[lidar_name]
        if not rows:
            continue
        stats.append(compute_error_stats(lidar_name, rows))

    if not stats:
        print("[ERROR] 有 CSV 但没有有效数据行", file=sys.stderr)
        return 1

    print("\n=== LiDAR Center Error Summary ===")
    for stat in stats:
        print(
            f"{stat['lidar']}: count={stat['count']}, "
            f"mean={float(stat['mean_m']) * 100.0:.2f}cm, "
            f"rmse={float(stat['rmse_m']) * 100.0:.2f}cm, "
            f"max={float(stat['max_m']) * 100.0:.2f}cm"
        )

    build_interactive_3d_figure(dict(grouped))
    plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
