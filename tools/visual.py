#!/usr/bin/env python3
"""使用 Open3D 查看 NexusCalib 生成的 PCD 点云。"""

import open3d as o3d
import sys
import os

def visualize_pcd(file_path: str) -> None:
    """加载并交互显示指定 PCD 文件。"""
    if not os.path.exists(file_path):
        print(f"\033[91m[Error]\033[0m 文件不存在: {file_path}")
        return

    print(f"\033[94m[*] 正在加载点云:\033[0m {file_path}")

    # Open3D 自动处理 PCD 的 ASCII 和 Binary 格式
    pcd = o3d.io.read_point_cloud(file_path)

    if not pcd.has_points():
        print("\033[91m[Error]\033[0m 点云为空或格式非法。")
        return

    print(f"\033[92m[+] 成功加载 {len(pcd.points)} 个点。\033[0m")

    # 创建坐标轴 (红色:X, 绿色:Y, 蓝色:Z)
    coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0, origin=[0, 0, 0])

    # 设置可视化器
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="NexusCalib - PCD Viewer", width=1280, height=720)

    vis.add_geometry(pcd)
    vis.add_geometry(coord_frame)

    # 渲染选项设置
    opt = vis.get_render_option()
    opt.background_color = [0.1, 0.1, 0.1]  # 深灰色背景
    opt.point_size = 2.0

    print("\033[93m[提示] 操作说明: 鼠标左键旋转, 右键平移, 滚轮缩放, 按 [Q] 退出。\033[0m")
    vis.run()
    vis.destroy_window()

if __name__ == "__main__":
    # 如果没有传参，默认打开融合后的点云
    # 获取脚本所在目录的父目录下的 output/fused_colored.pcd
    default_path = os.path.join(os.path.dirname(__file__), "..", "output", "fused_colored.pcd")
    path = sys.argv[1] if len(sys.argv) > 1 else default_path
    visualize_pcd(path)
