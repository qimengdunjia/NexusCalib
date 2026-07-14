#!/usr/bin/env python3
"""
计算 lidar 到 body 坐标系的变换矩阵和重投影误差 RMSE

用法: python3 tools/calc_transform_rmse.py
"""

import numpy as np

# ============================================================
# 数据输入: 修改这里的点坐标
# 格式: [lidar_x, lidar_y, lidar_z, body_gt_x, body_gt_y, body_gt_z]
# ============================================================
DATA = [
    # LDR_FRONT - front_left_standing_board
    # [5.693533, 2.11613, 0.477962, 4.498814, 2.149491, 2.000868],
    # [5.693533, 1.615324, -0.011867, 4.499442, 1.64954, 1.501192],
    # [5.693533, 2.122956, -0.518868, 4.499978, 2.149276, 1.000684],
    # # LDR_FRONT - front_right_standing_board
    # [5.690818, -2.176534, 0.471863, 4.499985, -2.150662, 1.998417],
    # [5.690818, -1.676021, -0.031786, 4.500004, -1.650205, 1.498992],
    # [5.690818, -2.167388, -0.535447, 4.499841, -2.150402, 0.998424],
    # LDR_FRONT - front_standing_board
    [7.197097,0.723146,0.198308, 6.00092, 0.74849, 1.85094],
    [7.196834,-0.772818,0.191845, 5.99888, -0.75066, 1.85061],
    [7.195352,-0.024979,-0.309430, 6.000312, -0.000771, 1.350705],
    [7.193891,0.720463,-0.803872, 6.00174, 0.748858, 0.850767],
    [7.193629,-0.773624,-0.810067, 5.999708, -0.750569, 0.850372],
]


def compute_transform_svd(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """
    使用 SVD 方法计算最优刚体变换 (旋转 + 平移)
    使得 dst ≈ R @ src + t

    Args:
        src: 源点云 (N, 3)
        dst: 目标点云 (N, 3)

    Returns:
        R: 旋转矩阵 (3, 3)
        t: 平移向量 (3,)
    """
    # 计算质心
    src_centroid = np.mean(src, axis=0)
    dst_centroid = np.mean(dst, axis=0)

    # 去中心化
    src_centered = src - src_centroid
    dst_centered = dst - dst_centroid

    # 计算 H 矩阵
    H = src_centered.T @ dst_centered

    # SVD 分解
    U, S, Vt = np.linalg.svd(H)

    # 计算旋转矩阵
    R = Vt.T @ U.T

    # 处理反射情况 (确保 det(R) = 1)
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T

    # 计算平移向量
    t = dst_centroid - R @ src_centroid

    return R, t


def rotation_matrix_to_euler_zyx(R: np.ndarray) -> np.ndarray:
    """
    从旋转矩阵提取欧拉角 (ZYX 顺序, 即 yaw-pitch-roll)
    """
    sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6

    if not singular:
        x = np.arctan2(R[2, 1], R[2, 2])  # roll
        y = np.arctan2(-R[2, 0], sy)       # pitch
        z = np.arctan2(R[1, 0], R[0, 0])   # yaw
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0

    return np.array([x, y, z])


def format_matrix(mat: np.ndarray, precision: int = 6) -> str:
    """格式化矩阵输出"""
    return np.array2string(mat, precision=precision, suppress_small=True)


def main():
    data = np.array(DATA)
    src_pts = data[:, :3]  # lidar 坐标
    dst_pts = data[:, 3:]  # body_gt 坐标

    print("=" * 60)
    print(f"输入点数: {len(data)}")
    print("=" * 60)

    # 计算变换
    R, t = compute_transform_svd(src_pts, dst_pts)

    print("\n【变换矩阵 (lidar -> body)】")
    print("-" * 40)
    print("旋转矩阵 R:")
    print(format_matrix(R))
    print("\n平移向量 t [m]:")
    print(format_matrix(t))

    # 4x4 齐次变换矩阵
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    print("\n4x4 齐次变换矩阵 T:")
    print(format_matrix(T))

    # 欧拉角
    euler = rotation_matrix_to_euler_zyx(R)
    print("\n【欧拉角 (roll, pitch, yaw)】")
    print("-" * 40)
    print(f"  roll:  {np.degrees(euler[0]):8.4f}°")
    print(f"  pitch: {np.degrees(euler[1]):8.4f}°")
    print(f"  yaw:   {np.degrees(euler[2]):8.4f}°")

    # 重投影误差
    transformed = (R @ src_pts.T).T + t
    errors = np.linalg.norm(transformed - dst_pts, axis=1)
    rmse = np.sqrt(np.mean(errors ** 2))
    mae = np.mean(errors)
    max_error = np.max(errors)
    min_error = np.min(errors)

    print("\n【重投影误差统计】")
    print("-" * 40)
    print(f"  RMSE: {rmse*1000:8.3f} mm")
    print(f"  MAE:  {mae*1000:8.3f} mm")
    print(f"  Max:  {max_error*1000:8.3f} mm")
    print(f"  Min:  {min_error*1000:8.3f} mm")

    print("\n【逐点误差】")
    print("-" * 40)
    print(f"{'点':>4} | {'误差(mm)':>10} | {'lidar_x':>9} {'lidar_y':>9} {'lidar_z':>9}")
    print("-" * 60)
    for i, (err, src) in enumerate(zip(errors, src_pts)):
        print(f"{i:4d} | {err*1000:10.3f} | {src[0]:9.4f} {src[1]:9.4f} {src[2]:9.4f}")

    # 验证旋转矩阵
    print("\n【验证】")
    print("-" * 40)
    det_R = np.linalg.det(R)
    orth_err = np.max(np.abs(R @ R.T - np.eye(3)))
    print(f"  det(R) = {det_R:.6f} (应为 1.0)")
    print(f"  正交性误差: {orth_err:.2e} (应接近 0)")

    return R, t, rmse


if __name__ == "__main__":
    main()
