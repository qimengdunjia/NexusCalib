/**
 * @file math_utils.hpp
 * @brief 单应性位姿恢复和基础针孔投影数学工具。
 */

#ifndef MATH_UTILS_HPP
#define MATH_UTILS_HPP

#include <Eigen/Dense>
#include <iostream>

/**
 * @brief 通过单应性矩阵和相机内参恢复旋转和平移。
 * @param H 标定板平面到像素平面的单应性矩阵。
 * @param K 相机内参矩阵。
 * @param tag_size AprilTag 物理边长，单位米。
 * @param R 输出旋转矩阵。
 * @param t 输出平移向量。
 * @return 无返回值。
 */
inline void recoverPoseFromHomography(
    const Eigen::Matrix3d& H,
    const Eigen::Matrix3d& K,
    double tag_size,
    Eigen::Matrix3d& R,
    Eigen::Vector3d& t)
{
    Eigen::Matrix3d K_inv = K.inverse();
    Eigen::Matrix3d H_norm = K_inv * H; // M = [r1, r2, t']

    Eigen::Vector3d r1 = H_norm.col(0);
    Eigen::Vector3d r2 = H_norm.col(1);
    Eigen::Vector3d t_raw = H_norm.col(2);

    // 归一化比例因子 lambda
    // 理论上 ||r1|| 和 ||r2|| 应该相等且等于 lambda
    double lambda = 1.0 / ((r1.norm() + r2.norm()) / 2.0);

    // 恢复真实尺度
    r1 *= lambda;
    r2 *= lambda;
    t_raw *= lambda;

    // 恢复 r3
    Eigen::Vector3d r3 = r1.cross(r2);

    // 组合成旋转矩阵，并使用 SVD 强制正交化 (Orthonormalization)
    Eigen::Matrix3d R_raw;
    R_raw.col(0) = r1;
    R_raw.col(1) = r2;
    R_raw.col(2) = r3;

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(R_raw, Eigen::ComputeFullU | Eigen::ComputeFullV);
    R = svd.matrixU() * svd.matrixV().transpose();

    // 修正行列式为 +1 (避免反射)
    if (R.determinant() < 0) {
        R = -R; // 或者只反转第三列，视情况而定
    }

    // Apriltag 的坐标系定义：Corners are at (-1, 1), (1, 1), (1, -1), (-1, -1)
    // 也就是 tag 坐标系下，边长对应 2.0 单位。
    // 而物理边长是 tag_size。
    // 所以物理坐标 x_phys = x_tag * (tag_size / 2.0)
    // 意味着我们需要对平移向量 t 进行尺度修正
    t = t_raw * (tag_size / 2.0);
}

/**
 * @brief 使用针孔模型将相机系三维点投影到像素平面。
 * @param p_cam 相机坐标系三维点。
 * @param K 相机内参矩阵。
 * @return 像素坐标；点位于相机后方时返回 (-1, -1)。
 */
inline Eigen::Vector2d projectPoint(const Eigen::Vector3d& p_cam, const Eigen::Matrix3d& K) {
    if (p_cam.z() <= 0) return Eigen::Vector2d(-1, -1);
    double u = (p_cam.x() * K(0,0)) / p_cam.z() + K(0,2);
    double v = (p_cam.y() * K(1,1)) / p_cam.z() + K(1,2);
    return Eigen::Vector2d(u, v);
}

#endif
