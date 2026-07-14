/**
 * @file image_algo.cpp
 * @brief 基于 AprilTag 的相机标定板圆心解算实现。
 * @details 负责利用 AprilTag 求解板位姿，并输出配置孔位在相机坐标系下的三维圆心。
 */

#include "image_algo.hpp"
#include "math_utils.hpp"
#include <vector>

// -----------------------------------------------------------------------
// 算法名称：基于多 AprilTag 的标定板圆心三维坐标解算
//
// 1. 算法目标
//    计算标定板上预定义特征点（如圆心）在当前相机坐标系下的三维坐标 (x, y, z)。
//
// 2. 输入数据
//    - 相机参数 (K, D)
//    - 标定板几何模型 (Tag 布局, 特征点布局)
//    - 传感器图像
//
// 3. 核心步骤
//    步骤一：AprilTag 检测与 2D 特征提取
//    步骤二：建立 3D-2D 对应关系 (Data Association)
//    步骤三：全局位姿解算 (Solving PnP)
//    步骤四：特征点坐标变换
// -----------------------------------------------------------------------

// Apriltag 头文件 (C 库)
extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
#include "common/image_u8.h"
#include "common/zarray.h"
}

// -----------------------------------------------------------------------
// 辅助数学工具 (由 ImageDetector 封装)
// -----------------------------------------------------------------------

// 通用重投影函数 (支持 Pinhole 和 Fisheye)
Eigen::Vector2d ImageDetector::projectPoint(const Eigen::Vector3d& p_cam, const CameraConfig& cam) {
    if (p_cam.z() < 1e-3) return Eigen::Vector2d(-1, -1);

    double x = p_cam.x() / p_cam.z();
    double y = p_cam.y() / p_cam.z();
    double r = std::sqrt(x*x + y*y);
    double x_dist, y_dist;

    if (cam.model == CameraModel::FISHEYE) {
        // Kannala-Brandt (OpenCV Fisheye)
        double theta = std::atan(r);
        double theta2 = theta * theta;
        double theta4 = theta2 * theta2;
        double theta6 = theta4 * theta2;
        double theta8 = theta6 * theta2;
        double theta_d = theta * (1.0 + cam.k1*theta2 + cam.k2*theta4 + cam.k3*theta6 + cam.k4*theta8);

        double scale = (r > 1e-8) ? theta_d / r : 1.0;
        x_dist = x * scale;
        y_dist = y * scale;
    } else {
        // Brown-Conrady (Pinhole)
        double r2 = r*r;
        double r4 = r2*r2;
        double r6 = r2*r4;
        double rad_dist = (1.0 + cam.k1*r2 + cam.k2*r4 + cam.k3*r6) / (1.0 + cam.k4*r2 + cam.k5*r4 + cam.k6*r6);
        x_dist = x * rad_dist + 2.0*cam.p1*x*y + cam.p2*(r2 + 2.0*x*x);
        y_dist = y * rad_dist + cam.p1*(r2 + 2.0*y*y) + 2.0*cam.p2*x*y;
    }

    double u = cam.fx * x_dist + cam.cx;
    double v = cam.fy * y_dist + cam.cy;
    return Eigen::Vector2d(u, v);
}

// 通用去畸变函数 (支持 Pinhole 和 Fisheye)
Eigen::Vector2d ImageDetector::undistortPoint(const Eigen::Vector2d& p_pixel, const CameraConfig& cam) {
    double u = p_pixel.x();
    double v = p_pixel.y();
    double fx = cam.fx, fy = cam.fy, cx = cam.cx, cy = cam.cy;

    // 初始归一化坐标 (含畸变)
    double xd = (u - cx) / fx;
    double yd = (v - cy) / fy;

    double x_undist, y_undist;

    if (cam.model == CameraModel::FISHEYE) {
        double theta_d = std::sqrt(xd*xd + yd*yd);
        double theta = theta_d; // 初始猜测

        // Newton-Raphson 迭代求解 theta
        for (int i = 0; i < 10; ++i) {
            double theta2 = theta * theta;
            double theta4 = theta2 * theta2;
            double theta6 = theta4 * theta2;
            double theta8 = theta6 * theta2;
            double f = theta * (1.0 + cam.k1*theta2 + cam.k2*theta4 + cam.k3*theta6 + cam.k4*theta8) - theta_d;
            double df = 1.0 + 3.0*cam.k1*theta2 + 5.0*cam.k2*theta4 + 7.0*cam.k3*theta6 + 9.0*cam.k4*theta8;
            theta -= f / df;
        }

        double r = std::tan(theta);
        double scale = (theta_d > 1e-8) ? r / theta_d : 1.0;
        x_undist = xd * scale;
        y_undist = yd * scale;
    } else {
        // 针孔去畸变迭代 (Brown-Conrady)
        double x = xd, y = yd;
        for(int i=0; i<10; ++i) {
            double r2 = x*x + y*y;
            double r4 = r2*r2;
            double r6 = r2*r4;
            double rad_dist = (1.0 + cam.k1*r2 + cam.k2*r4 + cam.k3*r6) / (1.0 + cam.k4*r2 + cam.k5*r4 + cam.k6*r6);
            double dx = 2.0*cam.p1*x*y + cam.p2*(r2 + 2.0*x*x);
            double dy = cam.p1*(r2 + 2.0*y*y) + 2.0*cam.p2*x*y;

            x = (xd - dx) / rad_dist;
            y = (yd - dy) / rad_dist;
        }
        x_undist = x;
        y_undist = y;
    }

    return Eigen::Vector2d(x_undist, y_undist);
}

// 旋转向量 -> 旋转矩阵 (Rodrigues)
Eigen::Matrix3d expSO3(const Eigen::Vector3d& w) {
    double theta = w.norm();
    if (theta < 1e-6) {
        return Eigen::Matrix3d::Identity();
    }
    Eigen::Vector3d n = w / theta;
    Eigen::Matrix3d K;
    K << 0, -n.z(), n.y(),
         n.z(), 0, -n.x(),
         -n.y(), n.x(), 0;
    return Eigen::Matrix3d::Identity() + sin(theta) * K + (1 - cos(theta)) * K * K;
}

// -----------------------------------------------------------------------
// 核心算法步骤三实现：全局位姿解算 (Solving PnP)
// -----------------------------------------------------------------------
bool solvePnP_GN(const std::vector<Eigen::Vector3d>& obj_pts,
                 const std::vector<Eigen::Vector2d>& img_pts_norm,
                 Eigen::Matrix3d& R_out, Eigen::Vector3d& t_out) {
    // 检查点数是否足够
    if (obj_pts.size() < 4 || obj_pts.size() != img_pts_norm.size()) return false;

    // ------------------------------------------
    // 1. 初始猜测 (Initial Guess) - 混合策略
    // ------------------------------------------
    // 判断点云分布是否共面
    Eigen::Vector3d mean_obj(0,0,0);
    for(const auto& p : obj_pts) mean_obj += p;
    mean_obj /= obj_pts.size();

    Eigen::MatrixXd Pts_centered(obj_pts.size(), 3);
    for(size_t i=0; i<obj_pts.size(); ++i) Pts_centered.row(i) = obj_pts[i] - mean_obj;

    Eigen::JacobiSVD<Eigen::MatrixXd> svd_pts(Pts_centered, Eigen::ComputeThinV);
    Eigen::Vector3d sigmas = svd_pts.singularValues();
    // 简单的平面判断：最小奇异值占比很小
    bool is_planar = (sigmas(0) > 1e-6) && (sigmas(2) / sigmas(0) < 0.05);

    Eigen::Matrix3d R_curr;
    Eigen::Vector3d t_curr;

    if (is_planar) {
        // === 策略 A: 原始的 Planar DLT (针对单板或共面情况) ===
        // 计算 obj_pts 的方差以确定投影平面
        Eigen::Vector3d var_obj(0,0,0);
        for(const auto& p : obj_pts) var_obj += (p - mean_obj).cwiseAbs2();

        // 选择方差最小的轴作为法向量 (Normal Axis)
        int norm_axis = 0; // 0:X, 1:Y, 2:Z
        if (var_obj.y() < var_obj.x() && var_obj.y() < var_obj.z()) norm_axis = 1;
        if (var_obj.z() < var_obj.x() && var_obj.z() < var_obj.y()) norm_axis = 2;

        // 提取 planar coordinates (u_obj, v_obj)
        std::vector<Eigen::Vector2d> obj_planar(obj_pts.size());
        for(size_t i=0; i<obj_pts.size(); ++i) {
            if(norm_axis == 0) obj_planar[i] = Eigen::Vector2d(obj_pts[i].y(), obj_pts[i].z()); // YZ plane
            else if(norm_axis == 1) obj_planar[i] = Eigen::Vector2d(obj_pts[i].x(), obj_pts[i].z()); // XZ plane
            else obj_planar[i] = Eigen::Vector2d(obj_pts[i].x(), obj_pts[i].y()); // XY plane
        }

        Eigen::Matrix3d H_global;
        {
            // 简单的归一化 DLT 实现
            Eigen::Vector2d cent_img(0,0), cent_obj(0,0);
            for(const auto& p : img_pts_norm) cent_img += p;
            for(const auto& p : obj_planar) cent_obj += p;
            cent_img /= img_pts_norm.size();
            cent_obj /= obj_planar.size();

            double s_img = 0, s_obj = 0;
            for(const auto& p : img_pts_norm) s_img += (p - cent_img).norm();
            for(const auto& p : obj_planar) s_obj += (p - cent_obj).norm();
            if (s_img < 1e-6 || s_obj < 1e-6) return false;

            s_img = sqrt(2.0) * img_pts_norm.size() / s_img;
            s_obj = sqrt(2.0) * obj_planar.size() / s_obj;

            Eigen::Matrix3d T_img, T_obj;
            T_img << s_img, 0, -s_img*cent_img.x(), 0, s_img, -s_img*cent_img.y(), 0, 0, 1;
            T_obj << s_obj, 0, -s_obj*cent_obj.x(), 0, s_obj, -s_obj*cent_obj.y(), 0, 0, 1;

            Eigen::MatrixXd A(2 * obj_pts.size(), 9);
            for(size_t i=0; i<obj_pts.size(); ++i) {
                Eigen::Vector3d p_obj_h = T_obj * Eigen::Vector3d(obj_planar[i].x(), obj_planar[i].y(), 1.0);
                Eigen::Vector3d p_img_h = T_img * Eigen::Vector3d(img_pts_norm[i].x(), img_pts_norm[i].y(), 1.0);

                A.row(2*i)   << -p_obj_h.x(), -p_obj_h.y(), -1, 0, 0, 0, p_img_h.x()*p_obj_h.x(), p_img_h.x()*p_obj_h.y(), p_img_h.x();
                A.row(2*i+1) << 0, 0, 0, -p_obj_h.x(), -p_obj_h.y(), -1, p_img_h.y()*p_obj_h.x(), p_img_h.y()*p_obj_h.y(), p_img_h.y();
            }

            Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
            Eigen::VectorXd h = svd.matrixV().col(8);
            Eigen::Matrix3d H_norm;
            H_norm << h(0), h(1), h(2), h(3), h(4), h(5), h(6), h(7), h(8);
            H_global = T_img.inverse() * H_norm * T_obj;
        }

        // 分解单应性矩阵 H 得到初始 R, t (相对于 Planar Frame)
        Eigen::Vector3d r1 = H_global.col(0);
        Eigen::Vector3d r2 = H_global.col(1);
        Eigen::Vector3d t_raw = H_global.col(2);

        if (t_raw.z() < 0) {
            r1 = -r1; r2 = -r2; t_raw = -t_raw;
        }

        double norm_scale = (r1.norm() + r2.norm()) / 2.0;
        r1 /= norm_scale; r2 /= norm_scale; t_raw /= norm_scale;

        Eigen::Vector3d r3 = r1.cross(r2);
        Eigen::Matrix3d R_planar;
        R_planar.col(0) = r1; R_planar.col(1) = r2; R_planar.col(2) = r3;

        Eigen::JacobiSVD<Eigen::Matrix3d> svd_r(R_planar, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d U = svd_r.matrixU();
        Eigen::Matrix3d V = svd_r.matrixV();
        if ((U * V.transpose()).determinant() < 0) {
            U.col(2) *= -1.0;
        }
        R_planar = U * V.transpose();

        // 恢复全局 R, t
        if (norm_axis == 0) { // X-Normal. u=y, v=z
            R_curr.col(0) = R_planar.col(2);
            R_curr.col(1) = R_planar.col(0);
            R_curr.col(2) = R_planar.col(1);
            t_curr = t_raw - R_curr.col(0) * mean_obj.x();
        } else if (norm_axis == 1) { // Y-Normal. u=x, v=z
            R_curr.col(0) = R_planar.col(0);
            R_curr.col(1) = R_planar.col(2);
            R_curr.col(2) = R_planar.col(1);
            t_curr = t_raw - R_curr.col(1) * mean_obj.y();
        } else { // Z-Normal. u=x, v=y (Default)
            R_curr = R_planar;
            t_curr = t_raw - R_curr.col(2) * mean_obj.z();
        }
    } else {
        // === 策略 B: 3D DLT (针对非共面 3D 分布情况) ===
        // 构造线性方程组 A p = 0
        int N = obj_pts.size();
        Eigen::MatrixXd A(2 * N, 12);
        for(int i=0; i<N; ++i) {
             const auto& P = obj_pts[i];
             const auto& p = img_pts_norm[i];
             // Row 1: u*P - P_proj_x = 0  =>  u*(r3.P + tz) - (r1.P + tx) = 0
             A.row(2*i) << -P.x(), -P.y(), -P.z(), -1.0,
                            0, 0, 0, 0,
                            p.x()*P.x(), p.x()*P.y(), p.x()*P.z(), p.x();
             // Row 2: v*P - P_proj_y = 0 => v*(r3.P + tz) - (r2.P + ty) = 0
             A.row(2*i+1) << 0, 0, 0, 0,
                             -P.x(), -P.y(), -P.z(), -1.0,
                             p.y()*P.x(), p.y()*P.y(), p.y()*P.z(), p.y();
        }

        Eigen::JacobiSVD<Eigen::MatrixXd> svd_dlt(A, Eigen::ComputeFullV);
        Eigen::VectorXd sol = svd_dlt.matrixV().col(11);

        // 恢复 M = [R|t]
        Eigen::Matrix3d R_est;
        R_est.row(0) = sol.segment<3>(0);
        R_est.row(1) = sol.segment<3>(4);
        R_est.row(2) = sol.segment<3>(8);
        Eigen::Vector3d t_est;
        t_est(0) = sol(3); t_est(1) = sol(7); t_est(2) = sol(11);

        // 检查深度符号 (Z > 0)
        Eigen::Vector3d P_test = obj_pts[0];
        double z_test = R_est.row(2).dot(P_test) + t_est.z();
        if (z_test < 0) {
            R_est = -R_est;
            t_est = -t_est;
        }

        // 恢复尺度和正交化
        double scale = (R_est.col(0).norm() + R_est.col(1).norm() + R_est.col(2).norm()) / 3.0;
        if (scale < 1e-9) return false; // 异常

        R_est /= scale;
        t_est /= scale;

        Eigen::JacobiSVD<Eigen::Matrix3d> svd_r(R_est, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d U = svd_r.matrixU();
        Eigen::Matrix3d V = svd_r.matrixV();
        if ((U * V.transpose()).determinant() < 0) {
            U.col(2) *= -1.0;
        }
        R_curr = U * V.transpose();

        t_curr = t_est;
    }

    // ------------------------------------------
    // 2. 迭代优化 (Iterative Optimization) - Gauss-Newton
    // ------------------------------------------
    int max_iters = 10;
    for (int iter = 0; iter < max_iters; ++iter) {
        Eigen::Matrix<double, 6, 6> H_gn = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b_gn = Eigen::Matrix<double, 6, 1>::Zero();
        double current_chi2 = 0;

        for (size_t i = 0; i < obj_pts.size(); ++i) {
            // 投影：P_camera = R * P_board + t
            Eigen::Vector3d P_c = R_curr * obj_pts[i] + t_curr;
            if (P_c.z() < 0.01) continue;

            // 归一化平面坐标
            double inv_z = 1.0 / P_c.z();
            double u_norm = P_c.x() * inv_z;
            double v_norm = P_c.y() * inv_z;

            // 误差：观测值(归一化) - 预测值
            Eigen::Vector2d err = img_pts_norm[i] - Eigen::Vector2d(u_norm, v_norm);
            current_chi2 += err.squaredNorm();

            // 雅可比矩阵计算
            Eigen::Matrix<double, 2, 3> du_dPc;
            double inv_z2 = inv_z * inv_z;
            du_dPc << inv_z, 0, -P_c.x() * inv_z2,
                      0, inv_z, -P_c.y() * inv_z2;

            Eigen::Matrix<double, 3, 6> dPc_dxi;
            Eigen::Matrix3d Pc_hat;
            Pc_hat << 0, -P_c.z(), P_c.y(),
                      P_c.z(), 0, -P_c.x(),
                      -P_c.y(), P_c.x(), 0;

            dPc_dxi.block<3,3>(0,0) = -Pc_hat;
            dPc_dxi.block<3,3>(0,3) = Eigen::Matrix3d::Identity();

            Eigen::Matrix<double, 2, 6> J = du_dPc * dPc_dxi;
            H_gn += J.transpose() * J;
            b_gn += J.transpose() * err;
        }

        if (iter > 0 && current_chi2 > 1e10) break; // 简单发散保护

        Eigen::Vector<double, 6> update = H_gn.ldlt().solve(b_gn);
        if (update.norm() < 1e-6) break;

        // 更新状态
        Eigen::Vector3d dw = update.head<3>();
        Eigen::Vector3d dv = update.tail<3>();
        Eigen::Matrix3d dR = expSO3(dw);
        t_curr = dR * t_curr + dv;
        R_curr = dR * R_curr;
    }

    R_out = R_curr;
    t_out = t_curr;
    return true;
}

// -----------------------------------------------------------------------
// ImageDetector 类实现
// -----------------------------------------------------------------------

ImageDetector::ImageDetector(const Params& params) : params_(params) {
    K_ << params.camera.fx, 0, params.camera.cx,
          0, params.camera.fy, params.camera.cy,
          0, 0, 1;
    D_.resize(8);
    D_ << params.camera.k1, params.camera.k2, params.camera.p1, params.camera.p2, params.camera.k3, params.camera.k4, params.camera.k5, params.camera.k6;
}

bool ImageDetector::solvePnP(const std::vector<Eigen::Vector3d>& object_points,
                             const std::vector<Eigen::Vector2d>& normalized_points,
                             Eigen::Matrix4f& T_object_to_camera) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    if (!solvePnP_GN(object_points, normalized_points, R, t)) {
        return false;
    }

    T_object_to_camera = Eigen::Matrix4f::Identity();
    T_object_to_camera.block<3, 3>(0, 0) = R.cast<float>();
    T_object_to_camera.block<3, 1>(0, 3) = t.cast<float>();
    return true;
}

bool ImageDetector::detect(const Bitmap& image, PointCloud& detected_centers) {
    if (image.empty()) return false;
    const int min_required_holes =
        (params_.min_required_holes > 0) ? params_.min_required_holes : static_cast<int>(params_.holes.size());
    Bitmap vis_img = image;

    // --------------------------------------------------------
    // 步骤一：AprilTag 检测与 2D 特征提取
    // --------------------------------------------------------
    // 1. 灰度化处理
    std::vector<uint8_t> gray_data = image.toGray();
    image_u8_t im = {image.width, image.height, image.width, gray_data.data()};

    // 2. 运行 AprilTag 检测算法
    apriltag_family_t* tf = tag36h11_create();
    apriltag_detector_t* td = apriltag_detector_create();
    apriltag_detector_add_family(td, tf);
    td->refine_edges = 1; // 开启亚像素细化

    // 3. 输出检测信息
    zarray_t* detections = apriltag_detector_detect(td, &im);
    int num_detections = zarray_size(detections);
    LOG_DEBUG() << "camera=" << params_.camera.name
                << " stage=apriltag_detect status=ok"
                << " detected=" << num_detections;

    if (num_detections < params_.min_detected_markers) {
        LOG_WARN() << "camera=" << params_.camera.name
                   << " stage=apriltag_detect status=failed reason=not_enough_markers"
                   << " detected=" << num_detections
                   << " required=" << params_.min_detected_markers;
        if (!params_.timing_mode) vis_img.save(params_.output_path + "/vis_failed.bmp");
        apriltag_detections_destroy(detections);
        apriltag_detector_destroy(td);
        tag36h11_destroy(tf);
        return false;
    }

    // --------------------------------------------------------
    // 步骤二：建立 3D-2D 对应关系 (Data Association)
    // --------------------------------------------------------
    // 1. 创建空的点集列表
    std::vector<Eigen::Vector3d> final_obj_pts; // ObjectPoints (Board Frame)
    std::vector<Eigen::Vector2d> final_img_pts; // ImagePoints (Normalized Plane, Undistorted)

    // 2. 遍历每一个检测到的 Tag
    for (int i = 0; i < num_detections; i++) {
        apriltag_detection_t* det;
        zarray_get(detections, i, &det);

        // 索引标定板模型
        const MarkerConfig* marker_cfg = nullptr;
        for(const auto& m : params_.markers) {
            if(m.id == det->id) {
                marker_cfg = &m;
                break;
            }
        }

        if (!marker_cfg) continue;
        // if (marker_cfg->corners_board.size() != 4) continue; // 原来的标定板坐标系
        if (marker_cfg->corners_body.size() != 4) continue;

        // 可视化原始检测
        for(int k=0; k<4; ++k) {
             vis_img.drawCircle((int)det->p[k][0], (int)det->p[k][1], 3, 255, 0, 255);  // 洋红色
             int kn = (k+1)%4;
             vis_img.drawLine((int)det->p[k][0], (int)det->p[k][1], (int)det->p[kn][0], (int)det->p[kn][1], 255, 0, 255);  // 洋红色
        }
        vis_img.drawCircle((int)det->c[0], (int)det->c[1], 2, 0, 255, 255);  // 青色

        // 添加 4 对匹配点
        bool marker_valid = true;
        std::vector<Eigen::Vector3d> tmp_obj;
        std::vector<Eigen::Vector2d> tmp_img;

        for(int k=0; k<4; ++k) {
            // 3D 点：从预存的几何模型中获取 (直接使用车身坐标系)
            tmp_obj.push_back(marker_cfg->corners_body[k]);

            // 2D 点：Tag 角点
            int tag_idx = k % 4;
            Eigen::Vector2d p_pix(det->p[tag_idx][0], det->p[tag_idx][1]);

            // 可视化角点顺序
            vis_img.drawDigit((int)p_pix.x() + 5, (int)p_pix.y() + 5, k + 1, 10, 0, 255, 0); // 绿色数字

            // 注意：为了提高 PnP 精度和简化数学模型，这里先将像素坐标转换到归一化平面 (去畸变)
            Eigen::Vector2d p_norm = ImageDetector::undistortPoint(p_pix, params_.camera);
            if (std::isnan(p_norm.x()) || std::isnan(p_norm.y())) {
                marker_valid = false;
                break;
            }
            tmp_img.push_back(p_norm);
        }

        if (marker_valid) {
            final_obj_pts.insert(final_obj_pts.end(), tmp_obj.begin(), tmp_obj.end());
            final_img_pts.insert(final_img_pts.end(), tmp_img.begin(), tmp_img.end());
        }
    }

    if (!params_.timing_mode) vis_img.save(params_.output_path + "/vis_raw_tags.bmp");

    LOG_DEBUG() << "camera=" << params_.camera.name
                << " stage=pnp status=processing"
                << " valid_corners=" << final_obj_pts.size();
    if (final_obj_pts.size() < 4) {
        LOG_ERROR() << "camera=" << params_.camera.name
                    << " stage=pnp status=failed reason=not_enough_valid_pnp_points"
                    << " valid_corners=" << final_obj_pts.size();
        apriltag_detections_destroy(detections);
        apriltag_detector_destroy(td);
        tag36h11_destroy(tf);
        return false;
    }

    // --------------------------------------------------------
    // 步骤三：全局位姿解算 (Solving PnP)
    // --------------------------------------------------------
    Eigen::Matrix3d R_curr;
    Eigen::Vector3d t_curr;

    // 调用 PnP 求解器 (包含 DLT 初值估计 + Gauss-Newton 迭代优化)
    if (!solvePnP_GN(final_obj_pts, final_img_pts, R_curr, t_curr)) {
        LOG_ERROR() << "camera=" << params_.camera.name
                    << " stage=pnp status=failed reason=pnp_solver_failed";
        apriltag_detections_destroy(detections);
        apriltag_detector_destroy(td);
        tag36h11_destroy(tf);
        return false;
    }

    // 保存 PnP 结果
    T_cam_body_ = Eigen::Matrix4f::Identity();
    T_cam_body_.block<3,3>(0,0) = R_curr.cast<float>();
    T_cam_body_.block<3,1>(0,3) = t_curr.cast<float>();

    // --------------------------------------------------------
    // 步骤四：特征点坐标变换
    // --------------------------------------------------------
    detected_centers.clear();

    // 1. 利用解算出的刚体变换，计算特征点 (Holes) 在相机坐标系下的坐标
    // 公式: P_camera = R * P_local + t
    for(const auto& hole_cfg : params_.holes) {
        // Eigen::Vector3d p_hole_cam = R_curr * hole_cfg.center_board + t_curr; // 原来的标定板坐标系
        Eigen::Vector3d p_hole_cam = R_curr * hole_cfg.center_body + t_curr;
        detected_centers.push_back(p_hole_cam.cast<float>());
        // 输出圆心坐标

        // 可视化重投影
        Eigen::Vector2d px = ImageDetector::projectPoint(p_hole_cam, params_.camera);
        if (px.x() >= 0 && px.y() >= 0) {
            vis_img.drawCircle((int)px.x(), (int)px.y(), 10, 255, 0, 0);  // 红色圆圈标记圆心
            vis_img.drawCircle((int)px.x(), (int)px.y(), 4, 255, 255, 0);  // 黄色
        }
    }

    // --------------------------------------------------------
    // 步骤五：计算并可视化角点重投影误差
    // --------------------------------------------------------
    double total_err_sq = 0;
    int valid_cnt = 0;
    double reproj_rmse = -1.0;
    for(size_t i=0; i<final_obj_pts.size(); ++i) {
        Eigen::Vector3d P_cam = R_curr * final_obj_pts[i] + t_curr;
        if (P_cam.z() < 1e-3) continue;

        // 计算归一化平面误差 (投影值 vs 观测值)
        Eigen::Vector2d p_reproj(P_cam.x() / P_cam.z(), P_cam.y() / P_cam.z());
        double err_norm = (p_reproj - final_img_pts[i]).norm();

        // 估算像素误差 (归一化误差 * 平均焦距)
        double avg_f = (params_.camera.fx + params_.camera.fy) / 2.0;
        double err_pixel = err_norm * avg_f;
        total_err_sq += err_pixel * err_pixel;
        valid_cnt++;

        // 可视化重投影点
        Eigen::Vector2d px = ImageDetector::projectPoint(P_cam, params_.camera);
        if (px.x() >= 0 && px.y() >= 0) {
            vis_img.drawCircle((int)px.x(), (int)px.y(), 4, 0, 255, 0); // 绿色圆圈标记拟合角点
        }
    }

    if (valid_cnt > 0) {
        reproj_rmse = std::sqrt(total_err_sq / valid_cnt);
    }

    std::string vis_path = params_.output_path + "/vis_pnp_project.bmp";
    if (!params_.timing_mode) vis_img.save(vis_path);
    const std::string vis_output = params_.timing_mode ? "disabled" : vis_path;
    // 相机成功路径默认只保留一条结果摘要，避免把 tags / PnP / 输出路径拆成多条 INFO。
    std::ostringstream detect_summary;
    detect_summary << "camera=" << params_.camera.name
                   << " stage=result status=ok"
                   << " tags=" << num_detections
                   << " corners=" << final_obj_pts.size();
    if (reproj_rmse >= 0.0) {
        detect_summary << " rmse_px=" << reproj_rmse
                       << " reproj_corners=" << valid_cnt;
    } else {
        detect_summary << " rmse_px=na"
                       << " reproj_corners=" << valid_cnt;
    }
    detect_summary << " holes=" << detected_centers.size() << "/" << min_required_holes
                   << " output=" << vis_output;
    LOG_SUCCESS() << detect_summary.str();

    apriltag_detections_destroy(detections);
    apriltag_detector_destroy(td);
    tag36h11_destroy(tf);

    return (detected_centers.size() >= static_cast<size_t>(min_required_holes));
}

bool ImageDetector::detectBoardTagCorners(const Bitmap& image,
                                          const std::string& board_name,
                                          std::vector<ImageCornerObservation>& corners,
                                          Bitmap* vis) {
    corners.clear();
    if (image.empty()) return false;
    if (vis != nullptr) {
        *vis = image;
    }

    std::vector<uint8_t> gray_data = image.toGray();
    image_u8_t im = {image.width, image.height, image.width, gray_data.data()};

    apriltag_family_t* tf = tag36h11_create();
    apriltag_detector_t* td = apriltag_detector_create();
    apriltag_detector_add_family(td, tf);
    td->refine_edges = 1;

    zarray_t* detections = apriltag_detector_detect(td, &im);
    const int num_detections = zarray_size(detections);
    int matched_markers = 0;
    corners.reserve(params_.markers.size() * 4U);

    for (int i = 0; i < num_detections; ++i) {
        apriltag_detection_t* det;
        zarray_get(detections, i, &det);

        const MarkerConfig* marker_cfg = nullptr;
        for (const auto& marker : params_.markers) {
            if (marker.id == det->id) {
                marker_cfg = &marker;
                break;
            }
        }
        if (marker_cfg == nullptr || marker_cfg->corners_board.size() != 4U) {
            continue;
        }

        std::vector<ImageCornerObservation> marker_corners;
        marker_corners.reserve(4U);
        bool marker_valid = true;
        for (int k = 0; k < 4; ++k) {
            const Eigen::Vector2d p_pix(det->p[k][0], det->p[k][1]);
            const Eigen::Vector2d p_norm = ImageDetector::undistortPoint(p_pix, params_.camera);
            if (!std::isfinite(p_norm.x()) || !std::isfinite(p_norm.y())) {
                marker_valid = false;
                break;
            }

            ImageCornerObservation obs;
            obs.board_name = board_name;
            obs.marker_id = det->id;
            obs.corner_index = k;
            obs.pixel = p_pix.cast<float>();
            obs.normalized = p_norm;
            obs.corner_board = marker_cfg->corners_board[k];
            marker_corners.push_back(obs);
        }

        if (!marker_valid) {
            continue;
        }

        ++matched_markers;
        corners.insert(corners.end(), marker_corners.begin(), marker_corners.end());
        if (vis != nullptr) {
            for (int k = 0; k < 4; ++k) {
                vis->drawCircle((int)det->p[k][0], (int)det->p[k][1], 3, 255, 0, 255);
                const int kn = (k + 1) % 4;
                vis->drawLine((int)det->p[k][0], (int)det->p[k][1],
                              (int)det->p[kn][0], (int)det->p[kn][1], 255, 0, 255);
                vis->drawDigit((int)det->p[k][0] + 5, (int)det->p[k][1] + 5,
                               k + 1, 8, 0, 255, 0);
            }
            vis->drawCircle((int)det->c[0], (int)det->c[1], 2, 0, 255, 255);
        }
    }

    apriltag_detections_destroy(detections);
    apriltag_detector_destroy(td);
    tag36h11_destroy(tf);

    const int configured_min_markers = std::max(1, params_.min_detected_markers);
    if (corners.empty()) {
        LOG_WARN() << "camera=" << params_.camera.name
                   << " board=" << board_name
                   << " stage=tag_corner_observation status=failed"
                   << " reason=no_board_tag_corners"
                   << " detected=" << num_detections
                   << " matched_markers=" << matched_markers
                   << " configured_min_markers=" << configured_min_markers
                   << " corners=" << corners.size();
        return false;
    }

    LOG_DEBUG() << "camera=" << params_.camera.name
                << " board=" << board_name
                << " stage=tag_corner_observation status=ok"
                << " detected=" << num_detections
                << " matched_markers=" << matched_markers
                << " configured_min_markers=" << configured_min_markers
                << " marker_status=" << (matched_markers >= configured_min_markers ? "full" : "partial")
                << " corners=" << corners.size();
    return true;
}

bool ImageDetector::detectBoardCenters(const Bitmap& image,
                                       const std::string& board_name,
                                       PointCloud& detected_centers,
                                       std::vector<Eigen::Vector2f>* recovered_pixels) {
    if (image.empty()) return false;
    const int min_required_holes =
        (params_.min_required_holes > 0) ? params_.min_required_holes : static_cast<int>(params_.holes.size());
    Bitmap vis_img = image;
    if (recovered_pixels != nullptr) {
        recovered_pixels->clear();
        recovered_pixels->reserve(params_.holes.size());
    }

    // 该分支专门服务“直接求 LiDAR->Camera 外参”，因此必须基于单板坐标系恢复相机系圆心，
    // 避免再次走 body 作为中间桥接坐标系。
    std::vector<uint8_t> gray_data = image.toGray();
    image_u8_t im = {image.width, image.height, image.width, gray_data.data()};

    apriltag_family_t* tf = tag36h11_create();
    apriltag_detector_t* td = apriltag_detector_create();
    apriltag_detector_add_family(td, tf);
    td->refine_edges = 1;

    zarray_t* detections = apriltag_detector_detect(td, &im);
    const int num_detections = zarray_size(detections);
    LOG_DEBUG() << "camera=" << params_.camera.name
                << " board=" << board_name
                << " stage=apriltag_detect status=ok"
                << " detected=" << num_detections;

    if (num_detections < params_.min_detected_markers) {
        LOG_WARN() << "camera=" << params_.camera.name
                   << " board=" << board_name
                   << " stage=center_recovery status=failed reason=not_enough_markers"
                   << " detected=" << num_detections
                   << " required=" << params_.min_detected_markers;
        if (!params_.timing_mode) vis_img.save(params_.output_path + "/vis_board_failed.bmp");
        apriltag_detections_destroy(detections);
        apriltag_detector_destroy(td);
        tag36h11_destroy(tf);
        return false;
    }

    std::vector<Eigen::Vector3d> final_obj_pts; // Board Frame
    std::vector<Eigen::Vector2d> final_img_pts; // Normalized Plane

    for (int i = 0; i < num_detections; i++) {
        apriltag_detection_t* det;
        zarray_get(detections, i, &det);

        const MarkerConfig* marker_cfg = nullptr;
        for (const auto& m : params_.markers) {
            if (m.id == det->id) {
                marker_cfg = &m;
                break;
            }
        }

        if (!marker_cfg) continue;
        if (marker_cfg->corners_board.size() != 4) continue;

        for (int k = 0; k < 4; ++k) {
            vis_img.drawCircle((int)det->p[k][0], (int)det->p[k][1], 3, 255, 0, 255);
            const int kn = (k + 1) % 4;
            vis_img.drawLine((int)det->p[k][0], (int)det->p[k][1],
                             (int)det->p[kn][0], (int)det->p[kn][1], 255, 0, 255);
        }
        vis_img.drawCircle((int)det->c[0], (int)det->c[1], 2, 0, 255, 255);

        bool marker_valid = true;
        std::vector<Eigen::Vector3d> tmp_obj;
        std::vector<Eigen::Vector2d> tmp_img;

        for (int k = 0; k < 4; ++k) {
            // 这里显式使用 board 坐标系角点，保证当前求解结果是“相机相对于当前板”的位姿。
            tmp_obj.push_back(marker_cfg->corners_board[k]);

            const int tag_idx = k % 4;
            const Eigen::Vector2d p_pix(det->p[tag_idx][0], det->p[tag_idx][1]);
            vis_img.drawDigit((int)p_pix.x() + 5, (int)p_pix.y() + 5, k + 1, 10, 0, 255, 0);

            const Eigen::Vector2d p_norm = ImageDetector::undistortPoint(p_pix, params_.camera);
            if (std::isnan(p_norm.x()) || std::isnan(p_norm.y())) {
                marker_valid = false;
                break;
            }
            tmp_img.push_back(p_norm);
        }

        if (marker_valid) {
            final_obj_pts.insert(final_obj_pts.end(), tmp_obj.begin(), tmp_obj.end());
            final_img_pts.insert(final_img_pts.end(), tmp_img.begin(), tmp_img.end());
        }
    }

    if (!params_.timing_mode) vis_img.save(params_.output_path + "/vis_board_raw_tags.bmp");

    LOG_DEBUG() << "camera=" << params_.camera.name
                << " board=" << board_name
                << " stage=pnp status=processing"
                << " valid_corners=" << final_obj_pts.size();
    if (final_obj_pts.size() < 4) {
        LOG_ERROR() << "camera=" << params_.camera.name
                    << " board=" << board_name
                    << " stage=center_recovery status=failed reason=not_enough_valid_pnp_points"
                    << " valid_corners=" << final_obj_pts.size();
        apriltag_detections_destroy(detections);
        apriltag_detector_destroy(td);
        tag36h11_destroy(tf);
        return false;
    }

    Eigen::Matrix3d R_curr;
    Eigen::Vector3d t_curr;
    if (!solvePnP_GN(final_obj_pts, final_img_pts, R_curr, t_curr)) {
        LOG_ERROR() << "camera=" << params_.camera.name
                    << " board=" << board_name
                    << " stage=center_recovery status=failed reason=pnp_solver_failed";
        apriltag_detections_destroy(detections);
        apriltag_detector_destroy(td);
        tag36h11_destroy(tf);
        return false;
    }

    detected_centers.clear();
    detected_centers.reserve(params_.holes.size());

    // 单板模式下的圆心恢复直接使用 board_position，不再经过 body 中间坐标。
    for (const auto& hole_cfg : params_.holes) {
        const Eigen::Vector3d p_hole_cam = R_curr * hole_cfg.center_board + t_curr;
        detected_centers.push_back(p_hole_cam.cast<float>());

        const Eigen::Vector2d px = ImageDetector::projectPoint(p_hole_cam, params_.camera);
        if (recovered_pixels != nullptr) {
            recovered_pixels->push_back(px.cast<float>());
        }
        if (px.x() >= 0 && px.y() >= 0) {
            const int u = static_cast<int>(std::lround(px.x()));
            const int v = static_cast<int>(std::lround(px.y()));
            vis_img.drawCircle(u, v, 10, 255, 128, 0);
            vis_img.drawCircle(u, v, 4, 255, 255, 0);
            vis_img.drawDigit(u + 10, v - 10, std::abs(hole_cfg.id) % 10, 4, 255, 128, 0);
        }
    }

    double total_err_sq = 0.0;
    int valid_cnt = 0;
    double reproj_rmse = -1.0;
    for (size_t i = 0; i < final_obj_pts.size(); ++i) {
        const Eigen::Vector3d p_cam = R_curr * final_obj_pts[i] + t_curr;
        if (p_cam.z() < 1e-3) continue;

        const Eigen::Vector2d p_reproj(p_cam.x() / p_cam.z(), p_cam.y() / p_cam.z());
        const double err_norm = (p_reproj - final_img_pts[i]).norm();
        const double avg_f = (params_.camera.fx + params_.camera.fy) / 2.0;
        const double err_pixel = err_norm * avg_f;
        total_err_sq += err_pixel * err_pixel;
        ++valid_cnt;

        const Eigen::Vector2d px = ImageDetector::projectPoint(p_cam, params_.camera);
        if (px.x() >= 0 && px.y() >= 0) {
            vis_img.drawCircle((int)px.x(), (int)px.y(), 4, 0, 255, 0);
        }
    }

    if (valid_cnt > 0) {
        reproj_rmse = std::sqrt(total_err_sq / valid_cnt);
    }

    const std::string vis_path = params_.output_path + "/vis_board_pnp_project.bmp";
    if (!params_.timing_mode) vis_img.save(vis_path);
    const std::string vis_output = params_.timing_mode ? "disabled" : vis_path;

    std::ostringstream detect_summary;
    detect_summary << "camera=" << params_.camera.name
                   << " board=" << board_name
                   << " stage=center_recovery status=ok"
                   << " tags=" << num_detections
                   << " corners=" << final_obj_pts.size();
    if (reproj_rmse >= 0.0) {
        detect_summary << " rmse_px=" << reproj_rmse
                       << " reproj_corners=" << valid_cnt;
    } else {
        detect_summary << " rmse_px=na"
                       << " reproj_corners=" << valid_cnt;
    }
    detect_summary << " holes=" << detected_centers.size() << "/" << min_required_holes
                   << " output=" << vis_output;
    LOG_SUCCESS() << detect_summary.str();

    apriltag_detections_destroy(detections);
    apriltag_detector_destroy(td);
    tag36h11_destroy(tf);

    return (detected_centers.size() >= static_cast<size_t>(min_required_holes));
}
