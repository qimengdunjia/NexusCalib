/**
 * @file image_algo.hpp
 * @brief 图像侧外参与圆心恢复接口声明。
 * @details 负责基于 AprilTag 的相机位姿估计、圆心恢复与投影工具函数。
 */
#ifndef IMAGE_ALGO_HPP
#define IMAGE_ALGO_HPP

#include "common.hpp"
#include "bmp_io.hpp"
#include <Eigen/Dense>
#include <vector>

class ImageDetector {
public:
    /**
     * @brief 构造图像检测器。
     * @param params 当前相机、标定板与输出路径参数。
     */
    ImageDetector(const Params& params);

    /**
     * @brief 基于车身坐标系模型执行相机到车身求解。
     * @param image 输入图像。
     * @param detected_centers 输出：相机坐标系下的圆心集合。
     * @return true 表示求解成功。
     */
    bool detect(const Bitmap& image, PointCloud& detected_centers);

    /**
     * @brief 基于单块标定板执行相机系圆心恢复。
     * @param image 输入图像。
     * @param board_name 当前处理的标定板名称，仅用于日志与可视化输出。
     * @param detected_centers 输出：相机坐标系下的圆心集合。
     * @param recovered_pixels 输出：恢复出的圆心像素坐标（可选）。
     * @return true 表示该板圆心恢复成功。
     */
    bool detectBoardCenters(const Bitmap& image,
                            const std::string& board_name,
                            PointCloud& detected_centers,
                            std::vector<Eigen::Vector2f>* recovered_pixels = nullptr);

    /**
     * @brief 检测单块标定板的 AprilTag 角点观测。
     * @param image 输入图像。
     * @param board_name 当前处理的标定板名称，仅用于日志与输出记录。
     * @param corners 输出：匹配到当前板配置的 Tag 角点观测。
     * @param vis 输出：绘制原始 Tag 角点的调试图（可选）。
     * @return true 表示检测到至少一个属于当前板的有效 Tag 角点。
     */
    bool detectBoardTagCorners(const Bitmap& image,
                               const std::string& board_name,
                               std::vector<ImageCornerObservation>& corners,
                               Bitmap* vis = nullptr);

    /**
     * @brief 获取基于车身坐标系求解出的 T_cam_body。
     * @return 满足 P_cam = T_cam_body * P_body 的 4x4 变换矩阵。
     */
    Eigen::Matrix4f getExtrinsics() const { return T_cam_body_; }

    /**
     * @brief 将相机坐标系三维点投影到像素平面。
     * @param p_cam 相机坐标系三维点。
     * @param cam 相机内参与畸变配置。
     * @return 像素坐标。
     */
    static Eigen::Vector2d projectPoint(const Eigen::Vector3d& p_cam, const CameraConfig& cam);

    /**
     * @brief 将像素点去畸变到归一化平面。
     * @param p_pixel 输入像素坐标。
     * @param cam 相机内参与畸变配置。
     * @return 去畸变后的归一化坐标。
     */
    static Eigen::Vector2d undistortPoint(const Eigen::Vector2d& p_pixel, const CameraConfig& cam);

    /**
     * @brief 基于 3D 点和归一化图像点求解 object->camera 位姿。
     * @param object_points 物体坐标系下的 3D 点。
     * @param normalized_points 与 3D 点一一对应的去畸变归一化图像点。
     * @param T_object_to_camera 输出：满足 P_camera = T_object_to_camera * P_object 的 4x4 变换。
     * @return true 表示 PnP 求解成功。
     */
    static bool solvePnP(const std::vector<Eigen::Vector3d>& object_points,
                         const std::vector<Eigen::Vector2d>& normalized_points,
                         Eigen::Matrix4f& T_object_to_camera);

private:
    Params params_;
    Eigen::Matrix4f T_cam_body_ = Eigen::Matrix4f::Identity();

    // 相机内参矩阵 (3x3)
    Eigen::Matrix3d K_;
    // 畸变系数
    Eigen::VectorXd D_; // k1, k2, p1, p2
};

#endif // IMAGE_ALGO_HPP
