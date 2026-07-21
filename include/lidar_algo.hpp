/**
 * @file lidar_algo.hpp
 * @brief 激光雷达标靶检测器声明。
 * @details 定义 LiDAR 标靶平面提取、候选上下文构建与 model_guided 圆心提取入口，
 *          供标定流水线复用。
 */

#ifndef LIDAR_ALGO_HPP
#define LIDAR_ALGO_HPP

#include "common.hpp"
#include "lidar_candidate_search.hpp"

#include <vector>

/**
 * @brief 激光雷达标靶检测器。
 * @details 对输入点云执行 ROI 过滤、平面拟合、平面对齐以及圆心检测，
 *          并缓存中间结果供调试输出使用。
 */
class LidarDetector {
public:
    /**
     * @brief 构造激光雷达检测器。
     * @param params 标定与检测所需的全局参数。
     */
    explicit LidarDetector(const Params& params);

    /**
     * @brief 检测输入点云中的标靶孔中心。
     * @param input_cloud 输入原始点云。
     * @param detected_centers 输出检测到的圆心集合。
     * @param detected_hole_ids 可选输出：与圆心一一对应的 hole id。
     * @return 检测成功返回 true，否则返回 false。
     */
    bool detect(const PointCloud& input_cloud,
                const Eigen::Matrix4f& T_board_to_body,
                PointCloud& detected_centers,
                std::vector<int>* detected_hole_ids = nullptr);

    /**
     * @brief 获取平面拟合后的内点云。
     * @return 平面内点点云引用。
     */
    const PointCloud& getPlaneCloud() const { return plane_cloud_; }

    /**
     * @brief 按 ROI 过滤输入点云，仅对携带 intensity 字段的点应用强度阈值。
     * @param input 输入原始点云。
     * @param output 输出过滤后的点云。
     */
    void filterCloud(const PointCloud& input, PointCloud& output);

private:
    /**
     * @brief 圆心提取共享上下文。
     * @details 将平面对齐结果与统一候选搜索产物在入口阶段一次性准备好，
     *          供 model_guided 策略直接复用，避免重复构建大点云与候选集合。
     */
    struct CenterExtractionContext {
        const PointCloud* aligned_cloud = nullptr;  // 仅在 detect() 当前调用链内有效，避免重复拷贝大点云
        Eigen::Matrix3f rotation_matrix = Eigen::Matrix3f::Identity();  // 平面对齐旋转矩阵
        Eigen::Vector3f centroid = Eigen::Vector3f::Zero();             // 原始平面点云质心
        Eigen::Matrix4f T_board_to_body = Eigen::Matrix4f::Identity();   // pipeline 估计得到的 board->body 参考位姿
        int min_required_holes = 0;                                     // 当前板按 visible_hole_ids 决定的必需圆心数量
        float circle_radius = 0.0f;                                     // 当前板理论圆半径
        bool candidate_search_ok = false;                               // 候选圆心搜索是否达到可见孔数量要求
        lidar_candidate::CandidateSearchArtifacts candidate_artifacts;   // model_guided 使用的候选搜索产物
    };

    Params params_;           // 检测流程共享参数
    PointCloud plane_cloud_;  // 拟合平面后的内点

    /**
     * @brief 构建 model_guided 使用的圆心提取上下文。
     * @param aligned_cloud 已对齐到板平面的点云。
     * @param rotation_matrix 对齐旋转矩阵。
     * @param centroid 原始平面点云质心。
     * @param context 输出：共享上下文。
     * @return 构建成功返回 true，否则返回 false。
     */
    bool buildCenterExtractionContext(const PointCloud& aligned_cloud,
                                      const Eigen::Matrix3f& rotation_matrix,
                                      const Eigen::Vector3f& centroid,
                                      const Eigen::Matrix4f& T_board_to_body,
                                      CenterExtractionContext& context);

    /**
     * @brief 使用 RANSAC 拟合平面并提取内点。
     * @param cloud 输入点云。
     * @param plane_coeffs 输出平面系数 `(nx, ny, nz, d)`。
     * @param inliers 输出平面内点集合。
     * @return 拟合成功返回 true，否则返回 false。
     */
    bool fitPlaneRANSAC(const PointCloud& cloud, Eigen::Vector4f& plane_coeffs, PointCloud& inliers);

    /**
     * @brief 将平面点云对齐到 `Z=0` 平面。
     * @param cloud 输入平面点云。
     * @param plane_coeffs 平面系数。
     * @param aligned_cloud 输出对齐后的点云。
     * @param rotation_matrix 输出对齐旋转矩阵。
     * @param centroid 输出原始点云质心。
     */
    void alignToOrigin(const PointCloud& cloud,
                       const Eigen::Vector4f& plane_coeffs,
                       PointCloud& aligned_cloud,
                       Eigen::Matrix3f& rotation_matrix,
                       Eigen::Vector3f& centroid);

    /**
     * @brief 执行 model_guided 圆心提取策略。
     * @param context 共享圆心提取上下文。
     * @param detected_centers 输出检测到的圆心集合。
     * @param detected_hole_ids 可选输出：与圆心一一对应的 hole id。
     * @return 提取成功返回 true，否则返回 false。
     */
    bool detectByModelGuided(const CenterExtractionContext& context,
                             PointCloud& detected_centers,
                             std::vector<int>* detected_hole_ids);
};

#endif  // LIDAR_ALGO_HPP
