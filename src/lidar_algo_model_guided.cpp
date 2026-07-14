/**
 * @file lidar_algo_model_guided.cpp
 * @brief model_guided 激光雷达圆心提取实现。
 * @details 基于共享候选搜索结果先估计模板初始位姿，再固定一次支持点样本，
 *          之后在这批固定样本上做 pose-only 优化，最终统一生成圆心。
 */

#include "lidar_algo.hpp"
#include "calibration.hpp"
#include "file_io.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kEps = 1e-6f;

using lidar_candidate::CenterCandidate;
using lidar_candidate::CandidateSearchArtifacts;
using lidar_candidate::SpatialHash;

/**
 * @brief 初始化 pose 时允许尝试的 board 二维模板方向。
 * @details 候选 hole-id 已由三维匹配确定；这里仅修正 board 坐标系到 LiDAR 对齐平面坐标系的板内朝向。
 */
enum class InitialTemplateVariant {
    kIdentity = 0,
    kMirrorX,
    kMirrorY,
    kRotate180,
};

/**
 * @brief 二维刚体位姿估计结果。
 * @details 保存模板孔位到当前点云支持圆环之间的旋转、平移和初始化匹配评分。
 */
struct Pose2D {
    float theta = 0.0f;                                      // 板模型在对齐平面内的旋转角
    Eigen::Matrix2f R = Eigen::Matrix2f::Identity();         // 与 theta 同步的二维旋转矩阵
    Eigen::Vector2f t = Eigen::Vector2f::Zero();             // 板模型在对齐平面内的平移向量
    int matched = 0;                                         // 初始化阶段成功匹配到的候选孔数量
    float score = -std::numeric_limits<float>::infinity();   // 初始化位姿综合评分
};

/**
 * @brief 初始化 pose 方向变体的评估结果。
 */
struct InitialPoseVariantFit {
    InitialTemplateVariant variant = InitialTemplateVariant::kIdentity; // 当前模板方向变体。
    Pose2D pose;                                                        // 当前变体拟合出的初始 pose。
    std::vector<Eigen::Vector2f> model_pts;                             // 已应用方向变体的模板点。
    float rmse = std::numeric_limits<float>::infinity();                // 同 ID pose 圆心到候选圆心的 RMSE。
    float max_error = std::numeric_limits<float>::infinity();           // 同 ID pose 圆心到候选圆心的最大误差。
};

/**
 * @brief 固定支持点采样得到的单个支持点样本。
 * @details 样本仅保存固定采样信息；残差必须在当前 trial pose 下实时重算。
 */
struct FrozenPoseSupportSample {
    int point_index = -1;                     // 支持点在 aligned_cloud 中的索引
    float density_weight = 1.0f;              // 共享候选搜索阶段给出的点级密度权重
    int bin_index = -1;                       // 样本所属角度 bin 编号
    float angle = 0.0f;                       // 以固定采样参考圆心为参考的极角
    float distance_to_anchor_center = 0.0f;   // 点到固定采样参考圆心的距离
};

/**
 * @brief 固定支持点采样得到的整板支持点样本集。
 * @details anchor_centers_2d 与支持点样本均固定在同一次采样结果上，
 *          优化阶段只允许在这批固定样本上重算 live residual。
 */
struct FrozenPoseSupports {
    std::vector<Eigen::Vector2f> anchor_centers_2d;                         // 固定采样时的参考圆心
    std::vector<std::vector<FrozenPoseSupportSample>> per_hole_supports;    // 每个理论孔冻结的支持点样本
    std::vector<int> per_hole_nonempty_bin_count;                           // 每孔至少保留 1 个点的 bin 数量
    std::vector<int> per_hole_neighbor_count;                               // 每孔查询到的原始邻域点数量
};

/**
 * @brief model_guided 固定支持点采样与优化配置。
 * @details 第一版仅保留最小参数集合，避免旧版 support_band schedule 继续影响行为。
 */
struct ModelGuidedSupportSamplingConfig {
    float search_radius = 0.0f;    // 固定采样使用的近邻查询半径
    int bin_count = 24;            // 每个理论孔的角度离散 bin 数
    int top_k_per_bin = 3;         // 每个 bin 保留的最近样本数量
    float robust_delta = 0.0f;     // Huber 鲁棒权重阈值
    int max_iters = 8;             // 固定样本 pose-only 优化最大迭代轮数
};

/**
 * @brief pose-only 全局优化统计。
 * @details 汇总全局代价、RMSE 以及逐孔支持情况，供优化接受、最终验收和日志输出复用。
 */
struct PoseSupportStats {
    float total_cost = std::numeric_limits<float>::infinity();    // 加权鲁棒目标函数值
    float rmse = std::numeric_limits<float>::infinity();          // 全部支持点的未加权径向 RMSE
    int inlier_count = 0;                                         // 最终进入目标函数的支持点数量
    int supported_hole_count = 0;                                 // 至少获得一个支持点的孔数量
    std::vector<int> per_hole_support_count;                      // 每孔支持点数量
    std::vector<float> per_hole_rmse;                             // 每孔径向 RMSE
    std::vector<float> per_hole_coverage;                         // 每孔角向覆盖率
    std::vector<int> per_hole_nonempty_bin_count;                 // 每孔非空角度 bin 数量
    std::vector<int> per_hole_neighbor_count;                     // 每孔原始邻域点数量
    int bin_count = 0;                                            // 当前固定采样配置的总 bin 数
    int top_k_per_bin = 0;                                        // 当前固定采样配置的每 bin top-k
    float search_radius = 0.0f;                                   // 当前固定采样使用的近邻半径
};

/**
 * @brief pose-only 优化器输出。
 * @details 保存最优 pose、对应支持点/统计以及优化状态，供主流程统一处理。
 */
struct PoseOptimizationResult {
    Pose2D pose;                       // 优化得到的最优 pose
    FrozenPoseSupports supports;       // 优化中固定使用的支持点样本
    PoseSupportStats stats;            // 最终 pose 在固定支持点上的统计量
    bool converged = false;            // 是否因步长或代价改善极小而收敛
    bool diverged = false;             // 是否发生明显发散或无法评估
    int iterations = 0;                // 实际执行的迭代轮数
};

/**
 * @brief model_guided 最终输出汇总。
 * @details 同时保存支持点、可视化点云、最终统计和有效圆心数量，便于统一写调试文件。
 */
struct ModelGuidedPoseSummary {
    PointCloud support_cloud_aligned;      // 对齐平面坐标系下最终参与拟合的支持点，供内部调试复用
    PointCloud support_vis_cloud;          // 原始坐标系下的支持点与圆心 marker
    PointCloudRGB vis_cloud;               // 原始坐标系下的彩色圆心 marker
    PoseSupportStats pose_stats;           // 最终 pose 的统计量
    int output_center_count = 0;           // 基于统一 pose 输出的圆心数量
};

/**
 * @brief 根据当前 pose 计算所有理论孔的二维圆心。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 当前二维 pose。
 * @param centers_2d 输出当前 pose 下的 live 圆心。
 */
void computePoseCenters2D(const std::vector<Eigen::Vector2f>& matched_model_pts,
                          const Pose2D& pose,
                          std::vector<Eigen::Vector2f>& centers_2d);

/**
 * @brief 按角度分 bin 并在每个 bin 中保留离 anchor center 最近的 top-k 点。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param density_weights 点级密度权重。
 * @param neighbor_indices 当前理论孔查询到的邻域点索引。
 * @param anchor_center_2d 当前固定采样使用的参考圆心。
 * @param bin_count 角度 bin 数量。
 * @param top_k_per_bin 每个 bin 保留的最近样本数量。
 * @param hole_supports 输出冻结样本。
 * @param nonempty_bin_count 输出至少保留 1 个点的 bin 数量。
 */
void selectTopKSupportsPerAngularBin(const PointCloud& aligned_cloud,
                                     const std::vector<float>& density_weights,
                                     const std::vector<int>& neighbor_indices,
                                     const Eigen::Vector2f& anchor_center_2d,
                                     int bin_count,
                                     int top_k_per_bin,
                                     std::vector<FrozenPoseSupportSample>& hole_supports,
                                     int& nonempty_bin_count);

/**
 * @brief 按当前 pose 冻结整板支持点样本。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param search_grid 二维空间哈希。
 * @param density_weights 点级密度权重。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 当前 pose。
 * @param sampling_config 固定支持点采样配置。
 * @param supports 输出整板冻结样本。
 */
void collectFrozenSupportsForPose(const PointCloud& aligned_cloud,
                                  SpatialHash& search_grid,
                                  const std::vector<float>& density_weights,
                                  const std::vector<Eigen::Vector2f>& matched_model_pts,
                                  const Pose2D& pose,
                                  const ModelGuidedSupportSamplingConfig& sampling_config,
                                  FrozenPoseSupports& supports);

/**
 * @brief 在固定支持点样本上评估当前 pose 的径向残差统计。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 当前 pose。
 * @param circle_radius 理论圆半径。
 * @param supports 当前固定使用的支持点样本。
 * @param sampling_config 固定支持点采样配置。
 * @param compute_coverage 是否计算逐孔角向覆盖率。
 * @param live_centers_2d 输出当前 pose 下的 live 圆心。
 * @return 当前 pose 的统计量。
 */
PoseSupportStats evaluateFrozenSupportsAtPose(const PointCloud& aligned_cloud,
                                              const std::vector<Eigen::Vector2f>& matched_model_pts,
                                              const Pose2D& pose,
                                              float circle_radius,
                                              const FrozenPoseSupports& supports,
                                              const ModelGuidedSupportSamplingConfig& sampling_config,
                                              bool compute_coverage,
                                              std::vector<Eigen::Vector2f>& live_centers_2d);

/**
 * @brief 将角度规范到 [-pi, pi]。
 * @param theta 输入角度。
 * @return 规范后的角度。
 */
float normalizeAngle(float theta) {
    while (theta > kPi) theta -= 2.0f * kPi;
    while (theta < -kPi) theta += 2.0f * kPi;
    return theta;
}

/**
 * @brief 根据旋转角生成二维旋转矩阵。
 * @param theta 旋转角，单位弧度。
 * @return 对应二维旋转矩阵。
 */
Eigen::Matrix2f rotation2D(float theta) {
    const float c = std::cos(theta);
    const float s = std::sin(theta);
    Eigen::Matrix2f R;
    R << c, -s,
         s, c;
    return R;
}

/**
 * @brief 计算二维旋转矩阵对角度的一阶导数。
 * @param theta 当前旋转角，单位弧度。
 * @return dR/dtheta。
 */
Eigen::Matrix2f rotation2DDerivative(float theta) {
    const float c = std::cos(theta);
    const float s = std::sin(theta);
    Eigen::Matrix2f dR;
    dR << -s, -c,
           c, -s;
    return dR;
}

/**
 * @brief 从旋转矩阵中恢复二维旋转角。
 * @param R 二维旋转矩阵。
 * @return 对应旋转角，单位弧度。
 */
float extractThetaFromRotation(const Eigen::Matrix2f& R) {
    return std::atan2(R(1, 0), R(0, 0));
}

/**
 * @brief 同步 Pose2D 中的旋转矩阵。
 * @param pose 待同步的位姿。
 */
void syncPoseRotation(Pose2D& pose) {
    pose.theta = normalizeAngle(pose.theta);
    pose.R = rotation2D(pose.theta);
}

/**
 * @brief 将对齐平面坐标系中的点回投到原始 LiDAR 坐标系。
 * @param point_aligned 对齐平面坐标系中的三维点。
 * @param intensity 输出点强度。
 * @param rotation_inv 对齐旋转矩阵的逆矩阵。
 * @param centroid 原始平面点云质心。
 * @return 原始坐标系中的点。
 */
Point3D transformAlignedPointToOriginal(const Eigen::Vector3f& point_aligned,
                                        float intensity,
                                        const Eigen::Matrix3f& rotation_inv,
                                        const Eigen::Vector3f& centroid) {
    const Eigen::Vector3f point_orig = rotation_inv * point_aligned + centroid;
    return Point3D(point_orig.x(), point_orig.y(), point_orig.z(), intensity);
}

/**
 * @brief 将对齐平面坐标系中的点回投到原始 LiDAR 坐标系。
 * @param point_aligned 对齐平面坐标系中的点。
 * @param rotation_inv 对齐旋转矩阵的逆矩阵。
 * @param centroid 原始平面点云质心。
 * @return 原始坐标系中的点。
 */
Point3D transformAlignedPointToOriginal(const Point3D& point_aligned,
                                        const Eigen::Matrix3f& rotation_inv,
                                        const Eigen::Vector3f& centroid) {
    return transformAlignedPointToOriginal(point_aligned, point_aligned.intensity, rotation_inv, centroid);
}

/**
 * @brief 将对齐平面坐标系中的点回投为带颜色的原始坐标系点。
 * @param point_aligned 对齐平面坐标系中的三维点。
 * @param intensity 输出点强度。
 * @param rotation_inv 对齐旋转矩阵的逆矩阵。
 * @param centroid 原始平面点云质心。
 * @param r 红色通道。
 * @param g 绿色通道。
 * @param b 蓝色通道。
 * @return 原始坐标系中的彩色点。
 */
PointRGB transformAlignedPointToOriginalRGB(const Eigen::Vector3f& point_aligned,
                                            float intensity,
                                            const Eigen::Matrix3f& rotation_inv,
                                            const Eigen::Vector3f& centroid,
                                            uint8_t r,
                                            uint8_t g,
                                            uint8_t b) {
    const Eigen::Vector3f point_orig = rotation_inv * point_aligned + centroid;
    return {point_orig.x(), point_orig.y(), point_orig.z(), intensity, r, g, b};
}

/**
 * @brief 在原始坐标系点云中追加圆心 marker。
 * @param center_2d 对齐平面坐标系下的二维圆心。
 * @param marker_step 十字 marker 的步长。
 * @param rotation_inv 对齐旋转矩阵的逆矩阵。
 * @param centroid 原始平面点云质心。
 * @param vis_cloud 输出点云。
 */
void appendCenterMarkerInOriginalFrame(const Eigen::Vector2f& center_2d,
                                       float marker_step,
                                       const Eigen::Matrix3f& rotation_inv,
                                       const Eigen::Vector3f& centroid,
                                       PointCloud& vis_cloud) {
    vis_cloud.push_back(transformAlignedPointToOriginal(Eigen::Vector3f(center_2d.x(), center_2d.y(), 0.0f), 10.0f,
                                                        rotation_inv, centroid));
    vis_cloud.push_back(transformAlignedPointToOriginal(
        Eigen::Vector3f(center_2d.x() + marker_step, center_2d.y(), 0.0f), 10.0f, rotation_inv, centroid));
    vis_cloud.push_back(transformAlignedPointToOriginal(
        Eigen::Vector3f(center_2d.x() - marker_step, center_2d.y(), 0.0f), 10.0f, rotation_inv, centroid));
    vis_cloud.push_back(transformAlignedPointToOriginal(
        Eigen::Vector3f(center_2d.x(), center_2d.y() + marker_step, 0.0f), 10.0f, rotation_inv, centroid));
    vis_cloud.push_back(transformAlignedPointToOriginal(
        Eigen::Vector3f(center_2d.x(), center_2d.y() - marker_step, 0.0f), 10.0f, rotation_inv, centroid));
}

/**
 * @brief 在原始坐标系彩色点云中追加圆心 marker。
 * @param center_2d 对齐平面坐标系下的二维圆心。
 * @param marker_step 十字 marker 的步长。
 * @param rotation_inv 对齐旋转矩阵的逆矩阵。
 * @param centroid 原始平面点云质心。
 * @param r 红色通道。
 * @param g 绿色通道。
 * @param b 蓝色通道。
 * @param vis_cloud 输出彩色点云。
 */
void appendCenterMarkerInOriginalFrame(const Eigen::Vector2f& center_2d,
                                       float marker_step,
                                       const Eigen::Matrix3f& rotation_inv,
                                       const Eigen::Vector3f& centroid,
                                       uint8_t r,
                                       uint8_t g,
                                       uint8_t b,
                                       PointCloudRGB& vis_cloud) {
    vis_cloud.push_back(transformAlignedPointToOriginalRGB(Eigen::Vector3f(center_2d.x(), center_2d.y(), 0.0f),
                                                           1.0f, rotation_inv, centroid, r, g, b));
    vis_cloud.push_back(transformAlignedPointToOriginalRGB(
        Eigen::Vector3f(center_2d.x() + marker_step, center_2d.y(), 0.0f), 1.0f, rotation_inv, centroid, r, g, b));
    vis_cloud.push_back(transformAlignedPointToOriginalRGB(
        Eigen::Vector3f(center_2d.x() - marker_step, center_2d.y(), 0.0f), 1.0f, rotation_inv, centroid, r, g, b));
    vis_cloud.push_back(transformAlignedPointToOriginalRGB(
        Eigen::Vector3f(center_2d.x(), center_2d.y() + marker_step, 0.0f), 1.0f, rotation_inv, centroid, r, g, b));
    vis_cloud.push_back(transformAlignedPointToOriginalRGB(
        Eigen::Vector3f(center_2d.x(), center_2d.y() - marker_step, 0.0f), 1.0f, rotation_inv, centroid, r, g, b));
}

/**
 * @brief 计算一组角度的角向覆盖率。
 * @param angles 围绕圆心的角度集合，单位弧度。
 * @return 覆盖率，范围 [0, 1]。
 */
float computeAngularCoverage(std::vector<float> angles) {
    if (angles.size() < 3) return 0.0f;

    std::sort(angles.begin(), angles.end());
    float max_gap = 0.0f;
    for (size_t i = 0; i + 1 < angles.size(); ++i) {
        max_gap = std::max(max_gap, angles[i + 1] - angles[i]);
    }
    const float wrap_gap = (2.0f * kPi + angles.front()) - angles.back();
    max_gap = std::max(max_gap, wrap_gap);
    return 1.0f - max_gap / (2.0f * kPi);
}

/**
 * @brief 估计二维刚体变换。
 * @param src 模板点。
 * @param dst 目标点。
 * @param R 输出旋转矩阵。
 * @param t 输出平移向量。
 * @return 估计成功返回 true。
 */
bool estimateRigid2D(const std::vector<Eigen::Vector2f>& src,
                     const std::vector<Eigen::Vector2f>& dst,
                     Eigen::Matrix2f& R,
                     Eigen::Vector2f& t) {
    if (src.size() != dst.size() || src.size() < 2) return false;

    Eigen::Vector2f src_mean = Eigen::Vector2f::Zero();
    Eigen::Vector2f dst_mean = Eigen::Vector2f::Zero();
    for (size_t i = 0; i < src.size(); ++i) {
        src_mean += src[i];
        dst_mean += dst[i];
    }
    src_mean /= static_cast<float>(src.size());
    dst_mean /= static_cast<float>(dst.size());

    Eigen::Matrix2f H = Eigen::Matrix2f::Zero();
    for (size_t i = 0; i < src.size(); ++i) {
        H += (src[i] - src_mean) * (dst[i] - dst_mean).transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix2f> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix2f U = svd.matrixU();
    Eigen::Matrix2f V = svd.matrixV();
    R = V * U.transpose();
    if (R.determinant() < 0.0f) {
        V.col(1) *= -1.0f;
        R = V * U.transpose();
    }
    t = dst_mean - R * src_mean;
    return true;
}

float computeRigid2DRmse(const std::vector<Eigen::Vector2f>& src,
                         const std::vector<Eigen::Vector2f>& dst,
                         const Eigen::Matrix2f& R,
                         const Eigen::Vector2f& t) {
    if (src.size() != dst.size() || src.empty()) return std::numeric_limits<float>::infinity();

    float sq_sum = 0.0f;
    for (size_t i = 0; i < src.size(); ++i) {
        const Eigen::Vector2f diff = R * src[i] + t - dst[i];
        sq_sum += diff.squaredNorm();
    }
    return std::sqrt(sq_sum / static_cast<float>(src.size()));
}

/**
 * @brief 返回初始化模板方向变体的可读名称。
 * @param variant 待格式化的模板方向变体。
 * @return 变体名称字符串。
 */
const char* initialTemplateVariantName(InitialTemplateVariant variant) {
    switch (variant) {
        case InitialTemplateVariant::kIdentity:
            return "identity";
        case InitialTemplateVariant::kMirrorX:
            return "mirror_x";
        case InitialTemplateVariant::kMirrorY:
            return "mirror_y";
        case InitialTemplateVariant::kRotate180:
            return "rotate_180";
    }
    return "unknown";
}

/**
 * @brief 将指定方向变体应用到 board 二维模板点。
 * @param pts 待原地变换的模板点。
 * @param variant 需要应用的方向变体。
 */
void applyInitialTemplateVariantInPlace(std::vector<Eigen::Vector2f>& pts,
                                        InitialTemplateVariant variant) {
    for (auto& pt : pts) {
        switch (variant) {
            case InitialTemplateVariant::kIdentity:
                break;
            case InitialTemplateVariant::kMirrorX:
                pt.x() = -pt.x();
                break;
            case InitialTemplateVariant::kMirrorY:
                pt.y() = -pt.y();
                break;
            case InitialTemplateVariant::kRotate180:
                pt = -pt;
                break;
        }
    }
}

/**
 * @brief 判断左侧初始化 pose 变体是否优于右侧。
 * @param lhs 左侧候选。
 * @param rhs 右侧候选。
 * @return 左侧更优返回 true。
 */
bool initialPoseFitLess(const InitialPoseVariantFit& lhs,
                        const InitialPoseVariantFit& rhs) {
    if (std::abs(lhs.rmse - rhs.rmse) > 1e-6f) return lhs.rmse < rhs.rmse;
    if (std::abs(lhs.max_error - rhs.max_error) > 1e-6f) return lhs.max_error < rhs.max_error;
    return static_cast<int>(lhs.variant) < static_cast<int>(rhs.variant);
}

/**
 * @brief 计算同 ID 的 pose 圆心到候选圆心的最大二维误差。
 * @param src 已应用方向变体的模板点。
 * @param dst 与 hole id 对齐的候选圆心。
 * @param R 模板到候选的旋转矩阵。
 * @param t 模板到候选的平移向量。
 * @return 最大二维误差，单位米。
 */
float computeRigid2DMaxError(const std::vector<Eigen::Vector2f>& src,
                             const std::vector<Eigen::Vector2f>& dst,
                             const Eigen::Matrix2f& R,
                             const Eigen::Vector2f& t) {
    if (src.size() != dst.size() || src.empty()) return std::numeric_limits<float>::infinity();

    float max_error = 0.0f;
    for (size_t i = 0; i < src.size(); ++i) {
        const float error = (R * src[i] + t - dst[i]).norm();
        max_error = std::max(max_error, error);
    }
    return max_error;
}

/**
 * @brief 根据同 ID 候选圆心选择最能保持对应关系的初始 pose。
 * @param base_model_pts 原始 board 坐标系二维模板点。
 * @param observed_pts 与模板点按 hole id 对齐的候选圆心。
 * @param out 输出最优方向变体和初始 pose。
 * @return 找到可用初始 pose 返回 true。
 */
bool selectInitialPoseVariant(const std::vector<Eigen::Vector2f>& base_model_pts,
                              const std::vector<Eigen::Vector2f>& observed_pts,
                              InitialPoseVariantFit& out) {
    if (base_model_pts.size() != observed_pts.size() ||
        base_model_pts.size() < static_cast<size_t>(constants::kMinCentersForPoseInitialization)) {
        return false;
    }

    bool found = false;
    InitialPoseVariantFit best_fit;
    for (InitialTemplateVariant variant : {InitialTemplateVariant::kIdentity,
                                           InitialTemplateVariant::kMirrorX,
                                           InitialTemplateVariant::kMirrorY,
                                           InitialTemplateVariant::kRotate180}) {
        std::vector<Eigen::Vector2f> variant_model_pts = base_model_pts;
        applyInitialTemplateVariantInPlace(variant_model_pts, variant);

        Eigen::Matrix2f R = Eigen::Matrix2f::Identity();
        Eigen::Vector2f t = Eigen::Vector2f::Zero();
        if (!estimateRigid2D(variant_model_pts, observed_pts, R, t)) continue;

        const float rmse = computeRigid2DRmse(variant_model_pts, observed_pts, R, t);
        const float max_error = computeRigid2DMaxError(variant_model_pts, observed_pts, R, t);
        if (!std::isfinite(rmse) || !std::isfinite(max_error)) continue;

        InitialPoseVariantFit fit;
        fit.variant = variant;
        fit.model_pts = std::move(variant_model_pts);
        fit.rmse = rmse;
        fit.max_error = max_error;
        fit.pose = Pose2D();
        fit.pose.theta = extractThetaFromRotation(R);
        fit.pose.t = t;
        fit.pose.matched = static_cast<int>(observed_pts.size());
        fit.pose.score = -rmse;
        syncPoseRotation(fit.pose);

        if (!found || initialPoseFitLess(fit, best_fit)) {
            found = true;
            best_fit = std::move(fit);
        }
    }

    if (!found) return false;
    out = std::move(best_fit);
    return true;
}

/**
 * @brief Huber 鲁棒权重。
 * @param residual 当前残差。
 * @param delta Huber 截断阈值。
 * @return 对应鲁棒权重。
 */
float huberWeight(float residual, float delta) {
    const float a = std::abs(residual);
    if (a <= delta) return 1.0f;
    return delta / std::max(a, 1e-6f);
}

/**
 * @brief 根据当前 pose 计算所有理论孔的二维圆心。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 当前二维 pose。
 * @param centers_2d 输出当前 pose 下的 live 圆心。
 */
void computePoseCenters2D(const std::vector<Eigen::Vector2f>& matched_model_pts,
                          const Pose2D& pose,
                          std::vector<Eigen::Vector2f>& centers_2d) {
    centers_2d.clear();
    centers_2d.reserve(matched_model_pts.size());
    for (const auto& model_pt : matched_model_pts) {
        centers_2d.push_back(pose.R * model_pt + pose.t);
    }
}

/**
 * @brief 将极角映射到固定角度 bin。
 * @param angle 极角，范围允许任意弧度值。
 * @param bin_count 角度 bin 数量。
 * @return 对应 bin 编号；bin_count 非法时返回 -1。
 */
int computeAngularBinIndex(float angle, int bin_count) {
    if (bin_count <= 0) return -1;
    const float normalized = (normalizeAngle(angle) + kPi) / (2.0f * kPi);
    const float clamped = std::clamp(normalized, 0.0f, 1.0f - 1e-6f);
    return std::clamp(static_cast<int>(clamped * static_cast<float>(bin_count)), 0, bin_count - 1);
}

/**
 * @brief 按角度分 bin 并在每个 bin 中保留离 anchor center 最近的 top-k 点。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param density_weights 点级密度权重。
 * @param neighbor_indices 当前理论孔查询到的邻域点索引。
 * @param anchor_center_2d 当前固定采样使用的参考圆心。
 * @param bin_count 角度 bin 数量。
 * @param top_k_per_bin 每个 bin 保留的最近样本数量。
 * @param hole_supports 输出冻结样本。
 * @param nonempty_bin_count 输出至少保留 1 个点的 bin 数量。
 */
void selectTopKSupportsPerAngularBin(const PointCloud& aligned_cloud,
                                     const std::vector<float>& density_weights,
                                     const std::vector<int>& neighbor_indices,
                                     const Eigen::Vector2f& anchor_center_2d,
                                     int bin_count,
                                     int top_k_per_bin,
                                     std::vector<FrozenPoseSupportSample>& hole_supports,
                                     int& nonempty_bin_count) {
    hole_supports.clear();
    nonempty_bin_count = 0;
    if (bin_count <= 0 || top_k_per_bin <= 0) return;

    std::vector<std::vector<FrozenPoseSupportSample>> bin_samples(static_cast<size_t>(bin_count));
    for (int point_idx : neighbor_indices) {
        if (point_idx < 0 || point_idx >= static_cast<int>(aligned_cloud.size())) continue;

        const auto& point = aligned_cloud[point_idx];
        const Eigen::Vector2f diff(point.x() - anchor_center_2d.x(), point.y() - anchor_center_2d.y());
        const float distance = diff.norm();
        if (distance < kEps) continue;

        const float angle = std::atan2(diff.y(), diff.x());
        const int bin_index = computeAngularBinIndex(angle, bin_count);
        if (bin_index < 0) continue;

        FrozenPoseSupportSample sample;
        sample.point_index = point_idx;
        sample.density_weight =
            (point_idx < static_cast<int>(density_weights.size())) ? density_weights[point_idx] : 1.0f;
        sample.bin_index = bin_index;
        sample.angle = angle;
        sample.distance_to_anchor_center = distance;
        bin_samples[bin_index].push_back(sample);
    }

    hole_supports.reserve(std::min(static_cast<int>(neighbor_indices.size()), bin_count * top_k_per_bin));
    for (auto& samples_in_bin : bin_samples) {
        if (samples_in_bin.empty()) continue;

        std::sort(samples_in_bin.begin(), samples_in_bin.end(),
                  [](const FrozenPoseSupportSample& lhs, const FrozenPoseSupportSample& rhs) {
                      if (std::abs(lhs.distance_to_anchor_center - rhs.distance_to_anchor_center) > 1e-6f) {
                          return lhs.distance_to_anchor_center < rhs.distance_to_anchor_center;
                      }
                      return lhs.point_index < rhs.point_index;
                  });

        const int keep_count = std::min(static_cast<int>(samples_in_bin.size()), top_k_per_bin);
        if (keep_count <= 0) continue;
        ++nonempty_bin_count;
        for (int idx = 0; idx < keep_count; ++idx) {
            hole_supports.push_back(samples_in_bin[idx]);
        }
    }
}

/**
 * @brief 按当前 pose 冻结整板支持点样本。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param search_grid 二维空间哈希。
 * @param density_weights 点级密度权重。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 当前 pose。
 * @param sampling_config 固定支持点采样配置。
 * @param supports 输出整板冻结样本。
 */
void collectFrozenSupportsForPose(const PointCloud& aligned_cloud,
                                  SpatialHash& search_grid,
                                  const std::vector<float>& density_weights,
                                  const std::vector<Eigen::Vector2f>& matched_model_pts,
                                  const Pose2D& pose,
                                  const ModelGuidedSupportSamplingConfig& sampling_config,
                                  FrozenPoseSupports& supports) {
    computePoseCenters2D(matched_model_pts, pose, supports.anchor_centers_2d);
    supports.per_hole_supports.assign(matched_model_pts.size(), {});
    supports.per_hole_nonempty_bin_count.assign(matched_model_pts.size(), 0);
    supports.per_hole_neighbor_count.assign(matched_model_pts.size(), 0);

    if (aligned_cloud.empty() || matched_model_pts.empty()) return;

    std::vector<int> neighbors;
    for (size_t hole_idx = 0; hole_idx < supports.anchor_centers_2d.size(); ++hole_idx) {
        const Eigen::Vector2f& anchor_center_2d = supports.anchor_centers_2d[hole_idx];
        Point3D query(anchor_center_2d.x(), anchor_center_2d.y(), 0.0f);
        neighbors.clear();
        search_grid.radiusSearch(query, sampling_config.search_radius, neighbors);
        supports.per_hole_neighbor_count[hole_idx] = static_cast<int>(neighbors.size());

        selectTopKSupportsPerAngularBin(aligned_cloud, density_weights, neighbors, anchor_center_2d,
                                        sampling_config.bin_count, sampling_config.top_k_per_bin,
                                        supports.per_hole_supports[hole_idx],
                                        supports.per_hole_nonempty_bin_count[hole_idx]);
    }
}

/**
 * @brief 统计整板冻结样本总数。
 * @param supports 当前固定使用的整板支持点样本。
 * @return 全部冻结样本数量。
 */
int countFrozenSupportSamples(const FrozenPoseSupports& supports) {
    int total_count = 0;
    for (const auto& hole_supports : supports.per_hole_supports) {
        total_count += static_cast<int>(hole_supports.size());
    }
    return total_count;
}

/**
 * @brief 估计当前 pose 相对候选圆心集合的典型平移偏差。
 * @param matched_model_pts 理论孔位模板。
 * @param candidates 候选圆心集合。
 * @param pose 待评估的二维 pose。
 * @return 典型偏差距离，单位米。
 * @details 这里不强制一一唯一匹配，而是统计每个预测孔位到最近候选圆心的距离分位数，
 *          用作初始化质量的诊断日志，不再驱动支持带调度。
 */
float estimatePoseOffsetToCandidates(const std::vector<Eigen::Vector2f>& matched_model_pts,
                                     const std::vector<CenterCandidate>& candidates,
                                     const Pose2D& pose) {
    if (matched_model_pts.empty() || candidates.empty()) return 0.0f;

    std::vector<float> nearest_distances;
    nearest_distances.reserve(matched_model_pts.size());
    for (const auto& model_point : matched_model_pts) {
        const Eigen::Vector2f pred = pose.R * model_point + pose.t;
        float best_dist = std::numeric_limits<float>::infinity();
        for (const auto& candidate : candidates) {
            best_dist = std::min(best_dist, (candidate.center - pred).norm());
        }
        if (std::isfinite(best_dist)) nearest_distances.push_back(best_dist);
    }

    if (nearest_distances.empty()) return 0.0f;
    const size_t quantile_idx =
        static_cast<size_t>(0.7f * static_cast<float>(nearest_distances.size() - 1));
    std::nth_element(nearest_distances.begin(),
                     nearest_distances.begin() + quantile_idx,
                     nearest_distances.end());
    return nearest_distances[quantile_idx];
}

bool resolveModelGuidedCircleRadius(const Params& params, float& circle_radius) {
    if (params.holes.empty()) return false;
    if (params.circle_radius <= 0.0) return false;

    circle_radius = static_cast<float>(params.circle_radius);
    return true;
}

std::string formatHoleIdList(const std::vector<int>& hole_ids) {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < hole_ids.size(); ++i) {
        if (i) oss << ",";
        oss << hole_ids[i];
    }
    oss << "]";
    return oss.str();
}

const HoleConfig* findHoleById(const std::vector<HoleConfig>& holes, int hole_id) {
    const auto it = std::find_if(holes.begin(), holes.end(),
                                 [hole_id](const HoleConfig& hole) { return hole.id == hole_id; });
    return (it == holes.end()) ? nullptr : &(*it);
}

bool buildCandidatePoseFromBoardMatch(const Params& params,
                                      const std::vector<CenterCandidate>& candidates,
                                      int min_required_holes,
                                      const Eigen::Matrix3f& rotation_matrix,
                                      const Eigen::Vector3f& centroid,
                                      const Eigen::Matrix4f& T_board_to_body,
                                      Pose2D& pose,
                                      std::vector<Eigen::Vector2f>& matched_model_pts,
                                      std::vector<int>& matched_hole_ids) {
    matched_model_pts.clear();
    matched_hole_ids.clear();
    if (candidates.size() < static_cast<size_t>(constants::kMinCentersForPoseInitialization)) return false;

    PointCloud candidate_cloud;
    candidate_cloud.reserve(candidates.size());
    const Eigen::Matrix3f rotation_inv = rotation_matrix.inverse();
    for (const auto& candidate : candidates) {
        candidate_cloud.push_back(transformAlignedPointToOriginal(
            Eigen::Vector3f(candidate.center.x(), candidate.center.y(), 0.0f),
            candidate.score, rotation_inv, centroid));
    }

    SingleBoardCandidateSelectionOptions options;
    options.prefer_direct_order = false;
    options.enforce_final_rmse_gate = false;
    options.enable_isometry_prune = false;
    options.enable_subset_distance_prune = false;
    Eigen::Vector3f board_x_direction_lidar;
    if (resolveBoardXDirectionInLidarFrame(params.lidar.active_board_name, board_x_direction_lidar)) {
        options.enable_lidar_horizontal_order_gate = true;
        options.board_x_direction_lidar = board_x_direction_lidar;
    }

    SingleBoardCandidateMatch best_match;
    if (!selectBestBoardCandidate(candidate_cloud, params.holes, min_required_holes,
                                  T_board_to_body, best_match, options)) {
        return false;
    }

    std::vector<Eigen::Vector2f> base_model_pts;
    std::vector<Eigen::Vector2f> observed_pts;
    base_model_pts.reserve(best_match.matched_hole_ids.size());
    matched_hole_ids.reserve(best_match.matched_hole_ids.size());
    observed_pts.reserve(best_match.matched_hole_ids.size());
    for (size_t i = 0; i < best_match.matched_hole_ids.size(); ++i) {
        const HoleConfig* hole = findHoleById(params.holes, best_match.matched_hole_ids[i]);
        if (hole == nullptr) {
            LOG_WARN() << "lidar=" << params.lidar.name
                       << " method=model_guided stage=candidate_initialization status=failed"
                       << " reason=missing_hole_config"
                       << " hole_id=" << best_match.matched_hole_ids[i];
            return false;
        }
        if (i >= best_match.model_to_det.size()) {
            LOG_WARN() << "lidar=" << params.lidar.name
                       << " method=model_guided stage=candidate_initialization status=failed"
                       << " reason=invalid_model_to_det_size"
                       << " model_to_det_size=" << best_match.model_to_det.size()
                       << " matched_holes=" << best_match.matched_hole_ids.size();
            return false;
        }
        const int det_idx = best_match.model_to_det[i];
        if (det_idx < 0 || det_idx >= static_cast<int>(candidates.size())) {
            LOG_WARN() << "lidar=" << params.lidar.name
                       << " method=model_guided stage=candidate_initialization status=failed"
                       << " reason=invalid_det_index"
                       << " det_index=" << det_idx
                       << " candidate_count=" << candidates.size();
            return false;
        }

        base_model_pts.emplace_back(static_cast<float>(hole->center_board.x()),
                                    static_cast<float>(hole->center_board.y()));
        matched_hole_ids.push_back(hole->id);
        observed_pts.push_back(candidates[det_idx].center);
    }

    InitialPoseVariantFit best_pose_fit;
    if (!selectInitialPoseVariant(base_model_pts, observed_pts, best_pose_fit)) {
        LOG_WARN() << "lidar=" << params.lidar.name
                   << " method=model_guided stage=candidate_initialization status=failed"
                   << " reason=estimate_rigid_pose_failed"
                   << " candidate_count=" << candidates.size();
        return false;
    }

    const float max_allowed_init_rmse =
        std::max(0.05f, static_cast<float>(params.circle_radius) * 0.75f);
    if (!std::isfinite(best_pose_fit.rmse) ||
        best_pose_fit.rmse > max_allowed_init_rmse) {
        LOG_WARN() << "lidar=" << params.lidar.name
                   << " method=model_guided stage=candidate_initialization status=failed"
                   << " reason=initial_pose_candidate_correspondence_mismatch"
                   << " candidate_count=" << candidates.size()
                   << " template_variant=" << initialTemplateVariantName(best_pose_fit.variant)
                   << " rmse_m=" << best_pose_fit.rmse
                   << " max_error_m=" << best_pose_fit.max_error
                   << " tolerance_m=" << max_allowed_init_rmse;
        return false;
    }

    pose = best_pose_fit.pose;
    matched_model_pts = std::move(best_pose_fit.model_pts);

    LOG_DEBUG() << "lidar=" << params.lidar.name
                << " method=model_guided stage=candidate_initialization status=ok"
                << " candidate_count=" << candidates.size()
                << " best_board_rmse_m=" << best_match.board_rmse
                << " signature_cost=" << best_match.signature_cost
                << " matched_hole_ids=" << formatHoleIdList(best_match.matched_hole_ids)
                << " template_variant=" << initialTemplateVariantName(best_pose_fit.variant)
                << " rigid_rmse_m=" << best_pose_fit.rmse
                << " max_error_m=" << best_pose_fit.max_error
                << " theta_deg=" << pose.theta * 180.0f / kPi
                << " tx=" << pose.t.x()
                << " ty=" << pose.t.y();
    return true;
}

/**
 * @brief 保存粗候选圆心可视化。
 * @param output_path 输出目录。
 * @param candidates 候选圆心集合。
 * @param rotation_matrix 对齐旋转矩阵。
 * @param centroid 原始平面点云质心。
 */
void saveCandidateVisualization(const std::string& output_path,
                                const std::vector<CenterCandidate>& candidates,
                                const Eigen::Matrix3f& rotation_matrix,
                                const Eigen::Vector3f& centroid,
                                bool enabled) {
    if (!enabled) return;
    PointCloud candidate_cloud;
    candidate_cloud.reserve(candidates.size());
    const Eigen::Matrix3f rotation_inv = rotation_matrix.inverse();
    for (const auto& candidate : candidates) {
        // 候选圆心本身在对齐平面坐标系中，这里统一回投到原始 LiDAR 坐标系保存。
        candidate_cloud.push_back(transformAlignedPointToOriginal(
            Eigen::Vector3f(candidate.center.x(), candidate.center.y(), 0.0f), candidate.score, rotation_inv, centroid));
    }
    if (candidate_cloud.empty()) return;

    const std::string vis_path = output_path + "/model_guided_3_candidate_centers.pcd";
    savePCD(vis_path, candidate_cloud);
    LOG_DEBUG() << "method=model_guided stage=visualization status=ok"
                << " output=" << vis_path
                << " candidate_count=" << candidate_cloud.size();
}

/**
 * @brief 在固定支持点样本上评估当前 pose 的径向残差统计。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 当前 pose。
 * @param circle_radius 理论圆半径。
 * @param supports 当前固定使用的支持点样本。
 * @param sampling_config 固定支持点采样配置。
 * @param compute_coverage 是否计算逐孔角向覆盖率。
 * @param live_centers_2d 输出当前 pose 下的 live 圆心。
 * @return 当前 pose 的统计量。
 */
PoseSupportStats evaluateFrozenSupportsAtPose(const PointCloud& aligned_cloud,
                                              const std::vector<Eigen::Vector2f>& matched_model_pts,
                                              const Pose2D& pose,
                                              float circle_radius,
                                              const FrozenPoseSupports& supports,
                                              const ModelGuidedSupportSamplingConfig& sampling_config,
                                              bool compute_coverage,
                                              std::vector<Eigen::Vector2f>& live_centers_2d) {
    PoseSupportStats stats;
    stats.total_cost = 0.0f;
    stats.per_hole_support_count.assign(supports.per_hole_supports.size(), 0);
    stats.per_hole_rmse.assign(supports.per_hole_supports.size(), std::numeric_limits<float>::infinity());
    stats.per_hole_coverage.assign(supports.per_hole_supports.size(), 0.0f);
    stats.per_hole_nonempty_bin_count = supports.per_hole_nonempty_bin_count;
    stats.per_hole_neighbor_count = supports.per_hole_neighbor_count;
    stats.bin_count = sampling_config.bin_count;
    stats.top_k_per_bin = sampling_config.top_k_per_bin;
    stats.search_radius = sampling_config.search_radius;

    computePoseCenters2D(matched_model_pts, pose, live_centers_2d);
    const float robust_delta = std::max(sampling_config.robust_delta, 1e-6f);

    float sq_error_sum = 0.0f;
    for (size_t hole_idx = 0; hole_idx < supports.per_hole_supports.size(); ++hole_idx) {
        const auto& hole_supports = supports.per_hole_supports[hole_idx];
        const Eigen::Vector2f& center_2d = live_centers_2d[hole_idx];
        std::vector<float> angles;
        if (compute_coverage) angles.reserve(hole_supports.size());
        float hole_sq_error_sum = 0.0f;
        int valid_support_count = 0;

        for (const auto& sample : hole_supports) {
            if (sample.point_index < 0 || sample.point_index >= static_cast<int>(aligned_cloud.size())) continue;

            const auto& point = aligned_cloud[sample.point_index];
            const Eigen::Vector2f diff(point.x() - center_2d.x(), point.y() - center_2d.y());
            const float distance = diff.norm();
            if (distance < kEps) continue;

            const float residual = distance - circle_radius;
            const float residual_sq = residual * residual;
            const float robust_weight = huberWeight(residual, robust_delta);
            const float weight = sample.density_weight * robust_weight;
            stats.total_cost += weight * residual_sq;
            sq_error_sum += residual_sq;
            hole_sq_error_sum += residual_sq;
            if (compute_coverage) angles.push_back(std::atan2(diff.y(), diff.x()));
            ++stats.inlier_count;
            ++valid_support_count;
        }

        stats.per_hole_support_count[hole_idx] = valid_support_count;
        if (valid_support_count > 0) {
            ++stats.supported_hole_count;
            stats.per_hole_rmse[hole_idx] =
                std::sqrt(hole_sq_error_sum / static_cast<float>(valid_support_count));
        }
        if (compute_coverage) stats.per_hole_coverage[hole_idx] = computeAngularCoverage(angles);
    }

    if (stats.inlier_count > 0) {
        stats.rmse = std::sqrt(sq_error_sum / static_cast<float>(stats.inlier_count));
    } else {
        stats.total_cost = std::numeric_limits<float>::infinity();
    }
    return stats;
}

/**
 * @brief 在固定支持点样本上构建 pose-only 优化的 3x3 法方程。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 当前 pose。
 * @param circle_radius 理论圆半径。
 * @param supports 当前固定使用的支持点样本。
 * @param live_centers_2d 当前 pose 下的 live 圆心。
 * @param sampling_config 固定支持点采样配置。
 * @param H 输出法方程矩阵。
 * @param g 输出梯度向量。
 */
void buildFrozenSupportNormalEquation(const PointCloud& aligned_cloud,
                                      const std::vector<Eigen::Vector2f>& matched_model_pts,
                                      const Pose2D& pose,
                                      float circle_radius,
                                      const FrozenPoseSupports& supports,
                                      const std::vector<Eigen::Vector2f>& live_centers_2d,
                                      const ModelGuidedSupportSamplingConfig& sampling_config,
                                      Eigen::Matrix3f& H,
                                      Eigen::Vector3f& g) {
    H = Eigen::Matrix3f::Zero();
    g = Eigen::Vector3f::Zero();

    const float robust_delta = std::max(sampling_config.robust_delta, 1e-6f);
    const Eigen::Matrix2f dR_dtheta = rotation2DDerivative(pose.theta);
    for (size_t hole_idx = 0; hole_idx < supports.per_hole_supports.size(); ++hole_idx) {
        const Eigen::Vector2f& center_2d = live_centers_2d[hole_idx];
        const Eigen::Vector2f dc_dtheta = dR_dtheta * matched_model_pts[hole_idx];

        for (const auto& sample : supports.per_hole_supports[hole_idx]) {
            if (sample.point_index < 0 || sample.point_index >= static_cast<int>(aligned_cloud.size())) continue;

            const auto& point = aligned_cloud[sample.point_index];
            const Eigen::Vector2f diff(point.x() - center_2d.x(), point.y() - center_2d.y());
            const float distance = diff.norm();
            if (distance < kEps) continue;

            const float residual = distance - circle_radius;
            const Eigen::Vector2f u = diff / distance;
            Eigen::Vector3f J = Eigen::Vector3f::Zero();
            J(0) = -u.dot(dc_dtheta);
            J(1) = -u.x();
            J(2) = -u.y();

            const float robust_weight = huberWeight(residual, robust_delta);
            const float weight = sample.density_weight * robust_weight;
            H += weight * (J * J.transpose());
            g += weight * J * residual;
        }
    }
}

/**
 * @brief 使用固定支持点样本 pose-only 优化整板二维位姿。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param search_grid 二维空间哈希。
 * @param density_weights 点级密度权重。
 * @param matched_model_pts 理论孔位模板。
 * @param initial_pose 初始化 pose。
 * @param circle_radius 理论圆半径。
 * @param min_required_holes 当前板按 visible_hole_ids 决定的必需有效孔数。
 * @param sampling_config 固定支持点采样与优化配置。
 * @return 优化结果。
 */
PoseOptimizationResult optimizePoseByFrozenSupports(const PointCloud& aligned_cloud,
                                                    SpatialHash& search_grid,
                                                    const std::vector<float>& density_weights,
                                                    const std::vector<Eigen::Vector2f>& matched_model_pts,
                                                    const Pose2D& initial_pose,
                                                    float circle_radius,
                                                    int min_required_holes,
                                                    const ModelGuidedSupportSamplingConfig& sampling_config) {
    PoseOptimizationResult result;
    result.pose = initial_pose;

    if (sampling_config.search_radius <= 0.0f ||
        sampling_config.bin_count <= 0 ||
        sampling_config.top_k_per_bin <= 0 ||
        sampling_config.max_iters <= 0) {
        result.diverged = true;
        LOG_WARN() << "method=model_guided stage=frozen_optimization status=failed"
                   << " reason=invalid_sampling_config"
                   << " search_radius_m=" << sampling_config.search_radius
                   << " bin_count=" << sampling_config.bin_count
                   << " top_k_per_bin=" << sampling_config.top_k_per_bin
                   << " max_iters=" << sampling_config.max_iters;
        return result;
    }

    Pose2D best_pose = initial_pose;
    FrozenPoseSupports best_supports;
    collectFrozenSupportsForPose(aligned_cloud, search_grid, density_weights, matched_model_pts,
                                 best_pose, sampling_config, best_supports);

    std::vector<Eigen::Vector2f> best_live_centers_2d;
    PoseSupportStats best_stats =
        evaluateFrozenSupportsAtPose(aligned_cloud, matched_model_pts, best_pose, circle_radius,
                                     best_supports, sampling_config, true, best_live_centers_2d);
    const int frozen_support_count = countFrozenSupportSamples(best_supports);
    const int required_holes = std::max(constants::kMinCentersForPoseInitialization, min_required_holes);
    if (frozen_support_count <= 0 ||
        best_stats.inlier_count <= 0 ||
        best_stats.supported_hole_count < required_holes ||
        !std::isfinite(best_stats.total_cost) ||
        !std::isfinite(best_stats.rmse)) {
        result.diverged = true;
        LOG_WARN() << "method=model_guided stage=frozen_optimization status=failed"
                   << " reason=invalid_frozen_supports"
                   << " frozen_supports=" << frozen_support_count
                   << " supported_holes=" << best_stats.supported_hole_count
                   << " required_holes=" << required_holes
                   << " inlier_points=" << best_stats.inlier_count;
        return result;
    }

    int total_nonempty_bins = 0;
    for (int nonempty_bin_count : best_supports.per_hole_nonempty_bin_count) {
        total_nonempty_bins += nonempty_bin_count;
    }
    LOG_DEBUG() << "method=model_guided stage=frozen_optimization status=processing"
                << " frozen_supports=" << frozen_support_count
                << " supported_holes=" << best_stats.supported_hole_count
                << " total_nonempty_bins=" << total_nonempty_bins
                << " rmse_m=" << best_stats.rmse
                << " search_radius_m=" << sampling_config.search_radius
                << " bin_count=" << sampling_config.bin_count
                << " top_k_per_bin=" << sampling_config.top_k_per_bin;

    float damping = 1e-4f;
    float last_dtheta = std::numeric_limits<float>::infinity();
    float last_dtrans = std::numeric_limits<float>::infinity();
    float last_cost_improve = std::numeric_limits<float>::infinity();
    bool accepted_any = false;

    for (int iter = 0; iter < sampling_config.max_iters; ++iter) {
        ++result.iterations;

        Eigen::Matrix3f H = Eigen::Matrix3f::Zero();
        Eigen::Vector3f g = Eigen::Vector3f::Zero();
        buildFrozenSupportNormalEquation(aligned_cloud, matched_model_pts, best_pose, circle_radius,
                                         best_supports, best_live_centers_2d, sampling_config, H, g);

        // 固定样本场景下只做轻阻尼，避免弱约束构型直接导致 3x3 法方程数值爆炸。
        Eigen::Matrix3f H_damped = H;
        H_damped.diagonal().array() += damping;
        Eigen::Vector3f delta = H_damped.ldlt().solve(-g);
        if (!delta.allFinite()) {
            LOG_WARN() << "method=model_guided stage=frozen_optimization status=failed"
                       << " reason=non_finite_delta"
                       << " iter=" << iter;
            result.diverged = true;
            break;
        }

        last_dtheta = std::abs(delta(0));
        last_dtrans = delta.tail<2>().norm();
        if (last_dtheta < 1e-4f && last_dtrans < 1e-4f) {
            LOG_DEBUG() << "method=model_guided stage=frozen_optimization status=ok"
                        << " reason=step_small_enough"
                        << " iter=" << iter
                        << " dtheta_deg=" << last_dtheta * 180.0f / kPi
                        << " dtrans_m=" << last_dtrans;
            result.converged = true;
            break;
        }

        bool accepted = false;
        Pose2D accepted_pose;
        PoseSupportStats accepted_stats;
        std::vector<Eigen::Vector2f> accepted_live_centers_2d;
        float accepted_alpha = 0.0f;
        for (float alpha : {1.0f, 0.5f, 0.25f, 0.1f}) {
            Pose2D trial_pose = best_pose;
            trial_pose.theta += alpha * delta(0);
            trial_pose.t += alpha * delta.tail<2>();
            syncPoseRotation(trial_pose);

            std::vector<Eigen::Vector2f> trial_live_centers_2d;
            PoseSupportStats trial_stats =
                evaluateFrozenSupportsAtPose(aligned_cloud, matched_model_pts, trial_pose, circle_radius,
                                             best_supports, sampling_config, false, trial_live_centers_2d);
            if (!std::isfinite(trial_stats.total_cost) || trial_stats.inlier_count <= 0) continue;
            if (trial_stats.total_cost + 1e-6f < best_stats.total_cost) {
                accepted = true;
                accepted_pose = trial_pose;
                accepted_stats = trial_stats;
                accepted_live_centers_2d = std::move(trial_live_centers_2d);
                accepted_alpha = alpha;
                break;
            }
        }

        LOG_DEBUG() << "method=model_guided stage=frozen_optimization_iter status=processing"
                    << " iter=" << iter
                    << " cost=" << best_stats.total_cost
                    << " rmse_m=" << best_stats.rmse
                    << " inlier_points=" << best_stats.inlier_count
                    << " supported_holes=" << best_stats.supported_hole_count
                    << " dtheta_deg=" << last_dtheta * 180.0f / kPi
                    << " dtx_m=" << delta(1)
                    << " dty_m=" << delta(2)
                    << " accepted=" << (accepted ? "Y" : "N");

        if (!accepted) {
            damping *= 4.0f;
            if (damping > 1.0f) break;
            continue;
        }

        last_cost_improve = best_stats.total_cost - accepted_stats.total_cost;
        best_pose = accepted_pose;
        best_stats = accepted_stats;
        best_live_centers_2d = std::move(accepted_live_centers_2d);
        accepted_any = true;
        damping = std::max(1e-5f, damping * 0.5f);

        LOG_DEBUG() << "method=model_guided stage=frozen_optimization status=ok"
                    << " iter=" << iter
                    << " alpha=" << accepted_alpha
                    << " cost_improve=" << last_cost_improve
                    << " new_cost=" << best_stats.total_cost
                    << " new_rmse_m=" << best_stats.rmse
                    << " theta_deg=" << best_pose.theta * 180.0f / kPi
                    << " tx=" << best_pose.t.x()
                    << " ty=" << best_pose.t.y();

        if (last_cost_improve < 1e-6f) {
            result.converged = true;
            break;
        }
    }

    result.pose = best_pose;
    result.supports = best_supports;
    result.stats = best_stats;
    if (!result.diverged && !result.converged && accepted_any &&
        last_cost_improve < 1e-6f) {
        result.converged = true;
    }
    if (!std::isfinite(result.stats.rmse) || result.stats.inlier_count <= 0) {
        result.diverged = true;
    }
    return result;
}

/**
 * @brief 根据最终 pose 与固定 supports 统一生成检测圆心并准备可视化。
 * @param params 当前板参数。
 * @param aligned_cloud 已对齐到板平面的点云。
 * @param matched_model_pts 理论孔位模板。
 * @param pose 最终二维 pose。
 * @param supports 优化中固定使用的支持点样本。
 * @param pose_stats 最终 pose 在固定样本上的统计量。
 * @param rotation_matrix 对齐旋转矩阵。
 * @param centroid 原始平面点云质心。
 * @param detected_centers 输出统一 pose 推导出的圆心。
 * @param summary 输出可视化与统计汇总。
 */
void buildDetectedCentersFromPose(const Params& params,
                                  const PointCloud& aligned_cloud,
                                  const std::vector<Eigen::Vector2f>& matched_model_pts,
                                  const std::vector<int>& matched_hole_ids,
                                  const Pose2D& pose,
                                  const FrozenPoseSupports& supports,
                                  const PoseSupportStats& pose_stats,
                                  const Eigen::Matrix3f& rotation_matrix,
                                  const Eigen::Vector3f& centroid,
                                  PointCloud& detected_centers,
                                  std::vector<int>& detected_hole_ids,
                                  ModelGuidedPoseSummary& summary) {
    std::vector<Eigen::Vector2f> live_centers_2d;
    computePoseCenters2D(matched_model_pts, pose, live_centers_2d);

    detected_centers.clear();
    detected_hole_ids.clear();
    detected_centers.reserve(live_centers_2d.size());
    detected_hole_ids.reserve(live_centers_2d.size());
    summary.pose_stats = pose_stats;
    summary.support_cloud_aligned.clear();
    summary.support_vis_cloud.clear();
    summary.vis_cloud.clear();
    summary.output_center_count = 0;

    const Eigen::Matrix3f rotation_inv = rotation_matrix.inverse();
    const float marker_step = std::max(0.01f, pose_stats.search_radius * 0.08f);

    const int total_support_count = countFrozenSupportSamples(supports);
    summary.support_cloud_aligned.reserve(static_cast<size_t>(std::max(0, total_support_count)));
    summary.support_vis_cloud.reserve(static_cast<size_t>(std::max(0, total_support_count)) +
                                      live_centers_2d.size() * 5U);
    summary.vis_cloud.reserve(live_centers_2d.size() * 5U);

    if (live_centers_2d.size() != matched_hole_ids.size()) {
        LOG_WARN() << "lidar=" << params.lidar.name
                   << " method=model_guided stage=result status=failed"
                   << " reason=matched_hole_id_count_mismatch"
                   << " centers=" << live_centers_2d.size()
                   << " hole_ids=" << matched_hole_ids.size();
        return;
    }

    for (size_t hole_idx = 0; hole_idx < live_centers_2d.size(); ++hole_idx) {
        const Eigen::Vector2f& center_2d = live_centers_2d[hole_idx];
        if (hole_idx < supports.per_hole_supports.size()) {
            for (const auto& sample : supports.per_hole_supports[hole_idx]) {
                if (sample.point_index < 0 || sample.point_index >= static_cast<int>(aligned_cloud.size())) continue;
                const auto& point = aligned_cloud[sample.point_index];
                summary.support_cloud_aligned.push_back(point);
                summary.support_vis_cloud.push_back(transformAlignedPointToOriginal(point, rotation_inv, centroid));
            }
        }
        const Eigen::Vector2f& initial_center_2d =
            (hole_idx < supports.anchor_centers_2d.size()) ? supports.anchor_centers_2d[hole_idx] : center_2d;
        appendCenterMarkerInOriginalFrame(initial_center_2d, marker_step, rotation_inv, centroid,
                                          summary.support_vis_cloud);

        const Eigen::Vector3f initial_center_orig =
            rotation_inv * Eigen::Vector3f(initial_center_2d.x(), initial_center_2d.y(), 0.0f) + centroid;
        const Eigen::Vector3f final_center_orig =
            rotation_inv * Eigen::Vector3f(center_2d.x(), center_2d.y(), 0.0f) + centroid;
        detected_centers.push_back(final_center_orig);
        detected_hole_ids.push_back(matched_hole_ids[hole_idx]);
        ++summary.output_center_count;

        appendCenterMarkerInOriginalFrame(center_2d, marker_step, rotation_inv, centroid,
                                          static_cast<uint8_t>(0),
                                          static_cast<uint8_t>(255),
                                          0, summary.vis_cloud);

        const int hole_id = matched_hole_ids[hole_idx];
        const int support_count =
            (hole_idx < pose_stats.per_hole_support_count.size()) ? pose_stats.per_hole_support_count[hole_idx] : 0;
        const float hole_rmse =
            (hole_idx < pose_stats.per_hole_rmse.size()) ? pose_stats.per_hole_rmse[hole_idx]
                                                         : std::numeric_limits<float>::infinity();
        const float hole_coverage =
            (hole_idx < pose_stats.per_hole_coverage.size()) ? pose_stats.per_hole_coverage[hole_idx] : 0.0f;
        const int nonempty_bins =
            (hole_idx < pose_stats.per_hole_nonempty_bin_count.size()) ? pose_stats.per_hole_nonempty_bin_count[hole_idx]
                                                                       : 0;
        LOG_DEBUG() << "method=model_guided stage=result status=ok"
                    << " hole_id=" << hole_id
                    << " initial_center=" << initial_center_orig.transpose()
                    << " final_center=" << final_center_orig.transpose()
                    << " support_count=" << support_count
                    << " rmse_m=" << hole_rmse
                    << " coverage=" << hole_coverage
                    << " nonempty_bins=" << nonempty_bins
                    << " bin_count=" << pose_stats.bin_count
                    << " top_k_per_bin=" << pose_stats.top_k_per_bin
                    << " search_radius_m=" << pose_stats.search_radius;
    }
}

/**
 * @brief 保存 model_guided 最终调试可视化。
 * @param output_path 输出目录。
 * @param summary pose-only 流程输出汇总。
 */
void saveRefineVisualizations(const std::string& output_path,
                              const ModelGuidedPoseSummary& summary,
                              bool enabled) {
    if (!enabled) return;
    if (!summary.support_vis_cloud.empty()) {
        const std::string vis_path = output_path + "/model_guided_4_initial_pose_supports.pcd";
        savePCD(vis_path, summary.support_vis_cloud);
        LOG_DEBUG() << "method=model_guided stage=visualization status=ok"
                    << " output=" << vis_path
                    << " support_pts=" << summary.support_cloud_aligned.size()
                    << " vis_pts=" << summary.support_vis_cloud.size();
    }

    if (!summary.vis_cloud.empty()) {
        const std::string vis_path = output_path + "/model_guided_5_final_pose_centers.pcd";
        savePCD(vis_path, summary.vis_cloud);
        LOG_DEBUG() << "method=model_guided stage=visualization status=ok"
                    << " output=" << vis_path
                    << " centers=" << summary.output_center_count;
    }
}

}  // namespace

bool LidarDetector::detectByModelGuided(const CenterExtractionContext& context,
                                        PointCloud& detected_centers,
                                        std::vector<int>* detected_hole_ids) {
    if (detected_hole_ids) detected_hole_ids->clear();
    if (context.aligned_cloud == nullptr) return false;

    const PointCloud& aligned_cloud = *context.aligned_cloud;
    if (aligned_cloud.empty()) return false;

    const CandidateSearchArtifacts& search_artifacts = context.candidate_artifacts;

    float circle_radius = context.circle_radius;
    if (!resolveModelGuidedCircleRadius(params_, circle_radius)) return false;

    saveCandidateVisualization(params_.output_path, search_artifacts.candidates,
                               context.rotation_matrix, context.centroid,
                               !params_.timing_mode);

    const float fit_band =
        (search_artifacts.plan.fit_band > 0.0f) ? search_artifacts.plan.fit_band : std::max(0.02f, circle_radius * 0.2f);
    ModelGuidedSupportSamplingConfig sampling_config;
    sampling_config.search_radius = std::max(0.02f, 2.0f * circle_radius);
    sampling_config.robust_delta = fit_band;
    sampling_config.max_iters = 8;

    SpatialHash search_grid(sampling_config.search_radius);
    search_grid.setInputCloud(aligned_cloud);

    Pose2D initial_pose;
    std::vector<Eigen::Vector2f> matched_model_pts;
    std::vector<int> matched_hole_ids;
    if (!buildCandidatePoseFromBoardMatch(params_,
                                          search_artifacts.candidates,
                                          context.min_required_holes,
                                          context.rotation_matrix,
                                          context.centroid,
                                          context.T_board_to_body,
                                          initial_pose,
                                          matched_model_pts,
                                          matched_hole_ids)) {
        LOG_WARN() << "lidar=" << params_.lidar.name
                   << " method=model_guided stage=init status=failed"
                   << " reason=candidate_pose_initialization_failed"
                   << " candidate_count=" << search_artifacts.candidates.size()
                   << " required=" << context.min_required_holes;
        return false;
    }

    const float initial_pose_offset =
        estimatePoseOffsetToCandidates(matched_model_pts, search_artifacts.candidates, initial_pose);
    LOG_DEBUG() << "lidar=" << params_.lidar.name
                << " method=model_guided stage=init status=ok"
                << " theta_deg=" << initial_pose.theta * 180.0f / kPi
                << " tx=" << initial_pose.t.x()
                << " ty=" << initial_pose.t.y()
                << " matched=" << initial_pose.matched
                << " score=" << initial_pose.score
                << " matched_hole_ids=" << formatHoleIdList(matched_hole_ids)
                << " offset_m=" << initial_pose_offset
                << " source=candidate_guided"
                << " candidate_search_ok=" << (context.candidate_search_ok ? "Y" : "N")
                << " candidate_count=" << search_artifacts.candidates.size()
                << " search_radius_m=" << sampling_config.search_radius
                << " bin_count=" << sampling_config.bin_count
                << " top_k_per_bin=" << sampling_config.top_k_per_bin;

    const PoseOptimizationResult optimization =
        optimizePoseByFrozenSupports(aligned_cloud, search_grid,
                                     search_artifacts.density_weights,
                                     matched_model_pts, initial_pose,
                                     circle_radius,
                                     context.min_required_holes,
                                     sampling_config);

    const int required_holes = std::max(constants::kMinCentersForPoseInitialization, context.min_required_holes);
    if (optimization.diverged ||
        optimization.stats.inlier_count <= 0 ||
        optimization.stats.supported_hole_count < required_holes) {
        LOG_WARN() << "lidar=" << params_.lidar.name
                   << " method=model_guided stage=frozen_optimization status=failed"
                   << " reason=optimization_rejected"
                   << " supported_holes=" << optimization.stats.supported_hole_count
                   << " required_holes=" << required_holes
                   << " inlier_points=" << optimization.stats.inlier_count
                   << " diverged=" << (optimization.diverged ? "Y" : "N");
        return false;
    }

    ModelGuidedPoseSummary summary;
    std::vector<int> output_hole_ids;
    buildDetectedCentersFromPose(params_, aligned_cloud, matched_model_pts, matched_hole_ids, optimization.pose,
                                 optimization.supports, optimization.stats,
                                 context.rotation_matrix, context.centroid,
                                 detected_centers, output_hole_ids, summary);
    if (detected_centers.size() != output_hole_ids.size()) {
        LOG_WARN() << "lidar=" << params_.lidar.name
                   << " method=model_guided stage=result status=failed"
                   << " reason=detected_hole_id_count_mismatch"
                   << " centers=" << detected_centers.size()
                   << " hole_ids=" << output_hole_ids.size();
        detected_centers.clear();
        if (detected_hole_ids) detected_hole_ids->clear();
        return false;
    }
    if (detected_hole_ids) *detected_hole_ids = output_hole_ids;
    saveRefineVisualizations(params_.output_path, summary, !params_.timing_mode);

    LOG_DEBUG() << "lidar=" << params_.lidar.name
                << " method=model_guided stage=result status=ok"
                << " output_centers=" << detected_centers.size()
                << " output_hole_ids=" << formatHoleIdList(output_hole_ids)
                << " supported_holes=" << summary.pose_stats.supported_hole_count
                << " global_rmse_m=" << summary.pose_stats.rmse
                << " theta_deg=" << optimization.pose.theta * 180.0f / kPi
                << " tx=" << optimization.pose.t.x()
                << " ty=" << optimization.pose.t.y()
                << " converged=" << (optimization.converged ? "Y" : "N")
                << " init_matched=" << initial_pose.matched;
    return !detected_centers.empty();
}
