/**
 * @file lidar_algo.cpp
 * @brief 激光雷达标靶检测主流程实现。
 * @details 负责 ROI 过滤、平面拟合、平面对齐、候选上下文构建，并执行
 *          model_guided 圆心提取策略。
 */

#include "lidar_algo.hpp"
#include "file_io.hpp"

#include <algorithm>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>

namespace {

constexpr float kEps = 1e-6f;
// 为什么单独设置该阈值：RANSAC 随机三点可能重复或近共线，若直接 normalized()
// 会得到零法向量，进而把全部 ROI 点误判成平面内点。
constexpr float kPlaneSampleMinCrossNorm = 1e-6f;

using lidar_candidate::buildCandidateSearchArtifacts;
using lidar_candidate::saveCandidateCentersImage;

/**
 * @brief 平面拟合诊断统计。
 * @details 汇总拟合平面的质心、RMSE、P95 和最大残差，便于日志比较。
 */
struct PlaneFitDiagnostics {
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();  // 平面内点质心
    float rmse = 0.0f;                                   // 残差均方根
    float p95_residual = 0.0f;                           // 95 分位残差
    float max_residual = 0.0f;                           // 最大残差
};

float percentileFromValues(std::vector<float> values, float q) {
    if (values.empty()) return 0.0f;

    q = std::clamp(q, 0.0f, 1.0f);
    const size_t idx = static_cast<size_t>(q * static_cast<float>(values.size() - 1));
    std::nth_element(values.begin(), values.begin() + idx, values.end());
    return values[idx];
}

std::string formatVector3(const Eigen::Vector3f& v) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6)
        << "(" << v.x() << ", " << v.y() << ", " << v.z() << ")";
    return oss.str();
}

Eigen::Vector4f canonicalizePlaneForLog(const Eigen::Vector4f& plane_coeffs) {
    Eigen::Vector4f canonical = plane_coeffs;
    // 为什么日志里统一法向朝向：平面方程乘以 -1 仍表示同一平面，
    // 若不统一方向，不同板之间的日志会出现“同一平面朝向相反”的假象，不利于人工比较。
    if (canonical.x() < -kEps || (std::abs(canonical.x()) <= kEps && canonical.z() < 0.0f)) {
        canonical = -canonical;
    }
    return canonical;
}

PlaneFitDiagnostics computePlaneFitDiagnostics(const PointCloud& inliers,
                                               const Eigen::Vector4f& plane_coeffs) {
    PlaneFitDiagnostics diagnostics;
    if (inliers.empty()) return diagnostics;

    std::vector<float> residuals;
    residuals.reserve(inliers.size());
    float sq_sum = 0.0f;
    for (const auto& point : inliers) {
        diagnostics.centroid += point;
        const float residual = std::abs(plane_coeffs.head<3>().dot(point) + plane_coeffs[3]);
        residuals.push_back(residual);
        sq_sum += residual * residual;
        diagnostics.max_residual = std::max(diagnostics.max_residual, residual);
    }

    diagnostics.centroid /= static_cast<float>(inliers.size());
    diagnostics.rmse = std::sqrt(sq_sum / static_cast<float>(inliers.size()));
    diagnostics.p95_residual = percentileFromValues(residuals, 0.95f);
    return diagnostics;
}

/**
 * @brief 将参考方向投影到目标平面内并归一化。
 * @param reference 期望参考方向。
 * @param plane_normal 平面法向量（单位向量）。
 * @param projected 输出：投影后的单位方向。
 * @return 若投影后仍为有效向量则返回 true。
 */
bool projectDirectionOntoPlane(const Eigen::Vector3f& reference,
                               const Eigen::Vector3f& plane_normal,
                               Eigen::Vector3f& projected) {
    projected = reference - reference.dot(plane_normal) * plane_normal;
    const float norm = projected.norm();
    if (norm <= kEps) return false;
    projected /= norm;
    return true;
}

}  // namespace

LidarDetector::LidarDetector(const Params& params) : params_(params) {}

bool LidarDetector::buildCenterExtractionContext(const PointCloud& aligned_cloud,
                                                 const Eigen::Matrix3f& rotation_matrix,
                                                 const Eigen::Vector3f& centroid,
                                                 const Eigen::Matrix4f& T_board_to_body,
                                                 CenterExtractionContext& context) {
    context = CenterExtractionContext();
    if (aligned_cloud.empty()) return false;
    if (params_.holes.empty()) {
        LOG_WARN() << "lidar=" << params_.lidar.name
                   << " method=model_guided"
                   << " stage=dispatch status=failed reason=no_hole_geometry";
        return false;
    }
    if (params_.circle_radius <= 0.0) {
        LOG_WARN() << "lidar=" << params_.lidar.name
                   << " method=model_guided"
                   << " stage=dispatch status=failed reason=invalid_circle_radius"
                   << " circle_radius_m=" << params_.circle_radius;
        return false;
    }

    context.aligned_cloud = &aligned_cloud;
    context.rotation_matrix = rotation_matrix;
    context.centroid = centroid;
    context.T_board_to_body = T_board_to_body;
    context.min_required_holes =
        (params_.min_required_holes > 0) ? params_.min_required_holes : static_cast<int>(params_.holes.size());
    context.circle_radius = static_cast<float>(params_.circle_radius);
    context.candidate_search_ok = false;

    // 为什么在入口就统一构建候选：候选搜索同时服务初始化和后续诊断，
    // 集中构建可以避免阈值漂移引入不可比的回归。
    // 为什么这里按运行时必需孔数：LiDAR 的有效孔集合已在 pipeline 中按 visible_hole_ids 裁剪，
    // 候选搜索若仍强制凑满整板，会把“可用于标定的部分可见板”过早判死。
    context.candidate_search_ok =
        buildCandidateSearchArtifacts(aligned_cloud,
                                      context.circle_radius,
                                      static_cast<size_t>(context.min_required_holes),
                                      context.candidate_artifacts);
    // 候选点图使用 NMS 前的 raw_candidates，保留所有通过几何条件筛选的圆心采样点。
    if (!params_.timing_mode) {
        const std::string candidate_centers_image_path = params_.output_path + "/3_candidate_centers_2d.bmp";
        if (saveCandidateCentersImage(candidate_centers_image_path,
                                      context.candidate_artifacts.raw_candidates,
                                      context.candidate_artifacts.plan)) {
            LOG_DEBUG() << "lidar=" << params_.lidar.name
                        << " method=model_guided"
                        << " stage=visualization status=ok"
                        << " output=" << candidate_centers_image_path
                        << " candidate_count=" << context.candidate_artifacts.raw_candidates.size();
        }
    }
    if (!context.candidate_search_ok) {
        const auto& diagnostics = context.candidate_artifacts.diagnostics;
        LOG_WARN() << "lidar=" << params_.lidar.name
                   << " method=model_guided"
                   << " stage=candidate_search status=failed"
                   << " reason=" << diagnostics.failure_reason
                   << " circle_radius_m=" << context.circle_radius
                   << " required_centers=" << context.min_required_holes
                   << " expected_candidates=" << diagnostics.expected_candidate_count
                   << " total_holes=" << params_.holes.size()
                   << " sampled_centers=" << diagnostics.sampled_centers
                   << " raw_candidates=" << context.candidate_artifacts.raw_candidates.size()
                   << " kept_candidates=" << context.candidate_artifacts.candidates.size()
                   << " no_neighbors=" << diagnostics.no_neighbor_centers
                   << " insufficient_ring=" << diagnostics.insufficient_ring_centers
                   << " inner_core_occupied=" << diagnostics.inner_core_occupied_centers
                   << " pre_nms_trimmed=" << diagnostics.pre_nms_trimmed_candidates
                   << " suppressed=" << diagnostics.suppressed_candidates
                   << " fallback_rounds=" << diagnostics.fallback_rounds_used
                   << " fallback_direct_filled=" << diagnostics.fallback_direct_filled_candidates
                   << " insufficient_geometric=" << diagnostics.insufficient_geometric_candidates;
    }

    LOG_DEBUG() << "lidar=" << params_.lidar.name
                << " method=model_guided"
                << " stage=candidate_search status=" << (context.candidate_search_ok ? "ok" : "skip")
                << " raw_candidates=" << context.candidate_artifacts.raw_candidates.size()
                << " kept_candidates=" << context.candidate_artifacts.candidates.size()
                << " required_centers=" << context.min_required_holes
                << " expected_candidates=" << context.candidate_artifacts.diagnostics.expected_candidate_count
                << " total_holes=" << params_.holes.size()
                << " pre_nms_trimmed=" << context.candidate_artifacts.diagnostics.pre_nms_trimmed_candidates
                << " suppressed=" << context.candidate_artifacts.diagnostics.suppressed_candidates
                << " fallback_rounds=" << context.candidate_artifacts.diagnostics.fallback_rounds_used
                << " fallback_direct_filled="
                << context.candidate_artifacts.diagnostics.fallback_direct_filled_candidates
                << " fit_band_m=" << context.candidate_artifacts.plan.fit_band;
    return true;
}

bool LidarDetector::detect(const PointCloud& input_cloud,
                           const Eigen::Matrix4f& T_board_to_body,
                           PointCloud& detected_centers,
                           std::vector<int>* detected_hole_ids) {
    if (input_cloud.empty()) return false;

    detected_centers.clear();
    if (detected_hole_ids) detected_hole_ids->clear();
    // 为什么入口先清空：同一个 detector 若被复用，失败分支不能残留上一次的平面结果。
    plane_cloud_.clear();

    PointCloud roi_cloud;
    filterCloud(input_cloud, roi_cloud);
    if (!params_.timing_mode) {
        const std::string roi_path = params_.output_path + "/1_roi.pcd";
        savePCD(roi_path, roi_cloud);
        LOG_DEBUG() << "lidar=" << params_.lidar.name
                    << " method=model_guided"
                    << " stage=visualization status=ok"
                    << " output=" << roi_path
                    << " points=" << roi_cloud.size();
    }

    if (roi_cloud.size() < 100) {
        LOG_WARN() << "lidar=" << params_.lidar.name
                   << " method=model_guided"
                   << " stage=roi_filter status=failed reason=too_few_points"
                   << " roi_points=" << roi_cloud.size();
        return false;
    }

    Eigen::Vector4f plane_coeffs = Eigen::Vector4f::Zero();
    if (!fitPlaneRANSAC(roi_cloud, plane_coeffs, plane_cloud_)) {
        LOG_ERROR() << "lidar=" << params_.lidar.name
                    << " method=model_guided"
                    << " stage=plane_fit status=failed reason=fit_plane_ransac";
        return false;
    }

    if (!params_.timing_mode && !plane_cloud_.empty()) {
        const std::string plane_path = params_.output_path + "/2_plane.pcd";
        savePCD(plane_path, plane_cloud_);
        LOG_DEBUG() << "lidar=" << params_.lidar.name
                    << " method=model_guided"
                    << " stage=visualization status=ok"
                    << " output=" << plane_path
                    << " points=" << plane_cloud_.size();
    }

    {
        const Eigen::Vector4f plane_for_log = canonicalizePlaneForLog(plane_coeffs);
        const PlaneFitDiagnostics plane_diag = computePlaneFitDiagnostics(plane_cloud_, plane_for_log);
        // 平面拟合细节主要用于回归和调参，默认 INFO 只保留板级/雷达级结果摘要。
        LOG_DEBUG() << "lidar=" << params_.lidar.name
                    << " method=model_guided"
                    << " stage=plane_fit status=ok"
                    << " output=" << params_.output_path
                    << " roi_points=" << roi_cloud.size()
                    << " inliers=" << plane_cloud_.size()
                    << " coeffs=("
                    << plane_for_log[0] << ","
                    << plane_for_log[1] << ","
                    << plane_for_log[2] << ","
                    << plane_for_log[3] << ")"
                    << " normal=" << formatVector3(plane_for_log.head<3>())
                    << " centroid=" << formatVector3(plane_diag.centroid)
                    << " rmse_mm=" << plane_diag.rmse * 1000.0f
                    << " p95_mm=" << plane_diag.p95_residual * 1000.0f
                    << " max_mm=" << plane_diag.max_residual * 1000.0f;
    }

    PointCloud aligned_cloud;
    Eigen::Matrix3f rotation_matrix = Eigen::Matrix3f::Identity();
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    alignToOrigin(plane_cloud_, plane_coeffs, aligned_cloud, rotation_matrix, centroid);

    CenterExtractionContext context;
    if (!buildCenterExtractionContext(aligned_cloud, rotation_matrix, centroid,
                                      T_board_to_body, context)) return false;

    LOG_DEBUG() << "lidar=" << params_.lidar.name
                << " method=model_guided stage=dispatch status=ok";
    return detectByModelGuided(context, detected_centers, detected_hole_ids);
}

void LidarDetector::filterCloud(const PointCloud& input, PointCloud& output) {
    output.clear();
    output.reserve(input.size());
    for (const auto& point : input) {
        // 无 intensity 字段的 PCD 不应被默认值 0 误删；只对真实携带强度的点应用阈值。
        const bool intensity_passed = !point.has_intensity || point.intensity > 1.0f;
        if (intensity_passed && params_.lidar.active_roi.contains(point)) {
            output.push_back(point);
        }
    }
}

bool LidarDetector::fitPlaneRANSAC(const PointCloud& cloud,
                                   Eigen::Vector4f& plane_coeffs,
                                   PointCloud& inliers) {
    if (cloud.size() < 10) return false;

    const int max_iter = 500;
    // 平面内点距离阈值来自 LiDAR 配置，便于不同雷达/数据批次按噪声水平独立调参。
    const float dist_thresh = static_cast<float>(params_.lidar.plane_fit_distance_threshold);
    const int max_sample_retry = 8;
    int best_count = 0;

    LOG_DEBUG() << "lidar=" << params_.lidar.name
                << " method=model_guided"
                << " stage=plane_fit_config"
                << " distance_threshold_m=" << dist_thresh;

    std::mt19937 rng(12345);
    std::uniform_int_distribution<size_t> dist(0, cloud.size() - 1);

    for (int iter = 0; iter < max_iter; ++iter) {
        Eigen::Vector3f normal = Eigen::Vector3f::Zero();
        float d = 0.0f;
        bool has_valid_sample = false;

        for (int retry = 0; retry < max_sample_retry; ++retry) {
            const size_t idx1 = dist(rng);
            const size_t idx2 = dist(rng);
            const size_t idx3 = dist(rng);
            // 为什么必须排除重复索引：重复点会让叉积退化为零，导致后续模型失真。
            if (idx1 == idx2 || idx1 == idx3 || idx2 == idx3) continue;

            const auto& p1 = cloud[idx1];
            const auto& p2 = cloud[idx2];
            const auto& p3 = cloud[idx3];

            const Eigen::Vector3f v1 = p2 - p1;
            const Eigen::Vector3f v2 = p3 - p1;
            const Eigen::Vector3f cross = v1.cross(v2);
            const float cross_norm = cross.norm();
            // 为什么这里不用仅判断 NaN：Eigen 对零向量 normalized() 会返回 0 向量，
            // 不会触发 NaN 检查，但会让所有点都满足距离阈值判断。
            if (cross_norm < kPlaneSampleMinCrossNorm) continue;

            normal = cross / cross_norm;
            d = -normal.dot(p1);
            has_valid_sample = true;
            break;
        }

        // 为什么增加重试：避免一次随机迭代恰好抽到退化样本后，白白损失有效模型搜索机会。
        if (!has_valid_sample) continue;

        int count = 0;
        for (const auto& point : cloud) {
            if (std::abs(normal.dot(point) + d) < dist_thresh) ++count;
        }

        if (count > best_count) {
            best_count = count;
            plane_coeffs << normal.x(), normal.y(), normal.z(), d;
        }
    }

    if (best_count < 10) return false;

    inliers.clear();
    inliers.reserve(best_count);
    const Eigen::Vector3f normal(plane_coeffs[0], plane_coeffs[1], plane_coeffs[2]);
    for (const auto& point : cloud) {
        if (std::abs(normal.dot(point) + plane_coeffs[3]) < dist_thresh) {
            inliers.push_back(point);
        }
    }

    // 为什么要用内点再次精化平面：RANSAC 只依赖 3 个随机样本，法向量会受单次采样抖动影响，
    // 会继续传递到模型引导初始化与支持点优化。这里用全部内点做最小二乘精化，减少随机性带来的回归。
    if (inliers.size() >= 3) {
        Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
        for (const auto& point : inliers) centroid += point;
        centroid /= static_cast<float>(inliers.size());

        Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
        for (const auto& point : inliers) {
            const Eigen::Vector3f diff = point - centroid;
            covariance += diff * diff.transpose();
        }

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
        if (solver.info() == Eigen::Success) {
            Eigen::Vector3f refined_normal = solver.eigenvectors().col(0);
            const float refined_norm = refined_normal.norm();
            if (refined_norm >= kPlaneSampleMinCrossNorm) {
                refined_normal /= refined_norm;
                const float refined_d = -refined_normal.dot(centroid);
                plane_coeffs << refined_normal.x(), refined_normal.y(), refined_normal.z(), refined_d;

                PointCloud refined_inliers;
                refined_inliers.reserve(inliers.size());
                for (const auto& point : cloud) {
                    if (std::abs(refined_normal.dot(point) + refined_d) < dist_thresh) {
                        refined_inliers.push_back(point);
                    }
                }
                inliers.swap(refined_inliers);
            }
        }
    }

    return true;
}

void LidarDetector::alignToOrigin(const PointCloud& cloud,
                                  const Eigen::Vector4f& plane_coeffs,
                                  PointCloud& aligned_cloud,
                                  Eigen::Matrix3f& rotation_matrix,
                                  Eigen::Vector3f& centroid) {
    centroid = Eigen::Vector3f::Zero();
    for (const auto& point : cloud) centroid += point;
    centroid /= static_cast<float>(cloud.size());
    rotation_matrix = Eigen::Matrix3f::Identity();

    Eigen::Vector4f canonical_plane = canonicalizePlaneForLog(plane_coeffs);
    Eigen::Vector3f normal = canonical_plane.head<3>().normalized();

    // 显式固定板内“向下”方向，避免仅靠法向对齐时出现板内坐标上下颠倒，
    // 从而让 board_position.y 与 LiDAR 对齐平面中的正方向保持一致。
    Eigen::Vector3f y_axis = Eigen::Vector3f::Zero();
    if (!projectDirectionOntoPlane(Eigen::Vector3f(0.0f, 0.0f, -1.0f), normal, y_axis) &&
        !projectDirectionOntoPlane(Eigen::Vector3f(1.0f, 0.0f, 0.0f), normal, y_axis) &&
        !projectDirectionOntoPlane(Eigen::Vector3f(0.0f, 1.0f, 0.0f), normal, y_axis)) {
        rotation_matrix = Eigen::Matrix3f::Identity();
    } else {
        Eigen::Vector3f x_axis = y_axis.cross(normal);
        const float x_norm = x_axis.norm();
        if (x_norm <= kEps) {
            rotation_matrix = Eigen::Matrix3f::Identity();
        } else {
            x_axis /= x_norm;
            y_axis = normal.cross(x_axis).normalized();

            rotation_matrix.row(0) = x_axis.transpose();
            rotation_matrix.row(1) = y_axis.transpose();
            rotation_matrix.row(2) = normal.transpose();
        }
    }

    aligned_cloud.clear();
    aligned_cloud.reserve(cloud.size());
    for (const auto& point : cloud) {
        aligned_cloud.push_back(rotation_matrix * (point - centroid));
    }
}
