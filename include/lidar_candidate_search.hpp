/**
 * @file lidar_candidate_search.hpp
 * @brief LiDAR 圆心粗候选搜索共享工具。
 * @details 提供 model_guided 使用的空间哈希、搜索计划、候选圆心采样
 *          与统一候选上下文构建逻辑。
 */

#ifndef LIDAR_CANDIDATE_SEARCH_HPP
#define LIDAR_CANDIDATE_SEARCH_HPP

#include "common.hpp"
#include "bmp_io.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

namespace lidar_candidate {

/**
 * @brief 候选圆心搜索使用的二维空间哈希。
 * @details 仅基于 XY 平面建立网格索引，用于加速圆心邻域查询。
 */
class SpatialHash {
public:
    /**
     * @brief 构造空间哈希。
     * @param cell_size 网格边长，单位米。
     */
    explicit SpatialHash(float cell_size) : cell_size_(cell_size) {}

    /**
     * @brief 设置待索引点云。
     * @param cloud 输入点云。
     */
    void setInputCloud(const PointCloud& cloud) {
        cloud_ref_ = &cloud;
        grid_.clear();
        for (size_t i = 0; i < cloud.size(); ++i) {
            const long long key = hash(cloud[i]);
            grid_[key].push_back(static_cast<int>(i));
        }
    }

    /**
     * @brief 查询给定半径内的邻域点索引。
     * @param query_pt 查询点。
     * @param radius 查询半径，单位米。
     * @param indices 输出邻域点索引。
     */
    void radiusSearch(const Point3D& query_pt, float radius, std::vector<int>& indices) const {
        indices.clear();
        const int min_x = static_cast<int>(std::floor((query_pt.x() - radius) / cell_size_));
        const int max_x = static_cast<int>(std::floor((query_pt.x() + radius) / cell_size_));
        const int min_y = static_cast<int>(std::floor((query_pt.y() - radius) / cell_size_));
        const int max_y = static_cast<int>(std::floor((query_pt.y() + radius) / cell_size_));
        const float r2 = radius * radius;

        for (int x = min_x; x <= max_x; ++x) {
            for (int y = min_y; y <= max_y; ++y) {
                const long long key = getKey(x, y);
                auto it = grid_.find(key);
                if (it == grid_.end()) continue;

                for (int idx : it->second) {
                    const auto& pt = (*cloud_ref_)[idx];
                    const float dx = query_pt.x() - pt.x();
                    const float dy = query_pt.y() - pt.y();
                    if (dx * dx + dy * dy <= r2) indices.push_back(idx);
                }
            }
        }
    }

private:
    float cell_size_ = 0.02f;                                     // 网格边长
    const PointCloud* cloud_ref_ = nullptr;                       // 被索引点云
    std::unordered_map<long long, std::vector<int>> grid_;        // 二维网格到点索引列表

    long long getKey(int x, int y) const {
        return (static_cast<long long>(x) * 73856093LL) ^
               (static_cast<long long>(y) * 19349663LL);
    }

    long long hash(const Point3D& p) const {
        const int x = static_cast<int>(std::floor(p.x() / cell_size_));
        const int y = static_cast<int>(std::floor(p.y() / cell_size_));
        return getKey(x, y);
    }
};

/**
 * @brief 单个粗候选圆心及其评分统计。
 */
struct CenterCandidate {
    Eigen::Vector2f center = Eigen::Vector2f::Zero();                 // 候选圆心位置
    float score = -std::numeric_limits<float>::infinity();            // 综合评分
    float inner_weight = 0.0f;                                        // 落在理论圆内部的权重
    float angular_coverage = 0.0f;                                    // 圆环支持点的角向覆盖率
    int ring_count = 0;                                               // 圆环带支持点数量
    int inner_count = 0;                                              // 理论圆内部点数量
};
/**
 * @brief 粗候选圆心采样计划。
 */
struct CandidateSearchPlan {
    float fit_band = 0.0f;        // 圆环带宽
    float density_radius = 0.0f;  // 密度估计邻域半径
    float min_x = 0.0f;           // 搜索区域最小 X
    float max_x = 0.0f;           // 搜索区域最大 X
    float min_y = 0.0f;           // 搜索区域最小 Y
    float max_y = 0.0f;           // 搜索区域最大 Y
    float grid_step = 0.0f;       // 网格采样步长
    int nx = 0;                   // X 方向采样数
    int ny = 0;                   // Y 方向采样数
};

enum class CandidateRejectReason {
    accepted,
    no_neighbors,
    insufficient_ring_points,
    inner_core_occupied,
    sector_coverage_failed  // 圆环支持点角向覆盖率不足
};

struct CandidateSearchDiagnostics {
    std::string failure_reason;                  // 候选搜索失败原因
    int expected_candidate_count = 0;            // 当前期望保留的候选数量，缺孔板场景下等于可见孔数
    int sampled_centers = 0;                     // 网格采样点总数
    int no_neighbor_centers = 0;                 // 邻域为空的采样点数量
    int insufficient_ring_centers = 0;           // 圆环支持点不足的采样点数量
    int inner_core_occupied_centers = 0;         // 2/3 半径内存在点的采样点数量
    int sector_coverage_failed_centers = 0;      // 圆环支持点角向覆盖率不足的采样点数量
    int pre_nms_trimmed_candidates = 0;          // 排名预筛阶段被截断丢弃的候选数
    int suppressed_candidates = 0;               // 最终按距离约束被抑制掉的候选数
    int fallback_rounds_used = 0;                // 为补齐目标候选数触发的回退轮数
    int fallback_direct_filled_candidates = 0;   // 最后一轮直接补尾追加的候选数
    int insufficient_geometric_candidates = 0;   // 几何合法候选相对目标数量仍短缺的个数
};

/**
 * @brief 统一候选搜索产物。
 * @details 将共享候选搜索阶段的关键结果集中打包，供不同策略直接复用。
 */
struct CandidateSearchArtifacts {
    CandidateSearchPlan plan;                     // 共享搜索计划
    CandidateSearchDiagnostics diagnostics;       // 候选搜索诊断信息
    std::vector<float> density_weights;           // 点级密度抑制权重
    std::vector<CenterCandidate> raw_candidates;  // 原始候选圆心
    std::vector<CenterCandidate> candidates;      // 去重截断后的候选圆心
};

namespace detail {

inline constexpr float kTwoPi = 6.28318530717958647692f;           // 圆周角总弧度
inline constexpr float kMinThreeSectorCoverage = 2.0f / 3.0f;      // 候选圆心需要达到的最小角向覆盖率
inline constexpr float kCoverageScoreWeight = 10.0f;                // 角向覆盖率对综合评分的加权系数
inline constexpr float kInnerPenaltyWeight = 1.0f;                 // 内点权重软抑制项的加权系数

/**
 * @brief 候选圆心邻域支持统计。
 * @details 集中保存单次邻域遍历得到的环带权重、内圈点数量与角向覆盖信息，
 *          避免评分函数散落过多输出参数。
 */
struct CandidateSupportStats {
    float inner_weight = 0.0f;                  // 理论圆内部累计权重
    float angular_coverage = 0.0f;              // 圆环支持点角向覆盖率
    int ring_count = 0;                         // 圆环带支持点数量
    int inner_count = 0;                        // 理论圆内部点数量
    int inner_core_count = 0;                   // 2/3 半径内点数量
    std::vector<float> ring_angles;             // 圆环支持点极角列表
};
// 仅供候选搜索内部使用的分位数计算，避免把整块 ROI 的极端离群点直接带进搜索边界。
inline float percentileFromPointCloud(const PointCloud& cloud, int axis, float q) {
    if (cloud.empty()) return 0.0f;

    q = std::clamp(q, 0.0f, 1.0f);
    std::vector<float> values;
    values.reserve(cloud.size());
    for (const auto& p : cloud) values.push_back(p[axis]);

    const size_t idx = static_cast<size_t>(q * static_cast<float>(values.size() - 1));
    std::nth_element(values.begin(), values.begin() + idx, values.end());
    return values[idx];
}

/**
 * @brief 计算圆环支持点的角向覆盖率。
 * @param ring_angles 圆环支持点的极角列表，单位弧度。
 * @return 覆盖率，范围 [0, 1]。
 */
inline float computeAngularCoverage(std::vector<float> ring_angles) {
    if (ring_angles.size() < 3U) return 0.0f;

    for (float& angle : ring_angles) {
        if (angle < 0.0f) angle += kTwoPi;
    }
    std::sort(ring_angles.begin(), ring_angles.end());

    float max_gap = 0.0f;
    for (size_t i = 0; i + 1 < ring_angles.size(); ++i) {
        max_gap = std::max(max_gap, ring_angles[i + 1] - ring_angles[i]);
    }
    max_gap = std::max(max_gap, (kTwoPi + ring_angles.front()) - ring_angles.back());
    return 1.0f - max_gap / kTwoPi;
}

/**
 * @brief 判断圆环支持点是否满足最小角向覆盖率。
 * @param angular_coverage 圆环支持点的角向覆盖率。
 * @return 覆盖率达到三分之二时返回 true。
 */
inline bool hasSufficientAngularCoverage(float angular_coverage) {
    return angular_coverage + 1e-4f >= kMinThreeSectorCoverage;
}

/**
 * @brief 统计候选圆心邻域中的环带/内圈支持信息。
 * @param center 候选圆心。
 * @param aligned_cloud 已对齐到标定板平面的点云。
 * @param density_weights 点级密度抑制权重。
 * @param neighbors 查询得到的邻域点索引。
 * @param circle_radius 理论圆半径。
 * @param band 圆环带宽。
 * @param inner_radius 理论圆内部判定半径。
 * @param inner_core_radius 候选圆心必须保持为空的内核半径。
 * @param stats 输出支持统计。
 */
inline void accumulateCandidateSupportStats(const Eigen::Vector2f& center,
                                            const PointCloud& aligned_cloud,
                                            const std::vector<float>& density_weights,
                                            const std::vector<int>& neighbors,
                                            float circle_radius,
                                            float band,
                                            float inner_radius,
                                            float inner_core_radius,
                                            CandidateSupportStats& stats) {
    stats = CandidateSupportStats();
    stats.ring_angles.reserve(neighbors.size());

    for (int idx : neighbors) {
        const auto& p = aligned_cloud[idx];
        const float dx = p.x() - center.x();
        const float dy = p.y() - center.y();
        const float distance = std::sqrt(dx * dx + dy * dy);
        const float weight = density_weights.empty() ? 1.0f : density_weights[idx];
        if (distance < inner_core_radius) ++stats.inner_core_count;
        if (std::abs(distance - circle_radius) <= band) {
            ++stats.ring_count;
            stats.ring_angles.push_back(std::atan2(dy, dx));
        } else if (distance < inner_radius) {
            stats.inner_weight += weight;
            ++stats.inner_count;
        }
    }

    stats.angular_coverage = computeAngularCoverage(stats.ring_angles);
}

/**
 * @brief 计算单个候选圆心的环带支持得分。
 * @param candidate 待评估的候选圆心，函数会回填评分统计字段。
 * @param aligned_cloud 已对齐到标定板平面的点云。
 * @param grid 用于邻域查询的二维空间哈希。
 * @param density_weights 点级密度抑制权重，为空时按等权处理。
 * @param circle_radius 理论圆半径。
 * @param band 圆环带宽。
 * @param reject_reason 输出候选被拒绝的原因。
 * @return 合法候选返回综合得分；非法候选返回负无穷。
 * @details 当前版本同时把圆环支持点数量、中心空洞和角向覆盖率作为硬门槛，
 *          评分只用于合法候选之间的排序。
 */
inline float scoreCenterCandidate(CenterCandidate& candidate,
                                  const PointCloud& aligned_cloud,
                                  SpatialHash& grid,
                                  const std::vector<float>& density_weights,
                                  float circle_radius,
                                  float band,
                                  CandidateRejectReason& reject_reason) {
    candidate.score = -std::numeric_limits<float>::infinity();
    candidate.inner_weight = 0.0f;
    candidate.angular_coverage = 0.0f;
    candidate.ring_count = 0;
    candidate.inner_count = 0;

    Point3D query(candidate.center.x(), candidate.center.y(), 0.0f);
    std::vector<int> neighbors;
    const float search_radius = circle_radius + 2.0f * band;
    const float inner_radius = std::max(0.0f, circle_radius - band);
    const float inner_core_radius = circle_radius * (2.0f / 3.0f);
    grid.radiusSearch(query, search_radius, neighbors);
    if (neighbors.empty()) {
        reject_reason = CandidateRejectReason::no_neighbors;
        return -std::numeric_limits<float>::infinity();
    }

    CandidateSupportStats stats;
    accumulateCandidateSupportStats(candidate.center, aligned_cloud, density_weights, neighbors,
                                    circle_radius, band, inner_radius, inner_core_radius, stats);
    candidate.inner_weight = stats.inner_weight;
    candidate.angular_coverage = stats.angular_coverage;
    candidate.ring_count = stats.ring_count;
    candidate.inner_count = stats.inner_count;
    // 理论圆内部点数仅保留为统计量与排序辅助信息，不再作为候选剔除条件。

    if (candidate.ring_count < 3) {
        reject_reason = CandidateRejectReason::insufficient_ring_points;
        return -std::numeric_limits<float>::infinity();
    }

    if (stats.inner_core_count > 1) {
        reject_reason = CandidateRejectReason::inner_core_occupied;
        return -std::numeric_limits<float>::infinity();
    }

    if (!hasSufficientAngularCoverage(candidate.angular_coverage)) {
        reject_reason = CandidateRejectReason::sector_coverage_failed;
        return -std::numeric_limits<float>::infinity();
    }

    reject_reason = CandidateRejectReason::accepted;
    // 环带点数与角向覆盖率已作为硬门槛使用，这里保留覆盖率作为候选之间的排序评分。
    candidate.score = candidate.angular_coverage * kCoverageScoreWeight -
                      candidate.inner_weight * kInnerPenaltyWeight;
    return candidate.score;
}

// 按分数从高到低排序，保证后续每一轮回退都基于同一优先级。
inline std::vector<CenterCandidate> sortCandidatesByScore(const std::vector<CenterCandidate>& candidates) {
    std::vector<CenterCandidate> sorted = candidates;
    std::sort(sorted.begin(), sorted.end(),
              [](const CenterCandidate& lhs, const CenterCandidate& rhs) {
                  if (lhs.score != rhs.score) return lhs.score > rhs.score;
                  if (lhs.angular_coverage != rhs.angular_coverage) {
                      return lhs.angular_coverage > rhs.angular_coverage;
                  }
                  if (lhs.inner_count != rhs.inner_count) return lhs.inner_count < rhs.inner_count;
                  return lhs.ring_count > rhs.ring_count;
              });
    return sorted;
}

// 统一计算按倍数扩张后的候选保留上限，避免不同阶段散落魔法数。
inline size_t computeScaledKeepCount(size_t expected_count,
                                     size_t scale,
                                     size_t min_keep,
                                     size_t max_keep) {
    const size_t scaled = expected_count * scale;
    return std::clamp(std::max(scaled, min_keep), min_keep, max_keep);
}

// 截取排序后靠前的一段候选，供预筛和回退扩池复用。
inline std::vector<CenterCandidate> takeTopCandidates(const std::vector<CenterCandidate>& sorted_candidates,
                                                      size_t keep_count) {
    const size_t actual_keep = std::min(sorted_candidates.size(), keep_count);
    return std::vector<CenterCandidate>(sorted_candidates.begin(),
                                        sorted_candidates.begin() + actual_keep);
}

// 按最小距离做贪心保留；输入必须已按分数从高到低排序。
inline std::vector<CenterCandidate> selectDistinctCandidates(const std::vector<CenterCandidate>& sorted_candidates,
                                                             float min_dist,
                                                             size_t max_keep,
                                                             int* suppressed_count = nullptr) {
    if (suppressed_count != nullptr) *suppressed_count = 0;
    if (sorted_candidates.empty() || max_keep == 0U) return {};

    std::vector<CenterCandidate> kept;
    kept.reserve(std::min(sorted_candidates.size(), max_keep));
    const float min_dist2 = min_dist * min_dist;
    for (const auto& candidate : sorted_candidates) {
        bool suppressed = false;
        for (const auto& kept_candidate : kept) {
            if ((candidate.center - kept_candidate.center).squaredNorm() < min_dist2) {
                suppressed = true;
                if (suppressed_count != nullptr) ++(*suppressed_count);
                break;
            }
        }
        if (suppressed) continue;

        kept.push_back(candidate);
        if (kept.size() >= max_keep) break;
    }
    return kept;
}

// 直接按排序顺序补尾，只要求不是完全相同的网格点，用作最后一轮“数量补齐”兜底。
inline void appendRemainingUniqueCandidates(const std::vector<CenterCandidate>& sorted_candidates,
                                            size_t target_keep,
                                            std::vector<CenterCandidate>& selected,
                                            int& appended_count) {
    const float duplicate_dist2 = 1e-10f;
    for (const auto& candidate : sorted_candidates) {
        if (selected.size() >= target_keep) break;

        bool duplicated = false;
        for (const auto& kept_candidate : selected) {
            if ((candidate.center - kept_candidate.center).squaredNorm() <= duplicate_dist2) {
                duplicated = true;
                break;
            }
        }
        if (duplicated) continue;

        selected.push_back(candidate);
        ++appended_count;
    }
}

/**
 * @brief 在图像上绘制一个实心候选点。
 * @param image 输出图像。
 * @param cx 候选点像素 X 坐标。
 * @param cy 候选点像素 Y 坐标。
 * @param radius 绘制半径，单位像素。
 * @param r 红色通道。
 * @param g 绿色通道。
 * @param b 蓝色通道。
 */
inline void drawFilledPoint(Bitmap& image,
                            int cx,
                            int cy,
                            int radius,
                            uint8_t r,
                            uint8_t g,
                            uint8_t b) {
    const int radius2 = radius * radius;
    for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
            if (dx * dx + dy * dy > radius2) continue;
            const int x = cx + dx;
            const int y = cy + dy;
            if (x < 0 || x >= image.width || y < 0 || y >= image.height) continue;

            const int idx = (y * image.width + x) * 3;
            if (idx < 0 || idx + 2 >= static_cast<int>(image.data.size())) continue;
            image.data[idx] = r;
            image.data[idx + 1] = g;
            image.data[idx + 2] = b;
        }
    }
}

/**
 * @brief 根据二维边界计算候选点图像尺寸。
 * @param min_x 二维平面最小 X。
 * @param max_x 二维平面最大 X。
 * @param min_y 二维平面最小 Y。
 * @param max_y 二维平面最大 Y。
 * @param width 输出图像宽度。
 * @param height 输出图像高度。
 * @return 尺寸有效时返回 true。
 */
inline bool computeCandidateImageSize(float min_x,
                                      float max_x,
                                      float min_y,
                                      float max_y,
                                      int& width,
                                      int& height) {
    constexpr int kLongSidePixels = 1024;       // 长边固定像素数，避免不同板大小导致图像过大
    constexpr int kMinSidePixels = 256;         // 短边最小像素数，保证稀疏候选仍可辨认
    constexpr int kMaxSidePixels = 2048;        // 单边上限，防止异常边界生成超大图片

    const float range_x = max_x - min_x;
    const float range_y = max_y - min_y;
    if (range_x <= 0.0f || range_y <= 0.0f ||
        !std::isfinite(range_x) || !std::isfinite(range_y)) {
        return false;
    }

    if (range_x >= range_y) {
        width = kLongSidePixels;
        height = static_cast<int>(std::round(kLongSidePixels * range_y / range_x));
    } else {
        height = kLongSidePixels;
        width = static_cast<int>(std::round(kLongSidePixels * range_x / range_y));
    }

    width = std::clamp(width, kMinSidePixels, kMaxSidePixels);
    height = std::clamp(height, kMinSidePixels, kMaxSidePixels);
    return width > 0 && height > 0;
}

}  // namespace detail

/**
 * @brief 构建候选圆心搜索计划。
 * @param aligned_cloud 对齐到板平面的点云。
 * @param circle_radius 理论圆半径。
 * @param plan 输出搜索计划。
 * @return 计划有效时返回 true。
 */
inline bool buildCandidateSearchPlan(const PointCloud& aligned_cloud,
                                     float circle_radius,
                                     CandidateSearchPlan& plan) {
    if (aligned_cloud.empty()) return false;

    plan.fit_band = circle_radius * 0.25f;
    plan.density_radius =
        std::clamp(std::max(plan.fit_band * 2.5f, circle_radius * 0.20f), 0.02f, circle_radius * 0.8f);

    // 搜索范围直接使用平面对齐点云的分位数边界。
    plan.min_x = detail::percentileFromPointCloud(aligned_cloud, 0, 0.01f);
    plan.max_x = detail::percentileFromPointCloud(aligned_cloud, 0, 0.99f);
    plan.min_y = detail::percentileFromPointCloud(aligned_cloud, 1, 0.01f);
    plan.max_y = detail::percentileFromPointCloud(aligned_cloud, 1, 0.99f);
    if (!std::isfinite(plan.min_x) || !std::isfinite(plan.max_x) ||
        !std::isfinite(plan.min_y) || !std::isfinite(plan.max_y)) {
        return false;
    }
    if (plan.max_x <= plan.min_x || plan.max_y <= plan.min_y) return false;

    plan.grid_step = circle_radius * 0.05f;
    plan.nx = static_cast<int>(std::ceil((plan.max_x - plan.min_x) / plan.grid_step)) + 1;
    plan.ny = static_cast<int>(std::ceil((plan.max_y - plan.min_y) / plan.grid_step)) + 1;
    return plan.nx > 1 && plan.ny > 1;
}

/**
 * @brief 计算点云密度权重。
 * @param cloud 输入点云。
 * @param grid 对应空间哈希。
 * @param radius 局部密度统计半径。
 * @return 每个点对应的密度抑制权重。
 */
inline std::vector<float> buildDensityWeights(const PointCloud& cloud,
                                              SpatialHash& grid,
                                              float radius) {
    std::vector<float> weights(cloud.size(), 1.0f);
    std::vector<int> neighbors;
    for (size_t i = 0; i < cloud.size(); ++i) {
        grid.radiusSearch(cloud[i], radius, neighbors);
        int count = 0;
        for (int idx : neighbors) {
            if ((cloud[idx] - cloud[i]).head<2>().squaredNorm() > 1e-8f) count++;
        }
        weights[i] = 1.0f / std::sqrt(static_cast<float>(std::max(1, count)));
    }
    return weights;
}

/**
 * @brief 在搜索网格上采样粗候选圆心。
 * @param aligned_cloud 对齐到板平面的点云。
 * @param search_grid 查询网格。
 * @param density_weights 密度权重。
 * @param circle_radius 理论圆半径。
 * @param plan 搜索计划。
 * @return 通过基础筛选的粗候选集合。
 */
inline std::vector<CenterCandidate> sampleCenterCandidates(const PointCloud& aligned_cloud,
                                                           SpatialHash& search_grid,
                                                           const std::vector<float>& density_weights,
                                                           float circle_radius,
                                                           const CandidateSearchPlan& plan,
                                                           CandidateSearchDiagnostics& diagnostics) {
    std::vector<CenterCandidate> raw_candidates;
    raw_candidates.reserve(static_cast<size_t>(plan.nx) * static_cast<size_t>(plan.ny) / 4U);
    diagnostics.sampled_centers = plan.nx * plan.ny;
    for (int iy = 0; iy < plan.ny; ++iy) {
        const float y = plan.min_y + static_cast<float>(iy) * plan.grid_step;
        for (int ix = 0; ix < plan.nx; ++ix) {
            const float x = plan.min_x + static_cast<float>(ix) * plan.grid_step;
            CenterCandidate candidate;
            CandidateRejectReason reject_reason = CandidateRejectReason::accepted;
            candidate.center = Eigen::Vector2f(x, y);
            candidate.score = detail::scoreCenterCandidate(candidate,
                                                           aligned_cloud,
                                                           search_grid,
                                                           density_weights,
                                                           circle_radius,
                                                           plan.fit_band,
                                                           reject_reason);
            if (!std::isfinite(candidate.score)) {
                if (reject_reason == CandidateRejectReason::no_neighbors) {
                    diagnostics.no_neighbor_centers++;
                } else if (reject_reason == CandidateRejectReason::insufficient_ring_points) {
                    diagnostics.insufficient_ring_centers++;
                } else if (reject_reason == CandidateRejectReason::inner_core_occupied) {
                    diagnostics.inner_core_occupied_centers++;
                } else if (reject_reason == CandidateRejectReason::sector_coverage_failed) {
                    diagnostics.sector_coverage_failed_centers++;
                }
                continue;
            }
            raw_candidates.push_back(candidate);
        }
    }
    return raw_candidates;
}

/**
 * @brief 对粗候选做抑制与截断，保留最有价值的一批候选圆心。
 * @param raw_candidates 原始粗候选。
 * @param circle_radius 理论圆半径。
 * @param model_count 理论孔数量，用于估算最大保留候选数。
 * @return 经过去重后的候选集合。
 */
inline std::vector<CenterCandidate> selectTopCandidates(const std::vector<CenterCandidate>& raw_candidates,
                                                        float circle_radius,
                                                        size_t model_count,
                                                        CandidateSearchDiagnostics& diagnostics) {
    diagnostics.pre_nms_trimmed_candidates = 0;
    diagnostics.suppressed_candidates = 0;
    diagnostics.fallback_rounds_used = 0;
    diagnostics.fallback_direct_filled_candidates = 0;
    diagnostics.insufficient_geometric_candidates = 0;
    if (raw_candidates.empty() || model_count == 0U) return {};

    const std::vector<CenterCandidate> sorted_candidates = detail::sortCandidatesByScore(raw_candidates);
    const size_t target_keep = model_count;
    const float base_nms_radius = circle_radius * 2.0f;

    // 主流程先只保留高分候选的大池子，避免全量网格噪声直接污染 NMS。
    const size_t primary_pool_keep =
        std::min(sorted_candidates.size(), detail::computeScaledKeepCount(model_count, 6U, 24U, 96U));
    const std::vector<CenterCandidate> primary_pool =
        detail::takeTopCandidates(sorted_candidates, primary_pool_keep);
    diagnostics.pre_nms_trimmed_candidates =
        static_cast<int>(sorted_candidates.size() - primary_pool.size());

    const size_t primary_max_keep =
        std::min(sorted_candidates.size(), detail::computeScaledKeepCount(model_count, 2U, 8U, 24U));
    int suppressed_count = 0;
    std::vector<CenterCandidate> candidates =
        detail::selectDistinctCandidates(primary_pool, base_nms_radius, primary_max_keep, &suppressed_count);
    diagnostics.suppressed_candidates = suppressed_count;

    // 第一轮回退：直接放大到全部几何合法候选，再用原始 NMS 半径重跑一次。
    if (candidates.size() < target_keep && sorted_candidates.size() > primary_pool.size()) {
        ++diagnostics.fallback_rounds_used;
        suppressed_count = 0;
        candidates =
            detail::selectDistinctCandidates(sorted_candidates, base_nms_radius, sorted_candidates.size(),
                                             &suppressed_count);
        diagnostics.pre_nms_trimmed_candidates = 0;
        diagnostics.suppressed_candidates = suppressed_count;
    }

    // 第二轮回退：若仍不足，逐级放宽 NMS 半径，优先尝试把被同心邻域压掉的候选补回来。
    if (candidates.size() < target_keep) {
        constexpr float kRelaxedRadiusScales[] = {0.85f, 0.70f, 0.55f};
        for (float radius_scale : kRelaxedRadiusScales) {
            ++diagnostics.fallback_rounds_used;
            suppressed_count = 0;
            const float relaxed_radius = circle_radius * 2.0f * radius_scale;
            candidates =
                detail::selectDistinctCandidates(sorted_candidates, relaxed_radius, sorted_candidates.size(),
                                                 &suppressed_count);
            diagnostics.suppressed_candidates = suppressed_count;
            if (candidates.size() >= target_keep) break;
        }
    }

    // 最后一轮兜底：若几何合法候选总数已足够，只按“不是同一个网格点”直接补尾到目标数。
    if (candidates.size() < target_keep && sorted_candidates.size() >= target_keep) {
        ++diagnostics.fallback_rounds_used;
        detail::appendRemainingUniqueCandidates(sorted_candidates,
                                                target_keep,
                                                candidates,
                                                diagnostics.fallback_direct_filled_candidates);
    }

    if (candidates.size() > target_keep) candidates.resize(target_keep);
    if (candidates.size() < target_keep) {
        diagnostics.insufficient_geometric_candidates =
            static_cast<int>(target_keep - candidates.size());
    }
    return candidates;
}

/**
 * @brief 将所有通过几何筛选的候选圆心保存为二维平面图片。
 * @param output_file 输出 BMP 图片路径。
 * @param candidates 候选圆心集合，通常使用 NMS 前的 raw_candidates。
 * @param plan 候选搜索计划，用于把对齐平面坐标映射到图片坐标。
 * @return 保存成功返回 true；没有候选或坐标边界无效时返回 false。
 * @details 图片只绘制候选圆心点，不叠加标定板点云、坐标轴或文字，便于快速检查候选分布。
 */
inline bool saveCandidateCentersImage(const std::string& output_file,
                                      const std::vector<CenterCandidate>& candidates,
                                      const CandidateSearchPlan& plan) {
    if (candidates.empty()) return false;

    constexpr int kPaddingPixels = 24;             // 图像留白，避免边界候选点被裁切
    constexpr int kCandidatePixelRadius = 2;       // 候选点显示半径，只用于肉眼可见
    constexpr uint8_t kBackground = 255;           // 白色背景
    constexpr uint8_t kPointR = 20;                // 候选点颜色：深蓝
    constexpr uint8_t kPointG = 80;                // 候选点绿色通道
    constexpr uint8_t kPointB = 220;               // 候选点蓝色通道

    int width = 0;
    int height = 0;
    if (!detail::computeCandidateImageSize(plan.min_x, plan.max_x, plan.min_y, plan.max_y,
                                           width, height)) {
        return false;
    }

    Bitmap image;
    image.width = width;
    image.height = height;
    image.data.assign(static_cast<size_t>(width) * static_cast<size_t>(height) * 3U,
                      kBackground);

    const float drawable_width = static_cast<float>(std::max(1, width - 2 * kPaddingPixels));
    const float drawable_height = static_cast<float>(std::max(1, height - 2 * kPaddingPixels));
    const float range_x = plan.max_x - plan.min_x;
    const float range_y = plan.max_y - plan.min_y;

    for (const auto& candidate : candidates) {
        const float normalized_x = (candidate.center.x() - plan.min_x) / range_x;
        const float normalized_y = (candidate.center.y() - plan.min_y) / range_y;
        if (!std::isfinite(normalized_x) || !std::isfinite(normalized_y)) continue;

        const int px = kPaddingPixels + static_cast<int>(std::round(normalized_x * drawable_width));
        // 图片坐标 Y 轴向下，这里翻转对齐平面 Y 轴，使几何方向在图中保持直观。
        const int py = kPaddingPixels + static_cast<int>(std::round((1.0f - normalized_y) * drawable_height));
        detail::drawFilledPoint(image, px, py, kCandidatePixelRadius, kPointR, kPointG, kPointB);
    }

    image.save(output_file);
    return true;
}

/**
 * @brief 构建统一候选搜索产物。
 * @param aligned_cloud 对齐到板平面的点云。
 * @param circle_radius 理论圆半径。
 * @param required_center_count 候选圆心至少需要保留的目标数量。
 *        该值允许由上层传入“当前可见孔子集数量”，用于缺孔板场景下收缩搜索目标。
 * @param artifacts 输出统一候选搜索产物。
 * @return 构建成功且候选数达到目标数量时返回 true。
 */
inline bool buildCandidateSearchArtifacts(const PointCloud& aligned_cloud,
                                          float circle_radius,
                                          size_t required_center_count,
                                          CandidateSearchArtifacts& artifacts) {
    artifacts = CandidateSearchArtifacts();
    artifacts.diagnostics.expected_candidate_count = static_cast<int>(required_center_count);
    if (!buildCandidateSearchPlan(aligned_cloud, circle_radius, artifacts.plan)) {
        artifacts.diagnostics.failure_reason = "invalid_search_plan";
        return false;
    }

    SpatialHash density_grid(std::max(0.02f, artifacts.plan.density_radius));
    density_grid.setInputCloud(aligned_cloud);
    artifacts.density_weights =
        buildDensityWeights(aligned_cloud, density_grid, artifacts.plan.density_radius);

    SpatialHash search_grid(std::max(0.02f, circle_radius + artifacts.plan.fit_band));
    search_grid.setInputCloud(aligned_cloud);
    artifacts.raw_candidates =
        sampleCenterCandidates(aligned_cloud, search_grid, artifacts.density_weights,
                               circle_radius, artifacts.plan, artifacts.diagnostics);
    if (artifacts.raw_candidates.empty()) {
        artifacts.diagnostics.failure_reason = "no_raw_candidates";
        return false;
    }

    artifacts.candidates =
        selectTopCandidates(artifacts.raw_candidates, circle_radius,
                            required_center_count, artifacts.diagnostics);
    if (artifacts.candidates.size() < required_center_count) {
        artifacts.diagnostics.failure_reason = "insufficient_geometric_candidates";
        return false;
    }
    artifacts.diagnostics.failure_reason.clear();
    return true;
}

}  // namespace lidar_candidate

#endif  // LIDAR_CANDIDATE_SEARCH_HPP
