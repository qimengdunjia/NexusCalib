/**
 * @file pipeline.cpp
 * @brief 多传感器标定流水线实现。
 * @details 包含雷达到车身、相机到车身、直接 LiDAR->Camera 标定，以及基于共同标定板条件的投影可视化与融合输出。
 */
#include "pipeline.hpp"

#include "calibration.hpp"
#include "image_algo.hpp"
#include "lidar_algo.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
namespace {

struct Rgb8 {
    uint8_t r = 255;
    uint8_t g = 255;
    uint8_t b = 255;
};

Rgb8 colorFromKey(const std::string& key) {
    static constexpr std::array<Rgb8, 8> kPalette = {{
        {255, 80, 80},   // red
        {80, 200, 255},  // cyan
        {120, 255, 120}, // green
        {255, 200, 80},  // orange
        {220, 120, 255}, // magenta
        {80, 255, 220},  // mint
        {255, 120, 180}, // pink
        {180, 180, 255}  // blue
    }};
    const size_t idx = std::hash<std::string>{}(key) % kPalette.size();
    return kPalette[idx];
}

void drawCross(Bitmap& bmp, int u, int v, int radius, const Rgb8& c) {
    bmp.drawLine(u - radius, v, u + radius, v, c.r, c.g, c.b);
    bmp.drawLine(u, v - radius, u, v + radius, c.r, c.g, c.b);
}

void drawPoint(Bitmap& bmp, int u, int v, const Rgb8& c) {
    if (u < 0 || u >= bmp.width || v < 0 || v >= bmp.height) return;
    const int idx = (v * bmp.width + u) * 3;
    if (idx < 0 || idx + 2 >= static_cast<int>(bmp.data.size())) return;
    bmp.data[idx] = c.r;
    bmp.data[idx + 1] = c.g;
    bmp.data[idx + 2] = c.b;
}

void drawInteger(Bitmap& bmp, int x, int y, int value, int size, const Rgb8& c) {
    const std::string text = std::to_string(value);
    int cursor_x = x;
    for (char ch : text) {
        if (ch == '-') {
            bmp.drawLine(cursor_x, y + size, cursor_x + size, y + size, c.r, c.g, c.b);
            cursor_x += size + 2;
            continue;
        }
        if (ch >= '0' && ch <= '9') {
            bmp.drawDigit(cursor_x, y, ch - '0', size, c.r, c.g, c.b);
            cursor_x += size + 4;
        }
    }
}

Rgb8 depthToColor(float z, float z_min, float z_max) {
    // 为什么用连续色带：整帧点云数量大，直接单色难以判断前后层次，深度色带便于快速观察遮挡与外参趋势。
    if (!std::isfinite(z) || !std::isfinite(z_min) || !std::isfinite(z_max)) return {255, 255, 255};
    if (z_max <= z_min + 1e-6f) return {255, 255, 0};

    float t = (z - z_min) / (z_max - z_min);
    t = std::clamp(t, 0.0f, 1.0f);
    const uint8_t r = static_cast<uint8_t>(std::lround((1.0f - t) * 255.0f));
    const uint8_t g = static_cast<uint8_t>(std::lround((1.0f - std::abs(2.0f * t - 1.0f)) * 255.0f));
    const uint8_t b = static_cast<uint8_t>(std::lround(t * 255.0f));
    return {r, g, b};
}

/**
 * @brief 打印已经完成 hole-id 绑定的 LiDAR 圆心坐标。
 * @param lidar_name 当前 LiDAR 名称。
 * @param records 已匹配到标定板和圆孔 id 的圆心记录。
 */
void logLidarMatchedCenters(const std::string& lidar_name,
                            const std::vector<MatchedCenterRecord>& records) {
    LOG_DEBUG() << "lidar=" << lidar_name
                << " stage=lidar_center_dump status=ok"
                << " matched_centers=" << records.size();

    for (const auto& rec : records) {
        LOG_DEBUG() << std::fixed << std::setprecision(6)
                    << "lidar=" << lidar_name
                    << " stage=lidar_center_dump"
                    << " board=" << rec.board_name
                    << " hole_id=" << rec.hole_id
                    << " lidar_x_m=" << rec.lidar.x()
                    << " lidar_y_m=" << rec.lidar.y()
                    << " lidar_z_m=" << rec.lidar.z();
    }
}

/**
 * @brief 根据标定板 marker 角点估计 board->body 参考位姿。
 * @param markers 当前标定板的 marker 几何配置。
 * @param T_board_to_body 输出：board 坐标系到 body 坐标系的刚体变换。
 * @return 若估计成功返回 true。
 */
bool estimateBoardToBodyFromMarkers(const std::vector<MarkerConfig>& markers,
                                    Eigen::Matrix4f& T_board_to_body) {
    PointCloud board_points;
    PointCloud body_points;
    board_points.reserve(markers.size() * 4U);
    body_points.reserve(markers.size() * 4U);

    for (const auto& marker : markers) {
        if (marker.corners_board.size() != marker.corners_body.size()) continue;
        for (size_t i = 0; i < marker.corners_board.size(); ++i) {
            board_points.emplace_back(marker.corners_board[i].cast<float>(), 1.0f);
            body_points.emplace_back(marker.corners_body[i].cast<float>(), 1.0f);
        }
    }

    if (board_points.size() < static_cast<size_t>(constants::kMinCentersForCalibration)) {
        return false;
    }
    return estimateTransformation(board_points, body_points, T_board_to_body);
}

/**
 * @brief 按当前 LiDAR 配置裁剪单板可见圆孔集合。
 * @param lidar_name 当前 LiDAR 名称，仅用于日志。
 * @param board_name 当前标定板名称。
 * @param board_params 当前单板参数，会原地更新 holes 与运行时必需圆心数量。
 * @return 裁剪成功返回 true；若配置非法或引用了不存在的 hole id 则返回 false。
 */
bool applyVisibleHoleSelection(const std::string& lidar_name,
                               const std::string& board_name,
                               Params& board_params) {
    const auto visible_it = board_params.lidar.visible_hole_ids_map.find(board_name);
    if (visible_it == board_params.lidar.visible_hole_ids_map.end()) {
        // 没有 visible_hole_ids 时按“全孔可见”处理，避免重新引入 board min_required 配置语义。
        board_params.min_required_holes = static_cast<int>(board_params.holes.size());
        LOG_DEBUG() << "lidar=" << lidar_name
                    << " board=" << board_name
                    << " stage=visible_hole_selection status=ok source=all_holes"
                    << " active_holes=" << board_params.holes.size()
                    << " required_holes=" << board_params.min_required_holes;
        return true;
    }
    if (board_params.holes.empty()) {
        LOG_ERROR() << "lidar=" << lidar_name
                    << " board=" << board_name
                    << " stage=visible_hole_selection status=failed reason=board_holes_empty";
        return false;
    }

    const auto& visible_hole_ids = visible_it->second;
    std::vector<HoleConfig> filtered_holes;
    filtered_holes.reserve(visible_hole_ids.size());
    for (int hole_id : visible_hole_ids) {
        const auto hole_it = std::find_if(
            board_params.holes.begin(),
            board_params.holes.end(),
            [hole_id](const HoleConfig& hole) { return hole.id == hole_id; });
        if (hole_it == board_params.holes.end()) {
            LOG_ERROR() << "lidar=" << lidar_name
                        << " board=" << board_name
                        << " stage=visible_hole_selection status=failed reason=hole_id_not_found"
                        << " hole_id=" << hole_id;
            return false;
        }
        filtered_holes.push_back(*hole_it);
    }

    board_params.holes = std::move(filtered_holes);
    board_params.min_required_holes = static_cast<int>(board_params.holes.size());

    std::ostringstream hole_ids_stream;
    for (size_t idx = 0; idx < board_params.holes.size(); ++idx) {
        if (idx != 0U) hole_ids_stream << ",";
        hole_ids_stream << board_params.holes[idx].id;
    }
    LOG_DEBUG() << "lidar=" << lidar_name
                << " board=" << board_name
                << " stage=visible_hole_selection status=ok"
                << " active_holes=" << board_params.holes.size()
                << " required_holes=" << board_params.min_required_holes
                << " hole_ids=" << hole_ids_stream.str();
    return true;
}

const HoleConfig* findHoleById(const std::vector<HoleConfig>& holes, int hole_id) {
    const auto it = std::find_if(holes.begin(), holes.end(),
                                 [hole_id](const HoleConfig& hole) { return hole.id == hole_id; });
    return (it == holes.end()) ? nullptr : &(*it);
}

std::vector<std::string> collectCommonBoards(const LidarConfig& lidar_cfg, const CameraConfig& cam_cfg) {
    // 为什么按配置交集：需求明确指定“有共同标定板即投影”，配置层面的交集最稳定且与数据帧是否检出解耦。
    std::unordered_set<std::string> cam_boards(cam_cfg.boards.begin(), cam_cfg.boards.end());
    std::unordered_set<std::string> dedupe;
    std::vector<std::string> common_boards;
    common_boards.reserve(lidar_cfg.boards.size());
    for (const auto& board_name : lidar_cfg.boards) {
        if (cam_boards.count(board_name) == 0) continue;
        if (dedupe.insert(board_name).second) common_boards.push_back(board_name);
    }
    return common_boards;
}

std::unordered_set<std::string> buildBoardLookup(const std::vector<std::string>& boards) {
    return std::unordered_set<std::string>(boards.begin(), boards.end());
}

std::string joinBoardNames(const std::vector<std::string>& boards) {
    if (boards.empty()) return "(none)";
    std::ostringstream oss;
    for (size_t i = 0; i < boards.size(); ++i) {
        if (i != 0) oss << ",";
        oss << boards[i];
    }
    return oss.str();
}

std::string joinBoardPointCounts(const std::vector<std::pair<std::string, size_t>>& board_point_counts) {
    if (board_point_counts.empty()) return "(none)";
    std::ostringstream oss;
    for (size_t i = 0; i < board_point_counts.size(); ++i) {
        if (i != 0) oss << ",";
        oss << board_point_counts[i].first << ":" << board_point_counts[i].second;
    }
    return oss.str();
}

std::string joinBoardTextValues(const std::vector<std::pair<std::string, std::string>>& board_values) {
    if (board_values.empty()) return "(none)";
    std::ostringstream oss;
    for (size_t i = 0; i < board_values.size(); ++i) {
        if (i != 0) oss << ",";
        oss << board_values[i].first << ":" << board_values[i].second;
    }
    return oss.str();
}

size_t resolveParallelThreadCount(const Params& params, size_t task_count) {
    if (!params.parallel.enabled || task_count <= 1U) return 1U;

    size_t max_threads = 0U;
    if (params.parallel.max_threads > 0) {
        max_threads = static_cast<size_t>(params.parallel.max_threads);
    } else {
        max_threads = static_cast<size_t>(std::max(1U, std::thread::hardware_concurrency()));
    }
    return std::max<size_t>(1U, std::min(max_threads, task_count));
}

template <typename Item, typename Func>
auto runBoundedParallel(const Params& params,
                        const char* phase,
                        const char* subphase,
                        const std::vector<Item>& items,
                        bool enabled,
                        Func&& func) -> std::vector<decltype(func(items.front()))> {
    using Result = decltype(func(items.front()));
    std::vector<Result> results;
    results.reserve(items.size());
    if (items.empty()) return results;

    const size_t thread_count = enabled ? resolveParallelThreadCount(params, items.size()) : 1U;
    LOG_INFO() << "phase=" << phase
               << " subphase=" << subphase
               << " parallel=" << (thread_count > 1U ? "true" : "false")
               << " threads=" << thread_count
               << " tasks=" << items.size();

    if (thread_count <= 1U) {
        for (const auto& item : items) results.push_back(func(item));
        return results;
    }

    std::vector<std::optional<Result>> ordered_results(items.size());
    std::atomic<size_t> next_item{0U};
    std::atomic<bool> stop_requested{false};
    std::mutex exception_mutex;
    std::exception_ptr first_exception = nullptr;

    auto worker = [&]() {
        while (!stop_requested.load(std::memory_order_relaxed)) {
            const size_t item_index = next_item.fetch_add(1U, std::memory_order_relaxed);
            if (item_index >= items.size()) break;

            try {
                ordered_results[item_index] = func(items[item_index]);
            } catch (...) {
                {
                    std::lock_guard<std::mutex> lock(exception_mutex);
                    if (!first_exception) first_exception = std::current_exception();
                }
                stop_requested.store(true, std::memory_order_relaxed);
                break;
            }
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(thread_count);
    try {
        for (size_t idx = 0; idx < thread_count; ++idx) {
            workers.emplace_back(worker);
        }
    } catch (...) {
        stop_requested.store(true, std::memory_order_relaxed);
        for (auto& worker_thread : workers) {
            if (worker_thread.joinable()) worker_thread.join();
        }
        throw;
    }

    for (auto& worker_thread : workers) {
        if (worker_thread.joinable()) worker_thread.join();
    }

    if (first_exception) std::rethrow_exception(first_exception);

    for (auto& result : ordered_results) {
        results.push_back(std::move(*result));
    }
    return results;
}

/**
 * @brief 判断 marker 的 body 角点是否包含可用于朝向约束的真实几何。
 * @param markers 当前标定板 marker 几何配置。
 * @return true 表示 body 角点存在非退化空间跨度。
 */
bool hasUsableBodyMarkerGeometry(const std::vector<MarkerConfig>& markers) {
    std::vector<Eigen::Vector3d> body_points;
    body_points.reserve(markers.size() * 4U);
    for (const auto& marker : markers) {
        body_points.insert(body_points.end(), marker.corners_body.begin(), marker.corners_body.end());
    }
    if (body_points.size() < static_cast<size_t>(constants::kMinCentersForCalibration)) return false;

    double max_dist = 0.0;
    for (size_t i = 0; i < body_points.size(); ++i) {
        for (size_t j = i + 1; j < body_points.size(); ++j) {
            max_dist = std::max(max_dist, (body_points[i] - body_points[j]).norm());
        }
    }
    return max_dist > 1e-3;
}

/**
 * @brief 判断 3x3 矩阵是否近似有效旋转矩阵。
 * @param R 待检查旋转矩阵。
 * @return true 表示矩阵有限、正交且行列式接近 1。
 */
bool isUsableRotation(const Eigen::Matrix3f& R) {
    if (!R.allFinite()) return false;
    const float det = R.determinant();
    if (!std::isfinite(det) || std::abs(det - 1.0f) > 0.1f) return false;
    const Eigen::Matrix3f should_be_identity = R.transpose() * R;
    return (should_be_identity - Eigen::Matrix3f::Identity()).norm() < 0.1f;
}

/**
 * @brief 从平面内点中用 PCA 估计 LiDAR 坐标系下的板面法向。
 * @param plane_cloud 单板平面拟合内点。
 * @param normal 输出：单位法向量。
 * @param centroid 输出：平面内点质心。
 * @return true 表示法向估计成功。
 */
bool estimatePlaneNormalFromCloud(const PointCloud& plane_cloud,
                                  Eigen::Vector3f& normal,
                                  Eigen::Vector3f& centroid) {
    normal = Eigen::Vector3f::Zero();
    centroid = Eigen::Vector3f::Zero();
    if (plane_cloud.size() < static_cast<size_t>(constants::kMinCentersForCalibration)) return false;

    for (const auto& point : plane_cloud) centroid += point;
    centroid /= static_cast<float>(plane_cloud.size());

    Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
    for (const auto& point : plane_cloud) {
        const Eigen::Vector3f delta = point - centroid;
        covariance += delta * delta.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
    if (solver.info() != Eigen::Success) return false;

    normal = solver.eigenvectors().col(0);
    const float norm = normal.norm();
    if (!std::isfinite(norm) || norm <= 1e-6f) return false;
    normal /= norm;
    if (normal.dot(-centroid) < 0.0f) normal = -normal;
    return normal.allFinite();
}

/**
 * @brief 由一条平面内坐标轴和法向构造右手正交坐标系。
 * @param axis 平面内第一坐标轴方向。
 * @param normal_hint 平面法向方向。
 * @param frame 输出：列向量分别为 x/y/z 轴。
 * @return true 表示坐标系构造成功。
 */
bool buildFrameFromAxisAndNormal(const Eigen::Vector3f& axis,
                                 const Eigen::Vector3f& normal_hint,
                                 Eigen::Matrix3f& frame) {
    frame = Eigen::Matrix3f::Identity();
    const float axis_norm = axis.norm();
    if (!std::isfinite(axis_norm) || axis_norm <= 1e-6f) return false;
    const Eigen::Vector3f x_axis = axis / axis_norm;

    Eigen::Vector3f z_axis = normal_hint - normal_hint.dot(x_axis) * x_axis;
    const float z_norm = z_axis.norm();
    if (!std::isfinite(z_norm) || z_norm <= 1e-6f) return false;
    z_axis /= z_norm;

    Eigen::Vector3f y_axis = z_axis.cross(x_axis);
    const float y_norm = y_axis.norm();
    if (!std::isfinite(y_norm) || y_norm <= 1e-6f) return false;
    y_axis /= y_norm;

    frame.col(0) = x_axis;
    frame.col(1) = y_axis;
    frame.col(2) = z_axis;
    return frame.allFinite();
}

/**
 * @brief 根据已有 LiDAR->Body 与 Board->Body 位姿推导 board +z 在 LiDAR 坐标系下的期望方向。
 * @param T_board_to_body Board 到 Body 的参考位姿。
 * @param T_lidar_to_body LiDAR 到 Body 的已求位姿。
 * @param expected_normal 输出：LiDAR 坐标系下的 board +z 方向。
 * @return true 表示可得到可靠期望法向。
 */
bool resolveExpectedBoardNormalInLidar(const Eigen::Matrix4f& T_board_to_body,
                                       const Eigen::Matrix4f& T_lidar_to_body,
                                       Eigen::Vector3f& expected_normal) {
    expected_normal = Eigen::Vector3f::Zero();
    const Eigen::Matrix3f R_board_to_body = T_board_to_body.block<3, 3>(0, 0);
    const Eigen::Matrix3f R_lidar_to_body = T_lidar_to_body.block<3, 3>(0, 0);
    if (!isUsableRotation(R_board_to_body) || !isUsableRotation(R_lidar_to_body)) return false;

    expected_normal = R_lidar_to_body.transpose() * R_board_to_body * Eigen::Vector3f::UnitZ();
    const float norm = expected_normal.norm();
    if (!std::isfinite(norm) || norm <= 1e-6f) return false;
    expected_normal /= norm;
    return expected_normal.allFinite();
}

/**
 * @brief 基于两孔和板面法向估计 board->lidar 位姿。
 * @param board_hole_points 可见孔在 board 坐标系下的位置。
 * @param lidar_hole_points 可见孔在 LiDAR 坐标系下的位置。
 * @param plane_cloud 当前板 LiDAR 平面内点。
 * @param board_name 当前标定板名称，用于板 x 方向先验消除镜像歧义。
 * @param expected_normal 可选：board +z 在 LiDAR 下的期望方向。
 * @param T_board_to_lidar 输出：board 到 LiDAR 的刚体变换。
 * @param pose_source 输出：位姿来源说明。
 * @param fail_reason 输出：失败原因。
 * @return true 表示两孔位姿估计成功。
 */
bool estimateBoardToLidarFromTwoHoles(const PointCloud& board_hole_points,
                                      const PointCloud& lidar_hole_points,
                                      const PointCloud& plane_cloud,
                                      const std::string& board_name,
                                      const Eigen::Vector3f* expected_normal,
                                      Eigen::Matrix4f& T_board_to_lidar,
                                      std::string& pose_source,
                                      std::string& fail_reason) {
    T_board_to_lidar = Eigen::Matrix4f::Identity();
    pose_source.clear();
    fail_reason.clear();
    if (board_hole_points.size() != 2U || lidar_hole_points.size() != 2U) {
        fail_reason = "two_hole_input_size_mismatch";
        return false;
    }

    Eigen::Vector3f plane_normal;
    Eigen::Vector3f plane_centroid;
    if (!estimatePlaneNormalFromCloud(plane_cloud, plane_normal, plane_centroid)) {
        fail_reason = "plane_normal_unavailable";
        return false;
    }

    const Eigen::Vector3f board_axis = board_hole_points[1] - board_hole_points[0];
    const Eigen::Vector3f lidar_axis = lidar_hole_points[1] - lidar_hole_points[0];
    Eigen::Matrix3f board_frame;
    if (!buildFrameFromAxisAndNormal(board_axis, Eigen::Vector3f::UnitZ(), board_frame)) {
        fail_reason = "board_two_hole_axis_degenerate";
        return false;
    }

    struct CandidatePose {
        Eigen::Matrix4f T = Eigen::Matrix4f::Identity();  // 当前候选 board->lidar 位姿。
        Eigen::Vector3f normal = Eigen::Vector3f::Zero(); // 当前候选使用的 LiDAR 法向。
        double score = -std::numeric_limits<double>::infinity(); // 朝向先验得分。
    };

    std::array<CandidatePose, 2> candidates;
    Eigen::Vector3f board_x_direction_lidar;
    const bool has_board_x_direction = resolveBoardXDirectionInLidarFrame(board_name, board_x_direction_lidar);
    if (has_board_x_direction) board_x_direction_lidar.normalize();

    for (size_t idx = 0; idx < candidates.size(); ++idx) {
        const Eigen::Vector3f candidate_normal = (idx == 0U) ? plane_normal : -plane_normal;
        Eigen::Matrix3f lidar_frame;
        if (!buildFrameFromAxisAndNormal(lidar_axis, candidate_normal, lidar_frame)) {
            fail_reason = "lidar_two_hole_axis_degenerate";
            return false;
        }

        const Eigen::Matrix3f R_board_to_lidar = lidar_frame * board_frame.transpose();
        const Eigen::Vector3f board_mid = 0.5f * (board_hole_points[0] + board_hole_points[1]);
        const Eigen::Vector3f lidar_mid = 0.5f * (lidar_hole_points[0] + lidar_hole_points[1]);
        const Eigen::Vector3f t_board_to_lidar = lidar_mid - R_board_to_lidar * board_mid;

        candidates[idx].T.setIdentity();
        candidates[idx].T.block<3, 3>(0, 0) = R_board_to_lidar;
        candidates[idx].T.block<3, 1>(0, 3) = t_board_to_lidar;
        candidates[idx].normal = candidate_normal;

        if (expected_normal != nullptr) {
            candidates[idx].score = static_cast<double>(candidate_normal.dot(*expected_normal));
        } else if (has_board_x_direction) {
            const Eigen::Vector3f mapped_board_x = R_board_to_lidar * Eigen::Vector3f::UnitX();
            candidates[idx].score = static_cast<double>(mapped_board_x.normalized().dot(board_x_direction_lidar));
        } else {
            candidates[idx].score = (idx == 0U) ? 1.0 : 0.0;
        }
    }

    const CandidatePose& selected = (candidates[1].score > candidates[0].score) ? candidates[1] : candidates[0];
    T_board_to_lidar = selected.T;
    if (expected_normal != nullptr) {
        pose_source = "two_hole_plane_expected_normal";
    } else if (has_board_x_direction) {
        pose_source = "two_hole_plane_board_x";
    } else {
        pose_source = "two_hole_plane_view_facing";
    }
    return T_board_to_lidar.allFinite();
}

/**
 * @brief 为全局 PnP 估计单板 board->lidar 位姿。
 * @param board_hole_points 可见孔在 board 坐标系下的位置。
 * @param lidar_hole_points 可见孔在 LiDAR 坐标系下的位置。
 * @param board_plane_cloud 当前板 LiDAR 平面内点。
 * @param board_name 当前标定板名称。
 * @param expected_normal 可选：board +z 在 LiDAR 下的期望方向。
 * @param T_board_to_lidar 输出：board 到 LiDAR 的刚体变换。
 * @param board_lidar_rmse 输出：可见孔在该位姿下的 RMSE。
 * @param pose_source 输出：位姿来源说明。
 * @param fail_reason 输出：失败原因。
 * @return true 表示位姿估计成功。
 */
bool estimateBoardToLidarForGlobalPnP(const PointCloud& board_hole_points,
                                      const PointCloud& lidar_hole_points,
                                      const PointCloud& board_plane_cloud,
                                      const std::string& board_name,
                                      const Eigen::Vector3f* expected_normal,
                                      Eigen::Matrix4f& T_board_to_lidar,
                                      double& board_lidar_rmse,
                                      std::string& pose_source,
                                      std::string& fail_reason) {
    board_lidar_rmse = std::numeric_limits<double>::quiet_NaN();
    pose_source.clear();
    fail_reason.clear();
    if (board_hole_points.size() != lidar_hole_points.size()) {
        fail_reason = "hole_point_count_mismatch";
        return false;
    }
    if (board_hole_points.size() >= static_cast<size_t>(constants::kMinCentersForCalibration)) {
        if (!estimateTransformation(board_hole_points, lidar_hole_points, T_board_to_lidar)) {
            fail_reason = "board_to_lidar_estimation_failed";
            return false;
        }
        pose_source = "hole_3d3d";
    } else if (board_hole_points.size() == static_cast<size_t>(constants::kMinCentersForPoseInitialization)) {
        if (!estimateBoardToLidarFromTwoHoles(board_hole_points, lidar_hole_points, board_plane_cloud,
                                              board_name, expected_normal,
                                              T_board_to_lidar, pose_source, fail_reason)) {
            return false;
        }
    } else {
        std::ostringstream oss;
        oss << "not_enough_lidar_holes matched=" << board_hole_points.size()
            << " required=" << constants::kMinCentersForPoseInitialization;
        fail_reason = oss.str();
        return false;
    }

    board_lidar_rmse = computeRMSE(board_hole_points, lidar_hole_points, T_board_to_lidar);
    return std::isfinite(board_lidar_rmse);
}

void saveLidarCenterDiagnostics(const std::string& output_dir,
                                const std::string& lidar_name,
                                const std::vector<MatchedCenterRecord>& records,
                                const Eigen::Matrix4f& T_lidar_to_body,
                                bool enabled) {
    if (!enabled) return;
    if (records.empty()) return;

    fs::create_directories(output_dir);

    PointCloud centers_lidar;
    PointCloud centers_body_est;
    PointCloud centers_body_gt;
    centers_lidar.reserve(records.size());
    centers_body_est.reserve(records.size());
    centers_body_gt.reserve(records.size());

    const std::string csv_path = output_dir + "/centers_" + lidar_name + "_error.csv";
    std::ofstream csv(csv_path);
    if (!csv.is_open()) {
        LOG_ERROR() << "file=" << csv_path
                    << " io=center_diagnostics_csv_save status=failed reason=open_failed"
                    << " lidar=" << lidar_name;
        return;
    }

    csv << "lidar_name,board_name,hole_id,"
           "lidar_x,lidar_y,lidar_z,"
           "body_est_x,body_est_y,body_est_z,"
           "body_gt_x,body_gt_y,body_gt_z,"
           "dx,dy,dz,error_m\n";
    csv << std::fixed << std::setprecision(6);

    for (const auto& rec : records) {
        const Eigen::Vector3f p_lidar = rec.lidar;
        const Eigen::Vector4f p_lidar_h(p_lidar.x(), p_lidar.y(), p_lidar.z(), 1.0f);
        const Eigen::Vector3f p_body_est = (T_lidar_to_body * p_lidar_h).head<3>();
        const Eigen::Vector3f p_body_gt = rec.body;
        const Eigen::Vector3f delta = p_body_est - p_body_gt;
        const float error = delta.norm();

        centers_lidar.emplace_back(p_lidar, 1.0f);
        centers_body_est.emplace_back(p_body_est, 1.0f);
        centers_body_gt.emplace_back(p_body_gt, 1.0f);

        csv << lidar_name << ","
            << rec.board_name << ","
            << rec.hole_id << ","
            << p_lidar.x() << "," << p_lidar.y() << "," << p_lidar.z() << ","
            << p_body_est.x() << "," << p_body_est.y() << "," << p_body_est.z() << ","
            << p_body_gt.x() << "," << p_body_gt.y() << "," << p_body_gt.z() << ","
            << delta.x() << "," << delta.y() << "," << delta.z() << ","
            << error << "\n";
    }
    csv.close();
    LOG_DEBUG() << "file=" << csv_path
                << " io=center_diagnostics_csv_save status=ok"
                << " lidar=" << lidar_name
                << " rows=" << records.size();

    savePCD(output_dir + "/centers_" + lidar_name + "_lidar.pcd", centers_lidar);
    savePCD(output_dir + "/centers_" + lidar_name + "_body_est.pcd", centers_body_est);
    savePCD(output_dir + "/centers_" + lidar_name + "_body_gt.pcd", centers_body_gt);
    LOG_DEBUG() << "lidar=" << lidar_name
                << " stage=center_diagnostics status=ok"
                << " output_dir=" << output_dir;
}

}  // namespace

CalibrationPipeline::CalibrationPipeline(const Params& params)
    : params_(params),
      out_dir_(params.output_path),
      ext_dir_(out_dir_ + "/extrinsics"),
      vis_dir_(out_dir_ + "/visualization"),
      global_dir_(out_dir_ + "/global") {}

bool CalibrationPipeline::run() {
    if (!prepareOutputDirectories()) return false;

    if (params_.calibration.hasBranch(CalibrationBranch::SENSOR_TO_BODY)) {
        runSensorToBodyBranch();
    } else {
        LOG_INFO() << "phase=sensor_to_body status=skip reason=branch_disabled";
    }

    if (params_.calibration.hasBranch(CalibrationBranch::LIDAR_TO_CAMERA)) {
        runLidarToCameraBranch();
    } else {
        LOG_INFO() << "phase=lidar_to_camera status=skip reason=branch_disabled";
    }

    if (params_.timing_mode) {
        LOG_INFO() << "phase=visual_validation status=skip reason=timing_mode";
    } else {
        projectLidarCentersToCameras();
        runFusion();
    }

    return true;
}

bool CalibrationPipeline::prepareOutputDirectories() {
    try {
        fs::create_directories(ext_dir_);
        fs::create_directories(vis_dir_);
        fs::create_directories(global_dir_);
        return true;
    } catch (const std::exception& e) {
        LOG_ERROR() << "phase=init subphase=output_dirs status=failed"
                    << " reason=" << e.what()
                    << " extrinsics_dir=" << ext_dir_
                    << " visualization_dir=" << vis_dir_
                    << " global_dir=" << global_dir_;
        return false;
    }
}

bool CalibrationPipeline::loadLidarInputCloud(const LidarConfig& ldr_cfg, PointCloud& cloud_input) {
    const std::string current_pcd_path = params_.pcd_path + "/" + ldr_cfg.name;
    cloud_input.clear();

    if (fs::is_directory(current_pcd_path)) {
        const std::vector<std::string> pcd_files =
            listFilesWithExtensionSorted(current_pcd_path, ".pcd");

        int count = 0;
        for (const auto& fpath : pcd_files) {
            PointCloud temp_cloud;
            if (loadPCD(fpath, temp_cloud)) {
                cloud_input.insert(cloud_input.end(), temp_cloud.begin(), temp_cloud.end());
                if (++count >= params_.use_pcd_num) break;
            }
        }
    } else {
        loadPCD(current_pcd_path, cloud_input);
    }

    return !cloud_input.empty();
}

std::string CalibrationPipeline::resolveCameraImagePath(const CameraConfig& cam_cfg) const {
    const std::string current_img_path = params_.image_path + "/" + cam_cfg.name;
    if (fs::is_directory(current_img_path)) {
        const std::vector<std::string> image_files =
            listFilesWithExtensionSorted(current_img_path, ".bmp");
        return image_files.empty() ? "" : image_files.front();
    }
    return current_img_path;
}

void CalibrationPipeline::runSensorToBodyBranch() {
    LOG_INFO() << "phase=sensor_to_body status=start";
    size_t lidar_ok = 0;

    const auto lidar_results = prepareLidarObservations(params_.lidars, "sensor_to_body");
    for (const auto& result : lidar_results) commitLidarObservationResult(result);

    for (const auto& ldr_cfg : params_.lidars) {
        LOG_DEBUG() << "phase=sensor_to_body subphase=lidar_to_body lidar=" << ldr_cfg.name << " status=processing";
        const auto cloud_it = all_lidar_clouds_.find(ldr_cfg.name);
        const auto centers_it = all_lidar_matched_centers_.find(ldr_cfg.name);
        const bool observation_ready =
            (cloud_it != all_lidar_clouds_.end() && !cloud_it->second.empty() &&
             centers_it != all_lidar_matched_centers_.end());
        if (observation_ready && solveLidarToBody(ldr_cfg)) {
            ++lidar_ok;
        }
    }

    size_t camera_ok = 0;
    for (const auto& cam_cfg : params_.cameras) {
        LOG_DEBUG() << "phase=sensor_to_body subphase=camera_to_body camera=" << cam_cfg.name << " status=processing";
        if (all_camera_images_.find(cam_cfg.name) == all_camera_images_.end()) {
            CameraImageResult image_result = loadCameraImage(cam_cfg);
            commitCameraImageResult(image_result);
        }
        const bool image_ready = all_camera_images_.find(cam_cfg.name) != all_camera_images_.end();
        if (image_ready && solveCameraToBody(cam_cfg)) {
            ++camera_ok;
        }
    }

    LOG_INFO() << "phase=sensor_to_body status=done"
               << " lidars_ok=" << lidar_ok << "/" << params_.lidars.size()
               << " cameras_ok=" << camera_ok << "/" << params_.cameras.size();
}

void CalibrationPipeline::runLidarToCameraBranch() {
    LOG_INFO() << "phase=lidar_to_camera status=start";

    std::vector<LidarConfig> lidars_to_prepare;
    lidars_to_prepare.reserve(params_.lidars.size());
    for (const auto& ldr_cfg : params_.lidars) {
        if (all_lidar_clouds_.find(ldr_cfg.name) == all_lidar_clouds_.end() ||
            all_lidar_matched_centers_.find(ldr_cfg.name) == all_lidar_matched_centers_.end()) {
            lidars_to_prepare.push_back(ldr_cfg);
        }
    }
    const auto lidar_results = prepareLidarObservations(lidars_to_prepare, "lidar_to_camera");
    for (const auto& result : lidar_results) {
        commitLidarObservationResult(result);
    }

    std::vector<CameraConfig> cameras_to_prepare;
    cameras_to_prepare.reserve(params_.cameras.size());
    for (const auto& cam_cfg : params_.cameras) {
        if (all_camera_observations_.find(cam_cfg.name) == all_camera_observations_.end()) {
            cameras_to_prepare.push_back(cam_cfg);
        }
    }
    const auto camera_results = runBoundedParallel(
        params_, "lidar_to_camera", "camera_observation_prep", cameras_to_prepare,
        params_.parallel.enabled && params_.parallel.camera_observations,
        [this](const CameraConfig& cam_cfg) {
            return buildCameraObservation(cam_cfg);
        });
    for (const auto& result : camera_results) {
        commitCameraObservationResult(result);
    }

    size_t pair_total = 0;
    size_t pair_ok = 0;
    struct PairTask {
        LidarConfig lidar;   // 当前配对的 LiDAR 配置。
        CameraConfig camera; // 当前配对的相机配置。
    };
    std::vector<PairTask> pair_tasks;
    pair_tasks.reserve(params_.cameras.size() * params_.lidars.size());
    for (const auto& cam_cfg : params_.cameras) {
        for (const auto& ldr_cfg : params_.lidars) {
            pair_tasks.push_back({ldr_cfg, cam_cfg});
        }
    }
    pair_total = pair_tasks.size();

    const auto pair_results = runBoundedParallel(
        params_, "lidar_to_camera", "pair_calibration", pair_tasks,
        params_.parallel.enabled && params_.parallel.lidar_camera_pairs,
        [this](const PairTask& task) {
            return computeLidarToCamera(task.lidar, task.camera);
        });
    for (const auto& result : pair_results) {
        if (!result.has_value()) continue;
        commitLidarToCameraResult(*result);
        if (result->ok) ++pair_ok;
    }

    LOG_INFO() << "phase=lidar_to_camera status=done"
               << " pair_ok=" << pair_ok << "/" << pair_total
               << " pair_not_ok=" << (pair_total - pair_ok);
}

bool CalibrationPipeline::ensureLidarObservations(const LidarConfig& ldr_cfg) {
    if (all_lidar_clouds_.find(ldr_cfg.name) != all_lidar_clouds_.end() &&
        all_lidar_matched_centers_.find(ldr_cfg.name) != all_lidar_matched_centers_.end()) {
        return !all_lidar_clouds_[ldr_cfg.name].empty();
    }

    const std::vector<LidarObservationResult> results = prepareLidarObservations({ldr_cfg}, "on_demand");
    if (results.empty()) return false;
    commitLidarObservationResult(results.front());
    return results.front().ok;
}

std::vector<CalibrationPipeline::LidarObservationResult>
CalibrationPipeline::prepareLidarObservations(const std::vector<LidarConfig>& lidar_configs,
                                              const char* phase) {
    std::vector<LidarObservationResult> results;
    results.reserve(lidar_configs.size());
    if (lidar_configs.empty()) return results;

    const auto loaded_results = runBoundedParallel(
        params_, phase, "lidar_cloud_load", lidar_configs,
        params_.parallel.enabled && params_.parallel.lidar_observations,
        [this](const LidarConfig& ldr_cfg) {
            LidarObservationResult result;
            result.lidar_name = ldr_cfg.name;
            if (!loadLidarInputCloud(ldr_cfg, result.cloud)) {
                LOG_ERROR() << "lidar=" << ldr_cfg.name
                            << " stage=observation_prep status=failed reason=no_point_cloud";
                return result;
            }
            result.ok = true;
            return result;
        });
    results = loaded_results;

    struct LidarBoardTask {
        size_t lidar_index = 0U;  // 当前任务对应的 LiDAR 结果索引。
        LidarConfig lidar;        // 当前 LiDAR 配置快照。
        std::string board_name;   // 当前标定板名称。
    };

    std::vector<LidarBoardTask> board_tasks;
    for (size_t lidar_idx = 0; lidar_idx < lidar_configs.size(); ++lidar_idx) {
        if (lidar_idx >= results.size() || !results[lidar_idx].ok || results[lidar_idx].cloud.empty()) continue;
        for (const auto& board_name : lidar_configs[lidar_idx].boards) {
            board_tasks.push_back({lidar_idx, lidar_configs[lidar_idx], board_name});
        }
    }

    const auto board_results = runBoundedParallel(
        params_, phase, "lidar_board_detection", board_tasks,
        params_.parallel.enabled && params_.parallel.lidar_observations,
        [this, &results](const LidarBoardTask& task) {
            LidarBoardObservationResult board_result =
                detectLidarBoard(task.lidar, task.board_name, results[task.lidar_index].cloud);
            board_result.lidar_index = task.lidar_index;
            return board_result;
        });

    std::vector<std::vector<BoardLidarDetection>> detections_by_lidar(results.size());
    for (const auto& board_result : board_results) {
        if (board_result.lidar_index >= results.size()) continue;
        auto& lidar_result = results[board_result.lidar_index];
        if (!board_result.plane_cloud.empty()) {
            lidar_result.board_plane_clouds[board_result.board_name] = board_result.plane_cloud;
        }
        if (board_result.ok && board_result.detection.has_value()) {
            detections_by_lidar[board_result.lidar_index].push_back(*board_result.detection);
        }
    }

    for (size_t lidar_idx = 0; lidar_idx < results.size(); ++lidar_idx) {
        if (!results[lidar_idx].ok) continue;
        finalizeLidarObservationDetections(results[lidar_idx].lidar_name,
                                           detections_by_lidar[lidar_idx],
                                           results[lidar_idx]);
    }
    return results;
}

CalibrationPipeline::LidarObservationResult
CalibrationPipeline::buildLidarObservation(const LidarConfig& ldr_cfg) {
    LidarObservationResult result;
    result.lidar_name = ldr_cfg.name;

    if (!loadLidarInputCloud(ldr_cfg, result.cloud)) {
        LOG_ERROR() << "lidar=" << ldr_cfg.name
                    << " stage=observation_prep status=failed reason=no_point_cloud";
        return result;
    }

    std::vector<BoardLidarDetection> board_detections;
    for (const auto& board_name : ldr_cfg.boards) {
        const LidarBoardObservationResult board_result = detectLidarBoard(ldr_cfg, board_name, result.cloud);
        if (!board_result.plane_cloud.empty()) {
            result.board_plane_clouds[board_result.board_name] = board_result.plane_cloud;
        }
        if (board_result.ok && board_result.detection.has_value()) {
            board_detections.push_back(*board_result.detection);
        }
    }

    finalizeLidarObservationDetections(ldr_cfg.name, board_detections, result);
    return result;
}

void CalibrationPipeline::finalizeLidarObservationDetections(
    const std::string& lidar_name,
    const std::vector<BoardLidarDetection>& board_detections,
    LidarObservationResult& result) const {
    std::vector<MatchedCenterRecord> matched_centers;
    for (const auto& det : board_detections) {
        if (!det.has_direct_hole_ids) {
            LOG_WARN() << "lidar=" << lidar_name
                       << " board=" << det.board_name
                       << " stage=hole_assignment status=failed"
                       << " reason=missing_model_guided_hole_ids";
            continue;
        }

        LOG_DEBUG() << "lidar=" << lidar_name
                    << " board=" << det.board_name
                    << " stage=hole_assignment status=ok"
                    << " reason=direct_model_guided_ids"
                    << " matched=" << det.detected_centers.size();
        for (size_t i = 0; i < det.detected_centers.size(); ++i) {
            const int hole_id = det.detected_hole_ids[i];
            const HoleConfig* hole = findHoleById(det.holes, hole_id);
            if (hole == nullptr) {
                LOG_WARN() << "lidar=" << lidar_name
                           << " board=" << det.board_name
                           << " stage=hole_assignment status=failed"
                           << " reason=hole_id_not_found"
                           << " hole_id=" << hole_id;
                continue;
            }

            MatchedCenterRecord m;
            m.board_name = det.board_name;
            m.hole_id = hole_id;
            m.lidar = det.detected_centers[i];
            m.body = hole->center_body.cast<float>();
            matched_centers.push_back(m);
        }
    }

    std::sort(matched_centers.begin(), matched_centers.end(),
              [](const MatchedCenterRecord& a, const MatchedCenterRecord& b) {
                  if (a.board_name != b.board_name) return a.board_name < b.board_name;
                  return a.hole_id < b.hole_id;
              });

    logLidarMatchedCenters(lidar_name, matched_centers);
    result.matched_centers = std::move(matched_centers);
    result.ok = true;
}

CalibrationPipeline::LidarBoardObservationResult
CalibrationPipeline::detectLidarBoard(const LidarConfig& ldr_cfg,
                                      const std::string& board_name,
                                      const PointCloud& cloud) const {
    LidarBoardObservationResult result;
    result.lidar_name = ldr_cfg.name;
    result.board_name = board_name;

    LOG_DEBUG() << "lidar=" << ldr_cfg.name
                << " board=" << board_name
                << " stage=board_detection status=processing";

    Params board_params = params_;
    board_params.lidar = ldr_cfg;
    board_params.lidar.setup_roi(board_name);
    const auto& roi = board_params.lidar.active_roi;
    LOG_DEBUG() << "lidar=" << ldr_cfg.name
                << " board=" << board_name
                << " stage=roi_setup status=ok"
                << " x=[" << roi.x_min << "," << roi.x_max << "]"
                << " y=[" << roi.y_min << "," << roi.y_max << "]"
                << " z=[" << roi.z_min << "," << roi.z_max << "]";

    if (!loadBoards({board_name}, board_params)) {
        LOG_ERROR() << "lidar=" << ldr_cfg.name
                    << " board=" << board_name
                    << " status=skip reason=invalid_board_config";
        return result;
    }
    if (!applyVisibleHoleSelection(ldr_cfg.name, board_name, board_params)) {
        LOG_ERROR() << "lidar=" << ldr_cfg.name
                    << " board=" << board_name
                    << " status=skip reason=invalid_visible_hole_selection";
        return result;
    }
    const bool has_visible_hole_selection =
        ldr_cfg.visible_hole_ids_map.find(board_name) != ldr_cfg.visible_hole_ids_map.end();

    const std::string board_vis_dir = vis_dir_ + "/" + ldr_cfg.name + "/" + board_name;
    fs::create_directories(board_vis_dir);
    board_params.output_path = board_vis_dir;

    Eigen::Matrix4f T_board_to_body = Eigen::Matrix4f::Identity();
    if (!estimateBoardToBodyFromMarkers(board_params.markers, T_board_to_body)) {
        LOG_WARN() << "lidar=" << ldr_cfg.name
                   << " board=" << board_name
                   << " status=skip reason=invalid_board_to_body_reference";
        return result;
    }

    LidarDetector detector(board_params);
    PointCloud board_lidar_centers;
    std::vector<int> board_lidar_hole_ids;
    const bool detect_ok = detector.detect(cloud, T_board_to_body,
                                           board_lidar_centers, &board_lidar_hole_ids);

    result.plane_cloud = detector.getPlaneCloud();
    if (!result.plane_cloud.empty()) {
        LOG_DEBUG() << "lidar=" << ldr_cfg.name
                    << " board=" << board_name
                    << " stage=plane_cache status=ok"
                    << " points=" << result.plane_cloud.size();
    } else {
        LOG_DEBUG() << "lidar=" << ldr_cfg.name
                    << " board=" << board_name
                    << " stage=plane_cache status=skip reason=empty_plane_cloud";
    }

    if (!detect_ok) {
        LOG_WARN() << "lidar=" << ldr_cfg.name
                   << " board=" << board_name
                   << " stage=board_detection status=failed reason=insufficient_centers";
        return result;
    }

    BoardLidarDetection det;
    det.board_name = board_name;
    det.detected_centers = board_lidar_centers;
    det.detected_hole_ids = board_lidar_hole_ids;
    det.holes = board_params.holes;
    det.min_required_holes = board_params.min_required_holes;
    det.T_board_to_body = T_board_to_body;
    det.has_direct_hole_ids =
        (board_lidar_centers.size() == board_lidar_hole_ids.size()) &&
        !board_lidar_centers.empty();
    if (!det.has_direct_hole_ids) {
        LOG_WARN() << "lidar=" << ldr_cfg.name
                   << " board=" << board_name
                   << " stage=board_detection status=failed"
                   << " reason=model_guided_hole_id_count_mismatch"
                   << " detected_centers=" << board_lidar_centers.size()
                   << " detected_hole_ids=" << board_lidar_hole_ids.size();
        return result;
    }

    LOG_DEBUG() << "lidar=" << ldr_cfg.name
                << " board=" << board_name
                << " detected_centers=" << board_lidar_centers.size()
                << " detected_hole_ids=" << board_lidar_hole_ids.size()
                << " has_direct_hole_ids=" << (det.has_direct_hole_ids ? "Y" : "N")
                << " visible_hole_selection=" << (has_visible_hole_selection ? "Y" : "N");

    result.detection = std::move(det);
    result.ok = true;
    return result;
}

void CalibrationPipeline::commitLidarObservationResult(const LidarObservationResult& result) {
    all_lidar_clouds_[result.lidar_name] = result.cloud;
    all_lidar_matched_centers_[result.lidar_name] = result.matched_centers;
    all_lidar_board_plane_clouds_[result.lidar_name] = result.board_plane_clouds;
}

bool CalibrationPipeline::solveLidarToBody(const LidarConfig& ldr_cfg) {
    const auto matched_it = all_lidar_matched_centers_.find(ldr_cfg.name);
    if (matched_it == all_lidar_matched_centers_.end()) {
        LOG_WARN() << "phase=sensor_to_body subphase=lidar_to_body lidar=" << ldr_cfg.name
                   << " status=skip reason=lidar_center_records_unavailable";
        return false;
    }

    const auto& matched_centers = matched_it->second;
    const auto lidar_observations = buildLidarObservations(ldr_cfg.name, matched_centers);
    const auto body_observations = buildBodyReferenceObservations(matched_centers);
    PointCorrespondenceSet correspondences;
    buildCorrespondences(lidar_observations, body_observations, correspondences);

    LOG_DEBUG() << "phase=sensor_to_body subphase=lidar_to_body lidar=" << ldr_cfg.name
                << " matched_pairs=" << correspondences.matched_pairs;
    if (correspondences.matched_pairs < static_cast<size_t>(constants::kMinCentersForCalibration)) {
        LOG_ERROR() << "phase=sensor_to_body subphase=lidar_to_body lidar=" << ldr_cfg.name
                    << " status=failed reason=not_enough_points"
                    << " matched=" << correspondences.matched_pairs;
        return false;
    }

    const std::string center_diag_dir = ext_dir_ + "/centers";
    fs::create_directories(center_diag_dir);

    RegistrationResult registration;
    if (!registerCorrespondences(correspondences, registration)) {
        LOG_ERROR() << "phase=sensor_to_body subphase=lidar_to_body lidar=" << ldr_cfg.name
                    << " status=failed reason=estimate_transformation";
        return false;
    }

    all_T_lidar_to_body_[ldr_cfg.name] = registration.transform;
    saveSensorToBodyResult(ext_dir_, ldr_cfg.name, registration.transform);
    saveLidarCenterDiagnostics(center_diag_dir, ldr_cfg.name, matched_centers, registration.transform,
                               !params_.timing_mode);
    LOG_SUCCESS() << "phase=sensor_to_body subphase=lidar_to_body lidar=" << ldr_cfg.name
                  << " status=ok"
                  << " matched=" << registration.matched_pairs
                  << " rmse_m=" << registration.rmse_m
                  << " output=" << ext_dir_ + "/extrinsics_" + ldr_cfg.name + "_to_body.txt";
    return true;
}

bool CalibrationPipeline::ensureCameraImageLoaded(const CameraConfig& cam_cfg) {
    if (all_camera_images_.find(cam_cfg.name) != all_camera_images_.end()) {
        return true;
    }

    CameraImageResult result = loadCameraImage(cam_cfg);
    commitCameraImageResult(result);
    return result.ok;
}

CalibrationPipeline::CameraImageResult
CalibrationPipeline::loadCameraImage(const CameraConfig& cam_cfg) {
    CameraImageResult result;
    result.camera_name = cam_cfg.name;
    result.config = cam_cfg;

    const std::string actual_image_path = resolveCameraImagePath(cam_cfg);
    if (actual_image_path.empty()) {
        LOG_ERROR() << "phase=input_prep subphase=camera_image_load camera=" << cam_cfg.name
                    << " status=failed reason=image_not_found";
        return result;
    }

    if (!result.image.load(actual_image_path)) {
        LOG_ERROR() << "phase=input_prep subphase=camera_image_load camera=" << cam_cfg.name
                    << " status=failed reason=image_load_failed"
                    << " image=" << actual_image_path;
        return result;
    }

    result.ok = true;
    return result;
}

void CalibrationPipeline::commitCameraImageResult(const CameraImageResult& result) {
    if (!result.ok) return;
    all_camera_images_[result.camera_name] = result.image;
    all_camera_configs_[result.camera_name] = result.config;
}

bool CalibrationPipeline::ensureCameraObservations(const CameraConfig& cam_cfg) {
    auto existing_it = all_camera_observations_.find(cam_cfg.name);
    if (existing_it != all_camera_observations_.end()) {
        return true;
    }

    CameraObservationResult result = buildCameraObservation(cam_cfg);
    commitCameraObservationResult(result);
    return result.ok;
}

CalibrationPipeline::CameraObservationResult
CalibrationPipeline::buildCameraObservation(const CameraConfig& cam_cfg) {
    CameraObservationResult result;
    result.camera_name = cam_cfg.name;
    result.image_result = loadCameraImage(cam_cfg);
    if (!result.image_result.ok) return result;

    const Bitmap& bmp = result.image_result.image;

    for (const auto& board_name : cam_cfg.boards) {
        Params board_params = params_;
        board_params.camera = cam_cfg;
        if (!loadBoards({board_name}, board_params)) {
            LOG_WARN() << "phase=lidar_to_camera subphase=camera_center_recovery camera=" << cam_cfg.name
                       << " board=" << board_name
                       << " status=failed reason=invalid_board_config";
            continue;
        }

        const std::string board_vis_dir = vis_dir_ + "/" + cam_cfg.name + "/" + board_name;
        fs::create_directories(board_vis_dir);
        board_params.output_path = board_vis_dir;

        ImageDetector board_detector(board_params);
        PointCloud board_camera_centers;
        std::vector<Eigen::Vector2f> board_camera_pixels;
        if (!board_detector.detectBoardCenters(bmp, board_name, board_camera_centers, &board_camera_pixels)) {
            LOG_WARN() << "phase=lidar_to_camera subphase=camera_center_recovery camera=" << cam_cfg.name
                       << " board=" << board_name
                       << " status=failed reason=pose_or_center_recovery";
            continue;
        }

        const size_t pair_count = std::min(board_camera_centers.size(),
                                           std::min(board_params.holes.size(), board_camera_pixels.size()));
        for (size_t i = 0; i < pair_count; ++i) {
            SensorCenterRecord record;
            record.board_name = board_name;
            record.hole_id = board_params.holes[i].id;
            record.point = board_camera_centers[i];
            record.pixel = board_camera_pixels[i];
            record.has_pixel = true;
            result.center_records.push_back(record);
        }
    }

    std::sort(result.center_records.begin(), result.center_records.end(),
              [](const SensorCenterRecord& a, const SensorCenterRecord& b) {
                  if (a.board_name != b.board_name) return a.board_name < b.board_name;
                  return a.hole_id < b.hole_id;
              });
    result.observations = buildCameraObservations(cam_cfg.name, result.center_records);
    result.ok = true;
    LOG_DEBUG() << "phase=lidar_to_camera subphase=camera_center_recovery camera=" << cam_cfg.name
                << " direct_center_records=" << result.center_records.size();
    return result;
}

void CalibrationPipeline::commitCameraObservationResult(const CameraObservationResult& result) {
    if (!result.image_result.ok) {
        all_camera_center_records_[result.camera_name] = {};
        all_camera_observations_[result.camera_name] = {};
        return;
    }
    commitCameraImageResult(result.image_result);
    all_camera_center_records_[result.camera_name] = result.center_records;
    all_camera_observations_[result.camera_name] = result.observations;
}

bool CalibrationPipeline::solveCameraToBody(const CameraConfig& cam_cfg) {
    if (!ensureCameraImageLoaded(cam_cfg)) return false;

    const auto img_it = all_camera_images_.find(cam_cfg.name);
    if (img_it == all_camera_images_.end()) return false;

    Params cam_params = params_;
    cam_params.camera = cam_cfg;
    if (!loadBoards(cam_cfg.boards, cam_params)) {
        LOG_ERROR() << "phase=sensor_to_body subphase=camera_to_body camera=" << cam_cfg.name
                    << " status=failed reason=invalid_board_config";
        return false;
    }

    const std::string cam_vis_dir = vis_dir_ + "/" + cam_cfg.name;
    fs::create_directories(cam_vis_dir);
    cam_params.output_path = cam_vis_dir;

    ImageDetector detector(cam_params);
    PointCloud image_centers;
    if (!detector.detect(img_it->second, image_centers)) {
        LOG_WARN() << "phase=sensor_to_body subphase=camera_to_body camera=" << cam_cfg.name
                   << " status=failed reason=feature_detection_or_pnp";
        return false;
    }

    Eigen::Matrix4f T = detector.getExtrinsics().inverse();
    all_T_cam_to_body_[cam_cfg.name] = T;
    saveSensorToBodyResult(ext_dir_, cam_cfg.name, T);
    LOG_SUCCESS() << "phase=sensor_to_body subphase=camera_to_body camera=" << cam_cfg.name
                  << " status=ok"
                  << " centers=" << image_centers.size()
                  << " output=" << ext_dir_ + "/extrinsics_" + cam_cfg.name + "_to_body.txt";
    return true;
}

bool CalibrationPipeline::solveLidarToCameraWithGlobalPnP(const LidarConfig& ldr_cfg,
                                                          const CameraConfig& cam_cfg,
                                                          const std::vector<std::string>& common_boards,
                                                          Eigen::Matrix4f& T_lidar_to_camera,
                                                          double& tag_rmse_px,
                                                          size_t& corner_count,
                                                          std::set<std::string>& used_boards,
                                                          std::string& reason) {
    T_lidar_to_camera = Eigen::Matrix4f::Identity();
    tag_rmse_px = std::numeric_limits<double>::quiet_NaN();
    corner_count = 0U;
    used_boards.clear();
    reason.clear();

    const auto img_it = all_camera_images_.find(cam_cfg.name);
    if (img_it == all_camera_images_.end() || img_it->second.empty()) {
        reason = "camera_image_unavailable";
        return false;
    }

    const auto lidar_it = all_lidar_matched_centers_.find(ldr_cfg.name);
    if (lidar_it == all_lidar_matched_centers_.end() || lidar_it->second.empty()) {
        reason = "lidar_center_records_unavailable";
        return false;
    }

    std::map<std::string, std::map<int, Eigen::Vector3f>> lidar_centers_by_board;
    const std::set<std::string> allowed_board_keys(common_boards.begin(), common_boards.end());
    for (const auto& record : lidar_it->second) {
        if (allowed_board_keys.count(record.board_name) == 0) continue;
        lidar_centers_by_board[record.board_name][record.hole_id] = record.lidar;
    }

    const Bitmap& image = img_it->second;
    Bitmap pnp_vis = image;
    std::vector<Eigen::Vector3d> object_points_lidar;
    std::vector<Eigen::Vector2d> normalized_points;
    std::vector<Eigen::Vector2f> observed_pixels;
    std::vector<std::string> observed_boards;
    std::vector<std::pair<std::string, size_t>> board_corner_counts;
    std::vector<std::pair<std::string, size_t>> board_hole_counts;
    std::vector<std::pair<std::string, std::string>> board_pose_sources;

    const auto plane_clouds_it = all_lidar_board_plane_clouds_.find(ldr_cfg.name);
    const auto lidar_body_it = all_T_lidar_to_body_.find(ldr_cfg.name);
    const Eigen::Matrix4f* T_lidar_to_body =
        (lidar_body_it != all_T_lidar_to_body_.end()) ? &lidar_body_it->second : nullptr;

    for (const auto& board_name : common_boards) {
        const auto centers_it = lidar_centers_by_board.find(board_name);
        if (centers_it == lidar_centers_by_board.end()) {
            LOG_DEBUG() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                        << " camera=" << cam_cfg.name
                        << " board=" << board_name
                        << " status=skip reason=no_lidar_board_centers";
            continue;
        }

        Params board_params = params_;
        board_params.lidar = ldr_cfg;
        board_params.camera = cam_cfg;
        if (!loadBoards({board_name}, board_params)) {
            LOG_WARN() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                       << " camera=" << cam_cfg.name
                       << " board=" << board_name
                       << " status=skip reason=invalid_board_config";
            continue;
        }
        if (!applyVisibleHoleSelection(ldr_cfg.name, board_name, board_params)) {
            LOG_WARN() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                       << " camera=" << cam_cfg.name
                       << " board=" << board_name
                       << " status=skip reason=invalid_visible_hole_selection";
            continue;
        }

        Eigen::Matrix4f T_board_to_body = Eigen::Matrix4f::Identity();
        const bool has_board_body_reference =
            hasUsableBodyMarkerGeometry(board_params.markers) &&
            estimateBoardToBodyFromMarkers(board_params.markers, T_board_to_body);
        Eigen::Vector3f expected_board_normal_lidar;
        const bool has_expected_normal =
            has_board_body_reference &&
            T_lidar_to_body != nullptr &&
            resolveExpectedBoardNormalInLidar(T_board_to_body, *T_lidar_to_body, expected_board_normal_lidar);
        const Eigen::Vector3f* expected_normal_ptr =
            has_expected_normal ? &expected_board_normal_lidar : nullptr;

        PointCloud board_hole_points;
        PointCloud lidar_hole_points;
        board_hole_points.reserve(board_params.holes.size());
        lidar_hole_points.reserve(board_params.holes.size());
        for (const auto& hole : board_params.holes) {
            const auto lidar_hole_it = centers_it->second.find(hole.id);
            if (lidar_hole_it == centers_it->second.end()) {
                continue;
            }
            board_hole_points.emplace_back(hole.center_board.cast<float>(), 1.0f);
            lidar_hole_points.emplace_back(lidar_hole_it->second, 1.0f);
        }

        PointCloud board_plane_cloud;
        if (plane_clouds_it != all_lidar_board_plane_clouds_.end()) {
            const auto board_plane_it = plane_clouds_it->second.find(board_name);
            if (board_plane_it != plane_clouds_it->second.end()) {
                board_plane_cloud = board_plane_it->second;
            }
        }

        Eigen::Matrix4f T_board_to_lidar = Eigen::Matrix4f::Identity();
        double board_lidar_rmse = std::numeric_limits<double>::quiet_NaN();
        std::string pose_source;
        std::string pose_fail_reason;
        if (!estimateBoardToLidarForGlobalPnP(board_hole_points, lidar_hole_points, board_plane_cloud,
                                              board_name, expected_normal_ptr,
                                              T_board_to_lidar, board_lidar_rmse,
                                              pose_source, pose_fail_reason)) {
            LOG_WARN() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                       << " camera=" << cam_cfg.name
                       << " board=" << board_name
                       << " status=skip reason=" << pose_fail_reason
                       << " matched_holes=" << board_hole_points.size()
                       << " plane_points=" << board_plane_cloud.size();
            continue;
        }

        ImageDetector board_detector(board_params);
        std::vector<ImageCornerObservation> board_corners;
        if (!board_detector.detectBoardTagCorners(image, board_name, board_corners)) {
            LOG_WARN() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                       << " camera=" << cam_cfg.name
                       << " board=" << board_name
                       << " status=skip reason=tag_corner_detection_failed";
            continue;
        }

        const Rgb8 board_color = colorFromKey(board_name);
        for (const auto& corner : board_corners) {
            const Eigen::Vector4f p_board(corner.corner_board.x(),
                                          corner.corner_board.y(),
                                          corner.corner_board.z(),
                                          1.0f);
            const Eigen::Vector3d p_lidar = (T_board_to_lidar * p_board).head<3>().cast<double>();
            object_points_lidar.push_back(p_lidar);
            normalized_points.push_back(corner.normalized);
            observed_pixels.push_back(corner.pixel);
            observed_boards.push_back(board_name);

            const int u_obs = static_cast<int>(std::lround(corner.pixel.x()));
            const int v_obs = static_cast<int>(std::lround(corner.pixel.y()));
            pnp_vis.drawCircle(u_obs, v_obs, 3, board_color.r, board_color.g, board_color.b);
        }

        used_boards.insert(board_name);
        board_corner_counts.emplace_back(board_name, board_corners.size());
        board_hole_counts.emplace_back(board_name, board_hole_points.size());
        board_pose_sources.emplace_back(board_name, pose_source);
        LOG_DEBUG() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                    << " camera=" << cam_cfg.name
                    << " board=" << board_name
                    << " status=ok"
                    << " pose_source=" << pose_source
                    << " matched_holes=" << board_hole_points.size()
                    << " plane_points=" << board_plane_cloud.size()
                    << " tag_corners=" << board_corners.size()
                    << " board_lidar_rmse_m=" << board_lidar_rmse;
    }

    corner_count = object_points_lidar.size();
    static constexpr size_t kMinGlobalPnPCorners = 6U;
    if (corner_count < kMinGlobalPnPCorners) {
        std::ostringstream oss;
        oss << "not_enough_tag_corners corners=" << corner_count
            << " required=" << kMinGlobalPnPCorners;
        reason = oss.str();
        return false;
    }

    if (!ImageDetector::solvePnP(object_points_lidar, normalized_points, T_lidar_to_camera)) {
        reason = "pnp_solver_failed";
        return false;
    }

    double err_sq = 0.0;
    size_t valid_reproj = 0U;
    size_t visualized = 0U;
    for (size_t i = 0; i < object_points_lidar.size(); ++i) {
        const Eigen::Vector4f p_lidar(object_points_lidar[i].x(),
                                      object_points_lidar[i].y(),
                                      object_points_lidar[i].z(),
                                      1.0f);
        const Eigen::Vector4f p_cam = T_lidar_to_camera * p_lidar;
        if (p_cam.z() <= 1e-3f) {
            continue;
        }

        const Eigen::Vector2d proj_px =
            ImageDetector::projectPoint(p_cam.head<3>().cast<double>(), cam_cfg);
        if (!std::isfinite(proj_px.x()) || !std::isfinite(proj_px.y())) {
            continue;
        }

        const Eigen::Vector2d obs_px = observed_pixels[i].cast<double>();
        const double dx = proj_px.x() - obs_px.x();
        const double dy = proj_px.y() - obs_px.y();
        err_sq += dx * dx + dy * dy;
        ++valid_reproj;

        const int u_obs = static_cast<int>(std::lround(obs_px.x()));
        const int v_obs = static_cast<int>(std::lround(obs_px.y()));
        const int u_proj = static_cast<int>(std::lround(proj_px.x()));
        const int v_proj = static_cast<int>(std::lround(proj_px.y()));
        const bool obs_in_image =
            (u_obs >= 0 && u_obs < pnp_vis.width && v_obs >= 0 && v_obs < pnp_vis.height);
        const bool proj_in_image =
            (u_proj >= 0 && u_proj < pnp_vis.width && v_proj >= 0 && v_proj < pnp_vis.height);
        const Rgb8 board_color = colorFromKey(observed_boards[i]);
        if (proj_in_image) {
            drawCross(pnp_vis, u_proj, v_proj, 5, {255, 64, 64});
            pnp_vis.drawCircle(u_proj, v_proj, 2, 255, 255, 255);
        }
        if (obs_in_image && proj_in_image) {
            pnp_vis.drawLine(u_obs, v_obs, u_proj, v_proj, board_color.r, board_color.g, board_color.b);
            ++visualized;
        }
    }

    if (valid_reproj == 0U) {
        reason = "no_valid_tag_reprojection";
        return false;
    }
    tag_rmse_px = std::sqrt(err_sq / static_cast<double>(valid_reproj));

    const std::string cam_vis_dir = vis_dir_ + "/" + cam_cfg.name;
    const std::string pnp_vis_path =
        cam_vis_dir + "/vis_lidar_global_pnp_tags_" + ldr_cfg.name + ".bmp";
    const std::string pnp_vis_output = params_.timing_mode ? "disabled" : pnp_vis_path;
    if (!params_.timing_mode) {
        fs::create_directories(cam_vis_dir);
        pnp_vis.save(pnp_vis_path);
    }

    std::vector<std::string> used_board_list(used_boards.begin(), used_boards.end());
    std::ostringstream oss;
    oss << "corners=" << corner_count
        << " boards=" << joinBoardNames(used_board_list)
        << " board_corners=" << joinBoardPointCounts(board_corner_counts)
        << " board_holes=" << joinBoardPointCounts(board_hole_counts)
        << " board_pose_sources=" << joinBoardTextValues(board_pose_sources)
        << " valid_reproj=" << valid_reproj
        << " visualized=" << visualized
        << " output=" << pnp_vis_output;
    reason = oss.str();

    LOG_SUCCESS() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                  << " camera=" << cam_cfg.name
                  << " method=lidar_anchored_global_pnp"
                  << " status=ok"
                  << " " << reason
                  << " tag_rmse_px=" << tag_rmse_px;
    return true;
}

bool CalibrationPipeline::solveLidarToCamera(const LidarConfig& ldr_cfg, const CameraConfig& cam_cfg) {
    auto result = computeLidarToCamera(ldr_cfg, cam_cfg);
    if (!result.has_value()) return false;
    commitLidarToCameraResult(*result);
    return result->ok;
}

std::optional<CalibrationPipeline::LidarCameraSolveResult>
CalibrationPipeline::computeLidarToCamera(const LidarConfig& ldr_cfg, const CameraConfig& cam_cfg) {
    LidarCameraSolveResult result;
    result.lidar_name = ldr_cfg.name;
    result.camera_name = cam_cfg.name;
    result.method = "legacy_center_3d3d";

    const auto lidar_it = all_lidar_matched_centers_.find(ldr_cfg.name);
    if (lidar_it == all_lidar_matched_centers_.end() || lidar_it->second.empty()) {
        LOG_DEBUG() << "phase=lidar_to_camera subphase=pair_calibration lidar=" << ldr_cfg.name
                    << " camera=" << cam_cfg.name
                    << " status=skip reason=no_lidar_center_records";
        return std::nullopt;
    }

    const std::vector<std::string> common_boards = collectCommonBoards(ldr_cfg, cam_cfg);
    if (common_boards.empty()) {
        LOG_DEBUG() << "phase=lidar_to_camera subphase=pair_calibration lidar=" << ldr_cfg.name
                    << " camera=" << cam_cfg.name
                    << " status=skip reason=no_common_board";
        return std::nullopt;
    }
    const std::set<std::string> allowed_board_keys(common_boards.begin(), common_boards.end());

    const auto lidar_observations = buildLidarObservations(ldr_cfg.name, lidar_it->second);
    const auto cam_it = all_camera_observations_.find(cam_cfg.name);
    if (cam_it != all_camera_observations_.end() && !cam_it->second.empty()) {
        buildCorrespondences(lidar_observations, cam_it->second, result.correspondences, &allowed_board_keys);
    } else {
        LOG_DEBUG() << "phase=lidar_to_camera subphase=pair_calibration lidar=" << ldr_cfg.name
                    << " camera=" << cam_cfg.name
                    << " status=continue reason=no_camera_center_records_for_fallback";
    }

    std::set<std::string> global_used_boards;
    std::string global_pnp_reason;
    Eigen::Matrix4f global_pnp_transform = Eigen::Matrix4f::Identity();

    const bool global_pnp_ok = solveLidarToCameraWithGlobalPnP(ldr_cfg, cam_cfg, common_boards,
                                                               global_pnp_transform,
                                                               result.global_tag_rmse_px,
                                                               result.global_tag_corners,
                                                               global_used_boards,
                                                               global_pnp_reason);
    if (global_pnp_ok) {
        result.method = "lidar_anchored_global_pnp";
        result.registration.success = true;
        result.registration.transform = global_pnp_transform;
        result.registration.matched_pairs = result.correspondences.matched_pairs;
        if (result.registration.matched_pairs == 0U) {
            result.registration.matched_pairs = result.global_tag_corners;
        }
        result.registration.used_boards = global_used_boards;

        if (!result.correspondences.pairs.empty()) {
            double center_err_sq = 0.0;
            result.registration.per_pair_errors_m.reserve(result.correspondences.pairs.size());
            for (const auto& pair : result.correspondences.pairs) {
                const Eigen::Vector4f p_lidar(pair.source_point.x(),
                                              pair.source_point.y(),
                                              pair.source_point.z(),
                                              1.0f);
                const Eigen::Vector3f p_cam = (result.registration.transform * p_lidar).head<3>();
                const double err_m = (p_cam - pair.target_point).norm();
                center_err_sq += err_m * err_m;
                result.registration.per_pair_errors_m.push_back(err_m);
            }
            result.registration.rmse_m =
                std::sqrt(center_err_sq / static_cast<double>(result.correspondences.pairs.size()));
        } else {
            result.registration.rmse_m = std::numeric_limits<double>::quiet_NaN();
        }
    } else {
        LOG_WARN() << "phase=lidar_to_camera subphase=global_pnp lidar=" << ldr_cfg.name
                   << " camera=" << cam_cfg.name
                   << " method=lidar_anchored_global_pnp"
                   << " status=failed action=fallback_to_center_3d3d"
                   << " reason=" << global_pnp_reason;

        if (result.correspondences.matched_pairs < static_cast<size_t>(constants::kMinCentersForCalibration)) {
            LOG_WARN() << "phase=lidar_to_camera subphase=pair_calibration lidar=" << ldr_cfg.name
                       << " camera=" << cam_cfg.name
                       << " status=skip reason=not_enough_pairs"
                       << " matched=" << result.correspondences.matched_pairs
                       << " missing_camera_pairs=" << result.correspondences.missing_pairs;
            return std::nullopt;
        }

        if (!registerCorrespondences(result.correspondences, result.registration)) {
            LOG_ERROR() << "phase=lidar_to_camera subphase=pair_calibration lidar=" << ldr_cfg.name
                        << " camera=" << cam_cfg.name
                        << " status=failed reason=estimate_transformation";
            return std::nullopt;
        }
    }

    const auto cam_img_it = all_camera_images_.find(cam_cfg.name);
    if (cam_img_it != all_camera_images_.end()) {
        Bitmap reproj_vis = cam_img_it->second;
        double reproj_err_sq = 0.0;

        for (const auto& pair : result.correspondences.pairs) {
            if (!pair.has_target_pixel) continue;

            const Eigen::Vector4f p_lidar(pair.source_point.x(), pair.source_point.y(), pair.source_point.z(), 1.0f);
            const Eigen::Vector4f p_cam = result.registration.transform * p_lidar;
            if (p_cam.z() <= 1e-3f) {
                ++result.reproj_behind_camera;
                continue;
            }

            const Eigen::Vector2d proj_px =
                ImageDetector::projectPoint(p_cam.head<3>().cast<double>(), cam_cfg);
            if (!std::isfinite(proj_px.x()) || !std::isfinite(proj_px.y())) continue;

            const Eigen::Vector2d recovered_px = pair.target_pixel.cast<double>();
            const double dx = proj_px.x() - recovered_px.x();
            const double dy = proj_px.y() - recovered_px.y();
            reproj_err_sq += dx * dx + dy * dy;
            ++result.reproj_pairs;

            const int u_ref = static_cast<int>(std::lround(recovered_px.x()));
            const int v_ref = static_cast<int>(std::lround(recovered_px.y()));
            const int u_proj = static_cast<int>(std::lround(proj_px.x()));
            const int v_proj = static_cast<int>(std::lround(proj_px.y()));

            const bool ref_in_image =
                (u_ref >= 0 && u_ref < reproj_vis.width && v_ref >= 0 && v_ref < reproj_vis.height);
            const bool proj_in_image =
                (u_proj >= 0 && u_proj < reproj_vis.width && v_proj >= 0 && v_proj < reproj_vis.height);

            if (ref_in_image) {
                reproj_vis.drawCircle(u_ref, v_ref, 7, 0, 255, 0);
                reproj_vis.drawCircle(u_ref, v_ref, 2, 255, 255, 255);
                drawInteger(reproj_vis, u_ref + 8, v_ref - 8, pair.key.hole_id, 4, {0, 255, 0});
            }
            if (proj_in_image) {
                drawCross(reproj_vis, u_proj, v_proj, 6, {255, 64, 64});
                reproj_vis.drawCircle(u_proj, v_proj, 3, 255, 255, 255);
                drawInteger(reproj_vis, u_proj + 8, v_proj - 8, pair.key.hole_id, 4, {255, 64, 64});
            }
            if (ref_in_image && proj_in_image) {
                reproj_vis.drawLine(u_ref, v_ref, u_proj, v_proj, 255, 220, 0);
                ++result.reproj_visualized;
            }
        }

        if (result.reproj_pairs > 0) {
            result.reproj_rmse_px = std::sqrt(reproj_err_sq / static_cast<double>(result.reproj_pairs));
            if (!params_.timing_mode) {
                const std::string cam_vis_dir = vis_dir_ + "/" + cam_cfg.name;
                fs::create_directories(cam_vis_dir);
                result.reproj_out_path =
                    cam_vis_dir + "/vis_lidar_reproj_error_" + ldr_cfg.name + "_common_boards.bmp";
                reproj_vis.save(result.reproj_out_path);
            } else {
                result.reproj_out_path = "disabled";
            }
        }
    }

    const bool report_tag_reprojection =
        (result.reproj_pairs == 0U &&
         result.method == "lidar_anchored_global_pnp" &&
         std::isfinite(result.global_tag_rmse_px));
    result.registration.reproj_rmse_px =
        report_tag_reprojection ? result.global_tag_rmse_px : result.reproj_rmse_px;
    result.registration.reproj_pairs =
        report_tag_reprojection ? result.global_tag_corners : result.reproj_pairs;
    result.reproj_basis = report_tag_reprojection ? "tag_corners" : "recovered_hole_pixels";
    result.ok = true;
    return result;
}

void CalibrationPipeline::commitLidarToCameraResult(const LidarCameraSolveResult& result) {
    if (!result.ok) return;

    all_T_lidar_to_camera_[result.lidar_name][result.camera_name] = result.registration.transform;
    saveLidarToCameraResult(ext_dir_, result.lidar_name, result.camera_name,
                            result.registration.transform, result.registration.rmse_m,
                            result.registration.matched_pairs,
                            result.registration.reproj_rmse_px, result.registration.reproj_pairs);

    std::vector<std::string> used_board_list(result.registration.used_boards.begin(),
                                             result.registration.used_boards.end());
    const std::string reproj_rmse_text =
        (result.registration.reproj_pairs > 0 ? std::to_string(result.registration.reproj_rmse_px) : std::string("na"));
    const std::string center_reproj_rmse_text =
        (result.reproj_pairs > 0 ? std::to_string(result.reproj_rmse_px) : std::string("na"));
    const std::string tag_reproj_rmse_text =
        (std::isfinite(result.global_tag_rmse_px) ? std::to_string(result.global_tag_rmse_px) : std::string("na"));
    LOG_SUCCESS() << "phase=lidar_to_camera subphase=pair_calibration lidar=" << result.lidar_name
                  << " camera=" << result.camera_name
                  << " method=" << result.method
                  << " status=ok"
                  << " boards=" << joinBoardNames(used_board_list)
                  << " matched=" << result.registration.matched_pairs
                  << " missing_camera_pairs=" << result.correspondences.missing_pairs
                  << " rmse_m=" << result.registration.rmse_m
                  << " rmse_px=" << reproj_rmse_text
                  << " reproj_pairs=" << result.registration.reproj_pairs
                  << " center_rmse_px=" << center_reproj_rmse_text
                  << " center_reproj_pairs=" << result.reproj_pairs
                  << " tag_rmse_px=" << tag_reproj_rmse_text
                  << " tag_corners=" << result.global_tag_corners
                  << " reproj_visualized=" << result.reproj_visualized
                  << " reproj_behind_camera=" << result.reproj_behind_camera
                  << " reproj_basis=" << result.reproj_basis
                  << " reproj_output=" << (result.reproj_out_path.empty() ? "na" : result.reproj_out_path)
                  << " output=" << ext_dir_ + "/extrinsics_" + result.lidar_name + "_to_"
                  << result.camera_name + ".txt";
}

void CalibrationPipeline::projectLidarCentersToCameras() {
    if (all_camera_images_.empty() || all_camera_configs_.empty()) {
        LOG_INFO() << "phase=visual_validation subphase=projection status=skip reason=camera_data_unavailable";
        return;
    }

    if (all_lidar_matched_centers_.empty()) {
        LOG_DEBUG() << "phase=visual_validation subphase=projection matched_centers=0";
    }
    if (all_lidar_board_plane_clouds_.empty()) {
        LOG_DEBUG() << "phase=visual_validation subphase=projection board_plane_clouds=0";
    }
    if (all_T_lidar_to_camera_.empty()) {
        LOG_DEBUG() << "phase=visual_validation subphase=projection lidar_to_camera=0";
    }

    // 默认 INFO 只保留每个有效 cam-lidar 组合的一条投影摘要。
    LOG_INFO() << "phase=visual_validation subphase=projection status=start";
    for (const auto& [cam_name, cam] : all_camera_configs_) {
        auto cam_img_it = all_camera_images_.find(cam_name);
        if (cam_img_it == all_camera_images_.end()) continue;

        const std::string cam_vis_dir = vis_dir_ + "/" + cam_name;
        fs::create_directories(cam_vis_dir);

        for (const auto& lidar_cfg : params_.lidars) {
            const std::vector<std::string> common_boards = collectCommonBoards(lidar_cfg, cam);
            if (common_boards.empty()) {
                LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                            << " lidar=" << lidar_cfg.name
                            << " status=skip reason=no_common_board";
                continue;
            }
            const std::unordered_set<std::string> common_board_set = buildBoardLookup(common_boards);

            LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                        << " lidar=" << lidar_cfg.name
                        << " common_boards=" << joinBoardNames(common_boards);

            const auto cam_to_body_it = all_T_cam_to_body_.find(cam_name);
            const auto lidar_to_body_it = all_T_lidar_to_body_.find(lidar_cfg.name);
            const bool has_center_transform =
                (cam_to_body_it != all_T_cam_to_body_.end()) &&
                (lidar_to_body_it != all_T_lidar_to_body_.end());
            Eigen::Matrix4f T_cb = Eigen::Matrix4f::Identity();
            Eigen::Matrix4f T_lb = Eigen::Matrix4f::Identity();
            if (has_center_transform) {
                T_cb = cam_to_body_it->second.inverse();
                T_lb = lidar_to_body_it->second;
            }

            const auto lidar_to_camera_group_it = all_T_lidar_to_camera_.find(lidar_cfg.name);
            const bool has_direct_lidar_to_camera =
                (lidar_to_camera_group_it != all_T_lidar_to_camera_.end()) &&
                (lidar_to_camera_group_it->second.find(cam_name) != lidar_to_camera_group_it->second.end());
            Eigen::Matrix4f T_lidar_to_camera = Eigen::Matrix4f::Identity();
            if (has_direct_lidar_to_camera) {
                T_lidar_to_camera = lidar_to_camera_group_it->second.at(cam_name);
            }

            bool has_center_output = false;
            bool has_cloud_output = false;
            int total_common_records = 0;
            int centers_in_front = 0;
            int centers_in_image = 0;
            size_t total_cloud_points = 0;
            int cloud_in_front = 0;
            int cloud_in_image = 0;
            std::string centers_out_path;
            std::string cloud_out_path;

            // 圆心投影：仅投影属于共同标定板的记录，避免把非共视板误叠加到图像里。
            auto center_it = all_lidar_matched_centers_.find(lidar_cfg.name);
            if (!has_center_transform) {
                LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                            << " lidar=" << lidar_cfg.name
                            << " status=skip reason=body_transform_unavailable";
            } else if (center_it != all_lidar_matched_centers_.end() && !center_it->second.empty()) {
                const auto& records = center_it->second;
                Bitmap center_vis = cam_img_it->second;
                for (const auto& rec : records) {
                    if (common_board_set.count(rec.board_name) == 0) continue;
                    ++total_common_records;

                    const Eigen::Vector4f p_lidar(rec.lidar.x(), rec.lidar.y(), rec.lidar.z(), 1.0f);
                    const Eigen::Vector4f p_body = T_lb * p_lidar;
                    const Eigen::Vector4f p_cam = T_cb * p_body;
                    if (p_cam.z() <= 1e-3f) continue;
                    ++centers_in_front;

                    const Eigen::Vector2d px = ImageDetector::projectPoint(p_cam.head<3>().cast<double>(), cam);
                    const int u = static_cast<int>(std::lround(px.x()));
                    const int v = static_cast<int>(std::lround(px.y()));
                    if (u < 0 || u >= center_vis.width || v < 0 || v >= center_vis.height) continue;

                    const Rgb8 board_color = colorFromKey(rec.board_name);
                    center_vis.drawCircle(u, v, 7, board_color.r, board_color.g, board_color.b);
                    center_vis.drawCircle(u, v, 2, 255, 255, 255);
                    drawCross(center_vis, u, v, 5, board_color);
                    center_vis.drawDigit(u + 8, v - 8, std::abs(rec.hole_id) % 10, 4,
                                         board_color.r, board_color.g, board_color.b);
                    ++centers_in_image;
                }

                centers_out_path = cam_vis_dir + "/vis_lidar_centers_" + lidar_cfg.name + "_common_boards.bmp";
                center_vis.save(centers_out_path);
                has_center_output = true;
            } else {
                LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                            << " lidar=" << lidar_cfg.name
                            << " status=skip reason=center_records_empty";
            }

            // 标定板平面点云投影：继续只投影共同标定板平面内点，但坐标链改为直接 lidar->camera。
            auto board_clouds_it = all_lidar_board_plane_clouds_.find(lidar_cfg.name);
            if (board_clouds_it == all_lidar_board_plane_clouds_.end() || board_clouds_it->second.empty()) {
                LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                            << " lidar=" << lidar_cfg.name
                            << " status=skip reason=board_plane_cloud_empty";
            } else if (!has_direct_lidar_to_camera) {
                LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                            << " lidar=" << lidar_cfg.name
                            << " status=skip reason=lidar_to_camera_unavailable";
            } else {
                const auto& board_clouds = board_clouds_it->second;

                std::vector<std::pair<std::string, size_t>> board_point_counts;
                board_point_counts.reserve(common_boards.size());
                size_t merged_point_count = 0;
                for (const auto& board_name : common_boards) {
                    auto board_it = board_clouds.find(board_name);
                    if (board_it == board_clouds.end() || board_it->second.empty()) {
                        LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                                    << " lidar=" << lidar_cfg.name
                                    << " board=" << board_name
                                    << " status=skip reason=plane_inliers_empty";
                        continue;
                    }
                    board_point_counts.emplace_back(board_name, board_it->second.size());
                    merged_point_count += board_it->second.size();
                }

                if (merged_point_count == 0) {
                    LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                                << " lidar=" << lidar_cfg.name
                                << " status=skip reason=merged_cloud_points_empty";
                } else {
                    PointCloud cloud;
                    cloud.reserve(merged_point_count);
                    for (const auto& board_name : common_boards) {
                        auto board_it = board_clouds.find(board_name);
                        if (board_it == board_clouds.end() || board_it->second.empty()) continue;
                        cloud.insert(cloud.end(), board_it->second.begin(), board_it->second.end());
                    }
                    total_cloud_points = cloud.size();

                    LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                                << " lidar=" << lidar_cfg.name
                                << " board_points=" << joinBoardPointCounts(board_point_counts)
                                << " total_points=" << cloud.size();

                    float z_min = std::numeric_limits<float>::infinity();
                    float z_max = 0.0f;
                    for (const auto& p : cloud) {
                        const Eigen::Vector4f p_lidar(p.x(), p.y(), p.z(), 1.0f);
                        const Eigen::Vector4f p_cam = T_lidar_to_camera * p_lidar;
                        if (p_cam.z() <= 1e-3f) continue;
                        ++cloud_in_front;
                        z_min = std::min(z_min, p_cam.z());
                        z_max = std::max(z_max, p_cam.z());
                    }

                    Bitmap cloud_vis = cam_img_it->second;
                    for (const auto& p : cloud) {
                        const Eigen::Vector4f p_lidar(p.x(), p.y(), p.z(), 1.0f);
                        const Eigen::Vector4f p_cam = T_lidar_to_camera * p_lidar;
                        if (p_cam.z() <= 1e-3f) continue;

                        const Eigen::Vector2d px = ImageDetector::projectPoint(p_cam.head<3>().cast<double>(), cam);
                        const int u = static_cast<int>(std::lround(px.x()));
                        const int v = static_cast<int>(std::lround(px.y()));
                        if (u < 0 || u >= cloud_vis.width || v < 0 || v >= cloud_vis.height) continue;

                        const Rgb8 point_color = depthToColor(p_cam.z(), z_min, z_max);
                        drawPoint(cloud_vis, u, v, point_color);
                        ++cloud_in_image;
                    }

                    cloud_out_path = cam_vis_dir + "/vis_lidar_cloud_" + lidar_cfg.name + "_common_boards.bmp";
                    cloud_vis.save(cloud_out_path);
                    has_cloud_output = true;
                }
            }

            if (has_center_output || has_cloud_output) {
                std::ostringstream projection_summary;
                projection_summary << "phase=visual_validation subphase=projection"
                                   << " cam=" << cam_name
                                   << " lidar=" << lidar_cfg.name
                                   << " status=ok"
                                   << " common_boards=" << common_boards.size();
                if (has_center_output) {
                    projection_summary << " center_in_front=" << centers_in_front << "/" << total_common_records
                                       << " center_in_image=" << centers_in_image << "/" << total_common_records
                                       << " centers_output=" << centers_out_path;
                }
                if (has_cloud_output) {
                    projection_summary << " cloud_in_front=" << cloud_in_front << "/" << total_cloud_points
                                       << " cloud_in_image=" << cloud_in_image << "/" << total_cloud_points
                                       << " cloud_output=" << cloud_out_path;
                }
                LOG_INFO() << projection_summary.str();
            } else {
                LOG_DEBUG() << "phase=visual_validation subphase=projection cam=" << cam_name
                            << " lidar=" << lidar_cfg.name
                            << " status=skip reason=no_visual_output";
            }
        }
    }
}

void CalibrationPipeline::runFusion() {
    LOG_INFO() << "phase=visual_validation subphase=fusion status=start";
    PointCloudRGB global_fused_cloud;
    size_t fused_lidar_count = 0;
    size_t colorized_points = 0;

    for (const auto& [l_name, cloud_input] : all_lidar_clouds_) {
        auto it_lidar = all_T_lidar_to_body_.find(l_name);
        if (it_lidar == all_T_lidar_to_body_.end()) continue;
        const Eigen::Matrix4f& T_l = it_lidar->second;
        ++fused_lidar_count;
        LOG_DEBUG() << "phase=visual_validation subphase=fusion lidar=" << l_name
                    << " input_points=" << cloud_input.size();
        for (const auto& p : cloud_input) {
            Eigen::Vector4f p_lidar(p.x(), p.y(), p.z(), 1.0f);
            Eigen::Vector4f p_body = T_l * p_lidar;

            uint8_t r = 100, g = 100, b = 100;
            bool colorized = false;
            for (const auto& [c_name, T_bc] : all_T_cam_to_body_) {
                const auto& bmp = all_camera_images_[c_name];
                const auto& cam = all_camera_configs_[c_name];

                Eigen::Matrix4f T_cb = T_bc.inverse();
                Eigen::Vector4f p_cam = T_cb * p_body;
                Eigen::Vector2d px = ImageDetector::projectPoint(p_cam.head<3>().cast<double>(), cam);

                const int ui = std::round(px.x());
                const int vi = std::round(px.y());
                if (ui >= 0 && ui < bmp.width && vi >= 0 && vi < bmp.height) {
                    const int idx = (vi * bmp.width + ui) * 3;
                    r = bmp.data[idx];
                    g = bmp.data[idx + 1];
                    b = bmp.data[idx + 2];
                    colorized = true;
                    break;
                }
            }

            if (colorized) ++colorized_points;
            global_fused_cloud.push_back({p_body.x(), p_body.y(), p_body.z(), p.intensity, r, g, b});
        }
    }

    if (!global_fused_cloud.empty()) {
        const std::string final_output = global_dir_ + "/global_fused_body.pcd";
        savePCD(final_output, global_fused_cloud);
        LOG_SUCCESS() << "phase=visual_validation subphase=fusion status=ok"
                      << " lidars=" << fused_lidar_count
                      << " fused_points=" << global_fused_cloud.size()
                      << " colorized_points=" << colorized_points
                      << " output=" << final_output;
    } else if (fused_lidar_count == 0) {
        LOG_INFO() << "phase=visual_validation subphase=fusion status=skip reason=lidar_to_body_unavailable";
    } else {
        LOG_INFO() << "phase=visual_validation subphase=fusion status=skip reason=empty_fused_cloud";
    }
}
