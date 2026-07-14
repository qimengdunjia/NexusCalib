/**
 * @file board_loader.cpp
 * @brief 标定板 YAML 配置加载实现。
 * @details 负责解析 markers / holes，并将其组装为运行时参数。
 */

#include "file_io.hpp"
#include "config_yaml_utils.hpp"

#include <filesystem>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>

namespace {

struct BoardData {
    double marker_size = 0.0;
    double circle_radius = 0.0;
    int min_detected_markers = 0;
    std::vector<MarkerConfig> markers;
    std::vector<HoleConfig> holes;
};

std::string makeBoardCacheKey(const std::string& board_config_root,
                              const std::string& board_key,
                              double unit_scale) {
    std::ostringstream oss;
    oss.precision(std::numeric_limits<double>::max_digits10);
    oss << board_config_root << "#" << board_key << "#" << unit_scale;
    return oss.str();
}

bool splitBoardKey(const std::string& board_key, std::string& board_target, std::string& board_name) {
    const size_t sep = board_key.find('/');
    if (sep == std::string::npos || sep == 0 || sep + 1 >= board_key.size()) {
        return false;
    }
    board_target = board_key.substr(0, sep);
    board_name = board_key.substr(sep + 1);
    return true;
}

bool validateOptionalHoleCount(const YAML::Node& features,
                               const std::string& board_file_str,
                               const std::string& target_path,
                               int hole_count) {
    const YAML::Node hole_num_node = features["hole_num"];
    if (!hole_num_node || hole_num_node.IsNull()) return true;

    int configured_hole_num = 0;
    if (!config_yaml_utils::requireScalar(
            hole_num_node, board_file_str, target_path + ".features.hole_num", configured_hole_num) ||
        configured_hole_num <= 0) {
        LOG_ERROR() << "Config validation failed: file=" << board_file_str
                    << ", key=" << target_path << ".features.hole_num"
                    << ", reason=must be a positive integer when provided";
        return false;
    }

    if (configured_hole_num != hole_count) {
        LOG_ERROR() << "Config validation failed: file=" << board_file_str
                    << ", key=" << target_path << ".features.hole_num"
                    << ", reason=hole_num must match layout size, configured="
                    << configured_hole_num << ", actual_layout=" << hole_count;
        return false;
    }
    return true;
}

bool parseBoardFile(const std::string& board_key,
                    const std::string& board_config_root,
                    double unit_scale,
                    BoardData& out) {
    out = BoardData{};

    std::string board_target;
    std::string board_name;
    if (!splitBoardKey(board_key, board_target, board_name)) {
        LOG_ERROR() << "board=" << board_key
                    << " board_config=load status=failed"
                    << " reason=invalid board key, expected <target>/<board_name>";
        return false;
    }

    const std::filesystem::path board_file =
        std::filesystem::path(board_config_root) / board_target / (board_name + ".yaml");
    if (!std::filesystem::exists(board_file) || !std::filesystem::is_regular_file(board_file)) {
        LOG_ERROR() << "board=" << board_key
                    << " board_config=load status=failed"
                    << " reason=board file not found";
        return false;
    }
    const std::string board_file_str = board_file.string();

    YAML::Node board_cfg;
    std::string load_error;
    if (!config_yaml_utils::tryLoadYamlFile(board_file_str, board_cfg, &load_error)) {
        LOG_ERROR() << "file=" << board_file_str
                    << " board_config=load status=failed"
                    << " reason=" << load_error;
        return false;
    }

    const YAML::Node targets = board_cfg["targets"];
    if (!config_yaml_utils::requireSequence(targets, board_file_str, "targets")) {
        return false;
    }

    bool all_ok = true;
    for (size_t t = 0; t < targets.size(); ++t) {
        const auto& target = targets[t];
        const std::string target_path = "targets[" + std::to_string(t) + "]";

        const YAML::Node markers = target["markers"];
        if (!config_yaml_utils::requireMap(markers, board_file_str, target_path + ".markers")) {
            all_ok = false;
            continue;
        }

        double marker_size = 0.0;
        if (!config_yaml_utils::requireScalar(
                markers["marker_size"], board_file_str, target_path + ".markers.marker_size", marker_size) ||
            !config_yaml_utils::requirePositive(
                board_file_str, target_path + ".markers.marker_size", marker_size)) {
            all_ok = false;
            continue;
        }
        out.marker_size = marker_size * unit_scale;

        int min_detected = 0;
        if (!config_yaml_utils::requireScalar(
                markers["min_detected"], board_file_str, target_path + ".markers.min_detected", min_detected) ||
            min_detected <= 0) {
            LOG_ERROR() << "Config validation failed: file=" << board_file_str
                        << ", key=" << target_path << ".markers.min_detected"
                        << ", reason=must be > 0";
            all_ok = false;
            continue;
        }
        out.min_detected_markers = min_detected;

        const YAML::Node marker_layout = markers["layout"];
        if (!config_yaml_utils::requireSequence(marker_layout, board_file_str, target_path + ".markers.layout")) {
            all_ok = false;
            continue;
        }

        bool target_has_valid_marker = false;
        for (size_t m = 0; m < marker_layout.size(); ++m) {
            const auto& marker_node = marker_layout[m];
            MarkerConfig marker;
            const std::string marker_path = target_path + ".markers.layout[" + std::to_string(m) + "]";

            if (!config_yaml_utils::requireScalar(
                    marker_node["id"], board_file_str, marker_path + ".id", marker.id)) {
                all_ok = false;
                continue;
            }

            const YAML::Node corners_pose = marker_node["corners_pose"];
            if (!config_yaml_utils::requireMap(corners_pose, board_file_str, marker_path + ".corners_pose")) {
                all_ok = false;
                continue;
            }

            marker.corners_body = config_yaml_utils::parseVector3List(corners_pose["vehicle_position"]);
            marker.corners_board = config_yaml_utils::parseVector3List(corners_pose["board_position"]);

            for (auto& p : marker.corners_body) p *= unit_scale;
            for (auto& p : marker.corners_board) p *= unit_scale;

            if (marker.corners_body.size() < 4) {
                LOG_ERROR() << "Config validation failed: file=" << board_file_str
                            << ", key=" << marker_path << ".corners_pose.vehicle_position"
                            << ", reason=need at least 4 corner points";
                all_ok = false;
                continue;
            }

            if (marker.corners_board.size() < 4) {
                LOG_ERROR() << "Config validation failed: file=" << board_file_str
                            << ", key=" << marker_path << ".corners_pose.board_position"
                            << ", reason=need at least 4 corner points";
                all_ok = false;
                continue;
            }

            if (marker.corners_body.size() > 4) marker.corners_body.resize(4);
            if (marker.corners_board.size() > 4) marker.corners_board.resize(4);
            target_has_valid_marker = true;
            out.markers.push_back(std::move(marker));
        }

        const YAML::Node features = target["features"];
        if (!config_yaml_utils::requireMap(features, board_file_str, target_path + ".features")) {
            all_ok = false;
            continue;
        }

        double diameter = 0.0;
        if (!config_yaml_utils::requireScalar(
                features["diameter"], board_file_str, target_path + ".features.diameter", diameter) ||
            !config_yaml_utils::requirePositive(
                board_file_str, target_path + ".features.diameter", diameter)) {
            all_ok = false;
            continue;
        }
        out.circle_radius = diameter * 0.5 * unit_scale;

        const YAML::Node feature_layout = features["layout"];
        if (!config_yaml_utils::requireSequence(feature_layout, board_file_str, target_path + ".features.layout")) {
            all_ok = false;
            continue;
        }
        const int hole_count = static_cast<int>(feature_layout.size());
        if (hole_count < constants::kMinCentersForCalibration) {
            LOG_ERROR() << "Config validation failed: file=" << board_file_str
                        << ", key=" << target_path << ".features.layout"
                        << ", reason=need at least " << constants::kMinCentersForCalibration
                        << " holes for calibration";
            all_ok = false;
            continue;
        }
        if (!validateOptionalHoleCount(features, board_file_str, target_path, hole_count)) {
            all_ok = false;
            continue;
        }

        bool target_has_valid_hole = false;
        for (size_t h = 0; h < feature_layout.size(); ++h) {
            const auto& hole_node = feature_layout[h];
            HoleConfig hole;
            const std::string hole_path = target_path + ".features.layout[" + std::to_string(h) + "]";

            if (!config_yaml_utils::requireScalar(hole_node["id"], board_file_str, hole_path + ".id", hole.id)) {
                all_ok = false;
                continue;
            }

            const YAML::Node center_pose = hole_node["circle_center_pose"];
            if (!config_yaml_utils::requireMap(center_pose, board_file_str, hole_path + ".circle_center_pose")) {
                all_ok = false;
                continue;
            }

            Eigen::Vector3d board_center = Eigen::Vector3d::Zero();
            Eigen::Vector3d body_center = Eigen::Vector3d::Zero();
            const bool has_board = config_yaml_utils::parseVector3(center_pose["board_position"], board_center);
            const bool has_body = config_yaml_utils::parseVector3(center_pose["vehicle_position"], body_center);
            if (!has_board || !has_body) {
                LOG_ERROR() << "Config validation failed: file=" << board_file_str
                            << ", key=" << hole_path << ".circle_center_pose"
                            << ", reason=board_position and vehicle_position must both be valid [x,y,z]";
                all_ok = false;
                continue;
            }

            hole.center_board = board_center * unit_scale;
            hole.center_body = body_center * unit_scale;
            target_has_valid_hole = true;
            out.holes.push_back(hole);
        }

        if (!target_has_valid_marker || !target_has_valid_hole) {
            LOG_ERROR() << "Config validation failed: file=" << board_file_str
                        << ", key=" << target_path
                        << ", reason=target must contain valid markers and holes";
            all_ok = false;
        }
    }

    if (out.markers.empty() || out.holes.empty()) {
        LOG_ERROR() << "Config validation failed: file=" << board_file_str
                    << ", reason=no valid marker/hole data loaded.";
        return false;
    }
    return all_ok;
}

bool getCachedBoardData(const std::string& board_key,
                        const std::string& board_config_root,
                        double unit_scale,
                        BoardData& out) {
    // 进程内缓存：避免在多传感器/多板循环中重复解析同一份 YAML。
    static std::unordered_map<std::string, BoardData> board_cache;
    static std::mutex board_cache_mutex;

    const std::string key = makeBoardCacheKey(board_config_root, board_key, unit_scale);
    {
        std::lock_guard<std::mutex> lock(board_cache_mutex);
        const auto it = board_cache.find(key);
        if (it != board_cache.end()) {
            LOG_DEBUG() << "board=" << board_key
                        << " cache=hit status=ok";
            out = it->second;
            return true;
        }
    }

    BoardData parsed;
    if (!parseBoardFile(board_key, board_config_root, unit_scale, parsed)) return false;

    std::lock_guard<std::mutex> lock(board_cache_mutex);
    auto inserted = board_cache.emplace(key, std::move(parsed));
    out = inserted.first->second;
    LOG_DEBUG() << "board=" << board_key
                << " cache=miss status=ok source=file";
    return true;
}

}  // namespace

bool loadBoards(const std::vector<std::string>& board_keys,
                Params& params) {
    params.markers.clear();
    params.holes.clear();
    params.min_required_holes = 0;
    bool all_ok = true;

    for (const auto& board_key : board_keys) {
        BoardData board_data;
        if (!getCachedBoardData(board_key, params.board_config_root, params.unit_scale, board_data)) {
            all_ok = false;
            continue;
        }

        params.marker_size = board_data.marker_size;
        params.circle_radius = board_data.circle_radius;
        params.min_detected_markers = board_data.min_detected_markers;
        params.markers.insert(params.markers.end(),
                              board_data.markers.begin(), board_data.markers.end());
        params.holes.insert(params.holes.end(),
                            board_data.holes.begin(), board_data.holes.end());
    }

    // Board YAML 不再提供数量门槛；默认门槛等于当前孔集合大小，
    // LiDAR 单板流程会在 applyVisibleHoleSelection() 中按 visible_hole_ids 进一步收缩。
    params.min_required_holes = static_cast<int>(params.holes.size());

    LOG_DEBUG() << "board_config=summary status=ok"
                << " boards_loaded=" << board_keys.size()
                << " markers=" << params.markers.size()
                << " holes=" << params.holes.size()
                << " default_required_holes=" << params.min_required_holes;
    if (params.markers.empty() || params.holes.empty()) {
        LOG_ERROR() << "Config validation failed: file=(aggregated board config), key=boards, reason=no valid marker/hole data loaded";
        return false;
    }
    return all_ok;
}
