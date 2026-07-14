/**
 * @file config_loader.cpp
 * @brief 运行时主配置加载实现。
 * @details 负责解析主配置、传感器配置与标定板配置，并完成必要的合法性校验。
 */

#include "file_io.hpp"
#include "config_yaml_utils.hpp"

#include <filesystem>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

bool isAllowedLidarConfigKey(const std::string& key) {
    return key == "board" ||
           key == "plane_fit_distance_threshold" ||
           key == "Distance_filter" ||
           key == "visible_hole_ids" ||
           key == "x_min" || key == "x_max" ||
           key == "y_min" || key == "y_max" ||
           key == "z_min" || key == "z_max";
}

bool isAllowedBoardRoiKey(const std::string& key) {
    return key == "x_min" || key == "x_max" ||
           key == "y_min" || key == "y_max" ||
           key == "z_min" || key == "z_max";
}

std::string makeBoardKey(const std::string& board_target, const std::string& board_name) {
    return board_target + "/" + board_name;
}

bool loadTargetBoardLists(const YAML::Node& node,
                          const std::string& file_path,
                          const std::string& key_path,
                          const std::vector<std::string>& enabled_targets,
                          std::map<std::string, std::vector<std::string>>& boards_by_target,
                          std::vector<std::string>& board_keys,
                          const char* empty_reason) {
    boards_by_target.clear();
    board_keys.clear();

    if (!node || node.IsNull()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=missing board config";
        return false;
    }

    std::set<std::string> dedupe;
    if (node.IsSequence()) {
        const std::vector<std::string> legacy_boards = config_yaml_utils::parseStringList(node);
        if (legacy_boards.empty()) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=" << key_path
                        << ", reason=" << empty_reason;
            return false;
        }
        if (enabled_targets.size() == 1) {
            boards_by_target[enabled_targets.front()] = legacy_boards;
            for (const auto& board_name : legacy_boards) {
                const std::string board_key = makeBoardKey(enabled_targets.front(), board_name);
                if (dedupe.insert(board_key).second) board_keys.push_back(board_key);
            }
        } else {
            boards_by_target[""] = legacy_boards;
            for (const auto& board_name : legacy_boards) {
                if (dedupe.insert(board_name).second) board_keys.push_back(board_name);
            }
        }
        return true;
    }

    if (!node.IsMap()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=must be a sequence or target map";
        return false;
    }

    for (const auto& target_name : enabled_targets) {
        const YAML::Node target_boards_node = node[target_name];
        if (!target_boards_node || target_boards_node.IsNull()) continue;
        std::vector<std::string> boards = config_yaml_utils::parseStringList(target_boards_node);
        if (boards.empty()) continue;
        boards_by_target[target_name] = boards;
        for (const auto& board_name : boards) {
            const std::string board_key = makeBoardKey(target_name, board_name);
            if (dedupe.insert(board_key).second) board_keys.push_back(board_key);
        }
    }

    if (board_keys.empty()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=" << empty_reason;
        return false;
    }
    return true;
}

bool validateAllowedLidarKeys(const YAML::Node& lidar_cfg_yaml, const std::string& file_path) {
    if (!lidar_cfg_yaml || !lidar_cfg_yaml.IsMap()) return true;

    for (const auto& kv : lidar_cfg_yaml) {
        std::string key;
        if (!config_yaml_utils::requireScalar(kv.first, file_path, "<lidar_key>", key)) return false;
        // 为什么这里要做白名单校验：这次改动要求配置层只保留新语义，
        // 若继续静默忽略陌生字段，用户会误以为历史字段仍然生效。
        if (!isAllowedLidarConfigKey(key)) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=" << key
                        << ", reason=unsupported lidar config key";
            return false;
        }
    }
    return true;
}

bool validateAllowedBoardRoiKeys(const YAML::Node& board_cfg_yaml,
                                 const std::string& file_path,
                                 const std::string& board_name) {
    if (!board_cfg_yaml || !board_cfg_yaml.IsMap()) return true;

    for (const auto& kv : board_cfg_yaml) {
        std::string key;
        if (!config_yaml_utils::requireScalar(
                kv.first, file_path, "Distance_filter." + board_name + ".<key>", key)) {
            return false;
        }
        if (!isAllowedBoardRoiKey(key)) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=Distance_filter." << board_name << "." << key
                        << ", reason=unsupported board ROI key";
            return false;
        }
    }
    return true;
}

bool validateRoiRange(const ROI& roi, const std::string& file_path, const std::string& key_path) {
    if (roi.x_max <= roi.x_min || roi.y_max <= roi.y_min || roi.z_max <= roi.z_min) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=ROI max must be greater than min for x/y/z";
        return false;
    }
    return true;
}

bool parseCalibrationBranch(const std::string& branch_text,
                            const std::string& file_path,
                            const std::string& key_path,
                            CalibrationBranch& branch) {
    const std::string normalized = config_yaml_utils::toLower(branch_text);
    if (normalized == "sensor_to_body") {
        branch = CalibrationBranch::SENSOR_TO_BODY;
        return true;
    }
    if (normalized == "lidar_to_camera") {
        branch = CalibrationBranch::LIDAR_TO_CAMERA;
        return true;
    }

    LOG_ERROR() << "Config validation failed: file=" << file_path
                << ", key=" << key_path
                << ", reason=unsupported calibration branch: " << branch_text
                << " (valid: sensor_to_body, lidar_to_camera)";
    return false;
}

bool loadCalibrationConfig(const YAML::Node& vehicle_cfg,
                           const std::string& file_path,
                           CalibrationConfig& calibration_cfg,
                           int& use_image_num,
                           int& use_pcd_num) {
    calibration_cfg = CalibrationConfig();

    const YAML::Node calibration_node = vehicle_cfg["calibration"];
    if (!calibration_node || calibration_node.IsNull()) {
        return true;
    }
    if (!calibration_node.IsMap()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=calibration"
                    << ", reason=must be a map";
        return false;
    }

    const YAML::Node branches_node = calibration_node["branches"];
    if (!branches_node || branches_node.IsNull()) {
        return true;
    }
    if (!branches_node.IsSequence()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=calibration.branches"
                    << ", reason=must be a sequence";
        return false;
    }
    if (branches_node.size() == 0) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=calibration.branches"
                    << ", reason=must not be empty";
        return false;
    }

    calibration_cfg.branches.clear();
    std::set<CalibrationBranch> unique_branches;
    for (size_t idx = 0; idx < branches_node.size(); ++idx) {
        std::string branch_text;
        const std::string key_path = "calibration.branches[" + std::to_string(idx) + "]";
        if (!config_yaml_utils::requireScalar(branches_node[idx], file_path, key_path, branch_text)) {
            return false;
        }

        CalibrationBranch branch = CalibrationBranch::SENSOR_TO_BODY;
        if (!parseCalibrationBranch(branch_text, file_path, key_path, branch)) {
            return false;
        }
        if (!unique_branches.insert(branch).second) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=" << key_path
                        << ", reason=duplicate calibration branch: " << branch_text;
            return false;
        }
        calibration_cfg.branches.push_back(branch);
    }

    std::sort(calibration_cfg.branches.begin(), calibration_cfg.branches.end(),
              [](CalibrationBranch lhs, CalibrationBranch rhs) {
                  return static_cast<int>(lhs) < static_cast<int>(rhs);
              });

    if (config_yaml_utils::tryReadScalar(calibration_node["use_image_num"], use_image_num)) {
        if (use_image_num != 1) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=calibration.use_image_num"
                        << ", reason=public version currently requires value 1";
            return false;
        }
    }

    if (config_yaml_utils::tryReadScalar(calibration_node["use_pcd_num"], use_pcd_num)) {
        if (use_pcd_num <= 0) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=calibration.use_pcd_num"
                        << ", reason=must be > 0";
            return false;
        }
    }

    const YAML::Node target_node = calibration_node["target"];
    if (!config_yaml_utils::requireSequence(target_node, file_path, "calibration.target")) {
        return false;
    }
    calibration_cfg.board_targets = config_yaml_utils::parseStringList(target_node);
    if (calibration_cfg.board_targets.empty()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=calibration.target"
                    << ", reason=must contain at least one board target";
        return false;
    }
    return true;
}

std::string joinCalibrationBranches(const CalibrationConfig& calibration_cfg) {
    std::ostringstream oss;
    for (size_t i = 0; i < calibration_cfg.branches.size(); ++i) {
        if (i != 0U) oss << ",";
        oss << calibrationBranchToString(calibration_cfg.branches[i]);
    }
    return oss.str();
}

std::string joinBoardTargets(const CalibrationConfig& calibration_cfg) {
    std::ostringstream oss;
    for (size_t i = 0; i < calibration_cfg.board_targets.size(); ++i) {
        if (i != 0U) oss << ",";
        oss << calibration_cfg.board_targets[i];
    }
    return oss.str();
}

/**
 * @brief 解析单块标定板的可见圆孔 id 列表。
 * @param node 当前板对应的 YAML 节点。
 * @param file_path 配置文件路径。
 * @param key_path 当前字段路径。
 * @param hole_ids 输出：按配置顺序保留的可见圆孔 id。
 * @return 解析成功返回 true。
 */
bool parseVisibleHoleIdList(const YAML::Node& node,
                            const std::string& file_path,
                            const std::string& key_path,
                            std::vector<int>& hole_ids) {
    hole_ids.clear();
    if (!config_yaml_utils::requireSequence(node, file_path, key_path)) return false;

    std::set<int> unique_ids;
    hole_ids.reserve(node.size());
    for (size_t idx = 0; idx < node.size(); ++idx) {
        int hole_id = -1;
        const std::string item_key = key_path + "[" + std::to_string(idx) + "]";
        if (!config_yaml_utils::requireScalar(node[idx], file_path, item_key, hole_id)) return false;
        if (hole_id < 0) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=" << item_key
                        << ", reason=hole id must be >= 0";
            return false;
        }
        if (!unique_ids.insert(hole_id).second) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=" << item_key
                        << ", reason=duplicate hole id: " << hole_id;
            return false;
        }
        hole_ids.push_back(hole_id);
    }

    // 多板联合标定允许单块板只贡献少量可见孔；这里仅校验 id 格式与重复性，
    // 不再用单板初始化的最小点数阻断整条配置链路。
    return true;
}

/**
 * @brief 解析 LiDAR 配置中的 visible_hole_ids 字段。
 * @param lidar_cfg_yaml LiDAR 配置 YAML。
 * @param file_path 配置文件路径。
 * @param ldr_cfg 输出 LiDAR 配置。
 * @return 解析成功返回 true。
 */
bool loadVisibleHoleIdsConfig(const YAML::Node& lidar_cfg_yaml,
                              const std::string& file_path,
                              const std::vector<std::string>& enabled_targets,
                              LidarConfig& ldr_cfg) {
    const YAML::Node visible_hole_ids = lidar_cfg_yaml["visible_hole_ids"];
    if (!visible_hole_ids || visible_hole_ids.IsNull()) return true;
    if (!visible_hole_ids.IsMap()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=visible_hole_ids"
                    << ", reason=must be a map";
        return false;
    }

    bool has_target_group = false;
    for (const auto& target_name : enabled_targets) {
        const YAML::Node target_node = visible_hole_ids[target_name];
        if (target_node && !target_node.IsNull()) {
            has_target_group = true;
            break;
        }
    }
    if (!has_target_group) {
        for (const auto& kv : visible_hole_ids) {
            // 值为 map 时说明配置采用 target 分组；即使该 target 当前未启用，也不应退回 legacy board map 解析。
            if (kv.second && kv.second.IsMap()) {
                has_target_group = true;
                break;
            }
        }
    }

    if (!has_target_group) {
        for (const auto& kv : visible_hole_ids) {
            std::string board_name;
            if (!config_yaml_utils::requireScalar(kv.first, file_path, "visible_hole_ids.<board_name>", board_name) ||
                board_name.empty()) {
                return false;
            }

            std::vector<int> hole_ids;
            if (!parseVisibleHoleIdList(kv.second,
                                        file_path,
                                        "visible_hole_ids." + board_name,
                                        hole_ids)) {
                return false;
            }
            ldr_cfg.visible_hole_ids_map[board_name] = std::move(hole_ids);
        }
        return true;
    }

    for (const auto& kv : visible_hole_ids) {
        std::string configured_target;
        if (!config_yaml_utils::requireScalar(kv.first, file_path,
                                              "visible_hole_ids.<target>", configured_target)) {
            return false;
        }
        for (const auto& target_name : enabled_targets) {
            // 只拦截与已启用 target 仅大小写不同的配置，其他未启用 target 分组允许作为预留配置存在。
            if (configured_target != target_name &&
                config_yaml_utils::toLower(configured_target) == config_yaml_utils::toLower(target_name)) {
                LOG_ERROR() << "Config validation failed: file=" << file_path
                            << ", key=visible_hole_ids." << configured_target
                            << ", reason=target group case must match enabled target " << target_name;
                return false;
            }
        }
    }

    for (const auto& target_name : enabled_targets) {
        const YAML::Node target_node = visible_hole_ids[target_name];
        if (!target_node || target_node.IsNull()) continue;
        if (!target_node.IsMap()) {
            LOG_ERROR() << "Config validation failed: file=" << file_path
                        << ", key=visible_hole_ids." << target_name
                        << ", reason=must be a map";
            return false;
        }

        for (const auto& kv : target_node) {
            std::string board_name;
            if (!config_yaml_utils::requireScalar(kv.first, file_path,
                                                  "visible_hole_ids." + target_name + ".<board_name>",
                                                  board_name) ||
                board_name.empty()) {
                return false;
            }

            std::vector<int> hole_ids;
            if (!parseVisibleHoleIdList(kv.second,
                                        file_path,
                                        "visible_hole_ids." + target_name + "." + board_name,
                                        hole_ids)) {
                return false;
            }
            ldr_cfg.visible_hole_ids_map[makeBoardKey(target_name, board_name)] = std::move(hole_ids);
        }
    }
    return true;
}

bool loadCameraConfig(const std::filesystem::path& camera_file,
                      const std::string& cam_name,
                      const std::vector<std::string>& enabled_targets,
                      CameraConfig& cam_cfg) {
    const std::string file_path = camera_file.string();
    YAML::Node camera_cfg_yaml;
    std::string load_error;
    if (!config_yaml_utils::tryLoadYamlFile(file_path, camera_cfg_yaml, &load_error)) {
        LOG_ERROR() << "Failed to load camera config: " << file_path << ", reason: " << load_error;
        return false;
    }

    cam_cfg = CameraConfig();
    cam_cfg.name = cam_name;

    const YAML::Node intrinsics = camera_cfg_yaml["intrinsics"];
    if (!config_yaml_utils::requireMap(intrinsics, file_path, "intrinsics")) return false;

    std::string model;
    if (!config_yaml_utils::requireScalar(intrinsics["model"], file_path, "intrinsics.model", model)) return false;
    model = config_yaml_utils::toLower(model);
    if (model == "fisheye") {
        cam_cfg.model = CameraModel::FISHEYE;
    } else if (model == "pinhole") {
        cam_cfg.model = CameraModel::PINHOLE;
    } else {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=intrinsics.model"
                    << ", reason=unsupported model: " << model;
        return false;
    }

    const YAML::Node camera_matrix = intrinsics["camera_matrix"];
    if (!config_yaml_utils::requireMap(camera_matrix, file_path, "intrinsics.camera_matrix")) return false;
    if (!config_yaml_utils::requireScalar(camera_matrix["fx"], file_path, "intrinsics.camera_matrix.fx", cam_cfg.fx) ||
        !config_yaml_utils::requireScalar(camera_matrix["fy"], file_path, "intrinsics.camera_matrix.fy", cam_cfg.fy) ||
        !config_yaml_utils::requireScalar(camera_matrix["cx"], file_path, "intrinsics.camera_matrix.cx", cam_cfg.cx) ||
        !config_yaml_utils::requireScalar(camera_matrix["cy"], file_path, "intrinsics.camera_matrix.cy", cam_cfg.cy)) {
        return false;
    }
    if (!config_yaml_utils::requirePositive(file_path, "intrinsics.camera_matrix.fx", cam_cfg.fx) ||
        !config_yaml_utils::requirePositive(file_path, "intrinsics.camera_matrix.fy", cam_cfg.fy)) {
        return false;
    }

    const YAML::Node distort = intrinsics["distort_coeffs"];
    if (!config_yaml_utils::requireMap(distort, file_path, "intrinsics.distort_coeffs")) return false;
    if (!config_yaml_utils::requireScalar(distort["k1"], file_path, "intrinsics.distort_coeffs.k1", cam_cfg.k1) ||
        !config_yaml_utils::requireScalar(distort["k2"], file_path, "intrinsics.distort_coeffs.k2", cam_cfg.k2)) {
        return false;
    }

    if (cam_cfg.model == CameraModel::FISHEYE) {
        if (!config_yaml_utils::requireScalar(
                distort["k3"], file_path, "intrinsics.distort_coeffs.k3", cam_cfg.k3) ||
            !config_yaml_utils::requireScalar(
                distort["k4"], file_path, "intrinsics.distort_coeffs.k4", cam_cfg.k4)) {
            return false;
        }
    } else {
        if (!config_yaml_utils::requireScalar(
                distort["p1"], file_path, "intrinsics.distort_coeffs.p1", cam_cfg.p1) ||
            !config_yaml_utils::requireScalar(
                distort["p2"], file_path, "intrinsics.distort_coeffs.p2", cam_cfg.p2)) {
            return false;
        }
    }

    // 高阶参数允许省略，缺失时保持 0。
    config_yaml_utils::tryReadScalar(distort["k3"], cam_cfg.k3);
    config_yaml_utils::tryReadScalar(distort["k4"], cam_cfg.k4);
    config_yaml_utils::tryReadScalar(distort["k5"], cam_cfg.k5);
    config_yaml_utils::tryReadScalar(distort["k6"], cam_cfg.k6);
    config_yaml_utils::tryReadScalar(distort["p1"], cam_cfg.p1);
    config_yaml_utils::tryReadScalar(distort["p2"], cam_cfg.p2);

    if (!loadTargetBoardLists(camera_cfg_yaml["board"], file_path, "board",
                              enabled_targets, cam_cfg.boards_by_target, cam_cfg.boards,
                              "camera board list is empty")) {
        return false;
    }
    return true;
}

bool loadLidarConfig(const std::filesystem::path& lidar_file, const std::string& ldr_name,
                     const std::vector<std::string>& enabled_targets,
                     double unit_scale, LidarConfig& ldr_cfg) {
    const std::string file_path = lidar_file.string();
    YAML::Node lidar_cfg_yaml;
    std::string load_error;
    if (!config_yaml_utils::tryLoadYamlFile(file_path, lidar_cfg_yaml, &load_error)) {
        LOG_ERROR() << "Failed to load lidar config: " << file_path << ", reason: " << load_error;
        return false;
    }
    if (!validateAllowedLidarKeys(lidar_cfg_yaml, file_path)) return false;

    ldr_cfg = LidarConfig();
    ldr_cfg.name = ldr_name;
    if (!loadTargetBoardLists(lidar_cfg_yaml["board"], file_path, "board",
                              enabled_targets, ldr_cfg.boards_by_target, ldr_cfg.boards,
                              "lidar board list is empty")) {
        return false;
    }
    if (!loadVisibleHoleIdsConfig(lidar_cfg_yaml, file_path, enabled_targets, ldr_cfg)) return false;
    LOG_DEBUG() << "lidar_config name=" << ldr_name
                << " visible_hole_override_boards=" << ldr_cfg.visible_hole_ids_map.size();

    if (config_yaml_utils::tryReadScalar(
            lidar_cfg_yaml["plane_fit_distance_threshold"], ldr_cfg.plane_fit_distance_threshold)) {
        if (!config_yaml_utils::requirePositive(
                file_path, "plane_fit_distance_threshold", ldr_cfg.plane_fit_distance_threshold)) {
            return false;
        }
    }
    // 平面拟合阈值采用米制，直接供 RANSAC 内点判定使用；ROI 字段仍按 calibration_system.unit 缩放。
    LOG_DEBUG() << "lidar_config name=" << ldr_name
                << " plane_fit_distance_threshold_m=" << ldr_cfg.plane_fit_distance_threshold;

    bool has_default_roi = false;
    config_yaml_utils::parseRoiFields(lidar_cfg_yaml, unit_scale, ldr_cfg.default_roi, &has_default_roi);
    if (has_default_roi && !validateRoiRange(ldr_cfg.default_roi, file_path, "default_roi")) return false;

    const YAML::Node dist_filter = lidar_cfg_yaml["Distance_filter"];
    if (dist_filter && !dist_filter.IsMap()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=Distance_filter"
                    << ", reason=must be a map";
        return false;
    }

    bool has_target_group_in_roi = false;
    if (dist_filter && dist_filter.IsMap()) {
        for (const auto& target_name : enabled_targets) {
            const YAML::Node target_node = dist_filter[target_name];
            if (target_node && !target_node.IsNull()) {
                has_target_group_in_roi = true;
                break;
            }
        }
    }

    if (dist_filter && dist_filter.IsMap() && !has_target_group_in_roi) {
        for (const auto& kv : dist_filter) {
            std::string board_name;
            if (!config_yaml_utils::requireScalar(kv.first, file_path, "Distance_filter.<board_name>", board_name) ||
                board_name.empty()) {
                return false;
            }
            if (!validateAllowedBoardRoiKeys(kv.second, file_path, board_name)) return false;

            ROI roi;
            bool has_roi = false;
            config_yaml_utils::parseRoiFields(kv.second, unit_scale, roi, &has_roi);
            if (!has_roi) {
                LOG_ERROR() << "Config validation failed: file=" << file_path
                            << ", key=Distance_filter." << board_name
                            << ", reason=ROI fields are missing";
                return false;
            }
            if (!validateRoiRange(roi, file_path, "Distance_filter." + board_name)) return false;

            ldr_cfg.roi_map[board_name] = roi;
            LOG_DEBUG() << "Detected ROI block for board: " << board_name;
        }
    }

    if (dist_filter && dist_filter.IsMap() && has_target_group_in_roi) {
        for (const auto& target_name : enabled_targets) {
            const YAML::Node target_node = dist_filter[target_name];
            if (!target_node || target_node.IsNull()) continue;
            if (!target_node.IsMap()) {
                LOG_ERROR() << "Config validation failed: file=" << file_path
                            << ", key=Distance_filter." << target_name
                            << ", reason=must be a map";
                return false;
            }

            for (const auto& kv : target_node) {
                std::string board_name;
                if (!config_yaml_utils::requireScalar(kv.first, file_path,
                                                      "Distance_filter." + target_name + ".<board_name>",
                                                      board_name) ||
                    board_name.empty()) {
                    return false;
                }
                if (!validateAllowedBoardRoiKeys(kv.second, file_path, board_name)) return false;

                ROI roi;
                bool has_roi = false;
                config_yaml_utils::parseRoiFields(kv.second, unit_scale, roi, &has_roi);
                if (!has_roi) {
                    LOG_ERROR() << "Config validation failed: file=" << file_path
                                << ", key=Distance_filter." << target_name << "." << board_name
                                << ", reason=ROI fields are missing";
                    return false;
                }
                if (!validateRoiRange(roi, file_path,
                                      "Distance_filter." + target_name + "." + board_name)) {
                    return false;
                }

                const std::string board_key = makeBoardKey(target_name, board_name);
                ldr_cfg.roi_map[board_key] = roi;
                LOG_DEBUG() << "Detected ROI block for board: " << board_key;
            }
        }
    }

    if (!has_default_roi && ldr_cfg.roi_map.empty()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=Distance_filter/default_roi"
                    << ", reason=at least one ROI definition is required";
        return false;
    }

    if (!has_default_roi) {
        for (const auto& board_name : ldr_cfg.boards) {
            if (ldr_cfg.roi_map.find(board_name) == ldr_cfg.roi_map.end()) {
                LOG_ERROR() << "Config validation failed: file=" << file_path
                            << ", key=board"
                            << ", reason=board '" << board_name << "' has no ROI and no default ROI";
                return false;
            }
        }
    }
    return true;
}

bool loadParallelConfig(const YAML::Node& runtime_node, Params& params) {
    params.parallel = ParallelConfig();
    if (!runtime_node || !runtime_node.IsMap()) return true;

    const YAML::Node parallel_node = runtime_node["parallel"];
    if (!parallel_node || parallel_node.IsNull()) return true;
    if (!parallel_node.IsMap()) {
        LOG_ERROR() << "Config validation failed: key=runtime.parallel, reason=must be a map";
        return false;
    }

    config_yaml_utils::tryReadScalar(parallel_node["enabled"], params.parallel.enabled);
    config_yaml_utils::tryReadScalar(parallel_node["max_threads"], params.parallel.max_threads);
    config_yaml_utils::tryReadScalar(parallel_node["lidar_observations"], params.parallel.lidar_observations);
    config_yaml_utils::tryReadScalar(parallel_node["camera_observations"], params.parallel.camera_observations);
    config_yaml_utils::tryReadScalar(parallel_node["lidar_camera_pairs"], params.parallel.lidar_camera_pairs);

    if (params.parallel.max_threads < 0) {
        LOG_ERROR() << "Config validation failed: key=runtime.parallel.max_threads"
                    << ", reason=must be >= 0, actual=" << params.parallel.max_threads;
        return false;
    }

    return true;
}

}  // namespace

bool loadParameters(const std::string& config_file, Params& params) {
    params = Params();

    YAML::Node main_cfg;
    std::string load_error;
    if (!config_yaml_utils::tryLoadYamlFile(config_file, main_cfg, &load_error)) {
        LOG_ERROR() << "Failed to load main config: " << config_file << ", reason: " << load_error;
        return false;
    }

    params.unit_scale = config_yaml_utils::resolveUnitScale(main_cfg, params.unit_scale);

    std::string data_root;
    std::string output_root;
    if (!config_yaml_utils::requireScalar(main_cfg["data_root"], config_file, "data_root", data_root) ||
        !config_yaml_utils::requireScalar(main_cfg["output_root"], config_file, "output_root", output_root)) {
        return false;
    }
    if (data_root.empty() || output_root.empty()) {
        LOG_ERROR() << "Config validation failed: file=" << config_file
                    << ", key=data_root/output_root"
                    << ", reason=must not be empty";
        return false;
    }

    std::string vehicle_name;
    std::string batch_name;
    if (!config_yaml_utils::requireScalar(main_cfg["vehicle"], config_file, "vehicle", vehicle_name) ||
        !config_yaml_utils::requireScalar(main_cfg["batch"], config_file, "batch", batch_name)) {
        return false;
    }
    if (vehicle_name.empty() || batch_name.empty()) {
        LOG_ERROR() << "Config validation failed: file=" << config_file
                    << ", key=vehicle/batch"
                    << ", reason=must not be empty";
        return false;
    }

    const std::filesystem::path dataset_root = std::filesystem::path(data_root) / vehicle_name / batch_name;
    params.image_path = (dataset_root / "images").string();
    params.pcd_path = (dataset_root / "pcd").string();
    params.output_path = (std::filesystem::path(output_root) / vehicle_name / batch_name).string();

    const YAML::Node runtime_node = main_cfg["runtime"];
    config_yaml_utils::tryReadScalar(runtime_node["timing_mode"], params.timing_mode);
    if (!loadParallelConfig(runtime_node, params)) return false;

    const std::filesystem::path config_path(config_file);
    const std::filesystem::path config_dir =
        config_path.parent_path().empty() ? std::filesystem::path("config") : config_path.parent_path();
    params.board_config_root = (config_dir / "board").string();
    const std::filesystem::path vehicle_file = config_dir / "vehicle" / (vehicle_name + ".yaml");
    // 成功路径摘要统一收口到最终一条配置加载日志，这里只在 DEBUG 保留发现过程。
    LOG_DEBUG() << "config_vehicle name=" << vehicle_name;

    YAML::Node vehicle_cfg;
    if (!config_yaml_utils::tryLoadYamlFile(vehicle_file.string(), vehicle_cfg, &load_error)) {
        LOG_ERROR() << "Failed to load vehicle config: " << vehicle_file.string() << ", reason: " << load_error;
        return false;
    }
    const YAML::Node sensor_cfg = vehicle_cfg["sensor"];

    std::vector<std::string> lidar_list =
        config_yaml_utils::parseStringList(sensor_cfg ? sensor_cfg["lidar"] : vehicle_cfg["lidar"]);
    std::vector<std::string> camera_list =
        config_yaml_utils::parseStringList(sensor_cfg ? sensor_cfg["camera"] : vehicle_cfg["camera"]);
    if (!loadCalibrationConfig(vehicle_cfg, vehicle_file.string(), params.calibration,
                               params.use_image_num, params.use_pcd_num)) {
        return false;
    }

    if (lidar_list.empty() || camera_list.empty()) {
        LOG_ERROR() << "Config validation failed: file=" << vehicle_file.string()
                    << ", key=sensor.lidar/sensor.camera"
                    << ", reason=must contain at least one lidar and one camera";
        return false;
    }

    const std::filesystem::path camera_config_dir = config_dir / "camera" / vehicle_name;
    for (const auto& cam_name : camera_list) {
        const std::filesystem::path camera_file = camera_config_dir / (cam_name + ".yaml");
        CameraConfig cam_cfg;
        if (!loadCameraConfig(camera_file, cam_name, params.calibration.board_targets, cam_cfg)) return false;
        params.cameras.push_back(std::move(cam_cfg));
    }
    LOG_DEBUG() << "config_cameras_loaded count=" << params.cameras.size();

    const std::filesystem::path lidar_config_dir = config_dir / "lidar" / vehicle_name;
    for (const auto& ldr_name : lidar_list) {
        const std::filesystem::path lidar_file = lidar_config_dir / (ldr_name + ".yaml");
        LidarConfig ldr_cfg;
        if (!loadLidarConfig(lidar_file, ldr_name, params.calibration.board_targets,
                             params.unit_scale, ldr_cfg)) return false;
        params.lidars.push_back(std::move(ldr_cfg));
    }
    LOG_DEBUG() << "config_lidars_loaded count=" << params.lidars.size();

    if (params.cameras.empty() || params.lidars.empty()) {
        LOG_ERROR() << "No valid sensor config loaded.";
        return false;
    }

    params.lidar = params.lidars.front();
    params.camera = params.cameras.front();
    if (!loadBoards(params.camera.boards, params)) {
        LOG_ERROR() << "Config validation failed: camera default board set is invalid.";
        return false;
    }

    LOG_INFO() << "phase=init subphase=config status=ok"
               << " vehicle=" << vehicle_name
               << " batch=" << batch_name
               << " cameras=" << params.cameras.size()
               << " lidars=" << params.lidars.size()
               << " branches=" << joinCalibrationBranches(params.calibration)
               << " board_targets=" << joinBoardTargets(params.calibration)
               << " unit_scale=" << params.unit_scale
               << " use_image_num=" << params.use_image_num
               << " use_pcd_num=" << params.use_pcd_num
               << " timing_mode=" << (params.timing_mode ? "true" : "false")
               << " parallel_enabled=" << (params.parallel.enabled ? "true" : "false")
               << " parallel_max_threads=" << params.parallel.max_threads;
    return true;
}
