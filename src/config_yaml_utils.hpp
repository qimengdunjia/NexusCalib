/**
 * @file config_yaml_utils.hpp
 * @brief YAML 标量、序列、ROI、单位和文件校验辅助函数。
 * @details 仅供配置与标定板加载实现复用，不形成独立业务配置层。
 */

#ifndef CONFIG_YAML_UTILS_HPP
#define CONFIG_YAML_UTILS_HPP

#include "file_io.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>

namespace config_yaml_utils {

template <typename T>
bool tryReadScalar(const YAML::Node& node, T& out) {
    if (!node || node.IsNull()) return false;
    try {
        out = node.as<T>();
        return true;
    } catch (const YAML::Exception&) {
        return false;
    }
}

inline std::string toLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

// 兼容 [x,y,z] 与 [[x,y,z]] 两种三维点写法。
inline bool parseVector3(const YAML::Node& node, Eigen::Vector3d& out) {
    if (!node || !node.IsSequence()) return false;

    if (node.size() == 1 && node[0].IsSequence()) {
        return parseVector3(node[0], out);
    }
    if (node.size() != 3) return false;

    double x = 0.0, y = 0.0, z = 0.0;
    if (!tryReadScalar(node[0], x) || !tryReadScalar(node[1], y) || !tryReadScalar(node[2], z)) {
        return false;
    }

    out = Eigen::Vector3d(x, y, z);
    return true;
}

inline std::vector<Eigen::Vector3d> parseVector3List(const YAML::Node& node) {
    std::vector<Eigen::Vector3d> out;
    if (!node || !node.IsSequence()) return out;

    out.reserve(node.size());
    for (const auto& elem : node) {
        Eigen::Vector3d p;
        if (parseVector3(elem, p)) out.push_back(p);
    }
    return out;
}

inline void parseRoiFields(const YAML::Node& roi_node, double unit_scale, ROI& roi, bool* has_any = nullptr) {
    bool parsed = false;
    auto parse_field = [&](const char* key, double& target) {
        double value = 0.0;
        if (tryReadScalar(roi_node[key], value)) {
            target = value * unit_scale;
            parsed = true;
        }
    };

    parse_field("x_min", roi.x_min);
    parse_field("x_max", roi.x_max);
    parse_field("y_min", roi.y_min);
    parse_field("y_max", roi.y_max);
    parse_field("z_min", roi.z_min);
    parse_field("z_max", roi.z_max);

    if (has_any) *has_any = parsed;
}

inline std::vector<std::string> parseStringList(const YAML::Node& node) {
    std::vector<std::string> out;
    if (!node || !node.IsSequence()) return out;

    out.reserve(node.size());
    for (const auto& item : node) {
        std::string value;
        if (tryReadScalar(item, value) && !value.empty()) out.push_back(value);
    }
    return out;
}

inline double resolveUnitScale(const YAML::Node& main_cfg, double fallback) {
    std::string unit;
    if (tryReadScalar(main_cfg["calibration_system"]["unit"], unit)) {
        unit = toLower(unit);
        if (unit == "m" || unit == "meter" || unit == "meters") return 1.0;
        if (unit == "cm" || unit == "centimeter" || unit == "centimeters") return 0.01;
        if (unit == "mm" || unit == "millimeter" || unit == "millimeters") return 0.001;
    }
    return fallback;
}

inline bool tryLoadYamlFile(const std::string& file_path, YAML::Node& node, std::string* error = nullptr) {
    try {
        node = YAML::LoadFile(file_path);
        return true;
    } catch (const YAML::Exception& e) {
        if (error) *error = e.what();
        return false;
    }
}

inline bool requireMap(const YAML::Node& node, const std::string& file_path, const std::string& key_path) {
    if (!node || !node.IsMap()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=missing or not a map";
        return false;
    }
    return true;
}

inline bool requireSequence(const YAML::Node& node, const std::string& file_path,
                            const std::string& key_path, bool non_empty = true) {
    if (!node || !node.IsSequence()) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=missing or not a sequence";
        return false;
    }
    if (non_empty && node.size() == 0) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=empty sequence";
        return false;
    }
    return true;
}

template <typename T>
inline bool requireScalar(const YAML::Node& node, const std::string& file_path,
                          const std::string& key_path, T& out) {
    if (!tryReadScalar(node, out)) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=missing or invalid scalar";
        return false;
    }
    return true;
}

inline bool requirePositive(const std::string& file_path, const std::string& key_path, double value) {
    if (value <= 0.0) {
        LOG_ERROR() << "Config validation failed: file=" << file_path
                    << ", key=" << key_path
                    << ", reason=must be > 0, actual=" << value;
        return false;
    }
    return true;
}

}  // namespace config_yaml_utils

#endif  // CONFIG_YAML_UTILS_HPP
