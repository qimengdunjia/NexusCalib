/**
 * @file pcd_io.cpp
 * @brief PCD 与外参结果文件读写实现。
 * @details 负责点云读取、点云写出，以及标定结果文本文件的持久化。
 */

#include "file_io.hpp"

#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace {

/**
 * @brief PCD 头部字段描述。
 * @details 统一保存字段名、类型、字节偏移与 ASCII token 偏移，便于兼容扩展字段。
 */
struct PcdFieldMeta {
    std::string name;       // 字段名称，例如 x/y/z/intensity/ring/timestamp
    size_t size = 0;        // 单个元素字节数
    char type = 'F';        // PCD TYPE：F/I/U
    size_t count = 1;       // 当前字段元素个数，常见为 1
    size_t byte_offset = 0; // 当前字段在 binary 点记录中的字节偏移
    size_t token_offset = 0; // 当前字段在 ascii 行中的 token 起始偏移
};

/**
 * @brief PCD 头部解析结果。
 */
struct PcdMeta {
    std::string data_mode = "ascii";        // DATA 模式：ascii / binary
    size_t num_points = 0;                   // 点数量
    size_t point_step = 0;                   // 单点字节步长
    std::vector<PcdFieldMeta> fields;        // 所有字段元数据
    std::unordered_map<std::string, size_t> field_index; // 字段名到索引的映射
};

/**
 * @brief 将任意二进制标量读取为 double。
 * @param data 指向字段起始地址的字节指针。
 * @param type PCD TYPE 字段，支持 F/I/U。
 * @param size 标量字节数。
 * @return 读取到的数值；若类型不支持则返回 NaN。
 */
double readBinaryScalarAsDouble(const char* data, char type, size_t size) {
    switch (type) {
        case 'F':
            if (size == sizeof(float)) {
                float value = 0.0f;
                std::memcpy(&value, data, sizeof(float));
                return static_cast<double>(value);
            }
            if (size == sizeof(double)) {
                double value = 0.0;
                std::memcpy(&value, data, sizeof(double));
                return value;
            }
            break;
        case 'I':
            if (size == sizeof(int8_t)) {
                int8_t value = 0;
                std::memcpy(&value, data, sizeof(int8_t));
                return static_cast<double>(value);
            }
            if (size == sizeof(int16_t)) {
                int16_t value = 0;
                std::memcpy(&value, data, sizeof(int16_t));
                return static_cast<double>(value);
            }
            if (size == sizeof(int32_t)) {
                int32_t value = 0;
                std::memcpy(&value, data, sizeof(int32_t));
                return static_cast<double>(value);
            }
            if (size == sizeof(int64_t)) {
                int64_t value = 0;
                std::memcpy(&value, data, sizeof(int64_t));
                return static_cast<double>(value);
            }
            break;
        case 'U':
            if (size == sizeof(uint8_t)) {
                uint8_t value = 0;
                std::memcpy(&value, data, sizeof(uint8_t));
                return static_cast<double>(value);
            }
            if (size == sizeof(uint16_t)) {
                uint16_t value = 0;
                std::memcpy(&value, data, sizeof(uint16_t));
                return static_cast<double>(value);
            }
            if (size == sizeof(uint32_t)) {
                uint32_t value = 0;
                std::memcpy(&value, data, sizeof(uint32_t));
                return static_cast<double>(value);
            }
            if (size == sizeof(uint64_t)) {
                uint64_t value = 0;
                std::memcpy(&value, data, sizeof(uint64_t));
                return static_cast<double>(value);
            }
            break;
        default:
            break;
    }

    return std::numeric_limits<double>::quiet_NaN();
}

/**
 * @brief 解析 PCD 头部。
 * @param fs 已打开的输入文件流，函数返回时流位置位于 DATA 下一行/二进制块起始处。
 * @param meta 输出的头部元数据。
 * @return 解析成功返回 true，否则返回 false。
 */
bool parsePcdHeader(std::ifstream& fs, PcdMeta& meta) {
    std::vector<std::string> field_names;
    std::vector<size_t> field_sizes;
    std::vector<char> field_types;
    std::vector<size_t> field_counts;

    std::string line;
    while (std::getline(fs, line)) {
        std::stringstream ss(line);
        std::string tag;
        ss >> tag;

        if (tag.empty() || tag[0] == '#') continue;

        if (tag == "FIELDS") {
            field_names.clear();
            std::string value;
            while (ss >> value) field_names.push_back(value);
        } else if (tag == "SIZE") {
            field_sizes.clear();
            size_t value = 0;
            while (ss >> value) field_sizes.push_back(value);
        } else if (tag == "TYPE") {
            field_types.clear();
            std::string value;
            while (ss >> value) {
                field_types.push_back(value.empty() ? 'F' : value.front());
            }
        } else if (tag == "COUNT") {
            field_counts.clear();
            size_t value = 0;
            while (ss >> value) field_counts.push_back(value);
        } else if (tag == "POINTS") {
            ss >> meta.num_points;
        } else if (tag == "DATA") {
            ss >> meta.data_mode;
            break;
        }
    }

    if (field_names.empty()) {
        LOG_ERROR() << "io=pcd_load stage=header_parse status=failed reason=missing_fields";
        return false;
    }

    if (field_sizes.empty()) field_sizes.assign(field_names.size(), sizeof(float));
    if (field_types.empty()) field_types.assign(field_names.size(), 'F');
    if (field_counts.empty()) field_counts.assign(field_names.size(), 1);

    if (field_sizes.size() != field_names.size() ||
        field_types.size() != field_names.size() ||
        field_counts.size() != field_names.size()) {
        LOG_ERROR() << "io=pcd_load stage=header_parse status=failed reason=field_metadata_size_mismatch"
                    << " fields=" << field_names.size()
                    << " sizes=" << field_sizes.size()
                    << " types=" << field_types.size()
                    << " counts=" << field_counts.size();
        return false;
    }

    meta.fields.clear();
    meta.field_index.clear();
    meta.point_step = 0;
    size_t token_offset = 0;
    for (size_t idx = 0; idx < field_names.size(); ++idx) {
        PcdFieldMeta field;
        field.name = field_names[idx];
        field.size = field_sizes[idx];
        field.type = field_types[idx];
        field.count = field_counts[idx];
        field.byte_offset = meta.point_step;
        field.token_offset = token_offset;
        meta.point_step += field.size * field.count;
        token_offset += field.count;
        meta.field_index[field.name] = meta.fields.size();
        meta.fields.push_back(field);
    }

    // 关键几何字段必须存在，否则无法恢复三维点坐标。
    if (meta.field_index.count("x") == 0 ||
        meta.field_index.count("y") == 0 ||
        meta.field_index.count("z") == 0) {
        LOG_ERROR() << "io=pcd_load stage=header_parse status=failed reason=missing_xyz_fields";
        return false;
    }

    return true;
}

/**
 * @brief 按字段名查找 PCD 字段描述。
 * @param meta PCD 头部元数据。
 * @param name 字段名。
 * @return 字段描述指针；若不存在则返回 nullptr。
 */
const PcdFieldMeta* findField(const PcdMeta& meta, const std::string& name) {
    const auto it = meta.field_index.find(name);
    if (it == meta.field_index.end()) return nullptr;
    return &meta.fields[it->second];
}

// 将 RGB 打包成 PCD 的 float rgb 字段格式。
float packColor(uint8_t r, uint8_t g, uint8_t b) {
    const uint32_t rgb = (static_cast<uint32_t>(r) << 16U) |
                         (static_cast<uint32_t>(g) << 8U) |
                         static_cast<uint32_t>(b);
    float packed = 0.0f;
    static_assert(sizeof(packed) == sizeof(rgb), "PCD RGB 打包要求 float 与 uint32_t 同宽");
    std::memcpy(&packed, &rgb, sizeof(packed));
    return packed;
}

}  // namespace

bool loadPCD(const std::string& filename, PointCloud& cloud) {
    std::ifstream fs(filename, std::ios::binary); // 以二进制打开以兼容 DATA binary
    if (!fs.is_open()) {
        LOG_ERROR() << "file=" << filename
                    << " io=pcd_load status=failed reason=open_failed";
        return false;
    }

    cloud.clear();
    PcdMeta meta;
    if (!parsePcdHeader(fs, meta)) return false;

    cloud.reserve(meta.num_points);
    // 默认 INFO 由上层业务汇总，底层 I/O 成功细节下沉到 DEBUG。
    LOG_DEBUG() << "file=" << filename
                << " io=pcd_load status=processing"
                << " declared_points=" << meta.num_points
                << " data_mode=" << meta.data_mode
                << " point_step=" << meta.point_step;

    const PcdFieldMeta* x_field = findField(meta, "x");
    const PcdFieldMeta* y_field = findField(meta, "y");
    const PcdFieldMeta* z_field = findField(meta, "z");
    const PcdFieldMeta* intensity_field = findField(meta, "intensity");

    if (x_field == nullptr || y_field == nullptr || z_field == nullptr) {
        LOG_ERROR() << "file=" << filename
                    << " io=pcd_load status=failed reason=locate_xyz_fields_failed";
        return false;
    }

    if (meta.data_mode == "ascii") {
        std::string data_line;
        while (std::getline(fs, data_line)) {
            if (data_line.empty()) continue;

            std::stringstream ss(data_line);
            std::vector<std::string> tokens;
            std::string token;
            while (ss >> token) tokens.push_back(token);

            const size_t required_tokens = meta.fields.empty()
                                               ? 0
                                               : meta.fields.back().token_offset + meta.fields.back().count;
            if (tokens.size() < required_tokens) continue;

            try {
                const float x = std::stof(tokens[x_field->token_offset]);
                const float y = std::stof(tokens[y_field->token_offset]);
                const float z = std::stof(tokens[z_field->token_offset]);
                float intensity = 0.0f;
                if (intensity_field != nullptr) {
                    intensity = std::stof(tokens[intensity_field->token_offset]);
                }
                cloud.push_back(Point3D(x, y, z, intensity, intensity_field != nullptr));
            } catch (const std::exception&) {
                // 单行损坏时跳过，避免少量脏数据导致整帧读入失败。
            }
        }
    } else if (meta.data_mode == "binary") {
        if (meta.point_step == 0) {
            LOG_ERROR() << "file=" << filename
                        << " io=pcd_load status=failed reason=point_step_zero";
            return false;
        }

        std::vector<char> buffer(meta.point_step);
        for (size_t i = 0; i < meta.num_points; ++i) {
            fs.read(buffer.data(), static_cast<std::streamsize>(meta.point_step));
            if (!fs) break;

            const float x = static_cast<float>(readBinaryScalarAsDouble(
                buffer.data() + x_field->byte_offset, x_field->type, x_field->size));
            const float y = static_cast<float>(readBinaryScalarAsDouble(
                buffer.data() + y_field->byte_offset, y_field->type, y_field->size));
            const float z = static_cast<float>(readBinaryScalarAsDouble(
                buffer.data() + z_field->byte_offset, z_field->type, z_field->size));

            float intensity = 0.0f;
            if (intensity_field != nullptr) {
                intensity = static_cast<float>(readBinaryScalarAsDouble(
                    buffer.data() + intensity_field->byte_offset,
                    intensity_field->type,
                    intensity_field->size));
            }

            cloud.push_back(Point3D(x, y, z, intensity, intensity_field != nullptr));
        }
    } else {
        LOG_ERROR() << "file=" << filename
                    << " io=pcd_load status=failed reason=unsupported_data_mode"
                    << " data_mode=" << meta.data_mode;
        return false;
    }

    fs.close();
    LOG_DEBUG() << "file=" << filename
                << " io=pcd_load status=ok"
                << " loaded_points=" << cloud.size();
    return true;
}

void savePCD(const std::string& filename, const PointCloud& cloud) {
    std::ofstream ofs(filename);
    if (!ofs.is_open()) {
        LOG_ERROR() << "file=" << filename
                    << " io=pcd_save status=failed reason=open_failed";
        return;
    }

    ofs << "# .PCD v0.7 - Point Cloud Data file format\n"
        << "VERSION 0.7\n"
        << "FIELDS x y z intensity\n"
        << "SIZE 4 4 4 4\n"
        << "TYPE F F F F\n"
        << "COUNT 1 1 1 1\n"
        << "WIDTH " << cloud.size() << "\n"
        << "HEIGHT 1\n"
        << "VIEWPOINT 0 0 0 1 0 0 0\n"
        << "POINTS " << cloud.size() << "\n"
        << "DATA ascii\n";

    for (const auto& p : cloud) {
        ofs << p.x() << " " << p.y() << " " << p.z() << " " << p.intensity << "\n";
    }
    ofs.close();
    LOG_DEBUG() << "file=" << filename
                << " io=pcd_save status=ok"
                << " points=" << cloud.size();
}

void savePCD(const std::string& filename, const PointCloudRGB& cloud) {
    std::ofstream ofs(filename);
    if (!ofs.is_open()) {
        LOG_ERROR() << "file=" << filename
                    << " io=pcd_save status=failed reason=open_failed";
        return;
    }

    ofs << "# .PCD v0.7 - Point Cloud Data file format\n"
        << "VERSION 0.7\n"
        << "FIELDS x y z intensity rgb\n"
        << "SIZE 4 4 4 4 4\n"
        << "TYPE F F F F F\n"
        << "COUNT 1 1 1 1 1\n"
        << "WIDTH " << cloud.size() << "\n"
        << "HEIGHT 1\n"
        << "VIEWPOINT 0 0 0 1 0 0 0\n"
        << "POINTS " << cloud.size() << "\n"
        << "DATA ascii\n";

    for (const auto& p : cloud) {
        float packed_rgb = packColor(p.r, p.g, p.b);
        ofs << p.x << " " << p.y << " " << p.z << " " << p.intensity << " " << packed_rgb << "\n";
    }
    ofs.close();
    LOG_DEBUG() << "file=" << filename
                << " io=pcd_save status=ok"
                << " points=" << cloud.size();
}

void saveCalibrationResult(const std::string& output_dir,
                           const Eigen::Matrix4f& T,
                           const Params& params) {
    std::string path = output_dir + "/calib_" + params.lidar.name + "_" + params.camera.name + ".txt";
    std::ofstream outFile(path);
    if (!outFile.is_open()) {
        LOG_ERROR() << "file=" << path
                    << " io=calibration_result_save status=failed reason=open_failed"
                    << " lidar=" << params.lidar.name
                    << " camera=" << params.camera.name;
        return;
    }

    outFile << "# NexusCalib Calibration Result\n";
    outFile << "lidar_name: " << params.lidar.name << "\n";
    outFile << "camera_name: " << params.camera.name << "\n";
    outFile << "cam_fx: " << params.camera.fx << "\n";
    outFile << "cam_fy: " << params.camera.fy << "\n";
    outFile << "cam_cx: " << params.camera.cx << "\n";
    outFile << "cam_cy: " << params.camera.cy << "\n";
    outFile << "cam_d0: " << params.camera.k1 << "\n";
    outFile << "cam_d1: " << params.camera.k2 << "\n";
    outFile << "cam_d2: " << params.camera.p1 << "\n";
    outFile << "cam_d3: " << params.camera.p2 << "\n";
    outFile << "cam_d4: " << params.camera.k3 << "\n";
    outFile << "cam_d5: " << params.camera.k4 << "\n";
    outFile << "cam_d6: " << params.camera.k5 << "\n";
    outFile << "cam_d7: " << params.camera.k6 << "\n\n";

    outFile << "Extrinsic (LiDAR -> Camera):\n";
    outFile << "R: [\n";
    outFile << std::fixed << std::setprecision(6);
    outFile << "  " << T(0, 0) << ", " << T(0, 1) << ", " << T(0, 2) << ",\n";
    outFile << "  " << T(1, 0) << ", " << T(1, 1) << ", " << T(1, 2) << ",\n";
    outFile << "  " << T(2, 0) << ", " << T(2, 1) << ", " << T(2, 2) << "\n";
    outFile << "]\n";
    outFile << "t: [" << T(0, 3) << ", " << T(1, 3) << ", " << T(2, 3) << "]\n";

    outFile.close();
    LOG_DEBUG() << "file=" << path
                << " io=calibration_result_save status=ok"
                << " lidar=" << params.lidar.name
                << " camera=" << params.camera.name;
}

void saveSensorToBodyResult(const std::string& output_dir,
                            const std::string& sensor_name,
                            const Eigen::Matrix4f& T) {
    std::string path = output_dir + "/extrinsics_" + sensor_name + "_to_body.txt";
    std::ofstream outFile(path);
    if (!outFile.is_open()) {
        LOG_ERROR() << "file=" << path
                    << " io=extrinsic_save status=failed reason=open_failed"
                    << " sensor=" << sensor_name;
        return;
    }

    outFile << "# Sensor to Body Extrinsics: " << sensor_name << " -> Body\n";
    outFile << "T_sensor_to_body:\n";
    outFile << std::fixed << std::setprecision(6);
    for (int i = 0; i < 4; ++i) {
        outFile << "  " << T(i, 0) << ", " << T(i, 1) << ", " << T(i, 2) << ", " << T(i, 3) << "\n";
    }

    Eigen::Matrix3f R = T.block<3, 3>(0, 0);
    Eigen::Vector3f euler = R.eulerAngles(2, 1, 0) * 180.0 / M_PI;
    outFile << "\nEuler angles (ZYX, deg): [Yaw: " << euler[0]
            << ", Pitch: " << euler[1]
            << ", Roll: " << euler[2] << "]\n";
    outFile << "Translation (m): [" << T(0, 3) << ", " << T(1, 3) << ", " << T(2, 3) << "]\n";

    outFile.close();
    LOG_DEBUG() << "file=" << path
                << " io=extrinsic_save status=ok"
                << " sensor=" << sensor_name;
}

void saveLidarToCameraResult(const std::string& output_dir,
                             const std::string& lidar_name,
                             const std::string& camera_name,
                             const Eigen::Matrix4f& T,
                             double rmse_m,
                             size_t matched_pairs,
                             double rmse_px,
                             size_t reproj_pairs) {
    const std::string path = output_dir + "/extrinsics_" + lidar_name + "_to_" + camera_name + ".txt";
    std::ofstream outFile(path);
    if (!outFile.is_open()) {
        LOG_ERROR() << "file=" << path
                    << " io=lidar_to_camera_result_save status=failed reason=open_failed"
                    << " lidar=" << lidar_name
                    << " camera=" << camera_name;
        return;
    }

    outFile << "# LiDAR to Camera Extrinsics: " << lidar_name << " -> " << camera_name << "\n";
    outFile << "T_lidar_to_camera:\n";
    outFile << std::fixed << std::setprecision(6);
    for (int i = 0; i < 4; ++i) {
        outFile << "  " << T(i, 0) << ", " << T(i, 1) << ", " << T(i, 2) << ", " << T(i, 3) << "\n";
    }

    const Eigen::Matrix3f R = T.block<3, 3>(0, 0);
    const Eigen::Vector3f euler = R.eulerAngles(2, 1, 0) * 180.0 / M_PI;
    outFile << "\nEuler angles (ZYX, deg): [Yaw: " << euler[0]
            << ", Pitch: " << euler[1]
            << ", Roll: " << euler[2] << "]\n";
    outFile << "Translation (m): [" << T(0, 3) << ", " << T(1, 3) << ", " << T(2, 3) << "]\n";
    outFile << "Matched pairs: " << matched_pairs << "\n";
    outFile << "RMSE (m): " << rmse_m << "\n";
    outFile << "Reprojection pairs: " << reproj_pairs << "\n";
    if (reproj_pairs > 0 && std::isfinite(rmse_px)) {
        outFile << "Reprojection RMSE (px): " << rmse_px << "\n";
    } else {
        outFile << "Reprojection RMSE (px): na\n";
    }

    outFile.close();
    LOG_DEBUG() << "file=" << path
                << " io=lidar_to_camera_result_save status=ok"
                << " lidar=" << lidar_name
                << " camera=" << camera_name;
}
