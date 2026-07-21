/**
 * @file nexus_calib_tests.cpp
 * @brief NexusCalib 核心数学、配置、BMP/PCD、匹配及确定性文件选择测试。
 */

#include "bmp_io.hpp"
#include "calibration.hpp"
#include "file_io.hpp"
#include "lidar_algo.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

int g_failures = 0;

void expect(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "[失败] " << message << '\n';
        ++g_failures;
    }
}

void testRigidTransformAndRmse() {
    PointCloud source = {
        Point3D(0.0f, 0.0f, 0.0f),
        Point3D(1.0f, 0.0f, 0.0f),
        Point3D(0.0f, 2.0f, 0.0f),
        Point3D(0.5f, 0.5f, 1.0f),
    };
    const Eigen::Matrix3f rotation =
        Eigen::AngleAxisf(0.35f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    const Eigen::Vector3f translation(0.4f, -0.2f, 1.3f);
    PointCloud target;
    for (const auto& point : source) target.emplace_back(rotation * point + translation);

    Eigen::Matrix4f estimated = Eigen::Matrix4f::Identity();
    expect(estimateTransformation(source, target, estimated), "刚体变换应可求解");
    expect((estimated.block<3, 3>(0, 0) - rotation).norm() < 1e-4f, "旋转矩阵误差应小于 1e-4");
    expect((estimated.block<3, 1>(0, 3) - translation).norm() < 1e-4f, "平移误差应小于 1e-4");
    expect(computeRMSE(source, target, estimated) < 1e-5, "刚体变换 RMSE 应接近零");
}

void testHoleMatching() {
    PointCloud target = {
        Point3D(0.0f, 0.0f, 1.5f),
        Point3D(0.8f, 0.0f, 1.0f),
        Point3D(0.1f, 1.3f, 0.5f),
        Point3D(1.4f, 1.7f, 0.0f),
    };
    const std::vector<int> target_ids = {10, 20, 30, 40};
    const Eigen::Matrix3f rotation =
        Eigen::AngleAxisf(-0.6f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    const Eigen::Vector3f translation(-0.7f, 1.1f, 0.2f);
    PointCloud detected;
    for (const auto& point : target) detected.emplace_back(rotation * point + translation);

    PointCloud matched_source;
    PointCloud matched_target;
    std::vector<int> matched_ids;
    expect(matchDetectedCentersToPoints(detected, target, target_ids, 4, true,
                                        matched_source, matched_target, &matched_ids),
           "带稳定顺序的孔位应完成刚体几何匹配");
    expect(std::set<int>(matched_ids.begin(), matched_ids.end()) == std::set<int>(target_ids.begin(), target_ids.end()),
           "匹配结果应保留全部孔位 ID");
}

void testBmpAndPcdIo(const fs::path& temp_dir) {
    Bitmap bitmap;
    bitmap.width = 2;
    bitmap.height = 2;
    bitmap.data = {
        255, 0, 0, 0, 255, 0,
        0, 0, 255, 255, 255, 255,
    };
    const fs::path bmp_path = temp_dir / "sample.bmp";
    bitmap.save(bmp_path.string());
    Bitmap loaded_bitmap;
    expect(loaded_bitmap.load(bmp_path.string()), "BMP 应可读回");
    expect(loaded_bitmap.width == 2 && loaded_bitmap.height == 2, "BMP 尺寸应保持不变");
    expect(loaded_bitmap.data == bitmap.data, "BMP 像素应保持不变");

    const PointCloud cloud = {Point3D(1.0f, 2.0f, 3.0f, 4.0f), Point3D(-1.0f, 0.5f, 2.5f, 8.0f)};
    const fs::path pcd_path = temp_dir / "sample.pcd";
    savePCD(pcd_path.string(), cloud);
    PointCloud loaded_cloud;
    expect(loadPCD(pcd_path.string(), loaded_cloud), "PCD 应可读回");
    expect(loaded_cloud.size() == cloud.size(), "PCD 点数应保持不变");
    expect((loaded_cloud[0] - cloud[0]).norm() < 1e-6f, "PCD 坐标应保持不变");
    expect(loaded_cloud[0].has_intensity, "带 intensity 字段的 PCD 应保留强度有效性");

    const fs::path xyz_only_path = temp_dir / "xyz_only.pcd";
    std::ofstream(xyz_only_path, std::ios::trunc)
        << "# .PCD v0.7 - Point Cloud Data file format\n"
        << "VERSION 0.7\n"
        << "FIELDS x y z\n"
        << "SIZE 4 4 4\n"
        << "TYPE F F F\n"
        << "COUNT 1 1 1\n"
        << "WIDTH 1\n"
        << "HEIGHT 1\n"
        << "POINTS 1\n"
        << "DATA ascii\n"
        << "0.5 0.5 0.5\n";
    PointCloud xyz_only_cloud;
    expect(loadPCD(xyz_only_path.string(), xyz_only_cloud), "无 intensity 字段的 PCD 应可读取");
    expect(xyz_only_cloud.size() == 1U && !xyz_only_cloud[0].has_intensity,
           "无 intensity 字段的 PCD 应标记强度不可用");

    Params params;
    params.lidar.active_roi = ROI{0.0, 1.0, 0.0, 1.0, 0.0, 1.0};
    LidarDetector detector(params);
    PointCloud filter_input = xyz_only_cloud;
    filter_input.emplace_back(0.5f, 0.5f, 0.5f, 1.0f, true);
    filter_input.emplace_back(0.5f, 0.5f, 0.5f, 2.0f, true);
    PointCloud filter_output;
    detector.filterCloud(filter_input, filter_output);
    expect(filter_output.size() == 2U, "无强度点应保留，有强度点仅保留大于 1 的点");
}

void testDeterministicFileSelection(const fs::path& temp_dir) {
    const fs::path input_dir = temp_dir / "sorted_files";
    fs::create_directories(input_dir);
    std::ofstream(input_dir / "010.bmp").put('a');
    std::ofstream(input_dir / "002.bmp").put('b');
    std::ofstream(input_dir / "ignore.txt").put('c');
    const auto files = listFilesWithExtensionSorted(input_dir.string(), ".bmp");
    expect(files.size() == 2U, "只应返回 BMP 文件");
    expect(fs::path(files.front()).filename() == "002.bmp", "文件选择应按名称稳定排序");
}

void testReferenceConfigs() {
    for (const std::string name : {"vehicle_alpha.yaml", "vehicle_beta.yaml"}) {
        Params params;
        const std::string path = std::string(NEXUS_SOURCE_DIR) + "/config/reference/" + name;
        expect(loadParameters(path, params), "完整匿名参考配置应可加载: " + name);
        expect(params.use_image_num == 1, "公开配置 use_image_num 必须为 1");
        expect(!params.cameras.empty() && !params.lidars.empty(), "参考配置必须包含相机和 LiDAR");
        expect(params.calibration.board_targets.size() == 2U, "参考配置应包含两套标靶布局");
    }
}

void testSingleImageConstraint(const fs::path& temp_dir) {
    const fs::path source_config = fs::path(NEXUS_SOURCE_DIR) / "examples" / "config";
    const fs::path invalid_config = temp_dir / "invalid_use_image_num";
    fs::remove_all(invalid_config);
    fs::copy(source_config, invalid_config, fs::copy_options::recursive);

    const fs::path vehicle_path = invalid_config / "vehicle" / "VEHICLE_ALPHA.yaml";
    std::ifstream input(vehicle_path);
    std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const std::string expected = "use_image_num: 1";
    const size_t position = text.find(expected);
    expect(position != std::string::npos, "测试配置应包含 use_image_num: 1");
    if (position == std::string::npos) return;
    text.replace(position, expected.size(), "use_image_num: 2");
    std::ofstream(vehicle_path, std::ios::trunc) << text;

    Params params;
    expect(!loadParameters((invalid_config / "vehicle_alpha.yaml").string(), params),
           "公开版必须拒绝 use_image_num != 1");
}

}  // namespace

int main() {
    logging::Logger::setColorEnabled(false);
    logging::Logger::setTimestampEnabled(false);
    logging::Logger::setMinLevel(logging::Level::Error);

    const fs::path temp_dir = fs::temp_directory_path() / "nexus_calib_tests";
    fs::create_directories(temp_dir);
    testRigidTransformAndRmse();
    testHoleMatching();
    testBmpAndPcdIo(temp_dir);
    testDeterministicFileSelection(temp_dir);
    testReferenceConfigs();
    testSingleImageConstraint(temp_dir);

    if (g_failures != 0) {
        std::cerr << "测试失败数: " << g_failures << '\n';
        return 1;
    }
    std::cout << "全部 NexusCalib 单元测试通过。\n";
    return 0;
}
