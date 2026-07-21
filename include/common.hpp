/**
 * @file common.hpp
 * @brief 项目通用数据结构、常量与运行时参数定义。
 * @details 集中维护点云结构、传感器配置、标定板参数以及全局共享常量。
 */

#ifndef COMMON_HPP
#define COMMON_HPP

#include <vector>
#include <string>
#include <cmath>
#include <memory>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <limits>
#include <map>
#include <set>
#include "logger.hpp"

// 核心依赖：仅保留 Eigen
#include <Eigen/Dense>

// -------------------------------------------------------
// 1. 去 PCL 化：定义新的点云数据结构
// -------------------------------------------------------
/**
 * @brief 项目统一点结构。
 * @details 继承 Eigen::Vector3f，额外携带 intensity 及其有效性标记，
 *          便于保留原有向量运算写法并区分“强度为 0”与“原始数据无强度字段”。
 */
struct Point3D : public Eigen::Vector3f {
    float intensity = 0.0f;       // 点的反射强度；仅在 has_intensity=true 时参与强度过滤。
    bool has_intensity = false;    // 原始点是否真实携带 intensity 字段。

    Point3D() : Eigen::Vector3f(Eigen::Vector3f::Zero()), intensity(0.0f), has_intensity(false) {}
    Point3D(float x, float y, float z)
        : Eigen::Vector3f(x, y, z), intensity(0.0f), has_intensity(false) {}
    Point3D(float x, float y, float z, float i, bool intensity_available = true)
        : Eigen::Vector3f(x, y, z), intensity(i), has_intensity(intensity_available) {}
    explicit Point3D(const Eigen::Vector3f& v)
        : Eigen::Vector3f(v), intensity(0.0f), has_intensity(false) {}
    Point3D(const Eigen::Vector3f& v, float i, bool intensity_available = true)
        : Eigen::Vector3f(v), intensity(i), has_intensity(intensity_available) {}

    // 允许从 Eigen 表达式构造
    template<typename OtherDerived>
    Point3D(const Eigen::MatrixBase<OtherDerived>& other)
        : Eigen::Vector3f(other), intensity(0.0f), has_intensity(false) {}

    // 允许从 Eigen 表达式赋值
    template<typename OtherDerived>
    Point3D& operator=(const Eigen::MatrixBase<OtherDerived>& other) {
        this->Eigen::Vector3f::operator=(other);
        return *this;
    }

    // 常用数学运算返回 Point3D (可选，如果不定义则返回 Eigen 类型)
    Point3D operator+(const Point3D& other) const {
        return Point3D(Eigen::Vector3f::operator+(other), intensity + other.intensity,
                       has_intensity && other.has_intensity);
    }
    Point3D operator-(const Point3D& other) const {
        return Point3D(Eigen::Vector3f::operator-(other), intensity - other.intensity,
                       has_intensity && other.has_intensity);
    }
};

// 使用 std::vector 代表点云
using PointCloud = std::vector<Point3D>;

// 常量定义：统一使用 constexpr，避免宏带来的作用域污染和类型不安全
namespace constants {
// 刚体外参求解至少需要 3 个不共线点，这里统一抽成常量，避免各模块各写一份“3”。
inline constexpr int kMinCentersForCalibration = 3;
// 单板二维初始化与两孔平面位姿推断至少需要 2 个可见圆心；纯 3D 刚体外参求解仍由 kMinCentersForCalibration 约束。
inline constexpr int kMinCentersForPoseInitialization = 2;
inline constexpr int kTargetNumCircles = 5;
inline constexpr double kGeometryTolerance = 0.02; // 单板约束
}  // namespace constants

// -------------------------------------------------------
// 2. 参数结构体
// -------------------------------------------------------
/**
 * @brief 标定板上单个 AprilTag 的几何配置。
 */
struct MarkerConfig {
    int id = -1;
    Eigen::Vector3d center_board = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3d> corners_board; // 4 corners in Board frame (m)
    std::vector<Eigen::Vector3d> corners_body;  // 4 corners in Body frame (m)
};

/**
 * @brief 标定板上单个圆孔圆心的几何配置。
 */
struct HoleConfig {
    int id = -1;
    Eigen::Vector3d center_board = Eigen::Vector3d::Zero();
    Eigen::Vector3d center_body = Eigen::Vector3d::Zero();
};

/**
 * @brief 传感器坐标系下的单个圆心记录。
 * @details 用于通过 board key + hole_id 在不同传感器之间建立稳定对应关系。
 */
struct SensorCenterRecord {
    std::string board_name;                           // 圆心所属标定板唯一 key；分组配置下格式为 target/board_name。
    int hole_id = -1;                                // 圆孔 id，用于跨传感器对齐。
    Eigen::Vector3f point = Eigen::Vector3f::Zero(); // 传感器坐标系下的圆心坐标。
    Eigen::Vector2f pixel = Eigen::Vector2f::Zero(); // 图像传感器恢复到的圆心像素坐标，非图像传感器保持默认值。
    bool has_pixel = false;                          // 当前记录是否携带有效像素坐标。
};

/**
 * @brief 图像中单个 AprilTag 角点观测。
 * @details 用于 LiDAR 锚定的多板全局 PnP：像素角点与标定板局部 3D 角点一一对应。
 */
struct ImageCornerObservation {
    std::string board_name;                               // 角点所属标定板唯一 key。
    int marker_id = -1;                                   // AprilTag id。
    int corner_index = -1;                                // Tag 内角点序号，范围 0~3。
    Eigen::Vector2f pixel = Eigen::Vector2f::Zero();       // 原始图像像素坐标。
    Eigen::Vector2d normalized = Eigen::Vector2d::Zero();  // 去畸变后的归一化平面坐标。
    Eigen::Vector3d corner_board = Eigen::Vector3d::Zero(); // 标定板坐标系下的角点 3D 坐标。
};

/**
 * @brief 传感器观测类型。
 */
enum class SensorKind {
    LIDAR = 0,
    CAMERA = 1,
    BODY_REFERENCE = 2,
    UNKNOWN = 3,
};

/**
 * @brief 用于跨传感器 join 的稳定观测键。
 */
struct ObservationKey {
    std::string board_key;  // 标定板唯一 key；分组配置下格式为 target/board_name。
    int hole_id = -1;       // 圆孔 id。

    bool operator<(const ObservationKey& other) const {
        if (board_key != other.board_key) return board_key < other.board_key;
        return hole_id < other.hole_id;
    }

    bool operator==(const ObservationKey& other) const {
        return board_key == other.board_key && hole_id == other.hole_id;
    }
};

/**
 * @brief 带稳定 identity 的单侧传感器观测。
 */
struct SensorObservation {
    std::string sensor_name;
    SensorKind sensor_kind = SensorKind::UNKNOWN;
    ObservationKey key;
    Eigen::Vector3f point = Eigen::Vector3f::Zero();
    Eigen::Vector2f pixel = Eigen::Vector2f::Zero();
    bool has_pixel = false;
};

/**
 * @brief 单条点对点 correspondence。
 */
struct PointCorrespondence {
    ObservationKey key;
    Eigen::Vector3f source_point = Eigen::Vector3f::Zero();
    Eigen::Vector3f target_point = Eigen::Vector3f::Zero();
    Eigen::Vector2f target_pixel = Eigen::Vector2f::Zero();
    bool has_target_pixel = false;
};

/**
 * @brief 点对集合及其聚合统计。
 */
struct PointCorrespondenceSet {
    std::vector<PointCorrespondence> pairs;
    std::set<std::string> used_boards;
    size_t matched_pairs = 0;
    size_t missing_pairs = 0;

    void clear() {
        pairs.clear();
        used_boards.clear();
        matched_pairs = 0;
        missing_pairs = 0;
    }
};

/**
 * @brief 统一刚体配准结果。
 */
struct RegistrationResult {
    bool success = false;
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    double rmse_m = std::numeric_limits<double>::infinity();
    size_t matched_pairs = 0;
    std::set<std::string> used_boards;
    std::vector<double> per_pair_errors_m;
    double reproj_rmse_px = std::numeric_limits<double>::quiet_NaN();
    size_t reproj_pairs = 0;
};

inline ObservationKey makeObservationKey(const std::string& board_key, int hole_id) {
    return ObservationKey{board_key, hole_id};
}

inline SensorObservation makeSensorObservation(const std::string& sensor_name,
                                               SensorKind sensor_kind,
                                               const std::string& board_key,
                                               int hole_id,
                                               const Eigen::Vector3f& point,
                                               const Eigen::Vector2f* pixel = nullptr) {
    SensorObservation observation;
    observation.sensor_name = sensor_name;
    observation.sensor_kind = sensor_kind;
    observation.key = makeObservationKey(board_key, hole_id);
    observation.point = point;
    if (pixel != nullptr) {
        observation.pixel = *pixel;
        observation.has_pixel = true;
    }
    return observation;
}

enum class CameraModel {
    PINHOLE = 0,
    FISHEYE = 1
};

/**
 * @brief 标定流程分支类型。
 */
enum class CalibrationBranch {
    SENSOR_TO_BODY = 0,
    LIDAR_TO_CAMERA = 1
};

/**
 * @brief 将标定流程分支枚举转换为字符串。
 * @param branch 分支枚举值。
 * @return 对应的配置字符串。
 */
inline const char* calibrationBranchToString(CalibrationBranch branch) {
    switch (branch) {
        case CalibrationBranch::SENSOR_TO_BODY:
            return "sensor_to_body";
        case CalibrationBranch::LIDAR_TO_CAMERA:
            return "lidar_to_camera";
        default:
            return "unknown";
    }
}

/**
 * @brief 标定流程分支配置。
 */
struct CalibrationConfig {
    std::vector<CalibrationBranch> branches{
        CalibrationBranch::SENSOR_TO_BODY,
        CalibrationBranch::LIDAR_TO_CAMERA,
    };
    std::vector<std::string> board_targets;

    bool hasBranch(CalibrationBranch branch) const {
        return std::find(branches.begin(), branches.end(), branch) != branches.end();
    }
};

/**
 * @brief 相机配置。
 */
struct CameraConfig {
    std::string name;
    CameraModel model = CameraModel::PINHOLE;
    std::vector<std::string> boards;
    std::map<std::string, std::vector<std::string>> boards_by_target;
    // 相机内参 & 畸变系数
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double k1 = 0, k2 = 0, p1 = 0, p2 = 0;
    double k3 = 0, k4 = 0, k5 = 0, k6 = 0;
};

/**
 * @brief 长方体 ROI 配置。
 */
struct ROI {
    double x_min = 0, x_max = 0;
    double y_min = 0, y_max = 0;
    double z_min = 0, z_max = 0;

    /**
     * @brief 判断点是否落在 ROI 内。
     * @param p 待判断的三维点。
     * @return 若点位于 ROI 内则返回 true。
     */
    bool contains(const Eigen::Vector3f& p) const {
        return p.x() >= x_min && p.x() <= x_max &&
               p.y() >= y_min && p.y() <= y_max &&
               p.z() >= z_min && p.z() <= z_max;
    }
};

/**
 * @brief LiDAR 配置。
 */
struct LidarConfig {
    std::string name;
    std::vector<std::string> boards;  // 当前 LiDAR 启用的标定板唯一 key 列表
    std::map<std::string, std::vector<std::string>> boards_by_target;
    std::map<std::string, ROI> roi_map;  // 按标定板唯一 key 覆盖的 ROI 配置
    std::map<std::string, std::vector<int>> visible_hole_ids_map;  // 按标定板唯一 key 配置的可见圆孔 id 子集，保留配置顺序
    double plane_fit_distance_threshold = 0.02;  // m，RANSAC 平面拟合内点距离阈值

    ROI default_roi; // 默认/全局 ROI
    ROI active_roi;  // 当前检测使用的 ROI
    std::string active_board_name;  // 当前检测使用的标定板唯一 key

    /**
     * @brief 根据板名激活当前 ROI 与边缘提取邻域参数。
     * @param board_name 当前正在处理的标定板名称。
     */
    void setup_roi(const std::string& board_name) {
        active_board_name = board_name;
        if (roi_map.count(board_name)) {
            active_roi = roi_map.at(board_name);
        } else {
            active_roi = default_roi;
        }
    }
};

/**
 * @brief 多线程调度配置。
 */
struct ParallelConfig {
    bool enabled = false;                   // 是否启用多线程调度。
    int max_threads = 0;                    // 最大工作线程数；<=0 表示按硬件并发数自动选择。
    bool lidar_observations = true;         // 是否并行准备 LiDAR 观测及单 LiDAR 内标定板检测。
    bool camera_observations = true;        // 是否并行准备相机观测。
    bool lidar_camera_pairs = true;         // 是否并行求解 LiDAR->Camera 配对。
};

/**
 * @brief 运行时总参数集合。
 */
struct Params {
    // 当前选中的传感器 (用于向下兼容)
    LidarConfig lidar;
    CameraConfig camera;

    // 所有传感器列表
    std::vector<LidarConfig> lidars;
    std::vector<CameraConfig> cameras;

    // 标定流程配置
    CalibrationConfig calibration;

    // 标定板参数
    double marker_size = 0; // m
    double circle_radius = 0; // m
    int min_detected_markers = 0;
    int min_required_holes = 0; // 运行时需要提取的圆心数量；LiDAR 单板以 visible_hole_ids 裁剪后的孔数为准

    std::vector<MarkerConfig> markers;
    std::vector<HoleConfig> holes;

    // 文件路径
    std::string image_path;
    std::string pcd_path;
    std::string output_path;
    std::string board_config_root;  // 当前主配置对应的标定板 YAML 根目录。

    // 数据使用数量
    int use_image_num = 1;
    int use_pcd_num = 1;

    bool timing_mode = false;  // 计时模式：关闭调试文件和标定后可视化，仅保留核心标定输出
    ParallelConfig parallel;   // 多线程调度配置

    // 单位转换系数 (默认 mm -> m)
    double unit_scale = 0.001;

    /**
     * @brief 打印当前参数摘要。
     */
    void print() const {
        std::ostringstream lidar_names;
        for (size_t i = 0; i < lidars.size(); ++i) {
            if (i) lidar_names << " ";
            lidar_names << lidars[i].name;
        }

        std::ostringstream camera_names;
        for (size_t i = 0; i < cameras.size(); ++i) {
            if (i) camera_names << " ";
            camera_names << cameras[i].name;
        }

        std::ostringstream branch_names;
        for (size_t i = 0; i < calibration.branches.size(); ++i) {
            if (i) branch_names << " ";
            branch_names << calibrationBranchToString(calibration.branches[i]);
        }

        // 默认 INFO 仅保留启动摘要，完整参数展开留给 DEBUG 排障使用。
        LOG_DEBUG() << "config_paths image_path=" << image_path
                    << " pcd_path=" << pcd_path
                    << " output_path=" << output_path;
        LOG_DEBUG() << "config_sensors lidars=" << lidar_names.str()
                    << " cameras=" << camera_names.str();
        LOG_DEBUG() << "config_branches enabled=" << branch_names.str();
        LOG_DEBUG() << "config_runtime timing_mode=" << (timing_mode ? "true" : "false");
        LOG_DEBUG() << "config_parallel enabled=" << (parallel.enabled ? "true" : "false")
                    << " max_threads=" << parallel.max_threads
                    << " lidar_observations=" << (parallel.lidar_observations ? "true" : "false")
                    << " camera_observations=" << (parallel.camera_observations ? "true" : "false")
                    << " lidar_camera_pairs=" << (parallel.lidar_camera_pairs ? "true" : "false");
        LOG_DEBUG() << "config_defaults default_lidar=" << lidar.name
                    << " default_camera=" << camera.name
                    << " board_count=" << camera.boards.size();
        LOG_DEBUG() << "config_board marker_size_m=" << marker_size
                    << " circle_radius_m=" << circle_radius
                    << " min_tags=" << min_detected_markers
                    << " required_holes=" << min_required_holes
                    << " markers=" << markers.size()
                    << " holes=" << holes.size();

        LOG_DEBUG() << "config_lidar_roi name=" << lidar.name
                    << " x=[" << lidar.active_roi.x_min << "," << lidar.active_roi.x_max << "]"
                    << " y=[" << lidar.active_roi.y_min << "," << lidar.active_roi.y_max << "]"
                    << " z=[" << lidar.active_roi.z_min << "," << lidar.active_roi.z_max << "]";
        LOG_DEBUG() << "config_lidar_visible_holes name=" << lidar.name
                    << " board_overrides=" << lidar.visible_hole_ids_map.size();
        LOG_DEBUG() << "config_lidar_plane_fit name=" << lidar.name
                    << " distance_threshold_m=" << lidar.plane_fit_distance_threshold;
        LOG_DEBUG() << "config_camera_intrinsics name=" << camera.name
                    << " fx=" << camera.fx
                    << " fy=" << camera.fy
                    << " cx=" << camera.cx
                    << " cy=" << camera.cy
                    << " k1=" << camera.k1
                    << " k2=" << camera.k2
                    << " p1=" << camera.p1
                    << " p2=" << camera.p2
                    << " k3=" << camera.k3
                    << " k4=" << camera.k4
                    << " k5=" << camera.k5
                    << " k6=" << camera.k6;
        LOG_DEBUG() << "config_board_details marker_size_m=" << marker_size
                    << " circle_radius_m=" << circle_radius
                    << " min_detected_markers=" << min_detected_markers
                    << " required_holes=" << min_required_holes
                    << " markers=" << markers.size()
                    << " holes=" << holes.size();
    }
};

#endif // COMMON_HPP
