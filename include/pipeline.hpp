/**
 * @file pipeline.hpp
 * @brief 多传感器标定流水线的对外声明。
 * @details 负责串联雷达/相机到车身标定、直接 LiDAR->Camera 标定、共同标定板条件下的投影可视化与全局融合输出。
 */
#ifndef PIPELINE_HPP
#define PIPELINE_HPP

#include "bmp_io.hpp"
#include "calibration.hpp"
#include "common.hpp"
#include "file_io.hpp"

#include <map>
#include <limits>
#include <optional>
#include <string>
#include <vector>

/**
 * @brief 多传感器标定流水线。
 * @details 对外仅暴露 run()，内部按固定步骤执行标定与可视化。
 */
class CalibrationPipeline {
public:
    /**
     * @brief 构造函数。
     * @param params 标定与数据路径等全量配置。
     */
    explicit CalibrationPipeline(const Params& params);

    /**
     * @brief 执行完整流水线。
     * @return true 表示流程整体成功；false 表示存在关键步骤失败。
     */
    bool run();

private:
    struct LidarObservationResult {
        std::string lidar_name;   // 当前 LiDAR 名称。
        bool ok = false;          // 当前 LiDAR 观测是否可用于后续标定。
        PointCloud cloud;         // 当前 LiDAR 输入点云。
        std::vector<MatchedCenterRecord> matched_centers;  // 当前 LiDAR 已绑定 hole id 的圆心。
        std::map<std::string, PointCloud> board_plane_clouds;  // 当前 LiDAR 各板平面内点。
    };

    struct LidarBoardObservationResult {
        size_t lidar_index = 0U;  // 当前 LiDAR 在本轮准备列表中的索引。
        std::string lidar_name;   // 当前 LiDAR 名称。
        std::string board_name;   // 当前标定板名称。
        bool ok = false;          // 当前单板检测是否可用于后续圆心绑定。
        std::optional<BoardLidarDetection> detection;  // 当前单板检测出的圆心与 hole id。
        PointCloud plane_cloud;   // 当前单板拟合得到的平面内点。
    };

    struct CameraImageResult {
        std::string camera_name;  // 当前相机名称。
        bool ok = false;          // 图像是否加载成功。
        Bitmap image;             // 相机原始图像。
        CameraConfig config;      // 相机配置快照。
    };

    struct CameraObservationResult {
        std::string camera_name;  // 当前相机名称。
        bool ok = false;          // 当前相机观测是否准备成功。
        CameraImageResult image_result;  // 图像加载结果。
        std::vector<SensorCenterRecord> center_records;  // 当前相机恢复的圆心记录。
        std::vector<SensorObservation> observations;     // 当前相机 keyed observations。
    };

    struct LidarCameraSolveResult {
        std::string lidar_name;   // 当前 LiDAR 名称。
        std::string camera_name;  // 当前相机名称。
        bool ok = false;          // 当前 LiDAR-Camera 配对是否求解成功。
        RegistrationResult registration;  // 当前配对求解结果。
        PointCorrespondenceSet correspondences;  // 当前配对圆心对应关系。
        std::string method;       // 当前配对使用的求解方法。
        double global_tag_rmse_px = std::numeric_limits<double>::quiet_NaN();  // Tag 角点重投影 RMSE。
        size_t global_tag_corners = 0U;  // 全局 PnP 使用的 Tag 角点数量。
        size_t reproj_pairs = 0U;        // 圆心像素重投影点数。
        double reproj_rmse_px = -1.0;    // 圆心像素重投影 RMSE。
        int reproj_visualized = 0;       // 成功绘制的重投影连线数量。
        int reproj_behind_camera = 0;    // 落在相机后方的点数。
        std::string reproj_out_path;     // 重投影可视化输出路径。
        std::string reproj_basis;        // 最终上报的重投影统计口径。
    };

    bool prepareOutputDirectories();
    void runSensorToBodyBranch();
    void runLidarToCameraBranch();
    void projectLidarCentersToCameras();
    void runFusion();

    bool ensureLidarObservations(const LidarConfig& ldr_cfg);
    std::vector<LidarObservationResult> prepareLidarObservations(const std::vector<LidarConfig>& lidar_configs,
                                                                 const char* phase);
    LidarObservationResult buildLidarObservation(const LidarConfig& ldr_cfg);
    LidarBoardObservationResult detectLidarBoard(const LidarConfig& ldr_cfg,
                                                 const std::string& board_name,
                                                 const PointCloud& cloud) const;
    void finalizeLidarObservationDetections(const std::string& lidar_name,
                                            const std::vector<BoardLidarDetection>& board_detections,
                                            LidarObservationResult& result) const;
    void commitLidarObservationResult(const LidarObservationResult& result);
    bool solveLidarToBody(const LidarConfig& ldr_cfg);
    bool ensureCameraImageLoaded(const CameraConfig& cam_cfg);
    CameraImageResult loadCameraImage(const CameraConfig& cam_cfg);
    void commitCameraImageResult(const CameraImageResult& result);
    bool ensureCameraObservations(const CameraConfig& cam_cfg);
    CameraObservationResult buildCameraObservation(const CameraConfig& cam_cfg);
    void commitCameraObservationResult(const CameraObservationResult& result);
    bool solveCameraToBody(const CameraConfig& cam_cfg);
    bool solveLidarToCamera(const LidarConfig& ldr_cfg, const CameraConfig& cam_cfg);
    std::optional<LidarCameraSolveResult> computeLidarToCamera(const LidarConfig& ldr_cfg,
                                                               const CameraConfig& cam_cfg);
    void commitLidarToCameraResult(const LidarCameraSolveResult& result);
    /**
     * @brief 使用 LiDAR 动态测得的单板位姿作为全局基准，执行多板 PnP 求 LiDAR->Camera。
     * @param ldr_cfg 当前 LiDAR 配置。
     * @param cam_cfg 当前相机配置。
     * @param common_boards LiDAR 与相机共同启用的标定板列表。
     * @param T_lidar_to_camera 输出：LiDAR 到相机的 4x4 刚体变换。
     * @param tag_rmse_px 输出：参与全局 PnP 的 Tag 角点重投影 RMSE（像素）。
     * @param corner_count 输出：参与全局 PnP 的角点数量。
     * @param used_boards 输出：实际贡献角点的标定板集合。
     * @param reason 输出：失败原因或成功摘要。
     * @return true 表示全局 PnP 成功。
     */
    bool solveLidarToCameraWithGlobalPnP(const LidarConfig& ldr_cfg,
                                         const CameraConfig& cam_cfg,
                                         const std::vector<std::string>& common_boards,
                                         Eigen::Matrix4f& T_lidar_to_camera,
                                         double& tag_rmse_px,
                                         size_t& corner_count,
                                         std::set<std::string>& used_boards,
                                         std::string& reason);

    bool loadLidarInputCloud(const LidarConfig& ldr_cfg, PointCloud& cloud_input);
    std::string resolveCameraImagePath(const CameraConfig& cam_cfg) const;

    Params params_;  // 全局参数快照，运行期只读。

    std::string out_dir_;     // 输出根目录。
    std::string ext_dir_;     // 外参输出目录。
    std::string vis_dir_;     // 可视化输出目录。
    std::string global_dir_;  // 全局融合输出目录。

    std::map<std::string, Eigen::Matrix4f> all_T_lidar_to_body_;                 // 各雷达到车身外参。
    std::map<std::string, PointCloud> all_lidar_clouds_;                          // 各雷达输入点云。
    std::map<std::string, std::vector<MatchedCenterRecord>> all_lidar_matched_centers_;  // 各雷达匹配圆心。
    std::map<std::string, std::map<std::string, PointCloud>> all_lidar_board_plane_clouds_;  // 各雷达-各标定板平面拟合内点。

    std::map<std::string, Eigen::Matrix4f> all_T_cam_to_body_;  // 各相机到车身外参。
    std::map<std::string, Bitmap> all_camera_images_;            // 各相机原始图像。
    std::map<std::string, CameraConfig> all_camera_configs_;     // 各相机内参与板配置。
    std::map<std::string, std::vector<SensorCenterRecord>> all_camera_center_records_;  // 各相机按 board+hole 聚合的相机系圆心。
    std::map<std::string, std::vector<SensorObservation>> all_camera_observations_;      // 各相机 keyed observations。
    std::map<std::string, std::map<std::string, Eigen::Matrix4f>> all_T_lidar_to_camera_;  // 各雷达-相机组合的直接外参。
};

#endif  // PIPELINE_HPP
