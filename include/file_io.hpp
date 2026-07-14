/**
 * @file file_io.hpp
 * @brief 文件读写相关接口声明。
 * @details 负责点云、外参结果以及配置文件加载接口的统一声明。
 */
#ifndef FILE_IO_HPP
#define FILE_IO_HPP

#include "common.hpp"
#include <fstream>
#include <sstream>
#include <vector>

/** @brief 仅用于保存可视化结果的 XYZ、强度和 RGB 点。 */
struct PointRGB {
    float x = 0.0f;          // X 坐标，单位米。
    float y = 0.0f;          // Y 坐标，单位米。
    float z = 0.0f;          // Z 坐标，单位米。
    float intensity = 0.0f;  // 反射强度。
    uint8_t r = 0;           // 红色通道。
    uint8_t g = 0;           // 绿色通道。
    uint8_t b = 0;           // 蓝色通道。
};
using PointCloudRGB = std::vector<PointRGB>;

/**
 * @brief 读取 PCD 文件（支持 ASCII 和 Binary 格式）。
 * @details 按头部字段定义解析 x/y/z/intensity，并兼容 ring、timestamp 等扩展字段。
 * @param filename 输入 PCD 文件路径。
 * @param cloud 输出点云。
 * @return 读取成功且点云非空返回 true。
 */
bool loadPCD(const std::string& filename, PointCloud& cloud);

/**
 * @brief 保存 XYZ 和强度点云为 ASCII PCD 文件。
 * @param filename 输出 PCD 文件路径。
 * @param cloud 待保存点云。
 * @return 无返回值。
 */
void savePCD(const std::string& filename, const PointCloud& cloud);

/**
 * @brief 保存 XYZRGB 点云为 ASCII PCD 文件。
 * @param filename 输出 PCD 文件路径。
 * @param cloud 待保存彩色点云。
 * @return 无返回值。
 */
void savePCD(const std::string& filename, const PointCloudRGB& cloud);

/**
 * @brief 保存默认 LiDAR 到相机的最终标定结果文本。
 * @param output_dir 输出目录。
 * @param T_lidar_to_cam LiDAR 到相机的 4x4 刚体变换。
 * @param params 当前运行参数。
 * @return 无返回值。
 */
void saveCalibrationResult(const std::string& output_dir,
                           const Eigen::Matrix4f& T_lidar_to_cam,
                           const Params& params);

/**
 * @brief 保存传感器到车身的标定结果。
 * @param output_dir 输出目录。
 * @param sensor_name 传感器名称。
 * @param T_sensor_to_body 传感器到车身的 4x4 刚体变换。
 * @return 无返回值。
 */
void saveSensorToBodyResult(const std::string& output_dir,
                            const std::string& sensor_name,
                            const Eigen::Matrix4f& T_sensor_to_body);

/**
 * @brief 保存雷达到相机的外参结果。
 * @param output_dir 输出目录。
 * @param lidar_name 雷达名称。
 * @param camera_name 相机名称。
 * @param T_lidar_to_camera 雷达到相机的 4x4 刚体变换矩阵。
 * @param rmse_m 配对圆心的 RMSE（米）。
 * @param matched_pairs 参与求解的圆心对数量。
 * @param rmse_px 雷达圆心投影到图像后与相机恢复像素之间的 RMSE（像素）。
 * @param reproj_pairs 参与 2D 重投影误差统计的圆心对数量。
 * @return 无返回值。
 */
void saveLidarToCameraResult(const std::string& output_dir,
                             const std::string& lidar_name,
                             const std::string& camera_name,
                             const Eigen::Matrix4f& T_lidar_to_camera,
                             double rmse_m,
                             size_t matched_pairs,
                             double rmse_px,
                             size_t reproj_pairs);

/**
 * @brief 加载标定参数
 * 根据主配置中的 data_root/output_root + vehicle + batch 推导数据路径，
 * 再按 vehicle -> sensors -> board 的逻辑加载
 * @param config_file 主配置文件路径。
 * @param params 输出全量运行参数。
 * @return true 表示加载成功，false 表示加载失败（调用方决定是否退出）
 */
bool loadParameters(const std::string& config_file, Params& params);

/**
 * @brief 根据标靶名称列表加载标靶配置。
 * @param board_keys 标靶唯一键列表，格式为 target/board_name。
 * @param params 输出 marker、hole 和门槛等板参数。
 * @return true 表示成功加载，false 表示存在缺失或格式错误
 */
bool loadBoards(const std::vector<std::string>& board_keys,
                Params& params);

/**
 * @brief 按文件名升序列出目录中指定扩展名的普通文件。
 * @param directory 待扫描目录。
 * @param extension 扩展名，包含前导点，例如 `.bmp`。
 * @return 排序后的完整文件路径；目录不存在时返回空列表。
 */
std::vector<std::string> listFilesWithExtensionSorted(const std::string& directory,
                                                      const std::string& extension);

#endif // FILE_IO_HPP
