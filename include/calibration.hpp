/**
 * @file calibration.hpp
 * @brief 圆心匹配与外参求解接口声明。
 * @details 对外暴露单板圆心匹配、刚体变换估计与 RMSE 计算接口。
 */

#ifndef CALIBRATION_HPP
#define CALIBRATION_HPP

#include "common.hpp"

#include <limits>

/**
 * @brief 单块标定板的 LiDAR 圆心检测结果。
 */
struct BoardLidarDetection {
    std::string board_name;
    PointCloud detected_centers;          // 检测出的圆心（LiDAR坐标系）
    std::vector<int> detected_hole_ids;   // 与 detected_centers 对齐的显式 hole id；为空表示需后续匹配
    std::vector<HoleConfig> holes;        // 该板对应的孔位几何（主要使用 board 坐标系）
    int min_required_holes = 0;           // 该板运行时必需圆心数量，LiDAR 场景由 visible_hole_ids 裁剪结果决定
    bool has_direct_hole_ids = false;     // 当前检测结果是否已携带可直接使用的 hole id
    Eigen::Matrix4f T_board_to_body = Eigen::Matrix4f::Identity(); // 由 marker 角点估计的 board->body 刚体变换
};

/**
 * @brief 单条圆心匹配记录。
 */
struct MatchedCenterRecord {
    std::string board_name;
    int hole_id = -1;
    Eigen::Vector3f lidar = Eigen::Vector3f::Zero();
    Eigen::Vector3f body = Eigen::Vector3f::Zero();
};

/**
 * @brief 单板最佳候选选择策略。
 */
struct SingleBoardCandidateSelectionOptions {
    bool prefer_direct_order = false;          // 是否将 direct-order 候选作为候选之一参与排序
    bool require_equal_hole_count = false;     // 是否要求检测点数与有效 hole 数完全一致
    bool enforce_final_rmse_gate = true;       // 是否要求最终候选通过单板 RMSE 门槛
    bool enable_isometry_prune = true;         // 是否启用排列保距剪枝
    bool enable_subset_distance_prune = true;  // 是否启用缺孔子集距离多重集剪枝
    bool enable_lidar_horizontal_order_gate = false;  // 是否按 LiDAR 原始坐标系约束 board +x 左右顺序
    Eigen::Vector3f board_x_direction_lidar = Eigen::Vector3f::Zero();  // board +x 在 LiDAR 原始坐标系下的方向
};

/**
 * @brief 单板最佳候选选择结果。
 */
struct SingleBoardCandidateMatch {
    bool valid = false;
    PointCloud matched_lidar;                               // 按匹配 hole 顺序重排后的 LiDAR 点
    PointCloud matched_body;                                // 由 board 几何经 T_board_to_body 推导出的 Body 点
    std::vector<int> matched_hole_ids;                      // 与 matched_lidar/matched_body 对齐的 hole id
    std::vector<int> model_to_det;                          // model index -> detected index
    Eigen::Matrix4f T_lidar_to_body = Eigen::Matrix4f::Identity();
    float signature_cost = std::numeric_limits<float>::infinity();
    double board_rmse = std::numeric_limits<double>::infinity();
    bool is_direct = false;
};

/**
 * @brief 单板 hole-id 匹配结果，不携带 body 参考点。
 */
struct SingleBoardHoleMatch {
    bool valid = false;
    PointCloud matched_lidar;                               // 按匹配 hole 顺序重排后的 LiDAR 点
    std::vector<int> matched_hole_ids;                      // 与 matched_lidar 对齐的 hole id
    std::vector<int> model_to_det;                          // model index -> detected index
    Eigen::Matrix4f T_lidar_to_board = Eigen::Matrix4f::Identity();
    float signature_cost = std::numeric_limits<float>::infinity();
    double board_rmse = std::numeric_limits<double>::infinity();
    bool is_direct = false;
};

/**
 * @brief 根据标定板名称推导 board +x 在 LiDAR 原始坐标系下的方向。
 */
bool resolveBoardXDirectionInLidarFrame(const std::string& board_name,
                                        Eigen::Vector3f& direction);

/**
 * @brief 选择单板场景下最优的 hole-id 匹配候选。
 * @param detected 检测到的圆心集合。
 * @param holes 标定板孔位真值配置。
 * @param min_required_holes 本次匹配运行时必需满足的圆心数量。
 * @param best_match 输出：按 board 坐标几何选出的最佳 hole-id 对应关系。
 * @param options 候选选择策略参数。
 * @return 是否找到可用候选。
 */
bool selectBestBoardHoleMatch(const PointCloud& detected,
                              const std::vector<HoleConfig>& holes,
                              int min_required_holes,
                              SingleBoardHoleMatch& best_match,
                              const SingleBoardCandidateSelectionOptions& options = {});

/**
 * @brief 选择单板场景下最优的孔位匹配候选。
 * @param detected 检测到的圆心集合。
 * @param holes 标定板孔位真值配置。
 * @param min_required_holes 本次匹配运行时必需满足的圆心数量。
 * @param T_board_to_body 标定板坐标系到车身坐标系的参考刚体变换，用于 LiDAR->Body 结果矩阵拼接。
 * @param best_match 输出：若存在完整 direct-order 候选则可直接采用；否则按 board_rmse -> signature_cost -> is_direct 排序后的最佳候选。
 * @param options 候选选择策略参数。
 * @return 是否找到可用候选。
 */
bool selectBestBoardCandidate(const PointCloud& detected,
                              const std::vector<HoleConfig>& holes,
                              int min_required_holes,
                              const Eigen::Matrix4f& T_board_to_body,
                              SingleBoardCandidateMatch& best_match,
                              const SingleBoardCandidateSelectionOptions& options = {});

/**
 * @brief 通用点对点匹配函数：将检测点与目标点集合做一一匹配。
 * @param detected 检测到的源点集合。
 * @param target_points 目标点集合。
 * @param target_ids 与目标点一一对应的稳定 id。
 * @param min_required_points 本次匹配运行时必需满足的点数。
 * @param prefer_direct_order 是否优先信任输入点顺序与 target_ids 顺序一致。
 * @param matched_source 输出：按 matched_target_ids 顺序重排后的源点。
 * @param matched_target 输出：与 matched_source 一一对应的目标点。
 * @param matched_target_ids 输出：匹配后的 target id（可选）。
 * @return 是否匹配成功。
 */
bool matchDetectedCentersToPoints(const PointCloud& detected,
                                  const PointCloud& target_points,
                                  const std::vector<int>& target_ids,
                                  int min_required_points,
                                  bool prefer_direct_order,
                                  PointCloud& matched_source,
                                  PointCloud& matched_target,
                                  std::vector<int>* matched_target_ids = nullptr);

/**
 * @brief 将板配置展开后调用通用点对点匹配函数。
 * @param detected 检测到的圆心集合。
 * @param holes 标定板孔位真值配置。
 * @param min_required_holes 本次匹配运行时必需满足的圆心数量。
 * @param prefer_direct_order 是否优先信任输入点顺序与 hole id 顺序一致。
 * @param T_board_to_body 标定板坐标系到车身坐标系的参考刚体变换，仅用于候选评估中的朝向参考。
 * @param matched_lidar 输出：按 hole id 升序重排后的 LiDAR 点。
 * @param matched_body 输出：直接取板配置中的 Body 参考点。
 * @param matched_hole_ids 输出：匹配后的 hole id（可选）。
 * @return 是否匹配成功。
 */
bool matchDetectedCentersToHoles(const PointCloud& detected,
                                 const std::vector<HoleConfig>& holes,
                                 int min_required_holes,
                                 bool prefer_direct_order,
                                 const Eigen::Matrix4f& T_board_to_body,
                                 PointCloud& matched_lidar,
                                 PointCloud& matched_body,
                                 std::vector<int>* matched_hole_ids = nullptr);

/**
 * @brief 将匹配后的 LiDAR-Body 记录转换为统一观测。
 */
std::vector<SensorObservation> buildLidarObservations(const std::string& lidar_name,
                                                      const std::vector<MatchedCenterRecord>& matched_records);

/**
 * @brief 将匹配后的 LiDAR-Body 记录中的 body 端转换为统一参考观测。
 */
std::vector<SensorObservation> buildBodyReferenceObservations(const std::vector<MatchedCenterRecord>& matched_records);

/**
 * @brief 将相机圆心记录转换为统一观测。
 */
std::vector<SensorObservation> buildCameraObservations(const std::string& camera_name,
                                                       const std::vector<SensorCenterRecord>& center_records);

/**
 * @brief 依据 board_key + hole_id 对 source/target 观测做 join。
 * @param source_observations 源观测。
 * @param target_observations 目标观测。
 * @param correspondences 输出 correspondence 集合。
 * @param allowed_board_keys 可选：仅允许这些 board key 参与 join。
 * @return 是否至少形成一个 correspondence。
 */
bool buildCorrespondences(const std::vector<SensorObservation>& source_observations,
                          const std::vector<SensorObservation>& target_observations,
                          PointCorrespondenceSet& correspondences,
                          const std::set<std::string>* allowed_board_keys = nullptr);

/**
 * @brief 估计统一 correspondence 集合的刚体变换。
 * @param correspondences 源到目标的点对集合。
 * @param result 输出配准结果。
 * @return 点对数量满足要求且求解成功时返回 true。
 */
bool registerCorrespondences(const PointCorrespondenceSet& correspondences,
                             RegistrationResult& result);

/**
 * @brief 估计刚体外参矩阵（source -> target）。
 * @param source 源点集（例如 LiDAR centers）。
 * @param target 目标点集（例如 Body/Camera centers）。
 * @param transformation 输出：4x4 刚体变换矩阵。
 * @return 是否估计成功。
 */
bool estimateTransformation(const PointCloud& source, const PointCloud& target, Eigen::Matrix4f& transformation);

/**
 * @brief 计算 source 经变换后到 target 的 RMSE。
 * @param source 源点集。
 * @param target 目标点集。
 * @param T source->target 的 4x4 变换矩阵。
 * @return RMSE 数值。
 */
double computeRMSE(const PointCloud& source, const PointCloud& target, const Eigen::Matrix4f& T);

#endif // CALIBRATION_HPP
