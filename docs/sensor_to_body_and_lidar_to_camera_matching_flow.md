<!--
文件：docs/sensor_to_body_and_lidar_to_camera_matching_flow.md
功能：说明传感器到车身及 LiDAR 到相机的语义匹配和求解流程。
-->

# `sensor_to_body` 与 `lidar_to_camera` 点对点匹配流程

本文只按当前代码实现，描述 `sensor_to_body` 与 `lidar_to_camera` 两个分支里点如何被编号、如何形成点对、以及如何进入刚体配准。

## 1. 两个分支共用的匹配键

两条链路里，圆孔观测统一使用下面两个字段作为匹配键：

- `board_name`
- `hole_id`

对应的数据结构是：

- `SensorCenterRecord`：单侧圆心记录
- `ObservationKey{ board_key, hole_id }`：join key
- `SensorObservation`：带 key 的单侧观测
- `PointCorrespondence`：真正进入配准的点对

因此，这里的点对建立不是跨传感器最近邻，而是先在各自分支内把圆心编号，再按 `board_name + hole_id` 做严格 join。

## 2. `sensor_to_body` 分支的点对点匹配流程

`runSensorToBodyBranch()` 分成两部分：

1. `LiDAR -> Body`
2. `Camera -> Body`

其中只有 `LiDAR -> Body` 这条链路使用 hole 级 3D-3D 点对点匹配；`Camera -> Body` 走的是 AprilTag 角点 3D-2D PnP，不参与 hole 圆心点对建立。

### 2.1 LiDAR 侧先按板检测圆心

`ensureLidarObservations()` 会对当前 LiDAR 的每块板逐块处理。

#### 第 1 步：加载当前板配置

调用 `loadBoards({board_name}, board_params)`，读出当前板的：

- `markers`
- `holes`
- 每个 hole 的 `center_board` / `center_body`

#### 第 2 步：按可见孔裁剪模型

调用 `applyVisibleHoleSelection()`：

- 如果当前 LiDAR 对该板配置了 `visible_hole_ids_map`，只保留这些 hole
- 同时把运行时必需孔数调整为裁剪后的数量；未配置时按全孔可见处理

这一步把整板理论孔模型裁成当前 LiDAR 视角下实际参与匹配的孔模型。

#### 第 3 步：估计当前板的参考 `T_board_to_body`

调用 `estimateBoardToBodyFromMarkers()`，根据 marker 的：

- `corners_board`
- `corners_body`

求出当前板从 board 到 body 的参考刚体变换。

这个变换后面用于在候选评估后拼出 `T_lidar_to_body`。

#### 第 4 步：执行单板 LiDAR 圆心检测

调用 `LidarDetector::detect()`，得到当前板检测出的 LiDAR 圆心 `board_lidar_centers`，并同步得到与圆心一一对应的 `board_lidar_hole_ids`。

检测器内部流程是：

1. ROI 过滤
2. RANSAC 平面拟合
3. 将平面对齐到局部坐标
4. 执行 `model_guided`
5. 输出检测到的圆心和显式 `hole_id`

#### 第 5 步：形成单板检测记录

检测成功后，每块板形成一个 `BoardLidarDetection`：

如果 `detected_centers.size() == detected_hole_ids.size()`，标记为 `has_direct_hole_ids = true`，后续直接使用显式 ID；数量不一致时该板结果被拒绝，不再 fallback 到二次匹配。

### 2.2 单板内部如何给检测点编号

`model_guided` 的编号在检测器内部完成：先用 `selectBestBoardCandidate()` 对候选圆心和理论孔位做三维单板匹配，得到 `matched_hole_ids / model_to_det`；再枚举 `identity / mirror_x / mirror_y / rotate_180` 四种模板方向变体，按同一 `hole_id` 的 pose 圆心到对应候选圆心的 RMSE 与最大误差选择初始 pose。最终圆心输出时通过 `matched_hole_ids -> detected_hole_ids` 显式传出，确保经过初始 pose 和后续 pose-only 优化后的圆心 ID 仍然沿用候选圆心阶段确定的 ID。

#### 第 1 步：先按 `hole_id` 固定模板顺序

`buildModelByHoleId()` 会把当前板的 `holes` 按 `hole_id` 升序整理成：

- `model_pts`：board 坐标系下的模板孔位
- `model_ids`：与之对齐的 `hole_id`

后续所有候选都以这组按 `hole_id` 固定好的模板为基准。

#### 第 2 步：按检测点数量生成候选集合

`model_guided` 在检测器内部用候选圆心调用 `generateBoardCandidates()` 做初始化匹配；pipeline 不再对 LiDAR 最终检测圆心做二次编号匹配。

- 如果 `detected.size() == holes.size()`，直接对整板调用 `generateCandidatesForModelSet()`。
- 如果 `detected.size() < holes.size()` 且满足运行时必需孔数，会枚举 hole 子集，再分别调用 `generateCandidatesForModelSet()`。
- 如果 `detected.size()` 不满足数量约束，当前板匹配失败。

`generateCandidatesForModelSet()` 的主要步骤是：

1. 预计算检测点和模型点的两两距离矩阵。
2. 计算每个点的距离签名 `distance signature`。
3. 先尝试 direct 顺序候选与基于签名代价的 greedy 候选。
4. 如果点数 `n <= 8`，枚举全排列。
5. 如果点数更大，则用 DP 分配近似求一个候选。

### 2.3 候选如何剪枝与排序

#### 排列保距剪枝

在通用单板匹配中，具体排列评估前会启用保距剪枝。`model_guided` 初始化匹配为了避免候选阶段过早过滤，会关闭 `enable_isometry_prune` 和 `enable_subset_distance_prune`，但仍会在正式评估阶段使用上下翻转硬约束与候选排序。

做法是：

1. 对某个 `model_to_det` 排列
2. 检查模型中两点距离与检测中对应两点距离是否一致
3. 若差异超过阈值，则该排列直接淘汰

#### 候选正式评估

`evaluateBoardCandidate()` 会对通过剪枝的候选计算：

- `lidar_pts`：按模板顺序重排后的 LiDAR 点
- `board_pts`：对应模板孔位点
- `hole_ids`
- `signature_cost`
- `T_lidar_to_board`
- `board_rmse`

评估步骤是：

1. 根据当前排列重排检测点
2. 先做上下翻转硬约束：取当前候选中 `hole_id` 最小和 `hole_id` 最大对应的两个 LiDAR 圆心，要求前者的 `z` 严格大于后者；若不满足，当前候选直接淘汰
3. 用 `estimateTransformation()` 估计 `T_lidar_to_board`
4. 用 `computeRMSE()` 计算 `board_rmse`

因此，现在单板候选不仅要满足几何保距，还要满足“id 越小的孔整体上越靠上、id 越大的孔整体上越靠下”这一 LiDAR 高度单调性约束，用来淘汰明显上下颠倒的候选。对 `model_guided` 来说，这个约束只负责建立候选 ID 时的上下方向过滤；候选 ID 确定后，还会经过初始化 pose 的模板方向变体选择，要求 pose 生成的同 ID 圆心继续贴近对应候选圆心，避免初始 pose 把已确定 ID 的圆心带到另一个候选附近。

最终 `candidateLess()` 的排序优先级是：

1. `board_rmse`
2. `signature_cost`
3. `is_direct`

### 2.4 多板情况下如何处理

如果一个 LiDAR 同时看到了多块板，`ensureLidarObservations()` 会对每块板独立处理：

- 携带显式 `detected_hole_ids` 时，直接按该 ID 生成当前板的 LiDAR 圆心记录；这个 ID 来自检测器内部的候选匹配与初始 pose 一致性校验，不是 pipeline 中的二次匹配。
- 未携带显式 ID 或圆心数量与 ID 数量不一致的结果会被拒绝。

所有成功板的结果会直接合并成统一的 LiDAR 圆心记录列表，不再做跨板联合搜索、beam search 或联合失败后的回退路径。

### 2.5 `sensor_to_body` 中点对如何真正建立

逐板匹配完成后，最终都会得到一批带稳定编号的 LiDAR 圆心记录，字段包括：

- `board_name`
- `hole_id`
- `lidar`
- `body`

其中：

- `hole_id` 来自检测器内部的 `matched_hole_ids -> detected_hole_ids` 显式传递
- `body` 参考点通过 `hole_id` 回查板配置中的 `hole.center_body`

随后 `solveLidarToBody()` 做三件事。

#### 第 1 步：转成统一 observation

- `buildLidarObservations()`：生成 LiDAR 侧观测
- `buildBodyReferenceObservations()`：生成 body 参考侧观测

两边都带同一个 `ObservationKey(board_name, hole_id)`。

#### 第 2 步：按 key 做严格 join

调用 `buildCorrespondences()`：

1. 先把 target 侧观测放进 `map<ObservationKey, SensorObservation>`
2. 遍历 source 侧观测
3. 用完全相同的 `board_name + hole_id` 查找 target
4. 查到就生成一条 `PointCorrespondence`
5. 查不到就计入 `missing_pairs`

这里没有最近邻、没有 ICP、没有距离阈值配点。

#### 第 3 步：做 3D-3D 刚体配准

调用 `registerCorrespondences()`：

1. 要求至少 3 对点
2. 取出 source/target 点集
3. 调用 `estimateTransformation()` 求刚体变换
4. 计算整体 RMSE
5. 输出 `RegistrationResult`

最后得到 `T_lidar_to_body`。

### 2.6 `sensor_to_body` 中 Camera -> Body 的对应关系

`solveCameraToBody()` 不走 hole 圆心点对匹配。

它的流程是：

1. 加载相机图像
2. 加载相机关联的所有板配置
3. `ImageDetector::detect()` 检测 AprilTag
4. 使用 marker 的 `corners_body` 作为 3D 点
5. 使用 AprilTag 角点经 `undistortPoint()` 去畸变后的归一化坐标作为 2D 点
6. 调用 `solvePnP_GN()` 求解相机与 body 的相对位姿

因此，`sensor_to_body` 分支里真正的 hole 级点对点匹配只发生在 `LiDAR -> Body`。

## 3. `lidar_to_camera` 分支的点对点匹配流程

`runLidarToCameraBranch()` 会先准备两侧观测：

- LiDAR 侧：复用已经完成编号的 LiDAR 圆心记录
- Camera 侧：恢复相机系下带 `board_name + hole_id` 的圆心记录

然后再做跨传感器点对建立和配准。

### 3.1 LiDAR 侧输入来源

`runLidarToCameraBranch()` 开始时会先对所有 LiDAR 调用 `ensureLidarObservations()`。

因此，`lidar_to_camera` 使用的 LiDAR 圆心记录与 `sensor_to_body` 中 `LiDAR -> Body` 使用的是同一份结果，也就是已经完成了：

- 单板 hole 编号
- 逐板候选匹配
- `board_name + hole_id` 标注

这些记录保存在 `all_lidar_matched_centers_` 中。

### 3.2 Camera 侧如何恢复带编号的圆心

这一步在 `ensureCameraObservations()` 中完成，核心函数是 `ImageDetector::detectBoardCenters()`。

#### 第 1 步：按板单独加载配置

对相机关联的每块板，调用 `loadBoards({board_name}, board_params)`，只加载当前这块板自己的：

- `markers`
- `holes`

#### 第 2 步：检测 AprilTag

`detectBoardCenters()` 先在当前图像中检测 AprilTag。

#### 第 3 步：用单板坐标系做 PnP

这里构造 PnP 对应关系时：

- 3D 点使用 `marker_cfg->corners_board`
- 2D 点使用 AprilTag 角点经 `undistortPoint()` 后的归一化坐标

因此求出来的是当前板在相机坐标系下的位姿，而不是 body 在相机坐标系下的位姿。

#### 第 4 步：把理论 hole 中心变到相机坐标系

求得当前板位姿后，对每个 hole 执行：

- `p_hole_cam = R_curr * hole_cfg.center_board + t_curr`

得到：

- `board_camera_centers[i]`

同时再把它投影回图像，得到：

- `board_camera_pixels[i]`

#### 第 5 步：写成带编号记录

`ensureCameraObservations()` 会逐项写入：

- `record.board_name = board_name`
- `record.hole_id = board_params.holes[i].id`
- `record.point = board_camera_centers[i]`
- `record.pixel = board_camera_pixels[i]`

最后按 `board_name, hole_id` 排序，并通过 `buildCameraObservations()` 转成 `SensorObservation`。

因此，相机侧的圆心编号直接继承当前板配置中的 hole 顺序与 hole id。

### 3.3 `lidar_to_camera` 中点对如何建立

进入 `solveLidarToCamera()` 后，开始做跨传感器 join。

#### 第 1 步：先筛共同标定板

调用 `collectCommonBoards(ldr_cfg, cam_cfg)`，只保留同时出现在：

- `ldr_cfg.boards`
- `cam_cfg.boards`

中的板。

后续 join 只允许这些共同板参与。

#### 第 2 步：把两侧记录转成 observation

- LiDAR：`buildLidarObservations()`
- Camera：`buildCameraObservations()`

#### 第 3 步：按 `board_name + hole_id` 严格 join

调用：

- `buildCorrespondences(lidar_observations, camera_observations, correspondences, &allowed_board_keys)`

join 规则是：

1. 只允许共同标定板参与
2. 只有当 `board_name` 与 `hole_id` 同时相等时
3. 才生成一条有效的 LiDAR/Camera 对应点

得到的每个 `PointCorrespondence` 包含：

- `source_point`：LiDAR 圆心 3D
- `target_point`：Camera 圆心 3D
- `target_pixel`：相机侧恢复像素

#### 第 4 步：检查最少点数

如果匹配点对数少于 3，对应的 LiDAR-Camera 组合直接跳过。

### 3.4 `lidar_to_camera` 中如何求外参

点对准备完成后，仍然调用统一的 `registerCorrespondences()`：

1. 取出 LiDAR 侧 source 点集
2. 取出 Camera 侧 target 点集
3. 调用 `estimateTransformation()` 求刚体变换
4. 计算 3D RMSE

最后得到 `T_lidar_to_camera`。

这里的 `T_lidar_to_camera` 不是通过 `T_lidar_to_body` 和 `T_cam_to_body` 链式相乘得到的，而是基于当前匹配好的共同圆心点对重新独立求解的。

### 3.5 图像侧重投影验证

`solveLidarToCamera()` 在 3D-3D 外参求出后，还会继续做一次重投影验证。

对每个带 `target_pixel` 的 correspondence：

1. 用 `T_lidar_to_camera` 把 LiDAR 圆心变到相机系
2. 用 `projectPoint()` 投影到图像平面
3. 与相机侧恢复的 `target_pixel` 比较
4. 统计 `reproj_rmse_px`

这一步不参与点对建立，只用于验证前面建立的点对与求得的外参在图像平面上是否一致。
<!--
文件：docs/sensor_to_body_and_lidar_to_camera_matching_flow.md
功能：说明传感器到车身及 LiDAR 到相机的语义匹配和求解流程。
-->
