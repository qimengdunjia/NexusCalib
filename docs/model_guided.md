<!--
文件：docs/model_guided.md
功能：说明模型引导式 LiDAR 标定板圆心检测算法与诊断输出。
-->

# model_guided 流程简述

## 1. 入口预处理

`model_guided` 从 `LidarDetector::detect()` 进入，前置步骤如下：

1. 对原始点云做 ROI 和强度过滤，只保留标靶附近点。
2. 用 RANSAC 拟合标定板平面，并用全部内点做一次最小二乘精化。
3. 将平面内点对齐到 `Z=0` 平面，得到 `aligned_cloud`、对齐旋转 `rotation_matrix` 和原始质心 `centroid`。
4. 调用 `buildCenterExtractionContext()` 构建后续圆心提取所需上下文。

这一步会准备两类信息：

- `candidate_artifacts`：共享候选搜索产物，包含粗候选圆心、点级密度权重和搜索参数。
- `T_board_to_body`：由 pipeline 基于 marker 几何估计得到的 `board -> body` 参考刚体位姿，主要用于接口结果拼接；候选 ID 匹配本身不依赖 body 坐标系。

## 2. 共享候选搜索

共享候选搜索逻辑位于 `include/lidar_candidate_search.hpp`，主要分 4 步。

### 2.1 构建搜索计划

`buildCandidateSearchPlan()` 会生成一套统一搜索参数：

- `fit_band = 0.2 * circle_radius`，作为理论圆环带宽。
- `density_radius`，用于估计局部点密度。
- 搜索边界 `min_x/max_x/min_y/max_y`，取点云 1% 到 99% 分位数，减少离群点影响。
- 网格步长 `grid_step = 0.05 * circle_radius`，并据此确定二维采样网格尺寸。

### 2.2 构建点级密度权重

`buildDensityWeights()` 会对每个点做局部邻域统计，邻居越密，权重越小。这个权重会同时用于候选评分和后续 pose 优化，降低局部高密区域对结果的支配性。

### 2.3 网格采样粗候选圆心

`sampleCenterCandidates()` 会在整个搜索网格上逐点采样，并通过 `scoreCenterCandidate()` 对每个采样点评分。

单个候选要满足以下几何条件：

- 邻域内能找到点。
- 落在理论圆环带内的支持点数量至少为 3。
- 以候选圆心为中心的 `2/3 * circle_radius` 半径内不能有点。
- 圆环支持点的角向覆盖率至少达到三分之二；覆盖率按圆环支持点极角排序后的最大空档计算，即 `1 - max_gap / 2π`。

候选分数主要由两部分组成：

- 圆环支持点的角向覆盖率。
- 理论圆内部点的密度加权和形成的抑制项。

如果候选不满足上述条件，会按原因计入诊断统计，例如 `no_neighbor_centers`、`insufficient_ring_centers`、`inner_core_occupied_centers` 和 `sector_coverage_failed_centers`。

### 2.4 候选去重与保留

`selectTopCandidates()` 会把粗候选按分数排序后筛选出一批可用候选：

1. 先保留高分候选池，减少全量网格噪声对去重的影响。
2. 以 `2 * circle_radius` 为基础半径做贪心去重。
3. 若候选数量不足，则扩大候选池、放宽 NMS 半径，并补充剩余的不重复网格点。

最终保留数量由 `required_center_count` 决定；上层传入的是 `visible_hole_ids` 裁剪后的运行时必需孔数，因此候选搜索本身支持部分孔可见的场景。

候选搜索完成后，`LidarDetector::buildCenterExtractionContext()` 会额外保存一张二维候选点图片：

- `3_candidate_centers_2d.bmp`：在对齐后的标定板二维平面上绘制所有通过几何筛选、尚未 NMS 的 `raw_candidates`，图片中只包含候选圆心点，不叠加点云、坐标轴或文字。

## 3. 理论孔位模板

进入 `src/lidar_algo_model_guided.cpp` 后，会先读取理论圆半径 `circle_radius` 并做基础校验：

- 孔位集合不能为空。
- 圆半径必须大于 0。

真正参与后续 pose-only 优化和最终输出的模板点顺序，不直接来自 `params.holes` 原始顺序，而是在初始化匹配后由 `matched_hole_ids` 回查得到。

## 4. 初始 pose 求解

`model_guided` 的核心是先求整块板在对齐平面中的二维刚体位姿 `Pose2D(theta, tx, ty)`。初始化入口是 `buildCandidatePoseFromBoardMatch()`。

它的过程如下：

1. 将共享候选搜索得到的 aligned 2D 候选圆心，通过 `transformAlignedPointToOriginal()` 回投到原始 LiDAR 3D；这些候选此时只有几何位置，还没有稳定的 `hole_id`。
2. 调用 `selectBestBoardCandidate()`，把这些候选点作为单板检测结果参与一次初始化用的整组匹配。
3. 匹配时使用如下配置：
   - `prefer_direct_order = false`
   - `enforce_final_rmse_gate = false`
   - `enable_isometry_prune = false`
   - `enable_subset_distance_prune = false`
4. 单板匹配内部先按 `hole.id` 升序构造模板点和 `model_ids`，再生成 `model_to_det` 候选，其中 `model_to_det[j]` 表示第 `j` 个模板孔对应第几个检测候选。
5. 每个候选会通过 `evaluateBoardCandidate()` 展开成 `matched_lidar / matched_hole_ids / model_to_det`：按 `model_ids[j]` 写入 `hole_id`，按 `model_to_det[j]` 取对应的 LiDAR 候选圆心。
6. 候选还会经过 `passesVerticalHoleIdGate()`：要求最小 `hole_id` 对应的 LiDAR 点 `z` 高于最大 `hole_id` 对应的 LiDAR 点 `z`，用于排除明显上下颠倒的排列。
7. 若当前板名能解析出主方位，还会启用 LiDAR 原始坐标系下的左右顺序约束：根据 `front/rear/back/left/right` 推导 board `+x` 在 LiDAR 坐标系中的方向，并要求 board 坐标 `x` 更大的孔在 LiDAR 点集中沿该方向的投影也更大。该约束只使用 `board_name`、LiDAR 原始坐标和 `hole.center_board`，不使用 `T_board_to_body` 或 `hole.center_body`。
8. 初始化阶段关闭最终 RMSE 门槛与距离剪枝，只按 `board_rmse -> signature_cost -> is_direct` 对候选排序并选择最优解；这个结果确定了初始 pose 下参与匹配圆心的 `hole_id` 语义。
9. 根据 `matched_hole_ids` 回查 `params.holes` 中对应的 `hole.center_board.xy`，构造原始 board 二维模板 `base_model_pts`。
10. 根据 `model_to_det` 取出与 `matched_hole_ids` 同索引对齐的候选圆心，构造 `observed_pts`。
11. 调用 `selectInitialPoseVariant()` 枚举 `identity / mirror_x / mirror_y / rotate_180` 四种板内模板方向；每个方向都会先变换 `base_model_pts`，再调用 `estimateRigid2D()` 估计二维刚体变换。
12. 每个方向变体都用“同一个 `hole_id` 的 pose 圆心到对应候选圆心”的 RMSE 和最大误差评分，排序优先级是 `rmse -> max_error -> variant`。这一步保证初始 pose 生成的圆心仍然靠近前面已绑定同一 `hole_id` 的候选圆心，避免仅靠普通二维旋转把上下或左右关系翻到另一个候选附近。
13. 如果最优方向变体的 RMSE 超过 `max(0.05m, 0.75 * circle_radius)`，初始化会以 `initial_pose_candidate_correspondence_mismatch` 失败，防止错误 ID 继续进入 pose-only 优化。
14. 初始化匹配得到的 `matched_hole_ids` 与最优方向变体后的 `matched_model_pts` 会一起传递给后续优化和最终输出，用于保持最终圆心 ID 与初始化候选 ID 一致。

完成初始化后，`detectByModelGuided()` 会调用 `estimatePoseOffsetToCandidates()` 估计该初始值相对候选圆心集合的典型偏差。这个量现在只用于诊断日志，不再驱动后续采样策略。

## 5. 固定支持点 pose-only 全局优化

确定初始 pose 后，`optimizePoseByFrozenSupports()` 会做整板级联合优化。优化变量始终只有 3 个：

- 旋转角 `theta`
- 平移 `tx`
- 平移 `ty`

当前版本的关键点是：**支持点样本只固定一次，后续所有迭代都在这批固定样本上优化 pose，不再重采样。**

### 5.1 固定支持点采样

`collectFrozenSupportsForPose()` 会按初始化 pose 为每个理论孔收集一批固定样本，规则如下：

1. 用 pose 把每个理论孔投到对齐平面，得到当前固定采样的 `anchor center`。
2. 以 `search_radius = 2 * circle_radius` 为固定半径做邻域查询。
3. 对邻域点计算相对 `anchor center` 的极角 `angle` 与距离 `distance_to_anchor_center`。
4. 把角度离散成 `bin_count = 24` 个 bin。
5. 每个 bin 中按 `distance_to_anchor_center` 升序保留最近的 `top_k_per_bin = 3` 个点。
6. 汇总为该孔的固定支持点样本。

这一版不做“全局唯一归属”。同一个点允许被多个孔同时选中，目标是先在固定样本上把 pose 优化稳定，再观察是否需要额外去重。

固定样本中只保存这些固定信息：

- `point_index`
- `density_weight`
- `bin_index`
- `angle`
- `distance_to_anchor_center`

### 5.2 在固定样本上评估 pose

`evaluateFrozenSupportsAtPose()` 会在同一批固定样本上，用当前 trial pose 重新计算 live 圆心与径向残差。这些统计用于日志、线搜索接受和最终结果有效性检查；其中线搜索阶段只比较同一批固定样本上的 `total_cost` 是否下降，并要求统计量有限且 `inlier_count > 0`，逐孔 coverage 只在需要完整统计时计算：

- `total_cost`：主优化目标。它是所有支持点径向残差的加权平方和，权重同时包含密度权重与 Huber 鲁棒权重。
- `rmse`：全部支持点的未加权径向 RMSE，用于直观观察拟合误差，不直接参与法方程求解。
- `supported_hole_count`：至少拥有一个有效固定样本的孔数。
- `per_hole_support_count / per_hole_rmse / per_hole_coverage`：逐孔拟合统计。
- `per_hole_nonempty_bin_count / per_hole_neighbor_count`：逐孔采样分布统计。
- `bin_count / top_k_per_bin / search_radius`：当前固定采样配置。

### 5.3 建立法方程并执行单层 pose 优化

`buildFrozenSupportNormalEquation()` 会针对 5.2 中同一套固定样本与 live residual，对 `(theta, tx, ty)` 累积雅可比并形成一个 `3x3` 法方程。`optimizePoseByFrozenSupports()` 在此基础上做单层迭代：

1. 先固定整板支持点样本，并检查样本总数、有效孔数与统计量是否可用。
2. 之后每轮迭代都在同一批固定样本上重算 live 圆心、live residual 与法方程。
3. 对 `alpha in {1.0, 0.5, 0.25, 0.1}` 做线搜索。
4. **接受条件只看同一批固定样本上的 `total_cost` 是否下降。**
5. 接受更新后减小阻尼，拒绝更新时增大阻尼。

默认配置为：

- `search_radius = 2 * circle_radius`
- `bin_count = 24`
- `top_k_per_bin = 3`
- `robust_delta = fit_band`
- `max_iters = 8`

### 5.4 优化退出条件

满足以下任一条件时，单层优化会提前结束：

- 当前步长已经很小。
- 同一批固定样本上的 `total_cost` 改善小于阈值。
- 阻尼持续增大后仍无法接受更新。

## 6. 统一输出圆心

`buildDetectedCentersFromPose()` 会根据最终 pose 批量生成圆心：

1. 根据最终 pose 重新计算所有理论孔的 live 圆心。
2. 将这些点从对齐平面坐标系回投到原始 LiDAR 坐标系。
3. 直接写入 `detected_centers`。

这一步的几个实现特征：

- 最终圆心始终来自 final pose 下的 live 模板投影，而不是固定采样时缓存的 anchor center。
- `matched_model_pts` 与 `matched_hole_ids` 都来自初始化匹配结果，二者按相同索引一一对应；其中 `matched_model_pts` 已应用初始化阶段选出的模板方向变体。
- 输出时同时写入 `detected_centers` 与 `detected_hole_ids`，其中 `detected_hole_ids[i] = matched_hole_ids[i]`，最终 ID 沿用初始化匹配语义。
- 如果最终 live 圆心数量与 `matched_hole_ids` 数量不一致，会记录 `matched_hole_id_count_mismatch` 并拒绝该结果。
- 即使某个孔支持点较少，只要整体 pose 仍成立，仍会输出该孔圆心及其对应的 `hole_id`。

同时流程会保存调试产物：

- `3_candidate_centers_2d.bmp`：共享候选搜索阶段的二维候选圆心点图。
- `model_guided_4_initial_pose_supports.pcd`：固定支持点样本，以及初始 pose 下的圆心 marker。
- `model_guided_5_final_pose_centers.pcd`：基于 final pose 的彩色圆心 marker。

## 7. pipeline 中的 hole_id 绑定

`detectByModelGuided()` 现在返回两组对齐结果：`detected_centers` 与 `detected_hole_ids`。最终写入 `MatchedCenterRecord.hole_id` 的 ID 不再由 pipeline 二次单板匹配推断，而是直接使用检测阶段显式输出的 `detected_hole_ids`。

这一步的流程如下：

1. pipeline 在每块板检测前先加载该板配置；如果当前 LiDAR 配置了 `visible_hole_ids`，`applyVisibleHoleSelection()` 会按 `visible_hole_ids` 的配置顺序裁剪并重排 `board_params.holes`，同时把运行时必需孔数设置为可见孔数量；未配置时按全孔可见处理。
2. `model_guided` 按第 6 节的顺序输出 `board_lidar_centers` 与 `board_lidar_hole_ids`。
3. 若 `board_lidar_centers.size() == board_lidar_hole_ids.size()`，pipeline 会把该检测标记为 `has_direct_hole_ids = true`；若数量不一致，该板结果会被拒绝，不再 fallback 到二次匹配。
4. 在 `hole_assignment` 阶段，`has_direct_hole_ids = true` 的检测结果会直接生成 `MatchedCenterRecord`：`lidar` 来自 `detected_centers[i]`，`hole_id` 来自 `detected_hole_ids[i]`。
5. `body` 参考点通过 `hole_id` 回查当前板的 `HoleConfig::center_body`，不按 vector 下标取，避免 `visible_hole_ids` 顺序或 YAML 布局顺序影响 ID 解释。
因此，在完整 `model_guided` 输出路径上，最终 LiDAR 圆心 ID 的来源是初始化匹配建立的模板 ID 语义，并由 `matched_hole_ids -> detected_hole_ids -> MatchedCenterRecord.hole_id` 显式传递。pipeline 不再依赖 `prefer_direct_order` 或 `hole.id` 升序 direct-order 来重新解释圆心顺序。

对于 `front_standing_board` 这类左右对称板，单板候选匹配阶段会结合距离签名、单板 RMSE、`passesVerticalHoleIdGate()` 和 LiDAR 原始坐标系左右顺序 gate 来建立初始 `hole_id` 语义；进入二维初始 pose 阶段后，会额外枚举 `mirror_x / mirror_y / rotate_180` 等模板方向变体，并按同 ID 候选误差选择最优 pose。这样即使 board 坐标轴与 LiDAR 对齐平面坐标轴存在镜像关系，初始 pose 生成的圆心也会继续贴近同一 `hole_id` 的候选圆心。

## 8. 返回结果

`detectByModelGuided()` 的有效性检查只保留当前仍在生效的三项：

- `optimization.diverged == false`
- `optimization.stats.inlier_count > 0`
- `optimization.stats.supported_hole_count >= visible_hole_ids` 裁剪后的运行时必需孔数

只要满足这三个条件，就会接受优化结果、统一输出 final pose 对应的全部圆心，并额外记录 `global_rmse_m`、`supported_holes`、`inlier_points` 等调试日志；这些日志字段仅用于观测，不再承担额外的结果验收门槛。最终返回条件仍然是 `detected_centers` 非空。

## 9. 一句话总结

`model_guided` 的核心流程是：先做共享候选搜索，再通过单板匹配建立候选圆心与 `hole_id` 的对应关系，并用 LiDAR `z` 上下顺序和 LiDAR 原始坐标系左右顺序过滤明显颠倒或左右翻转的初始匹配；随后枚举板内模板方向变体，选择同 ID pose 圆心最贴近候选圆心的初始 pose；之后按初始化得到的 `matched_model_pts / matched_hole_ids` 固定一次支持点样本，并在这批固定样本上做 pose-only 优化；最后按 final pose 批量输出圆心，同时输出与圆心一一对应的初始化 `matched_hole_ids`。pipeline 对这类显式 ID 结果直接生成 `MatchedCenterRecord`，不再二次 direct-order 匹配。
<!--
文件：docs/model_guided.md
功能：说明模型引导式 LiDAR 标定板圆心检测算法与诊断输出。
-->
