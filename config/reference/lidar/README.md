<!--
文件：config/reference/lidar/README.md
功能：说明 LiDAR YAML 的 ROI、平面拟合、可见孔位和标定板字段。
-->

# LiDAR 配置说明

目录结构为 `lidar/<VEHICLE>/<LIDAR>.yaml`。车型名和 LiDAR 名必须与车型配置及本地 `pcd/<LIDAR>/` 数据目录一致。

主要字段：

- `plane_fit_distance_threshold`：RANSAC 平面拟合内点距离阈值，单位固定为米。
- `Distance_filter.<LAYOUT>.<BOARD>`：标定板 ROI，包含 `x_min/x_max/y_min/y_max/z_min/z_max`；单位由主配置的 `calibration_system.unit` 决定。
- `visible_hole_ids.<LAYOUT>.<BOARD>`：当前 LiDAR 实际可见并参与匹配的圆孔编号，顺序应与几何配置保持一致。
- `board.<LAYOUT>`：该 LiDAR 在对应布局中启用的标定板列表。

ROI 与车辆坐标系、雷达安装位姿和标靶摆放强相关。复制到新平台后必须基于本地点云重新设置，不能直接把参考数值当作通用参数。
