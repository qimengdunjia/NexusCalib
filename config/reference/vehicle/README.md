<!--
文件：config/reference/vehicle/README.md
功能：说明车型 YAML 中的传感器清单、标定分支和样本数量配置。
-->

# 车型配置说明

每个 `<VEHICLE>.yaml` 对应主配置中的 `vehicle` 字段，并负责组合一套车型需要加载的传感器与标靶。

主要字段：

- `sensor.lidar`：启用的 LiDAR 名称；每个名称必须存在对应的 `../lidar/<VEHICLE>/<LIDAR>.yaml`。
- `sensor.camera`：启用的相机名称；每个名称必须存在对应的 `../camera/<VEHICLE>/<CAMERA>.yaml`，并与本地 `images/<CAMERA>/` 目录同名。
- `calibration.branches`：启用的标定流程，当前支持 `lidar_to_camera` 和 `sensor_to_body`。
- `calibration.use_image_num`：每路相机读取的图像数量；当前实现要求为 `1`。
- `calibration.use_pcd_num`：每路 LiDAR 按文件名排序后合并的 PCD 数量，必须大于 `0`。
- `calibration.target`：启用的标靶布局名称，例如 `LAYOUT_A`、`LAYOUT_B`。

注释掉的传感器不会加载。启用新传感器前，应同时准备传感器 YAML、本地数据目录以及与目标布局一致的标定板配置。
