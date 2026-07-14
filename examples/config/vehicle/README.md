<!--
文件：examples/config/vehicle/README.md
功能：说明本地样例车型 YAML 与传感器数据目录的对应关系。
-->

# 样例车型配置说明

车型 YAML 决定当前样例启用哪些相机、LiDAR、标定分支和标靶布局。字段定义与 [`config/reference/vehicle`](../../../config/reference/vehicle/README.md) 相同。

使用时重点确认：

- `sensor.camera` 中的每个名称都有本地 `examples/data/<VEHICLE>/<SESSION>/images/<CAMERA>/` 目录。
- `sensor.lidar` 中的每个名称都有本地 `examples/data/<VEHICLE>/<SESSION>/pcd/<LIDAR>/` 目录。
- `use_image_num` 当前必须为 `1`，`use_pcd_num` 不得超过实际准备的点云数量。
- `target`、相机 `board` 和 LiDAR `board` 三处启用的布局应保持一致。
