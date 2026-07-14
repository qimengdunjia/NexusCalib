<!--
文件：examples/config/lidar/README.md
功能：说明本地样例 LiDAR YAML 与输入点云的匹配要求。
-->

# 样例 LiDAR 配置说明

目录结构为 `lidar/<VEHICLE>/<LIDAR>.yaml`，字段定义与 [`config/reference/lidar`](../../../config/reference/lidar/README.md) 相同。

本地 PCD 至少需要 `x/y/z` 字段，`intensity` 可选。`Distance_filter` 必须覆盖实际标靶点云，`visible_hole_ids` 必须与当前视角可见孔位一致；更换点云、标靶位置或 LiDAR 安装位姿后应重新配置并验证。
