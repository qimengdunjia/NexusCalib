<!--
文件：config/reference/board/README.md
功能：说明标定板 YAML 的 AprilTag、圆孔、坐标和几何约束字段。
-->

# 标定板配置说明

目录结构为 `board/<LAYOUT>/<BOARD>.yaml`。`LAYOUT` 与 `BOARD` 名称必须和相机、LiDAR 及车型配置中的引用一致。

每个文件通过 `targets` 描述一块或多块复合平面标定板，主要字段包括：

- `name`、`type`、`board_id`、`role`：标定板标识和用途。
- `physical_size`：标定板宽高，单位由主配置决定。
- `markers`：AprilTag 字典、编码尺寸、最少检测数量及各 Tag 的四角坐标。
- `markers.layout[].corners_pose.board_position`：Tag 角点在标定板坐标系中的位置。
- `markers.layout[].corners_pose.vehicle_position`：Tag 角点在车身坐标系中的参考位置。
- `features`：圆孔直径、数量以及孔中心在标定板/车身坐标系中的位置。
- `geometry_constraint`：刚体匹配允许的 RMS、内点数量和离群比例约束。

Tag 角点顺序、孔位编号和 `visible_hole_ids` 必须严格对应。修改物理尺寸或坐标后，应同时检查相机检测、LiDAR 圆心匹配和车身坐标系结果。
