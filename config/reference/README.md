<!--
文件：config/reference/README.md
功能：说明完整匿名参考配置的目录结构、加载关系和修改原则。
-->

# 匿名参考配置说明

本目录保存可公开的完整匿名 YAML 参数，不包含相机图像、LiDAR 点云或其他传感器采集数据。根目录的 `vehicle_alpha.yaml`、`vehicle_beta.yaml` 是运行入口，其同级子目录按配置加载器约定组织。

```text
config/reference/
├── vehicle_<name>.yaml       # 主配置：单位、数据根目录、输出目录、车型和会话
├── vehicle/<VEHICLE>.yaml    # 传感器清单、标定分支、数据数量和标靶布局
├── camera/<VEHICLE>/*.yaml   # 相机内参与可见标定板
├── lidar/<VEHICLE>/*.yaml    # LiDAR ROI、可见孔位和可用标定板
└── board/<LAYOUT>/*.yaml     # AprilTag、圆孔及标定板几何
```

主配置中的关键字段：

- `calibration_system.unit`：标定板几何和 LiDAR ROI 的长度单位，当前为 `mm`；加载时转换为米。
- `board_frame`：车身坐标系定义，当前约定原点为前轴中心，`+X` 向前、`+Y` 向左、`+Z` 向上。
- `data_root`：本地传感器数据根目录。根目录 `data/` 已被 Git 忽略。
- `output_root`：运行产物根目录，默认 `output/`。
- `runtime.parallel`：观测与传感器配对阶段的并行开关；`max_threads: 0` 表示由程序自动决定。
- `vehicle`、`batch`：共同决定车型配置文件及本地数据会话路径。

修改配置时应保持文件名、传感器名称、标定板名称和数据目录名完全一致。各类型的字段解释见 [车型配置](vehicle/README.md)、[相机配置](camera/README.md)、[LiDAR 配置](lidar/README.md) 和 [标定板配置](board/README.md)。
