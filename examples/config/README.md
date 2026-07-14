<!--
文件：examples/config/README.md
功能：说明本地样例配置的目录结构、数据依赖和使用方法。
-->

# 本地样例配置说明

本目录保存可公开的匿名样例 YAML，但不包含其对应的相机图像和 LiDAR 点云。`vehicle_alpha.yaml`、`vehicle_beta.yaml` 是样例入口，默认从已忽略的 `examples/data/` 读取本地数据并把结果写到 `output/`。

```text
examples/config/
├── vehicle_<name>.yaml
├── vehicle/<VEHICLE>.yaml
├── camera/<VEHICLE>/*.yaml
├── lidar/<VEHICLE>/*.yaml
└── board/<LAYOUT>/*.yaml
```

准备数据后可运行：

```bash
./run.sh build
./build/nexus_calib --config examples/config/vehicle_alpha.yaml
```

本地数据目录约定见 [`examples/data/README.md`](../data/README.md)。完整字段语义以 [`config/reference/README.md`](../../config/reference/README.md) 为准；本目录下的 [车型](vehicle/README.md)、[相机](camera/README.md)、[LiDAR](lidar/README.md) 和 [标定板](board/README.md) 说明补充样例侧约束。
