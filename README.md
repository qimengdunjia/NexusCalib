<!--
文件：README.md
功能：提供 NexusCalib 中文项目说明、快速开始、数据契约、精度解释和隐私边界。
-->

# NexusCalib

NexusCalib 是一个基于 C++17 的多传感器外参标定工具，支持 LiDAR 到相机、LiDAR 到车身和相机到车身的标定流程。仓库提供两套完整匿名参考配置和本地样例目录契约，但不跟踪或上传相机图像、LiDAR 点云等传感器采集数据。

[English README](README_EN.md)

## 特性

- 纯 C++17 核心实现，依赖 Eigen3、yaml-cpp 和 AprilTag。
- 多标定板、多相机和多 LiDAR 配置加载。
- 基于标定板孔位几何的 LiDAR 圆心检测与匹配。
- LiDAR 锚定的多板全局 PnP 和外参结果输出。
- 确定性选择输入文件，适合 CI 和基线回归。
- 提供 GCC/Clang CI、CTest、CodeQL 和公开内容扫描。

## 快速开始

Ubuntu 22.04/24.04 可安装：

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake libeigen3-dev libyaml-cpp-dev libapriltag-dev
```

构建并执行单元测试：

```bash
./run.sh check
```

`check` 在未检测到本地传感器数据时会跳过样例回归；数据齐全时会继续验证两套匿名配置及 RMSE 基线。

也可以分别构建和运行：

```bash
./run.sh build
./build/nexus_calib --help
./build/nexus_calib --version
./build/nexus_calib --config examples/config/vehicle_alpha.yaml
./build/nexus_calib examples/config/vehicle_beta.yaml
```

运行时环境变量统一为：

```bash
NEXUS_CONFIG=examples/config/vehicle_beta.yaml ./run.sh run
NEXUS_LOG_LEVEL=debug ./run.sh run
NEXUS_LOG_COLOR=0 NEXUS_LOG_TIMESTAMP=0 ./run.sh run
```

## 匿名配置

- `config/reference/`：两套车型的完整匿名参考配置，保留相机内参、LiDAR ROI、传感器清单、孔位和标靶布局的有效数值。
- `examples/config/`：指向本地样例数据目录的匿名配置，相机内参与 `config/reference/` 中对应参考值一致。
- `config/reference/` 和 `examples/config/` 各层级的 `README.md`：说明主配置、车型、相机、LiDAR 和标定板 YAML 的字段约定。
- `VEHICLE_ALPHA` 和 `VEHICLE_BETA`：两套互不关联的匿名车型标识。
- `LAYOUT_A` 和 `LAYOUT_B`：两套匿名标靶布局。
- `SESSION_001`：每套车型的本地样例会话标识。

## 坐标系与单位

车身坐标系采用右手系，原点为前轴中心：

- `+X`：车辆前进方向。
- `+Y`：车辆左侧。
- `+Z`：车辆上方。

YAML 中标靶几何和 LiDAR ROI 使用毫米；加载时由 `unit: mm` 转换为米。PCD 点坐标、输出平移和 RMSE 使用米。图像坐标及重投影 RMSE 使用像素。

## 数据格式

传感器数据不纳入版本控制。请在本地按以下目录准备数据，具体说明见 [`examples/data/README.md`](examples/data/README.md)：

目录结构：

```text
examples/data/<vehicle>/SESSION_001/
├── images/<camera>/000.bmp
└── pcd/<lidar>/000.pcd
```

- BMP：24 位 RGB。程序会按文件名排序并选择第一张图片；当前版本 `use_image_num` 仅允许为 `1`。
- PCD：支持 ASCII 和 binary；至少包含 `x/y/z`，`intensity` 可选。建议仅准备标定所需字段，避免复制无关采集信息。
- `use_pcd_num`：按排序结果读取前 N 个点云并合并。

根目录 `data/` 与 `examples/data/` 下的本地图像、点云及其他采集文件均已加入 `.gitignore`。请勿使用强制添加方式提交这些文件。

## 输出

默认输出到 `output/<vehicle>/SESSION_001/`：

- `extrinsics/extrinsics_<lidar>_to_<camera>.txt`：4×4 外参、匹配点数、三维 RMSE 和像素重投影 RMSE。
- `visualization/`：非计时模式下的检测和投影诊断图。
- `global/`：融合到车身坐标系的点云结果。

`examples/baselines.yaml` 保存与指定本地样例数据对应的 RMSE 基线和容差。`tools/verify_baseline.py` 会检查外参文件存在、RMSE 为有限值且处于容差内；更换数据后应重新验证或更新基线。

## 精度解释

三维 RMSE 反映匹配孔位经外参变换后的空间残差；像素 RMSE 反映恢复圆心或 Tag 角点的重投影残差。它们用于检测数据、内参、ROI 或算法变化引起的回归，不等同于整车系统最终精度承诺。应结合标靶布置、距离、视场覆盖和独立验证集解释。

## 限制

- 当前版本不实现多图聚合，`use_image_num` 必须为 `1`。
- 仓库不分发样例传感器数据，样例运行和 RMSE 回归需要使用者在本地准备匹配数据。
- LiDAR ROI 与标靶布局强相关，迁移到新平台时必须重新配置并验证。
- 图像模型当前以配置中的 pinhole 和畸变参数为准。

## 可选 Python 工具

主流程不依赖 Python。可视化工具可选安装：

```bash
python3 -m pip install -r requirements-tools.txt
python3 tools/visual.py output/VEHICLE_ALPHA/SESSION_001/global/global_fused_body.pcd
```

## 隐私声明

本公开仓库不跟踪或上传相机图像、LiDAR 点云及其他传感器采集数据，也不包含设备序列号、厂商、采集人员、采集时间、内部项目代号或匿名映射关系。提交前应执行公开内容扫描，并确认本地数据目录仍处于忽略状态。

## 贡献与许可证

贡献流程见 [CONTRIBUTING.md](CONTRIBUTING.md)，安全问题见 [SECURITY.md](SECURITY.md)。项目采用 [Apache License 2.0](LICENSE)。
