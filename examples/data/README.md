<!--
文件：examples/data/README.md
功能：说明只保存在本地的相机图像与 LiDAR 点云目录契约。
-->

# 本地传感器数据目录

本目录仅用于存放本地样例传感器数据。除本说明文件外，其余内容均被 `.gitignore` 排除，不应提交或上传。

```text
examples/data/<VEHICLE>/<SESSION>/
├── images/<CAMERA>/
│   └── 000.bmp
└── pcd/<LIDAR>/
    ├── 000.pcd
    └── ...
```

数据要求：

- 图像使用 24 位 BMP，并与相机 YAML 的分辨率和内参匹配。
- PCD 支持 ASCII 或 binary，至少包含 `x/y/z` 字段，`intensity` 可选。
- 程序按文件名排序；当前每路相机读取第一张图像，每路 LiDAR 读取车型 YAML 中 `use_pcd_num` 指定数量的点云。
- `<VEHICLE>`、`<SESSION>`、`<CAMERA>` 和 `<LIDAR>` 必须与对应 YAML 名称完全一致。

提交前可执行以下命令确认数据仍被忽略：

```bash
git status --ignored --short examples/data
git check-ignore -v examples/data/<VEHICLE>/<SESSION>/images/<CAMERA>/000.bmp
```
