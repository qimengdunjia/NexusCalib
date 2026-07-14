<!--
文件：config/reference/camera/README.md
功能：说明相机 YAML 的命名规则、内参字段和可见标定板配置。
-->

# 相机配置说明

目录结构为 `camera/<VEHICLE>/<CAMERA>.yaml`。车型名和相机名必须与车型配置及本地数据目录一致。

主要字段：

- `intrinsics.model`：当前使用 `pinhole` 模型。
- `intrinsics.camera_matrix`：相机内参 `fx`、`fy`、`cx`、`cy`，单位为像素。
- `intrinsics.distort_coeffs`：畸变参数 `k1`、`k2`、`p1`、`p2`、`k3`、`k4`、`k5`、`k6`。
- `board.<LAYOUT>`：该相机在对应标靶布局中参与检测的标定板名称列表。

内参必须与本地输入图像的分辨率和裁剪方式匹配。更换分辨率、缩放或裁剪图像后，应同步重新标定或按几何关系更新内参，并重新验证像素重投影误差。
