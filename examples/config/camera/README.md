<!--
文件：examples/config/camera/README.md
功能：说明本地样例相机 YAML 与输入图像的匹配要求。
-->

# 样例相机配置说明

目录结构为 `camera/<VEHICLE>/<CAMERA>.yaml`，字段定义与 [`config/reference/camera`](../../../config/reference/camera/README.md) 相同。

样例相机内参必须匹配本地 BMP 的实际分辨率、缩放和裁剪方式。不要仅替换图像文件而继续沿用不匹配的 `fx/fy/cx/cy` 或畸变参数；更换图像来源后应重新验证 AprilTag 检测和像素重投影 RMSE。
