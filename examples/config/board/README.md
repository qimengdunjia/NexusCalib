<!--
文件：examples/config/board/README.md
功能：说明本地样例标定板 YAML 的复用边界和一致性要求。
-->

# 样例标定板配置说明

目录结构为 `board/<LAYOUT>/<BOARD>.yaml`，字段定义与 [`config/reference/board`](../../../config/reference/board/README.md) 相同。

样例配置中的 Tag 编号、角点顺序、圆孔编号和物理尺寸必须与现场使用的标定板一致。若本地数据使用不同标定板，应复制一套新的布局名称，并同步更新车型、相机和 LiDAR YAML，避免覆盖参考配置。
