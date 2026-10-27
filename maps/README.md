# Odin 比赛地图

当前地图：`field_v2_20261024`。

- `native.bin`：原生重定位。
- `navigation_ground_continuous/navigation.yaml` 与 `navigation.pgm`：当前导航栅格。
- `waypoints.yaml`：配套六点路线，地图路径相对于本文件。

大型 BIN、PLY 和地形 CSV 保存在本机数据目录中，Git 管理地图配置、导航栅格、航点及说明。部署到另一台主机时，同时复制本地图目录中的大型文件。原始文件仍位于 `~/odin_3d_maps/field_v2_20261024`。
