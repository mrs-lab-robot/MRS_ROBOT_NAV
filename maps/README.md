# 地图文件

## 当前主地图：`map_cli_03/`

2026-12-17 在 MRS 场地用 RTAB-Map 纯雷达模式建图并导出：

```text
map_cli_03/
├── export/map_cli_03.yaml            Nav2 2D 地图元数据
├── export/map_cli_03.pgm             2D 占据栅格地图（540 x 284，0.05 m）
├── export/map_cli_03.png             预览图
├── export/map_cli_03_lidar_cloud.ply 3D 激光点云（约 22.8 万点，全局定位 3D 细化使用）
├── places.yaml                       语音导航命名地点表
├── map_info.yaml                     建图信息（sensor_mode: lidar）
└── test_notes.md                     现场建图与测试记录
```

`map_cli_03.db` 约 115 MB，是 RTAB-Map 定位数据库，未纳入 Git。首次使用本仓库
地图时，从机器人原位置复制：

```bash
cp ~/openflex_all/openflex_maps/map_cli_03/map_cli_03.db \
   ~/openflex_all/MRS_ROBOT_NAV/maps/map_cli_03/
```

或者直接让导航栈使用机器人原地图目录：

```bash
ros2 launch openflex_rtabmap navigation.launch.py \
  map_id:=map_cli_03 maps_root:=$HOME/openflex_all/MRS_ROBOT_NAV/maps \
  start_base:=false
```

## 历史地图：`map_cli_02/`

2026-12-10 导出的旧版地图，坐标和地点表与 `map_cli_03` 不同，保留用于对照
历史记录。切换地图时必须同步使用该地图目录下的 `places.yaml`，不要把旧坐标
混用到新地图。

修改地图后，所有 `places.yaml` 坐标都需要重新标定；不要沿用旧地图的地点。
定位相关文档见 [`docs/localization.md`](../docs/localization.md) 和
[`docs/global-localization-proposal.md`](../docs/global-localization-proposal.md)。
