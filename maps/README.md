# 地图文件

`map_cli_02/` 是 2026-12-10 在 MRS 场地用 RTAB-Map 建图后导出的 `map_cli_02`
地图版本。

```text
map_cli_02/
├── export/map_cli_02.yaml            Nav2 2D 地图元数据
├── export/map_cli_02.pgm             2D 占据栅格地图
├── export/map_cli_02_lidar_cloud.ply LIDAR 点云预览
├── places.yaml                       语音导航命名地点表
├── map_info.yaml                     建图信息
└── test_notes.md                     现场建图与测试记录
```

`map_cli_02.db` 约 95 MB，是 RTAB-Map 定位数据库，未纳入 Git。首次使用本仓库
地图时，从机器人原位置复制：

```bash
cp ~/openflex_all/openflex_maps/map_cli_02/map_cli_02.db \
   ~/openflex_all/MRS_ROBOT_NAV/maps/map_cli_02/
```

或者直接让导航栈使用机器人原地图目录：

```bash
ros2 launch openflex_rtabmap navigation.launch.py \
  map_id:=map_cli_02 maps_root:=$HOME/openflex_all/openflex_maps
```

修改地图后，`places.yaml` 中的坐标需要重新标定；不要沿用旧地图的地点。
