# map_cli_03 建图记录

- 日期：2026-12-17
- 建图方式：openflex_rtabmap 0.2.0，RTAB-Map，纯雷达模式（sensor_mode=lidar）
- 地图数据库：map_cli_03.db（约 115 MB，265 个优化位姿）
- 2D 地图：export/map_cli_03.yaml + export/map_cli_03.pgm
- 分辨率：0.05 m，尺寸 540 x 284
- 3D 点云：export/map_cli_03_lidar_cloud.ply（约 22.8 万点）
- 操作方式：RViz Swerve Base Control 面板，鼠标按住方向按钮
- 地点表：places.yaml（起点、门口、工作台、工位）
- 数据库备份：~/openflex_map_backups/map_cli_03.db

## 已知问题

- 雷达定位需要在启动导航后设置初始位姿；否则 RTAB-Map 可能停在 searching，
  RViz 显示在 map 原点而实际机器人不在原点。
- 工作台原标点离障碍 0.07 m，已移到 (-0.643, -1.014)，离障 0.70 m。
