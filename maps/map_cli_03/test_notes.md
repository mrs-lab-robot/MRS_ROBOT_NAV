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

## 定位与已知问题

- 默认启动导航会运行自动全局雷达重定位（2D 距离场 + 射线可见性 + 3D 点云
  重排/细化），无需再手工设置初始位姿；2026-12-19 已在起点和门口连续重启验证。
- 门口区域 2D 占据栅格与实时扫描存在一定重影，2D 端点验证约 0.78–0.86；
  当前定位由 3D 点云细化补偿，后续建议重新建图或核查 2D/3D 对齐。
- 工作台原标点离障碍 0.07 m，已移到 (-0.643, -1.014)，离障约 0.70 m。
