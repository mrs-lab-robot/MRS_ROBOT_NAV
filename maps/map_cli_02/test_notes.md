# map_cli_02 建图记录

- 日期：2026-12-10
- 建图方式：openflex_rtabmap 0.2.0，RTAB-Map，纯雷达模式（sensor_mode=lidar）
- 地图数据库：map_cli_02.db（91 MB，184 个优化位姿）
- 2D 地图：export/map_cli_02.yaml + map_cli_02.pgm
- 分辨率：0.05 m，尺寸 521 x 280（约 26.1 m x 14.0 m）
- 像素占比：占用 7.1%，自由 14.3%，未知约 78.6%
- 3D 点云：export/map_cli_02_lidar_cloud.ply（约 20.9 万点）
- 操作方式：RViz Swerve Base Control 面板，鼠标按住方向按钮
- 用户确认已走完场地

## 已知问题

- 关停时 Livox 驱动退出码 -7，属于 SDK deinit 行为，RTAB-Map 已正常保存数据库。
- 纯雷达模式仍有视觉特征警告；不影响 2D 导航。
- 地图未知区域较多，导航时优先在白色自由区域选目标。

## 下一步

1. 启动 navigation.launch.py 验证大图导航。
2. 测试近处目标、跨区域目标、取消、避障停车。
3. 地图编辑标注禁行区。
4. 配置命名地点，接入语音 go_to/nav_status/nav_cancel。

## 导航测试结果（2026-12-10）

用户确认全部通过，包括单目标、Waypoints 多点路线、Cancel/Pause/Resume 等。
