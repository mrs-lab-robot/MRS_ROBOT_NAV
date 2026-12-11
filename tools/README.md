# 标点工具

## 浏览器标点

`map_cli_02_marking.html` 是纯前端地图标点工具，不需要安装依赖：

1. 用浏览器打开 `map_cli_02_marking.html`；
2. 加载 `maps/map_cli_02/export/map_cli_02.yaml` 和 `.pgm`；
3. 在白色自由区域点击地点，填写名称、别名和朝向；
4. 导出 `places.yaml`，覆盖
   `openflex_ws/src/openflex_integrated/openflex_nav_service/config/places.yaml`。

`map_cli_02.png` 是地图预览图，方便快速查看场地布局。

## ROS 命令行标点

`openflex_nav_service` 包内提供 `mark_places.py`：

```bash
source /opt/ros/humble/setup.bash
source ~/openflex_all/openflex_ws/install/setup.bash
ros2 run openflex_nav_service mark_places --help
```

标点时确保目标点位于白色自由区域，并与墙、桌子和机器人膨胀层保持
至少 0.7 m 距离。当前门口、工作台的点位偏近（约 0.40–0.44 m），
容易出现 `Goal is occupied`。
