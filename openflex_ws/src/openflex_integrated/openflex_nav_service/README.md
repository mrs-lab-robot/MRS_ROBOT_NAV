# openflex_nav_service

OpenFlex 命名地点导航任务服务。语音应用只发送地点名，本服务负责调用 Nav2
`navigate_to_pose` action，**不直接发布 `/cmd_vel`**。

## 接口

Unix socket 上的 HTTP JSON，默认建议路径：

```text
~/openflex_all/.runtime/nav-service.sock
```

| 方法 | 路径 | 说明 |
| --- | --- | --- |
| GET | `/status` | 是否就绪、当前任务、阶段、剩余距离、地点列表 |
| GET | `/places` | 地点表 |
| GET | `/health` | 进程健康 |
| POST | `/goto` | `{request_id, place}` 或 `{request_id, x, y, yaw}` |
| POST | `/cancel` | `{request_id}`；`null` 表示当前任务 |

`/goto` 立即返回 `accepted`，由后台 action 反馈更新状态。同一时间只允许一个导航任务。

## 启动

先启动导航栈（例如 `openflex_rtabmap navigation.launch.py`），再启动本服务：

```bash
source /opt/ros/humble/setup.bash
source ~/openflex_all/openflex_ws/install/setup.bash
ros2 launch openflex_nav_service nav_service.launch.py \
  places_file:="$HOME/openflex_all/openflex_ws/src/openflex_integrated/openflex_nav_service/config/places.yaml"
```

也可以用 `ros2 run` 直接指定参数。`socket_path` 父目录必须存在、属于当前用户且权限为 0700。

## 地点表

复制 `config/places.example.yaml` 为 `config/places.yaml`，现场用 RViz 的
Nav2 Goal 选点，记录 `map` 坐标和朝向（弧度），填入地点表。

也可以不启动机器人，直接用导出的 2D 地图离线点选：

```bash
python3 tools/mark_places.py \
  --map-yaml ~/openflex_all/openflex_maps/map_cli_02/export/map_cli_02.yaml \
  --names 门口 茶水间 会议室 \
  --out config/places.yaml \
  --heading
```

按提示依次点击每个地点：先点位置，再点朝向。没有 `--heading` 时到达朝向默认为 0。
点击白色自由区域；墙、桌子和未知区域会在终端给出警告。

## 状态阶段

`idle`、`accepted`、`navigating`、`cancelling`、`completed`、`failed`、`cancelled`。

## 安全边界

- 只通过 Nav2 action 导航，速度、避障、碰撞监控仍由 Nav2 负责；
- 不启动导航栈，不改变控制器；
- 地图未加载、定位未就绪、目标不可达时返回 `not_ready` / `failed`；
- 导航不是急停，异常时使用硬件急停。
