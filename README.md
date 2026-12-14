# MRS_ROBOT_NAV — 天智导航仓

本仓库是 MRS“天智”双臂轮式机器人导航功能的独立仓库，代码从主仓
`mrs-lab-robot/MRS_ROBOT` 的 `future/nav` 分支（迁移时提交 `5551660`）
整体迁出，避免导航改动与主仓的整机控制、VR、语音分支互相污染。

- 仓库位置：`~/openflex_all/MRS_ROBOT_NAV`
- 同级语音仓：`~/openflex_all/MRS_ROBOT_voice`
- 远程仓库：`git@github.com:mrs-lab-robot/MRS_ROBOT_NAV.git`（`main` 已推送）

主仓 `main`、`future/vr/model_alignment` 等其他分支未做改动；`future/nav`
分支保留为历史存档，后续导航开发统一在本仓库进行。

`openflex_rtabmap_ws/src/openflex_rtabmap` 的源码同时来自原独立仓
`~/openflex_rtabmap_ws`（提交 `8d353bc`）；原仓已删除，后续统一使用本仓库。

## 目录结构

```text
openflex_ws/src/openflex_integrated/openflex_nav_service/
    命名地点导航任务服务（Unix socket HTTP JSON），调用 Nav2 NavigateToPose
openflex_rtabmap_ws/src/openflex_rtabmap/
    OpenFlex RTAB-Map / Nav2 导航栈（建图、定位、规划、控制、碰撞监控）
maps/map_cli_02/
    现场地图的 2D 导出、LIDAR 点云、places.yaml 和建图记录
    map_cli_02.db 约 95 MB，未纳入 Git；使用前从机器人原位置复制
tools/
    浏览器地图标点工具、地图预览图和地点安全距离检查 check_places.py
scripts/
    build.sh / start_nav.sh / check_nav.sh
host/
    主仓 GUI 的桌面启动脚本、.desktop 文件和 CAN 免密 helper 参考版本
docs/navigation-roadmap.md
    导航阶段任务规划
docs/voice-navigation.md
    语音导航启动顺序、指令、异常分支和联调清单
```

## 环境依赖

- Ubuntu 22.04 + ROS 2 Humble
- 主仓 `openflex_all/openflex_ws` 已安装的机器人驱动、消息和控制接口
- Nav2、RTAB-Map、`openflex_rtabmap` 依赖的 ROS 包
- `openflex_nav_service` 只依赖 `rclpy`、`nav2_msgs`、`action_msgs`、PyYAML

构建前先加载主仓和系统环境：

```bash
source /opt/ros/humble/setup.bash
source ~/openflex_all/openflex_ws/install/setup.bash
```

`colcon` 的 Python 包构建要求 `setuptools<80`。如果出现
`option --uninstall not recognized` 或 `canonicalize_version()` 报错，执行：

```bash
pip3 install --user "setuptools<80" "packaging>=24"
```

单独构建本仓库：

```bash
cd ~/openflex_all/MRS_ROBOT_NAV
./scripts/build.sh            # 只构建导航服务
./scripts/build.sh --all      # 同时构建 RTAB-Map 导航栈
```

## 启动顺序

固定顺序：整机/CAN → 导航栈 → 导航服务 → 语音入口。

### 1. 主仓整机与 CAN

```bash
source ~/openflex_all/openflex_ws/install/setup.bash
# 用主仓 MRS 控制台启动 CAN、电机检查和整机控制
```

### 2. RTAB-Map 导航栈

```bash
source /opt/ros/humble/setup.bash
source ~/openflex_all/openflex_ws/install/setup.bash
source ~/openflex_all/MRS_ROBOT_NAV/openflex_rtabmap_ws/install/setup.bash

ros2 launch openflex_rtabmap navigation.launch.py \
  map_id:=map_cli_02 \
  maps_root:=$HOME/openflex_all/openflex_maps
```

`maps_root` 下必须有 `map_cli_02/map_cli_02.db` 和
`map_cli_02/export/map_cli_02.yaml`。仓库内的 `maps/map_cli_02/` 可直接作为
`maps_root` 使用，但需要先把 `.db` 从机器人复制进去：

```bash
cp ~/openflex_all/openflex_maps/map_cli_02/map_cli_02.db \
   ~/openflex_all/MRS_ROBOT_NAV/maps/map_cli_02/
ros2 launch openflex_rtabmap navigation.launch.py \
  map_id:=map_cli_02 maps_root:=$HOME/openflex_all/MRS_ROBOT_NAV/maps
```

### 3. 导航任务服务

```bash
cd ~/openflex_all/MRS_ROBOT_NAV
./scripts/start_nav.sh
```

`start_nav.sh` 会自动加载主仓和本仓环境，默认使用包内
`config/places.yaml` 和 `~/openflex_all/.runtime/nav-service.sock`。
也可以手动启动：

```bash
source /opt/ros/humble/setup.bash
source ~/openflex_all/openflex_ws/install/setup.bash
source ~/openflex_all/MRS_ROBOT_NAV/openflex_ws/install/setup.bash

ros2 launch openflex_nav_service nav_service.launch.py \
  places_file:=$HOME/openflex_all/MRS_ROBOT_NAV/openflex_ws/src/openflex_integrated/openflex_nav_service/config/places.yaml
```

检查服务和地点表：

```bash
./scripts/check_nav.sh
```

默认 socket 为 `~/openflex_all/.runtime/nav-service.sock`，与语音仓
`MRS_ROBOT_voice/config/voice.local.toml` 的 `[navigation].socket_path`
保持一致。

接口：

```text
GET  /status   -> ready/detail/active_request/place/phase/remaining_distance/places
GET  /places
POST /goto     {"request_id": "...", "place": "门口"}
POST /cancel   {"request_id": "..."}
```

### 4. 语音入口

```bash
~/openflex_all/MRS_ROBOT_voice/start_voice.sh
```

唤醒后说“天智，去门口”“到哪了”“取消导航”。

## 地点表

`openflex_nav_service/config/places.yaml` 当前包含：

| 地点 | 别名 | 说明 | x | y | yaw |
| --- | --- | --- | --- | --- | --- |
| 起点 | 出发位置、初始位置、出发点 | 实验室入口附近的初始位置 | 0.086 | 0.435 | -1.686 |
| 门口 | 出口、大门、门口那边 | 实验室出入口 | 4.061 | -3.215 | 1.611 |
| 工作台 | 操作台、实验台、工作桌 | 机械臂调试和操作区 | 6.936 | -1.540 | 0.053 |
| 师兄工位 | 师兄的位置、师兄那里 | 师兄的办公位 | 5.636 | -0.290 | 1.571 |

`maps/map_cli_02/places.yaml` 是同一份地点表的地图副本，修改后请同步两处。

门口、工作台等点离障碍/膨胀区较近（约 0.40–0.44 m），Nav2 可能提示
`Goal is occupied` 并自动改到最近自由点。检查实际距离：

```bash
cd ~/openflex_all/MRS_ROBOT_NAV
python3 tools/check_places.py --suggest
```

低于 0.70 m 的点会给出最近的安全坐标，建议向房间内侧移动 0.3–0.5 m 后
重新标定。

重新标定：

1. 浏览器打开 `tools/map_cli_02_marking.html`，加载
   `maps/map_cli_02/export/map_cli_02.pgm` 和 `.yaml`；
2. 在自由区域点击取点，导出 `places.yaml`；
3. 覆盖 `openflex_nav_service/config/places.yaml` 和
   `maps/map_cli_02/places.yaml`；
4. 导航服务支持地点表热加载，无需重启。

也可以运行包内工具：

```bash
ros2 run openflex_nav_service mark_places --help
```

语音导航的完整联调步骤、指令和异常分支见
[`docs/voice-navigation.md`](docs/voice-navigation.md)。

## 主机辅助文件

`host/` 下是从主仓 `future/nav` 一并迁出的 GUI 启动辅助：

- `start_mrs_gui.sh`：统一 ROS/Qt/X11 环境、写日志、窗口前置；
- `MRS_Robot控制台.desktop`：桌面入口，Exec 指向
  `~/.local/bin/start_mrs_gui.sh`；
- `enable_can_helper.sh`：CAN 免密 helper 参考版本，正式安装位置为
  `/usr/local/sbin/openflex-can-up`，并通过 `/etc/sudoers.d/openflex-can`
  授予受限免密权限。

安装桌面入口：

```bash
mkdir -p ~/.local/bin
cp host/start_mrs_gui.sh ~/.local/bin/start_mrs_gui.sh
chmod +x ~/.local/bin/start_mrs_gui.sh
cp "host/MRS_Robot控制台.desktop" ~/Desktop/
chmod +x "$HOME/Desktop/MRS_Robot控制台.desktop"
```

## 分支与远程仓库

- 本仓库默认分支：`main`
- 仓库位置：`~/openflex_all/MRS_ROBOT_NAV`
- 远程仓库：`git@github.com:mrs-lab-robot/MRS_ROBOT_NAV.git`
- 迁移来源：`mrs-lab-robot/MRS_ROBOT` → `future/nav` → `5551660`
- RTAB-Map 源码来源：原独立仓 `~/openflex_rtabmap_ws` → `8d353bc`（原仓已删除）

日常同步：

```bash
cd ~/openflex_all/MRS_ROBOT_NAV
git pull --ff-only
git push origin main
```

WYH 机器直连 GitHub 22 端口不稳定时，可让 SSH 走 443 端口或经可访问
GitHub 的机器中转；仓库本身已配置 `origin`。

## 安全边界

- 导航服务只通过 Nav2 action 控制底盘，不直接发布 `/cmd_vel`；
- 语音仓只调用导航服务的 socket，不导入 ROS；
- 导航仓不修改主仓 `main` 和其他人的分支；
- `maps/` 中的 `.db`、bag、点云大文件不入库，按需从机器人复制。
