# MRS_ROBOT_NAV — 天智导航仓

本仓库是 MRS“天智”双臂轮式机器人导航功能的独立仓库，代码从主仓
`mrs-lab-robot/MRS_ROBOT` 的 `future/nav` 分支（迁移时提交 `5551660`）
整体迁出，避免导航改动与主仓的整机控制、VR、语音分支互相污染。

- 仓库位置：`~/openflex_all/MRS_ROBOT_NAV`
- 同级语音仓：`~/openflex_all/MRS_ROBOT_voice`
- 远程仓库：`git@github.com:mrs-lab-robot/MRS_ROBOT_NAV.git`（`main` 已推送）
- 当前最终基线：`30805ae`（2026-12-19）

主仓 `main`、`future/vr/model_alignment` 等其他分支未做改动；`future/nav`
分支保留为历史存档，后续导航开发统一在本仓库进行。

`openflex_rtabmap_ws/src/openflex_rtabmap` 的源码同时来自原独立仓
`~/openflex_rtabmap_ws`（提交 `8d353bc`）；原仓已删除，后续统一使用本仓库。

## 当前功能

- **导航栈**：RTAB-Map 定位 + Nav2（A*/MPPI 舵轮控制、碰撞监控、速度限制、
  全局障碍记忆、命令仲裁）。
- **自动全局雷达重定位**：每次启动导航默认 `use_global_relocalization:=true`，
  用当前静止雷达扫描在整张地图做多帧 2D 距离场搜索，加入射线可见性与机器人
  中心净空约束；存在 3D 地图点云时再对候选做 3D 最近邻重排与局部细化。
  高置信候选等待 RTAB-Map 就绪后发布 `/initialpose` 先验，不再固定停在
  地图原点/第一次启动位置。
- **导航服务**：`openflex_nav_service` 通过 Unix socket HTTP JSON 控制
  Nav2 `navigate_to_pose`，支持命名地点、暂停/继续、取消、人工设置初始位姿；
  扫描验证综合端点匹配、射线遮挡与净空，自动启动阈值 0.70、人工初始位姿
  阈值 0.55。
- **整机控制兼容模式**：主仓整机 bringup 持有控制器并发布
  `odom -> base_link`，导航 launch 使用 `start_base:=false`；主仓 GUI
  “启动导航”会按需自动以该模式启动整机。
- **导览支持**：导航卡片按站点导览，等待每站讲解播报结束后再移动，支持
  暂停/继续、到站确认和失败跳站。

## 目录结构

```text
openflex_ws/src/openflex_integrated/openflex_nav_service/
    命名地点导航任务服务（Unix socket HTTP JSON），调用 Nav2 NavigateToPose
openflex_rtabmap_ws/src/openflex_rtabmap/
    OpenFlex RTAB-Map / Nav2 导航栈、全局重定位、3D 点云细化、建图与标定
maps/map_cli_03/
    当前主地图的 2D 导出、3D 激光点云、places.yaml 和建图记录
    map_cli_03.db 约 115 MB，未纳入 Git；使用前从机器人原位置复制
maps/map_cli_02/
    历史地图版本，保留用于对照
tools/
    浏览器地图标点工具、地图预览图和地点安全距离检查 check_places.py
scripts/
    build.sh / start_nav.sh / check_nav.sh
host/
    主仓 GUI 的桌面启动脚本、.desktop 文件和 CAN 免密 helper 参考版本
docs/localization.md
    定位与初始位姿架构、扫描验证参数与阈值
docs/global-localization-proposal.md
    全局雷达重定位方案、2D/3D 联合定位与现场记录
docs/voice-navigation.md
    语音导航启动顺序、指令、异常分支和联调清单
docs/navigation-roadmap.md
    当前导航状态与后续任务规划
docs/remaining-tasks-plan.md
    当前最终版本后的 P0/P1/P2 完善计划与推进建议
```

## 环境依赖

- Ubuntu 22.04 + ROS 2 Humble
- 主仓 `openflex_all/openflex_ws` 已安装的机器人驱动、消息和控制接口
- Nav2、RTAB-Map、`openflex_rtabmap` 依赖的 ROS 包
- `openflex_nav_service` 只依赖 `rclpy`、`nav2_msgs`、`action_msgs`、PyYAML
- 3D 点云细化使用系统 Python 的 `numpy`、`scipy` 与 `opencv`（`openflex_rtabmap`
  已有依赖）；地图目录缺失 `<map_id>_lidar_cloud.ply` 时自动退回 2D 综合分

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

### 推荐：通过主仓 GUI 启动

日常现场使用主仓 MRS 控制台的整机控制页：

1. 只点击“启动整机控制”只启动整机，不启动导航；
2. 点击“启动导航”会检查整机是否已启动，未启动时自动以导航兼容模式启动
   整机（`cmd_vel_topic:=/rtabmap/cmd_vel_final`、`enable_odom_tf:=false`），
   然后启动导航栈与导航服务；
3. 停止导航时，由导航自动带起的整机会一并停止；
4. 导航不会自动启动语音；需要语音时在语音卡片启动或由外部启动。

### 命令行：整机 + 导航兼容模式

固定顺序：整机/CAN → 导航栈 → 导航服务 → 语音入口。

```bash
# 1. 主仓整机 bringup（导航兼容模式）
source /opt/ros/humble/setup.bash
source ~/openflex_all/openflex_ws/install/setup.bash
ros2 launch openarmx_integrated_bringup integrated_robot_bringup.launch.py \
  cmd_vel_topic:=/rtabmap/cmd_vel_final enable_odom_tf:=false

# 2. 导航栈（默认开启自动全局雷达重定位）
source ~/openflex_all/MRS_ROBOT_NAV/openflex_rtabmap_ws/install/setup.bash
ros2 launch openflex_rtabmap navigation.launch.py \
  map_id:=map_cli_03 \
  maps_root:=$HOME/openflex_all/MRS_ROBOT_NAV/maps \
  start_base:=false

# 3. 导航服务
~/openflex_all/MRS_ROBOT_NAV/scripts/start_nav.sh
~/openflex_all/MRS_ROBOT_NAV/scripts/check_nav.sh

# 4. 语音入口（可选）
~/openflex_all/MRS_ROBOT_voice/start_voice.sh
```

`maps_root` 下必须有 `map_cli_03/map_cli_03.db` 和
`map_cli_03/export/map_cli_03.yaml`。仓库内的 `maps/map_cli_03/` 包含已提交的
2D 地图、3D 点云和地点表，但 `.db` 需要从机器人原位置复制：

```bash
cp ~/openflex_all/openflex_maps/map_cli_03/map_cli_03.db \
   ~/openflex_all/MRS_ROBOT_NAV/maps/map_cli_03/
```

如不需整机控制（仅调试导航栈），可省略整机 bringup 并去掉
`start_base:=false`，由导航 launch 使用默认 `start_base:=true`。

### 自动全局定位开关

默认 `use_global_relocalization:=true`。首次启动时全局定位节点会等待
RTAB-Map 加载完成（收到 `/rtabmap/info`）再发布 `/initialpose`；可在调试时关闭：

```bash
ros2 launch openflex_rtabmap navigation.launch.py \
  map_id:=map_cli_03 maps_root:=$HOME/openflex_all/MRS_ROBOT_NAV/maps \
  use_global_relocalization:=false
```

关闭后若机器人不在原点，RTAB-Map 可能停在原点或旧位置；导航服务会因扫描
验证不通过而保持 `ready=false`。全局定位参数、阈值和现场记录见
[`docs/localization.md`](docs/localization.md) 与
[`docs/global-localization-proposal.md`](docs/global-localization-proposal.md)。

## 导航服务接口

`start_nav.sh` 默认使用包内 `config/places.yaml` 和
`~/openflex_all/.runtime/nav-service.sock`，与语音仓
`MRS_ROBOT_voice/config/voice.local.toml` 的 `[navigation].socket_path` 一致。

```text
GET  /status     -> ready/detail/localization_verified/localization_score/
                    robot_pose/phase/paused/remaining_distance/places
GET  /places
POST /goto       {"request_id": "...", "place": "门口"}
POST /pause      {}
POST /resume     {}
POST /cancel     {"request_id": "..."}
POST /relocalize {"place": "起点"} 或 {"x": -4.668, "y": 0.136, "yaw": -1.571}
```

- `/status.ready=true` 要求 Nav2 action 就绪、TF 可用、定位状态为
  `global/tracking/odom_tracking` 且扫描匹配验证通过。
- `/goto` 在未就绪或未通过验证时返回 409。
- `/pause` 取消当前 Nav2 goal 并保留任务；`/resume` 使用同一目标重新发送。
- `/relocalize` 发送人工初始位姿先验；扫描验证使用较宽松的人工阈值 0.55。
- 导航服务支持地点表热加载，修改 `places.yaml` 后无需重启。

## 当前地图与地点表（`map_cli_03`）

`openflex_nav_service/config/places.yaml` 与 `maps/map_cli_03/places.yaml`
保持一致：

| 地点 | 别名 | 说明 | x | y | yaw |
| --- | --- | --- | --- | --- | --- |
| 起点 | 出发位置、初始位置、出发点 | 实验室入口附近的初始位置 | -4.668 | 0.136 | -1.571 |
| 门口 | 出口、大门、门口那边 | 实验室出入口 | -2.168 | -1.389 | -1.571 |
| 工作台 | 操作台、实验台、工作桌 | 机械臂调试和操作区 | -0.643 | -1.014 | -0.034 |
| 工位 | 师兄工位、师兄的位置、师兄那里 | 师兄的办公位 | -0.718 | 0.386 | 1.525 |

`maps/map_cli_02/places.yaml` 是历史地图的旧坐标，切换地图时必须使用对应
地图版本的地点表。修改地点后可用 `python3 tools/check_places.py --suggest`
检查离障距离；低于建议值的点会自动给出最近安全坐标。

重新标点流程：

1. 打开对应地图的标点工具，加载该地图的 `.pgm` 和 `.yaml`；
2. 在自由区域点击取点，导出 `places.yaml`；
3. 覆盖 `openflex_nav_service/config/places.yaml` 和
   `maps/map_cli_03/places.yaml`；
4. 导航服务会自动热加载，无需重启。

语音导航的完整指令与异常分支见
[`docs/voice-navigation.md`](docs/voice-navigation.md)。

## 主机辅助文件

`host/` 下保留主仓 GUI 启动辅助：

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
- `maps/` 中的 `.db`、bag 等大文件不入库，按需从机器人复制。
