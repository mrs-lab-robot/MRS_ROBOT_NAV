# 语音导航联调

本文档对应语音仓的 `go_to`、`nav_status`、`nav_pause`、`nav_resume`、
`nav_cancel` 导航工具，以及任务编排 `run_task` 中的导航步骤。语音只发送地点名，
导航任务由 `openflex_nav_service` 调用 Nav2 `navigate_to_pose` 执行。

## 暂停与继续

导航服务提供 `POST /pause` 与 `POST /resume`。暂停时取消当前 Nav2 goal 并
保留目标与 `request_id`，等服务确认取消、机器人停稳后任务进入 `paused`；
继续时用同一 `request_id` 向原目标重新发送 goal。`/status` 的 `phase` 可能
为 `pausing`、`paused`，并包含布尔字段 `paused`。暂停期间超时计时不计入
`max_nav_secs`；暂停状态下可以直接 `/cancel` 取消任务。

## 启动顺序

日常现场推荐由主仓控制台 GUI 统一启动：在整机控制页点击“启动导航”时，
若整机控制尚未启动会自动以导航兼容模式一并启动；只点击“启动整机控制”
不会启动导航。命令行等价顺序如下：

```bash
# 1. 主仓：整机 bringup（导航兼容模式）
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
source ~/openflex_all/MRS_ROBOT_NAV/openflex_ws/install/setup.bash
~/openflex_all/MRS_ROBOT_NAV/scripts/start_nav.sh

# 4. 语音入口（GUI 语音卡片或 start_voice.sh）
~/openflex_all/MRS_ROBOT_voice/start_voice.sh
```

确认导航服务：

```bash
~/openflex_all/MRS_ROBOT_NAV/scripts/check_nav.sh
```

`/status` 中 `ready=true` 才能接受导航任务；`ready` 依赖 Nav2 action、TF、
RTAB-Map 定位状态以及扫描匹配验证。自动启动时扫描验证阈值为 0.70；
人工通过 `/relocalize` 设置初始位姿时为 0.55。Nav2 未启动时服务仍会运行，
但返回 `unavailable`。

## 自动全局定位与人工初始位姿

每次启动导航默认运行 `global_scan_localizer`：

1. 用静止时的多帧 `/rtabmap/scan` 在整张地图做 2D 距离场搜索，综合端点匹配、
   射线可见性和机器人中心净空；
2. 若地图存在 `<map_id>_lidar_cloud.ply`，对 2D 候选做 3D 最近邻重排与局部
   细化；
3. 等待收到 `/rtabmap/info` 后发布 `/initialpose`，由 RTAB-Map 继续 ICP 精修。

因此正常启动无需人工设置初始位姿；如果自动定位失败，导航卡片保持未就绪并
显示扫描验证原因，可点击“设为初始定位”通过 `POST /relocalize` 发送先验。
定位部分详见 [`localization.md`](localization.md) 与
[`global-localization-proposal.md`](global-localization-proposal.md)。

## 语音指令与预期

| 用户说法 | 工具 | 预期回复 |
| --- | --- | --- |
| 天智，去门口 | `go_to` | 好，正在去门口。 |
| 天智，去工作台 | `go_to` | 好，正在去工作台。 |
| 天智，去师兄工位 | `go_to` | 好，正在去工位。 |
| 天智，到哪了 | `nav_status` | 正在去门口，还剩大约 2.3 米。 |
| 天智，还有多远 | `nav_status` | 同上 |
| 天智，到了吗 | `nav_status` | 正在去… / 已经到…了。 |
| 天智，暂停 | `nav_pause`（或停止/暂停直通词） | 好的，已暂停导航。 |
| 天智，暂停导航 | `nav_pause` | 好的，已暂停导航。 |
| 天智，继续 | `nav_resume`（或继续直通词） | 好的，继续导航。 |
| 天智，继续导航 | `nav_resume` | 好的，继续导航。 |
| 天智，取消导航 | `nav_cancel` | 导航已取消。 |
| 天智，不用去了 | `nav_cancel` | 导航已取消。 |
| 天智，停止 | 停止词 | 停止播报并取消导航 |
| 天智，去拿水杯 | 不调用工具 | 先问“去哪个地点？” |
| 天智，去门口后抬起左臂 | `run_task` | 先预检导航/动作，执行后到点确认再动作；到达播报“已经到达门口了，接下来继续执行下一步。” |

到达播报由语音后台监听任务完成；不要只依赖用户再问一次。多步任务由
`task_actions.py` 编排，动作步骤要求整机控制与动作 bridge 已就绪，语音不会
自动启动整机控制。

## 导览与导航卡片

导航卡片的导览支持暂停/继续和到站确认：每站到达后等待语音讲解播报结束
（`speak_and_wait` 返回后才算播报完成）再前往下一站；语音未启动时按讲解文字
估算停留时间。点击“停止导航”后卡片显示“正在结束导航…”，进程退出后显示
“导航已结束”，不会把旧服务应答显示成“导航启动中”。如果语音已在外部启动，
语音卡片显示“运行中（外部启动）”，导航启动不会自动拉起语音。

## 异常分支

| 情况 | 预期 |
| --- | --- |
| 导航服务未启动 | “导航服务没有启动。” |
| Nav2 未就绪或定位未验证 | “定位或地图还没准备好，现在不能导航。” |
| 地点不存在 | “我还没有记住这个地方。” |
| 已有导航任务 | “现在已经有导航任务了，先等它完成或者取消。” |
| 导航失败 | “导航没有完成，前面可能被挡住了。” |
| 取消时没有任务 | “现在没有正在进行的导航。” |
| 没有暂停时说继续 | “导航现在没有暂停。” |
| 导航中按停止 | 停止播报并取消任务 |
| 任务中的动作步骤但整机控制未启动 | 预检阶段拒绝整个任务，不自动启动整机 |

地点表在语音启动时可能还没加载，语音会在后台每 8 秒重试；即使表为空，
用户说“去门口”时仍会调用 `go_to`，由导航服务判断，不会直接回答“没有地点表”。

## 地点别名（`map_cli_03`）

`places.yaml` 已配置常用别名：

- 起点：出发位置、初始位置、出发点
- 门口：出口、大门、门口那边
- 工作台：操作台、实验台、工作桌
- 工位：师兄工位、师兄的位置、师兄那里

语音识别出现近似错字时，语音侧会把名称对齐到地点表，例如“师兄公位”
会按“工位”处理。每个地点可以配置 `description`，语音会在到达后播报说明，
也可以据此回答“工作台是做什么的”。

## 地点安全检查

```bash
cd ~/openflex_all/MRS_ROBOT_NAV
python3 tools/check_places.py --suggest
```

输出每个地点的离障距离；低于建议值时会给出最近的安全坐标。切换地图后
必须使用对应地图的地点表并重新检查。

## 常见问题

1. **语音说“没有地点表”**：确认导航服务已启动并且 `/places` 返回地点；
   语音会在后台重试。必要时重启语音。
2. **`/status` 一直 unavailable**：检查 Nav2、`map -> base_link`、
   `localization_state` 与 `localization_score`；全局定位失败时看
   `localization_error` 或全局定位日志。
3. **启动导航显示在原点附近或旧位置**：确认 `navigation.launch.py` 没有显式
   传 `use_global_relocalization:=false`，并检查地图目录存在 3D 点云
   `<map_id>_lidar_cloud.ply`。
4. **重复启动语音**：`start_voice.sh` 有单实例锁，第二次启动会直接退出；
   先停止旧实例再启动。
5. **GUI 待机/暂停按钮无效**：通常是旧语音实例的 control socket 被删除，
   停止语音后重新启动即可。
