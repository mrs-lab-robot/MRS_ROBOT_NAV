# 语音导航联调

本文档对应语音仓的 `go_to`、`nav_status`、`nav_pause`、`nav_resume`、
`nav_cancel` 五个导航工具。语音只发送地点名，导航任务由
`openflex_nav_service` 调用 Nav2 `navigate_to_pose` 执行。

## 暂停与继续

导航服务提供 `POST /pause` 与 `POST /resume`。暂停时取消当前 Nav2 goal 并
保留目标与 `request_id`，等服务确认取消、机器人停稳后任务进入 `paused`；
继续时用同一 `request_id` 向原目标重新发送 goal。`/status` 的 `phase` 可能
为 `pausing`、`paused`，并新增布尔字段 `paused`。暂停期间超时计时不计入
`max_nav_secs`；暂停状态下可以直接 `/cancel` 取消任务。

## 启动顺序

```bash
# 1. 主仓：CAN、电机检查和整机控制
#    使用 MRS 控制台的“启动整机控制”或“启动整机+VR控制”

# 2. 导航栈
source /opt/ros/humble/setup.bash
source ~/openflex_all/openflex_ws/install/setup.bash
source ~/openflex_all/MRS_ROBOT_NAV/openflex_rtabmap_ws/install/setup.bash
ros2 launch openflex_rtabmap navigation.launch.py \
  map_id:=map_cli_02 maps_root:=$HOME/openflex_all/openflex_maps

# 3. 导航服务
source ~/openflex_all/MRS_ROBOT_NAV/openflex_ws/install/setup.bash
~/openflex_all/MRS_ROBOT_NAV/scripts/start_nav.sh

# 4. 语音入口
~/openflex_all/MRS_ROBOT_voice/start_voice.sh
```

确认导航服务：

```bash
~/openflex_all/MRS_ROBOT_NAV/scripts/check_nav.sh
```

`/status` 中 `ready=true` 才能接受导航任务；Nav2 未启动时服务仍会运行，
但返回 `unavailable`。

## 语音指令与预期

| 用户说法 | 工具 | 预期回复 |
| --- | --- | --- |
| 天智，去门口 | `go_to` | 好，正在去门口。 |
| 天智，去工作台 | `go_to` | 好，正在去工作台。 |
| 天智，去师兄工位 | `go_to` | 好，正在去师兄工位。 |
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

到达播报由语音后台监听任务完成；不要只依赖用户再问一次。

## 异常分支

| 情况 | 预期 |
| --- | --- |
| 导航服务未启动 | “导航服务没有启动。” |
| Nav2 未就绪 | “定位或地图还没准备好，现在不能导航。” |
| 地点不存在 | “我还没有记住这个地方。” |
| 已有导航任务 | “现在已经有导航任务了，先等它完成或者取消。” |
| 导航失败 | “导航没有完成，前面可能被挡住了。” |
| 取消时没有任务 | “现在没有正在进行的导航。” |
| 没有暂停时说继续 | “导航现在没有暂停。” |
| 导航中按停止 | 停止播报并取消任务 |

地点表在语音启动时可能还没加载，语音会在后台每 8 秒重试；即使表为空，
用户说“去门口”时仍会调用 `go_to`，由导航服务判断，不会直接回答“没有地点表”。

## 地点别名

`places.yaml` 已配置常用别名：

- 门口：出口、大门、门口那边
- 工作台：操作台、实验台、工作桌
- 起点：出发位置、初始位置、出发点
- 师兄工位：师兄的位置、师兄那里

语音识别出现近似错字时，语音侧会把名称对齐到地点表，例如“师兄公位”
会按“师兄工位”处理。

每个地点可以配置 `description`，例如“工作台：机械臂调试和操作区”。
语音会在到达后播报“到工作台了。机械臂调试和操作区。”，也可以据此回答
“工作台是做什么的”。

## 地点安全检查

```bash
cd ~/openflex_all/MRS_ROBOT_NAV
python3 tools/check_places.py --suggest
```

输出每个地点的离障距离；低于 0.70 m 时给出最近的安全坐标。当前门口、工作台、
起点约 0.40–0.44 m，Nav2 可能提示 `Goal is occupied` 并自动改去最近自由点。
建议按输出坐标重新标点，或向房间内侧移动 0.3–0.5 m。

## 常见问题

1. **语音说“没有地点表”**：确认导航服务已启动并且 `/places` 返回地点；
   语音会在后台重试。必要时重启语音。
2. **`/status` 一直 unavailable**：Nav2 或定位未启动，先检查
   `map → base_link` 和 `navigate_to_pose` action。
3. **重复启动语音**：`start_voice.sh` 有单实例锁，第二次启动会直接退出；
   先停止旧实例再启动。
4. **GUI 待机/暂停按钮无效**：通常是旧语音实例的 control socket 被删除，
   停止语音后重新启动即可。
