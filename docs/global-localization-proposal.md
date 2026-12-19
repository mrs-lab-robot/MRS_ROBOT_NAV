# 无初始位姿的雷达全局定位方案（草案）

目标：机器人上电并打开 MID-360 后，在没有人工选择临近地点、没有可靠初始位姿的
情况下，利用当前激光扫描与已有地图给出机器人所在位置的候选；证据充分时自动
完成初始化，证据不足时把候选交给操作员确认，而不是盲目发 `/initialpose`。

## 现状

- 默认 `use_amcl_localization:=false`，RTAB-Map 负责 `map -> odom`；
  `rtabmap_localization_lidar.yaml` 中 `RGBD/StartAtOrigin: 'true'` 只在某个
  地图节点附近开始搜索，不等价于任意位置的全局初始化。
- 仓库已有 `global_scan_localizer.py`：用 2D 激光与占用栅格做粗/精扫描匹配，
  但当前仅在 AMCL 模式启动，且单帧搜索、搜索在 ROS 定时器线程中同步执行；
  单帧高分可能落在对称走廊或重复墙面上。
- 当前初始位姿验证 `openflex_nav_service/localization_verify.py` 已经能把
  人工先验与当前扫描做一致性检查，因此可以复用其距离场与评分思想。

## 推荐方案：2D 距离场多帧一致性全局重定位

### 1. 输入与预处理

- 输入：`/rtabmap/scan`（LaserScan）、`/map` 或地图 yaml、机器人短时里程计
  `/odom_fused`（仅用于帧间相对运动补偿）。
- 固定抽取约 64–96 个有效激光点（按角度均匀采样，去掉无效值、超量程和
  近距离自遮挡），记录 time stamp 与 odom 位姿。
- 地图转成占据/自由/未知三态和到最近障碍的距离场（复用/扩展现有
  `OccupancyMap`）；未知区域不参与评分，避免把未建图区域当反例。
- 只在地图自由区域生成候选平移，减少搜索量。

### 2. 粗到精搜索

- 粗搜索：自由栅格按 0.30–0.50 m、朝向按 10–15° 遍历；用距离场评分
  （命中近障比例 × 有效点覆盖率，或带高斯核的似然场分数）。
  可先用上次已知位姿/最近跟踪位姿做局部窗口搜索，失败再全图搜索。
- 保留 top-K（例如 3–5）个互相区分的候选，不直接取第一名。
- 精搜索：对每个候选做 0.05 m / 2° 局部细化，或做 2D ICP / NDT 迭代；
  输出 `(x, y, yaw, score, coverage, margin)`。
- 性能：搜索放在独立后台线程/节点，避免阻塞扫描回调；可先向量化/预计算
  地图候选点，单轮控制在 1–2 秒内。

### 3. 多帧一致性（关键）

- 连续取 3–5 帧（机器人静止，或低速时用 `/odom_fused` 把历史帧补偿到当前帧）。
- 每一帧都独立保留 top-K；只有同一候选在多数帧中稳定出现、分数持续高于
  阈值，且与第二候选的 margin 足够大时才算高置信。
- 这样可以过滤单帧偶然命中、动态行人遮挡、重复墙面导致的错误匹配。

### 4. 置信度分级与安全策略

- **高置信（唯一且多帧一致）**：把候选作为 `/initialpose` 先验发给定位系统，
  再由 RTAB-Map 跟踪；导航服务现有的扫描匹配验证通过后才允许导航。
  仍然不以单次全局匹配结果直接发布 `map -> odom`。
- **中置信（多个候选接近）**：不自动移动；在 GUI/RViz 显示 top-3 候选位置和
  分数，操作员点选确认；或提示操作员让机器人原地缓慢旋转/小幅移动获得更多
  视角后再搜索。
- **低置信/无结果**：检查雷达是否被遮挡、当前地图是否与现场一致、机器人是否
  在地图范围内；退回手动选点或人工初始定位。
- 初始化后由 RTAB-Map 状态与现有 `localization_verify` 持续监控；分数下降或
  定位丢失时暂停导航并重新触发重定位。
- 不自动为了消除歧义而驱动底盘；需要移动必须由操作员确认。

### 5. 与当前栈的落地步骤

1. 将 `global_scan_localizer.py` 拆出可复用的纯匹配模块，补充多帧缓存、候选
   列表和 margin 评价；在后台线程执行搜索，避免阻塞 ROS 回调。
2. 增加状态输出（例如 `/global_localization/candidates` JSON 或导航服务状态
   字段）：`state`（searching/ambiguous/confirmed/rejected）、top-K 候选、
   score/margin、接受原因。
3. GUI 导航卡片增加“自动定位”入口：显示搜索进度和候选，高置信自动填充并走
   现有 `/relocalize` + 扫描验证；中置信要求点选；低置信提示检查。
4. 先用 `map_cli_03` 做离线回放/现场采样测试：在实验室 6–10 个任意点（包含
   走廊中间、对称墙面附近）采集扫描，统计 top-1 命中率、候选间隔、误接受率
   和耗时；再开启默认自动初始化。
5. 如果 2D 地图仍存在严重对称/重影，再评估 MID-360 3D 点云与
   `hdl_localization`/NDT 全局搜索作为第二阶段，而不是先扩大架构。

### 6. 参考思路

- Nav2 AMCL 的全局定位：大初始协方差下的多假设粒子滤波；
- RTAB-Map：全局回环/邻近检测作为跟踪阶段校正；
- hdl_global_localization / NDT：3D 点云全局候选；
- Cartographer / GLIM：子图/因子图约束的全局一致性思想。

本方案只新增一个全局候选提供器，不替换 RTAB-Map 和 Nav2 现有职责，也不做
多地图管理。


## 已在现场试用的初版（2026-12-18）

- 新增纯 Python 匹配模块 `openflex_rtabmap/scan_global_matcher.py`：
  0.25 m 平移/10° 朝向粗搜索（约 560 个自由栅格候选）→ 0.25 m / 0.08 m
  两级精修，使用距离场软似然 + 0.25 m 硬匹配各占一半；未知/越界点为 0。
- 重写 `global_scan_localizer.py`：后台线程执行搜索，连续 3 帧扫描合并
  （要求静止，默认 0.15 m / 12° 内），`/odom_fused` 不可用时退化为纯扫描；
  只有 `min_score=0.85` 且 `min_margin=0.06` 才发布 `/initialpose` 先验。
- 导航 launch 新增开关：
  `ros2 launch openflex_rtabmap navigation.launch.py ... use_global_relocalization:=true`
  （2026-12-19 起默认 true，可显式传 false 关闭）；也支持 `dry_run:=true` 只打印候选。
- 现场实测（机器人停在起点与门口之间）：连续 12 次搜索稳定给出
  `(-3.24, -1.00, -77°)`，score 0.918–0.929，margin 0.11–0.145；
  发布 `/initialpose` 后导航服务在 `(-3.227, -0.982, yaw -1.317)` 通过扫描
  验证（211/229 = 0.92），`/status` 中 `ready=true`、
  `localization_state=global`、`localization_verified=true`。
- 当前限制：多帧合并假设机器人基本静止；若行走中定位，需要按 `/odom_fused`
  把各帧补到同一机体坐标系后再合并；候选阈值应按现场/地图再复核。

## 默认自动重定位修正（2026-12-19）

现场复现：机器人实际停在起点 `(-4.66, 0.09, -88.5°)`，默认导航启动后
RTAB-Map 从 `StartAtOrigin` 原点种子做雷达邻近匹配，错误定位到
`(-0.42, -0.13, -88°)` 并 bootstrap；此时扫描验证得分约 0.75–0.79，但旧阈值
0.45 过低，导航服务仍判 `localization_verified=true`、`ready=true`，导航卡片
显示“导航就绪”，后续路线按错误位姿规划。

修正：

- `navigation.launch.py` 默认 `use_global_relocalization:=true`，每次启动导航
  都用当前静止雷达扫描重新做整图多帧搜索。
- `global_scan_localizer` 等待 `/rtabmap/info` 确认 RTAB-Map 数据库加载完成
  后再发布 `/initialpose`，避免先验在 RTAB-Map 订阅就绪前丢失；等待上限
  8 秒。
- `map_odom_smoother` 把 `/initialpose`（机器人位姿）按当前 `/odom_fused`
  换算成 `map -> odom` 目标；等待先验期间，即使 RTAB-Map 从旧种子发出
  “已接受”匹配，只要估计不在目标 0.6 m / 15° 内就忽略；相同先验重复发布
  不重启已完成的修正。
- `nav_service` 的 `scan_match_min_score` 默认由 0.45 提高到 0.85；自动启动
  的验证同样设置超时并返回 `localization_error`。

现场验证（map_cli_03，起点静止）：

- 连续两次全新启动导航栈：约 3 秒搜索得到 `(-4.66~-4.70, 0.09~0.13, -88.5°)`，
  score 0.963–0.968、margin 0.16–0.18；RTAB-Map 接受先验后 5–6 秒
  `localization_state=global`，导航服务得分 0.96–0.98，`robot_pose` 稳定在
  `(-4.645, 0.088, -1.539)`，约 11 秒 `ready=true`；启动过程中不再出现错误
  原点就绪。
- 显式关闭全局定位复现错误原点：位姿 `(-0.42, -0.13, -88°)`，扫描得分
  0.75–0.79，连续 26 秒 `ready=false`、`localization_verified=false`，
  GUI 不再误报“导航就绪”。
