# 定位与初始位姿架构

参考 Nav2 AMCL、RTAB-Map、Cartographer、SLAM Toolbox 等项目的做法，本仓把
“初始位姿”当作先验，而不是最终定位结果：

```text
启动导航
  → global_scan_localizer 用当前静止雷达扫描在整张地图做多帧距离场全局搜索
  → 高置信候选等待 RTAB-Map 就绪（收到 /rtabmap/info）后发布 /initialpose 先验
  → map_odom_smoother 仅在该先验与 RTAB-Map 估计一致时接受，忽略原点种子错误匹配
  → RTAB-Map localization_state 从 initializing 进入 global/tracking
  → nav_service 用 /map + /rtabmap/scan 计算扫描-地图匹配得分
  → 连续 2 次匹配得分 >= scan_match_min_score（默认 0.85），才标记 localization_verified=true
  → status.ready=true 后允许 /goto
```

`RGBD/StartAtOrigin=true` 只是 RTAB-Map 的搜索种子；纯雷达模式没有视觉全局
回环，邻近搜索只在种子附近工作。因此每次启动导航默认运行
`use_global_relocalization:=true`，从当前环境重新确定位置，而不是沿用地图
原点或上一次的位置。人工在 RViz/导航卡片输入的 `/initialpose` 同样走上述
“先验 → 匹配验证”流程，会按当前 `odom -> base_link` 换算为 `map -> odom`
目标。

## TF 职责

```text
map -> odom      由 RTAB-Map + map_odom_smoother 发布
odom -> base_link 由 wheel_imu_ekf / 里程计发布
base_link -> ... 由 robot_state_publisher 发布
```

同一时间只加载一张地图、一个活动 `map_id`，避免两张地图重叠或两个
`map -> odom` 发布者冲突。

## 导航服务参数

在 `openflex_nav_service` 节点参数中可调：

```yaml
require_scan_verification: true
scan_match_min_score: 0.85
scan_match_near_distance: 0.25
scan_match_min_known_points: 20
scan_match_timeout: 3.0
relocalize_verify_timeout: 20.0
map_topic: /map
scan_topic: /rtabmap/scan
```

`/status` 中新增：

```json
{
  "localization_verified": true,
  "localization_score": 0.96,
  "localization_error": "",
  "localization": {
    "state": "global",
    "state_ready": true,
    "verified": true,
    "score": 0.96,
    "map_loaded": true
  }
}
```

初始位姿只是先验：如果扫描与地图不匹配，验证会超时并返回
`localization_error`；阈值 0.85 会拒绝地图原点附近的错误匹配（实测约
0.75–0.79，正确位置约 0.96–0.98），此时 GUI 恢复“设为初始定位”按钮，且
`/goto` 返回 `not_ready`，不会让机器人在“地图重叠、周围都是障碍”的错位
状态下移动，也不会按错误起点规划路线。

## GUI 生命周期

- 关闭 GUI 时在主窗口 `closeEvent` 中同步停止导航栈、导航服务和 RViz，
  按进程树依次发送 SIGINT；超时后 SIGKILL，避免旧的 Livox/RTAB-Map 子进程
  成为孤儿继续抢占雷达。
- 下次启动 GUI 后点击“启动导航”即可；`_cleanup_stale_navigation()` 会清理
  崩溃残留的导航进程和无法连接的旧 socket。
- 导航服务启动时也会检测已有 socket：只有能连上的活跃服务才拒绝启动，
  残留 socket 会自动清理。

## 测试

纯扫描匹配逻辑有单元测试：

```bash
cd openflex_ws/src/openflex_integrated/openflex_nav_service
PYTHONPATH=src python3 -m unittest discover -s tests -v
```
