# 定位与初始位姿架构

参考 Nav2 AMCL、RTAB-Map、Cartographer、SLAM Toolbox 等项目的做法，本仓把
“初始位姿”当作先验，而不是最终定位结果：

```text
人工初始位姿 /initialpose
  → RTAB-Map localization_state 从 initializing 进入 global/tracking
  → nav_service 用 /map + /rtabmap/scan 计算扫描-地图匹配得分
  → 连续 2 次匹配得分 >= scan_match_min_score，才标记 localization_verified=true
  → status.ready=true 后允许 /goto
```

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
scan_match_min_score: 0.45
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
  "localization_score": 0.61,
  "localization_error": "",
  "localization": {
    "state": "global",
    "state_ready": true,
    "verified": true,
    "score": 0.61,
    "map_loaded": true
  }
}
```

初始位姿只是先验：如果扫描与地图不匹配，验证会超时并返回
`localization_error`，此时 GUI 恢复“设为初始定位”按钮，且 `/goto` 返回
`not_ready`，不会让机器人在“地图重叠、周围都是障碍”的错位状态下移动。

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
