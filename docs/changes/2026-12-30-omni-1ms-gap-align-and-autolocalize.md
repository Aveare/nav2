# 1.0 m/s 全向导航、穿缝平边对齐、窄缝余量精调与自动重定位

日期：2026-12-30  
分支：`sentry-near-obstacle-cloud-20261230-113500-mmwl`（基于 `d83e2a0`）

## 修改目的

针对 650×650 mm 正方形全向哨兵实车导航调试中的 5 类核心问题，完成全链路提速、避障精调、穿缝姿态优化与免手动重定位，并已在 NUC（`192.168.1.200`）实车验证通过：

1. 将导航速度从 `0.35 m/s` 提升至 `1.0 m/s` 并消除高速预测抖动与 `+45°` 航向系统偏角。
2. 取消到达目标点后的底盘原地慢拧（`yaw_goal_tolerance: 3.15`、移除 `GoalAngleCritic`），改为到点后通过 `sentry_async_workflow.py` 透传目标箭头朝向给云台小 yaw / 大 yaw 转向。
3. 解决窄缝通行时的双重膨胀（`CostCritic.critical_cost: 253.0` 叠加 `32.5 cm` 虚碰撞）与过宽膨胀封堵，并实测精调至最佳窄缝余量。
4. 解决正方形底盘 45° 斜穿窄缝（对角宽度 `919 mm` vs 平边宽度 `650 mm`）容易刮角的问题，加入 `PathAngleCritic` 在穿缝行进中自动将车身平边摆顺路径切线。
5. 增加启动自动重定位（`auto_localize.py`）与 RViz2 实时障碍物点云显示。

## 修改文件与行为变化

- `src/cod_navigation/src/cod_bringup/params/multiplenav2_params.yaml`
  - **1.0 m/s 全向提速与防抖**：`vx/vy ∈ [-1.0, 1.0] m/s`、`ax/ay ∈ [-2.0, 2.0]`（MPPI 与 `velocity_smoother` 同步），`time_steps: 18`、`batch_size: 1000`、`approach_distance: 0.8`、`approach_velocity: 0.25`。
  - **到点不拧底盘车头**：`general_goal_checker.yaw_goal_tolerance: 3.15`，移除 `GoalAngleCritic`。
  - **行进穿缝平边对齐**：放开 `wz ∈ [-0.50, 0.50] rad/s`、`az ∈ [-1.20, 1.20]`；在 `critics` 中新增 `PathAngleCritic`（`cost_weight: 8.0`、`max_angle_to_furthest: 0.15`、`threshold_to_consider: 0.30`、`forward_preference: false`，0°/180° 就近对齐平边）。
  - **10×10 m 实时检障与窄缝余量精调**：
    - `local_costmap`：`10×10 m`、`resolution: 0.04`、`inflation_radius: 0.38`、`cost_scaling_factor: 16.0`；`stvl_voxel_layer` 采用 `voxel_size: 0.05`、`mark_threshold: 1`、`voxel_min_points: 1`、`voxel_decay: 0.6`、`min_obstacle_height: 0.05`、`obstacle_range: 6.0`、`raytrace_range: 7.0`。
    - `global_costmap`：`inflation_radius: 0.40`、`cost_scaling_factor: 15.0`；`stvl_voxel_layer` 采用 `voxel_size: 0.05`、`mark_threshold: 1`、`voxel_min_points: 1`、`voxel_decay: 0.8`、`min_obstacle_height: 0.05`。
    - `CostCritic.critical_cost` 由 `253.0` 修正为 `254.0`（配合 `consider_footprint: true` 消除 `32.5 cm` 双重膨胀虚碰撞），`ObstaclesCritic.collision_margin_distance: 0.04`。
- `src/cod_navigation/src/cod_bringup/params/singlenav2_params.yaml`
  - 放开全向四方向 `vx_min: -0.35`（同步 `velocity_smoother`）。
- `src/cod_navigation/src/cod_bringup/rviz/layered_debug_nav2.rviz`
  - 启用 `D4_ObstaclePoints_Orange`（`/debug/obstacle_points`，~10 Hz）与 `02_FilteredLivoxCloud`（`/livox/lidar_filtered`，~10 Hz）实时显示导航障碍物点云，关闭无发布的 `02c_ObstacleCloud`。
- `src/cod_nuc_bringup/scripts/nav_wire.py`
  - `valid_command(values)` 平移速度校验上限从 `0.35 m/s` 放开至 `1.0 m/s`（与 C 板固件 `SENTRY_NAVIGATION_MAX_SPEED_M_S = 1.0f` 对齐）。
- `src/cod_nuc_bringup/scripts/robot_self_filter.py`
  - 扩大 3D 自身屏蔽几何体（`chassis_lower_box ±0.46 m`、`turret_column_cyl r=0.46 m`、`gimbal_barrel_box [-0.48..0.55, ±0.35]`、`lidar_mount_cyl r=0.35 m`、`near_halo_radius: 0.58 m`），消除车身/云台自检为障碍。
- `src/cod_nuc_bringup/scripts/sentry_async_workflow.py`
  - 订阅 `/goal_pose`、`/plan` 末点与 `/amcl_pose`（回退 `/Odometry`），实时计算目标箭头相对机器人航向 `goal_yaw_rel_rad` 并写入 `/tmp/sentry_nav_goal_state.json`，供到点后云台小 yaw / 大 yaw 转向。
- `src/cod_nuc_bringup/scripts/auto_localize.py`、`src/cod_nuc_bringup/launch/nuc_hardware.launch.py`、`src/cod_nuc_bringup/CMakeLists.txt`
  - 默认 `cmd_yaw_offset_deg` 修正为 `0.0`（消除 `+45°` 航向系统偏角）。
  - 新增 `auto_localize.py` 启动自动重定位节点（默认 `auto_localize:=true`），启动后优先校验 `.last_amcl_pose.json`，不匹配时用似然场全图粗到精搜索并发布 `/initialpose`，同时提供 `/auto_localize` 触发服务。

## 验证

- **NUC 实机联调验证（2026-12-30，`rm@192.168.1.200`）**：
  - `colcon build --packages-select cod_bringup cod_nuc_bringup cpp_lidar_filter`：3/3 PASS。
  - 在线核对参数：`vx_max = 1.0`、`time_steps = 18`、`wz_max = 0.5`、`yaw_goal_tolerance = 3.15`、`CostCritic.critical_cost = 254.0`、`local_costmap = 10×10 m @ 0.04 m (inflation 0.38)`、`global_costmap (inflation 0.40)`、`cmd_yaw_offset_deg = 0.0`。
  - `controller_server` 日志确认 `PathAngleCritic instantiated with 1 power and 8.000000 weight. Reversing allowed.`。
  - `SelfFilter stats` 确认 `residual_in_nav = 0`，RViz2 实时显示障碍物点云与代价地图，实车穿窄缝避障与平边对齐验证通过。

## 回退

回到提交 `d83e2a0`。
