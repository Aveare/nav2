# 精准障碍物描述与窄缝避让优化说明

分支：`feat/precision-gap-avoidance`（基于 `main` `78de9d4`）

## 目标

解决局部代价地图障碍物膨胀过宽、单点飞点噪点多、静态/实时图层错位叠墙以及恢复后退行为盲退的问题，实现更锐利的障碍物边界描述与窄通道插缝避让。

## 主要改动

1. **多边形自过滤与激光切片精细化**（`src/cod_nuc_bringup/launch/nuc_hardware.launch.py`）
   - 继承 `78de9d4` 的按 `footprint` 多边形过滤自身点云（替代 `0.6 m` 大圆盲区）及 `range_min: 0.0`。
   - 将 `pointcloud_to_laserscan` 高度切片收紧为 `min_height: 0.15`、`max_height: 0.70`（过滤近地斜坡噪点与高处悬挑物），角度增量加密为 `0.25°`（`0.004363323129986 rad`）。
2. **局部代价地图锐化与降噪**（`src/cod_navigation/src/cod_bringup/params/multiplenav2_params.yaml`）
   - `local_costmap` 改为 `6m × 6m`、`resolution: 0.025`（2.5 cm），移除 `static_layer` 仅保留 `stvl_voxel_layer` + `inflation_layer`，避免 AMCL 偏差造成双层厚墙。
   - `stvl_voxel_layer` 改为 `voxel_size: 0.025`、`voxel_decay: 0.15`、`observation_persistence: 0.0`、`origin_z: 0.15`、`min_obstacle_height: 0.15`、`max_obstacle_height: 0.70`、`voxel_min_points: 2`，消除飞点雪花和拖影糊墙。
   - `inflation_radius` 收紧至 `0.42`（`global_costmap` 为 `0.45`）、`cost_scaling_factor` 调整为 `12.0`，保留窄缝中心低代价可通行带。
   - `global_costmap` 更新频率提高至 `5.0 Hz`，同样收紧高度带至 `0.15 ~ 0.70 m`。
3. **MPPI 插缝采样与脱困恢复修复**（`multiplenav2_params.yaml` & `src/cod_navigation/src/pb_nav2_plugins/src/behaviors/back_up_free_space.cpp`）
   - `MPPIController`：`batch_size: 1200`、`iteration_count: 2`、`vx_max/vy_max: 0.12`、`wz_max: 0.30`，`ObstaclesCritic.collision_margin_distance: 0.03`、`CostCritic.cost_weight: 2.0`。
   - `BackUpFreeSpace`：修正代价地图坐标系到 `base_link` 的旋转转换、速度取绝对值、`findBestDirection()` 跨 `±π` 扇区扫描与最大无碰撞距离兜底，并切换至 `local_costmap/get_costmap`（`max_radius: 1.0`）。
4. **AMCL TF 容差与更新阈值**（`src/cod_nuc_bringup/config/hardware_amcl.yaml`）
   - `update_min_d/a: 0.05`、`transform_tolerance: 0.5`。
5. **单元测试同步**（`src/cod_nuc_bringup/test/test_hardware_launch.py`）
   - 更新 `local_costmap` 分辨率、`pointcloud_to_laserscan` 高度及 `velocity_smoother` 速度断言。
