# 近距 5–8 cm 撞障与点云精度

日期：2026-12-30  
分支：`sentry-near-obstacle-cloud-20261230-113500-mmwl`（基于 `main` `1b996e4`）

## 修改目的

实车靠近障碍物约 5–8 cm 时轨迹会走偏并发生碰撞，同时障碍点云轮廓偏粗。本次只在本地改导航参数和自过滤几何，不部署 NUC，不编译，不启动车辆。同日已把车上 8 个现场差异收回本分支；`multiplenav2_params.yaml` 以现场 MPPI 权重为底，再叠本文的近距余量和膨胀，详见 `2026-12-30-nuc-field-import.md`。

## 原因

1. `chassis_lower_box` 用 `±0.45~0.48 m`，大于 650 mm 底盘半宽 `0.325 m`。障碍物在车体外侧 5–8 cm 时，点落在 `0.375~0.405 m`，被当成车体点删掉，近距代价地图变空，MPPI 继续往里走。
2. 云台柱 `turret_column_cyl` 半径 `0.46 m`，会把车旁中高障碍一并吃掉。
3. `multiplenav2` 默认近距余量只有 `collision_margin_distance: 0.03`，局部膨胀 `0.36 m` 小于 650 mm 方形外接圆；`GoalCritic` 权重高于 `PathFollow`，近障时会被目标点拉偏。
4. `singlenav2` 的局部膨胀 `0.48 m` 小于带 padding 的方形外接圆约 `0.51 m`，四角没有完整势场。
5. 障碍点云 12 mm 体素质心、全局 STVL 15 mm，把近处表面抹粗。

## 修改文件与行为变化

- `src/cod_nuc_bringup/scripts/robot_self_filter.py`
  - 底盘自过滤收到 `±0.340 m`（650 mm + 1.5 cm），云台柱收到 `0.28 m`
  - 近场光晕半径收到 `0.42 m`
  - `/livox/obstacle_cloud`：半径 10 m；1.2 m 内只用当前帧，1.2–10 m 叠约 10 帧 odom 对齐点，远处墙面密度接近近场；位姿跳变才清空历史
  - 离群点密度过滤只在 4 m 内生效；4–10 m 稀疏回波不再被 4.5 cm/3 邻域删掉
- `src/cod_navigation/src/cod_bringup/params/singlenav2_params.yaml` / `multiplenav2_params.yaml`
  - 近距碰撞余量 `10 cm`
  - 局部分辨率 `3 mm`，STVL 体素 `5 mm`（避免 3 mm 在 odom 大坐标下 PCL 溢出）
  - 局部膨胀 `14 cm`、衰减 22：给 MPPI 势场绕多障碍/S弯/移动障碍，又不会涂成 80 cm 圆饼
  - 全局膨胀 `18 cm`；无进展恢复 `6 s`，避免顶推烧电机
  - 四角靠 `consider_footprint` + 10 cm 余量
  - MPPI `vx_min: 0`：禁止倒车，规划正确时不再用负 vx 沿路径倒着跟
  - 线速度升到下位机上限 `0.35 m/s`（MPPI + velocity_smoother）
  - 全局 Livox STVL `obstacle_range` 10 m、`raytrace_range` 11 m（局部代价图仍是 3 m 窗口，不放大）
- 行为树重规划 `5 Hz`（单点原先 0.5 Hz 跟不上移动障碍）
- 多车 yaml 默认 footprint 改为 650 mm；全局更新 5 Hz；RealSense `voxel_min_points` 1；单车 `prune_distance` 0.8
- `layered_debug_nav2.rviz`：障碍点云点尺寸 `5 mm`→`2 mm`
- `src/cod_nuc_bringup/test/test_robot_self_filter.py`
  - 增加 5–8 cm 近障必须保留的回归，并按缩小后的车体盒子更新自点

## 验证

- 修改前已核对 `origin/main` 为 `1b996e4`。
- 本地用 ROS 消息 stub 跑自过滤 / RMCV / nav_wire / chassis / center_point：43 passed。
- 本机没有 ROS 2，未跑 `colcon test`。
- 2026-12-30 已 SSH 写入 NUC `/home/rm/cod_ws` 源码（8 个有差异文件，现场 USB/workflow 未覆盖）。`install/` 为指向 `src` 的符号链接，无需 colcon。未重启、未编译、未烧录。当前 `ros2 launch`（PID 13763，12-29 22:30 起）仍在跑旧进程，需人工重启导航后新参数和自过滤才生效。

## 回退

回到 `1b996e4`。
