# 将最新哨兵分支合并到 main

日期：2026-12-30

## 修改目的

把 `sentry-git-policy-20261206-160015-sekai` 的最新提交 `150d8f5` 合入 `main`，并保留 `main` 上已有的窄缝避让与速度上限成果。

## 合并范围

- 源分支：`sentry-git-policy-20261206-160015-sekai`（`150d8f5`）
- 目标分支：`main`（合并前为 `2ecc1d8`）
- 合并方式：`--no-ff`
- `main` 独有提交：
  - `bdf5433` 精准 2.5 cm 代价地图、噪声过滤 STVL、BackUpFreeSpace 修复
  - `f6f767d` 收紧 AMCL / LIO 运动噪声与 STVL 衰减
  - `aa34314` 使用不含 spin/wait 的 cod_bringup 行为树，并加强 MPPI 横向避让
  - `2ecc1d8` 速度上限调整到 0.25 m/s、0.50 rad/s、0.50 m/s²

## 冲突处理

自动合并保留了双方都能直接合入的内容。以下文件发生冲突，按更新的哨兵实车参数收口：

- `src/cod_navigation/src/cod_bringup/params/multiplenav2_params.yaml`
- `src/cod_nuc_bringup/config/hardware_amcl.yaml`
- `src/cod_nuc_bringup/launch/nuc_hardware.launch.py`
- `src/cod_nuc_bringup/test/test_hardware_launch.py`

`main` 上的 `BackUpFreeSpace` 修复与 `multiplenav2` 的 `0.25 m/s` / `0.50 rad/s` 限速在哨兵分支中已经存在，合并结果继续保留这些值。行为树继续使用不含 spin/wait 的恢复流程，并保留哨兵分支后续的 0.5 Hz 重规划与清图等待。

## 验证

- 合并前已 `git fetch --prune origin`，`origin/main` 为 `2ecc1d8`，哨兵分支为 `150d8f5`。
- 提交前再次 `git fetch --prune origin`，远端仍无新提交。
- 冲突标记已清除。
- `nuc_hardware.launch.py` 与 `test_hardware_launch.py` 的 Python 语法检查通过。
- 本地核对 `multiplenav2_params.yaml` 仍为 `vx_max: 0.25`、`max_velocity: [0.25, 0.25, 0.50]`。
- `BackUpFreeSpace` 源文件与合并前 `main` 一致。
- 本机没有 ROS 2 / PyYAML，未执行 `colcon test`。
- 本次只更新 GitHub `main`，不部署 NUC，不编译，不启动车辆。

## 回退

如需回到合并前的 `main`，使用 `2ecc1d8`。
