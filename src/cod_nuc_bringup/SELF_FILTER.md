# Robot self-return exclusion

`nuc_hardware.launch.py` starts `robot_self_filter.py`. The default
`self_filter_radius:=0.6` removes every point whose horizontal distance from
`base_link` is at most 0.6 m, regardless of height. This excludes the robot's
own returns; nearby external objects inside that same cylinder are also removed.

The filter uses the transform at the cloud timestamp, including the moving big
yaw and calibrated lidar mount. It preserves the input sensor frame, timestamp,
and complete retained point records so costmap clearing retains the true sensor
origin. Nonfinite points are discarded. Missing timestamped transforms cause
brief queueing followed by dropping stale clouds, without an unfiltered fallback.

Data routes:

- Raw `/livox/lidar` continues to feed LIO.
- `/livox/lidar_filtered` feeds `pointcloud_to_laserscan` and both Nav2 STVL layers.
- `/scan` therefore supplies self-filtered observations to SLAM/localization.

Separately launched Nav2 sessions must also set both
`stvl_voxel_layer.livox_source.topic` values to `/livox/lidar_filtered`.
Existing map cells from earlier scans are not erased by changing the input;
save the old map before starting a fresh mapping session if needed.

Tests cover the radius boundary, vertical cylinder, mounting/yaw transform,
nonfinite points, byte order, organized row padding, and preservation of extra
point fields. Run the package's `test_robot_self_filter.py` and
`test_hardware_launch.py` in the ROS 2 environment.

## NUC verification, 2026-12-05

- Package build succeeded; filter, launch and chassis geometry tests: 16 passed.
- Five-second live check: 48 filtered clouds containing 553,359 points;
  zero points within 0.6 m of `base_link`, minimum retained radius 0.60000168 m.
  The raw-cloud sample contained 414,719 points within the exclusion cylinder.
- `/scan` ran at 10 Hz. Both active Nav2 costmaps were confirmed as subscribers
  of `/livox/lidar_filtered`; mapping RViz now displays this topic as well.
- After restoring the separate drive bridge, lidar, scan and chassis odometry
  ran at 10 Hz, big yaw feedback at 50 Hz, and the local costmap was publishing.
  Drive output is enabled and autoaim disabled; no navigation goal was sent.
- The pre-filter room map was saved on the NUC under
  `/home/rm/cod_deploy/backups/self_filter_20261205/room_before_filter` before
  restarting mapping to avoid retaining old self-return map cells.
