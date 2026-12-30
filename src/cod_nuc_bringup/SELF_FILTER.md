# Robot self-return exclusion

`nuc_hardware.launch.py` passes its `footprint` polygon to `robot_self_filter.py`.
The 3D chassis box is `±0.340 m` around a 650 mm body, so obstacles 5–8 cm
outside the body stay in `/livox/lidar_filtered`. The turret cylinder is `0.28 m`.
With a nonempty polygon, the filter also removes points inside that body
outline in `base_link`. It preserves external points immediately
outside the outline, including points closer than 0.6 m to the body center.
The polygon is a configured exclusion outline, not a measurement of actual
body panels, wheels, or moving gimbal overhang.

Without a footprint (legacy mapping/direct-node use), the filter retains the
`self_filter_radius:=0.6` cylinder behavior. This fallback also removes external
objects in that cylinder and must not be used to claim near-field avoidance.
With a polygon supplied, the radius does not enlarge the exclusion region.

The filter uses the transform at the cloud timestamp, including moving big yaw
and the lidar mount. Input frame, timestamp and retained point records remain
unchanged, preserving the true sensor origin for costmap clearing. Nonfinite
points are discarded. Missing timestamped transforms cause queueing followed by
dropping stale clouds, without an unfiltered fallback.

Raw `/livox/lidar` feeds LIO. `/livox/lidar_filtered` feeds both Nav2 STVL layers
and `pointcloud_to_laserscan`; `/scan` supplies SLAM/localization. Scan conversion
now sets `range_min=0.0` so it adds no radial blind region beyond body exclusion
and the sensor's own measurement limits. Separately launched Nav2 sessions must
also use `/livox/lidar_filtered` for both STVL observation sources.

`/livox/obstacle_cloud` is visualization only, cropped to a 10 m radius.
Within 1.2 m the current frame is published raw. Beyond 1.2 m, about 1 s of
odom-aligned frames are stacked so 8–10 m walls keep near-field density.
Mid-edge blooming trim starts at 1.2 m so near faces are not thinned.
Outlier density culling only runs inside 4 m; beyond that Mid-360 returns
are too sparse for a 4.5 cm / 3-neighbor gate and real distant walls vanish.

## Stationary test and fix, 2026-12-05

The first 55-second paper-box trial received 538 scans and 545 odometry messages.
Forward distance fell from about 1.2 m to 0.613 m, then jumped back to distant
returns; every scan's nearest return remained at or above 0.6 m. The running
filter excluded a 0.6 m cylinder; scan conversion separately excluded 0.5 m.
This is evidence of a near-field blind region, not a physical stopping test.

The NUC local/global costmaps currently use x=+/-0.4 m, y=+/-0.3 m (80x60 cm).
Firmware records 60x60 cm wheel-center spacing; that does not establish body
outer dimensions. This fix reuses the configured polygon without declaring
its physical dimensions verified. Body-interior returns remain excluded.

Regression tests cover nearby front/side/rear obstacles, polygon boundaries,
both vertex orders, body/sensor transforms, invalid coordinates, and existing
cylinder, endian, padding and record preservation cases. Run
`test_robot_self_filter.py` and `test_hardware_launch.py` locally under ROS 2.
The robot must remain stationary with drive disabled until paper-box retesting
and command-direction/stopping checks are complete. No firmware flashing is
part of this change.
