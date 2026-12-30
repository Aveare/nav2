import math
from collections import deque
from pathlib import Path
import struct
import sys

import numpy as np
import pytest
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from chassis_geometry import transform
from robot_self_filter import accumulate_far_obstacle_points, filter_cloud


def cloud(points, bigendian=False, width=None, padding=0):
    msg = PointCloud2()
    msg.header.frame_id = 'livox_frame'
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456
    msg.width = width or len(points)
    msg.height = len(points) // msg.width
    msg.point_step = 16
    msg.row_step = msg.width * msg.point_step + padding
    msg.is_bigendian = bigendian
    msg.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    rows = []
    for row in range(msg.height):
        rows.append(b''.join(struct.pack('>fffI' if bigendian else '<fffI', *p)
                             for p in points[row*msg.width:(row+1)*msg.width]) + b'P'*padding)
    msg.data = b''.join(rows)
    return msg


def test_cylinder_boundary_and_nonfinite():
    msg = cloud([(0.6, 0., 9., 1), (0., -0.6, -9., 2),
                 (0.601, 0., 0., 3), (0.5, 0.5, 0., 4), (math.nan, 1., 1., 5)])
    output = filter_cloud(msg, np.eye(4), 0.6)
    assert output.width == 2
    assert bytes(output.data) == bytes(msg.data)[32:64]
    assert output.header == msg.header
    assert output.fields == msg.fields
    assert output.is_dense
    assert msg.width == 5


def test_body_center_offset_with_yaw_and_inverted_mount():
    # 90-degree yaw and inverted lidar: sensor x becomes base y.
    matrix = transform([0., -0.053, 0.474], [2**-0.5, 2**-0.5, 0., 0.])
    msg = cloud([(0.61, 0., 0., 1), (-0.56, 0., 0., 2)])
    output = filter_cloud(msg, matrix, 0.6)
    assert output.width == 1
    assert bytes(output.data) == bytes(msg.data)[16:32]


@pytest.mark.parametrize('bigendian', [False, True])
def test_organized_padding_and_extra_bytes(bigendian):
    msg = cloud([(0., 0., 1., 0xDEADBEEF), (1., 0., 2., 0x12345678),
                 (0., 2., 3., 0xABCDEF12), (0., 0., 4., 0)], bigendian, 2, 7)
    output = filter_cloud(msg, np.eye(4), 0.6)
    assert (output.width, output.height, output.row_step) == (2, 1, 32)
    assert output.is_bigendian == bigendian
    assert bytes(output.data) == bytes(msg.data)[16:32] + bytes(msg.data)[39:55]


@pytest.mark.parametrize('radius', [-1., math.nan, math.inf])
def test_invalid_radius(radius):
    with pytest.raises(ValueError, match='radius'):
        filter_cloud(cloud([(1., 0., 0., 0)]), np.eye(4), radius)


def test_invalid_layout():
    msg = cloud([(1., 0., 0., 0)])
    msg.row_step = 1
    with pytest.raises(ValueError, match='layout'):
        filter_cloud(msg, np.eye(4), .6)


@pytest.mark.parametrize('reverse', [False, True])
def test_footprint_preserves_nearby_external_obstacles(reverse):
    polygon = [[.4, .3], [.4, -.3], [-.4, -.3], [-.4, .3]]
    if reverse:
        polygon.reverse()
    msg = cloud([(.4, 0., 0., 1), (0., -.3, 0., 2), (.4, .3, 0., 3),
                 (.45, 0., 0., 4), (0., .35, 0., 5), (-.45, 0., 0., 6),
                 (0., -.35, 0., 7), (.2, .2, 0., 8), (math.nan, 0., 0., 9)])
    output = filter_cloud(msg, np.eye(4), .6, polygon)
    assert output.width == 4
    assert bytes(output.data) == bytes(msg.data)[48:112]
    assert output.header == msg.header


def test_footprint_uses_cloud_time_body_transform():
    matrix = transform([0., 0., .474], [0., 0., 2**-.5, 2**-.5])
    polygon = [[.4, .3], [.4, -.3], [-.4, -.3], [-.4, .3]]
    msg = cloud([(.35, 0., 0., 1), (0., .35, 0., 2)])
    output = filter_cloud(msg, matrix, .6, polygon)
    assert bytes(output.data) == bytes(msg.data)[:16]


@pytest.mark.parametrize('polygon', [[[0., 0.]], [[0., 0., 0.]] * 3,
                                    [[0., 0.], [1., 0.], [0., math.nan]]])
def test_invalid_footprint(polygon):
    with pytest.raises(ValueError, match='footprint'):
        filter_cloud(cloud([(1., 0., 0., 0)]), np.eye(4), .6, polygon)


def test_tilted_ground_and_isolated_outlier_filtering():
    # Simulate a 2-degree tilted floor (z = -0.05 + x * tan(2 deg)):
    # uphill floor at x=2..4m reaches z = +0.02..+0.09m (crosses naive 0.02m threshold).
    slope = math.tan(math.radians(2.0))
    pts = []
    for ix in range(-15, 21):
        x = ix * 0.2
        for iy in range(-5, 6):
            y = iy * 0.2
            if math.hypot(x, y) < 0.6:
                continue
            pts.append((x, y, -0.05 + slope * x, 10))
    # Add a dense real low obstacle (e.g. stool leg / wheel cluster) at (2.0, 0.0, z=0.12..0.24)
    obs_pts = [(2.0 + 0.01 * dx, 0.01 * dy, 0.12 + 0.03 * dz, 99)
               for dx in range(3) for dy in range(3) for dz in range(4)]
    # Add 3 isolated stray fly-points in open empty space
    fly_pts = [(1.2, 0.8, 0.25, 1), (-1.5, 1.0, 0.30, 2), (2.5, -1.2, 0.18, 3)]
    msg = cloud(pts + obs_pts + fly_pts)

    filtered, ground, obstacles = filter_cloud(
        msg, np.eye(4), 0.35,
        enable_ground_filter=True,
        enable_outlier_filter=True,
        return_layers=True,
    )
    # Extract xyz from packed outputs
    def unpack_xyz(pc):
        return [struct.unpack_from('<fff', pc.data, i * 16) for i in range(pc.width)]

    f_xyz = unpack_xyz(filtered)
    g_xyz = unpack_xyz(ground)
    o_xyz = unpack_xyz(obstacles)

    # All floor points detected in ground_cloud
    assert len(g_xyz) == len(pts)
    # Obstacle layer retains the full 36-point real obstacle and drops all 3 fly-points
    assert len(o_xyz) == len(obs_pts)
    # Filtered cloud drops ALL ground-plane points (immune to odom Z/tilt drift) and all fly-points, keeping real obstacle
    assert len(f_xyz) == len(obs_pts)
    for op in obs_pts:
        assert any(math.isclose(p[0], op[0], abs_tol=1e-4) and math.isclose(p[2], op[2], abs_tol=1e-4) for p in f_xyz)
    for fp in fly_pts:
        assert not any(math.isclose(p[0], fp[0], abs_tol=1e-4) and math.isclose(p[2], fp[2], abs_tol=1e-4) for p in f_xyz)


def test_3d_multiframe_self_filter_tracks_rotating_turret_and_preserves_near_obstacles():
    from robot_self_filter import DEFAULT_SELF_FILTER_PRIMITIVES

    # Simulate big_yaw rotated +90 deg relative to base_link (sensor in big_yaw_link frame for simplicity)
    yaw_rad = math.radians(90.0)
    base_from_big_yaw = transform([0.0, 0.0, 0.0], [0.0, 0.0, math.sin(yaw_rad / 2), math.cos(yaw_rad / 2)])
    big_yaw_from_sensor = np.eye(4)
    base_from_sensor = base_from_big_yaw @ big_yaw_from_sensor

    # Points in sensor (=big_yaw_link) coordinates:
    # 1. Gun barrel protrusion at +0.40m along big_yaw +X, z=0.40m -> MUST be filtered as self
    # 2. Rear chassis corner at base_link (-0.33, -0.10, 0.10) => in big_yaw (-0.10, +0.33, 0.10) -> MUST be filtered as self
    # 3. Close external obstacle right beside turret at big_yaw (0.0, -0.48, 0.35) -> base_link (+0.48, 0.0, 0.35), outside all 3D boxes -> MUST BE KEPT!
    # 4. Close external low obstacle in front of chassis at base_link (+0.52, 0.0, 0.12) => big_yaw (0.0, -0.52, 0.12) -> MUST BE KEPT!
    pts = [
        (0.40, 0.0, 0.40, 1),    # barrel (self in big_yaw_link)
        (-0.10, 0.33, 0.10, 2),  # rear chassis corner (self in base_link)
        (0.0, -0.48, 0.35, 3),   # close external obstacle beside turret (KEEP!)
        (0.0, -0.52, 0.12, 4),   # close external low obstacle in front of chassis (KEEP!)
    ]
    msg = cloud(pts)
    filtered, diag = filter_cloud(
        msg, base_from_sensor, 0.36,
        self_primitives=DEFAULT_SELF_FILTER_PRIMITIVES,
        frame_transforms={'base_link': base_from_sensor, 'big_yaw_link': big_yaw_from_sensor, 'livox_frame': np.eye(4)},
        return_diagnostics=True,
    )
    assert diag['stats']['raw_points'] == 4
    assert diag['stats']['self_filtered_points'] == 2
    assert diag['stats']['remaining_after_self_filter'] == 2
    assert diag['stats']['residual_inside_nav_footprint'] == 0
    assert filtered.width == 2
    assert bytes(filtered.data) == bytes(msg.data)[32:64]


def test_combine_radius_and_footprint_uses_union():
    # Footprint is smaller (+/-0.2) than radius (0.4), point at (0.3, 0) must be filtered when union is enabled!
    polygon = [[0.2, 0.2], [0.2, -0.2], [-0.2, -0.2], [-0.2, 0.2]]
    msg = cloud([(0.3, 0.0, 0.2, 1), (0.5, 0.0, 0.2, 2)])
    out = filter_cloud(msg, np.eye(4), 0.4, polygon, combine_radius_and_footprint=True)
    assert out.width == 1
    assert bytes(out.data) == bytes(msg.data)[16:32]


def test_time_sliced_base_tf_compensates_intra_scan_yaw():
    from robot_self_filter import DEFAULT_SELF_FILTER_PRIMITIVES
    # Slice 0 at yaw=0 deg: point (-0.33, 0.0, 0.10) is inside chassis_lower_box ±0.340 -> filtered!
    # Slice 1 at yaw=90 deg: point (0.0, 0.33, 0.10) rotates to base (-0.33, 0.0, 0.10) -> ALSO filtered!
    # Slice 1 at yaw=90 deg: point (0.0, -0.55, 0.10) rotates to base (+0.55, 0.0, 0.10) -> KEPT!
    yaw90 = math.radians(90.0)
    m0 = np.eye(4)
    m1 = transform([0.0, 0.0, 0.0], [0.0, 0.0, math.sin(yaw90 / 2), math.cos(yaw90 / 2)])
    msg = cloud([(-0.33, 0.0, 0.10, 1), (0.0, 0.33, 0.10, 2), (0.0, -0.55, 0.10, 3)])
    slices = [(m0, np.array([True, False, False])), (m1, np.array([False, True, True]))]
    out, diag = filter_cloud(
        msg, m0, 0.34,
        self_primitives=DEFAULT_SELF_FILTER_PRIMITIVES,
        frame_transforms={'base_link': m0, 'big_yaw_link': np.eye(4), 'livox_frame': np.eye(4)},
        base_time_slices=slices,
        return_diagnostics=True,
    )
    assert out.width == 1
    assert diag['stats']['self_filtered_points'] == 2
    assert diag['stats']['residual_inside_nav_footprint'] == 0
    assert diag['stats']['nearest_obstacle_dist_m'] == 0.55


def test_motion_deskew_corrects_intra_scan_smear_and_blocks_center_leak():
    from robot_self_filter import DEFAULT_SELF_FILTER_PRIMITIVES
    # Simulate robot rotating +10 deg and translating +0.05m in X during the 100ms scan:
    # A real static wall point at (2.0, 0.0, 0.30) in t_ref frame appears shifted in slice 1;
    # deskew_slices maps slice 1 back to t_ref so output XYZ lands at (2.0, 0.0, 0.30) with zero smear!
    # Meanwhile a moving-corner point that deskews into r<=0.31m is blocked by the post-deskew guard.
    ang = math.radians(10.0)
    delta = transform([0.05, 0.0, 0.0], [0.0, 0.0, math.sin(ang / 2), math.cos(ang / 2)])
    inv_delta = np.linalg.inv(delta)
    p_wall_ref = np.array([2.0, 0.0, 0.30])
    p_wall_s1 = p_wall_ref @ inv_delta[:3, :3].T + inv_delta[:3, 3]
    # Point slightly outside box in s1 but deskews into robot center (0.10, 0.0, 0.30)
    p_leak_s1 = np.array([0.10, 0.0, 0.30]) @ inv_delta[:3, :3].T + inv_delta[:3, 3]
    msg = cloud([
        (2.0, 0.0, 0.30, 11),
        (float(p_wall_s1[0]), float(p_wall_s1[1]), float(p_wall_s1[2]), 22),
        (float(p_leak_s1[0]), float(p_leak_s1[1]), float(p_leak_s1[2]), 33),
    ])
    deskew = [
        (np.eye(4), np.array([True, False, False])),
        (delta, np.array([False, True, True])),
    ]
    out, diag = filter_cloud(
        msg, np.eye(4), 0.31,
        self_primitives=DEFAULT_SELF_FILTER_PRIMITIVES,
        frame_transforms={'base_link': np.eye(4), 'big_yaw_link': np.eye(4), 'livox_frame': np.eye(4)},
        deskew_slices=deskew,
        nav_footprint_radius=0.31,
        return_diagnostics=True,
    )
    assert out.width == 2
    assert diag['stats']['deskewed'] is True
    assert diag['stats']['residual_inside_nav_footprint'] == 0
    pts_out = [struct.unpack_from('<fffI', out.data, i * 16) for i in range(out.width)]
    for x, y, z, _ in pts_out:
        assert math.isclose(x, 2.0, abs_tol=1e-4)
        assert math.isclose(y, 0.0, abs_tol=1e-4)
        assert math.isclose(z, 0.30, abs_tol=1e-4)
    assert [p[3] for p in pts_out] == [11, 22]


def test_cached_ground_plane_fallback_prevents_moving_floor_dump():
    # Sparse moving frame has too few floor points (< ground_min_inliers=80) for RANSAC,
    # so fallback_ground_plane must still remove the floor points while preserving the obstacle!
    floor_pts = [(1.0 + 0.1 * i, 0.0, -0.02, 1) for i in range(10)]
    obs_pts = [(1.5, 0.0, 0.25, 2), (1.5, 0.02, 0.27, 3)]
    msg = cloud(floor_pts + obs_pts)
    cached_plane = (np.array([0.0, 0.0, 1.0]), 0.02)  # z = -0.02 floor plane
    out, diag = filter_cloud(
        msg, np.eye(4), 0.31,
        enable_ground_filter=True,
        ground_min_inliers=80,
        fallback_ground_plane=cached_plane,
        return_diagnostics=True,
    )
    assert diag['stats']['ground_used_cache'] is True
    assert diag['stats']['ground_points'] == len(floor_pts)
    assert out.width == len(obs_pts)


def test_front_corner_and_small_yaw_barrel_sweep_filtered():
    from robot_self_filter import DEFAULT_SELF_FILTER_PRIMITIVES
    # Front chassis corner at (+0.32, +0.32, 0.15), deck at (+0.33, 0.0, 0.20),
    # barrel at (+0.36, +0.12, 0.42),
    # PLUS near-wheel real obstacle at (+0.40, 0.0, 0.15) that MUST BE PRESERVED!
    msg = cloud([
        (0.32, 0.32, 0.15, 1),
        (0.33, 0.00, 0.20, 2),
        (0.36, 0.12, 0.42, 3),
        (0.40, 0.00, 0.15, 4),
    ])
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        self_primitives=DEFAULT_SELF_FILTER_PRIMITIVES,
        frame_transforms={'base_link': np.eye(4), 'big_yaw_link': np.eye(4), 'livox_frame': np.eye(4)},
        return_diagnostics=True,
    )
    assert out.width == 1
    assert diag['stats']['self_filtered_points'] == 3
    assert diag['stats']['residual_inside_nav_footprint'] == 0
    assert diag['stats']['nearest_obstacle_dist_m'] == 0.40


def test_near_field_5_to_8cm_obstacle_is_kept():
    from robot_self_filter import DEFAULT_SELF_FILTER_PRIMITIVES
    # 650 mm chassis half-width is 0.325 m. Obstacles 5 cm and 8 cm outside the body
    # sit at 0.375 m and 0.405 m and must remain in the navigation cloud.
    msg = cloud([
        (0.32, 0.00, 0.12, 1),
        (0.375, 0.00, 0.12, 2),
        (0.405, 0.00, 0.12, 3),
        (0.00, 0.390, 0.18, 4),
    ])
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        self_primitives=DEFAULT_SELF_FILTER_PRIMITIVES,
        frame_transforms={'base_link': np.eye(4), 'big_yaw_link': np.eye(4), 'livox_frame': np.eye(4)},
        return_diagnostics=True,
    )
    assert diag['stats']['self_filtered_points'] == 1
    assert out.width == 3
    assert diag['stats']['nearest_obstacle_dist_m'] == 0.375
    kept = [struct.unpack_from('<fffI', out.data, i * 16)[3] for i in range(out.width)]
    assert kept == [2, 3, 4]


def test_livox_tag_and_near_halo_ghost_rejection_preserves_dense_near_obstacle():
    # Build a Livox-like cloud with uint8 `tag` field at offset 16:
    # - 4 sparse self-grazing ghost points at (-0.07, -0.50, 0.06) (2 with tag=2, 2 with tag=0) -> ALL rejected!
    # - 12 dense real stool-leg points at (+0.52, 0.0, 0.10..0.22) with tag=0 -> ALL kept!
    # - 1 far stray point with tag=2 at (1.5, 0.0, 0.30) -> rejected by tag filter!
    pts = [
        (-0.07, -0.50, 0.06, 3.0, 2),
        (-0.07, -0.51, 0.07, 3.0, 2),
        (-0.07, -0.50, 0.08, 4.0, 0),
        (-0.07, -0.51, 0.09, 4.0, 0),
        (1.50, 0.00, 0.30, 5.0, 2),
    ] + [
        (0.52 + 0.01 * dx, 0.01 * dy, 0.10 + 0.03 * dz, 40.0, 0)
        for dx in range(2) for dy in range(2) for dz in range(3)
    ]
    msg = PointCloud2()
    msg.header.frame_id = 'livox_frame'
    msg.header.stamp.sec = 10
    msg.width = len(pts)
    msg.height = 1
    msg.point_step = 17
    msg.row_step = msg.width * 17
    msg.is_bigendian = False
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name='tag', offset=16, datatype=2, count=1),
    ]
    msg.data = b''.join(struct.pack('<ffffB', *p) for p in pts)
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        enable_livox_tag_filter=True,
        enable_outlier_filter=True,
        outlier_cell_size=0.045,
        outlier_min_neighbors=3,
        near_halo_radius=0.65,
        near_halo_cell_size=0.06,
        near_halo_min_neighbors=8,
        return_diagnostics=True,
    )
    assert diag['stats']['tag_removed_points'] == 3
    assert out.width == 12
    assert diag['stats']['nearest_obstacle_dist_m'] >= 0.51


def test_obstacle_cloud_max_z_caps_ceiling_while_preserving_mm_precision():
    # Obstacle at (1.234, -0.567, 0.321) stays millimeter-exact; ceiling at z=1.80m is capped out of obstacle_cloud
    # while filtered_msg keeps full height for STVL clearing rays.
    msg = cloud([
        (1.234, -0.567, 0.321, 10),
        (1.234, -0.567, 1.800, 20),
    ])
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        obstacle_cloud_max_z=0.85,
        return_diagnostics=True,
        pack_clouds={'obstacle_cloud'},
    )
    assert out.width == 2
    obs = diag['obstacle_cloud']
    assert obs.width == 1
    x, y, z, _ = struct.unpack_from('<fffI', obs.data, 0)
    assert math.isclose(x, 1.234, abs_tol=1e-4)
    assert math.isclose(y, -0.567, abs_tol=1e-4)
    assert math.isclose(z, 0.321, abs_tol=1e-4)


def test_mid_edge_blooming_filter_trims_sparse_fringe_preserves_solid_surface():
    # Solid obstacle face at x=1.20m (12 dense points) + 3 sparse grazing fringe points 8cm outside at x=1.28m
    solid = [(1.20 + 0.005 * dx, 0.005 * dy, 0.20 + 0.01 * dz, 30)
             for dx in range(2) for dy in range(2) for dz in range(3)]
    fringe = [(1.28, 0.12, 0.22, 4), (1.285, 0.125, 0.225, 4), (1.29, 0.12, 0.23, 5)]
    msg = cloud(solid + fringe)
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        enable_outlier_filter=True,
        outlier_cell_size=0.045,
        outlier_min_neighbors=3,
        mid_edge_radius=3.0,
        mid_edge_cell_size=0.035,
        mid_edge_min_neighbors=6,
        return_diagnostics=True,
    )
    assert out.width == len(solid)
    assert diag['stats']['outlier_removed_points'] == len(fringe)


def test_obstacle_cloud_max_range_strips_distant_clutter_only_in_viz_cloud():
    msg = cloud([
        (1.20, 0.00, 0.30, 20),  # inside 2.5m ROI -> kept in both
        (4.50, 0.00, 0.30, 20),  # distant wall clutter > 2.5m -> stripped from obstacle_cloud, kept in filtered
    ])
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        obstacle_cloud_max_z=0.85,
        obstacle_cloud_max_range=2.5,
        return_diagnostics=True,
        pack_clouds={'obstacle_cloud'},
    )
    assert out.width == 2
    assert diag['obstacle_cloud'].width == 1


def test_sparse_8m_wall_survives_when_outlier_capped_near():
    pts = [(8.0, 0.10 * i, 0.30, 20) for i in range(-5, 6)]
    msg = cloud(pts)
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        enable_outlier_filter=True,
        outlier_cell_size=0.045,
        outlier_min_neighbors=3,
        outlier_max_range=4.0,
        obstacle_cloud_max_z=0.85,
        obstacle_cloud_max_range=10.0,
        return_diagnostics=True,
        pack_clouds={'obstacle_cloud'},
    )
    assert out.width == len(pts)
    assert diag['obstacle_cloud'].width == len(pts)


def test_obstacle_cloud_keeps_points_inside_10m_radius():
    msg = cloud([
        (9.50, 0.00, 0.30, 20),   # inside 10m ROI -> kept in viz cloud
        (12.00, 0.00, 0.30, 20),  # beyond 10m -> stripped from obstacle_cloud only
    ])
    out, diag = filter_cloud(
        msg, np.eye(4), 0.34,
        obstacle_cloud_max_z=0.85,
        obstacle_cloud_max_range=10.0,
        return_diagnostics=True,
        pack_clouds={'obstacle_cloud'},
    )
    assert out.width == 2
    assert diag['obstacle_cloud'].width == 1


def test_far_obstacle_frames_stack_while_near_stays_current():
    history = deque(maxlen=10)
    pose = np.eye(4)
    near = np.array([[0.40, 0.00, 0.20]])
    far_a = np.array([[8.00, 0.00, 0.30]])
    far_b = np.array([[8.00, 0.10, 0.30]])
    out1, pose1 = accumulate_far_obstacle_points(
        np.vstack((near, far_a)), pose, history, near_range=1.2)
    assert len(out1) == 2
    out2, _ = accumulate_far_obstacle_points(
        np.vstack((np.array([[0.50, 0.00, 0.20]]), far_b)), pose1, history, near_range=1.2,
        last_pose=pose1)
    xs = set(np.round(out2[:, 0], 2))
    ys = set(np.round(out2[:, 1], 2))
    assert 0.50 in xs
    assert 0.40 not in xs
    assert 8.00 in xs
    assert 0.00 in ys and 0.10 in ys


def test_far_obstacle_history_clears_on_pose_jump():
    history = deque(maxlen=10)
    pose0 = np.eye(4)
    pose1 = np.eye(4)
    pose1[0, 3] = 0.40
    accumulate_far_obstacle_points(
        np.array([[8.00, 0.00, 0.30]]), pose0, history, near_range=1.2)
    out, _ = accumulate_far_obstacle_points(
        np.array([[8.20, 0.00, 0.30]]), pose1, history, near_range=1.2,
        last_pose=pose0, max_trans_m=0.15, max_rot_rad=0.20)
    assert len(out) == 1
    assert abs(out[0, 0] - 8.20) < 1e-6


def test_voxel_centroid_sharpen_reduces_surface_noise():
    from robot_self_filter import voxel_centroid_sharpen
    # 4 noisy measurements scattered around true wall x=1.004m inside one 12mm voxel [0.996, 1.008) -> snaps to exact centroid
    pts = np.array([
        [1.001, 0.002, 0.205],
        [1.007, 0.004, 0.207],
        [1.003, 0.006, 0.209],
        [1.005, 0.008, 0.211],
        [2.000, 0.000, 0.200],
    ], dtype=np.float64)
    out = voxel_centroid_sharpen(pts, leaf_size=0.012, min_points=1)
    assert len(out) == 2
    wall = out[np.argmin(np.abs(out[:, 0] - 1.0))]
    assert math.isclose(wall[0], 1.004, abs_tol=1e-6)


def test_2mm_sharpen_and_near_passthrough_keep_3mm_surface_gap():
    from robot_self_filter import voxel_centroid_sharpen
    # Two faces 3 mm apart at 0.55 m collapse inside a 5 mm leaf but stay distinct at 2 mm.
    pts = np.array([
        [0.550, 0.0, 0.20],
        [0.553, 0.0, 0.20],
        [2.000, 0.0, 0.20],
        [2.001, 0.0, 0.20],
    ], dtype=np.float64)
    merged = voxel_centroid_sharpen(pts, leaf_size=0.005)
    fine = voxel_centroid_sharpen(pts, leaf_size=0.002)
    assert len(merged) == 2
    assert len(fine) == 3
    raw_near = voxel_centroid_sharpen(
        pts, leaf_size=0.005, passthrough_range=1.2, origin=np.zeros(3))
    near = raw_near[np.linalg.norm(raw_near, axis=1) < 1.0]
    assert len(near) == 2
    assert sorted(near[:, 0].tolist()) == pytest.approx([0.550, 0.553], abs=1e-9)


def test_mid_edge_skips_near_field_so_sparse_face_stays():
    from robot_self_filter import filter_cloud
    # Four points at 0.60 m are sparse enough for mid-edge (min 6) to delete, but must
    # remain as a near obstacle once mid-edge starts at 1.2 m.
    pts = [(0.60, 0.00, 0.20, 1), (0.60, 0.02, 0.20, 2),
           (0.62, 0.00, 0.22, 3), (0.62, 0.02, 0.22, 4)]
    msg = cloud(pts)
    wiped, wiped_diag = filter_cloud(
        msg, np.eye(4), 0.34,
        enable_outlier_filter=True,
        outlier_cell_size=0.045,
        outlier_min_neighbors=3,
        near_halo_radius=0.0,
        mid_edge_radius=3.0,
        mid_edge_cell_size=0.040,
        mid_edge_min_neighbors=6,
        mid_edge_min_range=0.0,
        return_diagnostics=True,
    )
    assert wiped.width == 0
    kept, kept_diag = filter_cloud(
        msg, np.eye(4), 0.34,
        enable_outlier_filter=True,
        outlier_cell_size=0.045,
        outlier_min_neighbors=3,
        near_halo_radius=0.0,
        mid_edge_radius=3.0,
        mid_edge_cell_size=0.040,
        mid_edge_min_neighbors=6,
        mid_edge_min_range=1.2,
        return_diagnostics=True,
    )
    assert kept.width == 4
    assert kept_diag['stats']['nearest_obstacle_dist_m'] == pytest.approx(0.60, abs=1e-3)
