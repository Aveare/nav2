import math
from pathlib import Path
import struct
import sys

import numpy as np
import pytest
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from chassis_geometry import transform
from robot_self_filter import filter_cloud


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
    # Filtered cloud keeps real obstacle + downhill clearing floor (< -0.005m), zero uphill floor >= -0.005m
    uphill_floor_in_filtered = [p for p in f_xyz if p[2] >= -0.005 and abs(p[2] - (-0.05 + slope * p[0])) <= 0.035]
    assert len(uphill_floor_in_filtered) == 0
    for op in obs_pts:
        assert any(math.isclose(p[0], op[0], abs_tol=1e-4) and math.isclose(p[2], op[2], abs_tol=1e-4) for p in f_xyz)
    for fp in fly_pts:
        assert not any(math.isclose(p[0], fp[0], abs_tol=1e-4) and math.isclose(p[2], fp[2], abs_tol=1e-4) for p in f_xyz)
