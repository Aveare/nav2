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
