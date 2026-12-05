#!/usr/bin/env python3
"""Remove body returns in base_link; preserve sensor records and origin."""
import ast
from collections import deque
from copy import deepcopy
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener

from chassis_geometry import transform


def filter_cloud(msg, base_from_sensor, radius, footprint=None):
    matrix = np.asarray(base_from_sensor, dtype=float)
    if not math.isfinite(radius) or radius < 0:
        raise ValueError('radius must be finite and nonnegative')
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError('invalid transform')
    polygon = np.asarray(footprint if footprint is not None else [], dtype=float)
    if polygon.size and (polygon.ndim != 2 or polygon.shape[1] != 2
                         or len(polygon) < 3 or not np.isfinite(polygon).all()):
        raise ValueError('footprint must contain at least 3 finite xy points')
    output = deepcopy(msg)
    output.height, output.width, output.row_step = 1, 0, 0
    output.data = b''
    output.is_dense = True
    if not msg.width or not msg.height:
        return output
    if (msg.point_step <= 0 or msg.row_step < msg.width * msg.point_step
            or len(msg.data) < (msg.height - 1) * msg.row_step + msg.width * msg.point_step):
        raise ValueError('invalid point cloud layout')
    fields = {field.name: field for field in msg.fields}
    axes = []
    for name in ('x', 'y', 'z'):
        field = fields.get(name)
        if (field is None or field.datatype != PointField.FLOAT32 or field.count != 1
                or field.offset < 0 or field.offset + 4 > msg.point_step):
            raise ValueError('XYZ must be scalar FLOAT32 fields inside point_step')
        axes.append(np.ndarray(
            (msg.height, msg.width), dtype='>f4' if msg.is_bigendian else '<f4',
            buffer=msg.data, offset=field.offset, strides=(msg.row_step, msg.point_step)))
    xyz = np.stack(axes, axis=-1).astype(np.float64)
    base = xyz @ matrix[:3, :3].T + matrix[:3, 3]
    if polygon.size:
        x, y = base[..., 0], base[..., 1]
        inside = np.zeros(x.shape, dtype=bool)
        boundary = np.zeros(x.shape, dtype=bool)
        for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
            dx, dy = b - a
            cross = (x - a[0]) * dy - (y - a[1]) * dx
            boundary |= ((np.abs(cross) <= 1e-6 * math.hypot(dx, dy))
                         & (x >= min(a[0], b[0]) - 1e-6)
                         & (x <= max(a[0], b[0]) + 1e-6)
                         & (y >= min(a[1], b[1]) - 1e-6)
                         & (y <= max(a[1], b[1]) + 1e-6))
            if dy != 0:
                inside ^= (((a[1] > y) != (b[1] > y))
                           & (x < a[0] + (y - a[1]) * dx / dy))
        outside = ~(inside | boundary)
    else:
        outside = np.sum(base[..., :2] ** 2, axis=-1) > (radius + 1e-6) ** 2
    keep = np.isfinite(base).all(axis=-1) & outside
    records = np.ndarray((msg.height, msg.width, msg.point_step), dtype=np.uint8,
                         buffer=msg.data, strides=(msg.row_step, msg.point_step, 1))
    output.width = int(np.count_nonzero(keep))
    output.row_step = output.width * msg.point_step
    output.data = records[keep].tobytes()
    return output


class RobotSelfFilter(Node):
    def __init__(self):
        super().__init__('robot_self_filter')
        self.radius = float(self.declare_parameter('radius', 0.6).value)
        self.footprint = ast.literal_eval(self.declare_parameter('footprint', '[]').value)
        self.max_age = float(self.declare_parameter('max_sample_age', 0.3).value)
        if not math.isfinite(self.radius) or self.radius < 0:
            raise ValueError('radius must be finite and nonnegative')
        if not math.isfinite(self.max_age) or self.max_age <= 0:
            raise ValueError('max_sample_age must be finite and positive')
        filter_cloud(PointCloud2(), np.eye(4), self.radius, self.footprint)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending = deque(maxlen=5)
        self.publisher = self.create_publisher(PointCloud2, '/livox/lidar_filtered', 5)
        self.subscription = self.create_subscription(
            PointCloud2, '/livox/lidar', self.pending.append, qos_profile_sensor_data)
        self.timer = self.create_timer(0.01, self.process)

    def process(self):
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds / 1e9
            if not msg.header.frame_id or stamp.nanoseconds == 0 or age > self.max_age or age < -0.05:
                self.pending.popleft()
                self.get_logger().warning('Dropping cloud with invalid or stale timestamp/frame', throttle_duration_sec=5.0)
                continue
            try:
                tf = self.buffer.lookup_transform('base_link', msg.header.frame_id, stamp).transform
            except TransformException:
                # Wait for timestamp-bracketing yaw TF; never substitute latest TF or raw cloud.
                self.get_logger().warning('Waiting for cloud-time base_link TF', throttle_duration_sec=5.0)
                return
            self.pending.popleft()
            try:
                matrix = transform([tf.translation.x, tf.translation.y, tf.translation.z],
                                   [tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w])
                self.publisher.publish(filter_cloud(msg, matrix, self.radius, self.footprint))
            except ValueError as exc:
                self.get_logger().error(str(exc), throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = RobotSelfFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
