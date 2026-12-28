#!/usr/bin/env python3
"""Remove body returns, tilted ground leaks, and isolated outliers in base_link."""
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


def estimate_ground_plane(points_xyz, *, min_z=-0.30, max_z=0.18, min_range_xy=0.45,
                          distance_threshold=0.035, max_tilt_deg=8.0, min_inliers=120,
                          max_origin_z_abs=0.25, iterations=32):
    """Fit tilted floor plane a*x + b*y + c*z + d = 0 (c > 0) in base_link via RANSAC+SVD."""
    if len(points_xyz) < min_inliers:
        return None
    r_xy_sq = points_xyz[:, 0] ** 2 + points_xyz[:, 1] ** 2
    cand_mask = ((points_xyz[:, 2] >= min_z) & (points_xyz[:, 2] <= max_z)
                 & (r_xy_sq >= min_range_xy ** 2))
    cands = points_xyz[cand_mask]
    if len(cands) < min_inliers:
        return None

    # Deterministic subsample keeps RANSAC <1.5 ms even on dense multi-return clouds.
    if len(cands) > 2000:
        sample_idx = np.linspace(0, len(cands) - 1, 2000, dtype=np.int64)
        sample = cands[sample_idx]
    else:
        sample = cands

    min_nz = math.cos(math.radians(max_tilt_deg))
    rng = np.random.default_rng(0)
    n_sample = len(sample)
    best_count = 0
    best_plane = None

    for _ in range(iterations):
        idx = rng.choice(n_sample, size=3, replace=False)
        p0, p1, p2 = sample[idx[0]], sample[idx[1]], sample[idx[2]]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = float(np.linalg.norm(normal))
        if norm < 1e-6:
            continue
        normal = normal / norm
        if normal[2] < 0.0:
            normal = -normal
        if normal[2] < min_nz:
            continue
        d = -float(np.dot(normal, p0))
        origin_z = -d / normal[2]
        if abs(origin_z) > max_origin_z_abs:
            continue
        count = int(np.count_nonzero(np.abs(sample @ normal + d) <= distance_threshold))
        if count > best_count:
            best_count = count
            best_plane = (normal, d)

    if best_plane is None:
        return None

    normal, d = best_plane
    inliers = cands[np.abs(cands @ normal + d) <= distance_threshold]
    if len(inliers) < min_inliers:
        return None

    # Least-squares SVD plane refit on all candidate inliers.
    centroid = inliers.mean(axis=0)
    _, _, vh = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = vh[-1]
    if normal[2] < 0.0:
        normal = -normal
    if normal[2] < min_nz:
        return None
    d = -float(np.dot(normal, centroid))
    origin_z = -d / normal[2]
    if abs(origin_z) > max_origin_z_abs:
        return None
    if int(np.count_nonzero(np.abs(cands @ normal + d) <= distance_threshold)) < min_inliers:
        return None
    return normal, d


def voxel_neighborhood_inliers(points_xyz, *, cell_size=0.05, min_neighbors=3):
    """Pure-NumPy 3x3x3 voxel-neighborhood outlier filter (approx radius ~1.5*cell_size)."""
    n = len(points_xyz)
    if n == 0 or min_neighbors <= 1:
        return np.ones(n, dtype=bool)
    if not math.isfinite(cell_size) or cell_size <= 0.0:
        raise ValueError('outlier_cell_size must be finite and positive')

    idx = np.floor(points_xyz / cell_size).astype(np.int64)
    in_bounds = (np.abs(idx) < (1 << 19)).all(axis=1)
    if not np.any(in_bounds):
        return np.zeros(n, dtype=bool)
    idx_valid = idx[in_bounds]
    # Shift indices positive so 21-bit packing stays lossless within +/-26 km.
    offset = 1 << 20
    ix = idx_valid[:, 0] + offset
    iy = idx_valid[:, 1] + offset
    iz = idx_valid[:, 2] + offset
    keys = (ix << 42) | (iy << 21) | iz

    uniq_keys, inv, counts = np.unique(keys, return_inverse=True, return_counts=True)
    # Fast path: voxels that already meet min_neighbors on their own need no neighbor queries.
    keep_uniq = counts >= min_neighbors
    sparse_idx = np.flatnonzero(~keep_uniq)
    if len(sparse_idx):
        sparse_keys = uniq_keys[sparse_idx]
        ux = (sparse_keys >> 42) & ((1 << 21) - 1)
        uy = (sparse_keys >> 21) & ((1 << 21) - 1)
        uz = sparse_keys & ((1 << 21) - 1)
        neigh_counts = counts[sparse_idx].copy()
        n_uniq = len(uniq_keys)

        for dx in (-1, 0, 1):
            nx = (ux + dx) << 42
            for dy in (-1, 0, 1):
                nxy = nx | ((uy + dy) << 21)
                for dz in (-1, 0, 1):
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    need = neigh_counts < min_neighbors
                    if not np.any(need):
                        break
                    q = nxy[need] | (uz[need] + dz)
                    pos = np.searchsorted(uniq_keys, q)
                    valid = pos < n_uniq
                    if np.any(valid):
                        need_idx = np.flatnonzero(need)
                        v_idx = need_idx[valid]
                        v_pos = pos[valid]
                        eq = uniq_keys[v_pos] == q[valid]
                        if np.any(eq):
                            neigh_counts[v_idx[eq]] += counts[v_pos[eq]]
        keep_uniq[sparse_idx] = neigh_counts >= min_neighbors

    result = np.zeros(n, dtype=bool)
    result[in_bounds] = keep_uniq[inv]
    return result


def _pack_cloud(template, records, mask):
    output = deepcopy(template)
    output.height = 1
    output.width = int(np.count_nonzero(mask))
    output.row_step = output.width * template.point_step
    output.data = records[mask].tobytes() if output.width else b''
    output.is_dense = True
    return output


def filter_cloud(msg, base_from_sensor, radius, footprint=None, *,
                 enable_ground_filter=False, ground_distance_threshold=0.035,
                 ground_max_tilt_deg=8.0, ground_min_inliers=120,
                 ground_clearing_max_z=-10.0,
                 enable_outlier_filter=False, outlier_cell_size=0.05,
                 outlier_min_neighbors=3, outlier_max_z=1.2, outlier_max_range=10.0,
                 return_layers=False):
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
        if return_layers:
            return output, deepcopy(output), deepcopy(output)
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

    ground_mask = np.zeros_like(keep, dtype=bool)
    obstacle_mask = keep.copy()

    if enable_ground_filter and np.any(keep):
        flat_keep = np.flatnonzero(keep.ravel())
        base_flat = base.reshape(-1, 3)
        plane = estimate_ground_plane(
            base_flat[flat_keep],
            distance_threshold=ground_distance_threshold,
            max_tilt_deg=ground_max_tilt_deg,
            min_inliers=ground_min_inliers,
        )
        if plane is not None:
            normal, d = plane
            signed_h = base_flat[flat_keep] @ normal + d
            on_ground_band = np.abs(signed_h) <= ground_distance_threshold
            at_or_below_ground = signed_h <= ground_distance_threshold
            ground_mask.ravel()[flat_keep[on_ground_band]] = True
            # Drop uphill/tilted ground points that could cross STVL min_obstacle_height;
            # retain downhill clearing-only floor points (z < ground_clearing_max_z).
            drop_ground = at_or_below_ground & (base_flat[flat_keep, 2] >= ground_clearing_max_z)
            keep.ravel()[flat_keep[drop_ground]] = False
            obstacle_mask.ravel()[flat_keep[at_or_below_ground]] = False

    if enable_outlier_filter and np.any(obstacle_mask):
        # Denoise obstacle-band returns within navigation range/height to keep latency <5 ms.
        base_flat = base.reshape(-1, 3)
        r_xy_sq = base_flat[:, 0] ** 2 + base_flat[:, 1] ** 2
        obs_candidates = (obstacle_mask.ravel()
                          & (base_flat[:, 2] >= ground_clearing_max_z)
                          & (base_flat[:, 2] <= outlier_max_z)
                          & (r_xy_sq <= outlier_max_range ** 2))
        obs_indices = np.flatnonzero(obs_candidates)
        if len(obs_indices):
            inlier = voxel_neighborhood_inliers(
                base_flat[obs_indices],
                cell_size=outlier_cell_size,
                min_neighbors=outlier_min_neighbors,
            )
            rejected = obs_indices[~inlier]
            keep.ravel()[rejected] = False
            obstacle_mask.ravel()[rejected] = False

    filtered_msg = _pack_cloud(msg, records, keep)
    if return_layers:
        ground_msg = _pack_cloud(msg, records, ground_mask)
        obstacle_msg = _pack_cloud(msg, records, obstacle_mask)
        return filtered_msg, ground_msg, obstacle_msg
    return filtered_msg


class RobotSelfFilter(Node):
    def __init__(self):
        super().__init__('robot_self_filter')
        self.radius = float(self.declare_parameter('radius', 0.6).value)
        self.footprint = ast.literal_eval(self.declare_parameter('footprint', '[]').value)
        self.max_age = float(self.declare_parameter('max_sample_age', 0.3).value)
        self.enable_ground_filter = bool(self.declare_parameter('enable_ground_filter', True).value)
        self.ground_distance_threshold = float(
            self.declare_parameter('ground_distance_threshold', 0.035).value)
        self.ground_max_tilt_deg = float(self.declare_parameter('ground_max_tilt_deg', 8.0).value)
        self.ground_min_inliers = int(self.declare_parameter('ground_min_inliers', 120).value)
        self.ground_clearing_max_z = float(
            self.declare_parameter('ground_clearing_max_z', -10.0).value)
        self.enable_outlier_filter = bool(
            self.declare_parameter('enable_outlier_filter', True).value)
        self.outlier_cell_size = float(self.declare_parameter('outlier_cell_size', 0.05).value)
        self.outlier_min_neighbors = int(self.declare_parameter('outlier_min_neighbors', 3).value)
        self.outlier_max_z = float(self.declare_parameter('outlier_max_z', 1.2).value)
        self.outlier_max_range = float(self.declare_parameter('outlier_max_range', 10.0).value)
        if not math.isfinite(self.radius) or self.radius < 0:
            raise ValueError('radius must be finite and nonnegative')
        if not math.isfinite(self.max_age) or self.max_age <= 0:
            raise ValueError('max_sample_age must be finite and positive')
        filter_cloud(PointCloud2(), np.eye(4), self.radius, self.footprint)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending = deque(maxlen=5)
        self.publisher = self.create_publisher(PointCloud2, '/livox/lidar_filtered', 5)
        self.ground_pub = self.create_publisher(PointCloud2, '/livox/ground_cloud', 5)
        self.obstacle_pub = self.create_publisher(PointCloud2, '/livox/obstacle_cloud', 5)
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
                want_debug = (self.ground_pub.get_subscription_count() > 0
                              or self.obstacle_pub.get_subscription_count() > 0)
                result = filter_cloud(
                    msg, matrix, self.radius, self.footprint,
                    enable_ground_filter=self.enable_ground_filter,
                    ground_distance_threshold=self.ground_distance_threshold,
                    ground_max_tilt_deg=self.ground_max_tilt_deg,
                    ground_min_inliers=self.ground_min_inliers,
                    ground_clearing_max_z=self.ground_clearing_max_z,
                    enable_outlier_filter=self.enable_outlier_filter,
                    outlier_cell_size=self.outlier_cell_size,
                    outlier_min_neighbors=self.outlier_min_neighbors,
                    outlier_max_z=self.outlier_max_z,
                    outlier_max_range=self.outlier_max_range,
                    return_layers=want_debug,
                )
                if want_debug:
                    filtered_msg, ground_msg, obstacle_msg = result
                    self.publisher.publish(filtered_msg)
                    if self.ground_pub.get_subscription_count() > 0:
                        self.ground_pub.publish(ground_msg)
                    if self.obstacle_pub.get_subscription_count() > 0:
                        self.obstacle_pub.publish(obstacle_msg)
                else:
                    self.publisher.publish(result)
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
