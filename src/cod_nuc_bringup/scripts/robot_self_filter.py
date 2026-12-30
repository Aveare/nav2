#!/usr/bin/env python3
"""3D multi-frame robot self-filter, tilted-ground filter, outlier denoiser, and live diagnostics.

Separates three geometric concepts:
  1. Navigation footprint (Nav2 collision check, configured in Nav2 params)
  2. Self-filter 3D geometry (multi-height boxes/cylinders across base_link, big_yaw_link, livox_frame)
  3. Inflation radius (Nav2 cost gradient, configured in Nav2 params)
"""
import array
import ast
from collections import deque
from copy import deepcopy
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Point, Twist
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from chassis_geometry import transform


# Default 3D composite self-filter geometry calibrated to the physical Sentry robot:
# - chassis_lower_box (base_link): lower chassis, wheels, armor plates, front/rear corners & deck
# - turret_column_cyl (big_yaw_link): upper rotating turret + small-yaw camera/barrel sweep
# - gimbal_barrel_box (big_yaw_link): forward gun barrel tip & rear counterweight corridor
# - lidar_mount_cyl (livox_frame): immediate optical-window & mounting bracket near-field dome
DEFAULT_SELF_FILTER_PRIMITIVES = [
    {
        'name': 'chassis_lower_box',
        'frame': 'base_link',
        'type': 'box',
        'min': [-0.340, -0.340, -0.10],
        'max': [0.340, 0.340, 0.28],
    },
    {
        'name': 'turret_column_cyl',
        'frame': 'big_yaw_link',
        'type': 'cylinder',
        'center': [0.0, 0.0],
        'radius': 0.28,
        'min_z': 0.22,
        'max_z': 0.75,
    },
    {
        'name': 'gimbal_barrel_box',
        'frame': 'big_yaw_link',
        'type': 'box',
        'min': [-0.38, -0.16, 0.24],
        'max': [0.42, 0.16, 0.62],
    },
    {
        'name': 'lidar_mount_cyl',
        'frame': 'livox_frame',
        'type': 'cylinder',
        'center': [0.0, 0.0],
        'radius': 0.24,
        'min_z': -0.16,
        'max_z': 0.26,
    },
]


def _validate_primitives(primitives):
    validated = []
    for i, prim in enumerate(primitives):
        if not isinstance(prim, dict):
            raise ValueError(f'self_filter_primitives[{i}] must be a dict')
        ptype = prim.get('type')
        frame = prim.get('frame', 'base_link')
        name = str(prim.get('name', f'prim_{i}'))
        if not frame:
            raise ValueError(f'self_filter_primitives[{i}] requires non-empty frame')
        if ptype == 'box':
            lo = [float(v) for v in prim['min']]
            hi = [float(v) for v in prim['max']]
            if len(lo) != 3 or len(hi) != 3 or not all(math.isfinite(v) for v in lo + hi):
                raise ValueError(f'box primitive {name} requires finite 3D min/max')
            if any(a > b for a, b in zip(lo, hi)):
                raise ValueError(f'box primitive {name} has min > max')
            validated.append({'name': name, 'frame': frame, 'type': 'box', 'min': lo, 'max': hi})
        elif ptype == 'cylinder':
            center = [float(v) for v in prim.get('center', [0.0, 0.0])]
            radius = float(prim['radius'])
            min_z = float(prim['min_z'])
            max_z = float(prim['max_z'])
            if (len(center) != 2 or not all(math.isfinite(v) for v in center + [radius, min_z, max_z])
                    or radius < 0.0 or min_z > max_z):
                raise ValueError(f'cylinder primitive {name} has invalid dimensions')
            validated.append({
                'name': name, 'frame': frame, 'type': 'cylinder',
                'center': center, 'radius': radius, 'min_z': min_z, 'max_z': max_z,
            })
        else:
            raise ValueError(f'Unsupported primitive type: {ptype}')
    return validated


def evaluate_self_primitives(sensor_xyz, frame_transforms, primitives):
    """Return boolean mask of points inside ANY 3D primitive (evaluated in each primitive's frame)."""
    n = len(sensor_xyz)
    is_self = np.zeros(n, dtype=bool)
    if n == 0 or not primitives:
        return is_self
    transformed_cache = {}
    for prim in primitives:
        frame = prim['frame']
        if frame not in transformed_cache:
            if frame not in frame_transforms:
                continue
            mat = np.asarray(frame_transforms[frame], dtype=np.float64)
            transformed_cache[frame] = sensor_xyz @ mat[:3, :3].T + mat[:3, 3]
        pts = transformed_cache[frame]
        if prim['type'] == 'box':
            lo = prim['min']
            hi = prim['max']
            hit = (
                (pts[:, 0] >= lo[0]) & (pts[:, 0] <= hi[0])
                & (pts[:, 1] >= lo[1]) & (pts[:, 1] <= hi[1])
                & (pts[:, 2] >= lo[2]) & (pts[:, 2] <= hi[2])
            )
        else:
            cx, cy = prim['center']
            r2 = (pts[:, 0] - cx) ** 2 + (pts[:, 1] - cy) ** 2
            hit = (
                (r2 <= (prim['radius'] + 1e-6) ** 2)
                & (pts[:, 2] >= prim['min_z'])
                & (pts[:, 2] <= prim['max_z'])
            )
        is_self |= hit
    return is_self


def estimate_ground_plane(points_xyz, *, min_z=-0.30, max_z=0.18, min_range_xy=0.45,
                          distance_threshold=0.042, max_tilt_deg=10.0, min_inliers=80,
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
    """Pure-NumPy 3x3x3 voxel-neighborhood outlier filter with fast path for dense cells."""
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
    offset = 1 << 20
    ix = idx_valid[:, 0] + offset
    iy = idx_valid[:, 1] + offset
    iz = idx_valid[:, 2] + offset
    keys = (ix << 42) | (iy << 21) | iz

    uniq_keys, inv, counts = np.unique(keys, return_inverse=True, return_counts=True)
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


def voxel_centroid_sharpen(points_xyz, *, leaf_size=0.012, min_points=1,
                           passthrough_range=0.0, origin=None):
    """Average XYZ inside each 3D voxel to cut LiDAR range noise by sqrt(N) and snap surfaces to true edges.

    Points closer than `passthrough_range` to `origin` are kept raw so near
    obstacle faces are not quantized onto the leaf grid.
    """
    n = len(points_xyz)
    if n == 0:
        return points_xyz
    if passthrough_range > 0.0:
        origin_xyz = np.zeros(3, dtype=np.float64) if origin is None else np.asarray(origin, dtype=np.float64)
        dist = np.linalg.norm(points_xyz - origin_xyz, axis=1)
        near = dist <= passthrough_range
        far = ~near
        kept_near = points_xyz[near]
        if not np.any(far):
            return kept_near
        sharpened_far = voxel_centroid_sharpen(
            points_xyz[far], leaf_size=leaf_size, min_points=min_points)
        if len(kept_near) == 0:
            return sharpened_far
        if len(sharpened_far) == 0:
            return kept_near
        return np.vstack((kept_near, sharpened_far))
    if not math.isfinite(leaf_size) or leaf_size <= 0.0:
        return points_xyz
    idx = np.floor(points_xyz / leaf_size).astype(np.int64)
    in_bounds = (np.abs(idx) < (1 << 19)).all(axis=1)
    if not np.any(in_bounds):
        return np.zeros((0, 3), dtype=np.float64)
    pts_v = points_xyz[in_bounds]
    idx_v = idx[in_bounds]
    offset = 1 << 20
    keys = ((idx_v[:, 0] + offset) << 42) | ((idx_v[:, 1] + offset) << 21) | (idx_v[:, 2] + offset)
    order = np.argsort(keys)
    sk = keys[order]
    sp = pts_v[order]
    starts = np.flatnonzero(np.r_[True, sk[1:] != sk[:-1]])
    counts = np.diff(np.r_[starts, len(sk)])
    sums = np.add.reduceat(sp, starts, axis=0)
    means = sums / counts[:, None]
    if min_points > 1:
        means = means[counts >= min_points]
    return means


def accumulate_far_obstacle_points(
        sensor_xyz, odom_from_sensor, history, *,
        near_range=1.2, last_pose=None,
        max_trans_m=0.15, max_rot_rad=0.20):
    """Keep near points from the current frame; stack far points in odom.

    Far Mid-360 returns are sparse in one scan. Accumulating ~1 s of odom-aligned
    frames makes 8–10 m walls as dense as the 1.2 m passthrough band. History is
    cleared only on a pose jump (not normal driving).
    Returns (sensor_xyz_out, pose_for_next).
    """
    if sensor_xyz is None or len(sensor_xyz) == 0:
        return sensor_xyz, last_pose
    pose = np.asarray(odom_from_sensor, dtype=np.float64)
    origin = pose[:3, 3]
    o_xyz = sensor_xyz @ pose[:3, :3].T + origin
    if last_pose is not None:
        dt = float(np.linalg.norm(pose[:3, 3] - last_pose[:3, 3]))
        rel_r = pose[:3, :3] @ last_pose[:3, :3].T
        cos_a = max(-1.0, min(1.0, 0.5 * (float(np.trace(rel_r)) - 1.0)))
        drot = math.acos(cos_a)
        if dt > max_trans_m or drot > max_rot_rad:
            history.clear()
    dist = np.linalg.norm(o_xyz - origin, axis=1)
    near = dist <= float(near_range)
    far = ~near
    if np.any(far):
        history.append(np.ascontiguousarray(o_xyz[far]))
    parts = []
    if np.any(near):
        parts.append(o_xyz[near])
    if history:
        parts.append(np.vstack(list(history)))
    if not parts:
        return sensor_xyz, pose
    fused_o = np.vstack(parts)
    sensor_from_odom = np.linalg.inv(pose)
    fused_s = fused_o @ sensor_from_odom[:3, :3].T + sensor_from_odom[:3, 3]
    return fused_s, pose


def _xyz_from_cloud(msg):
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.width, msg.point_step)
    offs = {field.name: field.offset for field in msg.fields}
    dtype = '>f4' if msg.is_bigendian else '<f4'
    return np.column_stack([
        np.ascontiguousarray(raw[:, offs[ax]:offs[ax] + 4]).view(dtype).ravel()
        for ax in ('x', 'y', 'z')
    ]).astype(np.float64)


def _pack_xyz_cloud(header, xyz):
    """Pack pure (N, 3) float32 XYZ PointCloud2."""
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = int(len(xyz))
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = msg.width * 12
    raw = np.ascontiguousarray(xyz, dtype='<f4').tobytes() if msg.width else b''
    if hasattr(msg, '_data'):
        msg._data = array.array('B', raw)
    else:
        msg.data = raw
    msg.is_dense = True
    return msg


def _pack_cloud(template, records, mask, xyz_override=None, xyz_offsets=None):
    output = PointCloud2()
    output.header = template.header
    output.height = 1
    output.width = int(np.count_nonzero(mask))
    output.fields = template.fields
    output.is_bigendian = template.is_bigendian
    output.point_step = template.point_step
    output.row_step = output.width * template.point_step
    if output.width:
        kept = records[mask]
        if xyz_override is not None and xyz_offsets is not None:
            kept = kept.copy()
            f_dt = '>f4' if template.is_bigendian else '<f4'
            xyz_kept = xyz_override[mask.ravel()]
            for ax, off in enumerate(xyz_offsets):
                col = np.ascontiguousarray(xyz_kept[:, ax], dtype=f_dt)
                kept[:, off:off + 4] = col.view(np.uint8).reshape(-1, 4)
        raw = kept.tobytes()
    else:
        raw = b''
    if hasattr(output, '_data'):
        output._data = array.array('B', raw)
    else:
        output.data = raw
    output.is_dense = True
    return output


def _is_valid_deskew_delta(mat, max_trans=0.5, max_rot_rad=0.8):
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        return False
    if float(np.linalg.norm(mat[:3, 3])) > max_trans:
        return False
    cos_a = max(-1.0, min(1.0, 0.5 * (float(np.trace(mat[:3, :3])) - 1.0)))
    return math.acos(cos_a) <= max_rot_rad


def _extract_livox_tags(msg):
    """Return uint8 Livox tag array if a scalar UINT8 `tag` field exists, else None."""
    fields = {f.name: f for f in msg.fields}
    tf = fields.get('tag')
    if tf is None or tf.count != 1 or tf.datatype != 2 or tf.offset < 0 or tf.offset + 1 > msg.point_step:
        return None
    arr = np.ndarray(
        (msg.height, msg.width), dtype=np.uint8,
        buffer=msg.data, offset=tf.offset, strides=(msg.row_step, msg.point_step),
    )
    return arr


def _extract_point_timestamps_ns(msg):
    """Return per-point timestamps in nanoseconds if a scalar FLOAT64/UINT64 timestamp field exists."""
    fields = {f.name: f for f in msg.fields}
    tf = fields.get('timestamp')
    if tf is None or tf.count != 1 or tf.offset < 0 or tf.offset + 8 > msg.point_step:
        return None
    # ROS2 PointField: FLOAT64=8, UINT64 not standard but guard datatype==8 (Livox Mid-360S)
    if tf.datatype != 8:
        return None
    dt = '>f8' if msg.is_bigendian else '<f8'
    arr = np.ndarray(
        (msg.height, msg.width), dtype=dt,
        buffer=msg.data, offset=tf.offset, strides=(msg.row_step, msg.point_step),
    )
    vals = arr.reshape(-1)
    if not np.isfinite(vals).all():
        return None
    span_ns = float(vals.max() - vals.min())
    if span_ns < 1e7 or span_ns > 5e8:  # only slice when scan spans 10ms..500ms
        return None
    return vals


def transform_points_sliced(xyz_flat, base_matrices_with_masks, fallback_matrix):
    """Transform sensor XYZ into base_link using per-time-slice transforms."""
    if not base_matrices_with_masks:
        return xyz_flat @ fallback_matrix[:3, :3].T + fallback_matrix[:3, 3]
    out = np.empty_like(xyz_flat, dtype=np.float64)
    for mat, sl_mask in base_matrices_with_masks:
        out[sl_mask] = xyz_flat[sl_mask] @ mat[:3, :3].T + mat[:3, 3]
    return out


def _point_in_polygon_2d(x, y, polygon):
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
    return inside | boundary


def filter_cloud(msg, base_from_sensor, radius, footprint=None, *,
                 self_primitives=None, frame_transforms=None,
                 base_time_slices=None, deskew_slices=None,
                 combine_radius_and_footprint=False,
                 nav_footprint_radius=0.34,
                 enable_livox_tag_filter=False,
                 enable_ground_filter=False, ground_distance_threshold=0.042,
                 ground_max_tilt_deg=10.0, ground_min_inliers=80,
                 ground_clearing_max_z=-10.0, fallback_ground_plane=None,
                 enable_outlier_filter=False, outlier_cell_size=0.045,
                 outlier_min_neighbors=3, outlier_max_z=1.2, outlier_max_range=4.0,
                 near_halo_radius=0.65, near_halo_cell_size=0.06, near_halo_min_neighbors=8,
                 mid_edge_radius=3.0, mid_edge_cell_size=0.035, mid_edge_min_neighbors=0,
                 mid_edge_min_range=1.2,
                 obstacle_cloud_max_z=None, obstacle_cloud_max_range=None,
                 return_layers=False, return_diagnostics=False, pack_clouds=None):
    """Filter robot self-returns, tilted floor leaks, and isolated outliers.

    When `self_primitives` is provided, 3D multi-frame primitives define the self-filter model
    independently of navigation footprint/radius (and `combine_radius_and_footprint` can also
    union legacy radius+footprint). Legacy callers omitting `self_primitives` retain exact
    backwards-compatible behavior.
    """
    matrix = np.asarray(base_from_sensor, dtype=float)
    if not math.isfinite(radius) or radius < 0:
        raise ValueError('radius must be finite and nonnegative')
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError('invalid transform')
    polygon = np.asarray(footprint if footprint is not None else [], dtype=float)
    if polygon.size and (polygon.ndim != 2 or polygon.shape[1] != 2
                         or len(polygon) < 3 or not np.isfinite(polygon).all()):
        raise ValueError('footprint must contain at least 3 finite xy points')
    primitives = _validate_primitives(self_primitives) if self_primitives else []

    empty = deepcopy(msg)
    empty.height, empty.width, empty.row_step = 1, 0, 0
    empty.data = b''
    empty.is_dense = True
    empty_stats = {
        'raw_points': 0,
        'self_filtered_points': 0,
        'remaining_after_self_filter': 0,
        'ground_points': 0,
        'outlier_removed_points': 0,
        'final_output_points': 0,
        'residual_inside_nav_footprint': 0,
        'nearest_obstacle_dist_m': None,
        'nearest_obstacle_base_xyz': None,
    }
    if not msg.width or not msg.height:
        if return_diagnostics:
            return empty, {
                'self_cloud': deepcopy(empty),
                'env_cloud': deepcopy(empty),
                'ground_cloud': deepcopy(empty),
                'obstacle_cloud': deepcopy(empty),
                'remaining_self_cloud': deepcopy(empty),
                'stats': empty_stats,
            }
        if return_layers:
            return empty, deepcopy(empty), deepcopy(empty)
        return empty
    if (msg.point_step <= 0 or msg.row_step < msg.width * msg.point_step
            or len(msg.data) < (msg.height - 1) * msg.row_step + msg.width * msg.point_step):
        raise ValueError('invalid point cloud layout')
    fields = {field.name: field for field in msg.fields}
    axes = []
    xyz_offsets = []
    for name in ('x', 'y', 'z'):
        field = fields.get(name)
        if (field is None or field.datatype != PointField.FLOAT32 or field.count != 1
                or field.offset < 0 or field.offset + 4 > msg.point_step):
            raise ValueError('XYZ must be scalar FLOAT32 fields inside point_step')
        xyz_offsets.append(field.offset)
        axes.append(np.ndarray(
            (msg.height, msg.width), dtype='>f4' if msg.is_bigendian else '<f4',
            buffer=msg.data, offset=field.offset, strides=(msg.row_step, msg.point_step)))
    xyz = np.stack(axes, axis=-1).astype(np.float64)
    xyz_flat = xyz.reshape(-1, 3)
    xyz_out_flat = None
    if deskew_slices:
        xyz_out_flat = transform_points_sliced(xyz_flat, deskew_slices, np.eye(4, dtype=np.float64))
    if base_time_slices:
        base_flat_in = transform_points_sliced(xyz_flat, base_time_slices, matrix)
        base = base_flat_in.reshape(xyz.shape)
    else:
        base = xyz @ matrix[:3, :3].T + matrix[:3, 3]
        base_flat_in = base.reshape(-1, 3)
    finite = np.isfinite(base).all(axis=-1)
    if xyz_out_flat is not None:
        finite &= np.isfinite(xyz_out_flat).all(axis=-1).reshape(finite.shape)

    if primitives:
        tf_map = dict(frame_transforms or {})
        tf_map.setdefault('base_link', matrix)
        if msg.header.frame_id:
            tf_map.setdefault(msg.header.frame_id, np.eye(4, dtype=np.float64))
        # Evaluate base_link primitives using time-sliced base_flat_in; other frames via tf_map
        is_self_flat = np.zeros(len(xyz_flat), dtype=bool)
        base_prims = [p for p in primitives if p['frame'] == 'base_link']
        other_prims = [p for p in primitives if p['frame'] != 'base_link']
        if base_prims:
            is_self_flat |= evaluate_self_primitives(base_flat_in, {'base_link': np.eye(4)}, base_prims)
        if other_prims:
            is_self_flat |= evaluate_self_primitives(xyz_flat, tf_map, other_prims)
        # Also guard post-deskew positions at t_ref so motion-compensated points can never land inside robot center.
        if xyz_out_flat is not None:
            base_post = xyz_out_flat @ matrix[:3, :3].T + matrix[:3, 3]
            if base_prims:
                is_self_flat |= evaluate_self_primitives(base_post, {'base_link': np.eye(4)}, base_prims)
            if nav_footprint_radius > 0.0:
                is_self_flat |= (
                    ((base_post[:, 0] ** 2 + base_post[:, 1] ** 2) <= (nav_footprint_radius + 1e-6) ** 2)
                    & (base_post[:, 2] >= -0.12)
                    & (base_post[:, 2] <= 0.75)
                )
        is_self = is_self_flat.reshape(finite.shape)
        if combine_radius_and_footprint:
            if polygon.size:
                is_self |= _point_in_polygon_2d(base[..., 0], base[..., 1], polygon)
            if radius > 0.0:
                is_self |= np.sum(base[..., :2] ** 2, axis=-1) <= (radius + 1e-6) ** 2
    elif combine_radius_and_footprint:
        is_self = np.zeros(finite.shape, dtype=bool)
        if polygon.size:
            is_self |= _point_in_polygon_2d(base[..., 0], base[..., 1], polygon)
        if radius > 0.0:
            is_self |= np.sum(base[..., :2] ** 2, axis=-1) <= (radius + 1e-6) ** 2
    elif polygon.size:
        is_self = _point_in_polygon_2d(base[..., 0], base[..., 1], polygon)
    else:
        is_self = np.sum(base[..., :2] ** 2, axis=-1) <= (radius + 1e-6) ** 2

    self_mask = finite & is_self
    env_mask = finite & (~is_self)
    keep = env_mask.copy()
    tag_removed = 0
    if enable_livox_tag_filter and np.any(keep):
        tags = _extract_livox_tags(msg)
        if tags is not None:
            # Livox Mid-360S tag bits 0..3 flag spatial blooming/multipath and edge-split stray points.
            bad_tag = keep & ((tags & 0x0F) != 0)
            tag_removed = int(np.count_nonzero(bad_tag))
            keep &= ~bad_tag
    records = np.ndarray((msg.height, msg.width, msg.point_step), dtype=np.uint8,
                         buffer=msg.data, strides=(msg.row_step, msg.point_step, 1))

    ground_mask = np.zeros_like(keep, dtype=bool)
    obstacle_mask = keep.copy()
    outlier_removed = 0
    near_halo_removed = 0
    fitted_ground_plane = None
    used_cached_ground = False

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
            fitted_ground_plane = plane
        elif fallback_ground_plane is not None:
            plane = fallback_ground_plane
            used_cached_ground = True
        if plane is not None:
            normal, d = plane
            signed_h = base_flat[flat_keep] @ normal + d
            on_ground_band = np.abs(signed_h) <= ground_distance_threshold
            at_or_below_ground = signed_h <= ground_distance_threshold
            ground_mask.ravel()[flat_keep[on_ground_band]] = True
            drop_ground = at_or_below_ground & (base_flat[flat_keep, 2] >= ground_clearing_max_z)
            keep.ravel()[flat_keep[drop_ground]] = False
            obstacle_mask.ravel()[flat_keep[at_or_below_ground]] = False

    if enable_outlier_filter and np.any(obstacle_mask):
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
            outlier_removed = int(len(rejected))
            keep.ravel()[rejected] = False
            obstacle_mask.ravel()[rejected] = False

        # Mid-range edge-blooming density filter (r <= mid_edge_radius):
        # trims sparse outer grazing/blooming fringe points (~3-4cm halo on isolated obstacles)
        # while preserving dense real surfaces and thin legs.
        if mid_edge_radius > 0.0 and mid_edge_min_neighbors > outlier_min_neighbors:
            mid_min_r = max(0.0, float(mid_edge_min_range))
            mid_cand = (obstacle_mask.ravel()
                        & (base_flat[:, 2] >= ground_clearing_max_z)
                        & (base_flat[:, 2] <= outlier_max_z)
                        & (r_xy_sq >= mid_min_r ** 2)
                        & (r_xy_sq <= mid_edge_radius ** 2))
            mid_indices = np.flatnonzero(mid_cand)
            if len(mid_indices):
                mid_inlier = voxel_neighborhood_inliers(
                    base_flat[mid_indices],
                    cell_size=mid_edge_cell_size,
                    min_neighbors=mid_edge_min_neighbors,
                )
                mid_rej = mid_indices[~mid_inlier]
                outlier_removed += int(len(mid_rej))
                keep.ravel()[mid_rej] = False
                obstacle_mask.ravel()[mid_rej] = False

        # Stronger density check ONLY in the near-robot self-grazing halo ring (r <= near_halo_radius):
        # eliminates 1-4 pt/frame laser edge-split self-ghosts while keeping dense real nearby obstacles!
        if near_halo_radius > 0.0 and near_halo_min_neighbors > outlier_min_neighbors:
            near_cand = (obstacle_mask.ravel()
                         & (base_flat[:, 2] >= ground_clearing_max_z)
                         & (base_flat[:, 2] <= outlier_max_z)
                         & (r_xy_sq <= near_halo_radius ** 2))
            near_indices = np.flatnonzero(near_cand)
            if len(near_indices):
                near_inlier = voxel_neighborhood_inliers(
                    base_flat[near_indices],
                    cell_size=near_halo_cell_size,
                    min_neighbors=near_halo_min_neighbors,
                )
                near_rej = near_indices[~near_inlier]
                near_halo_removed = int(len(near_rej))
                keep.ravel()[near_rej] = False
                obstacle_mask.ravel()[near_rej] = False

    filtered_msg = _pack_cloud(msg, records, keep, xyz_override=xyz_out_flat, xyz_offsets=xyz_offsets)
    if return_diagnostics:
        base_flat = (
            xyz_out_flat @ matrix[:3, :3].T + matrix[:3, 3]
            if xyz_out_flat is not None else base.reshape(-1, 3)
        )
        kept_flat = keep.ravel()
        nav_r2 = nav_footprint_radius ** 2
        residual_mask = (
            kept_flat
            & ((base_flat[:, 0] ** 2 + base_flat[:, 1] ** 2) <= nav_r2)
            & (base_flat[:, 2] >= 0.02)
            & (base_flat[:, 2] <= 0.75)
        )
        obs_in_nav_h = kept_flat & (base_flat[:, 2] >= 0.02) & (base_flat[:, 2] <= 0.75)
        if np.any(obs_in_nav_h):
            obs_pts = base_flat[obs_in_nav_h]
            dists = np.hypot(obs_pts[:, 0], obs_pts[:, 1])
            min_i = int(np.argmin(dists))
            nearest_dist = round(float(dists[min_i]), 3)
            nearest_xyz = [round(float(v), 3) for v in obs_pts[min_i]]
        else:
            nearest_dist = None
            nearest_xyz = None
        stats = {
            'raw_points': int(np.count_nonzero(finite)),
            'self_filtered_points': int(np.count_nonzero(self_mask)),
            'remaining_after_self_filter': int(np.count_nonzero(env_mask)),
            'ground_points': int(np.count_nonzero(ground_mask)),
            'ground_used_cache': used_cached_ground,
            'deskewed': xyz_out_flat is not None,
            'tag_removed_points': tag_removed,
            'outlier_removed_points': outlier_removed,
            'near_halo_removed_points': near_halo_removed,
            'final_output_points': int(np.count_nonzero(keep)),
            'residual_inside_nav_footprint': int(np.count_nonzero(residual_mask)),
            'nearest_obstacle_dist_m': nearest_dist,
            'nearest_obstacle_base_xyz': nearest_xyz,
        }
        want_set = set(pack_clouds) if pack_clouds is not None else {
            'self_cloud', 'env_cloud', 'ground_cloud', 'obstacle_cloud', 'remaining_self_cloud'
        }
        diag = {'stats': stats, 'ground_plane': fitted_ground_plane}
        if 'self_cloud' in want_set:
            diag['self_cloud'] = _pack_cloud(msg, records, self_mask)
        if 'env_cloud' in want_set:
            diag['env_cloud'] = _pack_cloud(msg, records, env_mask, xyz_override=xyz_out_flat, xyz_offsets=xyz_offsets)
        if 'ground_cloud' in want_set:
            diag['ground_cloud'] = _pack_cloud(msg, records, ground_mask, xyz_override=xyz_out_flat, xyz_offsets=xyz_offsets)
        if 'obstacle_cloud' in want_set:
            obs_pub_mask = obstacle_mask
            if obstacle_cloud_max_z is not None:
                obs_pub_mask = obs_pub_mask & (base_flat[:, 2].reshape(obstacle_mask.shape) <= float(obstacle_cloud_max_z))
            if obstacle_cloud_max_range is not None and float(obstacle_cloud_max_range) > 0.0:
                r2_obs = (base_flat[:, 0] ** 2 + base_flat[:, 1] ** 2).reshape(obstacle_mask.shape)
                obs_pub_mask = obs_pub_mask & (r2_obs <= float(obstacle_cloud_max_range) ** 2)
            diag['obstacle_cloud'] = _pack_cloud(msg, records, obs_pub_mask, xyz_override=xyz_out_flat, xyz_offsets=xyz_offsets)
        if 'remaining_self_cloud' in want_set:
            diag['remaining_self_cloud'] = _pack_cloud(msg, records, residual_mask.reshape(keep.shape), xyz_override=xyz_out_flat, xyz_offsets=xyz_offsets)
        return filtered_msg, diag
    if return_layers:
        return (
            filtered_msg,
            _pack_cloud(msg, records, ground_mask, xyz_override=xyz_out_flat, xyz_offsets=xyz_offsets),
            _pack_cloud(msg, records, obstacle_mask, xyz_override=xyz_out_flat, xyz_offsets=xyz_offsets),
        )
    return filtered_msg


def build_self_filter_markers(primitives, stamp):
    """Build translucent yellow wireframe-like MarkerArray showing exact active 3D self-filter geometry."""
    arr = MarkerArray()
    for idx, prim in enumerate(primitives):
        m = Marker()
        m.header.frame_id = prim['frame']
        m.header.stamp = stamp
        m.ns = 'self_filter_geometry'
        m.id = idx
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r = 1.0
        m.color.g = 0.9
        m.color.b = 0.0
        m.color.a = 0.28
        if prim['type'] == 'box':
            lo, hi = prim['min'], prim['max']
            m.type = Marker.CUBE
            m.pose.position.x = 0.5 * (lo[0] + hi[0])
            m.pose.position.y = 0.5 * (lo[1] + hi[1])
            m.pose.position.z = 0.5 * (lo[2] + hi[2])
            m.scale.x = hi[0] - lo[0]
            m.scale.y = hi[1] - lo[1]
            m.scale.z = hi[2] - lo[2]
        else:
            cx, cy = prim['center']
            m.type = Marker.CYLINDER
            m.pose.position.x = cx
            m.pose.position.y = cy
            m.pose.position.z = 0.5 * (prim['min_z'] + prim['max_z'])
            m.scale.x = 2.0 * prim['radius']
            m.scale.y = 2.0 * prim['radius']
            m.scale.z = prim['max_z'] - prim['min_z']
        arr.markers.append(m)
    return arr


def build_avoidance_overlay_markers(stamp, nearest_xyz, nearest_dist, cmd_vel, roi_radius=10.0):
    """Build clean RViz2 HUD markers visualizing the real-time avoidance strategy in base_link."""
    arr = MarkerArray()

    def _circle_pts(rad, z=0.03, steps=48):
        pts = []
        for i in range(steps + 1):
            a = 2.0 * math.pi * i / steps
            pts.append(Point(x=rad * math.cos(a), y=rad * math.sin(a), z=z))
        return pts

    # 1. Translucent 650x650mm physical robot body pad
    body = Marker()
    body.header.frame_id = 'base_link'
    body.header.stamp = stamp
    body.ns = 'avoidance_hud'
    body.id = 0
    body.type = Marker.CUBE
    body.action = Marker.ADD
    body.pose.position.z = 0.02
    body.pose.orientation.w = 1.0
    body.scale.x, body.scale.y, body.scale.z = 0.65, 0.65, 0.02
    body.color.r, body.color.g, body.color.b, body.color.a = 0.15, 0.75, 1.0, 0.22
    arr.markers.append(body)

    # 2. 460mm corner-sweep safety ring (exact 650x650mm circumscribed corner radius)
    ring_c = Marker()
    ring_c.header.frame_id = 'base_link'
    ring_c.header.stamp = stamp
    ring_c.ns = 'avoidance_hud'
    ring_c.id = 1
    ring_c.type = Marker.LINE_STRIP
    ring_c.action = Marker.ADD
    ring_c.pose.orientation.w = 1.0
    ring_c.scale.x = 0.015
    ring_c.color.r, ring_c.color.g, ring_c.color.b, ring_c.color.a = 1.0, 0.85, 0.15, 0.70
    ring_c.points = _circle_pts(0.46, z=0.04, steps=48)
    arr.markers.append(ring_c)

    # 3. Active perception ROI boundary ring (obstacle_cloud radius)
    if roi_radius > 0.5:
        ring_roi = Marker()
        ring_roi.header.frame_id = 'base_link'
        ring_roi.header.stamp = stamp
        ring_roi.ns = 'avoidance_hud'
        ring_roi.id = 2
        ring_roi.type = Marker.LINE_STRIP
        ring_roi.action = Marker.ADD
        ring_roi.pose.orientation.w = 1.0
        ring_roi.scale.x = 0.018
        ring_roi.color.r, ring_roi.color.g, ring_roi.color.b, ring_roi.color.a = 0.35, 0.85, 1.0, 0.45
        ring_roi.points = _circle_pts(roi_radius, z=0.02, steps=64)
        arr.markers.append(ring_roi)

    # 4. Real-time avoidance velocity vector arrow (/cmd_vel)
    vx, vy = float(cmd_vel[0]), float(cmd_vel[1])
    spd = math.hypot(vx, vy)
    arrow = Marker()
    arrow.header.frame_id = 'base_link'
    arrow.header.stamp = stamp
    arrow.ns = 'avoidance_hud'
    arrow.id = 3
    arrow.type = Marker.ARROW
    if spd >= 0.02:
        arrow.action = Marker.ADD
        arrow.points = [Point(x=0.0, y=0.0, z=0.12), Point(x=vx * 2.5, y=vy * 2.5, z=0.12)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.04, 0.09, 0.10
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.10, 1.0, 0.35, 0.95
    else:
        arrow.action = Marker.DELETE
    arr.markers.append(arrow)

    # 5 & 6. Nearest obstacle clearance line + floating distance text
    obs_line = Marker()
    obs_line.header.frame_id = 'base_link'
    obs_line.header.stamp = stamp
    obs_line.ns = 'avoidance_hud'
    obs_line.id = 4
    obs_line.type = Marker.LINE_LIST
    obs_txt = Marker()
    obs_txt.header.frame_id = 'base_link'
    obs_txt.header.stamp = stamp
    obs_txt.ns = 'avoidance_hud'
    obs_txt.id = 5
    obs_txt.type = Marker.TEXT_VIEW_FACING
    if nearest_xyz is not None and nearest_dist is not None and nearest_dist <= max(roi_radius, 0.5):
        obs_line.action = Marker.ADD
        obs_line.scale.x = 0.022
        obs_line.points = [
            Point(x=0.0, y=0.0, z=0.10),
            Point(x=float(nearest_xyz[0]), y=float(nearest_xyz[1]), z=0.10),
        ]
        if nearest_dist < 0.55:
            col = (1.0, 0.15, 0.15, 0.95)
        elif nearest_dist < 0.85:
            col = (1.0, 0.65, 0.05, 0.95)
        else:
            col = (0.20, 0.95, 0.45, 0.85)
        obs_line.color.r, obs_line.color.g, obs_line.color.b, obs_line.color.a = col
        obs_txt.action = Marker.ADD
        obs_txt.pose.position.x = 0.55 * float(nearest_xyz[0])
        obs_txt.pose.position.y = 0.55 * float(nearest_xyz[1])
        obs_txt.pose.position.z = 0.35
        obs_txt.pose.orientation.w = 1.0
        obs_txt.scale.z = 0.16
        obs_txt.color.r, obs_txt.color.g, obs_txt.color.b, obs_txt.color.a = col
        obs_txt.text = f'{nearest_dist:.2f}m'
    else:
        obs_line.action = Marker.DELETE
        obs_txt.action = Marker.DELETE
    arr.markers.append(obs_line)
    arr.markers.append(obs_txt)
    return arr


class RobotSelfFilter(Node):
    def __init__(self):
        super().__init__('robot_self_filter')
        self.radius = float(self.declare_parameter('radius', 0.36).value)
        self.footprint = ast.literal_eval(self.declare_parameter('footprint', '[]').value)
        self.use_3d_self_filter = bool(self.declare_parameter('use_3d_self_filter', True).value)
        self.combine_radius_and_footprint = bool(
            self.declare_parameter('combine_radius_and_footprint', False).value)
        self.nav_footprint_radius = float(
            self.declare_parameter('nav_footprint_radius', 0.34).value)
        prims_raw = self.declare_parameter(
            'self_filter_primitives',
            json.dumps(DEFAULT_SELF_FILTER_PRIMITIVES),
        ).value
        if isinstance(prims_raw, str):
            self.self_primitives = _validate_primitives(json.loads(prims_raw)) if prims_raw.strip() else []
        else:
            self.self_primitives = _validate_primitives(prims_raw)
        if not self.use_3d_self_filter:
            self.self_primitives = []

        self.max_age = float(self.declare_parameter('max_sample_age', 0.3).value)
        self.enable_livox_tag_filter = bool(self.declare_parameter('enable_livox_tag_filter', True).value)
        self.enable_ground_filter = bool(self.declare_parameter('enable_ground_filter', True).value)
        self.ground_distance_threshold = float(
            self.declare_parameter('ground_distance_threshold', 0.032).value)
        self.ground_max_tilt_deg = float(self.declare_parameter('ground_max_tilt_deg', 10.0).value)
        self.ground_min_inliers = int(self.declare_parameter('ground_min_inliers', 80).value)
        self.ground_clearing_max_z = float(
            self.declare_parameter('ground_clearing_max_z', -10.0).value)
        self.ground_cache_ttl = float(self.declare_parameter('ground_cache_ttl', 2.0).value)
        self.enable_outlier_filter = bool(
            self.declare_parameter('enable_outlier_filter', True).value)
        self.outlier_cell_size = float(self.declare_parameter('outlier_cell_size', 0.045).value)
        self.outlier_min_neighbors = int(self.declare_parameter('outlier_min_neighbors', 3).value)
        self.outlier_max_z = float(self.declare_parameter('outlier_max_z', 1.2).value)
        self.outlier_max_range = float(self.declare_parameter('outlier_max_range', 4.0).value)
        self.near_halo_radius = float(self.declare_parameter('near_halo_radius', 0.42).value)
        self.near_halo_cell_size = float(self.declare_parameter('near_halo_cell_size', 0.04).value)
        self.near_halo_min_neighbors = int(self.declare_parameter('near_halo_min_neighbors', 5).value)
        self.mid_edge_radius = float(self.declare_parameter('mid_edge_radius', 3.0).value)
        self.mid_edge_cell_size = float(self.declare_parameter('mid_edge_cell_size', 0.040).value)
        self.mid_edge_min_neighbors = int(self.declare_parameter('mid_edge_min_neighbors', 4).value)
        self.mid_edge_min_range = float(self.declare_parameter('mid_edge_min_range', 1.2).value)
        self.deskew_min_trans_m = float(self.declare_parameter('deskew_min_trans_m', 0.008).value)
        self.deskew_min_rot_rad = float(self.declare_parameter('deskew_min_rot_rad', 0.008).value)
        self.obstacle_cloud_max_z = float(self.declare_parameter('obstacle_cloud_max_z', 0.85).value)
        self.obstacle_cloud_max_range = float(self.declare_parameter('obstacle_cloud_max_range', 10.0).value)
        self.obstacle_fusion_frames = max(1, int(self.declare_parameter('obstacle_fusion_frames', 10).value))
        self.obstacle_sharpen_leaf_m = float(self.declare_parameter('obstacle_sharpen_leaf_m', 0.002).value)
        self.obstacle_sharpen_passthrough_m = float(
            self.declare_parameter('obstacle_sharpen_passthrough_m', 1.2).value)
        self.obs_odom_history = deque(maxlen=self.obstacle_fusion_frames)
        self._obs_fuse_pose = None
        self.enable_time_slice_tf = bool(self.declare_parameter('enable_time_slice_tf', True).value)
        self.enable_motion_deskew = bool(self.declare_parameter('enable_motion_deskew', True).value)
        self.time_slice_count = max(1, int(self.declare_parameter('time_slice_count', 10).value))
        self.cached_ground_plane = None
        self.cached_ground_time = 0.0

        if not math.isfinite(self.radius) or self.radius < 0:
            raise ValueError('radius must be finite and nonnegative')
        if not math.isfinite(self.max_age) or self.max_age <= 0:
            raise ValueError('max_sample_age must be finite and positive')
        filter_cloud(PointCloud2(), np.eye(4), self.radius, self.footprint,
                     self_primitives=self.self_primitives)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending = deque(maxlen=5)
        self.tf_failure_count = 0
        self.last_stats_log_time = 0.0

        # Primary navigation output + legacy layered topics
        self.publisher = self.create_publisher(PointCloud2, '/livox/lidar_filtered', 5)
        self.ground_pub = self.create_publisher(PointCloud2, '/livox/ground_cloud', 5)
        self.obstacle_pub = self.create_publisher(PointCloud2, '/livox/obstacle_cloud', 5)
        # Dedicated self-filter diagnostic topics
        self.debug_self_pub = self.create_publisher(PointCloud2, '/debug/self_points', 5)
        self.debug_rem_self_pub = self.create_publisher(PointCloud2, '/debug/remaining_self_points', 5)
        self.debug_env_pub = self.create_publisher(PointCloud2, '/debug/filtered_points', 5)
        self.debug_ground_pub = self.create_publisher(PointCloud2, '/debug/ground_points', 5)
        self.debug_obs_pub = self.create_publisher(PointCloud2, '/debug/obstacle_points', 5)
        self.debug_geom_pub = self.create_publisher(MarkerArray, '/debug/self_filter_geometry', 5)
        self.debug_hud_pub = self.create_publisher(MarkerArray, '/debug/avoidance_overlay', 5)
        self.debug_stats_pub = self.create_publisher(String, '/debug/self_filter_stats', 5)
        self.latest_cmd_vel = (0.0, 0.0, 0.0)

        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel',
            lambda m: setattr(self, 'latest_cmd_vel', (m.linear.x, m.linear.y, m.angular.z)), 10)
        self.subscription = self.create_subscription(
            PointCloud2, '/livox/lidar', self._enqueue_cloud, qos_profile_sensor_data)
        self.timer = self.create_timer(0.005, self.process)
        self.marker_timer = self.create_timer(1.0, self.publish_geometry_markers)
        self.get_logger().info(
            f'RobotSelfFilter active: use_3d={self.use_3d_self_filter}, '
            f'primitives={[p["name"] + "@" + p["frame"] for p in self.self_primitives]}'
        )

    def _enqueue_cloud(self, msg):
        pts_ts = None
        t_end_ns = None
        if (self.enable_time_slice_tf or self.enable_motion_deskew) and self.time_slice_count > 1:
            pts_ts = _extract_point_timestamps_ns(msg)
            if pts_ts is not None:
                t_end_ns = int(pts_ts.max())
        self.pending.append((msg, pts_ts, t_end_ns))

    def publish_geometry_markers(self):
        if self.debug_geom_pub.get_subscription_count() > 0 and self.self_primitives:
            # Stamp (0,0) lets RViz always render geometry at latest TF without extrapolation warnings.
            zero_stamp = Time(seconds=0).to_msg()
            self.debug_geom_pub.publish(
                build_self_filter_markers(self.self_primitives, zero_stamp)
            )

    def _lookup_matrix(self, target_frame, source_frame, stamp):
        if target_frame == source_frame:
            return np.eye(4, dtype=np.float64)
        tf = self.buffer.lookup_transform(target_frame, source_frame, stamp).transform
        return transform(
            [tf.translation.x, tf.translation.y, tf.translation.z],
            [tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w],
        )

    def process(self):
        while self.pending:
            msg, pts_ts, t_end_ns = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds / 1e9
            if not msg.header.frame_id or stamp.nanoseconds == 0 or age > self.max_age or age < -0.05:
                self.pending.popleft()
                self.tf_failure_count += 1
                self.get_logger().warning('Dropping cloud with invalid or stale timestamp/frame', throttle_duration_sec=5.0)
                continue
            try:
                base_mat = self._lookup_matrix('base_link', msg.header.frame_id, stamp)
                frame_transforms = {'base_link': base_mat, msg.header.frame_id: np.eye(4, dtype=np.float64)}
                for prim in self.self_primitives:
                    f = prim['frame']
                    if f not in frame_transforms:
                        frame_transforms[f] = self._lookup_matrix(f, msg.header.frame_id, stamp)
            except TransformException:
                self.tf_failure_count += 1
                # Wait for timestamp-bracketing yaw TF; never substitute latest TF or raw cloud.
                self.get_logger().warning('Waiting for cloud-time base_link/big_yaw_link TF', throttle_duration_sec=5.0)
                return

            if t_end_ns is not None and age < 0.13:
                # Wait briefly only for 50Hz base_link TF at scan-end; never stall 100ms waiting on 10Hz odom.
                if not self.buffer.can_transform('base_link', msg.header.frame_id, Time(nanoseconds=t_end_ns)):
                    return

            self.pending.popleft()
            t0 = time.perf_counter()
            base_time_slices = None
            deskew_slices = None
            slices_used = 1
            if pts_ts is not None:
                t_min = float(pts_ts.min())
                t_max = float(pts_ts.max())
                edges = np.linspace(t_min, t_max, self.time_slice_count + 1)
                built_base_slices = []
                built_deskew_slices = []
                odom_ref_inv = None
                if self.enable_motion_deskew:
                    try:
                        odom_ref = self._lookup_matrix('odom', msg.header.frame_id, stamp)
                        odom_ref_inv = np.linalg.inv(odom_ref)
                    except TransformException:
                        try:
                            odom_ref = self._lookup_matrix('odom', msg.header.frame_id, Time(seconds=0))
                            odom_ref_inv = np.linalg.inv(odom_ref)
                        except TransformException:
                            odom_ref_inv = None
                latest_base_mat = None
                latest_odom_mat = None
                for i in range(self.time_slice_count):
                    if i < self.time_slice_count - 1:
                        sl_mask = (pts_ts >= edges[i]) & (pts_ts < edges[i + 1])
                    else:
                        sl_mask = (pts_ts >= edges[i]) & (pts_ts <= edges[i + 1])
                    if not np.any(sl_mask):
                        continue
                    mid_ns = int(0.5 * (edges[i] + edges[i + 1]))
                    mid_time = Time(nanoseconds=mid_ns)
                    try:
                        sl_mat = self._lookup_matrix('base_link', msg.header.frame_id, mid_time)
                    except TransformException:
                        if latest_base_mat is None:
                            try:
                                latest_base_mat = self._lookup_matrix('base_link', msg.header.frame_id, Time(seconds=0))
                            except TransformException:
                                latest_base_mat = base_mat
                        sl_mat = latest_base_mat
                    built_base_slices.append((sl_mat, sl_mask))
                    if odom_ref_inv is not None:
                        try:
                            odom_sl = self._lookup_matrix('odom', msg.header.frame_id, mid_time)
                        except TransformException:
                            if latest_odom_mat is None:
                                try:
                                    latest_odom_mat = self._lookup_matrix('odom', msg.header.frame_id, Time(seconds=0))
                                except TransformException:
                                    latest_odom_mat = None
                            odom_sl = latest_odom_mat
                        if odom_sl is not None:
                            delta = odom_ref_inv @ odom_sl
                            if _is_valid_deskew_delta(delta):
                                built_deskew_slices.append((delta, sl_mask))
                            else:
                                built_deskew_slices.append((np.eye(4, dtype=np.float64), sl_mask))
                if self.enable_time_slice_tf and len(built_base_slices) > 1:
                    base_time_slices = built_base_slices
                    slices_used = len(built_base_slices)
                if self.enable_motion_deskew and len(built_deskew_slices) == len(built_base_slices) and len(built_deskew_slices) > 1:
                    # Stationary deadband: skip noisy LIO odom micro-jitter when robot is effectively parked.
                    max_d_trans = 0.0
                    max_d_rot = 0.0
                    for dmat, _ in built_deskew_slices:
                        dt_m = float(np.linalg.norm(dmat[:3, 3]))
                        cos_a = max(-1.0, min(1.0, 0.5 * (float(np.trace(dmat[:3, :3])) - 1.0)))
                        dr_r = math.acos(cos_a)
                        if dt_m > max_d_trans:
                            max_d_trans = dt_m
                        if dr_r > max_d_rot:
                            max_d_rot = dr_r
                    if max_d_trans >= self.deskew_min_trans_m or max_d_rot >= self.deskew_min_rot_rad:
                        deskew_slices = built_deskew_slices

            now_m = time.monotonic()
            self.obstacle_cloud_max_range = float(
                self.get_parameter('obstacle_cloud_max_range').value)
            self.outlier_max_range = float(
                self.get_parameter('outlier_max_range').value)
            fallback_plane = (
                self.cached_ground_plane
                if (self.cached_ground_plane is not None and (now_m - self.cached_ground_time) <= self.ground_cache_ttl)
                else None
            )

            pack_clouds = set()
            if self.ground_pub.get_subscription_count() > 0 or self.debug_ground_pub.get_subscription_count() > 0:
                pack_clouds.add('ground_cloud')
            if self.obstacle_pub.get_subscription_count() > 0 or self.debug_obs_pub.get_subscription_count() > 0:
                pack_clouds.add('obstacle_cloud')
            if self.debug_self_pub.get_subscription_count() > 0:
                pack_clouds.add('self_cloud')
            if self.debug_rem_self_pub.get_subscription_count() > 0:
                pack_clouds.add('remaining_self_cloud')
            if self.debug_env_pub.get_subscription_count() > 0:
                pack_clouds.add('env_cloud')

            want_diag = (
                bool(pack_clouds)
                or self.enable_ground_filter
                or self.debug_stats_pub.get_subscription_count() > 0
                or (now_m - self.last_stats_log_time >= 5.0)
            )
            try:
                result = filter_cloud(
                    msg, base_mat, self.radius, self.footprint,
                    self_primitives=self.self_primitives,
                    frame_transforms=frame_transforms,
                    base_time_slices=base_time_slices,
                    deskew_slices=deskew_slices,
                    combine_radius_and_footprint=self.combine_radius_and_footprint,
                    nav_footprint_radius=self.nav_footprint_radius,
                    enable_livox_tag_filter=self.enable_livox_tag_filter,
                    enable_ground_filter=self.enable_ground_filter,
                    ground_distance_threshold=self.ground_distance_threshold,
                    ground_max_tilt_deg=self.ground_max_tilt_deg,
                    ground_min_inliers=self.ground_min_inliers,
                    ground_clearing_max_z=self.ground_clearing_max_z,
                    fallback_ground_plane=fallback_plane,
                    enable_outlier_filter=self.enable_outlier_filter,
                    outlier_cell_size=self.outlier_cell_size,
                    outlier_min_neighbors=self.outlier_min_neighbors,
                    outlier_max_z=self.outlier_max_z,
                    outlier_max_range=self.outlier_max_range,
                    near_halo_radius=self.near_halo_radius,
                    near_halo_cell_size=self.near_halo_cell_size,
                    near_halo_min_neighbors=self.near_halo_min_neighbors,
                    mid_edge_radius=self.mid_edge_radius,
                    mid_edge_cell_size=self.mid_edge_cell_size,
                    mid_edge_min_neighbors=self.mid_edge_min_neighbors,
                    mid_edge_min_range=self.mid_edge_min_range,
                    obstacle_cloud_max_z=self.obstacle_cloud_max_z,
                    obstacle_cloud_max_range=self.obstacle_cloud_max_range,
                    return_diagnostics=want_diag,
                    pack_clouds=pack_clouds,
                )
                proc_ms = (time.perf_counter() - t0) * 1000.0
                if want_diag:
                    filtered_msg, diag = result
                    if diag.get('ground_plane') is not None:
                        self.cached_ground_plane = diag['ground_plane']
                        self.cached_ground_time = time.monotonic()
                    self.publisher.publish(filtered_msg)
                    if 'ground_cloud' in diag:
                        if self.ground_pub.get_subscription_count() > 0:
                            self.ground_pub.publish(diag['ground_cloud'])
                        if self.debug_ground_pub.get_subscription_count() > 0:
                            self.debug_ground_pub.publish(diag['ground_cloud'])
                    if 'obstacle_cloud' in diag:
                        obs_msg_out = diag['obstacle_cloud']
                        if self.obstacle_fusion_frames > 1 and obs_msg_out.width > 0:
                            try:
                                odom_from_sensor = self._lookup_matrix('odom', msg.header.frame_id, stamp)
                                fused_s, self._obs_fuse_pose = accumulate_far_obstacle_points(
                                    _xyz_from_cloud(obs_msg_out),
                                    odom_from_sensor,
                                    self.obs_odom_history,
                                    near_range=self.obstacle_sharpen_passthrough_m,
                                    last_pose=self._obs_fuse_pose,
                                )
                                obs_msg_out = _pack_xyz_cloud(msg.header, fused_s)
                            except TransformException:
                                self.obs_odom_history.clear()
                                self._obs_fuse_pose = None
                        # Viz-only: stamp 0 so RViz uses the latest map TF instead of a stale lidar stamp.
                        obs_msg_out.header.stamp.sec = 0
                        obs_msg_out.header.stamp.nanosec = 0
                        if self.obstacle_pub.get_subscription_count() > 0:
                            self.obstacle_pub.publish(obs_msg_out)
                        if self.debug_obs_pub.get_subscription_count() > 0:
                            self.debug_obs_pub.publish(obs_msg_out)
                    if 'self_cloud' in diag and self.debug_self_pub.get_subscription_count() > 0:
                        self.debug_self_pub.publish(diag['self_cloud'])
                    if 'remaining_self_cloud' in diag and self.debug_rem_self_pub.get_subscription_count() > 0:
                        self.debug_rem_self_pub.publish(diag['remaining_self_cloud'])
                    if 'env_cloud' in diag and self.debug_env_pub.get_subscription_count() > 0:
                        self.debug_env_pub.publish(diag['env_cloud'])
                    e2e_ms = (self.get_clock().now() - stamp).nanoseconds / 1e6
                    stats = diag['stats']
                    stats['tf_lookup_failures'] = self.tf_failure_count
                    stats['processing_latency_ms'] = round(proc_ms, 2)
                    stats['end_to_end_latency_ms'] = round(e2e_ms, 2)
                    stats['time_slices_used'] = slices_used
                    if self.debug_stats_pub.get_subscription_count() > 0:
                        smsg = String()
                        smsg.data = json.dumps(stats)
                        self.debug_stats_pub.publish(smsg)
                    if self.debug_hud_pub.get_subscription_count() > 0:
                        zero_stamp = Time(seconds=0).to_msg()
                        self.debug_hud_pub.publish(build_avoidance_overlay_markers(
                            zero_stamp,
                            stats.get('nearest_obstacle_base_xyz'),
                            stats.get('nearest_obstacle_dist_m'),
                            self.latest_cmd_vel,
                            roi_radius=self.obstacle_cloud_max_range,
                        ))
                    now_m = time.monotonic()
                    if now_m - self.last_stats_log_time >= 5.0:
                        self.last_stats_log_time = now_m
                        self.get_logger().info(
                            f'SelfFilter stats: raw={stats["raw_points"]}, '
                            f'self={stats["self_filtered_points"]}, '
                            f'env={stats["remaining_after_self_filter"]}, '
                            f'ground={stats["ground_points"]}, '
                            f'outliers={stats["outlier_removed_points"]}, '
                            f'out={stats["final_output_points"]}, '
                            f'residual_in_nav={stats["residual_inside_nav_footprint"]}, '
                            f'nearest_obs={stats["nearest_obstacle_dist_m"]}m, '
                            f'slices={slices_used}, tf_fail={self.tf_failure_count}, '
                            f'proc={proc_ms:.1f}ms, e2e={e2e_ms:.1f}ms'
                        )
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
