#!/usr/bin/env python3
"""Automatic 2D scan-to-map global localization & last-pose persistence for AMCL."""

import json
import math
import os
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty, Trigger


def quat_from_yaw(yaw: float):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AutoLocalizeNode(Node):
    def __init__(self):
        super().__init__('auto_localize')
        self.pose_file = Path(
            self.declare_parameter('pose_file', '/home/rm/maps/.last_amcl_pose.json').value
        )
        self.startup_delay = float(self.declare_parameter('startup_delay_sec', 2.0).value)
        self.max_scan_beams = int(self.declare_parameter('max_scan_beams', 90).value)
        self.sigma_m = float(self.declare_parameter('likelihood_sigma_m', 0.12).value)
        self.saved_accept_score = float(self.declare_parameter('saved_accept_score', 0.72).value)

        self.map_msg = None
        self.likelihood = None
        self.free_xy = None
        self.map_meta = None
        self.latest_scan = None
        self.localized = False
        self.start_time = time.monotonic()
        self.last_save_time = 0.0
        self.nomotion_remaining = 0

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        scan_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.create_subscription(OccupancyGrid, '/map', self.cb_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, scan_qos)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.cb_amcl_pose, 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.nomotion_cli = self.create_client(Empty, '/request_nomotion_update')
        self.create_service(Trigger, '/auto_localize', self.srv_trigger)
        self.create_timer(0.5, self.timer_cb)

        self.get_logger().info(f'auto_localize ready (pose_file={self.pose_file})')

    def cb_map(self, msg: OccupancyGrid):
        self.map_msg = msg
        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))

        # Distance transform from occupied cells (>= 65)
        occ = (grid >= 65).astype(np.uint8)
        free_for_dt = (1 - occ).astype(np.uint8)
        dist_cells = cv2.distanceTransform(free_for_dt, cv2.DIST_L2, 5)
        dist_m = dist_cells * res
        self.likelihood = np.exp(-0.5 * (dist_m / self.sigma_m) ** 2).astype(np.float32)

        # Free candidate cells (value == 0) at coarse stride ~0.24 m, eroded slightly from walls
        stride = max(1, int(round(0.24 / res)))
        free_mask = (grid == 0) & (dist_m >= 0.25)
        ys, xs = np.nonzero(free_mask[::stride, ::stride])
        xs = xs * stride
        ys = ys * stride
        self.free_xy = np.stack([ox + (xs + 0.5) * res, oy + (ys + 0.5) * res], axis=1).astype(np.float32)
        self.map_meta = (w, h, res, ox, oy)
        self.get_logger().info(
            f'Loaded map {w}x{h} res={res:.3f}m, {len(self.free_xy)} coarse free candidates'
        )

    def cb_scan(self, msg: LaserScan):
        self.latest_scan = msg

    def cb_amcl_pose(self, msg: PoseWithCovarianceStamped):
        cov = msg.pose.covariance
        pos_var = float(cov[0] + cov[7])
        yaw_var = float(cov[35])
        now = time.monotonic()
        if pos_var < 0.04 and yaw_var < 0.05 and (now - self.last_save_time) >= 2.0 and self.map_meta:
            self.last_save_time = now
            p = msg.pose.pose.position
            yaw = yaw_from_quat(msg.pose.pose.orientation)
            payload = {
                'x': round(float(p.x), 4),
                'y': round(float(p.y), 4),
                'yaw': round(float(yaw), 4),
                'map_meta': [int(self.map_meta[0]), int(self.map_meta[1]), round(float(self.map_meta[2]), 4)],
                'saved_at': time.time(),
            }
            try:
                self.pose_file.parent.mkdir(parents=True, exist_ok=True)
                tmp = self.pose_file.with_suffix('.tmp')
                tmp.write_text(json.dumps(payload), encoding='utf-8')
                os.replace(tmp, self.pose_file)
            except Exception as e:
                self.get_logger().warn(f'Failed to save last pose: {e}', throttle_duration_sec=10.0)

    def extract_scan_xy(self, scan: LaserScan):
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment
        rmin = max(0.35, float(scan.range_min))
        rmax = min(14.0, float(scan.range_max))
        valid = np.isfinite(ranges) & (ranges >= rmin) & (ranges <= rmax)
        ranges = ranges[valid]
        angles = angles[valid]
        if len(ranges) < 15:
            return None
        if len(ranges) > self.max_scan_beams:
            idx = np.linspace(0, len(ranges) - 1, self.max_scan_beams, dtype=np.int32)
            ranges = ranges[idx]
            angles = angles[idx]
        return np.stack([ranges * np.cos(angles), ranges * np.sin(angles)], axis=1)

    def score_poses(self, poses_xy: np.ndarray, yaw: float, scan_xy: np.ndarray) -> np.ndarray:
        w, h, res, ox, oy = self.map_meta
        c, s = math.cos(yaw), math.sin(yaw)
        rot_x = scan_xy[:, 0] * c - scan_xy[:, 1] * s
        rot_y = scan_xy[:, 0] * s + scan_xy[:, 1] * c
        # Broadcast: (N_poses, N_beams)
        wx = poses_xy[:, 0:1] + rot_x[None, :]
        wy = poses_xy[:, 1:2] + rot_y[None, :]
        gx = np.floor((wx - ox) / res).astype(np.int32)
        gy = np.floor((wy - oy) / res).astype(np.int32)
        inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        gx_c = np.clip(gx, 0, w - 1)
        gy_c = np.clip(gy, 0, h - 1)
        vals = np.where(inb, self.likelihood[gy_c, gx_c], 0.0)
        return vals.mean(axis=1)

    def refine_around(self, cx: float, cy: float, cyaw: float, scan_xy: np.ndarray,
                      xy_radius: float, xy_step: float, yaw_radius_deg: float, yaw_step_deg: float):
        xs = np.arange(cx - xy_radius, cx + xy_radius + 1e-6, xy_step, dtype=np.float32)
        ys = np.arange(cy - xy_radius, cy + xy_radius + 1e-6, xy_step, dtype=np.float32)
        gx, gy = np.meshgrid(xs, ys)
        pts = np.stack([gx.ravel(), gy.ravel()], axis=1)
        best_score = -1.0
        best_pose = (cx, cy, cyaw)
        yaws = np.deg2rad(np.arange(-yaw_radius_deg, yaw_radius_deg + 1e-6, yaw_step_deg)) + cyaw
        for yaw in yaws:
            sc = self.score_poses(pts, float(yaw), scan_xy)
            idx = int(np.argmax(sc))
            if float(sc[idx]) > best_score:
                best_score = float(sc[idx])
                best_pose = (float(pts[idx, 0]), float(pts[idx, 1]), float(yaw))
        return best_score, best_pose

    def localize_once(self):
        if self.likelihood is None or self.latest_scan is None or self.free_xy is None or len(self.free_xy) == 0:
            return False, 'Waiting for /map and /scan'
        scan_xy = self.extract_scan_xy(self.latest_scan)
        if scan_xy is None:
            return False, 'Too few valid scan beams'

        t0 = time.monotonic()
        # 1. Try saved last pose first
        if self.pose_file.exists():
            try:
                saved = json.loads(self.pose_file.read_text(encoding='utf-8'))
                sm = saved.get('map_meta')
                cur_meta = [int(self.map_meta[0]), int(self.map_meta[1]), round(float(self.map_meta[2]), 4)]
                if sm == cur_meta:
                    sc, pose = self.refine_around(
                        float(saved['x']), float(saved['y']), float(saved['yaw']),
                        scan_xy, xy_radius=0.25, xy_step=0.05, yaw_radius_deg=12.0, yaw_step_deg=3.0
                    )
                    if sc >= self.saved_accept_score:
                        sc, pose = self.refine_around(
                            pose[0], pose[1], pose[2], scan_xy,
                            xy_radius=0.06, xy_step=0.02, yaw_radius_deg=3.0, yaw_step_deg=0.5
                        )
                        dt = time.monotonic() - t0
                        self.publish_initial_pose(*pose, cov_xy=0.04, cov_yaw=0.03)
                        msg = (f'Auto-localized from saved pose in {dt:.2f}s: '
                               f'x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={math.degrees(pose[2]):.1f}deg, score={sc:.3f}')
                        self.get_logger().info(msg)
                        return True, msg
            except Exception as e:
                self.get_logger().warn(f'Ignoring saved pose file: {e}')

        # 2. Global coarse search: 36 yaws x all free cells
        top_candidates = []
        for deg in range(0, 360, 10):
            yaw = math.radians(deg)
            sc = self.score_poses(self.free_xy, yaw, scan_xy)
            # Keep top 2 per angle
            k = min(2, len(sc))
            idxs = np.argpartition(sc, -k)[-k:]
            for idx in idxs:
                top_candidates.append((float(sc[idx]), float(self.free_xy[idx, 0]), float(self.free_xy[idx, 1]), yaw))

        top_candidates.sort(key=lambda x: x[0], reverse=True)
        # Deduplicate spatially (within 0.4m & 20deg) and refine top 5
        seeds = []
        for cand in top_candidates:
            if all(math.hypot(cand[1] - s[1], cand[2] - s[2]) > 0.4 or abs(math.atan2(math.sin(cand[3] - s[3]), math.cos(cand[3] - s[3]))) > 0.35 for s in seeds):
                seeds.append(cand)
                if len(seeds) >= 5:
                    break

        best_score = -1.0
        best_pose = (0.0, 0.0, 0.0)
        for _, sx, sy, syaw in seeds:
            sc, pose = self.refine_around(
                sx, sy, syaw, scan_xy,
                xy_radius=0.24, xy_step=0.06, yaw_radius_deg=10.0, yaw_step_deg=2.0
            )
            if sc > best_score:
                best_score = sc
                best_pose = pose

        # Ultra-fine refinement
        best_score, best_pose = self.refine_around(
            best_pose[0], best_pose[1], best_pose[2], scan_xy,
            xy_radius=0.06, xy_step=0.02, yaw_radius_deg=2.0, yaw_step_deg=0.5
        )
        dt = time.monotonic() - t0
        self.publish_initial_pose(*best_pose, cov_xy=0.06, cov_yaw=0.05)
        msg = (f'Global auto-localized in {dt:.2f}s: '
               f'x={best_pose[0]:.3f}, y={best_pose[1]:.3f}, yaw={math.degrees(best_pose[2]):.1f}deg, score={best_score:.3f}')
        self.get_logger().info(msg)
        return True, msg

    def publish_initial_pose(self, x: float, y: float, yaw: float, cov_xy: float = 0.06, cov_yaw: float = 0.05):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.latest_scan.header.stamp if self.latest_scan is not None else TimeMsg(sec=0, nanosec=0)
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_from_yaw(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = cov_xy
        cov[7] = cov_xy
        cov[35] = cov_yaw
        msg.pose.covariance = cov
        self.init_pub.publish(msg)
        self.nomotion_remaining = 3

    def timer_cb(self):
        if self.nomotion_remaining > 0:
            if self.nomotion_cli.service_is_ready():
                self.nomotion_cli.call_async(Empty.Request())
                self.nomotion_remaining -= 1
            return

        if not self.localized and (time.monotonic() - self.start_time) >= self.startup_delay:
            ok, _ = self.localize_once()
            if ok:
                self.localized = True

    def srv_trigger(self, request, response):
        ok, msg = self.localize_once()
        response.success = ok
        response.message = msg
        return response


def main():
    rclpy.init()
    node = AutoLocalizeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
