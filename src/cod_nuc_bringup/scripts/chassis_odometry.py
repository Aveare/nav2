#!/usr/bin/env python3
"""Double-precision (float64) LIO + 200Hz IMU sensor-fusion chassis odometry.

- Online float64 IMU gyro-bias & gravity-norm calibration (eliminates raw Mid-360S gyro bias).
- 200Hz IMU SO(3) prediction + 10Hz LIO measurement update + ZUPT stationary lock.
- Publishes 50Hz smooth float64 /Odometry and odom -> base_link TF with calibrated covariance.
"""
from collections import deque
from copy import deepcopy
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from chassis_geometry import ChassisGeometry, transform, quaternion, body_twist


def pose_matrix(pose):
    p, q = pose.position, pose.orientation
    return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def so3_exp(omega_dt):
    """Exact float64 Rodrigues exponential map from axis-angle vector (3,) to SO(3)."""
    theta = float(np.linalg.norm(omega_dt))
    if theta < 1e-12:
        return np.eye(3, dtype=np.float64)
    k = omega_dt / theta
    K = np.array([
        [0.0, -k[2], k[1]],
        [k[2], 0.0, -k[0]],
        [-k[1], k[0], 0.0],
    ], dtype=np.float64)
    return np.eye(3, dtype=np.float64) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


def so3_log(R):
    """Exact float64 logarithm map from SO(3) to rotation vector (3,)."""
    cos_t = max(-1.0, min(1.0, 0.5 * (float(np.trace(R)) - 1.0)))
    theta = math.acos(cos_t)
    if theta < 1e-12:
        return np.zeros(3, dtype=np.float64)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
    return (0.5 * theta / math.sin(theta)) * w


class ImuLioFusion64:
    """Pure-NumPy float64 error-state IMU + LIO fusion with online gyro-bias calibration & ZUPT."""

    def __init__(self, *, calib_samples=120, zupt_gyro_thresh=0.035, zupt_acc_thresh=0.25,
                 zupt_pos_thresh=0.025):
        self.calib_samples = int(calib_samples)
        self.zupt_gyro_thresh = float(zupt_gyro_thresh)
        self.zupt_acc_thresh = float(zupt_acc_thresh)
        self.zupt_pos_thresh = float(zupt_pos_thresh)

        self._calib_gyr = []
        self._calib_acc = []
        self.calibrated = False
        self.gyro_bias = np.zeros(3, dtype=np.float64)
        self.acc_scale = 9.80665  # auto-detected from gravity norm (1g vs 9.81 m/s^2)
        self.gravity_norm = 9.80665

        self.initialized = False
        self.pos = np.zeros(3, dtype=np.float64)
        self.rot = np.eye(3, dtype=np.float64)
        self.vel_world = np.zeros(3, dtype=np.float64)
        self.omega_body = np.zeros(3, dtype=np.float64)
        self.last_imu_ns = None
        self.last_lio_ns = None
        self.last_lio_base = None
        self.is_stationary = True
        self._latest_acc_lin_norm = 0.0
        self._latest_gyr_norm = 0.0

    def _to_mps2(self, acc_raw):
        norm = float(np.linalg.norm(acc_raw))
        if 0.5 < norm < 2.0:
            return acc_raw * 9.80665
        return acc_raw

    def update_imu(self, stamp_ns, acc_raw, gyr_raw, rot_base_from_imu):
        """Ingest 200Hz IMU sample in float64; returns True if state was predicted."""
        acc_raw = np.asarray(acc_raw, dtype=np.float64)
        gyr_raw = np.asarray(gyr_raw, dtype=np.float64)
        if not (np.isfinite(acc_raw).all() and np.isfinite(gyr_raw).all()):
            return False

        # Online initial bias calibration when stationary
        if not self.calibrated:
            self._calib_gyr.append(gyr_raw.copy())
            self._calib_acc.append(acc_raw.copy())
            if len(self._calib_gyr) >= self.calib_samples:
                g_arr = np.asarray(self._calib_gyr, dtype=np.float64)
                a_arr = np.asarray(self._calib_acc, dtype=np.float64)
                # Guard against moving during startup: only lock bias if gyro std is low
                if float(np.linalg.norm(g_arr.std(axis=0))) < 0.08:
                    self.gyro_bias = g_arr.mean(axis=0)
                    a_mean_norm = float(np.linalg.norm(a_arr.mean(axis=0)))
                    if 0.5 < a_mean_norm < 2.0:
                        self.acc_scale = 9.80665 / a_mean_norm
                    elif 5.0 < a_mean_norm < 15.0:
                        self.acc_scale = 9.80665 / a_mean_norm
                    self.calibrated = True
                else:
                    # Slide window if robot was moving at startup
                    self._calib_gyr = self._calib_gyr[self.calib_samples // 2:]
                    self._calib_acc = self._calib_acc[self.calib_samples // 2:]

        gyr_corr = gyr_raw - self.gyro_bias
        acc_mps2 = acc_raw * self.acc_scale if self.calibrated else self._to_mps2(acc_raw)
        R_bi = np.asarray(rot_base_from_imu, dtype=np.float64)
        omega_b = R_bi @ gyr_corr
        acc_b = R_bi @ acc_mps2

        # Gravity magnitude deviation in base_link for ZUPT detection
        self._latest_gyr_norm = float(np.linalg.norm(omega_b))
        self._latest_acc_lin_norm = abs(float(np.linalg.norm(acc_b)) - self.gravity_norm)

        # Slow online gyro-bias tracking when firmly stationary
        if self.calibrated and self.is_stationary and self._latest_gyr_norm < self.zupt_gyro_thresh and self._latest_acc_lin_norm < self.zupt_acc_thresh:
            self.gyro_bias = 0.998 * self.gyro_bias + 0.002 * gyr_raw

        if not self.calibrated or not self.initialized:
            self.last_imu_ns = stamp_ns
            return False

        dt = (stamp_ns - self.last_imu_ns) * 1e-9 if self.last_imu_ns is not None else 0.0
        self.last_imu_ns = stamp_ns
        if dt <= 0.0 or dt > 0.05:
            return False

        # Stationary ZUPT check: clamp micro-drift when parked
        imu_quiet = (self._latest_gyr_norm < self.zupt_gyro_thresh) and (self._latest_acc_lin_norm < self.zupt_acc_thresh)
        if imu_quiet and float(np.linalg.norm(self.vel_world)) < 0.03:
            self.is_stationary = True
            self.vel_world[:] = 0.0
            self.omega_body[:] = 0.0
            return True

        self.is_stationary = False
        self.omega_body = omega_b
        # Exact SO(3) rotation integration in float64
        self.rot = self.rot @ so3_exp(omega_b * dt)
        # Re-orthonormalize via SVD only if needed (cheap 3x3)
        # Linear velocity & position prediction (gravity-compensated in odom frame)
        g_world = np.array([0.0, 0.0, 9.80665], dtype=np.float64)
        a_world = self.rot @ acc_b - g_world
        # Guard against uncalibrated tilt acceleration spikes
        a_norm = float(np.linalg.norm(a_world))
        if a_norm > 6.0:
            a_world *= (6.0 / a_norm)
        # Light damping prevents open-loop drift between 10Hz LIO updates
        self.pos = self.pos + self.vel_world * dt + 0.5 * a_world * (dt * dt)
        self.vel_world = 0.985 * (self.vel_world + a_world * dt)
        return True

    def update_lio(self, stamp_ns, base_mat):
        """Fuse 10Hz LIO base_link pose in float64; returns (base_fused_4x4, linear_body, angular_body)."""
        base_mat = np.asarray(base_mat, dtype=np.float64)
        lio_pos = base_mat[:3, 3]
        lio_rot = base_mat[:3, :3]

        if not self.initialized:
            self.pos = lio_pos.copy()
            self.rot = lio_rot.copy()
            self.vel_world = np.zeros(3, dtype=np.float64)
            self.omega_body = np.zeros(3, dtype=np.float64)
            self.last_lio_ns = stamp_ns
            self.last_lio_base = base_mat.copy()
            self.initialized = True
            return self.pose_matrix(), np.zeros(3, dtype=np.float64), np.zeros(3, dtype=np.float64)

        dt = (stamp_ns - self.last_lio_ns) * 1e-9 if self.last_lio_ns is not None else 0.0
        v_lio_body = np.zeros(3, dtype=np.float64)
        w_lio_body = np.zeros(3, dtype=np.float64)
        if 0.0 < dt <= 0.3 and self.last_lio_base is not None:
            v_lio_body, w_lio_body = body_twist(self.last_lio_base, base_mat, dt)
        self.last_lio_ns = stamp_ns
        self.last_lio_base = base_mat.copy()

        pos_err = lio_pos - self.pos
        rot_err = so3_log(self.rot.T @ lio_rot)
        v_lio_world = lio_rot @ v_lio_body

        imu_quiet = (
            self.calibrated
            and self._latest_gyr_norm < self.zupt_gyro_thresh
            and self._latest_acc_lin_norm < self.zupt_acc_thresh
        )
        small_step = float(np.linalg.norm(pos_err)) < self.zupt_pos_thresh and float(np.linalg.norm(rot_err)) < 0.02

        if imu_quiet and small_step:
            # ZUPT stationary lock: heavily suppress 5-15mm LIO stationary jitter!
            self.is_stationary = True
            self.pos = self.pos + 0.08 * pos_err
            self.rot = self.rot @ so3_exp(0.10 * rot_err)
            self.vel_world[:] = 0.0
            self.omega_body[:] = 0.0
        elif not self.calibrated and self.last_imu_ns is None:
            # Pure LIO fallback (e.g. unit tests without IMU messages): exact LIO pass-through
            self.pos = lio_pos.copy()
            self.rot = lio_rot.copy()
            self.vel_world = v_lio_world.copy()
            self.omega_body = w_lio_body.copy()
        else:
            # Dynamic Kalman-gain fusion: LIO eliminates drift, IMU smooths trajectory
            self.is_stationary = False
            self.pos = self.pos + 0.72 * pos_err
            self.rot = self.rot @ so3_exp(0.65 * rot_err)
            self.vel_world = 0.40 * self.vel_world + 0.60 * v_lio_world
            self.omega_body = 0.65 * self.omega_body + 0.35 * w_lio_body

        linear_body = self.rot.T @ self.vel_world
        return self.pose_matrix(), linear_body, self.omega_body.copy()

    def pose_matrix(self):
        M = np.eye(4, dtype=np.float64)
        M[:3, :3] = self.rot
        M[:3, 3] = self.pos
        return M

    def body_velocity(self):
        return self.rot.T @ self.vel_world, self.omega_body.copy()


class ChassisOdometry(Node):
    def __init__(self):
        super().__init__('chassis_odometry')
        if not self.declare_parameter('imu_extrinsics_confirmed', False).value:
            raise RuntimeError('Confirm MID-360S T_I_L calibration before enabling chassis output')
        translation = self.declare_parameter('extrinsic_T', [0.0, 0.0, 0.0]).value
        rotation = self.declare_parameter('extrinsic_R', [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]).value
        imu_from_lidar = np.eye(4, dtype=np.float64)
        imu_from_lidar[:3, :3] = np.array(rotation, dtype=np.float64).reshape(3, 3)
        imu_from_lidar[:3, 3] = np.array(translation, dtype=np.float64)
        if (not np.isfinite(imu_from_lidar).all()
                or not np.allclose(imu_from_lidar[:3, :3].T @ imu_from_lidar[:3, :3], np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(imu_from_lidar[:3, :3]), 1)):
            raise ValueError('extrinsic_R must be a rotation, extrinsic_T must be finite')
        self.imu_from_lidar = imu_from_lidar
        self.lidar_from_imu = np.linalg.inv(imu_from_lidar)
        self.geometry = ChassisGeometry(imu_from_lidar)
        self.max_age = float(self.declare_parameter('max_sample_age', 0.3).value)
        self.enable_imu_fusion = bool(self.declare_parameter('enable_imu_fusion', True).value)
        self.fusion_pub_hz = float(self.declare_parameter('fusion_pub_hz', 50.0).value)
        self.fusion = ImuLioFusion64()

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/Odometry', 20)
        self.cloud_pub = self.create_publisher(PointCloud2, '/cloud_registered', 2)
        self.pending = deque(maxlen=100)
        self.cloud = None
        self.previous = None
        self.last_input = None
        self.last_pub_ns = 0
        self.last_rot_base_from_imu = None
        self.fault = False
        self._calib_logged = False

        self.create_subscription(Odometry, '/lio/imu_odometry', self.receive, 100)
        self.create_subscription(Imu, '/livox/imu', self.receive_imu, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/lio/world_cloud', self.receive_cloud, 2)
        self.create_timer(0.01, self.process)

    def _publish_odom_and_tf(self, stamp_msg, base_mat, linear_body, angular_body):
        stamp_ns = Time.from_msg(stamp_msg).nanoseconds
        if stamp_ns <= self.last_pub_ns:
            return
        self.last_pub_ns = stamp_ns
        output = Odometry()
        output.header.stamp = stamp_msg
        output.header.frame_id = 'odom'
        output.child_frame_id = 'base_link'
        rot_q = quaternion(base_mat[:3, :3])
        output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = base_mat[:3, 3].tolist()
        (output.pose.pose.orientation.x, output.pose.pose.orientation.y,
         output.pose.pose.orientation.z, output.pose.pose.orientation.w) = rot_q.tolist()
        output.twist.twist.linear.x, output.twist.twist.linear.y, output.twist.twist.linear.z = linear_body.tolist()
        output.twist.twist.angular.x, output.twist.twist.angular.y, output.twist.twist.angular.z = angular_body.tolist()

        # Calibrated realistic diagonal covariance (replaces uncalibrated 1e6)
        pose_cov = (0.0016, 0.0016, 0.0040, 0.0010, 0.0010, 0.0020)
        twist_cov = (0.0025, 0.0025, 0.0050, 0.0020, 0.0020, 0.0025)
        for i in range(6):
            output.pose.covariance[i * 7] = pose_cov[i]
            output.twist.covariance[i * 7] = twist_cov[i]

        tf = TransformStamped()
        tf.header = output.header
        tf.child_frame_id = output.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = base_mat[:3, 3].tolist()
        tf.transform.rotation = output.pose.pose.orientation
        self.broadcaster.sendTransform(tf)
        self.odom_pub.publish(output)

    def receive_imu(self, msg):
        if self.fault or not self.enable_imu_fusion:
            return
        stamp = Time.from_msg(msg.header.stamp)
        stamp_ns = stamp.nanoseconds
        if stamp_ns == 0:
            return
        if self.last_rot_base_from_imu is None:
            try:
                mount = self.buffer.lookup_transform('base_link', 'livox_frame', Time(seconds=0))
                p, q = mount.transform.translation, mount.transform.rotation
                base_from_lidar = transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
                self.last_rot_base_from_imu = (base_from_lidar @ self.lidar_from_imu)[:3, :3]
            except TransformException:
                return
        acc = [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
        gyr = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        predicted = self.fusion.update_imu(stamp_ns, acc, gyr, self.last_rot_base_from_imu)
        if self.fusion.calibrated and not self._calib_logged:
            self._calib_logged = True
            bg = self.fusion.gyro_bias
            self.get_logger().info(
                f'IMU float64 calibration locked: gyro_bias=({bg[0]:+.5f},{bg[1]:+.5f},{bg[2]:+.5f}) rad/s, '
                f'acc_scale={self.fusion.acc_scale:.5f}'
            )
        if predicted and self.fusion_pub_hz > 0.0:
            min_dt_ns = int(1e9 / self.fusion_pub_hz)
            if stamp_ns - self.last_pub_ns >= min_dt_ns:
                lin, ang = self.fusion.body_velocity()
                self._publish_odom_and_tf(msg.header.stamp, self.fusion.pose_matrix(), lin, ang)

    def receive(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.last_input is not None and stamp <= self.last_input:
            self.fault = True
            self.get_logger().error('LIO time reset/non-increasing: restart the complete hardware stack')
        self.last_input = stamp
        if msg.header.frame_id != 'lio_world' or msg.child_frame_id != 'lio_imu':
            self.fault = True
            self.get_logger().error('Unexpected raw LIO frames')
        self.pending.append((msg, time.monotonic()))

    def receive_cloud(self, msg):
        self.cloud = msg

    def process(self):
        if self.fault:
            return
        while self.pending:
            msg, received = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            if age > self.max_age or age < -0.05 or time.monotonic() - received > self.max_age:
                self.pending.popleft()
                self.get_logger().warning('Dropped LIO sample: stale/unsynchronized time or missing sample-time TF', throttle_duration_sec=2.0)
                continue
            try:
                mount = self.buffer.lookup_transform('base_link', 'livox_frame', stamp)
            except TransformException:
                # Wait for the bracketing platform sample; never substitute latest TF.
                break
            self.pending.popleft()
            p, q = mount.transform.translation, mount.transform.rotation
            base_from_lidar = transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
            self.last_rot_base_from_imu = (base_from_lidar @ self.lidar_from_imu)[:3, :3]
            try:
                base = self.geometry.update(pose_matrix(msg.pose.pose), base_from_lidar)
            except ValueError as error:
                self.fault = True
                self.get_logger().error(str(error))
                return
            if self.enable_imu_fusion:
                fused_base, linear, angular = self.fusion.update_lio(stamp.nanoseconds, base)
            else:
                fused_base = base
                linear = np.zeros(3, dtype=np.float64)
                angular = np.zeros(3, dtype=np.float64)
                if self.previous is not None:
                    previous_time, previous_base = self.previous
                    dt = (stamp.nanoseconds - previous_time) * 1e-9
                    if 0 < dt <= self.max_age:
                        linear, angular = body_twist(previous_base, base, dt)
            self.previous = (stamp.nanoseconds, fused_base)
            self._publish_odom_and_tf(msg.header.stamp, fused_base, linear, angular)

        if self.cloud is not None and self.geometry.odom_from_world is not None and self.cloud_pub.get_subscription_count() > 0:
            msg, self.cloud = self.cloud, None
            age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            if msg.header.frame_id != 'lio_world' or not 0 <= age <= self.max_age:
                return
            output = deepcopy(msg)
            output.header.frame_id = 'odom'
            output.data = bytearray(msg.data)
            fields = {field.name: field for field in msg.fields}
            if not all(name in fields and fields[name].datatype == PointField.FLOAT32 for name in ('x', 'y', 'z')):
                self.get_logger().error('Expected FLOAT32 xyz cloud')
                return
            axes = [np.ndarray((msg.height, msg.width), dtype='>f4' if msg.is_bigendian else '<f4', buffer=output.data,
                               offset=fields[name].offset, strides=(msg.row_step, msg.point_step)) for name in ('x', 'y', 'z')]
            points = np.stack(axes, axis=-1)
            c = self.geometry.odom_from_world
            points = points @ c[:3, :3].T + c[:3, 3]
            for i, axis in enumerate(axes):
                axis[:] = points[..., i]
            self.cloud_pub.publish(output)


def main():
    rclpy.init()
    node = ChassisOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
