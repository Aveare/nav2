import os
import sys
import tempfile
import time
from pathlib import Path
import unittest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.time import Time
from rm_interfaces.msg import AutoAimTarget

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from sentry_usb_bridge import SentryUSBBridge, resolve_serial_port
from nav_wire import Parser, Frame, COMMAND, FEEDBACK, SYNC_RESPONSE
from rmcv_wire import Parser as RMCVParser, FullPoseFrame, PoseFrame, SmallYawImuFrame, TargetFrame, crc16


class USBBridgeTest(unittest.TestCase):
    def setUp(self):
        self.master, slave = os.openpty()
        self.slave = slave
        os.set_blocking(self.master, False)
        self.sp_pty_dir = tempfile.TemporaryDirectory()
        self.sp_pty_path = str(Path(self.sp_pty_dir.name) / 'sp_gimbal_pty')
        rclpy.init(args=['--ros-args', '-p', 'port:='+os.ttyname(slave), '-p', 'sp_pty_path:='+self.sp_pty_path])
        self.node = SentryUSBBridge()
        self.parser = Parser()
        self.rmcv_parser = RMCVParser()

    def tearDown(self):
        self.node.close()
        self.node.destroy_node()
        rclpy.shutdown()
        os.close(self.master)
        os.close(self.slave)
        self.sp_pty_dir.cleanup()

    def read_bytes(self):
        time.sleep(.002)
        return os.read(self.master, 4096)

    def read_frames(self):
        return self.parser.feed(self.read_bytes())

    def ready(self):
        self.node.enable_drive = True
        now = time.monotonic()
        self.node.clock.updated = now
        self.node.yaw_at = now
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = .25, -.125, .5
        self.node.receive_command(command)
        odometry = Odometry()
        odometry.header.frame_id, odometry.child_frame_id = 'odom', 'base_link'
        odometry.header.stamp = self.node.get_clock().now().to_msg()
        self.node.receive_odometry(odometry)

    def test_real_pty_start_stop_drive_and_stale_odometry(self):
        self.node.poll()
        frames = self.read_frames()
        self.assertEqual(frames[0].kind, COMMAND)
        self.assertEqual(frames[0].flags, 0)
        self.ready()
        time.sleep(.021)
        self.node.poll()
        command = self.read_frames()[0]
        self.assertEqual(command.values, (.25, -.125, .5))
        self.assertEqual(command.flags, 1)
        self.node.odom_at -= 1.0
        time.sleep(.021)
        self.node.poll()
        command = self.read_frames()[0]
        self.assertEqual(command.flags, 0)
        self.assertEqual(command.values, (0.0, 0.0, 0.0))

    def test_fragmented_feedback_maps_original_mcu_sample(self):
        self.node.poll()
        request = [f for f in self.read_frames() if f.kind == 3][0]
        now = self.node.get_clock().now().nanoseconds
        # Sample at the sync response, then at +1ms. Both preserve MCU sample time.
        os.write(self.master, Frame(SYNC_RESPONSE, request.sequence, 1000000).encode())
        self.node.poll()
        self.assertIsNotNone(self.node.clock.offset_ns)
        feedback = Frame(FEEDBACK, 1, 1001000, (1.0, 0.0, 0.0), 1).encode()
        os.write(self.master, feedback[:11])
        self.node.poll()
        self.assertIsNone(self.node.last_joint_stamp)
        os.write(self.master, feedback[11:])
        self.node.poll()
        self.assertEqual(self.node.last_joint_stamp, 1001000*1000+self.node.clock.offset_ns)
        self.assertLess(abs(self.node.last_joint_stamp-now), 30000000)
        self.node.feedback(Frame(FEEDBACK, 2, 100, (0.0, 0.0, 0.0), 1), now, time.monotonic())
        self.assertIsNone(self.node.clock.offset_ns)  # MCU 重启后不能复用旧偏移。

    def test_autoaim_target_gate_timeout_and_fragmented_pose(self):
        self.node.poll()
        initial = self.read_bytes()
        initial_targets = [frame for frame in self.rmcv_parser.feed(initial)
                           if isinstance(frame, TargetFrame)]
        self.assertEqual(initial_targets[-1].target_id, 0)

        self.node.enable_autoaim = True
        target = AutoAimTarget()
        target.yaw, target.pitch = 30.0, -5.0
        target.yaw_speed, target.pitch_speed = .25, -.125
        target.yaw_acc, target.pitch_acc = 1.0, -2.0
        target.distance, target.shoot, target.target_id = 4.5, 1, 3
        self.node.receive_target(target)
        time.sleep(.011)
        self.node.poll()
        targets = [frame for frame in self.rmcv_parser.feed(self.read_bytes())
                   if isinstance(frame, TargetFrame)]
        self.assertEqual(targets[-1].target_id, 3)
        self.assertEqual(targets[-1].shoot, 1)

        self.node.target_at -= 1.0
        time.sleep(.011)
        self.node.poll()
        targets = [frame for frame in self.rmcv_parser.feed(self.read_bytes())
                   if isinstance(frame, TargetFrame)]
        self.assertEqual(targets[-1].target_id, 0)
        self.assertEqual(targets[-1].shoot, 0)

        sample_ms = 1000
        now_ns = self.node.get_clock().now().nanoseconds
        self.node.clock.offset_ns = now_ns - sample_ms * 1000000
        self.node.clock.updated = time.monotonic()
        pose = PoseFrame(7, sample_ms, 10.0, -2.0, .5, 15.5, 1, 107).encode()
        os.write(self.master, pose[:11])
        self.node.poll()
        self.assertIsNone(self.node.last_pose_stamp)
        os.write(self.master, pose[11:])
        self.node.poll()
        self.assertEqual(self.node.last_pose_sample_ms, sample_ms)
        self.assertEqual(self.node.last_pose_stamp, now_ns)

    def test_resolve_serial_port_prefers_by_id_and_falls_back(self):
        with tempfile.TemporaryDirectory() as tmp:
            by_id = Path(tmp) / 'usb-YueLuEmbedded_Vision_Comm_port_TEST-if00'
            by_id.write_text('', encoding='utf-8')
            resolved = resolve_serial_port('auto', by_id_globs=(str(Path(tmp) / 'usb-YueLuEmbedded_*'),))
            self.assertEqual(resolved, str(by_id))
        self.assertEqual(resolve_serial_port('auto', by_id_globs=(), fallback_port='/dev/ttyACM9'), '/dev/ttyACM9')
        self.assertEqual(resolve_serial_port('/dev/pts/42'), '/dev/pts/42')

    def test_full_pose_status_diagnostics_and_zero_target_shoot_gate(self):
        self.node.poll()
        _ = self.read_bytes()

        self.node.enable_autoaim = True
        zero_target = AutoAimTarget()
        zero_target.yaw, zero_target.pitch = 10.0, 2.0
        zero_target.distance, zero_target.shoot, zero_target.target_id = 1.5, 2, 0
        self.node.receive_target(zero_target)
        time.sleep(.012)
        self.node.poll()
        targets = [frame for frame in self.rmcv_parser.feed(self.read_bytes())
                   if isinstance(frame, TargetFrame)]
        self.assertEqual(targets[-1].target_id, 0)
        self.assertEqual(targets[-1].shoot, 0)

        sample_ms = 2500
        now_ns = self.node.get_clock().now().nanoseconds
        self.node.clock.offset_ns = now_ns - sample_ms * 1000000
        self.node.clock.updated = time.monotonic()
        full_pose = FullPoseFrame(
            12, 1.0, 0.0, 0.0, 0.0, 0.2, -0.3, 0.1, 23.5,
            sample_ms, sample_ms, sample_ms, sample_ms, 0x03ff, 1, 107).encode()
        os.write(self.master, full_pose[:29])
        self.node.poll()
        self.assertEqual(self.node.rx_full_pose_count, 0)
        os.write(self.master, full_pose[29:])
        self.node.poll()
        self.assertEqual(self.node.rx_full_pose_count, 1)
        self.assertTrue(self.node.last_pose_full)
        self.assertEqual(self.node.last_pose_valid_flags, 0x03ff)
        self.assertEqual(self.node.last_robot_id, 107)
        self.assertEqual(self.node.last_pose_mode, 1)

        status = self.node.build_status(time.monotonic(), now_ns)
        self.assertTrue(status['connected'])
        self.assertFalse(status['drive_valid'])
        self.assertIn('enable_drive_false', status['drive_gate_reasons'])
        self.assertTrue(status['clock_sync_ok'])
        self.assertTrue(status['full_pose'])
        self.assertEqual(status['robot_id'], 107)
        self.assertEqual(status['rx_full_pose_count'], 1)

        small_imu = SmallYawImuFrame(
            5, 1.0, 0.0, 0.0, 0.0, 0.25, -0.1, 0.05, 0.1, -0.2, 0.3, 2505, 0x0003).encode()
        os.write(self.master, small_imu[:19])
        self.node.poll()
        self.assertEqual(self.node.rx_small_imu_count, 0)
        os.write(self.master, small_imu[19:])
        self.node.poll()
        self.assertEqual(self.node.rx_small_imu_count, 1)
        self.assertTrue(self.node.last_small_imu_valid)
        self.assertTrue(self.node.last_small_imu_yaw_aligned)
        status = self.node.build_status(time.monotonic(), now_ns)
        self.assertEqual(status['rx_small_imu_count'], 1)
        self.assertTrue(status['small_yaw_imu_valid'])
        self.assertTrue(status['small_yaw_imu_yaw_aligned'])

        self.node.last_sample_us = 9999999
        self.node.pose_feedback(
            FullPoseFrame(13, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                          100, 100, 100, 100, 0x0001, 0, 0),
            now_ns, time.monotonic())
        self.assertIsNone(self.node.last_sample_us)
        self.assertIsNone(self.node.clock.offset_ns)

        self.node.disconnect(OSError('simulated unplug'))
        self.assertEqual(self.node.reconnect_count, 1)

    def test_sp_pty_bidirectional_passthrough(self):
        import struct
        self.node.poll()
        _ = self.read_bytes()
        self.assertTrue(os.path.islink(self.sp_pty_path))
        pty_fd = os.open(self.sp_pty_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            # 43B SpGimbalToVision: STM32 -> PTY
            body_rx = struct.pack('<2sBfffffffffH', b'SP', 1, 1.0, 0.0, 0.0, 0.0, 0.1, 0.2, -0.1, 0.0, 24.0, 7)
            frame_rx = body_rx + struct.pack('<H', crc16(body_rx))
            self.assertEqual(len(frame_rx), 43)
            os.write(self.master, frame_rx[:19])
            self.node.poll()
            self.assertEqual(self.node.rx_sp_pose_count, 0)
            os.write(self.master, frame_rx[19:])
            self.node.poll()
            self.assertEqual(self.node.rx_sp_pose_count, 1)
            self.assertEqual(self.node.last_sp_bullet_count, 7)
            self.assertEqual(os.read(pty_fd, 128), frame_rx)

            # 29B SpVisionToGimbal: PTY -> STM32
            body_tx = struct.pack('<2sBffffff', b'SP', 2, 0.5, 0.1, 0.0, -0.1, 0.0, 0.0)
            frame_tx = body_tx + struct.pack('<H', crc16(body_tx))
            self.assertEqual(len(frame_tx), 29)
            os.write(pty_fd, frame_tx)
            time.sleep(.005)
            self.node.poll()
            wire_out = self.read_bytes()
            self.assertIn(frame_tx, wire_out)
            self.assertEqual(self.node.tx_sp_cmd_count, 1)
            self.assertEqual(self.node.last_sp_cmd_mode, 2)
        finally:
            os.close(pty_fd)


if __name__ == '__main__':
    unittest.main()
