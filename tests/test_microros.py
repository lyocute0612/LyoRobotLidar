"""Check MicroROS USB framing, virtual board outputs and wheel speed regulation."""

from math import cos, isinf, pi, remainder, sin, tau
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from xml.etree import ElementTree as xml
import unittest

from lyo_robot.microros import VERSION_REQUEST, fault_ports, unpack_version
from lyo_robot.microros_calibration import CalibratedOdometry, PoseMeasurement, calibration_report, odometry_scale
from lyo_robot.microros_config_sim import ConfigBoard, frame
from lyo_robot.microros_odometry import normalize_odom
from lyo_robot.microros_sim import Peripherals
from lyo_robot.lidar import has_scan_returns, load_laser_mount, normalize_scan, parse_laser_mount, save_laser_mount
from lyo_robot.ros_runtime import LiveSensorClock, stamp_ns
from lyo_robot.sim_model import robot_description
from lyo_robot.simulation import WheelSpeedControl
from lyo_robot.yahboom import body_velocity, wheel_velocities


class ConfigTests(unittest.TestCase):
    def test_fragmented_queries_and_invalid_checksum(self):
        board = ConfigBoard()
        damaged = VERSION_REQUEST[:-1] + b"\x00"
        self.assertEqual(board.consume(b"noise" + damaged + VERSION_REQUEST[:3]), b"")
        self.assertEqual(unpack_version(b"noise" + board.consume(VERSION_REQUEST[3:])), (2, 0, 0))
        self.assertIsNone(unpack_version(frame(0x51, b"\x02\x00\x00", direction=0xf8)))
        board.config_until = 0
        self.assertEqual(board.consume(VERSION_REQUEST), b"")

    def test_flash_keeps_pending_configuration_across_reset(self):
        board = ConfigBoard()
        domain = b"\x3b\x00"
        board.consume(frame(6, domain, direction=0xf8))
        board.consume(frame(8, b"\x02\xfd", direction=0xf8))
        self.assertEqual(board.active[6], board.defaults[6])
        self.assertEqual(board.consume(frame(6, b"bad", direction=0xf8)), b"")
        self.assertEqual(board.consume(frame(0x50, b"\x06\x00", direction=0xf8)), frame(6, domain))
        board.reboot()
        self.assertEqual(board.active[6], domain)
        self.assertEqual(board.active[8], b"\x00\xfd")
        board.consume(frame(0x21, b"\x5f\x5f", direction=0xf8))
        board.reboot()
        self.assertEqual(board.active, board.defaults)


class PeripheralsTests(unittest.TestCase):
    def test_buzzer_and_servo_limits(self):
        io = Peripherals()
        io.beep(300, 1.)
        self.assertAlmostEqual(io.buzzer_until, 1.3)
        io.beep(3, 1.)
        self.assertAlmostEqual(io.buzzer_until, 1.01)
        io.beep(65000, 1.)
        self.assertAlmostEqual(io.buzzer_until, 11.)
        io.beep(1, 1.)
        self.assertTrue(isinf(io.buzzer_until))
        io.beep(0, 2.)
        self.assertEqual(io.buzzer_until, 2.)
        io.set_servo("servo_s1", -900)
        io.set_servo("servo_s2", 40)
        self.assertEqual(io.servos, {"servo_s1": -90, "servo_s2": 20})
        io.restore_outputs()
        self.assertEqual(list(io.servos.values()), [0, 0])

    def test_wheels_approach_command_and_model_matches_joint_names(self):
        controller = WheelSpeedControl()
        desired = (.06, -.03, .18)
        targets = wheel_velocities(desired)
        first = controller.step(targets, .05)
        self.assertTrue(all(0 < abs(v) < abs(target) for v, target in zip(first, targets)))
        for _ in range(80):
            estimated = body_velocity(controller.step(targets, .05))
        for value, expected in zip(estimated, desired):
            self.assertAlmostEqual(value, expected, delta=.012)
        controller.reset()
        self.assertEqual(controller.step((0.,) * 4, .05), (0.,) * 4)
        joints = xml.fromstring(robot_description()).findall("joint")
        self.assertEqual({j.get("name") for j in joints if j.get("type") != "fixed"},
                         {"wheel_1", "wheel_2", "wheel_3", "wheel_4", "servo_s1", "servo_s2"})


class SensorTests(unittest.TestCase):
    def test_odometry_calibration_scales_lateral_motion_in_body_frame(self):
        def sample(x, y, angle):
            return NS(
                pose=NS(pose=NS(position=NS(x=x, y=y), orientation=NS(
                    x=0., y=0., z=sin(angle / 2), w=cos(angle / 2))), covariance=[1.] * 36),
                twist=NS(twist=NS(linear=NS(x=1., y=1.), angular=NS(z=1.)), covariance=[1.] * 36),
            )

        calibration = CalibratedOdometry((1., 1.04, 1.))
        calibration.apply(sample(0., 0., 0.))
        calibration.apply(sample(0., 0., pi / 2))
        motion = sample(-1., 0., pi / 2)
        calibration.apply(motion)
        self.assertAlmostEqual(motion.pose.pose.position.x, -1.04)
        self.assertAlmostEqual(motion.pose.pose.position.y, 0.)
        self.assertAlmostEqual(motion.twist.twist.linear.x, 1.)
        self.assertAlmostEqual(motion.twist.twist.linear.y, 1.04)
        self.assertAlmostEqual(motion.twist.covariance[7], 1.04 ** 2)

    def test_laser_mount_profile_round_trip_and_validation(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "laser-mount.json"
            self.assertIsNone(load_laser_mount(path))
            mount = parse_laser_mount(("8,5", "-2", "18", "90"))
            self.assertEqual(mount, (.085, -.02, .18, pi / 2))
            save_laser_mount(path, mount)
            self.assertEqual(load_laser_mount(path), mount)
            for fields in (("nan", "0", "18", "0"), ("0", "0", "18", "181"),
                           ("0", "", "18", "0"), ("0", "0", "-1", "0")):
                with self.assertRaises(ValueError):
                    parse_laser_mount(fields)
            path.write_text("[true, 0, 0, 0]")
            self.assertIsNone(load_laser_mount(path))

    def test_encoder_mask_names_physical_motor_ports(self):
        self.assertEqual(fault_ports(0b1010), "M2, M4")

    def test_raw_odometry_measurement_uses_initial_heading_and_keeps_a_full_turn(self):
        measure = PoseMeasurement()
        for step in range(9):
            measure.add((-.4 * step / 8, .9 * step / 8, remainder(pi / 2 + step * pi / 4, tau)))
        x, y, yaw = measure.result()
        self.assertAlmostEqual(x, .9)
        self.assertAlmostEqual(y, .4)
        self.assertAlmostEqual(yaw, 360.)

    def test_calibration_reports_signed_ports_and_separate_scale_factors(self):
        report = calibration_report(NS(ticks=("2", "2080", "-2084", "2076", "-2080"),
                                       forward=[(1., .8), (-1., -.8)], lateral=[(.8, 1.)], yaw=[(360., 300.)]))
        self.assertIn("M2: 1042.00 (-2084)", report)
        self.assertIn("Median of four ports: 1040.00", report)
        for result in ("Forward X: multiply the reported odometry by 1.25000",
                       "Lateral Y: multiply the reported odometry by 0.80000",
                       "Yaw: multiply the reported odometry by 1.20000"):
            self.assertIn(result, report)
        for pair in ((1., 0.), (1., -1.), (1., float('nan')), (float('inf'), 1.)):
            with self.assertRaises(ValueError):
                odometry_scale(*pair)
        with self.assertRaises(ValueError):
            calibration_report(NS(ticks=("0", "1", "2", "3", "4"), forward=None, lateral=None, yaw=None))

    def test_sensor_clock_rejects_progressing_delayed_samples(self):
        clock = LiveSensorClock()
        billion = 1_000_000_000
        capture = 100 * billion
        receive = 171 * billion

        def header_at(stamp):
            sec, nanosec = divmod(stamp, billion)
            return NS(stamp=NS(sec=sec, nanosec=nanosec))

        self.assertFalse(clock.align(header_at(capture), receive, 0))
        self.assertFalse(clock.align(header_at(capture + 160_000_000), receive + 8_000_000, 8_000_000))
        self.assertFalse(clock.align(header_at(capture + 240_000_000), receive + 240_000_000, 240_000_000))
        sample = header_at(capture + 410_000_000)
        self.assertFalse(clock.align(sample, receive + 410_000_000, 410_000_000))
        self.assertEqual(stamp_ns(sample), capture + 410_000_000)
        self.assertFalse(clock.align(header_at(capture), receive + 2 * billion, 2 * billion))
        sample = header_at(receive + 2 * billion)
        self.assertTrue(clock.align(sample, receive + 2 * billion, 2 * billion))
        self.assertEqual(stamp_ns(sample), receive + 2 * billion)

    def test_all_zero_scans_are_not_ready_and_are_not_forwarded(self):
        scan = NS(ranges=[0.] * 360, range_min=.12, range_max=8., intensities=[],
                  angle_min=0., angle_max=6.28, angle_increment=.017, time_increment=.0002)
        self.assertFalse(has_scan_returns(scan))
        self.assertIsNone(normalize_scan(scan, 497))
        scan.ranges = [float("inf"), 1.25, 0.]
        self.assertTrue(has_scan_returns(scan))
        self.assertEqual(normalize_scan(scan, 5).ranges[2], 1.25)

    def test_board_odom_keeps_pose_and_twist_but_drops_invalid_or_stale_data(self):
        vector = NS(x=.12, y=0., z=0.)
        pose = NS(position=vector, orientation=NS(x=0., y=0., z=0., w=.99))
        twist = NS(linear=vector, angular=NS(x=0., y=0., z=.1))
        stamp = NS(sec=2, nanosec=15_000_000)
        msg = NS(header=NS(stamp=stamp, frame_id="odom_frame"), child_frame_id="base_footprint",
                 pose=NS(pose=pose, covariance=[0.] * 36), twist=NS(twist=twist, covariance=[0.] * 36))
        self.assertIsNone(normalize_odom(msg, "", 3_000_000_000))
        self.assertIsNone(normalize_odom(msg, "", 1_000_000_000))
        self.assertIs(normalize_odom(msg, "", 2_100_000_000), msg)
        self.assertEqual(msg.header.frame_id, "odom")
        self.assertEqual(pose.orientation.w, 1.)
        self.assertEqual(twist.angular.z, .1)
        twist.linear.x = float("nan")
        self.assertIsNone(normalize_odom(msg, "", 2_100_000_000))
