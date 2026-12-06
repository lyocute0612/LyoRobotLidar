"""Deterministic checks for the X3 serial protocol and manual-drive watchdog."""

import struct
import unittest
from uuid import uuid4

from lyo_robot.drive import COMMAND_TIMEOUT, ENCODER_TIMEOUT, DriveSession, decode
from lyo_robot.yahboom import STOP, EncoderReports, command_packet
from lyo_robot.teleop import joy_velocity


def encoder_frame(counts):
    body = bytes((19, 0x0D)) + struct.pack("<4i", *counts)
    return b"\xff\xfb" + body + bytes((sum(body) & 0xff,))


class SerialProtocolTests(unittest.TestCase):
    def test_forward_packet_matches_yahboom_wire_format(self):
        payload = struct.pack("<B3h", 1, 100, 0, 0)
        self.assertEqual(command_packet(0x12, payload), bytes.fromhex("ff fc 0a 12 01 64 00 00 00 00 00 81"))
        self.assertEqual(command_packet(0x01, b"\x01\x00"), bytes.fromhex("ff fc 05 01 01 00 07"))

    def test_correct_only_and_fragmented_signed_encoder_values(self):
        parser = EncoderReports()
        counts = (1800, -2500, 2**31 - 1, -2**31)
        valid = encoder_frame(counts)
        corrupt = bytes((valid[-1] ^ 128,))
        self.assertIsNone(parser.feed(b"noise\xff\xfb\x01" + valid[:-1] + corrupt + b"\xff"))
        self.assertIsNone(parser.feed(valid[1:8]))
        self.assertEqual(parser.feed(valid[8:]), counts)
        self.assertIsNone(parser.feed(b""))


class DriveSessionTests(unittest.TestCase):
    def setUp(self):
        self.session = DriveSession()
        self.owner = uuid4().hex

    def request(self, seq, velocity=(0, 0, 0), *, now=1.0, owner=None, lease=None, active=True):
        self.session.accept({"owner": owner or self.owner, "lease": lease or self.session.lease,
                             "seq": seq, "active": active, "velocity": list(velocity)}, now)

    def test_requires_feedback_then_zero_before_motion(self):
        self.request(1)
        self.assertEqual(self.session.owner, "")
        self.session.advance(1, (0, 0, 0, 0))
        self.request(2, (.1, 0, 0))
        self.assertEqual(self.session.velocity, STOP)
        self.request(3)
        self.request(4, (.1, 0, 0))
        self.assertEqual(self.session.velocity, (.1, 0, 0))

    def test_caps_omnidirectional_speed_and_ignores_duplicates_and_other_publisher(self):
        self.session.advance(1, (0, 0, 0, 0))
        self.request(1)
        self.request(2, (1, 1, -2))
        x, y, angular = self.session.velocity
        self.assertAlmostEqual((x**2 + y**2)**.5, .12)
        self.assertEqual(angular, -.35)
        self.request(2, (-.09, 0, 0))
        self.request(3, (-.09, 0, 0), owner=uuid4().hex)
        self.assertEqual(self.session.velocity, (x, y, angular))
        self.request(3)
        self.assertEqual(self.session.velocity, STOP)
        self.assertEqual(self.session.owner, self.owner)

    def test_lost_command_revokes_even_if_encoder_counts_keep_arriving(self):
        self.session.advance(1, (0, 0, 0, 0))
        lease = self.session.lease
        self.request(1)
        self.request(2, (.1, 0, 0))
        when = 1 + COMMAND_TIMEOUT
        self.session.advance(when, (42, 42, 42, 42))
        self.assertEqual(self.session.status()["reason"], "command_timeout")
        self.assertEqual(self.session.velocity, STOP)
        self.assertNotEqual(self.session.lease, lease)
        self.request(3, lease=lease, now=when)
        self.request(4, (.1, 0, 0), lease=lease, now=when)
        self.assertEqual(self.session.owner, "")
        self.assertEqual(self.session.velocity, STOP)

    def test_encoder_loss_revokes_while_commands_are_current(self):
        self.session.advance(1, (0, 0, 0, 0))
        self.request(1)
        self.session.advance(1.2, None)
        self.request(2, (.1, 0, 0), now=1.2)
        self.session.advance(1 + ENCODER_TIMEOUT + .001, None)
        self.assertEqual(self.session.velocity, STOP)
        self.assertFalse(self.session.ready)
        self.assertEqual(self.session.status()["reason"], "encoder_timeout")

    def test_explicit_disarm_and_invalid_float_force_zero(self):
        self.session.advance(1, (0, 0, 0, 0))
        self.request(1)
        self.request(2, (.1, 0, 0))
        self.request(3, active=False)
        self.assertEqual(self.session.status()["reason"], "released")
        self.assertEqual(self.session.velocity, STOP)
        self.request(4)
        self.request(5, (.1, 0, 0))
        self.request(6, (float("nan"), 0, 0))
        self.assertEqual(self.session.status()["reason"], "invalid_command")
        self.assertEqual(self.session.velocity, STOP)
        self.assertEqual(decode("[]"), {})
        self.assertEqual(decode("{" * 601), {})

    def test_microros_speed_profiles_preserve_lateral_cap_and_watchdog(self):
        self.session = DriveSession(.25, .12)
        self.session.advance(1, True)
        self.request(1)
        for seq, speed in enumerate((.05, .15, .25), 2):
            self.request(seq, joy_velocity((0, .5, 0), speed))
            self.assertEqual(self.session.velocity, (speed, 0., 0.))
        self.request(5, joy_velocity((.5, 0, 0), .25))
        self.assertEqual(self.session.velocity, (0., .12, 0.))
        self.request(6, (.25, .25, 2))
        x, y, yaw = self.session.velocity
        self.assertAlmostEqual((x*x+y*y)**.5, .25)
        self.assertLessEqual(y, .12)
        self.assertEqual(yaw, .35)
        self.session.advance(1 + COMMAND_TIMEOUT, True)
        self.assertEqual(self.session.velocity, STOP)


if __name__ == "__main__":
    unittest.main()
