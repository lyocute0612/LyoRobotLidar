"""Verify that the virtual wheels, walls and laser use the same motion and geometry."""

import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from lyo_robot.simulation import ROBOT_RADIUS, SimulatedRoom, VirtualCamera, write_room_map


class RoomTests(unittest.TestCase):
    def test_virtual_mecanum_encoder_directions(self):
        for velocity, signs in (((.1, 0, 0), (1, 1, 1, 1)), ((0, .1, 0), (-1, 1, 1, -1)),
                                ((0, 0, .2), (-1, -1, 1, 1))):
            room = SimulatedRoom()
            room.set_velocity(velocity)
            room.step(.10)
            self.assertEqual(tuple(math.copysign(1, count) for count in room.counts), signs)
        self.assertGreater(room.yaw, 0)

    def test_wall_stops_translational_motion_and_encoder_counts(self):
        room = SimulatedRoom()
        room.x = 2.32 - ROBOT_RADIUS - .003
        room.set_velocity((.1, 0, 0))
        room.step(.10)
        self.assertTrue(room.blocked)
        self.assertEqual(room.actual, (0., 0., 0.))
        self.assertEqual(room.counts, [0.] * 4)
        self.assertAlmostEqual(room.raycast(np.array([0.]))[0], ROBOT_RADIUS + .003)

    def test_room_map_camera_and_depth(self):
        with TemporaryDirectory() as directory:
            path = write_room_map(Path(directory))
            self.assertTrue(path.is_file())
            pgm = path.with_suffix(".pgm").read_bytes()
            self.assertTrue(pgm.startswith(b"P5\n96 72\n255\n"))
        image, depth = VirtualCamera().frame(SimulatedRoom())
        self.assertEqual(image.shape, (240, 320, 3))
        self.assertEqual(depth.shape, (240, 320))
        self.assertAlmostEqual(int(depth[119, 159]), 2320, delta=1)


if __name__ == "__main__":
    unittest.main()
