from math import pi
from types import SimpleNamespace
import unittest

import numpy as np

from lyo_robot.autonomy import (avoid_velocity, follow_velocity, frontier_step, guard_velocity,
                               lidar_target, patrol_path, patrol_velocity, sectors, vision_velocity)
from lyo_robot.vision.landmarks import hand_gesture
from lyo_robot.yahboom import STOP


class AutonomyTests(unittest.TestCase):
    def test_lidar_offset_changes_front_and_rear_clearance(self):
        scan = SimpleNamespace(range_min=.1, range_max=6., angle_min=0.,
                               angle_increment=pi, ranges=[.25, .25])
        front, _, rear, _ = sectors(scan, x=.06)
        self.assertAlmostEqual(front, .31)
        self.assertAlmostEqual(rear, .19)
        self.assertEqual(guard_velocity((-.05, 0., 0.), sectors(scan, x=.06)), STOP)

    def test_empty_scan_does_not_allow_movement_and_yaw_rotates_sectors(self):
        scan = SimpleNamespace(range_min=.1, range_max=6., angle_min=0., angle_increment=pi / 2,
                               ranges=[0., 0., 0., 0.])
        self.assertEqual(guard_velocity((.08, 0., 0.), sectors(scan)), STOP)
        scan.ranges = [.20, 2., 3., 4.]
        self.assertEqual(sectors(scan, pi / 2), (4., .20, 2., 3.))
        self.assertEqual(guard_velocity((.05, 0., 0.), sectors(scan)), STOP)
        self.assertEqual(guard_velocity((0., .05, 0.), sectors(scan)), (0., .05, 0.))
        self.assertEqual(guard_velocity((0., .0, .2), sectors(scan)), STOP)

    def test_line_and_rgbd_target(self):
        self.assertIsNone(vision_velocity("line", {"found": False}))
        line = vision_velocity("line", {"found": True, "x_error": .4, "heading_deg": 20.})
        self.assertGreater(line[0], 0.)
        self.assertLess(line[2], 0.)
        self.assertIsNone(vision_velocity("kcf", {"found": True, "x_error": .04, "distance_m": None}))
        self.assertGreater(vision_velocity("kcf", {"found": True, "x_error": .04, "distance_m": 1.})[0], 0.)
        self.assertEqual(vision_velocity("color", {"found": True, "x_error": -.7, "distance_m": 1.})[0], 0.)

    def test_lidar_avoids_and_tracks_contiguous_hits(self):
        self.assertEqual(avoid_velocity((.4, 1.2, 1., .9)), (0., 0., .25))
        scan = SimpleNamespace(range_min=.1, range_max=6., angle_min=-.3, angle_increment=.1,
                               ranges=[4., 4., .9, .89, .87, 4., 4.])
        self.assertGreater(follow_velocity(lidar_target(scan, 0.))[0], 0.)
        scan.ranges = [4., 4., .9, 4., .87, 4., 4.]
        self.assertIsNone(lidar_target(scan, 0.))

    def test_frontier_only_moves_across_known_free_cells(self):
        grid = np.zeros((20, 20), dtype=np.int8)
        grid[:, 16:] = -1
        target = frontier_step(grid, (4, 10), .10)
        self.assertEqual(target, (7, 10))
        grid[:, 9:11] = 100
        self.assertIsNone(frontier_step(grid, (4, 10), .10))

    def test_hand_gesture_needs_known_landmarks(self):
        points = [None] * 21
        self.assertIsNone(hand_gesture(points))
        for index, (base, joint, tip) in enumerate(((5, 6, 8), (9, 10, 12), (13, 14, 16), (17, 18, 20))):
            points[base], points[joint], points[tip] = (index, 2., 0.), (index, 1., 0.), (index, 0., 0.)
        self.assertEqual(hand_gesture(points), "Bàn tay mở")

    def test_patrol_rotates_the_route_and_returns_to_its_start(self):
        pose = (1., 2., pi / 2)
        for shape in ("triangle", "square", "parallelogram", "circle"):
            route = patrol_path(shape, .8, pose)
            self.assertEqual(route[-1], pose[:2])
        route = patrol_path("square", .8, pose)
        self.assertAlmostEqual(route[0][0], 1.)
        self.assertAlmostEqual(route[0][1], 2.8)
        forward, left, turn = patrol_velocity(pose, route[0])
        self.assertGreater(forward, 0.)
        self.assertAlmostEqual(left, 0.)
        self.assertEqual(turn, 0.)
