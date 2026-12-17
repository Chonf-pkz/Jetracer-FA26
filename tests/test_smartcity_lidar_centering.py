"""Tests for runtime/lidar_centering.py. Simulated scenes only, no car."""
import math
import os
import unittest
from unittest import mock

from runtime import gap_follow, lidar_centering

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "configs", "smartcity_gap.json")


def line(x0, y0, x1, y1):
    steps = max(1, int(max(abs(x1 - x0), abs(y1 - y0)) / 0.02))
    return [(x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps) for i in range(steps + 1)]


def walls(left=0.38, right=-0.38, slope=0.0, x0=-0.5, x1=2.5):
    """Straight walls at lateral position left/right (car frame, y to the left); slope is dy/dx."""
    scene = []
    if left is not None:
        scene += line(x0, left + slope * x0, x1, left + slope * x1)
    if right is not None:
        scene += line(x0, right + slope * x0, x1, right + slope * x1)
    return scene


class CenteringTests(unittest.TestCase):
    def setUp(self):
        self.follower = lidar_centering.CenteringFollower(gap_follow.GapFollower(gap_follow.load_config(CONFIG)))
        self.front = self.follower.config["car_front_m"]

    def decide(self, points, follower=None, **kwargs):
        with mock.patch("runtime.gap_follow.scan_points", lambda *args: (points, 1.0)), \
                mock.patch("runtime.lidar_centering.scan_points", lambda *args: (points, 1.0)):
            return (follower or self.follower).decide(0.0, 0.0, [], 0.0, 1.0, **kwargs)

    def test_centred_car_goes_straight(self):
        decision = self.decide(walls())
        self.assertEqual(decision["reason"], "center_both")
        self.assertAlmostEqual(decision["angular"], 0.0, places=2)
        self.assertAlmostEqual(decision["center_offset_m"], 0.0, places=2)
        self.assertEqual(decision["state"], "forward")

    def test_car_right_of_centre_steers_left_and_the_reverse(self):
        right_of_centre = self.decide(walls(left=0.55, right=-0.21))
        self.assertGreater(right_of_centre["angular"], 0.05)
        self.assertGreater(right_of_centre["center_offset_m"], 0.1)
        self.follower.previous = 0.0
        left_of_centre = self.decide(walls(left=0.21, right=-0.55))
        self.assertLess(left_of_centre["angular"], -0.05)

    def test_car_pointing_at_a_wall_steers_away(self):
        # Car yawed 10 degrees to the left of the road: in the car frame both walls fall towards the right.
        decision = self.decide(walls(slope=-math.tan(math.radians(10))))
        self.assertEqual(decision["reason"], "center_both")
        self.assertLess(decision["angular"], -0.03)
        self.assertLess(decision["center_wall_deg"], -8)

    def test_opening_on_one_side_does_not_pull_the_car_into_it(self):
        decision = self.decide(walls(right=None))
        self.assertEqual(decision["reason"], "center_left")
        self.assertAlmostEqual(decision["angular"], 0.0, places=2)
        self.assertIsNone(decision["center_right_m"])

    def test_single_close_wall_pushes_the_car_away(self):
        left_wall = self.decide(walls(left=0.2, right=None))
        self.assertLess(left_wall["angular"], -0.05)
        self.follower.previous = 0.0
        right_wall = self.decide(walls(left=None, right=-0.2))
        self.assertGreater(right_wall["angular"], 0.05)

    def test_no_wall_in_range_goes_straight(self):
        decision = self.decide([])
        self.assertEqual(decision["reason"], "center_open")
        self.assertEqual(decision["angular"], 0.0)
        far = self.decide(walls(left=1.5, right=-1.5))
        self.assertEqual(far["reason"], "center_open")

    def test_steering_is_limited_and_speed_drops_with_it(self):
        gap = gap_follow.GapFollower(gap_follow.load_config(CONFIG))
        follower = lidar_centering.CenteringFollower(gap, {"max_steer": 0.1, "smoothing": 1.0})
        decision = self.decide(walls(left=0.62, right=-0.15), follower)
        self.assertEqual(decision["reason"], "center_both")
        self.assertAlmostEqual(decision["angular"], 0.1, places=3)
        config = gap.config
        self.assertLess(decision["linear"], config["cruise_speed"])
        self.assertGreaterEqual(decision["linear"], config["slow_speed"])

    def test_steering_is_smoothed(self):
        first = self.decide(walls(left=0.55, right=-0.21))
        second = self.decide(walls(left=0.55, right=-0.21))
        self.assertLess(abs(first["angular"]), abs(second["angular"]))

    def test_blocked_front_is_left_to_the_gap_follower(self):
        barrier = line(self.front + 0.5, -0.38, self.front + 0.5, 0.38)
        decision = self.decide(walls(x1=self.front + 0.5) + barrier)
        self.assertEqual(decision["center_mode"], "follow_gap")
        self.assertNotEqual(decision["reason"], "center_both")

    def test_route_mode_is_not_touched(self):
        decision = self.decide(walls(left=0.55, right=-0.21), target_heading=0.0)
        self.assertEqual(decision["center_mode"], "follow_gap")

    def test_old_scan_stops(self):
        with mock.patch("runtime.gap_follow.scan_points", lambda *args: ([], 1.0)):
            decision = self.follower.decide(0.0, 0.0, [], 0.0, 1.0, scan_age_s=5.0)
        self.assertEqual(decision["state"], "stop")
        self.assertEqual(self.follower.lost_scan()["state"], "stop")

    def test_a_box_beside_the_road_counts_as_a_wall_only_when_near(self):
        box = line(0.0, 0.25, 0.3, 0.25)
        decision = self.decide(walls(left=None, right=-0.38) + box)
        self.assertEqual(decision["reason"], "center_both")

    def test_unknown_or_bad_parameters_are_refused(self):
        gap = gap_follow.GapFollower(gap_follow.load_config(CONFIG))
        with self.assertRaises(ValueError):
            lidar_centering.CenteringFollower(gap, {"half_road": 0.4})
        with self.assertRaises(ValueError):
            lidar_centering.CenteringFollower(gap, {"smoothing": 0.0})
        with self.assertRaises(ValueError):
            lidar_centering.CenteringFollower(gap, {"x_back_m": 1.0, "x_front_m": 0.5})


if __name__ == "__main__":
    unittest.main()
