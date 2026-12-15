"""Tests for runtime/gap_follow.py. Simulated scenes only, no car."""
import os
import unittest
from unittest import mock

from runtime import gap_follow
from tools import show_decisions

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "configs", "smartcity_gap.json")


def line(x0, y0, x1, y1):
    """Returns every 2 cm along a straight surface, in the car frame."""
    steps = max(1, int(max(abs(x1 - x0), abs(y1 - y0)) / 0.02))
    return [(x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps) for i in range(steps + 1)]


class GapTests(unittest.TestCase):
    def setUp(self):
        self.follower = gap_follow.GapFollower(gap_follow.load_config(CONFIG))
        self.front = self.follower.config["car_front_m"]

    def decide(self, points, follower=None):
        with mock.patch("runtime.gap_follow.scan_points", lambda *args: (points, 1.0)):
            return (follower or self.follower).decide(0.0, 0.0, [], 0.0, 1.0)

    def barrier(self, distance, right, left):
        x = self.front + distance
        return line(x, right, x, left)

    def test_clear_road_goes_straight(self):
        decision = self.decide([])
        self.assertEqual((decision["state"], decision["angular"]), ("forward", 0.0))

    def test_barrier_with_room_on_the_left_turns_left_and_right_turns_right(self):
        left = self.decide(self.barrier(0.7, -1.2, 0.2))
        self.assertEqual(left["state"], "avoid_left")
        self.assertGreater(left["angular"], 0.0)
        self.follower.side = 0
        right = self.decide(self.barrier(0.7, -0.2, 1.2))
        self.assertEqual(right["state"], "avoid_right")
        self.assertLess(right["angular"], 0.0)

    def test_steering_is_limited(self):
        decision = self.decide(self.barrier(0.5, -1.5, 0.45))
        self.assertLessEqual(abs(decision["angular"]), self.follower.config["max_steer"])

    def test_box_off_centre_in_a_narrow_lane_is_passed_on_the_free_side(self):
        walls = line(-0.5, 0.36, 2.5, 0.36) + line(-0.5, -0.36, 2.5, -0.36)
        box = self.barrier(0.7, -0.36, 0.0)
        decision = self.decide(walls + box)
        self.assertEqual(decision["state"], "avoid_left")

    def test_chosen_side_is_kept_while_still_reasonable(self):
        self.decide(self.barrier(0.7, -0.4, 0.3))
        side = self.follower.side
        self.assertNotEqual(side, 0)
        second = self.decide(self.barrier(0.7, -0.35, 0.35))
        self.assertEqual(second["heading_deg"] > 0, side > 0)

    def test_too_close_stops_and_enclosed_does_not_pretend(self):
        self.assertEqual(self.decide(self.barrier(0.1, -0.3, 0.3))["state"], "stop")
        box_canyon = (line(-0.4, 0.3, 0.6, 0.3) + line(-0.4, -0.3, 0.6, -0.3)
                      + self.barrier(0.45, -0.3, 0.3))
        decision = self.decide(box_canyon)
        self.assertIn(decision["state"], ("slow", "stop"))
        self.assertEqual(decision["angular"], 0.0)

    def test_old_scan_and_lost_scan_stop(self):
        with mock.patch("runtime.gap_follow.scan_points", lambda *args: ([], 1.0)):
            self.assertEqual(self.follower.decide(0, 0, [], 0, 1, scan_age_s=2.0)["state"], "stop")
        self.assertEqual(self.follower.lost_scan()["reason"], "no_scan")

    def test_real_scan_arrays_and_readable_log(self):
        decision = self.follower.decide(-3.14159, 0.01, [3.0] * 628, 0.15, 12.0)
        self.assertEqual(decision["state"], "forward")
        text = "\n".join(show_decisions.format_record({"decision": decision}, 0.0))
        self.assertIn("huong chon", text)

    def test_profile_shows_which_headings_are_blocked(self):
        decision = self.decide(self.barrier(0.7, -1.2, 0.2))
        profile = decision["profile_m"]
        self.assertLess(profile["0"], 0.8)
        self.assertLess(profile["-30"], 0.8)
        self.assertEqual(profile["30"], self.follower.config["look_ahead_m"])
        text = "\n".join(show_decisions.format_record({"decision": decision}, 0.0))
        self.assertIn("+30:2.00", text)
        self.assertIn("-30:", text)

    def test_config_is_checked(self):
        with self.assertRaises(ValueError):
            gap_follow.validate_config({"surprise": 1})


if __name__ == "__main__":
    unittest.main()
