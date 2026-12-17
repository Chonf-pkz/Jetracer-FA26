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
        self.follower._last_angular = 0.0  # a new scene, not the next scan: steer_rate would limit the flip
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


class CreepSpeedTests(unittest.TestCase):
    """Beside an obstacle the adaptive speed used to fall to ~0 as the clearance approached stop_distance_m."""

    def decide(self, creep, free_m):
        from tests.test_smartcity_avoidance import ANGLE_MIN, INCREMENT, scan
        config = gap_follow.load_config(CONFIG)
        config["creep_speed"] = creep
        wall = [(config["car_front_m"] + free_m, -1.5, 1.5)]
        follower = gap_follow.GapFollower(config, adaptive_speed=True)
        return follower.decide(ANGLE_MIN, INCREMENT, scan(wall), 0.15, 12.0)

    def test_without_creep_the_car_crawls_just_above_the_stop_distance(self):
        slow = self.decide(0.0, 0.25)
        self.assertNotEqual(slow["state"], "stop")
        self.assertLess(slow["linear"], 0.03)

    def test_creep_speed_keeps_it_moving_while_the_heading_is_passable(self):
        moving = self.decide(0.06, 0.25)
        self.assertEqual(moving["linear"], 0.06)

    def test_creep_never_overrides_the_stop_rules(self):
        near = self.decide(0.06, 0.205)  # inside stop_distance_m + 0.01 m: no floor, still the slow formula
        self.assertLess(near["linear"], 0.06)
        self.assertEqual(self.decide(0.06, 0.225)["linear"], 0.06)  # 17/12: the car sat here at 0.0075 m/s
        stopped = self.decide(0.06, 0.15)
        self.assertEqual((stopped["state"], stopped["linear"]), ("stop", 0.0))

    def test_creep_does_not_slow_down_a_faster_command(self):
        far = self.decide(0.06, 1.2)
        self.assertGreater(far["linear"], 0.06)

    def test_old_configs_without_the_key_still_load_and_bad_values_are_refused(self):
        config = gap_follow.load_config(CONFIG)
        del config["creep_speed"]
        self.assertNotIn("creep_speed", gap_follow.validate_config(config))
        for bad in (-0.01, config["slow_speed"] + 0.01, float("nan"), True):
            config["creep_speed"] = bad
            with self.assertRaises(ValueError):
                gap_follow.validate_config(config)


class SteeringStabilityTests(unittest.TestCase):
    """17/12: the heading flipped between about -45 and +35 degrees at full lock every 0.1 to 0.5 s."""

    def follower(self, **extra):
        config = gap_follow.load_config(CONFIG)
        config.update(extra)
        return gap_follow.GapFollower(config, adaptive_speed=True)

    def scene(self, left_open):
        from tests.test_smartcity_avoidance import ANGLE_MIN, INCREMENT, scan
        # a barrier across the front with a gap on one side; the car is 0.55 m from it
        boxes = [(0.68, -1.2, 0.2)] if left_open else [(0.68, -0.2, 1.2)]
        return ANGLE_MIN, INCREMENT, scan(boxes), 0.15, 12.0

    def flips(self, follower, scans):
        signs = []
        for left_open in scans:
            angular = follower.decide(*self.scene(left_open))["angular"]
            if angular:
                signs.append(1 if angular > 0 else -1)
        return sum(1 for a, b in zip(signs, signs[1:]) if a != b), signs

    def test_the_old_behaviour_flips_sides_every_time_the_better_gap_changes(self):
        flips, _ = self.flips(self.follower(steer_rate=0.0, side_hold_scans=0), [True, False] * 6)
        self.assertGreaterEqual(flips, 8)

    def test_holding_a_side_reduces_the_flipping_on_scenes_that_alternate(self):
        old, _ = self.flips(self.follower(steer_rate=0.0, side_hold_scans=0), [True, False] * 6)
        held, _ = self.flips(self.follower(steer_rate=0.0, side_hold_scans=10), [True, False] * 6)
        self.assertLessEqual(held, 1)
        self.assertLess(held, old)

    def test_a_side_that_is_still_open_is_kept_when_the_other_side_looks_slightly_better(self):
        def free_with(*open_headings):
            follower = self.follower(steer_rate=0.0, side_hold_scans=10)
            return follower, lambda *opened: dict((h, 1.2 if h in opened else 0.3) for h, _, _ in follower._headings)

        follower, free = free_with()
        state, _, heading = follower._choose(free(35.0))  # only a left gap
        self.assertGreater(heading, 0)
        _, _, heading = follower._choose(free(35.0, -5.0))  # now a right gap needing far less turn
        self.assertEqual(heading, 35.0)
        plain = self.follower(steer_rate=0.0, side_hold_scans=0)
        plain._choose(free(35.0))
        self.assertEqual(plain._choose(free(35.0, -5.0))[2], -5.0)  # the old behaviour: it flips

    def test_it_does_change_side_once_the_hold_has_run_out(self):
        flips, signs = self.flips(self.follower(steer_rate=0.0, side_hold_scans=3), [True] + [False] * 8)
        self.assertEqual(flips, 1)
        self.assertEqual(signs[-1], -1)

    def test_steer_rate_limits_how_fast_the_command_may_change(self):
        follower = self.follower(steer_rate=0.2, side_hold_scans=0)
        last = 0.0
        for left_open in [True, False] * 5:
            angular = follower.decide(*self.scene(left_open))["angular"]
            self.assertLessEqual(abs(angular - last), 0.2 + 1e-9)
            last = angular

    def test_a_stop_clears_the_steering_memory(self):
        from tests.test_smartcity_avoidance import ANGLE_MIN, INCREMENT, scan
        follower = self.follower(steer_rate=0.2)
        follower.decide(*self.scene(True))
        stop = follower.decide(ANGLE_MIN, INCREMENT, scan([(0.30, -1.5, 1.5)]), 0.15, 12.0)
        self.assertEqual((stop["state"], stop["angular"]), ("stop", 0.0))
        self.assertEqual(follower._last_angular, 0.0)

    def test_old_configs_without_the_keys_still_load_and_bad_values_are_refused(self):
        config = gap_follow.load_config(CONFIG)
        for key in ("steer_rate", "side_hold_scans"):
            del config[key]
        self.assertNotIn("steer_rate", gap_follow.validate_config(config))
        config["steer_rate"] = -0.1
        with self.assertRaises(ValueError):
            gap_follow.validate_config(config)
