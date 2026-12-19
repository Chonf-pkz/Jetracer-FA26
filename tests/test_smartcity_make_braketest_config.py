"""The braking-test configs must load, and on a flat barrier the follower must go straight then stop (simulated)."""
import math
import os
import tempfile
import unittest

from runtime import gap_follow
from tools import make_braketest_config

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
CONFIG = os.path.join(ROOT, "configs", "smartcity_gap.json")
RANGE_MIN, RANGE_MAX = 0.15, 12.0


def wall_scan(distance, yaw_deg, count=720):
    """A flat wall across the whole width at `distance` ahead of the LiDAR centre (LiDAR mounted yaw_deg turned)."""
    increment = 2 * math.pi / count
    angle_min = -math.pi
    ranges = []
    for i in range(count):
        car_angle = angle_min + i * increment - math.radians(yaw_deg)
        x = math.cos(car_angle)
        ranges.append(distance / x if x > 1e-3 else float("inf"))
    return angle_min, increment, ranges


class BraketestConfigTests(unittest.TestCase):
    def test_every_file_loads_and_only_the_wanted_keys_differ(self):
        base = gap_follow.load_config(CONFIG)
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(make_braketest_config.main(["--out-dir", d]), 0)
            for speed in (0.15, 0.20, 0.25, 0.30):
                config = gap_follow.load_config(os.path.join(d, "smartcity_braketest_{:.2f}.json".format(speed)))
                self.assertEqual((config["cruise_speed"], config["slow_speed"]), (speed, speed))
                self.assertNotIn("creep_speed", config)
                for key in ("car_front_m", "car_half_width_m", "lidar_yaw_deg", "max_steer"):
                    self.assertEqual(config[key], base[key], key)

    def test_speeds_above_the_trial_limit_are_refused_but_030_to_080_are_made(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(make_braketest_config.main(["--out-dir", d, "--speeds", "0.9"]), 1)
            self.assertEqual(os.listdir(d), [])
            self.assertEqual(make_braketest_config.main(["--out-dir", d, "--speeds", "0.5", "0.8"]), 0)
            from runtime import smartcity_speed
            for speed in (0.5, 0.8):
                config = gap_follow.load_config(os.path.join(d, "smartcity_braketest_{:.2f}.json".format(speed)))
                self.assertTrue(smartcity_speed.is_braking_test_config(config))
            self.assertFalse(smartcity_speed.is_braking_test_config(gap_follow.load_config(CONFIG)))

    def test_a_flat_barrier_gives_forward_at_constant_speed_then_stop_with_no_steering(self):
        for speed in (0.15, 0.25, 0.30):
            config = gap_follow.validate_config(make_braketest_config.make(gap_follow.load_config(CONFIG), speed))
            follower = gap_follow.GapFollower(config, adaptive_speed=False)
            distance, states = 2.0, []
            while distance > 0.3 and not (states and states[-1][0] == "stop"):
                angle_min, increment, ranges = wall_scan(distance + config["car_front_m"], config["lidar_yaw_deg"])
                decision = follower.decide(angle_min, increment, ranges, RANGE_MIN, RANGE_MAX)
                states.append((decision["state"], decision["linear"], decision["angular"]))
                distance -= decision["linear"] * 0.125
            self.assertEqual(states[-1][0], "stop", speed)
            for state, linear, angular in states[:-1]:
                self.assertIn(state, ("forward", "slow"), speed)
                self.assertEqual((linear, angular), (speed, 0.0), speed)
            self.assertGreater(distance, 0.4, speed)  # it stopped well before the barrier


if __name__ == "__main__":
    unittest.main()
