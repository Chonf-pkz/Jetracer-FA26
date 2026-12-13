"""Tests for the LiDAR avoidance logic with synthetic scans. No car data is involved."""
import contextlib
import io
import json
import math
import os
import tempfile
import unittest

from runtime import obstacle_avoidance as oa

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.path.join(ROOT, "configs", "smartcity_avoidance.json")
BEAMS = 720
ANGLE_MIN = -math.pi
INCREMENT = 2 * math.pi / BEAMS


def config(**changes):
    values = oa.load_config(CONFIG_PATH)
    values.update(changes)
    return values


def scan(boxes=(), background=3.0, yaw_deg=180.0):
    """Ranges for flat obstacles given as (x_distance_from_origin, y_min, y_max) in the car frame."""
    ranges = []
    for index in range(BEAMS):
        angle = ANGLE_MIN + index * INCREMENT + math.radians(yaw_deg)
        best = background
        for x, y_min, y_max in boxes:
            cos = math.cos(angle)
            if cos <= 1e-6:
                continue
            distance = x / cos
            if y_min <= distance * math.sin(angle) <= y_max:
                best = min(best, distance)
        ranges.append(best)
    return ranges


def decide(avoider, ranges, age=0.0):
    return avoider.decide(ANGLE_MIN, INCREMENT, ranges, 0.15, 12.0, scan_age_s=age)


CENTER_FAR = (0.75, -0.08, 0.08)   # 0.60 m ahead of the bumper: inside the slow zone
CENTER_CLOSE = (0.35, -0.08, 0.08)  # 0.20 m ahead: inside the stop zone
LEFT_BLOCK = (0.6, 0.2, 0.6)
RIGHT_BLOCK = (0.6, -0.6, -0.2)


class AvoidanceTests(unittest.TestCase):
    def test_empty_road_goes_forward(self):
        result = decide(oa.Avoider(config()), scan())
        self.assertEqual((result["state"], result["angular"]), (oa.FORWARD, 0.0))
        self.assertEqual(result["linear"], 0.15)

    def test_close_obstacle_stops(self):
        result = decide(oa.Avoider(config()), scan([CENTER_CLOSE]))
        self.assertEqual((result["state"], result["linear"], result["angular"]), (oa.STOP, 0.0, 0.0))
        self.assertEqual(result["reason"], "obstacle_too_close")

    def test_avoids_towards_the_open_side_with_the_right_sign(self):
        left = decide(oa.Avoider(config()), scan([CENTER_FAR, RIGHT_BLOCK]))
        self.assertEqual(left["state"], oa.AVOID_LEFT)
        self.assertGreater(left["angular"], 0)
        right = decide(oa.Avoider(config()), scan([CENTER_FAR, LEFT_BLOCK]))
        self.assertEqual(right["state"], oa.AVOID_RIGHT)
        self.assertLess(right["angular"], 0)

    def test_no_open_side_slows_down_and_stops_when_close(self):
        avoider = oa.Avoider(config())
        self.assertEqual(decide(avoider, scan([CENTER_FAR, LEFT_BLOCK, RIGHT_BLOCK]))["state"], oa.SLOW)
        self.assertEqual(decide(avoider, scan([CENTER_CLOSE, LEFT_BLOCK, RIGHT_BLOCK]))["state"], oa.STOP)

    def test_forbidden_side_is_not_used(self):
        result = decide(oa.Avoider(config(), allowed_sides=("right",)), scan([CENTER_FAR]))
        self.assertEqual(result["state"], oa.AVOID_RIGHT)
        result = decide(oa.Avoider(config(), allowed_sides=()), scan([CENTER_FAR]))
        self.assertEqual(result["state"], oa.SLOW)

    def test_keeps_its_side_until_clear_for_several_scans(self):
        avoider = oa.Avoider(config(clear_cycles=3))
        self.assertEqual(decide(avoider, scan([CENTER_FAR, LEFT_BLOCK]))["state"], oa.AVOID_RIGHT)
        # The left side opens again, but the chosen side is kept.
        self.assertEqual(decide(avoider, scan([CENTER_FAR]))["state"], oa.AVOID_RIGHT)
        self.assertEqual(decide(avoider, scan())["state"], oa.AVOID_RIGHT)
        self.assertEqual(decide(avoider, scan())["state"], oa.AVOID_RIGHT)
        result = decide(avoider, scan())
        self.assertEqual((result["state"], result["reason"]), (oa.FORWARD, "clear_after_avoiding"))

    def test_obstacle_across_the_scan_seam_is_one_cluster(self):
        # With yaw 180 the first and last beams both point forward.
        points, _ = oa.scan_points(ANGLE_MIN, INCREMENT, scan([CENTER_FAR], background=float("inf")),
                                   0.15, 12.0, config())
        clusters = oa.obstacle_clusters(points, config())
        self.assertEqual(len(clusters), 1)
        ys = [y for _, y in clusters[0]]
        self.assertTrue(min(ys) < -0.05 < 0.05 < max(ys))

    def test_lidar_yaw_decides_which_way_is_forward(self):
        ranges = scan([CENTER_CLOSE])  # built for a LiDAR turned by 180 degrees
        wrong = decide(oa.Avoider(config(lidar_yaw_deg=0.0)), ranges)
        self.assertEqual(wrong["state"], oa.FORWARD)
        self.assertEqual(decide(oa.Avoider(config()), ranges)["state"], oa.STOP)

    def test_single_noise_return_is_ignored(self):
        ranges = scan()
        ranges[0] = 0.4
        self.assertEqual(decide(oa.Avoider(config()), ranges)["state"], oa.FORWARD)

    def test_fails_safe_on_old_or_mostly_invalid_scan(self):
        old = decide(oa.Avoider(config()), scan(), age=1.0)
        self.assertEqual((old["state"], old["reason"]), (oa.STOP, "scan_too_old"))
        blind = decide(oa.Avoider(config()), [float("inf")] * BEAMS)
        self.assertEqual((blind["state"], blind["reason"]), (oa.STOP, "too_few_valid_returns"))
        self.assertEqual(decide(oa.Avoider(config()), [])["state"], oa.STOP)

    def test_returns_inside_the_car_outline_are_ignored(self):
        points, valid = oa.scan_points(0.0, 0.1, [0.16], 0.15, 12.0, config(lidar_yaw_deg=0.0, car_front_m=0.2))
        self.assertEqual((points, valid), ([], 1.0))

    def test_config_is_strict(self):
        for changes in ({"surprise": 1}, {"stop_distance_m": 0.9}, {"car_front_m": 0},
                        {"min_cluster_points": 2.5}, {"avoid_steer": -0.1}, {"min_valid_fraction": 2}):
            with self.assertRaises(ValueError, msg=changes):
                oa.validate_config(config(**changes))
        incomplete = config()
        del incomplete["lidar_yaw_deg"]
        with self.assertRaises(ValueError):
            oa.validate_config(incomplete)
        with self.assertRaises(ValueError):
            oa.Avoider(config(), allowed_sides=("up",))


try:
    import numpy as np
    from tests.test_smartcity_replay_bag import HAVE_LIBS
except ImportError:  # pragma: no cover
    HAVE_LIBS = False


@unittest.skipUnless(HAVE_LIBS, "rosbags is needed (requirements-smartcity-laptop.txt)")
class RunOnBagTests(unittest.TestCase):
    def test_writes_one_log_line_per_scan_and_never_overwrites(self):
        from tests import test_smartcity_replay_bag as bags
        from tools import run_avoidance_on_bag as runner
        with tempfile.TemporaryDirectory() as directory:
            bag, log = os.path.join(directory, "t.bag"), os.path.join(directory, "d.jsonl")
            items = []
            for k, boxes in enumerate(([], [], [CENTER_CLOSE])):
                message = bags.SCAN(
                    header=bags.HEADER(seq=k, stamp=bags.T(sec=5 + k, nanosec=0), frame_id="laser_frame"),
                    angle_min=ANGLE_MIN, angle_max=math.pi, angle_increment=INCREMENT, time_increment=0.0,
                    scan_time=0.125, range_min=0.15, range_max=12.0,
                    ranges=np.array(scan(boxes), dtype=np.float32), intensities=np.array([], dtype=np.float32))
                items.append(("/scan", "sensor_msgs/msg/LaserScan", k + 0.1, message))
            bags.make_bag(bag, items)
            out = io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
                self.assertEqual(runner.main([bag, "--log", log]), 0)
                self.assertEqual(runner.main([bag, "--log", log]), 1)
            with open(log, encoding="utf-8") as stream:
                rows = [json.loads(line) for line in stream]
            self.assertEqual([r["decision"]["state"] for r in rows], [oa.FORWARD, oa.FORWARD, oa.STOP])
            self.assertEqual([r["inputs"]["scan"] for r in rows], [5.0, 6.0, 7.0])
            self.assertAlmostEqual(rows[0]["wall_s"], 5.1, places=3)


if __name__ == "__main__":
    unittest.main()
