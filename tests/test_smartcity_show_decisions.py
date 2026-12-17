"""Tests for blocker reporting and tools/show_decisions.py. Simulated only, no car."""
import contextlib
import io
import json
import os
import tempfile
import unittest

from runtime.obstacle_avoidance import Avoider, load_config, nearest_blocker, side_blocker
from tools import show_decisions

CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      "configs", "smartcity_avoidance.json")


def record(seq, wall_s, state, blockers, free):
    return {"seq": seq, "wall_s": wall_s, "inputs": {"scan": wall_s},
            "decision": {"state": state, "reason": "r", "free_m": free, "blockers": blockers}}


class BlockerTests(unittest.TestCase):
    def test_wall_alongside_is_reported_with_its_extent(self):
        config = load_config(CONFIG)
        wall = [(x / 100.0, -0.2) for x in range(-30, 90, 3)]  # parallel to the car, on its right
        distance, blocker = side_blocker([wall], -1, config["look_ahead_m"], config)
        self.assertLess(distance, 0.04)
        self.assertEqual(blocker["y_m"], -0.2)
        front = config["car_front_m"]  # the wall spans x = -0.30 .. 0.87 m from the LiDAR
        self.assertEqual(blocker["from_nose_m"], [round(-0.30 - front, 2), round(0.87 - front, 2)])
        self.assertEqual(blocker["points"], len(wall))
        self.assertEqual(nearest_blocker([wall], 0.0, config), (config["look_ahead_m"], None))


def face(distance, low, high, config):
    """Returns on a flat face ``distance`` ahead of the nose, spanning y from low to high."""
    x = config["car_front_m"] + distance
    return [(x, y / 100.0) for y in range(int(round(low * 100)), int(round(high * 100)) + 1)]


class WideObstacleTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(CONFIG)

    def decide(self, points):
        """Run the real decision on car-frame points by replacing the scan conversion."""
        from unittest import mock
        with mock.patch("runtime.obstacle_avoidance.scan_points", lambda *args: (points, 1.0)):
            return Avoider(self.config).decide(0.0, 0.0, [], 0.0, 1.0)

    def test_centred_37_cm_obstacle_leaves_a_side_open(self):
        decision = self.decide(face(0.7, -0.18, 0.19, self.config))
        self.assertIn(decision["state"], ("avoid_left", "avoid_right"))

    def test_wall_in_the_strip_blocks_that_side(self):
        wall = [(x / 100.0, -0.2) for x in range(-30, 120, 3)]
        obstacle = face(0.7, -0.18, 0.19, self.config)
        decision = self.decide(obstacle + wall)
        self.assertEqual(decision["state"], "avoid_left")
        self.assertLess(decision["free_m"]["right"], 0.05)
        self.assertEqual(decision["blockers"]["right"]["y_m"], -0.2)

    def test_walls_both_sides_give_no_open_side(self):
        walls = [(x / 100.0, y) for y in (-0.2, 0.2) for x in range(-30, 120, 3)]
        decision = self.decide(face(0.7, -0.18, 0.19, self.config) + walls)
        self.assertEqual(decision["state"], "slow")

    def test_obstacle_edges_alone_do_not_block_the_strip(self):
        clusters = [face(0.7, -0.18, 0.19, self.config)]
        for side in (1, -1):
            self.assertEqual(side_blocker(clusters, side, 0.7, self.config)[0], self.config["look_ahead_m"])


class ShowTests(unittest.TestCase):
    def test_prints_changes_and_periodic_lines_with_the_blocker(self):
        clear = {"left": None, "center": None, "right": None}
        free = {"left": 2.0, "center": 2.0, "right": 0.01}
        blocked = dict(clear, right={"ahead_m": 0.01, "y_m": -0.2, "from_nose_m": [-0.45, 0.72],
                                     "span_y_m": [-0.2, -0.2], "points": 40})
        records = [record(0, 10.0, "forward", blocked, free), record(1, 10.1, "forward", blocked, free),
                   record(2, 10.2, "stop", clear, free), record(3, 13.0, "stop", clear, free)]
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "decision_1.jsonl")
            with open(path, "w") as stream:
                stream.write("".join(json.dumps(item) + "\n" for item in records))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(show_decisions.main(["--log-dir", directory]), 0)
        text = out.getvalue()
        self.assertEqual(text.count("t="), 3)  # first, change to stop, 2 s later
        self.assertIn("phai: 0.01 m  CHAN cach mui 1 cm, 20 cm ben phai", text)
        self.assertIn("tu -45 den 72 cm so voi mui", text)


if __name__ == "__main__":
    unittest.main()
