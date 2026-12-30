"""The light may only stop or slow the LiDAR driver. Fakes only, no car."""
import importlib.util
import math
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

try:
    import numpy as np
except ImportError:
    np = None

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
import lidar_drive  # noqa: E402
from runtime.jet5_decide import DecidePilot, make_gate  # noqa: E402

OPEN = [2.5] * lidar_drive.BINS


class FakeGate(object):
    state, reason, color, hold, slow, commit_until = "idle", "no_light", "", False, False, 0.0

    def update(self, frame, stamp):
        pass


class DecideTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        config = lidar_drive.load_config(str(ROOT / "configs" / "smartcity_gap.json"))
        self.gate = FakeGate()
        self.pilot = DecidePilot(lidar_drive.Pilot(config, 0.5, clock=lambda: self.now), self.gate, lambda: self.now)

    def step(self, ranges=OPEN, frame=True):
        self.now += 0.125
        if frame:
            self.pilot.see(None, self.now)
        return self.pilot.decide(ranges)

    def test_red_stops_and_is_not_taken_for_being_stuck(self):
        self.assertGreater(self.step()[1], 0)
        self.gate.hold = True
        wall = [0.3] * lidar_drive.BINS
        for _ in range(80):
            decision, linear, angular = self.step(wall)
            self.assertEqual((decision["reason"], linear, angular), ("red_light", 0.0, 0.0))
        self.assertIn("lidar_reason", decision)
        self.gate.hold = False
        self.assertGreater(self.step()[1], 0)

    def test_stands_still_without_pictures(self):
        self.assertEqual(self.step(frame=False)[0]["reason"], "camera_lost")
        self.assertGreater(self.step()[1], 0)
        for _ in range(5):
            decision, linear, _ = self.step(frame=False)
        self.assertEqual((decision["reason"], linear), ("camera_lost", 0.0))

    def test_slow_keeps_the_wheel_angle(self):
        self.pilot.pilot = types.SimpleNamespace(decide=lambda ranges, driving: ({"state": "forward"}, 0.5, 0.4))
        self.gate.slow = True
        _, linear, angular = self.step()
        self.assertAlmostEqual(linear, 0.15)
        self.assertAlmostEqual(angular / linear, 0.4 / 0.5)

    def test_the_next_light_counts_again_after_one_junction(self):
        self.gate.state, self.gate.commit_until = "committed", math.inf
        for _ in range(60):
            self.step()
            if self.gate.commit_until < math.inf:
                break
        self.assertLess(self.gate.commit_until, math.inf)
        self.assertGreaterEqual(self.pilot.committed_m, 1.0)

    def test_backing_out_of_a_junction_makes_the_light_count_again(self):
        self.gate.state, self.gate.commit_until = "committed", math.inf
        self.pilot.pilot = types.SimpleNamespace(decide=lambda ranges, driving: ({"state": "reverse"}, -0.25, 0.0))
        for _ in range(4):
            self.step()
        self.assertEqual(self.gate.commit_until, math.inf)
        for _ in range(4):
            self.step()
        self.assertLess(self.gate.commit_until, math.inf)

    def test_the_log_names_the_picture(self):
        self.pilot.see(None, 0.0, 1234.5)
        for decision in (self.pilot.decide(OPEN)[0], self.pilot.lost()[0]):
            self.assertEqual((decision["camera_wall_s"], decision["light_hold"]), (1234.5, False))


@unittest.skipUnless(importlib.util.find_spec("cv2"), "needs OpenCV")
class LightReaderTests(unittest.TestCase):
    """Positions and sizes as measured on the recordings of 24/12."""

    def setUp(self):
        from runtime import jet5_light_v11 as light
        self.light, self.now, self.gate = light, 0.0, make_gate()

    def show(self, lamps, crosswalk, pictures):
        frame = np.zeros((360, 640, 3), np.uint8)
        zebra = None if crosswalk is None else self.light.Zebra(230.0, crosswalk, 100.0)
        with mock.patch.object(self.light, "read_lamps", return_value=[self.light.Lamp(*v) for v in lamps]), \
                mock.patch.object(self.light, "read_zebra", return_value=(zebra, None)):
            for _ in range(pictures):
                self.now += 0.05
                self.gate.update(frame, self.now)

    def test_red_then_green(self):
        self.show([("red", 476, 76, 20, 24)], 0.36, 4)
        self.assertTrue(self.gate.hold)
        self.show([], 0.36, 100)
        self.assertTrue(self.gate.hold)
        self.show([("green", 483, 73, 22, 26)], 0.36, 6)
        self.assertFalse(self.gate.hold)

    def test_red_bag_on_a_table_does_not_hold(self):
        self.show([("red", 576, 90, 34, 36)], 0.36, 40)
        self.assertFalse(self.gate.hold)

    def test_one_glint_is_no_crosswalk(self):
        self.show([("red", 492, 14, 28, 28)], None, 10)
        self.show([("red", 492, 14, 28, 28)], 0.65, 1)
        self.show([("red", 492, 14, 28, 28)], None, 10)
        self.assertFalse(self.gate.hold)

    def test_large_lamp_met_while_turning_in(self):
        self.show([("red", 598, 39, 32, 34)], None, 4)
        self.assertTrue(self.gate.hold)


if __name__ == "__main__":
    unittest.main()
