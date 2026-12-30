"""S-bends through narrow gaps, checked against hand-made points. No car, no simulator."""
import sys
import unittest
from unittest import mock
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
try:
    import numpy as np
    from runtime import narrow_gap as ng
except ImportError:
    np = None


def line(x0, y0, x1, y1, step=0.02):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / step) + 1
    return list(zip(np.linspace(x0, x1, n), np.linspace(y0, y1, n)))


def road(gap, box_x=0.8):
    """0.40 m road, car in the middle, a 10 cm long box on the left that leaves ``gap`` on the right."""
    side = -0.2 + gap
    return (line(-1, 0.2, 2.5, 0.2) + line(-1, -0.2, 2.5, -0.2) + line(box_x, side, box_x, 0.2)
            + line(box_x, side, box_x + 0.1, side))


@unittest.skipIf(np is None, "needs numpy")
class BendTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bends = ng.Bends()

    def test_goes_round_a_box_on_either_side(self):
        points = road(0.28)
        curvature, clear = self.bends.best(points)
        self.assertLess(curvature, 0)  # box on the left: to the right
        self.assertGreaterEqual(clear, ng.MIN_CLEAR_M)
        self.assertGreater(self.bends.best([(x, -y) for x, y in points])[0], 0)

    def test_refuses_what_the_car_does_not_fit_through(self):
        self.assertIsNone(self.bends.best(road(0.21)))
        self.assertIsNone(self.bends.best(road(0.21), short=True))
        self.assertIsNone(self.bends.best(line(0.7, -0.2, 0.7, 0.2) + road(0.40)))

    def test_too_late_to_get_round(self):
        self.assertIsNone(self.bends.best(road(0.28, box_x=0.2)))

    def test_the_table_agrees_with_the_exact_distance(self):
        points = np.array(road(0.28))
        near = points[(points[:, 0] > ng.X_M[0]) & (points[:, 0] < ng.X_M[1])]
        ix = ((near[:, 0] - ng.X_M[0]) / ng.CELL_M).astype(int)
        iy = ((near[:, 1] - ng.Y_M[0]) / ng.CELL_M).astype(int)
        for i in range(0, len(self.bends.paths), 37):
            rough = self.bends.far[i, ix * self.bends.ny + iy]
            exact = ng.clearance(self.bends.paths[i], near[:, 0], near[:, 1])
            self.assertLess(abs(rough - exact).max(), 0.02)


class FollowerTests(unittest.TestCase):
    def test_leaves_the_base_alone_while_it_drives(self):
        if np is None:
            self.skipTest("needs numpy")

        class Base(object):
            config = {}

            def decide(self, *args):
                return {"reason": "center_both", "linear": 0.3, "angular": 0.1}
        follower = ng.NarrowGap(Base(), bends=object())
        self.assertEqual(follower.decide()["reason"], "center_both")

    def test_only_drives_fast_with_room_on_both_sides(self):
        if np is None:
            self.skipTest("needs numpy")

        class Base(object):
            config = {"cruise_speed": 0.3}

            def decide(self, *args):
                return {"reason": "arc_straight", "linear": 0.2, "angular": 0.0}

        class Fixed(object):
            def best(self, points, side, least, short=False):
                return 0.0, self.clear
        bends = Fixed()
        speeds = []
        with mock.patch.object(ng, "scan_points", return_value=([], 1.0)):
            for bends.clear in (0.03, 0.06, 0.08):
                speeds.append(ng.NarrowGap(Base(), bends).decide(0, 0, [], 0, 0)["linear"])
        self.assertEqual(speeds, [0.15, 0.22, 0.3])  # 0.3 m/s with 5 cm to spare hit a corner in the simulator


if __name__ == "__main__":
    unittest.main()
