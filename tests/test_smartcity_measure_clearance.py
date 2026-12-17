import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import measure_clearance  # noqa: E402

INC = math.radians(1.0)


def scan(hits):
    ranges = [float("inf")] * 360
    for deg, dist in hits.items():
        ranges[int(round(deg + 180))] = dist
    return (-math.pi, INC, ranges, 0.15, 12.0)


class ConeTests(unittest.TestCase):
    def test_ahead_with_a_rotated_lidar(self):
        # lidar_yaw_deg 180: straight ahead of the car is laser angle -180 / +180
        s = scan({-180: 0.31, 0: 0.9, 90: 0.5})
        self.assertAlmostEqual(measure_clearance.cone_min(*s, centre_deg=0.0 - 180.0, half_deg=6), 0.31)
        self.assertAlmostEqual(measure_clearance.cone_min(*s, centre_deg=180.0 - 180.0, half_deg=6), 0.9)

    def test_nothing_and_too_close(self):
        self.assertIsNone(measure_clearance.cone_min(*scan({0: 0.10}), centre_deg=0.0, half_deg=6))
        self.assertIsNone(measure_clearance.cone_min(*scan({}), centre_deg=0.0, half_deg=6))

    def test_wraps_around_180(self):
        s = scan({179: 0.4})
        self.assertAlmostEqual(measure_clearance.cone_min(*s, centre_deg=-180.0, half_deg=6), 0.4)


if __name__ == "__main__":
    unittest.main()
