"""Tests for the arithmetic in tools/bag_speed.py. Simulated numbers only; the bag reader is not tested here."""
import contextlib
import io
import unittest

from tools import bag_speed


class SpeedTests(unittest.TestCase):
    def test_straight_run_with_a_pause(self):
        samples = [(0.0, 0.0, 0.0, 0.2), (1.0, 0.2, 0.0, 0.2), (2.0, 0.4, 0.0, 0.0), (3.0, 0.4, 0.0, 0.0)]
        result = bag_speed.odom_stats(samples)
        self.assertEqual((result["path_m"], result["net_m"], result["moving_s"]), (0.4, 0.4, 2.0))
        self.assertEqual(result["mean_speed_while_moving_mps"], 0.2)

    def test_path_counts_a_curve_longer_than_the_net_distance(self):
        samples = [(0.0, 0.0, 0.0, 0.2), (1.0, 0.2, 0.0, 0.2), (2.0, 0.2, 0.2, 0.2), (3.0, 0.0, 0.2, 0.2)]
        result = bag_speed.odom_stats(samples)
        self.assertEqual((result["path_m"], result["net_m"]), (0.6, 0.2))

    def test_standing_still_has_no_speed_and_gaps_are_not_counted(self):
        result = bag_speed.odom_stats([(0.0, 0.0, 0.0, 0.0), (50.0, 0.0, 0.0, 0.0)])
        self.assertIsNone(result["mean_speed_while_moving_mps"])
        moving = bag_speed.odom_stats([(0.0, 0.0, 0.0, 0.2), (50.0, 1.0, 0.0, 0.0)])
        self.assertEqual(moving["moving_s"], 1.0)

    def test_commanded_speed_is_time_weighted(self):
        result = bag_speed.cmd_stats([(0.0, 0.15), (1.0, 0.0), (2.0, 0.15), (3.0, 0.0)])
        self.assertEqual((result["commanded_s"], result["mean_commanded_mps"]), (2.0, 0.15))

    def test_too_few_messages_are_refused(self):
        with self.assertRaises(ValueError):
            bag_speed.odom_stats([(0.0, 0.0, 0.0, 0.0)])

    def test_missing_bag_is_refused(self):
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(bag_speed.main(["no-such.bag"]), 1)


if __name__ == "__main__":
    unittest.main()
