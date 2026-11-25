import csv
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np


class SteeringCalibrationTests(unittest.TestCase):
    def test_fit_recovers_full_lock_and_center_offset(self):
        from runtime.steering_calibration import fit_steering_calibration
        points = [(-1, -26.0), (-0.5, -12.0), (0, 1.0), (0.5, 14.0), (1, 27.0)]
        result = fit_steering_calibration(points)
        self.assertAlmostEqual(result["max_deg"], 26.4, places=2)
        self.assertAlmostEqual(result["center_offset_deg"], 0.8, places=2)
        self.assertLess(result["rmse_deg"], 1.0)

    def test_rejects_one_sided_few_or_implausible_points(self):
        from runtime.steering_calibration import fit_steering_calibration
        with self.assertRaises(ValueError):
            fit_steering_calibration([(0.5, 10), (1, 20)])
        with self.assertRaises(ValueError):
            fit_steering_calibration([(0.2, 5), (0.5, 12), (1, 25)])
        with self.assertRaises(ValueError):
            fit_steering_calibration([(-1, -200), (0, 0), (1, 200)])
        with self.assertRaises(ValueError):
            fit_steering_calibration([(-2, -20), (0, 0), (1, 20)])

    def test_save_load_and_fallback(self):
        from runtime.steering_calibration import (fit_steering_calibration, load_max_deg,
                                                  save_calibration, angle_error_degrees)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "calibration" / "steering.json"
            self.assertEqual(load_max_deg(path), 30.0)
            save_calibration(path, fit_steering_calibration([(-1, -20), (0, 0), (1, 20)]))
            self.assertAlmostEqual(load_max_deg(path), 20.0)
            path.write_text("{broken")
            self.assertEqual(load_max_deg(path, default=25.0), 25.0)
        converted = angle_error_degrees(dict(mae=0.1, bias=-0.05, rmse=None), 20.0)
        self.assertAlmostEqual(converted["mae_deg"], 2.0)
        self.assertAlmostEqual(converted["bias_deg"], -1.0)
        self.assertIsNone(converted["rmse_deg"])


class FlagFilterTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def session(self, name, rows, flags=None):
        """rows: (elapsed, lap_index, flag); one row per second."""
        folder = self.root / name
        folder.mkdir()
        fields = ["image_file", "steering_normalized", "throttle_normalized", "control_mode",
                  "elapsed_seconds", "flag", "lap_index"]
        with (folder / "labels.csv").open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for index, (elapsed, lap, flag) in enumerate(rows):
                cv2.imwrite(str(folder / (str(index) + ".png")), np.full((20, 20, 3), 128, np.uint8))
                writer.writerow(dict(image_file=str(index) + ".png", steering_normalized=0.1,
                                     throttle_normalized=0.3, control_mode="MANUAL",
                                     elapsed_seconds=elapsed, flag=flag, lap_index=lap))
        if flags is not None:
            with (folder / "flags.csv").open("w", newline="") as handle:
                writer = csv.DictWriter(handle, fieldnames=["sample_index", "elapsed_seconds", "kind", "lap_index"])
                writer.writeheader()
                for elapsed, kind, lap in flags:
                    writer.writerow(dict(sample_index=0, elapsed_seconds=elapsed, kind=kind, lap_index=lap))

    def rows(self):
        return [(t, 0 if t < 6 else 1, "") for t in range(10)]

    def test_no_flags_keeps_everything(self):
        from training.data import load_samples
        self.session("s", self.rows())
        self.assertEqual(len(load_samples(self.root)), 10)

    def test_window_around_contact_is_excluded_but_laps_are_not(self):
        from training.data import load_samples
        self.session("s", self.rows(), flags=[(4.0, "line_contact", 0), (6.0, "lap", 1)])
        kept = sorted(sample.row_index for sample in load_samples(self.root, flag_before=2.0, flag_after=1.0))
        self.assertEqual(kept, [0, 1, 6, 7, 8, 9])

    def test_flag_column_and_clean_laps_only(self):
        from training.data import load_samples, flag_report
        rows = self.rows()
        rows[8] = (8, 1, "bad")
        self.session("s", rows, flags=[(1.0, "line_contact", 0), (6.0, "lap", 1)])
        kept = sorted(s.row_index for s in load_samples(self.root, flag_before=0, flag_after=0))
        self.assertEqual(kept, [0, 2, 3, 4, 5, 6, 7, 9])
        clean = sorted(s.row_index for s in load_samples(self.root, flag_before=0, flag_after=0,
                                                         clean_laps_only=True))
        self.assertEqual(clean, [6, 7, 9])
        report = flag_report(self.root)["s"]
        self.assertEqual((report["flags"], report["laps"], report["dirty_laps"], report["clean_laps"]),
                         (1, 2, 1, 1))

    def test_negative_margin_rejected(self):
        from training.data import load_samples
        self.session("s", self.rows())
        with self.assertRaises(ValueError):
            load_samples(self.root, flag_before=-1)


if __name__ == "__main__":
    unittest.main()
