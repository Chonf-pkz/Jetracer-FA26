import csv
import json
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import torch


class PositiveMask(torch.nn.Module):
    def forward(self, value):
        return value[:, :1] * 0 + 5


class EvaluationTests(unittest.TestCase):
    def test_steering_metrics_have_zero_baseline(self):
        from training.evaluate import steering_metrics
        metrics = steering_metrics([-.5, 0, .5], [-.4, .1, .4])
        self.assertAlmostEqual(metrics["mae"], .1)
        self.assertAlmostEqual(metrics["rmse"], .1)
        self.assertAlmostEqual(metrics["zero_baseline_mae"], 1 / 3)
        self.assertEqual(metrics["count"], 3)

    def test_invalid_predictions_are_not_silently_scored(self):
        from training.evaluate import steering_metrics
        with self.assertRaises(ValueError):
            steering_metrics([.1], [float("nan")])

    def test_segmentation_scores_reviewed_masks_even_when_geometry_fails(self):
        from training.evaluate import evaluate
        from training.export import export_model
        from training.data import sha256_file
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for name in ("train", "validation", "test"):
                (root / name).mkdir()
                cv2.imwrite(str(root / name / "image.png"), np.full((100, 200, 3), 128, np.uint8))
                (root / name / "labels.csv").write_text("image_file,steering_normalized,throttle_normalized,control_mode\nimage.png,0,.2,MANUAL\n")
            split_file = root / "split.json"
            split_file.write_text(json.dumps({name: [name] for name in ("train", "validation", "test")}))
            reviewed_mask = np.zeros((100, 200), np.uint8)
            reviewed_mask[:, [50, 150]] = 255
            cv2.imwrite(str(root / "mask.png"), reviewed_mask)
            annotations = root / "annotations.csv"
            annotations.write_text("image_path,mask_path,status\ntest/image.png,mask.png,reviewed\nvalidation/image.png,mask.png,proposed\n")
            export_model(PositiveMask(), "lane_segmentation", root / "model",
                         training={"split_sha256": sha256_file(split_file)})
            report = evaluate(root / "model", root, split_file, root / "report", annotations)
            self.assertEqual(report["prediction_coverage"], 0)
            self.assertEqual(report["failures"], {"no_lane": 1})
            self.assertEqual(report["steering"]["count"], 0)
            self.assertEqual(report["segmentation"]["reviewed_mask_count"], 1)
            self.assertEqual(len(report["segmentation"]["reviewed_mask_provenance"]["sha256"]), 64)
            self.assertGreater(report["segmentation"]["foreground_iou"], 0)
            validation = evaluate(root / "model", root, split_file, root / "validation-report", annotations, partition="validation")
            self.assertIsNone(validation["segmentation"]["foreground_iou"])
            self.assertEqual(validation["segmentation"]["reviewed_mask_count"], 0)
            annotations.write_text("image_path,mask_path,status\ntest/image.png,mask.png,proposed\n")
            weak_report = evaluate(root / "model", root, split_file, root / "weak-report", annotations)
            self.assertIsNone(weak_report["segmentation"]["foreground_iou"])
            self.assertEqual(weak_report["eligible_frames"], 1)
            self.assertEqual(weak_report["prediction_coverage"], 0)

    def test_evaluation_requires_direct_exported_model_directory(self):
        from training.evaluate import evaluate
        from training.export import export_model
        with tempfile.TemporaryDirectory() as temporary:
            export_model(PositiveMask(), "lane_segmentation", Path(temporary) / "nested")
            with self.assertRaisesRegex(ValueError, "manifest.json|direct"):
                evaluate(temporary, temporary, "unused-split.json", temporary)


if __name__ == "__main__":
    unittest.main()
