"""Export parity checks use the quantities consumed by the runtime."""
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch


class ExportValidationTests(unittest.TestCase):
    def test_saturated_segmentation_logits_compare_probabilities(self):
        from training.export import validate_output_agreement
        expected = np.array([[[[-23.215189, 23.215189]]]], dtype=np.float32)
        actual = np.array([[[[-23.23689, 23.23689]]]], dtype=np.float32)
        result = validate_output_agreement(actual, expected, expected.shape, segmentation=True)
        self.assertGreater(result["max_absolute_error"], .02)
        self.assertLess(result["max_probability_error"], 2e-5)
        self.assertEqual(result["threshold_mismatch_count"], 0)

    def test_segmentation_rejects_threshold_flip_with_close_probabilities(self):
        from training.export import validate_output_agreement
        expected = np.full((1, 1, 2, 3), -1e-6, dtype=np.float32)
        actual = -expected
        with self.assertRaisesRegex(AssertionError, "mask threshold"):
            validate_output_agreement(actual, expected, expected.shape, segmentation=True)

    def test_segmentation_rejects_changed_probabilities_with_same_mask(self):
        from training.export import validate_output_agreement
        expected = np.ones((1, 1, 2, 3), dtype=np.float32)
        with self.assertRaises(AssertionError):
            validate_output_agreement(expected * 2, expected, expected.shape, segmentation=True)

    def test_steering_keeps_raw_output_tolerance(self):
        from training.export import validate_output_agreement
        expected = np.array([[.2]], dtype=np.float32)
        with self.assertRaises(AssertionError):
            validate_output_agreement(expected + .001, expected, expected.shape)

    def test_rejects_nonfinite_values_before_sigmoid(self):
        from training.export import validate_output_agreement
        valid = np.zeros((1, 1, 2, 3), dtype=np.float32)
        for value in (np.nan, np.inf, -np.inf):
            invalid = np.full_like(valid, value)
            for actual, expected in ((invalid, valid), (valid, invalid), (invalid, invalid)):
                with self.subTest(value=value), self.assertRaisesRegex(ValueError, "finite"):
                    validate_output_agreement(actual, expected, valid.shape, segmentation=True)

    def test_rejects_broadcasting_and_matching_wrong_shapes(self):
        from training.export import validate_output_agreement
        valid = np.zeros((1, 1, 2, 3), dtype=np.float32)
        wrong = np.zeros((1, 1, 1, 3), dtype=np.float32)
        for actual, expected in ((wrong, valid), (valid, wrong), (wrong, wrong)):
            with self.assertRaisesRegex(ValueError, "shape"):
                validate_output_agreement(actual, expected, valid.shape, segmentation=True)

    def test_export_accepts_saturated_conv_bn_roundoff(self):
        from training.export import export_model

        class SensitiveSegmentation(torch.nn.Module):
            def __init__(self):
                super().__init__()
                self.conv = torch.nn.Conv2d(3, 1, 1)
                self.bn = torch.nn.BatchNorm2d(1, eps=.001)
                with torch.no_grad():
                    self.conv.weight.fill_(1.234567)
                    self.conv.bias.fill_(1000000)
                    self.bn.running_mean.fill_(1000000)
                    self.bn.running_var.fill_(.002)
                    self.bn.weight.fill_(1.1234567)
                    self.bn.bias.fill_(-23)

            def forward(self, value):
                # Flat activations isolate cancellation in frozen Conv/BN.
                return self.bn(self.conv(value * 0))

        original_threads = torch.get_num_threads()
        torch.set_num_threads(2)
        try:
            with tempfile.TemporaryDirectory() as folder:
                manifest = export_model(SensitiveSegmentation(), "lane_segmentation", Path(folder))
                validation = manifest["export_validation"]
                self.assertEqual(validation["validation_domain"], "segmentation_probabilities")
                self.assertLess(validation["max_probability_error"], 2e-5)
                self.assertEqual(validation["threshold_mismatch_count"], 0)
        finally:
            torch.set_num_threads(original_threads)


if __name__ == "__main__":
    unittest.main()
