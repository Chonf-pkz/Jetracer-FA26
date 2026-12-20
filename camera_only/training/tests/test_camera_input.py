import unittest

from src.camera_input import _csi_pipeline


class CsiPipelineTests(unittest.TestCase):
    def test_uses_aligned_packed_bgr_rows_on_nano(self):
        # The 4:3 sensor's nominal 1640x1232 crop otherwise rounds to 638 pixels.
        pipeline = _csi_pipeline(1640, 1232, 640, 480)
        self.assertIn("width=640,height=480,format=BGRx", pipeline)

    def test_preserves_output_limits_for_unaligned_requested_width(self):
        pipeline = _csi_pipeline(1640, 1232, 639, 480)
        self.assertIn("width=636,height=480,format=BGRx", pipeline)


if __name__ == "__main__":
    unittest.main()
