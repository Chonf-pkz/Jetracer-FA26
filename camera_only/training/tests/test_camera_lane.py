import json
import unittest

import cv2
import numpy as np

from src.camera_lane import LaneDetector


class LaneDetectorTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.full((480, 640, 3), 32, dtype=np.uint8)

    def test_detects_observed_pair_and_positive_center_offset(self):
        cv2.line(self.frame, (300, 242), (167, 468), (245, 245, 245), 9)
        cv2.line(self.frame, (410, 242), (585, 468), (245, 245, 245), 9)
        # A wide perpendicular marking intersects the two lane boundaries.
        cv2.line(self.frame, (195, 389), (548, 389), (255, 255, 255), 10)

        result = LaneDetector().detect(self.frame)

        self.assertEqual(result["status"], "pair")
        self.assertEqual(result["left"]["marking"], "white")
        self.assertGreater(result["center_error"], 0.05)
        self.assertLess(result["center_error"], 0.10)
        self.assertLess(result["left"]["x_at_reference"], result["right"]["x_at_reference"])
        self.assertGreater(result["confidence"], 0.5)
        self.assertNotIn("direction", result)
        self.assertEqual(json.loads(json.dumps(result, allow_nan=False)), result)

    def test_single_boundary_does_not_invent_a_center(self):
        cv2.line(self.frame, (282, 230), (143, 466), (255, 255, 255), 9)

        result = LaneDetector().detect(self.frame)

        self.assertEqual(result["status"], "single")
        self.assertIsNotNone(result["left"])
        self.assertIsNone(result["right"])
        self.assertIsNone(result["center_error"])

    def test_observes_a_dashed_boundary_next_to_a_curve(self):
        for y0, y1 in ((235, 270), (290, 325), (345, 382), (402, 443), (460, 470)):
            x0 = int(294 - (y0 - 235) * 0.5)
            x1 = int(294 - (y1 - 235) * 0.5)
            cv2.line(self.frame, (x0, y0), (x1, y1), (255, 255, 255), 9)
        curve = np.array(((350, 234), (371, 275), (401, 315), (440, 355),
                          (487, 399), (537, 469)), dtype=np.int32)
        cv2.polylines(self.frame, [curve], False, (255, 255, 255), 9)

        result = LaneDetector().detect(self.frame)

        self.assertEqual(result["status"], "pair")
        self.assertAlmostEqual(result["center_error"], 0.045, delta=0.015)

    def test_horizontal_marking_and_wall_above_roi_are_ignored(self):
        cv2.rectangle(self.frame, (0, 60), (639, 188), (255, 255, 255), -1)
        cv2.line(self.frame, (136, 409), (505, 409), (255, 255, 255), 15)

        result = LaneDetector().detect(self.frame)

        self.assertEqual(result["status"], "unknown")
        self.assertIsNone(result["left"])
        self.assertIsNone(result["right"])
        self.assertIsNone(result["center_error"])

    def test_uses_configured_marking_range_and_roi(self):
        cv2.line(self.frame, (326, 286), (550, 469), (0, 255, 255), 9)
        profile = {
            "roi": ((0.1, 0.55), (0.9, 0.55), (0.99, 0.98), (0.01, 0.98)),
            "marking_hsv": {"yellow": (((20, 130, 100), (36, 255, 255)),)},
        }

        self.assertEqual(LaneDetector().detect(self.frame)["status"], "unknown")
        result = LaneDetector(profile).detect(self.frame)

        self.assertEqual(result["status"], "single")
        self.assertEqual(result["right"]["marking"], "yellow")

    def test_does_not_report_center_for_unrealistic_pair_width(self):
        cv2.line(self.frame, (284, 233), (229, 469), (255, 255, 255), 9)
        cv2.line(self.frame, (355, 233), (410, 469), (255, 255, 255), 9)

        result = LaneDetector({"min_lane_width": 0.40}).detect(self.frame)

        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "inconsistent_pair")
        self.assertIsNone(result["center_error"])


class RoadSurfaceTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.full((480, 640, 3), 205, dtype=np.uint8)
        self.profile = {"surface_hsv": [[[0, 0, 0], [179, 75, 100]]]}

    def _draw_surface(self):
        shape = np.array([[289, 208], [367, 208], [534, 479], [166, 479]], np.int32)
        cv2.fillConvexPoly(self.frame, shape, (48, 48, 48))

    def test_finds_road_edges_from_a_solid_surface_without_paint(self):
        self._draw_surface()
        result = LaneDetector(self.profile).detect(self.frame)
        self.assertEqual(result["geometry"], "road_surface")
        self.assertEqual(result["status"], "pair")
        self.assertEqual(result["left"]["marking"], "road_edge")
        self.assertAlmostEqual(result["center_error"], 0.04, delta=0.02)

    def test_binary_ego_lane_mask_reuses_corridor_geometry(self):
        self._draw_surface()
        result = LaneDetector().detect_mask(self.frame[:, :, 0] < 100)
        self.assertEqual(result["geometry"], "ego_lane_mask")
        self.assertEqual(result["status"], "pair")
        self.assertEqual(result["left"]["marking"], "lane_edge")

    def test_uniform_image_does_not_use_roi_as_road_edges(self):
        self.frame[:] = 48
        result = LaneDetector(self.profile).detect(self.frame)
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "road_edges_not_visible")
        self.assertIsNone(result["center_error"])

    def test_off_surface_reference_does_not_select_a_distant_patch(self):
        cv2.rectangle(self.frame, (50, 225), (175, 479), (48, 48, 48), -1)
        result = LaneDetector(self.profile).detect(self.frame)
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "no_surface_at_reference")

    def test_connected_fork_reports_ambiguous_surface(self):
        self._draw_surface()
        cv2.rectangle(self.frame, (303, 208), (348, 349), (205, 205, 205), -1)
        result = LaneDetector(self.profile).detect(self.frame)
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "ambiguous_surface")
        self.assertIsNone(result["center_error"])


if __name__ == "__main__":
    unittest.main()
