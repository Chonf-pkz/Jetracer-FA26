import unittest

import numpy as np

from src.camera_signs import RoadDirection, _letterbox, decode_boxes


def detection(label, bbox=None):
    return {"class": label, "score": 0.9, "bbox": bbox or [10, 20, 30, 40]}


class CameraSignsTest(unittest.TestCase):
    def test_letterbox_inverse_and_class_specific_suppression(self):
        source = np.zeros((360, 640, 3), dtype=np.uint8)
        source[:, :, 2] = 255
        blob, transform = _letterbox(source, 640, 640)
        self.assertEqual(blob.shape, (1, 3, 640, 640))
        self.assertEqual(blob[0, 0, 320, 320], 1.0)
        self.assertEqual(blob[0, 2, 320, 320], 0.0)
        rows = np.array([
            [110, 200, 40, 20, 0.8, 0.01],
            [111, 200, 40, 20, 0.6, 0.01],
            [110, 200, 40, 20, 0.01, 0.7],
            [210, 200, 40, 20, 0.08, 0.03],
        ], dtype=np.float32)
        boxes = decode_boxes(rows.T[None], ["left", "right"], transform, source.shape)
        self.assertEqual([item["class"] for item in boxes], ["left", "right"])
        self.assertEqual(boxes[0]["bbox"], [90, 50, 130, 70])

    def test_requires_repeated_evidence_and_ages_it_out(self):
        road = RoadDirection()
        cue = detection("road_two_way")
        for at in (1.0, 1.2):
            road.observe([cue], at)
            self.assertEqual(road.status(at)["direction_ahead"], "unknown")
        road.observe([cue], 1.4)
        self.assertEqual(road.status(1.6)["direction_ahead"], "two_way")
        self.assertEqual(road.status(1.6)["road_direction"], "unknown")
        self.assertEqual(road.status(2.5)["direction_ahead"], "unknown")

    def test_interchange_or_conflict_clears_current_evidence(self):
        road = RoadDirection(scope="current", hits=2)
        one = detection("road_one_way")
        two = detection("road_two_way", [65, 65, 75, 75])
        road.observe([one], 0.2)
        road.observe([detection("road_one_way", [60, 70, 80, 90])], 0.3)
        self.assertEqual(road.status(0.3)["road_direction"], "unknown")
        road.observe([two], 0.4)
        road.observe([two], 0.6)
        self.assertEqual(road.status(0.6)["road_direction"], "two_way")
        road.observe([one, two], 0.8)
        self.assertEqual(road.status(0.8)["road_direction"], "unknown")
        for at in (1.0, 1.2, 1.4):
            road.observe([detection("no_entry"), detection("straight")], at)
        self.assertIsNone(road.status(1.4)["direction_evidence"])


if __name__ == "__main__":
    unittest.main()
