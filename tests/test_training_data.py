import csv
import json
import random
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np


class TrainingDataTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def session(self, name, rows):
        folder = self.root / name
        folder.mkdir()
        with (folder / "labels.csv").open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=["image_file", "steering_normalized", "throttle_normalized", "control_mode"])
            writer.writeheader()
            for index, (steering, throttle, mode) in enumerate(rows):
                cv2.imwrite(str(folder / (str(index) + ".png")), np.full((100, 200, 3), 128, np.uint8))
                writer.writerow(dict(image_file=str(index) + ".png", steering_normalized=steering, throttle_normalized=throttle, control_mode=mode))

    def test_manual_forward_filter_does_not_look_ahead_through_stop_or_reverse(self):
        from training.data import load_samples
        self.session("session_a", [(.1, .2, "MANUAL"), (.2, .05, "MANUAL"), (.9, 0, "MANUAL"), (-.7, -.2, "MANUAL"), (.4, .3, "MANUAL"), (.8, .3, "AUTO")])
        samples = load_samples(self.root, label_lookahead=1)
        self.assertEqual([s.steering for s in samples], [.2])
        self.assertEqual(samples[0].row_index, 0)

    def test_default_split_rejects_too_few_sessions(self):
        from training.data import make_split
        with self.assertRaisesRegex(ValueError, "three|3"):
            make_split(["a", "b"])

    def test_split_is_deterministic_disjoint_complete_and_rejects_unknown(self):
        from training.data import make_split, validate_split
        names = ["a", "b", "c", "d", "e", "f"]
        split = make_split(names, seed=7)
        self.assertEqual(split, make_split(names, seed=7))
        self.assertEqual(sorted(sum(split.values(), [])), names)
        validate_split(split, names)
        with self.assertRaises(ValueError):
            validate_split({"train": ["a", "b"], "validation": ["b"], "test": ["c"]}, names)

    def test_reviewed_masks_only_and_relative_path_resolution(self):
        from training.data import load_annotations
        csv_path = self.root / "annotations.csv"
        csv_path.write_text("image_path,mask_path,status\na.png,a-mask.png,proposed\nb.png,b-mask.png,reviewed\nc.png,c-mask.png,rejected\n")
        annotations = load_annotations(csv_path)
        self.assertEqual(annotations, {(self.root / "b.png").resolve(): (self.root / "b-mask.png").resolve()})

    def test_proposals_require_explicit_opt_in_and_keep_their_status(self):
        from training.data import load_annotations
        csv_path = self.root / "annotations.csv"
        original = "image_path,mask_path,status\na.png,a-mask.png,proposed\nb.png,b-mask.png,rejected\n"
        csv_path.write_text(original)
        with self.assertRaisesRegex(ValueError, "reviewed"):
            load_annotations(csv_path)
        admitted = load_annotations(csv_path, allow_proposed=True)
        self.assertEqual(list(admitted), [(self.root / "a.png").resolve()])
        self.assertEqual(admitted.statuses[(self.root / "a.png").resolve()], "proposed")
        self.assertEqual(csv_path.read_text(), original)

    def test_segmentation_requires_reviewed_labels_and_binary_same_size_mask(self):
        from training.data import FrameDataset, load_samples, preprocessing_for
        self.session("a", [(.1, .2, "MANUAL")])
        samples = load_samples(self.root)
        with self.assertRaisesRegex(ValueError, "reviewed"):
            FrameDataset(samples, preprocessing_for("lane_segmentation"), segmentation=True)
        mask_path = self.root / "mask.png"
        cv2.imwrite(str(mask_path), np.full((100, 200), 128, np.uint8))
        dataset = FrameDataset(samples, preprocessing_for("lane_segmentation"), segmentation=True, annotations={samples[0].image_path: mask_path})
        with self.assertRaisesRegex(ValueError, "binary"):
            dataset[0]
        cv2.imwrite(str(mask_path), np.zeros((100, 200), np.uint8))
        image, mask = dataset[0]
        self.assertEqual(tuple(image.shape), (3, 96, 256))
        self.assertEqual(tuple(mask.shape), (1, 96, 256))

    def test_flip_negates_steering_and_flips_segmentation_mask(self):
        from training.data import augment_sample
        image = np.zeros((3, 4, 3), np.uint8)
        image[:, 0] = 200
        augmented, steering = augment_sample(image, np.array([.4], np.float32), flip_probability=1., rng=random.Random(1))
        self.assertAlmostEqual(float(steering[0]), -.4)
        self.assertTrue((augmented[:, -1] > 0).all())
        mask = np.zeros((1, 3, 4), np.float32)
        mask[:, :, 0] = 1
        _, flipped_mask = augment_sample(image, mask, segmentation=True, flip_probability=1., rng=random.Random(1))
        np.testing.assert_array_equal(flipped_mask, mask[:, :, ::-1])

    def test_steering_bin_sampling_caps_rare_sample_weight(self):
        from training.data import Sample, balanced_sample_weights
        samples = [Sample("a", self.root / "x", 0., .2, i) for i in range(100)]
        samples.append(Sample("a", self.root / "x", .9, .2, 101))
        weights = balanced_sample_weights(samples, max_ratio=3.)
        self.assertGreater(weights[-1], weights[0])
        self.assertLessEqual(max(weights) / min(weights), 3.)

    def test_cache_keeps_compact_resized_pixels_and_avoids_later_image_reads(self):
        from training.data import FrameDataset, load_samples, preprocessing_for
        self.session("a", [(.1, .2, "MANUAL")])
        samples = load_samples(self.root)
        preprocessing = preprocessing_for("pilotnet")
        uncached_image, _ = FrameDataset(samples, preprocessing)[0]
        cached = FrameDataset(samples, preprocessing, cache_images=True)
        self.assertEqual(cached.cached_bytes, 66 * 200 * 3)
        samples[0].image_path.write_bytes(b"no longer decodable")
        cached_image, _ = cached[0]
        np.testing.assert_array_equal(cached_image.numpy(), uncached_image.numpy())
        with self.assertRaisesRegex(ValueError, "budget"):
            FrameDataset(samples, preprocessing, cache_images=True, cache_max_bytes=1)

    def test_mask_provenance_detects_png_change_without_csv_change(self):
        from training.data import AnnotationMap, Sample, mask_provenance
        image = self.root / "image.png"
        mask = self.root / "mask.png"
        mask.write_bytes(b"first mask PNG bytes")
        annotations = AnnotationMap()
        annotations[image] = mask
        annotations.statuses[image] = "proposed"
        samples = [Sample("a", image, 0., .2, 0)]
        before = mask_provenance(samples, annotations)
        mask.write_bytes(b"changed mask PNG bytes")
        after = mask_provenance(samples, annotations)
        self.assertNotEqual(before["sha256"], after["sha256"])
        self.assertEqual(before["records"][0]["status"], "proposed")


if __name__ == "__main__":
    unittest.main()
