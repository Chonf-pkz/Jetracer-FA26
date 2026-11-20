"""Human review is a required boundary between mask proposals and training."""

import csv
import importlib.util
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np


MODULE_PATH = Path(__file__).resolve().parents[1] / "training" / "annotations.py"


class AnnotationWorkflowTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(MODULE_PATH.is_file(), "Annotation workflow is not implemented")
        spec = importlib.util.spec_from_file_location("annotations_under_test", str(MODULE_PATH))
        self.annotations = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.annotations)
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.dataset = self.root / "dataset" / "session" / "images"
        self.dataset.mkdir(parents=True)
        self.images = []
        for index in range(4):
            image = np.full((100, 160, 3), 35, dtype=np.uint8)
            image[:20, 5:15] = 255
            cv2.line(image, (25, 99), (65, 33), (255, 255, 255), 5)
            cv2.line(image, (135, 99), (95, 33), (255, 255, 255), 5)
            path = self.dataset / "frame_{:03d}.png".format(index)
            self.assertTrue(cv2.imwrite(str(path), image))
            self.images.append(path)
        self.output = self.root / "proposals"

    def _propose(self, **kwargs):
        return self.annotations.propose(self.dataset.parents[1], self.output, **kwargs)

    def _read(self, manifest):
        with Path(manifest).open(newline="", encoding="utf-8") as handle:
            reader = csv.DictReader(handle)
            self.assertEqual(reader.fieldnames, ["image_path", "mask_path", "status"])
            return list(reader)

    def _resolve(self, manifest, value):
        path = Path(value)
        return path if path.is_absolute() else Path(manifest).parent / path

    def test_proposals_are_never_automatically_reviewed(self):
        manifest = self._propose(stride=2, max_samples=2)
        rows = self._read(manifest)
        self.assertEqual(len(rows), 2)
        self.assertEqual([row["status"] for row in rows], ["proposed", "proposed"])
        self.assertEqual(self.annotations.summarize(manifest), {
            "total": 2, "proposed": 2, "reviewed": 0, "rejected": 0,
        })

    def test_manifest_paths_resolve_from_csv_parent(self):
        manifest = self._propose(max_samples=1)
        row = self._read(manifest)[0]
        for field in ("image_path", "mask_path"):
            self.assertTrue(self._resolve(manifest, row[field]).is_file())
        self.assertEqual(self._resolve(manifest, row["image_path"]).resolve(), self.images[0])
        self.assertFalse(Path(row["mask_path"]).is_absolute())
        gallery = (self.output / "gallery.html").read_text(encoding="utf-8")
        self.assertIn("proposed", gallery)
        self.assertIn("not reviewed ground truth", gallery)
        self.assertIn("explicit weak-supervision", gallery)

    def test_masks_keep_raw_shape_binary_values_and_remove_room(self):
        manifest = self._propose(max_samples=1)
        row = self._read(manifest)[0]
        mask = cv2.imread(str(self._resolve(manifest, row["mask_path"])), cv2.IMREAD_GRAYSCALE)
        self.assertEqual(mask.shape, (100, 160))
        self.assertEqual(set(np.unique(mask)), {0, 255})
        self.assertFalse(mask[:32].any())
        self.assertTrue(mask[40:].any())

    def test_explicit_review_changes_only_the_selected_row(self):
        manifest = self._propose(max_samples=3)
        before = self._read(manifest)
        self.annotations.mark(manifest, index=1, status="reviewed")
        after = self._read(manifest)
        self.assertEqual(after[0], before[0])
        self.assertEqual(after[2], before[2])
        self.assertEqual(after[1]["status"], "reviewed")
        self.assertEqual(self.annotations.summarize(manifest)["reviewed"], 1)

    def test_replacement_mask_is_relative_to_manifest_and_validated(self):
        manifest = self._propose(max_samples=1)
        replacement = self.output / "corrected.png"
        mask = np.zeros((100, 160), dtype=np.uint8)
        mask[32:, 10:15] = 255
        self.assertTrue(cv2.imwrite(str(replacement), mask))
        self.annotations.mark(manifest, index=0, status="reviewed", mask="corrected.png")
        row = self._read(manifest)[0]
        self.assertEqual(row["mask_path"], "corrected.png")
        self.assertEqual(row["status"], "reviewed")
        self.assertTrue(cv2.imwrite(str(replacement), np.zeros((50, 80), dtype=np.uint8)))
        with self.assertRaisesRegex(ValueError, "shape|resolution"):
            self.annotations.mark(manifest, index=0, status="reviewed", mask="corrected.png")

    def test_proposing_again_does_not_overwrite_existing_output(self):
        manifest = self._propose(max_samples=1)
        original = Path(manifest).read_bytes()
        with self.assertRaises(FileExistsError):
            self._propose(max_samples=2)
        self.assertEqual(Path(manifest).read_bytes(), original)

    def test_non_binary_mask_cannot_be_marked_reviewed(self):
        manifest = self._propose(max_samples=1)
        replacement = self.output / "invalid.png"
        self.assertTrue(cv2.imwrite(str(replacement), np.full((100, 160), 100, dtype=np.uint8)))
        with self.assertRaisesRegex(ValueError, "binary"):
            self.annotations.mark(manifest, index=0, status="reviewed", mask="invalid.png")
        self.assertEqual(self._read(manifest)[0]["status"], "proposed")


if __name__ == "__main__":
    unittest.main()
