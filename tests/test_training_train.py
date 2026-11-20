import csv
import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import torch


class TrainingLoopTests(unittest.TestCase):
    def test_segmentation_proposals_are_opt_in_and_checkpoint_says_weak(self):
        from training.train import main
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            annotation_rows = ["image_path,mask_path,status"]
            for name in ("train", "validation", "test"):
                (root / name).mkdir()
                if name == "test":
                    (root / name / "labels.csv").write_text("HELD OUT LABELS\n")
                    continue
                image = root / name / "image.png"
                mask = root / name / "mask.png"
                cv2.imwrite(str(image), np.full((100, 200, 3), 128, np.uint8))
                binary = np.zeros((100, 200), np.uint8)
                binary[:, [50, 150]] = 255
                cv2.imwrite(str(mask), binary)
                (root / name / "labels.csv").write_text("image_file,steering_normalized,throttle_normalized,control_mode\nimage.png,0,.2,MANUAL\n")
                annotation_rows.append(name + "/image.png," + name + "/mask.png,proposed")
            annotations = root / "annotations.csv"
            annotations.write_text("\n".join(annotation_rows) + "\n")
            split = root / "split.json"
            split.write_text(json.dumps({name: [name] for name in ("train", "validation", "test")}))
            arguments = ["--model", "lane_segmentation", "--dataset-dir", str(root), "--split-file", str(split),
                         "--output-dir", str(root / "checkpoint"), "--annotations", str(annotations), "--epochs", "1",
                         "--device", "cpu", "--cpu-threads", "1", "--batch-size", "1", "--no-pretrained", "--no-augmentation", "--cache-images"]
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                main(arguments)
            with contextlib.redirect_stdout(io.StringIO()):
                main(arguments + ["--allow-proposed-masks"])
            checkpoint = torch.load(root / "checkpoint" / "best.pt", weights_only=True)
            provenance = checkpoint["training"]
            self.assertEqual(provenance["supervision"], "weak_proposed_masks")
            self.assertEqual(provenance["mask_status_counts"], {"train": {"reviewed": 0, "proposed": 1}, "validation": {"reviewed": 0, "proposed": 1}})
            self.assertFalse(provenance["test_evaluated"])
            self.assertEqual(len(provenance["mask_provenance"]["train"]["sha256"]), 64)
            self.assertEqual(provenance["mask_provenance"]["train"]["records"][0]["status"], "proposed")
            self.assertIn("proposed", annotations.read_text())

    def test_cpu_training_never_parses_held_out_test_labels(self):
        from training.train import main
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for session in ("train-session", "validation-session", "test-session"):
                (root / session).mkdir()
                labels = root / session / "labels.csv"
                if session == "test-session":
                    # A fingerprint can be computed, but parsing held-out labels
                    # would fail. Training must never construct this dataset.
                    labels.write_text("TEST LABELS MUST NOT BE READ\n")
                    continue
                with labels.open("w", newline="") as handle:
                    writer = csv.DictWriter(handle, fieldnames=["image_file", "steering_normalized", "throttle_normalized", "control_mode"])
                    writer.writeheader()
                    for index in range(4):
                        cv2.imwrite(str(root / session / (str(index) + ".png")), np.full((100, 200, 3), 128, np.uint8))
                        writer.writerow(dict(image_file=str(index) + ".png", steering_normalized=.1,
                                             throttle_normalized=.2, control_mode="MANUAL"))
            split_path = root / "split.json"
            split_path.write_text(json.dumps(dict(train=["train-session"], validation=["validation-session"], test=["test-session"])))
            config_file = root / "config.json"
            config_file.write_text(json.dumps(dict(model="pilotnet", epochs=99, batch_size=9)))
            with contextlib.redirect_stdout(io.StringIO()):
                main(["--config", str(config_file), "--dataset-dir", str(root), "--split-file", str(split_path),
                      "--output-dir", str(root / "checkpoint"), "--epochs", "1", "--device", "cpu",
                      "--batch-size", "2", "--cpu-threads", "1", "--no-augmentation"])
            checkpoint = torch.load(root / "checkpoint" / "best.pt", weights_only=True)
            self.assertFalse(checkpoint["training"]["test_evaluated"])
            self.assertEqual(checkpoint["epoch"], 1)
            self.assertEqual(checkpoint["training"]["hyperparameters"]["batch_size"], 2)
            self.assertEqual(checkpoint["training"]["supervised_counts"], {"train": 4, "validation": 4})


if __name__ == "__main__":
    unittest.main()
