import ast
import builtins
import csv
import json
import sys
import tempfile
import threading
import time
import traceback
import unittest
from types import ModuleType
from unittest.mock import patch
from datetime import datetime
from pathlib import Path

import cv2
import ipywidgets.widgets as widgets
import numpy as np
import traitlets


PROJECT_ROOT = Path(__file__).resolve().parents[1]
NOTEBOOK_PATH = PROJECT_ROOT / "live_inference.ipynb"


class LiveInferenceNotebookTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.notebook = json.loads(NOTEBOOK_PATH.read_text(encoding="utf-8"))
        cls.cells = cls.notebook["cells"]
        cls.code_cells = [
            "".join(cell["source"])
            for cell in cls.cells
            if cell["cell_type"] == "code"
        ]
        cls.output_cell = cls.code_cells[3]
        cls.model_cell = cls.code_cells[2]

    def test_setup_cells_precede_single_output_dashboard(self):
        self.assertEqual(len(self.cells), 6)
        self.assertEqual(
            [cell["cell_type"] for cell in self.cells],
            ["markdown", "code", "code", "code", "code", "code"],
        )
        for setup_source in self.code_cells[:3]:
            self.assertNotIn("display(", setup_source)
        self.assertEqual(self.output_cell.count("display(dashboard)"), 1)

    def test_setup_uses_model_only_controller(self):
        setup_cell = self.code_cells[0]
        self.assertIn('COLLECTION_ONLY = True', setup_cell)
        self.assertIn("from runtime.registry import ModelRegistry", self.model_cell)
        self.assertIn("from runtime.controller import AdaptiveDriveController", self.model_cell)
        self.assertIn("from runtime.jetracer_fallback import NvidiaRacecar", setup_cell)
        self.assertNotIn("lane_geometry", setup_cell)
        self.assertNotIn("PurePursuit", "\n".join(self.code_cells))

    def test_collection_starts_in_empty_folder_without_src_or_model_packages(self):
        modules = {
            name: ModuleType(name)
            for name in (
                "jetracer", "jetracer.nvidia_racecar",
                "jetcam", "jetcam.csi_camera",
            )
        }
        modules["jetracer.nvidia_racecar"].NvidiaRacecar = object
        modules["jetcam.csi_camera"].CSICamera = object
        original_import = builtins.__import__

        def import_without_model(name, *args, **kwargs):
            if name.split(".")[0] in ("src", "torch", "torchvision", "onnxruntime"):
                self.fail("Collection imported model dependency: {}".format(name))
            return original_import(name, *args, **kwargs)

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            namespace = {}
            with patch.dict(sys.modules, modules), \
                    patch.object(sys, "path", list(sys.path)), \
                    patch.object(Path, "cwd", return_value=root), \
                    patch("builtins.__import__", side_effect=import_without_model):
                exec(compile(self.code_cells[0], "collection_setup", "exec"), namespace)
                exec(compile(self.model_cell, "collection_paths", "exec"), namespace)

            self.assertTrue(namespace["COLLECTION_ONLY"])
            self.assertIsNone(namespace["backend"])
            self.assertIsNone(namespace["drive_controller"])
            self.assertTrue(namespace["DATASET_ROOT"].is_dir())
            self.assertEqual(namespace["DATASET_ROOT"], root / "dataset" / "track_lane_dataset" / "dataset_steering")
            self.assertFalse((root / "src").exists())
            self.assertFalse((root / "checkpoints").exists())

    def test_inference_mode_loads_model_and_real_drive_controller(self):
        from runtime.controller import AdaptiveDriveController
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            namespace = {"PROJECT_ROOT": root, "COLLECTION_ONLY": False}
            exec(compile(self.model_cell, "inference_setup", "exec"), namespace)

            self.assertIsNone(namespace["backend"])
            self.assertIsNotNone(namespace["registry"])
            self.assertIsInstance(namespace["drive_controller"], AdaptiveDriveController)
            self.assertTrue(namespace["DATASET_ROOT"].is_dir())

    def test_notebook_exposes_model_runs_and_independent_comparison(self):
        self.assertIn("model_selector", self.output_cell)
        self.assertIn("_load_selected_model", self.output_cell)
        self.assertIn("_start_benchmark", self.output_cell)
        self.assertIn("_finish_benchmark", self.output_cell)
        self.assertIn("line_contact", self.output_cell)
        self.assertIn("_model_generation", self.output_cell)
        self.assertIn("display_comparison", self.code_cells[4])
        self.assertFalse(any(isinstance(node, ast.Attribute) and
                             isinstance(node.value, ast.Name) and node.value.id == "car"
                             for node in ast.walk(ast.parse(self.code_cells[4]))))

    def test_all_code_cells_parse_and_have_no_saved_outputs(self):
        for index, source in enumerate(self.code_cells):
            ast.parse(source, filename="live_inference_cell_{}".format(index))
        for cell in self.cells:
            if cell["cell_type"] == "code":
                self.assertEqual(cell.get("outputs", []), [])

    def test_dashboard_has_exclusive_modes_and_safe_start(self):
        self.assertIn('MODE_STOP = "STOP"', self.output_cell)
        self.assertIn('MODE_MANUAL = "MANUAL"', self.output_cell)
        self.assertIn('MODE_AUTO = "AUTO"', self.output_cell)
        self.assertIn('value=0.0, min=0.0, max=1.00', self.output_cell)
        self.assertIn('INITIAL_THROTTLE_GAIN = 1.00', self.code_cells[1])
        self.assertIn('_set_mode(MODE_STOP, "khởi động an toàn")', self.output_cell)
        self.assertEqual(
            self.output_cell.count(
                'camera.observe(_on_camera_frame, names="value")'
            ),
            1,
        )

    def test_training_dataset_is_manual_and_uses_raw_frames(self):
        self.assertIn(
            'if save_dataset and _state["mode"] != MODE_MANUAL:',
            self.output_cell,
        )
        self.assertIn(
            'if save_dataset and not _state["gamepad_connected"]:',
            self.output_cell,
        )
        self.assertIn('"control_mode"', self.output_cell)
        self.assertIn('str(image_path), raw_frame,', self.output_cell)
        self.assertIn('video_writer.write(sync_frame)', self.output_cell)
        self.assertIn('target=_record_worker', self.output_cell)

    def test_gamepad_disconnect_stops_manual_mode(self):
        self.assertIn(
            'gamepad.observe(_on_gamepad_connection, names="connected")',
            self.output_cell,
        )
        self.assertIn(
            '_set_mode(MODE_STOP, "mất kết nối tay cầm")',
            self.output_cell,
        )

    def test_auto_control_is_model_only_and_rate_limited(self):
        self.assertIn("max_steering=0.85", self.model_cell)
        self.assertIn("steering_gain=1.10", self.model_cell)
        self.assertIn("curve_full_scale=0.65", self.model_cell)
        self.assertIn("active_backend.predict(raw_frame)", self.output_cell)
        self.assertIn("drive_controller.update(", self.output_cell)
        self.assertIn("MODEL_INSTABILITY_STOP = 0.95", self.output_cell)
        self.assertIn("MODEL_INSTABILITY_STOP_FRAMES = 8", self.output_cell)
        self.assertIn("MODEL_INSTABILITY_RESUME_FRAMES = 10", self.output_cell)
        self.assertIn("MODEL UNSTABLE - THROTTLE STOPPED", self.output_cell)
        self.assertIn("LOW_CONTROL_FPS = 5.0", self.output_cell)
        combined = "\n".join(self.code_cells)
        self.assertIn("model_id", self.output_cell)
        self.assertNotIn("lane_estimator", combined)
        self.assertNotIn("pure_pursuit", combined)
        self.assertNotIn("geometry_steering", combined)

    def test_camera_and_recorder_preserve_full_resolution(self):
        hardware_cell = self.code_cells[1]
        self.assertIn("CAMERA_WIDTH = 640", hardware_cell)
        self.assertIn("CAMERA_HEIGHT = 360", hardware_cell)
        self.assertIn("_lock_camera_controls_best_effort", hardware_cell)
        self.assertIn("frame_height, frame_width = frame.shape[:2]", self.output_cell)
        self.assertNotIn("fourcc, fps, (224, 224)", self.output_cell)
        self.assertNotIn(
            'while _record["video_frame_index"] < target_video_frames',
            self.output_cell,
        )

    def test_model_only_diagnostics_are_recorded(self):
        for field in (
            '"raw_model_steering"',
            '"filtered_model_steering"',
            '"model_instability"',
            '"curve_demand"',
            '"safety_stop"',
        ):
            self.assertIn(field, self.output_cell)

    def test_dashboard_smoke_records_raw_manual_frame(self):
        class FakeCar:
            steering = 0.0
            throttle = 0.0
            steering_gain = -1.0
            throttle_gain = 0.9

        class FakeCapture:
            def release(self):
                return None

        class FakeCamera(traitlets.HasTraits):
            value = traitlets.Any(allow_none=True)
            running = traitlets.Bool(default_value=False)

            def __init__(self, frame):
                super().__init__()
                self.value = frame
                self.cap = FakeCapture()

        frame = np.full((360, 640, 3), 80, dtype=np.uint8)
        with tempfile.TemporaryDirectory() as temporary_directory:
            temporary_root = Path(temporary_directory)
            dataset_root = temporary_root / "dataset"
            records_root = temporary_root / "records"
            snapshots_root = records_root / "snapshots"
            dataset_root.mkdir(parents=True)
            snapshots_root.mkdir(parents=True)

            namespace = {
                "__name__": "live_notebook_smoke",
                "threading": threading,
                "time": time,
                "traceback": traceback,
                "csv": csv,
                "queue": __import__("queue"),
                "cv2": cv2,
                "np": np,
                "widgets": widgets,
                "datetime": datetime,
                "car": FakeCar(),
                "camera": FakeCamera(frame),
                "COLLECTION_ONLY": True,
                "drive_controller": None,
                "backend": None,
                "registry": None,
                "BenchmarkRun": None,
                "MODEL_ROOT": temporary_root / "models",
                "BENCHMARK_ROOT": records_root / "benchmarks",
                "PROJECT_ROOT": temporary_root,
                "CAMERA_WIDTH": 640,
                "CAMERA_HEIGHT": 360,
                "LIVE_BUILD": "COLLECTION_ONLY_V5",
                "DATASET_ROOT": dataset_root,
                "RECORDS_ROOT": records_root,
                "SNAPSHOTS_ROOT": snapshots_root,
                "display": lambda value: None,
            }

            exec(compile(self.output_cell, "live_output", "exec"), namespace)
            try:
                self.assertEqual(namespace["_state"]["mode"], "STOP")
                self.assertEqual(namespace["car"].throttle, 0.0)
                self.assertTrue(namespace["btn_auto"].disabled)
                self.assertTrue(namespace["auto_max_throttle"].disabled)
                self.assertTrue(namespace["auto_min_throttle"].disabled)

                namespace["_set_mode"]("AUTO")
                self.assertEqual(namespace["_state"]["mode"], "STOP")
                self.assertEqual(namespace["car"].throttle, 0.0)

                # Hiệu chỉnh góc: STOP giữ lái đứng yên với ga 0, MANUAL xoá giữ.
                namespace["calibration_level"].value = 0.5
                namespace["_calibration_apply"]()
                namespace["_on_camera_frame"]({"new": frame.copy()})
                self.assertAlmostEqual(namespace["car"].steering, 0.5)
                self.assertEqual(namespace["car"].throttle, 0.0)

                namespace["_state"]["gamepad_connected"] = True
                namespace["_set_mode"]("MANUAL")
                self.assertIsNone(namespace["_state"]["calibration_steering"])
                self.assertEqual(namespace["car"].steering, 0.0)
                self.assertFalse(namespace["_mark_record_event"]("line_contact"))
                namespace["car"].steering = 0.45
                namespace["car"].throttle = 0.25
                namespace["record_video"].value = True
                namespace["_start_recording"]()
                self.assertTrue(namespace["_record"]["active"])
                self.assertFalse(namespace["btn_flag_contact"].disabled)
                self.assertTrue(namespace["_mark_record_event"]("line_contact"))

                namespace["_on_camera_frame"]({"new": frame.copy()})
                namespace["_stop_recording"]()
                self.assertTrue(namespace["btn_flag_contact"].disabled)

                sessions = list(dataset_root.glob("session_*"))
                self.assertEqual(len(sessions), 1)
                with (sessions[0] / "labels.csv").open(newline="") as handle:
                    rows = list(csv.DictReader(handle))
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0]["control_mode"], "MANUAL")
                self.assertEqual(rows[0]["frame_id"], "2")  # frame 1 là frame STOP lúc hiệu chỉnh
                self.assertEqual(rows[0]["video_frame_index"], "0")
                self.assertEqual(rows[0]["record_dropped_frames"], "0")
                self.assertEqual(rows[0]["flag"], "line_contact")
                self.assertEqual(rows[0]["lap_index"], "0")
                with (sessions[0] / "flags.csv").open(newline="") as handle:
                    flag_rows = list(csv.DictReader(handle))
                self.assertEqual([row["kind"] for row in flag_rows], ["line_contact"])
                self.assertGreaterEqual(
                    float(rows[0]["control_latency_seconds"]), 0.0
                )
                self.assertAlmostEqual(
                    float(rows[0]["steering_normalized"]), 0.45
                )

                video_path = sessions[0] / "validation_overlay.avi"
                self.assertTrue(video_path.is_file())
                video = cv2.VideoCapture(str(video_path))
                try:
                    ok, video_frame = video.read()
                    self.assertTrue(ok)
                    self.assertIsNotNone(video_frame)
                finally:
                    video.release()

                saved_frame = cv2.imread(
                    str(sessions[0] / rows[0]["image_file"])
                )
                self.assertIsNotNone(saved_frame)
                self.assertEqual(saved_frame.shape, (360, 640, 3))
                self.assertAlmostEqual(float(saved_frame.mean()), 80.0, delta=2.0)
            finally:
                namespace["shutdown_dashboard"](release_camera=False)


if __name__ == "__main__":
    unittest.main()
