"""Exercise notebook motor and benchmark lifecycles with simulated hardware.

The source comes from the generator so these tests can run before regeneration.
Predictions are synthetic commands; no accuracy claim is made by these tests.
"""

import ast
import csv
import json
import queue
import sys
import tempfile
import threading
import time
import traceback
from datetime import datetime
from pathlib import Path

import cv2
import ipywidgets.widgets as widgets
import numpy as np
import pytest
import traitlets


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from runtime.benchmark import BenchmarkRun
from runtime.controller import AdaptiveDriveController


class FakeCar:
    steering_gain = -1.0
    throttle_gain = 1.0

    def __init__(self):
        self.commands = []
        self._steering = 0.0
        self._throttle = 0.0

    @property
    def steering(self):
        return self._steering

    @steering.setter
    def steering(self, value):
        self._steering = float(value)
        self.commands.append(("steering", float(value)))

    @property
    def throttle(self):
        return self._throttle

    @throttle.setter
    def throttle(self, value):
        self._throttle = float(value)
        self.commands.append(("throttle", float(value)))


class FakeCapture:
    def __init__(self):
        self.released = False

    def release(self):
        self.released = True


class FakeCamera(traitlets.HasTraits):
    value = traitlets.Any(allow_none=True)
    running = traitlets.Bool(default_value=False)

    def __init__(self, frame):
        super().__init__()
        self.cap = FakeCapture()
        self.value = frame


class FakeBackend:
    def __init__(self, model_id="fake-steering"):
        self.manifest = {"model_id": model_id, "approach": "steering"}
        self.identity = {
            "model_id": model_id, "onnx_sha256": "synthetic",
            "providers": ["CPUExecutionProvider"],
        }
        self.providers = ["CPUExecutionProvider"]
        self.calls = 0
        self.block = False
        self.entered = threading.Event()
        self.release = threading.Event()

    def predict(self, frame):
        self.calls += 1
        if self.block:
            self.entered.set()
            if not self.release.wait(3.0):
                raise RuntimeError("Test prediction was not released")
        return {
            "steering": 0.35, "preprocess_ms": 1.0, "inference_ms": 2.0,
            "postprocess_ms": 0.5, "total_ms": 3.5,
        }


class FakeRegistry:
    def __init__(self, candidate):
        self.candidate = candidate
        self.error = None

    def list_models(self):
        return [self.candidate.manifest]

    def load(self, model_id):
        if self.error is not None:
            raise self.error
        return self.candidate


def dashboard_source():
    tree = ast.parse((ROOT / "generate_notebook.py").read_text(encoding="utf-8"))
    for statement in tree.body:
        if isinstance(statement, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "DASHBOARD"
            for target in statement.targets
        ):
            return ast.literal_eval(statement.value)
    raise AssertionError("Generator does not contain DASHBOARD source")


@pytest.fixture
def dashboard():
    # A short basename avoids the Windows MAX_PATH limit after UUID run paths.
    temporary = tempfile.TemporaryDirectory(prefix="nb-")
    tmp_path = Path(temporary.name)
    frame = np.full((360, 640, 3), 60, dtype=np.uint8)
    backend = FakeBackend()
    candidate = FakeBackend("replacement-steering")
    registry = FakeRegistry(candidate)
    namespace = {
        "__name__": "notebook_safety_test", "threading": threading,
        "time": time, "traceback": traceback, "csv": csv, "queue": queue,
        "cv2": cv2, "np": np, "widgets": widgets, "Path": Path,
        "datetime": datetime, "display": lambda value: None,
        "car": FakeCar(), "camera": FakeCamera(frame),
        "COLLECTION_ONLY": False, "LIVE_BUILD": "SIMULATED_TEST",
        "backend": backend, "registry": registry, "BenchmarkRun": BenchmarkRun,
        "drive_controller": AdaptiveDriveController(
            min_throttle=0.0, max_throttle=0.0, steering_rate_limit=2.4,
        ),
        "CAMERA_WIDTH": 640, "CAMERA_HEIGHT": 360,
        "PROJECT_ROOT": tmp_path,
    }
    for name, relative in (
        ("MODEL_ROOT", "models"), ("BENCHMARK_ROOT", "records/benchmarks"),
        ("DATASET_ROOT", "dataset"), ("RECORDS_ROOT", "records"),
        ("SNAPSHOTS_ROOT", "records/snapshots"),
    ):
        path = tmp_path / relative
        path.mkdir(parents=True, exist_ok=True)
        namespace[name] = path
    exec(compile(dashboard_source(), "generated_dashboard", "exec"), namespace)
    namespace["model_selector"].options = [(candidate.manifest["model_id"], candidate.manifest["model_id"])]
    namespace["test_frame"] = frame
    namespace["test_backend"] = backend
    try:
        yield namespace
    finally:
        backend.release.set()
        candidate.release.set()
        # Cleanup still completes when an intentionally red shutdown test finds a bug.
        try:
            namespace["shutdown_dashboard"]()
        finally:
            namespace["camera"].running = False
            namespace["camera"].cap.release()
            stop = namespace.get("_watchdog_stop")
            if stop is not None:
                stop.set()
            temporary.cleanup()


def enter_auto(namespace):
    namespace["auto_max_throttle"].value = 0.30
    namespace["auto_min_throttle"].value = 0.20
    namespace["_set_mode"]("AUTO")
    assert namespace["_state"]["mode"] == "AUTO"


def emit_frame(namespace):
    namespace["_on_camera_frame"]({"new": namespace["test_frame"].copy()})


def blocked_callback(namespace):
    backend = namespace["test_backend"]
    backend.block = True
    thread = threading.Thread(target=emit_frame, args=(namespace,), daemon=True)
    thread.start()
    assert backend.entered.wait(1.0), "Camera callback never reached inference"
    return backend, thread


def release_callback(backend, thread):
    backend.release.set()
    thread.join(1.0)
    assert not thread.is_alive(), "Released callback did not exit"


def test_auto_prediction_applies_command_and_software_telemetry(dashboard):
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == 0.0
    enter_auto(dashboard)
    emit_frame(dashboard)
    assert dashboard["car"].throttle > 0
    assert dashboard["car"].steering > 0
    assert dashboard["_state"]["telemetry"]["inference_ms"] == 2.0


@pytest.mark.parametrize("new_mode", ["STOP", "MANUAL"])
def test_mode_change_invalidates_blocked_prediction(dashboard, new_mode):
    enter_auto(dashboard)
    backend, thread = blocked_callback(dashboard)
    try:
        generation = dashboard["_model_generation"]
        before = time.monotonic()
        dashboard["_set_mode"](new_mode, "test_mode_change")
        assert time.monotonic() - before < 0.5, "STOP/mode change waited for inference"
        assert dashboard["_model_generation"] != generation
        dashboard["car"].commands.clear()
    finally:
        release_callback(backend, thread)
    assert dashboard["_state"]["mode"] == new_mode
    assert dashboard["car"].throttle == 0
    assert dashboard["car"].steering == 0
    assert all(value == 0 for axis, value in dashboard["car"].commands)


def test_model_switch_invalidates_old_prediction_even_after_auto_reentry(dashboard):
    enter_auto(dashboard)
    backend, thread = blocked_callback(dashboard)
    try:
        dashboard["_load_selected_model"]()
        assert dashboard["backend"] is dashboard["registry"].candidate
        assert dashboard["_state"]["mode"] == "STOP"
        assert dashboard["auto_max_throttle"].value == 0
        enter_auto(dashboard)
        dashboard["car"].commands.clear()
    finally:
        release_callback(backend, thread)
    assert dashboard["car"].throttle == 0
    assert dashboard["car"].steering == 0
    assert all(value == 0 for axis, value in dashboard["car"].commands)


def test_failed_model_load_removes_old_backend_and_disables_auto(dashboard):
    enter_auto(dashboard)
    emit_frame(dashboard)
    dashboard["registry"].error = RuntimeError("Synthetic model load failure")
    dashboard["_load_selected_model"]()
    assert dashboard["backend"] is None
    assert dashboard["AUTO_AVAILABLE"] is False
    assert dashboard["btn_auto"].disabled
    assert dashboard["auto_max_throttle"].disabled
    assert dashboard["auto_min_throttle"].disabled
    assert dashboard["auto_max_throttle"].value == 0
    assert dashboard["car"].throttle == 0
    dashboard["_set_mode"]("AUTO")
    assert dashboard["_state"]["mode"] == "STOP"


def test_dashboard_rerun_invalidates_predictions_from_previous_dashboard(dashboard):
    enter_auto(dashboard)
    backend, thread = blocked_callback(dashboard)
    try:
        exec(compile(dashboard_source(), "rerun_dashboard", "exec"), dashboard)
        assert dashboard["_state"]["mode"] == "STOP"
        enter_auto(dashboard)
        dashboard["car"].commands.clear()
    finally:
        release_callback(backend, thread)
    assert dashboard["car"].throttle == 0, "A prediction from the old dashboard drove the car"
    assert dashboard["car"].steering == 0
    assert all(value == 0 for axis, value in dashboard["car"].commands)


def test_benchmark_requires_auto_and_mode_switch_saves_once(dashboard):
    dashboard["_start_benchmark"]()
    assert dashboard["_benchmark_run"] is None
    assert list(dashboard["BENCHMARK_ROOT"].iterdir()) == []
    enter_auto(dashboard)
    dashboard["benchmark_observed"].value = True
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    assert run is not None
    dashboard["_start_benchmark"]()
    assert dashboard["_benchmark_run"] is run
    emit_frame(dashboard)
    # Windows monotonic clocks can share a tick; real lap markers are separated.
    time.sleep(0.03)
    dashboard["_benchmark_event"]("lap")
    dashboard["_benchmark_event"]("line_contact")
    time.sleep(0.03)
    dashboard["_benchmark_event"]("lap")
    dashboard["_set_mode"]("MANUAL", "test_manual_takeover")
    assert dashboard["_benchmark_run"] is None
    summary_path = run.run_dir / "summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assert summary["frame_count"] == 1
    # Starting at the line inserts the initial marker; two presses finish two laps.
    assert summary["lap_count"] == 2
    assert summary["line_contacts"] == 1
    assert summary["interventions"] == 1
    assert summary["finish_reason"] == "test_manual_takeover"
    with (run.run_dir / "events.csv").open(newline="", encoding="utf-8") as handle:
        kinds = [row["kind"] for row in csv.DictReader(handle)]
    assert kinds.count("run_finished") == 1
    original = summary_path.read_bytes()
    dashboard["_finish_benchmark"]("duplicate_finish")
    assert summary_path.read_bytes() == original


def test_intervention_event_stops_vehicle_and_finishes_benchmark(dashboard):
    enter_auto(dashboard)
    dashboard["benchmark_observed"].value = True
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    emit_frame(dashboard)
    dashboard["_benchmark_event"]("intervention")
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == 0
    assert dashboard["_benchmark_run"] is None
    summary = json.loads((run.run_dir / "summary.json").read_text(encoding="utf-8"))
    assert summary["interventions"] == 1
    assert summary["finish_reason"] == "intervention"


def test_benchmark_persists_the_loaded_model_manifest_contract(dashboard):
    backend = dashboard["test_backend"]
    backend.manifest.update({
        "preprocessing": {
            "width": 200, "height": 66, "crop_top_fraction": 0.32,
            "mean": [0.5, 0.5, 0.5], "std": [0.5, 0.5, 0.5],
        },
        "steering": {"scale": 0.8, "sign": -1},
    })
    expected = json.loads(json.dumps(backend.manifest))
    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    metadata = json.loads((run.run_dir / "run.json").read_text(encoding="utf-8"))
    assert metadata.get("manifest") == expected
    backend.manifest["steering"]["sign"] = 1
    dashboard["_set_mode"]("STOP", "test_manifest_snapshot")
    finished_metadata = json.loads((run.run_dir / "run.json").read_text(encoding="utf-8"))
    assert finished_metadata["manifest"] == expected


def test_benchmark_locks_observed_settings_until_run_finishes(dashboard):
    enter_auto(dashboard)
    dashboard["benchmark_observed"].value = True
    controls = [dashboard[name] for name in (
        "auto_min_throttle", "auto_max_throttle", "benchmark_track", "benchmark_observed",
    )]
    assert all(not control.disabled for control in controls)
    dashboard["_start_benchmark"]()
    assert dashboard["_benchmark_run"] is not None
    assert all(control.disabled for control in controls), "Run settings remain editable during measurement"
    dashboard["_set_mode"]("STOP", "test_frozen_settings")
    assert all(not control.disabled for control in controls)


def test_watchdog_stops_moving_car_while_next_prediction_is_blocked(dashboard):
    assert "_watchdog_stop" in dashboard, "Dashboard must own a stoppable watchdog"
    dashboard["MAX_COMMAND_GAP_SECONDS"] = 0.10
    enter_auto(dashboard)
    emit_frame(dashboard)
    assert dashboard["car"].throttle > 0
    backend, thread = blocked_callback(dashboard)
    try:
        deadline = time.monotonic() + 1.0
        while dashboard["_state"]["mode"] != "STOP" and time.monotonic() < deadline:
            backend.release.wait(0.02)
        assert dashboard["_state"]["mode"] == "STOP"
        assert dashboard["car"].throttle == 0
    finally:
        release_callback(backend, thread)
    assert dashboard["car"].throttle == 0


def test_stop_neutralizes_motors_while_benchmark_flush_is_blocked(dashboard, monkeypatch):
    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    original_frames = run._frames
    flush_entered = threading.Event()
    flush_release = threading.Event()
    queued_after_inference = []
    monkeypatch.setitem(dashboard, "_record_frame_if_due", lambda *args, **kwargs: queued_after_inference.append(args))

    class BlockedFlush:
        def __getattr__(self, name):
            return getattr(original_frames, name)

        def flush(self):
            if not flush_entered.is_set():
                flush_entered.set()
                if not flush_release.wait(3.0):
                    raise RuntimeError("Test benchmark flush was not released")
            return original_frames.flush()

    run._frames = BlockedFlush()
    callback = threading.Thread(target=emit_frame, args=(dashboard,), daemon=True)
    stop = threading.Thread(
        target=dashboard["_set_mode"], args=("STOP", "test_blocked_benchmark_io"),
        daemon=True,
    )
    try:
        callback.start()
        assert flush_entered.wait(1.0), "Camera callback never reached CSV flush"
        assert dashboard["car"].throttle > 0
        stop.start()
        deadline = time.monotonic() + 0.3
        while dashboard["car"].throttle != 0 and time.monotonic() < deadline:
            flush_release.wait(0.01)
        assert dashboard["car"].throttle == 0, "STOP waited for benchmark disk I/O"
        assert dashboard["car"].steering == 0
        dashboard["_state"]["telemetry"] = {"new_generation": True}
    finally:
        flush_release.set()
        callback.join(2.0)
        if stop.ident is not None:
            stop.join(2.0)
    assert not callback.is_alive()
    assert not stop.is_alive()
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["_state"]["telemetry"] == {"new_generation": True}
    assert queued_after_inference == [], "An obsolete AUTO frame reached the dataset recorder after STOP"


def test_delayed_auto_transition_cannot_overwrite_a_newer_stop(dashboard, monkeypatch):
    # A separate explicit STOP supplies the newer transition deterministically.
    dashboard["_watchdog_stop"].set()
    dashboard["_watchdog_thread"].join(1.0)
    cleanup_entered = threading.Event()
    cleanup_release = threading.Event()

    def blocked_recorder_cleanup(reason):
        if not cleanup_entered.is_set():
            cleanup_entered.set()
            if not cleanup_release.wait(3.0):
                raise RuntimeError("Test recorder cleanup was not released")
        dashboard["_record"]["active"] = False

    monkeypatch.setitem(dashboard, "_stop_recording_internal", blocked_recorder_cleanup)
    dashboard["_record"]["active"] = True
    dashboard["auto_max_throttle"].value = 0.3
    dashboard["auto_min_throttle"].value = 0.2
    transition = threading.Thread(
        target=dashboard["_set_mode"], args=("AUTO", "test_slow_recorder_cleanup"),
        daemon=True,
    )
    try:
        transition.start()
        assert cleanup_entered.wait(1.0), "AUTO transition did not reach recorder cleanup"
        dashboard["_set_mode"]("STOP", "test_newer_stop")
        assert dashboard["_state"]["mode"] == "STOP"
    finally:
        cleanup_release.set()
        transition.join(2.0)
        dashboard["_record"]["active"] = False
    assert not transition.is_alive()
    assert dashboard["_state"]["mode"] == "STOP", "An older transition restored AUTO after STOP"
    emit_frame(dashboard)
    assert dashboard["car"].throttle == 0
    assert dashboard["car"].steering == 0


def test_shutdown_stops_benchmark_camera_callbacks_and_controls(dashboard):
    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    emit_frame(dashboard)
    dashboard["shutdown_dashboard"]()
    assert dashboard["_state"]["shutdown"]
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == 0
    assert dashboard["car"].steering == 0
    assert not dashboard["camera"].running
    assert dashboard["camera"].cap.released
    assert dashboard["_watchdog_stop"].is_set()
    assert dashboard["btn_auto"].disabled
    assert dashboard["btn_load_model"].disabled
    assert dashboard["btn_benchmark_start"].disabled
    assert dashboard["_benchmark_run"] is None
    assert (run.run_dir / "summary.json").is_file()
    calls = dashboard["test_backend"].calls
    dashboard["camera"].value = np.zeros_like(dashboard["test_frame"])
    emit_frame(dashboard)
    assert dashboard["test_backend"].calls == calls


def test_cancelled_pending_benchmark_restores_editable_settings(dashboard, monkeypatch):
    dashboard["_watchdog_stop"].set()
    dashboard["_watchdog_thread"].join(1.0)
    enter_auto(dashboard)
    entered, release = threading.Event(), threading.Event()

    def slow_constructor(*args, **kwargs):
        entered.set()
        assert release.wait(3.0)
        return BenchmarkRun(*args, **kwargs)

    monkeypatch.setitem(dashboard, "BenchmarkRun", slow_constructor)
    thread = threading.Thread(target=dashboard["_start_benchmark"], daemon=True)
    try:
        thread.start()
        assert entered.wait(1.0)
        dashboard["_set_mode"]("STOP", "cancel_pending_start")
    finally:
        release.set()
        thread.join(2.0)
    assert not thread.is_alive()
    assert dashboard["_benchmark_run"] is None
    assert dashboard["_state"]["mode"] == "STOP"
    assert not dashboard["auto_max_throttle"].disabled
    assert not dashboard["benchmark_track"].disabled


def test_old_transition_cannot_finish_a_new_benchmark(dashboard, monkeypatch):
    dashboard["_watchdog_stop"].set()
    dashboard["_watchdog_thread"].join(1.0)
    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    old_run = dashboard["_benchmark_run"]
    original_event = old_run.event
    entered, release = threading.Event(), threading.Event()

    def delayed_intervention(kind, **details):
        if kind == "intervention":
            entered.set()
            assert release.wait(3.0)
        return original_event(kind, **details)

    monkeypatch.setattr(old_run, "event", delayed_intervention)
    thread = threading.Thread(target=dashboard["_set_mode"], args=("MANUAL", "old_takeover"), daemon=True)
    try:
        thread.start()
        assert entered.wait(1.0)
        dashboard["_set_mode"]("STOP", "newer_stop")
        enter_auto(dashboard)
        dashboard["_start_benchmark"]()
        new_run = dashboard["_benchmark_run"]
        assert new_run is not None and new_run is not old_run
    finally:
        release.set()
        thread.join(2.0)
    assert not thread.is_alive()
    assert dashboard["_benchmark_run"] is new_run
    assert new_run.metadata["state"] == "running"


def test_error_from_replaced_model_cannot_stop_a_new_benchmark(dashboard, monkeypatch):
    dashboard["_watchdog_stop"].set()
    dashboard["_watchdog_thread"].join(1.0)
    enter_auto(dashboard)
    entered, release = threading.Event(), threading.Event()

    def delayed_failure(frame):
        entered.set()
        assert release.wait(3.0)
        raise RuntimeError("The replaced model failed")

    monkeypatch.setattr(dashboard["test_backend"], "predict", delayed_failure)
    callback = threading.Thread(target=emit_frame, args=(dashboard,), daemon=True)
    try:
        callback.start()
        assert entered.wait(1.0)
        dashboard["_load_selected_model"]()
        enter_auto(dashboard)
        dashboard["_start_benchmark"]()
        new_run = dashboard["_benchmark_run"]
        emit_frame(dashboard)
        assert dashboard["car"].throttle > 0
    finally:
        release.set()
        callback.join(2.0)
    assert not callback.is_alive()
    assert dashboard["_state"]["mode"] == "AUTO"
    assert dashboard["_benchmark_run"] is new_run
    assert new_run.metadata["state"] == "running"


def test_delayed_watchdog_rechecks_command_freshness(dashboard, monkeypatch):
    dashboard["MAX_COMMAND_GAP_SECONDS"] = 0.1
    enter_auto(dashboard)
    emit_frame(dashboard)
    original = dashboard["_set_mode"]
    expired, release, done = threading.Event(), threading.Event(), threading.Event()

    def delayed_stop(*args, **kwargs):
        if len(args) > 1 and args[1] == "watchdog_no_fresh_command":
            expired.set()
            assert release.wait(3.0)
            result = original(*args, **kwargs)
            done.set()
            return result
        return original(*args, **kwargs)

    monkeypatch.setitem(dashboard, "_set_mode", delayed_stop)
    try:
        assert expired.wait(1.0)
        emit_frame(dashboard)
        release.set()
        assert done.wait(1.0)
        dashboard["_watchdog_stop"].set()
        dashboard["_watchdog_thread"].join(1.0)
    finally:
        release.set()
    assert dashboard["_state"]["mode"] == "AUTO"
    assert dashboard["car"].throttle > 0


def test_run_snapshots_effective_controller_limits(dashboard):
    enter_auto(dashboard)
    dashboard["auto_max_throttle"].value = 0.15
    dashboard["auto_min_throttle"].value = 0.25
    dashboard["_start_benchmark"]()
    settings = dashboard["_benchmark_run"].metadata["settings"]
    assert settings["min_throttle"] == settings["max_throttle"] == 0.15
    assert settings["controller"]["min_throttle"] == 0.15
    assert settings["controller"]["max_throttle"] == 0.15
