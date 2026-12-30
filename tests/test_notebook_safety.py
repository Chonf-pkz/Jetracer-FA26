"""Exercise notebook motor and benchmark lifecycles with simulated hardware.

The source comes from the generator so these tests can run before regeneration.
Predictions are synthetic commands; no accuracy claim is made by these tests.
"""

import ast
import copy
import csv
import json
import queue
import sys
import tempfile
import threading
import time
import traceback
import types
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


class FakeThrottlePolicy:
    def __init__(self, risk=1.0, supported=True):
        self.risk = risk
        self.supported = supported
        self.calls = []
        self.identity = {"sha256": "synthetic-policy", "min_throttle": 0.20,
                         "max_throttle": 0.30, "model_id": "pilotnet", "kind": "test"}

    def supports_limits(self, minimum, maximum):
        return self.supported

    def recommend(self, raw_steering, previous_raw, applied_steering, applied_throttle,
                  dt, min_throttle, max_throttle):
        self.calls.append((raw_steering, previous_raw, applied_steering, applied_throttle,
                           dt, min_throttle, max_throttle))
        return self.risk


class FakeOnCarLearner:
    def __init__(self):
        self.chosen = []
        self.records = []

    def choose(self, context):
        self.chosen.append(context)
        return "straight_plus"

    def record(self, context, profile, run_id, summary):
        self.records.append((context, profile, run_id, summary))
        return True


def dashboard_source():
    tree = ast.parse((ROOT / "generate_notebook.py").read_text(encoding="utf-8"))
    for statement in tree.body:
        if isinstance(statement, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "DASHBOARD"
            for target in statement.targets
        ):
            return ast.literal_eval(statement.value)
    raise AssertionError("Generator does not contain DASHBOARD source")


def model_source(mode="off"):
    tree = ast.parse((ROOT / "generate_notebook.py").read_text(encoding="utf-8"))
    for statement in tree.body:
        if isinstance(statement, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "MODEL" for target in statement.targets
        ):
            source = ast.literal_eval(statement.value)
            assert 'THROTTLE_POLICY_MODE = "off"' in source
            return source.replace('THROTTLE_POLICY_MODE = "off"',
                                  'THROTTLE_POLICY_MODE = "{}"'.format(mode))
    raise AssertionError("Generator does not contain MODEL source")


@pytest.fixture
def dashboard(request):
    # A short basename avoids the Windows MAX_PATH limit after UUID run paths.
    temporary = tempfile.TemporaryDirectory(prefix="nb-")
    tmp_path = Path(temporary.name)
    frame = np.full((360, 640, 3), 60, dtype=np.uint8)
    options = copy.deepcopy(getattr(request, "param", {}))  # other files collect these tests again
    backend = FakeBackend(options.get("model_id", "fake-steering"))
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
        "THROTTLE_POLICY_MODE": options.get("policy_mode", "off"),
        "throttle_policy": options.get("policy"),
        "BENCHMARK_LIVE_SUMMARY": options.get("benchmark_live_summary", False),
        "on_car_learner": options.get("learner"),
        "adjust_on_car_risk": lambda profile, risk, trace, floor, cap: .10,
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


def test_jet5_assist_and_auto_record_reset(dashboard, monkeypatch):
    from runtime.jet5_lane import JET5_LANE_SHA256

    candidate = dashboard["registry"].candidate
    candidate.manifest["model_id"] = "mobilenet_v3_small"
    candidate.identity["onnx_sha256"] = JET5_LANE_SHA256
    dashboard["_load_selected_model"]()
    clock = types.SimpleNamespace(**vars(time))
    now = time.monotonic()
    clock.monotonic = lambda: now
    monkeypatch.setitem(dashboard, "time", clock)
    toggle = dashboard["lane_assist_toggle"]
    assert toggle.value and not toggle.disabled
    enter_auto(dashboard)
    assert toggle.disabled
    assert not dashboard["record_dataset"].value
    assert dashboard["record_video"].value and dashboard["record_log"].value
    frame = dashboard["test_frame"].copy()
    cv2.line(frame, (360, 220), (416, 348), (240, 240, 240), 14)
    cv2.rectangle(frame, (120, 262), (140, 300), (10, 200, 220), -1)
    for _ in range(2):
        now += 0.04
        dashboard["_on_camera_frame"]({"new": frame})
    telemetry = dashboard["_state"]["telemetry"]
    assert telemetry["edge_risk"] > 0 and telemetry["edge_source"] == "divider"
    assert telemetry["raw_model_steering"] == .35
    assert 0 < dashboard["car"].throttle <= .30
    dashboard["_set_mode"]("STOP")
    assert dashboard["_lane_assist"] is None
    assert dashboard["car"].throttle == 0
    assert dashboard["record_dataset"].value and not dashboard["record_video"].value
    toggle.value = False
    enter_auto(dashboard)
    assert dashboard["_lane_assist"] is None


def test_jet5_stops_and_saves_departure_without_a_record_button(dashboard, monkeypatch):
    from runtime.jet5_lane import JET5_LANE_SHA256

    candidate = dashboard["registry"].candidate
    candidate.manifest["model_id"] = "mobilenet_v3_small"
    candidate.identity["onnx_sha256"] = JET5_LANE_SHA256
    dashboard["_load_selected_model"]()
    assert dashboard["auto_max_throttle"].value == 0
    assert dashboard["auto_min_throttle"].value == .10
    assert "Jet5 V10" in dashboard["model_status"].value
    clock = types.SimpleNamespace(**vars(time))
    now = time.monotonic()
    clock.monotonic = lambda: now
    monkeypatch.setitem(dashboard, "time", clock)
    road = dashboard["test_frame"]
    red = road.copy()
    red[264:, 202:438] = (55, 55, 193)
    enter_auto(dashboard)
    assert dashboard["_record"]["active"] and not dashboard["_record"]["dataset"]
    folder = dashboard["_record"]["session_dir"]
    dashboard["_on_camera_frame"]({"new": road})
    assert dashboard["car"].throttle > 0
    for _ in range(4):
        now += .05
        dashboard["_on_camera_frame"]({"new": red})
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == dashboard["car"].steering == 0
    assert "red_zone" in dashboard["mode_status"].value
    assert not dashboard["_record"]["active"]
    assert list(folder.glob("stop_red_zone_*.jpg"))
    with (folder / "telemetry.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert rows[0]["live_build"] == dashboard["LIVE_BUILD"]
    assert rows[-1]["edge_source"] == "red_zone"
    dashboard["_on_camera_frame"]({"new": road})
    assert dashboard["car"].throttle == 0
    dashboard["auto_record_toggle"].value = False
    enter_auto(dashboard)
    assert not dashboard["_record"]["active"]
    now += .05
    dashboard["_on_camera_frame"]({"new": red})
    assert dashboard["car"].throttle == 0


def test_sign_mode_is_opt_in_limited_and_forgets_turns_on_stop(dashboard, monkeypatch):
    from runtime.jet5_lane import JET5_LANE_SHA256
    from runtime.jet5_signs import Panel

    candidate = dashboard["registry"].candidate
    candidate.manifest["model_id"] = "mobilenet_v3_small"
    candidate.identity["onnx_sha256"] = JET5_LANE_SHA256
    dashboard["_load_selected_model"]()
    toggle = dashboard["follow_signs_toggle"]
    assert not toggle.value and not toggle.disabled
    toggle.value = True
    dashboard["lane_assist_toggle"].value = False
    dashboard["_set_mode"]("AUTO")
    assert dashboard["_state"]["mode"] == "STOP"
    dashboard["lane_assist_toggle"].value = True
    clock = types.SimpleNamespace(**vars(time))
    now = time.monotonic()
    clock.monotonic = lambda: now
    monkeypatch.setitem(dashboard, "time", clock)
    monkeypatch.setattr("runtime.jet5_signs.read_panels", lambda f: [Panel("left", 502, 109, 88, 90)])
    enter_auto(dashboard)
    assert toggle.disabled
    folder = dashboard["_record"]["session_dir"]
    for _ in range(9):
        now += .1
        emit_frame(dashboard)
        assert 0. < dashboard["car"].throttle <= .12
    assert dashboard["car"].steering < -.5
    assert dashboard["_state"]["telemetry"]["raw_model_steering"] == .35
    dashboard["_set_mode"]("STOP")
    assert dashboard["car"].throttle == 0
    with (folder / "telemetry.csv").open() as stream:
        row = list(csv.DictReader(stream))[-1]
    assert row["sign_direction"] == "left" and row["sign_stage"] == "turn"
    assert row["turn_entry"] == "near" and float(row["sign_age_ms"]) > 0
    assert row["border_across_exit"] == "False"
    assert float(row["turn_request"]) < -.5
    assert dashboard["_lane_assist"] is None
    enter_auto(dashboard)
    assert dashboard["_lane_assist"].signs.direction == ""
    for _ in range(15):
        now += .1
        emit_frame(dashboard)
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == 0
    assert "turn_unverified" in dashboard["mode_status"].value


def test_auto_keeps_recording_csv_when_codecs_fail(dashboard, monkeypatch):
    enter_auto(dashboard)
    entered = threading.Event()
    release = threading.Event()
    codecs = []

    def unavailable(path, codec, fps, size):
        entered.set()
        codecs.append(codec)
        assert release.wait(3.)
        return types.SimpleNamespace(isOpened=lambda: False, release=lambda: None)

    monkeypatch.setattr(cv2, "VideoWriter", unavailable)
    try:
        dashboard["_start_recording"]()
        assert entered.wait(1.)
        dashboard["_on_camera_frame"]({"new": dashboard["test_frame"]})
        assert dashboard["car"].throttle > 0
    finally:
        release.set()
    dashboard["_set_mode"]("STOP")
    assert dashboard["car"].throttle == 0
    assert len(set(codecs)) == 2
    path = dashboard["_record"]["session_dir"] / "telemetry.csv"
    with path.open() as stream:
        assert next(csv.DictReader(stream))["control_mode"] == "AUTO"
    assert "CSV" in dashboard["record_status"].value


@pytest.mark.parametrize("dashboard", [dict(model_id="pilotnet", policy_mode="shadow",
                                          policy=FakeThrottlePolicy())], indirect=True)
def test_steering_rate_trial_is_stop_only_and_is_saved(dashboard):
    selector = dashboard["steering_rate_selector"]
    controller = dashboard["drive_controller"]
    assert not selector.disabled
    assert selector.value == controller.steering_rate_limit == 2.40
    selector.value = 3.00
    assert controller.steering_rate_limit == 3.00
    assert dashboard["car"].throttle == 0.0

    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    assert selector.disabled
    selector.value = 2.40
    assert selector.value == controller.steering_rate_limit == 3.00
    settings = dashboard["_benchmark_run"].metadata["settings"]
    assert settings["steering_rate_limit"] == settings["controller"]["steering_rate_limit"] == 3.00

    dashboard["_set_mode"]("STOP")
    assert not selector.disabled
    dashboard["_load_selected_model"]()
    assert selector.disabled
    assert selector.value == controller.steering_rate_limit == 2.40


@pytest.mark.parametrize("dashboard", [dict(model_id="pilotnet", policy_mode="shadow",
                                          policy=FakeThrottlePolicy(supported=False))], indirect=True)
def test_shadow_floor_presets_apply_in_stop_and_record_actual_limits(dashboard):
    preset = dashboard["shadow_floor_preset"]
    assert [value for _, value in preset.options] == [0.60, 0.65, 0.70, 0.75, 0.80, 0.85]
    assert dashboard["auto_max_throttle"].value == 0.0
    preset.value = 0.75
    dashboard["_apply_shadow_floor"]()
    assert dashboard["auto_min_throttle"].value == 0.75
    assert dashboard["auto_max_throttle"].value == 1.0
    assert dashboard["car"].throttle == 0.0

    dashboard["_set_mode"]("AUTO")
    assert preset.disabled
    preset.value = 0.85
    dashboard["_apply_shadow_floor"]()
    assert dashboard["auto_min_throttle"].value == 0.75
    dashboard["_start_benchmark"]()
    settings = dashboard["_benchmark_run"].metadata["settings"]
    assert (settings["min_throttle"], settings["max_throttle"]) == (0.75, 1.0)
    assert settings["throttle_policy"]["mode"] == "shadow"
    emit_frame(dashboard)
    assert dashboard["_state"]["mode"] == "AUTO"
    assert dashboard["car"].throttle >= 0.75


def test_camera_calibration_persists_measurement_and_records_it_in_benchmark(dashboard):
    samples = iter(range(8))
    camera_module = types.SimpleNamespace(
        MIN_CALIBRATION_SAMPLES=8,
        find_corners=lambda frame: np.full((54, 1, 2), 8.0 * next(samples)),
        calibrate=lambda corners, size, mm: {"schema_version": 1, "image_size": list(size),
                                             "square_size_mm": mm, "sample_count": len(corners),
                                             "reprojection_error_px": 0.25},
        measure=lambda frame, calibration: {"pitch_deg": 18.0, "roll_deg": -2.0,
                                            "reprojection_error_px": 0.30},
    )
    dashboard["_camera_alignment_module"] = camera_module
    dashboard["_state"]["last_raw_frame"] = dashboard["test_frame"]
    for _ in range(8):
        dashboard["_camera_operation"](dashboard["_capture_camera_sample"])
    dashboard["_camera_operation"](dashboard["_calibrate_camera"])
    dashboard["_camera_operation"](dashboard["_measure_camera_pose"])
    path = dashboard["RECORDS_ROOT"] / "camera_alignment"
    assert (path / "intrinsics.json").is_file()

    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    settings = dashboard["_benchmark_run"].metadata["settings"]
    measured = settings["camera_alignment"]
    assert (measured["pitch_deg"], measured["roll_deg"]) == (18.0, -2.0)
    assert measured["calibration_id"]
    assert (dashboard["RECORDS_ROOT"] / measured["snapshot"]).is_file()
    dashboard["_camera_operation"](lambda frame: pytest.fail("Camera work started while AUTO"))


def emit_frame(namespace):
    namespace["_on_camera_frame"]({"new": namespace["test_frame"].copy()})


def prepare_backup(dashboard):
    from runtime.jet5_lane import JET5_LANE_SHA256
    candidate = dashboard["registry"].candidate
    candidate.manifest["model_id"] = "mobilenet_v3_small"
    candidate.identity["onnx_sha256"] = JET5_LANE_SHA256
    dashboard["_load_selected_model"]()
    dashboard["auto_max_throttle"].value = .12
    dashboard["_state"]["neutral_since"] -= 1.
    emit_frame(dashboard)
    assert dashboard["btn_backup"].disabled and not dashboard["rear_clear"].disabled


def test_jet5_backup_one_shot_needs_clearance_and_fresh_frames(dashboard, monkeypatch):
    d = dashboard
    clock = types.SimpleNamespace(**vars(time))
    now = time.monotonic()
    clock.monotonic = lambda: now
    monkeypatch.setitem(d, "time", clock)
    prepare_backup(d)
    assert not d["_set_mode"]("BACKUP")
    d["rear_clear"].value = True
    now += 3.1
    emit_frame(d)
    assert not d["_set_mode"]("BACKUP")
    d["rear_clear"].value = True
    now += .2
    assert not d["_set_mode"]("BACKUP")
    emit_frame(d)
    d["rear_clear"].value = True
    d["auto_max_throttle"].value = 0.
    assert not d["_set_mode"]("BACKUP")
    d["auto_max_throttle"].value = .12
    d["rear_clear"].value = True
    d["btn_backup"].click()
    assert d["_state"]["mode"] == "BACKUP"
    assert d["car"].throttle == 0 and not d["rear_clear"].value
    assert d["_record"]["active"] and not d["_record"]["dataset"]
    folder = d["_record"]["session_dir"]
    for _ in range(4):
        now += .10
        emit_frame(d)
        assert d["car"].steering == 0 and d["car"].throttle == -.10
    now += .06
    emit_frame(d)
    assert d["car"].throttle == 0 and d["_state"]["mode"] == "STOP"
    assert not d["_set_mode"]("AUTO")
    now += 1.
    emit_frame(d)
    assert not d["_set_mode"]("BACKUP")
    assert not d["_record"]["active"]
    with (folder/"telemetry.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert rows and all(row["control_mode"] == "BACKUP" and
                        float(row["throttle_normalized"]) == -.1 for row in rows)


@pytest.mark.parametrize("cancel", ["STOP", "AUTO", "MANUAL", "slider", "lost_camera"])
def test_jet5_backup_interlocks_neutralize_motor(dashboard, cancel):
    d = dashboard
    prepare_backup(d)
    d["auto_record_toggle"].value = False
    d["rear_clear"].value = True
    assert d["_set_mode"]("BACKUP")
    emit_frame(d)
    assert d["car"].throttle == -.1
    if cancel == "lost_camera":
        deadline = time.monotonic()+.6
        while d["car"].throttle and time.monotonic() < deadline:
            time.sleep(.01)
    elif cancel == "slider":
        d["auto_max_throttle"].value = 0.
        emit_frame(d)
    else:
        d["_set_mode"](cancel)
    assert d["_state"]["mode"] == "STOP"
    assert d["car"].throttle == d["car"].steering == 0
    emit_frame(d)
    assert d["car"].throttle == 0 and d["btn_backup"].disabled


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


def test_repeated_stop_reasserts_neutral_even_after_trait_is_zero(dashboard):
    car = dashboard["car"]
    assert car.throttle == 0
    car.throttle_motor = types.SimpleNamespace(throttle=.12)
    car.commands.clear()
    dashboard["_set_mode"]("STOP")
    assert car.commands[0] == ("throttle", 0.)
    assert car.throttle_motor.throttle == 0


def test_failed_neutral_write_cannot_leave_auto_armed(dashboard):
    class BrokenMotor:
        def __setattr__(self, name, value):
            raise OSError("I2C disconnected")

    car = dashboard["car"]
    car.throttle_motor = BrokenMotor()
    try:
        with pytest.raises(OSError):
            dashboard["_set_mode"]("AUTO")
        assert dashboard["_state"]["mode"] == "STOP"
        assert car.throttle == 0
    finally:
        del car.throttle_motor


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


@pytest.mark.parametrize("mode, collection, expected_loads", [
    ("off", False, 0), ("shadow", False, 1), ("active", False, 1), ("active", True, 0),
])
def test_policy_setup_is_opt_in_and_collection_stays_independent(tmp_path, monkeypatch, mode,
                                                              collection, expected_loads):
    calls = []
    policy = FakeThrottlePolicy()
    class Loader:
        @staticmethod
        def load(path):
            calls.append(path)
            return policy
    monkeypatch.setitem(sys.modules, "runtime.throttle_policy", types.SimpleNamespace(ThrottlePolicy=Loader))
    namespace = {"PROJECT_ROOT": tmp_path, "COLLECTION_ONLY": collection}
    exec(compile(model_source(mode), "policy_model_setup", "exec"), namespace)
    assert len(calls) == expected_loads
    if calls:
        assert calls == [tmp_path / "models" / "throttle_policy.json"]
        assert namespace["throttle_policy"] is policy
    else:
        assert namespace["throttle_policy"] is None


def test_policy_setup_failure_stops_existing_dashboard_before_raising(dashboard, monkeypatch):
    enter_auto(dashboard)
    emit_frame(dashboard)
    assert dashboard["car"].throttle > 0
    class Loader:
        @staticmethod
        def load(path):
            raise ValueError("Synthetic invalid policy")
    monkeypatch.setitem(sys.modules, "runtime.throttle_policy", types.SimpleNamespace(ThrottlePolicy=Loader))
    with pytest.raises(ValueError, match="invalid policy"):
        exec(compile(model_source("active"), "invalid_policy_model_setup", "exec"), dashboard)
    assert dashboard["car"].throttle == 0
    assert dashboard["_state"]["shutdown"]
    emit_frame(dashboard)
    assert dashboard["car"].throttle == 0


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "off", "model_id": "pilotnet", "policy": FakeThrottlePolicy()},
    {"policy_mode": "shadow", "model_id": "pilotnet", "policy": FakeThrottlePolicy()},
    {"policy_mode": "active", "model_id": "mobilenet_v3_small", "policy": FakeThrottlePolicy()},
], indirect=True)
def test_shadow_and_non_pilot_policy_preserve_exact_baseline(dashboard):
    enter_auto(dashboard)
    expected = AdaptiveDriveController(min_throttle=0.0, max_throttle=0.0, steering_rate_limit=2.4)
    expected.set_throttle_limits(0.20, 0.30)
    baseline = expected.update(0.35, dt=1 / 30)
    emit_frame(dashboard)
    assert dashboard["car"].steering == baseline.steering
    assert dashboard["car"].throttle == baseline.throttle
    telemetry = dashboard["_state"]["telemetry"]
    expected_mode = "shadow" if dashboard["THROTTLE_POLICY_MODE"] == "shadow" else "off"
    assert telemetry["rl_mode"] == expected_mode
    assert telemetry["rl_risk_applied"] == 0.0
    assert len(dashboard["throttle_policy"].calls) == int(expected_mode == "shadow")
    assert expected_mode in dashboard["throttle_policy_status"].value


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy()},
], indirect=True)
def test_active_policy_uses_previous_applied_state_resets_and_is_snapshotted(dashboard):
    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    emit_frame(dashboard)
    policy = dashboard["throttle_policy"]
    assert policy.calls[0][:4] == (0.35, None, 0.0, 0.0)
    assert dashboard["car"].throttle == 0.20
    first_applied = (dashboard["car"].steering, dashboard["car"].throttle)
    emit_frame(dashboard)
    assert policy.calls[1][1:4] == (0.35,) + first_applied
    # Editing the setup global alone must not live-toggle the dashboard.
    dashboard["THROTTLE_POLICY_MODE"] = "off"
    emit_frame(dashboard)
    assert dashboard["_state"]["telemetry"]["rl_mode"] == "active"
    assert dashboard["_state"]["telemetry"]["rl_risk_applied"] == 1.0
    assert run.metadata["settings"]["throttle_policy"]["mode"] == "active"
    assert run.metadata["settings"]["throttle_policy"]["sha256"] == "synthetic-policy"
    dashboard["_set_mode"]("STOP", "test_policy_reset")
    with (run.run_dir / "frames.csv").open(newline="", encoding="utf8") as handle:
        extra = json.loads(next(csv.DictReader(handle))["extra_json"])
    assert extra["rl_mode"] == "active"
    assert extra["raw_model_steering"] == 0.35
    assert "filtered_model_steering" in extra and "target_throttle" in extra
    enter_auto(dashboard)
    emit_frame(dashboard)
    assert policy.calls[-1][1:4] == (None, 0.0, 0.0)


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy(risk=0.0)},
], indirect=True)
def test_benchmark_marks_frames_when_fps_limits_applied_throttle(dashboard, monkeypatch):
    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    monkeypatch.setattr(dashboard["drive_controller"], "update", lambda *args, **kwargs:
                        types.SimpleNamespace(steering=0.2, throttle=0.25, target_throttle=0.25,
                                              curve_demand=0.1, instability=0.0))
    monkeypatch.setitem(dashboard, "LOW_CONTROL_FPS", 0.0)
    emit_frame(dashboard)
    monkeypatch.setitem(dashboard, "LOW_CONTROL_FPS", 1000.0)
    emit_frame(dashboard)
    dashboard["_set_mode"]("STOP", "completed")

    with (run.run_dir / "frames.csv").open(newline="", encoding="utf8") as handle:
        normal, limited = list(csv.DictReader(handle))
    assert float(normal["throttle"]) == pytest.approx(0.25)
    assert float(limited["throttle"]) == pytest.approx(0.20)
    assert json.loads(normal["extra_json"])["low_control_fps"] is False
    assert json.loads(limited["extra_json"])["low_control_fps"] is True


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy(supported=False)},
], indirect=True)
def test_active_limit_mismatch_stops_but_zero_throttle_warmup_is_allowed(dashboard):
    dashboard["_set_mode"]("AUTO")
    emit_frame(dashboard)
    assert dashboard["_state"]["mode"] == "AUTO"
    assert dashboard["car"].throttle == 0
    assert dashboard["throttle_policy"].calls == []
    dashboard["auto_max_throttle"].value = 0.30
    dashboard["auto_min_throttle"].value = 0.20
    emit_frame(dashboard)
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == 0
    assert "giới hạn" in dashboard["throttle_policy_status"].value.lower()


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy(risk=None)},
], indirect=True)
def test_unsupported_policy_state_falls_back_and_logs_baseline(dashboard):
    enter_auto(dashboard)
    emit_frame(dashboard)
    telemetry = dashboard["_state"]["telemetry"]
    assert dashboard["_state"]["mode"] == "AUTO"
    assert telemetry["rl_status"] == "unsupported_state"
    assert telemetry["rl_risk_recommendation"] is None
    assert telemetry["rl_risk_applied"] == 0
    assert "unsupported" in dashboard["throttle_policy_status"].value


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy()},
], indirect=True)
def test_active_policy_cannot_apply_after_stop_during_prediction(dashboard):
    enter_auto(dashboard)
    backend, callback = blocked_callback(dashboard)
    try:
        dashboard["_set_mode"]("STOP", "test_policy_obsolete_prediction")
        dashboard["car"].commands.clear()
    finally:
        release_callback(backend, callback)
    assert dashboard["throttle_policy"].calls == []
    assert all(value == 0 for _, value in dashboard["car"].commands)


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy()},
], indirect=True)
def test_policy_observes_safety_overridden_commands_and_visible_training_limits(dashboard, monkeypatch):
    assert "min 0.200" in dashboard["throttle_policy_status"].value
    assert "max 0.300" in dashboard["throttle_policy_status"].value
    enter_auto(dashboard)
    monkeypatch.setattr(dashboard["drive_controller"], "update", lambda *args, **kwargs:
                        types.SimpleNamespace(steering=0.5, throttle=0.25, target_throttle=0.25,
                                              curve_demand=0.4, instability=1.0))
    dashboard["_state"]["instability_count"] = dashboard["MODEL_INSTABILITY_STOP_FRAMES"] - 1
    emit_frame(dashboard)
    assert dashboard["_state"]["safety_stop"]
    assert dashboard["car"].throttle == dashboard["car"].steering == 0
    emit_frame(dashboard)
    assert dashboard["throttle_policy"].calls[-1][2:4] == (0.0, 0.0)


@pytest.mark.parametrize("dashboard", [
    {"policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy(risk=value)}
    for value in (float("nan"), -0.1, 1.1, True)
], indirect=True)
def test_invalid_policy_recommendation_fails_stopped(dashboard):
    enter_auto(dashboard)
    emit_frame(dashboard)
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == dashboard["car"].steering == 0


@pytest.mark.parametrize("dashboard", [
    {"benchmark_live_summary": False},
    {"benchmark_live_summary": True},
], indirect=True)
def test_live_stats_can_be_disabled_without_losing_the_benchmark_log(dashboard, monkeypatch):
    enter_auto(dashboard)
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    calls = []
    original = run.live_summary

    def summary():
        calls.append(1)
        return original()

    monkeypatch.setattr(run, "live_summary", summary)
    emit_frame(dashboard)
    enabled = dashboard["BENCHMARK_LIVE_SUMMARY"]
    assert len(calls) == int(enabled)
    assert run.metadata["settings"]["benchmark_live_summary"] == enabled
    dashboard["_set_mode"]("STOP", "test")
    assert dashboard["_benchmark_last_summary"]["frame_count"] == 1

@pytest.mark.parametrize("dashboard", [{
    "policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy(risk=.65),
    "learner": FakeOnCarLearner(),
}], indirect=True)
def test_on_car_trial_is_armed_while_stopped_and_contact_saves_after_stop(dashboard):
    learner = dashboard["on_car_learner"]
    dashboard["auto_min_throttle"].value = .20
    dashboard["auto_max_throttle"].value = .30
    dashboard["benchmark_observed"].value = True
    dashboard["_prepare_on_car_trial"]()
    assert len(learner.chosen) == 1
    enter_auto(dashboard)
    dashboard["test_backend"].predict = lambda _: {"steering": 0.}
    emit_frame(dashboard)
    assert dashboard["_state"]["telemetry"]["rl_risk_applied"] == .65
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    assert run.metadata["settings"]["on_car_learning"]["profile"] == "straight_plus"
    dashboard["_state"]["control_fps"] = 30.
    emit_frame(dashboard)
    assert dashboard["_state"]["telemetry"]["rl_risk_applied"] == .10
    assert learner.records == []
    dashboard["_benchmark_event"]("line_contact")
    assert dashboard["_state"]["mode"] == "STOP"
    assert dashboard["car"].throttle == 0.
    assert len(learner.records) == 1 and learner.records[0][3]["line_contacts"] == 1


@pytest.mark.parametrize("dashboard", [{
    "policy_mode": "active", "model_id": "pilotnet", "policy": FakeThrottlePolicy(risk=.65),
    "learner": FakeOnCarLearner(),
}], indirect=True)
def test_on_car_trial_refuses_moving_arm_and_invalidates_changed_limits(dashboard):
    learner = dashboard["on_car_learner"]
    dashboard["auto_min_throttle"].value = .20
    dashboard["auto_max_throttle"].value = .35
    dashboard["benchmark_observed"].value = True
    dashboard["_prepare_on_car_trial"]()
    enter_auto(dashboard)
    dashboard["_prepare_on_car_trial"]()
    assert len(learner.chosen) == 1
    dashboard["_start_benchmark"]()
    run = dashboard["_benchmark_run"]
    assert "on_car_learning" not in run.metadata["settings"]
    dashboard["_set_mode"]("STOP", "completed")
    assert learner.records == []
