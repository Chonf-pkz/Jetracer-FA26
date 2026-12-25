"""Run every V10 notebook safety test again on the generated V11 notebook."""
import json
from pathlib import Path

import pytest

import test_notebook_safety as v10
from test_notebook_safety import *  # noqa: F401,F403 - collects its tests and fixtures


NOTEBOOK = Path(__file__).resolve().parents[1] / "live_inference_v11.ipynb"


def cell(marker):
    notebook = json.loads(NOTEBOOK.read_text(encoding="utf-8"))
    found = ["".join(c["source"]) for c in notebook["cells"] if marker in "".join(c["source"])]
    assert len(found) == 1
    return found[0]


@pytest.fixture(autouse=True)
def use_v11(monkeypatch):
    # The label is the only expected difference checked literally by a V10 test.
    source = cell("def _on_camera_frame").replace("Jet5 V11", "Jet5 V10")
    monkeypatch.setattr(v10, "dashboard_source", lambda: source)


def load_v11(dashboard, monkeypatch):
    from runtime.jet5_lane import JET5_LANE_SHA256
    candidate = dashboard["registry"].candidate
    candidate.manifest["model_id"] = "mobilenet_v3_small"
    candidate.identity["onnx_sha256"] = JET5_LANE_SHA256
    dashboard["_load_selected_model"]()
    clock = v10.types.SimpleNamespace(**vars(v10.time))
    now = [v10.time.monotonic()]
    clock.monotonic = lambda: now[0]
    monkeypatch.setitem(dashboard, "time", clock)
    return now


def test_red_light_locks_only_the_throttle_and_is_logged(dashboard, monkeypatch):
    now = load_v11(dashboard, monkeypatch)
    v10.enter_auto(dashboard)
    folder = dashboard["_record"]["session_dir"]
    assist = dashboard["_lane_assist"]
    assert type(assist).__name__ == "Jet5LaneAssistV11"
    held = [False]

    def update(frame, stamp, *args):
        assist.light.hold = held[0]
        assist.light.reason = "wait_red" if held[0] else "no_light"
        return held[0]
    monkeypatch.setattr(assist.light, "update", update)

    def frames(count):
        for _ in range(count):
            now[0] += .125
            dashboard["_on_camera_frame"]({"new": dashboard["test_frame"].copy()})
            yield dashboard["car"].throttle
    list(frames(3))
    assert dashboard["car"].throttle > 0
    held[0] = True
    assert all(t == 0 for t in frames(60))
    # The lock is not a STOP: AUTO, the watchdog and the recorder keep going.
    assert dashboard["_state"]["mode"] == "AUTO"
    assert dashboard["_state"]["telemetry"]["light_reason"] == "wait_red"
    held[0] = False
    assert next(frames(1)) > 0
    held[0] = True
    list(frames(1))
    dashboard["_set_mode"]("STOP")
    assert dashboard["car"].throttle == 0
    with (folder / "telemetry.csv").open() as stream:
        rows = list(v10.csv.DictReader(stream))
    assert {"center_source", "light_color", "light_state", "light_reason", "light_hold"} <= set(rows[0])
    assert {r["light_reason"] for r in rows} == {"no_light", "wait_red"}
    assert all(float(r["throttle_normalized"]) == 0 for r in rows if r["light_hold"] == "True")


def test_v11_names_and_version_check():
    source = cell("def _load_selected_model")
    assert "ASSIST_VERSION != 11" in source and "V10" not in source
    assert 'LIVE_BUILD = "LIVE_JET5_SIGNS_11"' in cell("LIVE_BUILD =")
