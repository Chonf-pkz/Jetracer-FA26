"""Run every V10 notebook safety test again on the generated V12 notebook."""
import json
from pathlib import Path

import pytest

import test_notebook_safety as v10
from test_notebook_safety import *  # noqa: F401,F403 - collects its tests and fixtures


NOTEBOOK = Path(__file__).resolve().parents[1] / "live_inference_v12.ipynb"


def cell(marker):
    notebook = json.loads(NOTEBOOK.read_text(encoding="utf-8"))
    found = ["".join(c["source"]) for c in notebook["cells"] if marker in "".join(c["source"])]
    assert len(found) == 1
    return found[0]


@pytest.fixture(autouse=True)
def use_v12(monkeypatch):
    # The label is the only expected difference checked literally by a V10 test.
    source = cell("def _on_camera_frame").replace("Jet5 V12", "Jet5 V10")
    monkeypatch.setattr(v10, "dashboard_source", lambda: source)


def start(dashboard, monkeypatch):
    from runtime.jet5_lane import JET5_LANE_SHA256
    candidate = dashboard["registry"].candidate
    candidate.manifest["model_id"] = "mobilenet_v3_small"
    candidate.identity["onnx_sha256"] = JET5_LANE_SHA256
    dashboard["_load_selected_model"]()
    clock = v10.types.SimpleNamespace(**vars(v10.time))
    now = [v10.time.monotonic()]
    clock.monotonic = lambda: now[0]
    monkeypatch.setitem(dashboard, "time", clock)
    dashboard["follow_signs_toggle"].value = True
    v10.enter_auto(dashboard)
    assist = dashboard["_lane_assist"]
    assert type(assist).__name__ == "Jet5LaneAssistV12"
    gear = [1]
    monkeypatch.setattr(type(assist), "gear", property(lambda self: gear[0]))

    def frames(count):
        out = []
        for _ in range(count):
            now[0] += .125
            dashboard["_on_camera_frame"]({"new": dashboard["test_frame"].copy()})
            out.append(dashboard["car"].throttle)
        return out
    return assist, gear, frames, now


def test_reverse_runs_inside_auto_and_is_logged(dashboard, monkeypatch):
    assist, gear, frames, _ = start(dashboard, monkeypatch)
    folder = dashboard["_record"]["session_dir"]
    assert frames(3)[-1] > 0
    gear[0] = 0
    assert set(frames(6)) == {0.}
    gear[0] = -1
    assert set(frames(4)) == {-.10}
    assert dashboard["_state"]["mode"] == "AUTO"
    gear[0] = 0
    assert set(frames(6)) == {0.}
    gear[0] = 1
    assert frames(2)[-1] > 0
    dashboard["_set_mode"]("STOP")
    assert dashboard["car"].throttle == 0
    with (folder / "telemetry.csv").open() as stream:
        rows = list(v10.csv.DictReader(stream))
    assert {"v12_mode", "corner_z_m", "turn_clearance_m", "reverse_count", "v12_event", "gear"} <= set(rows[0])
    assert {"-1", "0", "1"} <= {r["gear"] for r in rows}
    assert all(float(r["throttle_normalized"]) < 0 for r in rows if r["gear"] == "-1")


def test_stop_beats_reverse(dashboard, monkeypatch):
    _, gear, frames, _ = start(dashboard, monkeypatch)
    gear[0] = -1
    assert frames(2)[-1] < 0
    dashboard["_on_stop"](None)
    assert dashboard["car"].throttle == 0
    assert set(frames(5)) == {0.}


def test_red_light_and_low_limit_forbid_reverse(dashboard, monkeypatch):
    assist, gear, frames, _ = start(dashboard, monkeypatch)
    gear[0] = -1
    monkeypatch.setattr(assist.light, "update", lambda *a, **k: True)
    assert set(frames(4)) == {0.}
    monkeypatch.setattr(assist.light, "update", lambda *a, **k: False)
    assert frames(2)[-1] == -.10
    dashboard["auto_max_throttle"].value = .08
    assert all(t == 0 for t in frames(3))


def test_v12_names_and_version_check():
    source = cell("def _load_selected_model")
    assert "ASSIST_VERSION != 12" in source and "V11" not in source
    assert 'LIVE_BUILD = "LIVE_JET5_SIGNS_12"' in cell("LIVE_BUILD =")
