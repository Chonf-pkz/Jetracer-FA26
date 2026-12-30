"""Run every V10 notebook safety test again on the generated V13.2 notebook."""
import json
from pathlib import Path

import pytest

import test_notebook_safety as v10
from test_notebook_safety import *  # noqa: F401,F403 - collects its tests and fixtures


NOTEBOOK = Path(__file__).resolve().parents[1] / "live_inference_v13_2.ipynb"


def cell(marker):
    notebook = json.loads(NOTEBOOK.read_text(encoding="utf-8"))
    found = ["".join(c["source"]) for c in notebook["cells"] if marker in "".join(c["source"])]
    assert len(found) == 1
    return found[0]


@pytest.fixture(autouse=True)
def use_v13_2(monkeypatch):
    # The label is the only expected difference checked literally by a V10 test.
    source = cell("def _on_camera_frame").replace("Jet5 V13.2", "Jet5 V10")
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
    assert type(assist).__name__ == "Jet5LaneAssistV13_2"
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
    assert {"v12_mode", "corner_z_m", "turn_clearance_m", "reverse_count", "v12_event", "gear", "look_mode", "look_why",
            "look_count", "look_moved_m", "sign_z_m", "found_by"} <= set(rows[0])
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


def test_v13_2_names_and_version_check():
    source = cell("def _load_selected_model")
    assert 'ASSIST_VERSION != "13.2"' in source and "V11" not in source
    assert 'LIVE_BUILD = "LIVE_JET5_SIGNS_13_2"' in cell("LIVE_BUILD =")


def test_only_the_expected_lines_differ_from_v13_1():
    old = json.loads((NOTEBOOK.parent/"live_inference_v13_1.ipynb").read_text(encoding="utf-8"))
    new = json.loads(NOTEBOOK.read_text(encoding="utf-8"))
    assert len(old["cells"]) == len(new["cells"])
    a = [line for c in old["cells"] for line in "".join(c["source"]).splitlines()]
    b = [line for c in new["cells"] for line in "".join(c["source"]).splitlines()]
    gone = [line for line in a if line not in set(b)]
    added = [line for line in b if line not in set(a)]
    assert all("13" in line for line in gone)
    assert all("13" in line for line in added) and len(gone) == len(added) < 20


def test_sign_mode_is_opt_in_limited_and_forgets_turns_on_stop(dashboard, monkeypatch, tmp_path):
    # Its last step wants a stop at once when the corner is lost: V13 without the search.
    path = tmp_path/"off.json"
    path.write_text('{"search_enabled": false}')
    monkeypatch.setenv("JET5_V13_CONFIG", str(path))
    v10.test_sign_mode_is_opt_in_limited_and_forgets_turns_on_stop(dashboard, monkeypatch)


def test_search_reverses_in_auto_and_then_stops(dashboard, monkeypatch):
    """The sign stays, no opening is ever drawn: nudges, then STOP with a reason."""
    from runtime.jet5_lane import JET5_LANE_SHA256
    from runtime.jet5_signs import Panel
    candidate = dashboard["registry"].candidate
    candidate.manifest["model_id"] = "mobilenet_v3_small"
    candidate.identity["onnx_sha256"] = JET5_LANE_SHA256
    dashboard["_load_selected_model"]()
    clock = v10.types.SimpleNamespace(**vars(v10.time))
    now = [v10.time.monotonic()]
    clock.monotonic = lambda: now[0]
    monkeypatch.setitem(dashboard, "time", clock)
    shown = [Panel("left", 502, 109, 88, 90)]
    monkeypatch.setattr("runtime.jet5_signs.read_panels", lambda f: list(shown))
    dashboard["follow_signs_toggle"].value = True
    v10.enter_auto(dashboard)
    assist, folder = dashboard["_lane_assist"], dashboard["_record"]["session_dir"]
    monkeypatch.setattr("runtime.jet5_lane_v12.LightGateV12.update", lambda *a, **k: False)
    throttles = []
    for k in range(600):
        now[0] += .1
        v10.emit_frame(dashboard)
        throttles.append(dashboard["car"].throttle)
        if k == 8:
            shown.clear()
            assist.signs.odo = 1.
        if dashboard["_state"]["mode"] == "STOP":
            break
    assert dashboard["_state"]["mode"] == "STOP" and dashboard["car"].throttle == 0
    assert min(throttles) == -.10 and max(throttles) <= .12
    assert all(a*b >= 0 for a, b in zip(throttles, throttles[1:]))
    with (folder / "telemetry.csv").open() as stream:
        rows = list(v10.csv.DictReader(stream))
    assert {"neutral", "back", "settle"} <= {r["look_mode"] for r in rows}
    assert assist.stop_reason == "opening_not_found"


def test_no_entry_pictures_of_the_car_keep_auto_running(dashboard, monkeypatch):
    """The real pictures of run 202201 through the real camera callback. V13 stopped here."""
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
    start, assist = now[0], dashboard["_lane_assist"]
    for path in sorted((Path(__file__).parent/"data/ban_202201").glob("*.jpg")):
        now[0] = start+.1+int(path.stem)/1000.
        dashboard["_on_camera_frame"]({"new": v10.cv2.imread(str(path))})
        assert dashboard["_state"]["mode"] == "AUTO" and dashboard["car"].throttle > 0
    assert (assist.signs.order, assist.signs.order_from) == ("right", "no_entry")
