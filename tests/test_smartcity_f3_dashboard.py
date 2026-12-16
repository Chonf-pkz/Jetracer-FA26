import json
from pathlib import Path

import pytest

from tools.build_f3_dashboard import load_recording, render_dashboard
from tools.f2_dashboard import f3_live_state, live_map_id


MAP = Path(__file__).resolve().parents[1] / "tools" / "f2_recorded_map.json"


def test_f3_builds_scrollable_playback_from_existing_f2_recording():
    recording = load_recording(MAP)
    assert len(recording["trajectory"]) > 1
    assert not recording["timed"]
    assert recording["trajectory"][0][3] is None
    rendered = render_dashboard(dict(recording, source="literal </script> tag"))
    assert "__F3_RECORDING__" not in rendered
    assert "literal </script> tag" not in rendered
    embedded = rendered.split('<script id="recording" type="application/json">', 1)[1].split("</script>", 1)[0]
    assert json.loads(embedded)["source"] == "literal </script> tag"


def test_timed_replay_requires_matching_map_trajectory(tmp_path):
    map_path = tmp_path / "recorded.json"
    payload = json.loads(MAP.read_text(encoding="utf-8"))
    payload["path"] = [[0, 0], [1, 2]]
    map_path.write_text(json.dumps(payload), encoding="utf-8")
    csv = tmp_path / "f2.csv"
    fields = "bag_s,map_x_m,map_y_m,map_yaw_deg\n"
    csv.write_text(fields + "0.2,0,0,10\n1.5,1,2,20\n", encoding="utf-8")
    recording = load_recording(map_path, csv)
    assert recording["timed"]
    assert recording["trajectory"][1] == [1.5, 1, 2, 20]
    assert recording["map_id"] == load_recording(map_path)["map_id"]
    csv.write_text(fields + "0.2,0,0,10\n1.5,2,2,20\n", encoding="utf-8")
    with pytest.raises(ValueError, match="do not match this F2 map"):
        load_recording(map_path, csv)


def test_live_grid_and_pose_can_become_stale_independently():
    identity = live_map_id("ros-a", "http://jetson:31000/")
    grid = {"rev": 2}
    sample = (identity, grid, 100.0, 15.0)

    initial = f3_live_state(sample, identity, "", "", 100.2, 15.2, lambda: (1.0, -0.5, 0.3))
    assert initial == {"map_id": identity, "grid": grid, "map_status": "fresh", "pose": (1.0, -0.5, 0.3)}

    no_tf = f3_live_state(sample, identity, "2", identity, 100.5, 15.5, lambda: None)
    assert no_tf == {"map_id": identity, "grid": None, "map_status": "fresh", "pose": None}

    stale_grid = f3_live_state(sample, identity, "2", identity, 106.1, 15.5, lambda: (0, 0, 0))
    assert stale_grid["map_status"] == "stale"
    assert stale_grid["pose"] == (0, 0, 0)
    stalled_clock = f3_live_state(sample, identity, "2", identity, 100.0, 21.1, lambda: None)
    assert stalled_clock["map_status"] == "stale"


def test_live_grid_from_old_slam_process_is_never_paired_with_new_pose():
    first = live_map_id("ros-a", "http://jetson:31000/")
    second = live_map_id("ros-a", "http://jetson:32000/")
    assert first != second
    assert second != live_map_id("ros-b", "http://jetson:32000/")
    assert live_map_id("", "http://jetson:32000/") is None
    grid = {"rev": 1}

    def unexpected_pose():
        pytest.fail("queried TF before a map arrived for this SLAM process")

    for current in (second, None):
        result = f3_live_state((first, grid, 100, 15), current, "1", first, 100.2, 15.2, unexpected_pose)
        assert result == {"map_id": current, "grid": None, "map_status": "waiting", "pose": None}

    new_grid = f3_live_state((second, grid, 100.2, 15.2), second, "1", first, 100.2, 15.2, lambda: (0, 0, 0))
    assert new_grid["grid"] == grid
    assert new_grid["map_status"] == "fresh"
