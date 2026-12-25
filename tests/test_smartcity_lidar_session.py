import json
import time
import subprocess
from pathlib import Path
from unittest.mock import Mock

import pytest


@pytest.fixture
def session(tmp_path, monkeypatch):
    from tools.lidar_session import LidarSession

    (tmp_path / "decision_node.py").touch()
    ws = tmp_path / "catkin_ws"
    (ws / "devel").mkdir(parents=True)
    (ws / "devel" / "setup.bash").touch()
    session = LidarSession(tmp_path, ws)
    monkeypatch.setattr(session, "_query", Mock(return_value=""))
    monkeypatch.setattr(session, "_start", Mock(return_value=Mock(poll=Mock(return_value=None))))
    return session


def test_started_stack_uses_only_slam_once(session):
    session.start_ros()
    session.start_ros()
    session._start.assert_called_once_with("slam", ["roslaunch", "jetracer", "slam.launch"])


def test_flat_jetson_deployment_takes_priority_over_old_tools_directory(tmp_path):
    from tools.lidar_session import LidarSession

    (tmp_path / "decision_node.py").touch()
    (tmp_path / "tools").mkdir()
    (tmp_path / "tools" / "decision_node.py").touch()
    workspace = tmp_path / "catkin_ws"
    (workspace / "devel").mkdir(parents=True)
    (workspace / "devel" / "setup.bash").touch()

    session = LidarSession(tmp_path, workspace)
    assert session.node == tmp_path / "decision_node.py"

    notebook = json.loads((Path(__file__).resolve().parents[1] / "smartcity_f2.ipynb").read_text(encoding="utf-8"))
    source = "".join(line for cell in notebook["cells"] for line in cell.get("source", []))
    assert 'tools_dir = root if (root / "lidar_session.py").is_file() else root / "tools"' in source


def test_reuses_running_stack_and_refuses_partial_stack_with_camera(session):
    session._query.return_value = "/rosout\n/csi_cam_0\n/rplidarNode\n/jetracer\n"
    assert session.start_ros() == "existing"
    session._query.return_value = "/rosout\n/csi_cam_0\n"
    with pytest.raises(RuntimeError, match="csi_cam_0"):
        session.start_ros()
    session._start.assert_not_called()


def test_drive_requires_live_scan_and_no_other_controller(session):
    def query(args, **kwargs):
        if args[:2] == ["rosnode", "list"]:
            return "/jetracer\n/rplidarNode\n"
        if args[:2] == ["rostopic", "echo"]:
            raise subprocess.TimeoutExpired(args, 5)
        return "Type: geometry_msgs/Twist\nPublishers: None\nSubscribers:\n * /jetracer\n"

    session._query.side_effect = query
    with pytest.raises(RuntimeError, match="/scan"):
        session.start_decision(drive=True, duration=8)
    session._start.assert_not_called()

    session._query.side_effect = None
    session._query.return_value = "/jetracer\n/rplidarNode\n/smartcity_decision\n"
    with pytest.raises(RuntimeError, match="smartcity_decision"):
        session.start_decision(drive=True, duration=8)
    session._start.assert_not_called()


def test_shadow_never_passes_drive_and_drive_is_time_limited(session):
    def query(args):
        if args[:2] == ["rosnode", "list"]:
            return "/jetracer\n/rplidarNode\n"
        if args[:2] == ["rostopic", "info"]:
            return "Publishers: None\n"
        return "stamp:\n  secs: 42"

    session._query.side_effect = query
    session.start_decision(duration=8)
    argv = ["/usr/bin/python", str(session.node), "--gap", "--duration", "8"]
    session._start.assert_called_once_with("decision", argv)
    session.decision.poll.return_value = 0
    session.start_decision(drive=True, duration=8)
    session._start.assert_called_with("decision", argv + ["--drive"])


def test_drive_replaces_only_notebook_shadow_and_reports_mode(session, monkeypatch):
    def query(args):
        if args[:2] == ["rosnode", "list"]:
            return "/jetracer\n/rplidarNode\n"
        if args[:2] == ["rostopic", "info"]:
            return "Publishers: None\n"
        return "stamp:\n  secs: 42"

    session._query.side_effect = query
    session.start_decision(duration=60)
    shadow = session.decision
    stop = Mock()
    monkeypatch.setattr(session, "_stop", stop)
    assert "Quan sát" in session.status()

    session.start_decision(drive=True, duration=8)
    stop.assert_called_once_with(shadow)
    assert "Tự lái" in session.status()
    with pytest.raises(RuntimeError, match="Tự lái"):
        session.start_decision(drive=True, duration=8)
    assert session._start.call_count == 2


def test_speed_controls_write_a_run_config_without_changing_calibration(session):
    base = session.root / "smartcity_gap.json"
    original = {"cruise_speed": 0.20, "slow_speed": 0.20, "lidar_yaw_deg": 180}
    base.write_text(json.dumps(original), encoding="utf-8")
    assert session.gap_speeds() == (0.20, 0.20)
    session._query.return_value = "stamp:\n  secs: 42"

    session.start_decision(duration=8, speeds=(0.16, 0.12))
    argv = session._start.call_args.args[1]
    assert argv[-2] == "--config"
    values = json.loads(Path(argv[-1]).read_text(encoding="utf-8"))
    assert values == {"cruise_speed": 0.16, "slow_speed": 0.12, "lidar_yaw_deg": 180}
    assert json.loads(base.read_text(encoding="utf-8")) == original


def test_notebook_preserves_route_stop_and_refusal_after_exit(session):
    log = session.root / "decision.log"
    session.logs["decision"] = log
    session.decision = Mock(poll=Mock(return_value=0))
    log.write_text("stop         route_complete  free=-\nStopped. Log: decision.jsonl\n", encoding="utf-8")
    assert "Xe đã đến đích." in session.decision_status()
    session.decision.poll.return_value = 1
    log.write_text("Refused: route_start_mismatch: 3.56 m from the first point\n", encoding="utf-8")
    status = session.decision_status()
    assert "Xe ở xa điểm đầu" in status
    assert "3.56 m" in status


def test_080_drive_without_braking_file_uses_adaptive_trial(session):
    base = session.root / "smartcity_gap.json"
    base.write_text('{"cruise_speed": 0.20, "slow_speed": 0.15}', encoding="utf-8")
    session._query.side_effect = lambda args: {
        "list": "/jetracer\n/rplidarNode",
        "echo": "stamp:\n  secs: 42",
        "info": "Publishers: None\n",
    }[args[1]]
    with pytest.raises(ValueError, match="Ga thích ứng"):
        session.start_decision(drive=True, speeds=(0.80, 0.15))
    session._start.assert_not_called()
    session.start_decision(drive=True, speeds=(0.80, 0.15), adaptive_speed=True)
    argv = session._start.call_args.args[1]
    assert "--drive" in argv and "--adaptive-speed" in argv and "--braking-profile" not in argv
    assert json.loads(Path(argv[-1]).read_text(encoding="utf-8"))["cruise_speed"] == 0.80


def test_notebook_uses_direction_mode_for_the_saved_route(session):
    path = session.root / "logs" / "f2_route.json"
    path.parent.mkdir()
    path.touch()
    session._query.return_value = "stamp:\n  secs: 42"
    session.start_decision(route=True)
    argv = session._start.call_args.args[1]
    assert argv[-3:] == ["--route-file", str(path), "--route-direction"]


def test_notebook_can_plan_from_live_lidar_map_without_a_saved_route(session):
    session._query.return_value = "stamp:\n  secs: 42"
    session.start_decision(auto_route=True)
    argv = session._start.call_args.args[1]
    assert argv == ["/usr/bin/python", str(session.node), "--gap", "--duration", "8",
                    "--center", "--auto-route", "--default-turn", "straight", "--return-to-start"]
    with pytest.raises(ValueError, match="Chỉ chọn một chế độ tuyến"):
        session.start_decision(auto_route=True, route=True)


def test_relocalized_route_passes_the_saved_map_and_registration(session):
    logs = session.root / "logs"
    logs.mkdir()
    saved_map = logs / "f2_saved_map.json"
    registration = logs / "f2_registration.json"
    saved_map.touch()
    session._query.return_value = "stamp:\n  secs: 42"
    with pytest.raises(RuntimeError, match="định vị lại"):
        session.start_decision(saved_route=True)
    registration.touch()
    session.start_decision(saved_route=True)
    argv = session._start.call_args.args[1]
    assert argv[-5:] == ["--saved-map", str(saved_map), "--registration", str(registration), "--route-direction"]


@pytest.mark.parametrize("speeds", [(0.15, 0.20), (0.81, 0.15), (0.15, 0.0), (float("nan"), 0.12)])
def test_invalid_speeds_refused_before_starting_a_node(session, speeds):
    with pytest.raises(ValueError, match="tốc độ"):
        session.start_decision(drive=True, duration=8, speeds=speeds)
    session._start.assert_not_called()


def test_recover_adds_the_measured_tail_distance_and_is_off_by_default(session):
    from tools import lidar_session

    def query(args):
        if args[:2] == ["rosnode", "list"]:
            return "/jetracer\n/rplidarNode\n"
        if args[:2] == ["rostopic", "info"]:
            return "Publishers: None\n"
        return "stamp:\n  secs: 42"

    session._query.side_effect = query
    session.start_decision(drive=True, duration=8)
    assert "--recover" not in session._start.call_args.args[1]
    session.decision.poll.return_value = 0
    session.start_decision(drive=True, duration=8, recover=True)
    argv = session._start.call_args.args[1]
    assert argv[argv.index("--recover"):argv.index("--recover") + 3] == [
        "--recover", "--car-rear-m", str(lidar_session.MEASURED_CAR_REAR_M)]
    assert "--kturn" not in argv
    assert lidar_session.MEASURED_CAR_REAR_M == 0.157


def test_race_notebook_launches_directed_reverse_lap_without_legacy_recovery(session):
    from unittest.mock import patch

    session._query.return_value = "stamp:\n  secs: 42"
    path = session.root / "logs" / "race_course.json"
    with patch.object(session, "_race_setup", return_value=(path, {
            "phase": "official", "attempt": 2, "direction": "reverse"})):
        assert "chiều ngược" in session.race_preview("official", 2)
        session.start_decision(race=("official", 2, None))
    argv = session._start.call_args.args[1]
    assert argv[argv.index("--race-course"):] == [
        "--race-course", str(path), "--race-phase", "official", "--race-attempt", "2",
        "--race-direction", "reverse", "--car-rear-m", "0.157"]
    assert "--kturn" not in argv and "--recover" not in argv


def test_creep_speed_follows_the_notebook_slow_speed_down(session):
    base = session.node.with_name("smartcity_gap.json")
    base.write_text(json.dumps({"cruise_speed": 0.20, "slow_speed": 0.20, "creep_speed": 0.06, "lidar_yaw_deg": 180}),
                    encoding="utf-8")
    session._query.return_value = "stamp:\n  secs: 42"
    session.start_decision(duration=8, speeds=(0.16, 0.04))
    values = json.loads(Path(session._start.call_args.args[1][-1]).read_text(encoding="utf-8"))
    assert values["creep_speed"] == 0.04 and values["slow_speed"] == 0.04
    session.decision.poll.return_value = 0
    time.sleep(0.05)  # the config file is named by the clock; Windows ticks about every 15 ms
    session.start_decision(duration=8, speeds=(0.16, 0.12))
    values = json.loads(Path(session._start.call_args.args[1][-1]).read_text(encoding="utf-8"))
    assert values["creep_speed"] == 0.06


def test_gap_config_is_found_next_to_the_node_in_the_root_or_in_configs(tmp_path, monkeypatch):
    """The car keeps smartcity_gap.json flat in smartcity-f2/ while the notebook may run the node from tools/."""
    from tools.lidar_session import LidarSession

    (tmp_path / "tools").mkdir()
    (tmp_path / "tools" / "decision_node.py").touch()
    ws = tmp_path / "catkin_ws"
    (ws / "devel").mkdir(parents=True)
    (ws / "devel" / "setup.bash").touch()
    session = LidarSession(tmp_path, ws)
    with pytest.raises(RuntimeError, match="smartcity_gap.json"):
        session.gap_speeds()
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs" / "smartcity_gap.json").write_text(json.dumps({"cruise_speed": 0.1, "slow_speed": 0.05}))
    assert session.gap_speeds() == (0.1, 0.05)
    (tmp_path / "smartcity_gap.json").write_text(json.dumps({"cruise_speed": 0.2, "slow_speed": 0.1}))  # the car's own
    assert session.gap_speeds() == (0.2, 0.1)
    (tmp_path / "tools" / "smartcity_gap.json").write_text(json.dumps({"cruise_speed": 0.3, "slow_speed": 0.15}))
    assert session.gap_speeds() == (0.3, 0.15)  # next to the node still wins

