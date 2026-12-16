import json
import math
import socket
from pathlib import Path

import pytest

from runtime.gap_follow import GapFollower, load_config
from runtime.smartcity_route import RouteFollower, load_route
from runtime.smartcity_speed import validate_trial_speeds
from tests.test_smartcity_avoidance import ANGLE_MIN, INCREMENT, scan
from tools.decision_node import check_route_start
from tools.f2_dashboard import measurement, route_is_free


CONFIG = Path(__file__).resolve().parents[1] / "configs" / "smartcity_gap.json"


def call(follower, boxes=()):
    return follower.decide(ANGLE_MIN, INCREMENT, scan(boxes), 0.15, 12.0)


def test_adaptive_speed_uses_ceiling_on_clear_straight_and_slows_in_a_turn():
    config = load_config(str(CONFIG))
    follower = GapFollower(config, adaptive_speed=True)
    assert call(follower)["linear"] == pytest.approx(config["cruise_speed"])
    turn = follower.decide(ANGLE_MIN, INCREMENT, scan(), 0.15, 12.0, target_heading=35)
    assert turn["angular"] > 0
    assert config["slow_speed"] <= turn["linear"] < config["cruise_speed"]
    stop = call(follower, [(0.28, -0.10, 0.10)])
    assert (stop["linear"], stop["angular"]) == (0, 0)


def test_adaptive_speed_can_go_below_slow_speed_in_a_tight_gap():
    config = load_config(str(CONFIG))
    config.update(cruise_speed=0.30, slow_speed=0.15)
    far, near = [(0.70, -0.60, 0.60)], [(0.49, -0.60, 0.60)]
    adaptive = GapFollower(config, adaptive_speed=True)
    far_command = call(adaptive, far)
    near_command = call(adaptive, near)
    assert 0 < near_command["linear"] < far_command["linear"] < config["slow_speed"]
    assert call(GapFollower(config), near)["linear"] == config["slow_speed"]


def test_high_speed_respects_vehicle_braking_measurements(tmp_path):
    config = load_config(str(CONFIG))
    config.update(cruise_speed=0.80, slow_speed=0.15)
    path = tmp_path / "smartcity_braking.json"
    path.write_text(json.dumps({"vehicle": socket.gethostname(), "margin_m": 0.10,
                                "measurements": [[0.20, 0.45], [0.40, 0.65], [0.80, 1.20]]}),
                    encoding="utf-8")
    with pytest.raises(ValueError, match="braking_profile_out_of_range"):
        validate_trial_speeds(0.80, 0.15, True, path, 0.9)
    profile = validate_trial_speeds(0.80, 0.15, True, path, config["look_ahead_m"])
    follower = GapFollower(config, adaptive_speed=True, braking_profile=profile)
    assert call(follower)["linear"] == pytest.approx(0.80)
    assert call(follower, [(1.20, -0.6, 0.6)])["linear"] <= 0.40
    turn = follower.decide(ANGLE_MIN, INCREMENT, scan(), 0.15, 12.0, target_heading=35)
    assert turn["angular"] > 0 and turn["linear"] <= 0.15
    close = call(follower, [(0.50, -0.6, 0.6)])
    assert close["reason"] == "braking_clearance"
    assert close["linear"] == close["angular"] == 0.0


def test_uncalibrated_080_trial_waits_for_clear_scans_and_slows_on_loss_of_coverage():
    config = load_config(str(CONFIG))
    config.update(cruise_speed=0.80, slow_speed=0.15)
    assert validate_trial_speeds(0.80, 0.15, True) is None
    follower = GapFollower(config, adaptive_speed=True)
    commands = [call(follower)["linear"] for _ in range(8)]
    assert commands == pytest.approx([0.30, 0.30, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80])
    missing_front = [
        float("inf") if math.cos(ANGLE_MIN + index * INCREMENT + math.pi) > 0.98 else distance
        for index, distance in enumerate(scan())
    ]
    decision = follower.decide(ANGLE_MIN, INCREMENT, missing_front, 0.15, 12.0)
    assert decision["linear"] == pytest.approx(0.30)
    assert call(follower)["linear"] == pytest.approx(0.30)
    decision = follower.decide(ANGLE_MIN, INCREMENT, scan(), 0.15, 12.0, scan_age_s=0.31)
    assert decision["reason"] == "scan_too_old"
    assert decision["linear"] == decision["angular"] == 0.0


def test_follow_route_stops_at_destination_and_does_not_restart():
    current = [0.0, 0.0, 0.0]
    follower = RouteFollower(GapFollower(load_config(str(CONFIG))), [(0, 0), (1, 0)],
                             lambda: tuple(current))
    assert call(follower)["linear"] > 0
    for step in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.81):
        current[0] = step
        result = call(follower)
    assert result["reason"] == "route_complete"
    assert result["linear"] == 0
    assert call(follower)["reason"] == "route_complete"


def test_direction_route_starts_offset_and_advances_by_forward_progress():
    config = load_config(str(CONFIG))
    current = [0, 0.70, 0]
    follower = RouteFollower(GapFollower(config, adaptive_speed=True), [(0, 0), (1, 0), (2, 0)],
                             lambda: tuple(current), direction_only=True)
    check_route_start(follower, None)
    assert call(follower)["linear"] > 0
    for step in range(1, 12):
        current[:2] = [step * 0.10, 0.70 + step * 0.02]
        decision = call(follower)
        assert decision["linear"] > 0 and decision["route_deviation_m"] >= 0.70
        assert decision["route_target_heading_deg"] == pytest.approx(0)
    assert decision["route_waypoint"] == 3


def test_direction_route_turns_forward_even_when_target_exceeds_65_degrees():
    config = load_config(str(CONFIG))
    follower = RouteFollower(GapFollower(config), [(0, 0), (2, 0)],
                             lambda: (0, 0.60, math.radians(72)), direction_only=True)
    decision = call(follower)
    assert decision["reason"] == "route_direction_turn"
    assert decision["angular"] < 0
    assert 0 < decision["linear"] <= config["slow_speed"]


def test_direction_route_uses_clear_gap_and_stops_when_all_headings_blocked():
    config = load_config(str(CONFIG))
    follower = RouteFollower(GapFollower(config), [(0, 0), (2, 0)], lambda: (0, 0, 0),
                             direction_only=True)
    box = call(follower, [(0.62, -0.12, 0.12), (0.48, 0.15, 0.80)])
    assert box["reason"] == "route_direction_avoid" and box["angular"] < 0
    wall = call(follower, [(0.60, -1.5, 1.5)])
    assert wall["reason"] == "route_blocked"
    assert wall["linear"] == wall["angular"] == 0


def test_route_looks_into_next_segment_before_first_waypoint():
    config = load_config(str(CONFIG))
    config.update(cruise_speed=0.80, slow_speed=0.15)
    start = (-1.409018, -1.111396)
    corner = (-0.842515, 0.031232)
    points = [start, corner, (2.914164, -0.860372), (2.485319, -3.089384),
              (-1.631589, -1.992024), (-0.842515, 0.048378)]
    yaw = math.atan2(corner[1] - start[1], corner[0] - start[0])
    current = [start[0], start[1], yaw]
    follower = RouteFollower(GapFollower(config, adaptive_speed=True), points, lambda: tuple(current))
    for i in range(9):
        current[:2] = [start[0] + i*0.10*math.cos(yaw), start[1] + i*0.10*math.sin(yaw)]
        decision = call(follower)
    assert decision["route_waypoint"] == 2
    assert decision["reason"] == "route_corner"
    assert decision["angular"] < 0
    assert 0 < decision["linear"] <= 0.15


def test_rounded_corner_crosses_bisector_without_hitting_point_center():
    config = load_config(str(CONFIG))
    current = [0, 0, 0]
    follower = RouteFollower(GapFollower(config), [(0, 0), (1, 0), (1, 1)], lambda: tuple(current))
    for x in range(8):
        current[0] = x / 10
        call(follower)
    for x, y in [(0.74, 0.10), (0.78, 0.19)]:
        current[:] = [x, y, math.pi/4]
        assert call(follower)["route_waypoint"] == 2
    current[:2] = [0.82, 0.23]
    decision = call(follower)
    assert math.hypot(1.0 - current[0], current[1]) > 0.20
    assert decision["route_waypoint"] == 3
    assert decision["reason"] == "route_corner"
    assert decision["linear"] > 0.0


def test_route_detours_on_open_side_at_slow_speed_and_rejoins():
    config = load_config(str(CONFIG))
    config.update(cruise_speed=0.80, slow_speed=0.15)
    current = [0.0, 0.0, 0.0]
    follower = RouteFollower(GapFollower(config, adaptive_speed=True), [(0, 0), (3, 0)],
                             lambda: tuple(current))
    block_center = (0.62, -0.06, 0.06)
    block_left = (0.48, 0.15, 0.80)
    decision = call(follower, [block_center, block_left])
    assert decision["reason"] == "route_detour"
    assert decision["angular"] < 0 and 0 < decision["linear"] <= 0.15
    assert decision["route_detour_side"] == -1

    for i in range(1, 12):
        current[:2] = [i * 0.09, -min(i * 0.04, 0.25)]
        decision = call(follower)
        assert decision["route_detour_side"] == -1
        assert 0 < decision["linear"] <= 0.15
    assert decision["reason"] == "route_rejoin"
    assert decision["angular"] > 0
    current[:2] = [1.05, -0.16]
    assert call(follower)["reason"] == "route_rejoin"
    current[:2] = [1.11, -0.08]
    assert call(follower)["reason"] == "route_tracking"


def test_route_blocked_by_wide_obstacle_and_stops_if_near():
    config = load_config(str(CONFIG))
    follower = RouteFollower(GapFollower(config), [(0, 0), (3, 0)], lambda: (0, 0, 0))
    wall = call(follower, [(0.60, -1.5, 1.5)])
    assert wall["reason"] == "route_blocked"
    assert wall["linear"] == wall["angular"] == 0.0
    near = call(follower, [(0.29, -0.06, 0.06)])
    assert near["reason"] == "obstacle_too_close"
    assert near["linear"] == near["angular"] == 0.0


def test_detour_passes_intermediate_waypoint_on_same_straight():
    config = load_config(str(CONFIG))
    current = [0.0, 0.0, 0.0]
    follower = RouteFollower(GapFollower(config), [(0, 0), (0.62, 0), (3, 0)], lambda: tuple(current))
    assert call(follower, [(0.62, -0.06, 0.06), (0.48, 0.15, 0.80)])["route_detour_side"] == -1
    for i in range(1, 8):
        current[:2] = [i * 0.09, -min(i * 0.04, 0.26)]
        decision = call(follower)
        assert decision["reason"] == "route_detour"
    assert decision["route_waypoint"] == 3
    assert decision["route_detour_side"] == -1


def test_route_stops_when_pose_is_missing_or_jumps():
    current = [None]
    follower = RouteFollower(GapFollower(load_config(str(CONFIG))), [(0, 0), (2, 0)], lambda: current[0])
    assert call(follower)["reason"] == "route_pose_unavailable"
    current[0] = (0, 0, 0)
    assert call(follower)["linear"] > 0
    current[0] = (0.5, 0, 0)
    assert call(follower)["reason"] == "route_pose_jump"
    assert call(follower)["linear"] == 0


def test_route_rejects_start_at_finish_before_countdown():
    points = [(0, 0), (3.73, 0.08), (3.74, 0.09)]
    pose = (3.55, 0.29, -3.04)
    follower = RouteFollower(GapFollower(load_config(str(CONFIG))), points, lambda: pose)
    with pytest.raises(ValueError, match=r"route_start_mismatch: 3\.56 m.*0\.20 m"):
        check_route_start(follower, None)
    result = call(follower)
    assert result["reason"] == "route_start_mismatch"
    assert result["linear"] == result["angular"] == 0
    assert result["route_start_distance_m"] == pytest.approx(3.56, abs=0.01)


def test_route_preflight_waits_for_recent_pose_at_start():
    from unittest.mock import Mock
    poses = iter([None, (0.1, 0, 0)])
    clock = Mock()
    follower = RouteFollower(GapFollower(load_config(str(CONFIG))), [(0, 0), (2, 0)], lambda: next(poses))
    check_route_start(follower, clock, attempts=2)
    clock.sleep.assert_called_once_with(0.1)


def test_saved_route_must_belong_to_current_map(tmp_path):
    path = tmp_path / "route.json"
    path.write_text(json.dumps({"frame": "map", "run_id": "previous", "points": [[0, 0], [1, 0]]}))
    with pytest.raises(ValueError, match="ROS run"):
        load_route(str(path), "current")
    assert load_route(str(path), "previous") == [(0, 0), (1, 0)]


def test_route_editor_checks_full_segment_including_unknown_cells():
    grid = dict(origin=[0, 0, 0], resolution=1, width=4, height=2)
    assert route_is_free([(0.5, 0.5), (3.5, 0.5)], grid, bytearray(8))
    cells = bytearray([0, 255, 0, 0, 0, 0, 0, 0])
    assert not route_is_free([(0.5, 0.5), (3.5, 0.5)], grid, cells)
    assert not route_is_free([(-0.5, 1.5), (2, 1.5)], grid, cells)


def test_metric_reference_rotates_pose_into_measured_axes():
    import math
    result = measurement([1, 2, math.pi / 2], [1, 5, math.pi / 2], 2.8, 0)
    assert result["map_xy_in_reference_m"] == pytest.approx([3, 0])
    assert result["error_m"] == pytest.approx(0.2)
