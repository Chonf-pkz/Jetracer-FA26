import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from runtime.gap_follow import GapFollower, load_config
from runtime.smartcity_race import RaceCourse, RaceFollower, setup_race
from tests.test_smartcity_kturn import Car, DT


CONFIG = load_config(str(Path(__file__).resolve().parents[1] / "configs" / "smartcity_gap.json"))
OPEN = (-math.pi, math.tau / 360, [5.0] * 360, 0.15, 12.0)
START = (0.0, 0.0, 0.0)


def course_document():
    # Both lap choices come back through H. The straight road to X ends before it can return.
    nodes = {"S": [0, 0], "J": [2, 0], "K": [4, 0], "H": [0, 2],
             "A": [2, 3], "X": [3, -1]}
    links = [("start", "S", "J"), ("short", "J", "K"), ("join", "K", "H"),
             ("long", "J", "A"), ("across", "A", "H"), ("finish", "H", "S"), ("dead", "J", "X")]
    return {"schema_version": 1, "frame": "map", "run_id": "ros-1", "map_source": "slam-1",
            "start": "S", "nodes": nodes,
            "edges": [{"id": name, "from": a, "to": b, "forward": "along", "reverse": "against",
                       # Use a legal bend from K towards H, keeping the junction turns below 115 degrees.
                       "via": [[5, 1], [4, 2]] if name == "join" else [[1, 6.5]] if name == "across" else []}
                      for name, a, b in links]}


def short_course():
    document = course_document()
    # Lengthen the alternative so the preferred lap leads down "short".
    document["nodes"]["A"] = [2, 6]
    document["nodes"]["H"] = [0, 3]
    return document


def test_shortest_lap_only_uses_legal_arcs_and_skips_the_dead_branch():
    course = RaceCourse(short_course(), "forward")
    assert course.departure(START, set())[1] == [
        "start+", "start+", "short+", "join+", "join+", "join+", "finish+"]
    assert course.departure(START, {"short+"})[1] == [
        "start+", "start+", "long+", "across+", "across+", "finish+"]
    assert course.departure(START, {"short+", "long+"}) is None
    assert course.departure((0, 0, math.pi / 2), set()) is None
    reverse = RaceCourse(short_course(), "reverse")
    tags = reverse.departure((0, 0, math.pi / 2), set())[1]
    assert tags[-1] == "start-"
    assert all(key.endswith("-") for key in tags)
    assert all(not key.startswith("dead") for key in tags)


class ScriptedGap(GapFollower):
    def __init__(self):
        super().__init__(CONFIG)
        self.front_blocked = False

    def decide(self, *args, **kwargs):
        if self.front_blocked:
            return {"reason": "route_blocked", "state": "stop", "linear": 0.0, "angular": 0.0}
        return {"reason": "route_tracking", "state": "forward", "linear": 0.15, "angular": 0.0}


def test_reverse_to_previous_junction_then_take_the_next_shortest_route():
    pose, now = [START], [0.0]
    base = ScriptedGap()
    follower = RaceFollower(base, RaceCourse(short_course(), "forward"), lambda: pose[0], 0.157,
                            clock=lambda: now[0])

    def tick(x, y=0.0, yaw=0.0, scan=OPEN, **kwargs):
        pose[0], now[0] = (x, y, yaw), now[0] + 0.125
        return follower.decide(*scan, **kwargs)

    for index in range(29):
        assert tick(index * 0.10)["linear"] > 0.0
    base.front_blocked = True
    for _ in range(9):
        stopped = tick(2.8)
    assert stopped["race_blocked_arc"] == "short+"
    assert follower.blocked == {"short+"}

    for _ in range(4):
        assert tick(2.8)["reason"] == "race_gear_settle"
    blank = OPEN[:2] + ([float("inf")] * 360,) + OPEN[3:]
    assert tick(2.8, scan=blank)["reason"] == "race_reverse_not_clear"
    rear_wall = list(OPEN[2])
    rear_wall[180] = 0.20
    assert tick(2.8, scan=OPEN[:2] + (rear_wall,) + OPEN[3:])["linear"] == 0.0
    assert tick(2.8, scan_age_s=3.0)["reason"] == "scan_too_old"
    for index in range(28, 14, -1):
        result = tick(index * 0.10)
        assert result["linear"] < 0.0
        assert result["angular"] == pytest.approx(0.0)
    assert tick(1.4)["reason"] == "race_junction_reached"
    base.front_blocked = False
    for _ in range(4):
        assert tick(1.4)["linear"] == 0.0
    for x in (1.4, 1.50, 1.60, 1.70):
        assert tick(x)["linear"] > 0.0
    assert tick(1.81)["race_arc"] == "long+"
    assert "short+" not in follower.tags


@pytest.mark.parametrize("direction", ["forward", "reverse"])
def test_lidar_and_bicycle_simulation_completes_the_lap(direction):
    nodes = {"S": [0, 0], "J": [2, 0], "K": [4, 0], "O": [4, 1.5], "H": [0, 1.5],
             "A": [2, -4], "B": [0, -4]}
    edges = [("start", "S", "J"), ("short", "J", "K"), ("turn", "K", "O"), ("top", "O", "H"),
             ("end", "H", "S"), ("detour", "J", "A"), ("bottom", "A", "B"), ("return", "B", "S")]
    document = {"schema_version": 1, "frame": "map", "start": "S", "nodes": nodes,
                "edges": [{"id": key, "from": a, "to": b, "forward": "along", "reverse": "against"}
                          for key, a, b in edges]}
    wall_x = 3.5
    walls = [(-2, -6, 8, -6), (8, -6, 8, 8), (8, 8, -2, 8), (-2, 8, -2, -6)]
    if direction == "forward":
        walls.append((wall_x, -0.8, wall_x, 0.8))
        car = Car(-0.135, 0.0, 0.0)
    else:
        car = Car(0.0, -0.135, math.pi / 2)
    world, now = SimpleNamespace(segments=walls), [0.0]
    follower = RaceFollower(GapFollower(CONFIG), RaceCourse(document, direction),
                            lambda: car.lidar() + (car.heading,), 0.157, clock=lambda: now[0])
    reverse_headings = []
    for _ in range(1200):
        now[0] += DT
        decision = follower.decide(*car.scan(world))
        if decision["linear"] < 0.0:
            reverse_headings.append(car.heading)
            assert decision["reason"] == "race_backtrack"
        car.move(decision["linear"], decision["angular"])
        if direction == "forward":
            assert all(x < wall_x for x, y in car.corners() if -0.8 <= y <= 0.8)
        if follower.completed or follower.failed:
            break
    assert follower.completed, (decision, car.lidar())
    if direction == "forward":
        assert follower.blocked == {"short+"}
        assert reverse_headings and max(map(abs, reverse_headings)) < math.radians(20)
    else:
        assert not follower.blocked and not reverse_headings
    assert math.hypot(*car.lidar()) <= 0.2


def write_run(log_dir, identity, name, phase, attempt, direction, seconds=None, blocked=None,
              cleared=None, session=None, driving=True):
    path = log_dir / ("decision_" + name + ".jsonl")
    race = {"course_id": identity, "phase": phase, "attempt": attempt, "direction": direction,
            "session": session or ["ros-1", "slam-1"]}
    Path(str(path) + ".meta.json").write_text(json.dumps({"mode": "drive", "race": race}), encoding="utf-8")
    records = [{"reason": "race_tracking", "linear": 0.15}]
    if blocked:
        records.append({"reason": "race_block_confirmed", "linear": 0.0, "race_blocked_arc": blocked})
    if cleared:
        records.append({"reason": "route_tracking", "linear": 0.15, "race_cleared_arc": cleared})
    if seconds:
        records.append({"reason": "lap_complete", "linear": 0.0})
    path.write_text("\n".join(json.dumps({"monotonic_s": 100 + (seconds if item["reason"] == "lap_complete" else i),
                                          "decision": dict(item, driving=driving)})
                               for i, item in enumerate(records)) + "\n", encoding="utf-8")


def test_learning_is_scoped_to_practice_slots_direction_and_map_and_lap_three_uses_times(tmp_path):
    document = short_course()
    path = tmp_path / "race_course.json"
    path.write_text(json.dumps(document), encoding="utf-8")
    args = (str(path), str(tmp_path))
    identity = RaceCourse(document, "forward").identity
    with pytest.raises(ValueError, match="choose the direction"):
        setup_race(*args, "official", 3)
    write_run(tmp_path, identity, "a", "practice", 1, "forward", 35, blocked="short+")
    write_run(tmp_path, identity, "b", "practice", 1, "forward", 34, blocked="short+")
    write_run(tmp_path, identity, "c", "practice", 2, "reverse", 25, blocked="short-")
    write_run(tmp_path, identity, "d", "practice", 3, "forward", 1, blocked="short+", driving=False)
    write_run(tmp_path, identity, "e", "practice", 3, "forward", 1, blocked="short+", session=["other", "slam-1"])
    assert setup_race(*args, "official", 1)[1]["learned_caution"] == ["short+"]
    assert setup_race(*args, "official", 2)[1]["learned_caution"] == ["short-"]
    assert setup_race(*args, "official", 3)[1]["direction"] == "reverse"
    write_run(tmp_path, identity, "f", "practice", 3, "forward", blocked="short+")
    assert setup_race(*args, "official", 1)[1]["learned_blocked"] == ["short+"]
    write_run(tmp_path, identity, "g", "official", 1, "forward", 18, blocked="long+")
    write_run(tmp_path, identity, "h", "official", 2, "reverse", 20)
    assert setup_race(*args, "official", 3)[1]["direction"] == "forward"
    assert setup_race(*args, "official", 3)[1]["learned_caution"] == []
    write_run(tmp_path, identity, "i", "practice", 3, "forward", 29, cleared="short+")
    assert setup_race(*args, "official", 1)[1]["learned_blocked"] == []
