"""Directed race routes, practice evidence, and reverse recovery along the driven path."""

from __future__ import division

import glob
import hashlib
import heapq
import io
import json
import math
import os
import time
from collections import defaultdict

from runtime.obstacle_avoidance import _is_number
from runtime.recovery import BackUpRecovery
from runtime.road_graph import Edge, RoadGraph, wrap
from runtime.smartcity_route import MAX_POSE_STEP_M, RouteFollower, WAYPOINT_RADIUS_M
from runtime.smartcity_saved_map import read_json

DIRECTIONS = ("forward", "reverse")
BLOCK_REASONS = ("route_blocked", "obstacle_too_close")
BLOCK_CONFIRM_S = 1.0
GEAR_SETTLE_S = 0.6
TRACE_SPACING_M = 0.06
REVERSE_LOOKAHEAD_M = 0.24
JUNCTION_APPROACH_M = 0.60
MAX_FORWARD_TURN_RAD = math.radians(115)


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def xy(point):
    if not isinstance(point, list) or len(point) != 2 or not all(map(_is_number, point)):
        raise ValueError("course coordinates must be finite [x, y] values in metres")
    return tuple(point)


class RaceCourse(object):
    """Arcs are the forward driving permissions for one race direction."""

    def __init__(self, document, direction):
        if (not isinstance(document, dict) or document.get("schema_version") != 1 or
                document.get("frame") != "map" or direction not in DIRECTIONS):
            raise ValueError("invalid race course format or direction")
        if not isinstance(document.get("nodes"), dict) or not isinstance(document.get("edges"), list):
            raise ValueError("race course needs a node dictionary and an edge list")
        self.start = document["start"]
        self.nodes = {name: xy(point) for name, point in document["nodes"].items()}
        if self.start not in self.nodes:
            raise ValueError("race start must refer to a course node")
        self.arcs = {}
        self.outgoing = defaultdict(list)
        seen = set()
        for piece in document["edges"]:
            name, a, b = piece["id"], piece["from"], piece["to"]
            if (not name or name in seen or a == b or a not in self.nodes or b not in self.nodes):
                raise ValueError("race edges need unique IDs and distinct, known endpoints")
            seen.add(name)
            points = [self.nodes[a]] + [xy(point) for point in piece.get("via", [])] + [self.nodes[b]]
            if any(distance(p, q) < 0.02 for p, q in zip(points, points[1:])):
                raise ValueError("consecutive race points must be at least 0.02 m apart")
            if any(abs(wrap(heading(b, c) - heading(a, b))) > MAX_FORWARD_TURN_RAD
                   for a, b, c in zip(points, points[1:], points[2:])):
                raise ValueError("race edge {} contains a reversal".format(name))
            modes = ("along", "against", "both", "closed")
            if any(piece.get(key) not in modes for key in DIRECTIONS):
                raise ValueError("set forward and reverse permissions for edge {}".format(name))
            mode = piece[direction]
            if mode in ("along", "both"):
                self._add(name, a, b, points, "+")
            if mode in ("against", "both"):
                self._add(name, b, a, list(reversed(points)), "-")
        if not self.outgoing[self.start] or not any(arc.b == self.start for arc in self.arcs.values()):
            raise ValueError("the race direction needs arcs leaving and entering the start")
        self.identity = hashlib.sha256(json.dumps(document, sort_keys=True).encode("ascii")).hexdigest()

    def _add(self, name, a, b, points, sign):
        arc = Edge(a, b, points, [])
        if arc.length < 0.35:
            raise ValueError("race edges must be at least 0.35 m long")
        key = name + sign
        self.arcs[key] = arc
        self.outgoing[a].append(key)

    def departure(self, pose, blocked):
        if distance(pose, self.nodes[self.start]) > WAYPOINT_RADIUS_M:
            return None
        choices = []
        for key in self.outgoing[self.start]:
            arc = self.arcs[key]
            if key in blocked or abs(wrap(heading(*arc.points[:2]) - pose[2])) > math.radians(50):
                continue
            rest = self._home(key, blocked)
            if rest is not None:
                choices.append((arc.length + rest[0], key, rest[1]))
        if choices:
            _, first, rest = min(choices)
            return self._waypoints(pose, first, self.arcs[first].points[1:], rest)
        return None

    def has_lap(self, blocked):
        return any(key not in blocked and self._home(key, blocked) is not None
                   for key in self.outgoing[self.start])

    def from_trace(self, pose, key, blocked, approach_m=JUNCTION_APPROACH_M):
        if key in blocked:
            return None
        arc = self.arcs[key]
        graph = RoadGraph(self.nodes, [arc], 0.0)
        where = graph.locate(pose[0], pose[1], pose[2], 0.25)
        if where is None or not where["forward"]:
            return None
        i = where["segment"]
        a, b = arc.points[i:i + 2]
        if abs(wrap(heading(a, b) - pose[2])) > math.radians(50):
            return None
        tail = arc.points[i + 1:]
        remaining = distance(where["point"], tail[0]) + sum(distance(a, b) for a, b in zip(tail, tail[1:]))
        if remaining + 1e-8 < approach_m:
            return None
        rest = self._home(key, blocked)
        return self._waypoints(pose, key, tail, rest[1]) if rest is not None else None

    def _home(self, first, blocked):
        """Dijkstra with the incoming arc as state, so illegal turns cannot enter the queue."""
        pending = [(0.0, first, ())]
        best = {first: 0.0}
        while pending:
            length, key, path = heapq.heappop(pending)
            if length != best[key]:
                continue
            arc = self.arcs[key]
            if arc.b == self.start:
                return length, path
            incoming = heading(*arc.points[-2:])
            for next_key in self.outgoing[arc.b]:
                next_arc = self.arcs[next_key]
                if (next_key in blocked or next_key[:-1] == key[:-1] or
                        abs(wrap(heading(*next_arc.points[:2]) - incoming)) > MAX_FORWARD_TURN_RAD):
                    continue
                total = length + next_arc.length
                if total < best.get(next_key, float("inf")):
                    best[next_key] = total
                    heapq.heappush(pending, (total, next_key, path + (next_key,)))
        return None

    def _waypoints(self, pose, first, tail, rest):
        points, tags = [tuple(pose[:2])], [first]
        for key, vertices in [(first, tail)] + [(key, self.arcs[key].points[1:]) for key in rest]:
            for point in vertices:
                if distance(points[-1], point) >= 0.02:
                    points.append(point)
                    tags.append(key)
        return (points, tags) if len(points) > 1 else None


def race_history(log_dir, identity, session):
    """One observation per numbered lap, using only motion-enabled logs in the same map session."""
    runs = {}
    for path in sorted(glob.glob(os.path.join(log_dir, "decision_*.jsonl"))):
        try:
            meta = read_json(path + ".meta.json")
            race = meta.get("race") or {}
            if race.get("course_id") != identity or race.get("session") != session or meta.get("mode") != "drive":
                continue
            phase, attempt, direction = race["phase"], race["attempt"], race["direction"]
            if phase not in ("practice", "official") or attempt not in (1, 2, 3) or direction not in DIRECTIONS:
                continue
            start, elapsed, blocked, cleared = None, None, set(), set()
            with io.open(path, encoding="utf-8") as stream:
                for line in stream:
                    try:
                        record = json.loads(line)
                        decision, now = record["decision"], record["monotonic_s"]
                        if decision.get("driving") is not True or not _is_number(now):
                            continue
                        if start is None and decision["linear"] > 0:
                            start = now
                        if "race_blocked_arc" in decision:
                            blocked.add(decision["race_blocked_arc"])
                        if "race_cleared_arc" in decision:
                            cleared.add(decision["race_cleared_arc"])
                        if decision["reason"] == "lap_complete" and start is not None and now > start:
                            elapsed = now - start
                            break
                    except (KeyError, TypeError, ValueError):
                        continue
            if start is not None:
                runs[phase, attempt] = (direction, elapsed, blocked, cleared)
        except (IOError, OSError, KeyError, TypeError, ValueError, AttributeError):
            continue
    return runs


def practice_obstacles(runs, direction):
    blocked, cleared = defaultdict(int), set()
    for (phase, _), (ran, _, hits, passed) in runs.items():
        if phase == "practice" and ran == direction:
            for key in hits:
                blocked[key] += 1
            cleared.update(passed)
    return ({key for key in blocked if key not in cleared and blocked[key] >= 2},
            {key for key in blocked if key not in cleared and blocked[key] == 1})


def best_direction(runs, allowed):
    for phase in ("official", "practice"):
        times = defaultdict(list)
        for (kind, attempt), (direction, elapsed, _, _) in runs.items():
            if kind == phase and direction in allowed and elapsed is not None and (phase != "official" or attempt < 3):
                times[direction].append(elapsed)
        if times:
            return min(times, key=lambda key: (min(times[key]), key))
    return None


def setup_race(course_path, log_dir, phase, attempt, direction=None):
    document = read_json(course_path)
    if not isinstance(document, dict):
        raise ValueError("race course must be a JSON object")
    session = [document.get("run_id"), document.get("map_source")]
    if not all(session):
        raise ValueError("bind the race course to the current F2 run_id and map_source")
    if phase not in ("practice", "official") or attempt not in (1, 2, 3):
        raise ValueError("choose practice or official and a lap number from 1 to 3")
    default = "reverse" if attempt == 2 else "forward"
    if phase == "official" and attempt < 3 and direction not in (None, default):
        raise ValueError("official lap 1 is forward and lap 2 is reverse")
    course = RaceCourse(document, direction or default)
    runs = race_history(log_dir, course.identity, session)
    if phase == "official" and attempt == 3 and direction is None:
        courses = {default: course, "reverse": RaceCourse(document, "reverse")}
        allowed = [key for key, candidate in courses.items()
                   if candidate.has_lap(practice_obstacles(runs, key)[0])]
        direction = best_direction(runs, allowed)
        if direction is None:
            raise ValueError("no completed lap in an open direction: choose the direction of lap 3 explicitly")
        course = courses[direction]
    direction = direction or default
    blocked, caution = practice_obstacles(runs, direction)
    blocked, caution = blocked.intersection(course.arcs), caution.intersection(course.arcs)
    metadata = {"course_id": course.identity, "session": session, "phase": phase, "attempt": attempt,
                "direction": direction, "learned_blocked": sorted(blocked), "learned_caution": sorted(caution)}
    return course, metadata


class RaceFollower(object):
    def __init__(self, base, course, get_pose, car_rear_m, blocked=(), caution=(), clock=time.time):
        self.base, self.config = base, base.config
        self.course, self.get_pose, self.clock = course, get_pose, clock
        self.blocked, self.caution = set(blocked), set(caution)
        self.reverse = BackUpRecovery(base, car_rear_m)
        self.completed = False
        self.failed = None
        self.previous = None
        self.trace = []
        self.follower = None
        self.tags = None
        self.active_arc = None
        self.blocked_since = None
        self.wait_until = 0.0
        self.back_to = None
        self.back_index = None

    @property
    def high_speed_trial(self):
        return getattr(self.base, "high_speed_trial", False)

    def lost_scan(self):
        self.blocked_since = None
        return self.base.lost_scan()

    def _stop(self, reason):
        decision = self.base.lost_scan()
        decision["reason"] = reason
        return decision

    def _use_route(self, route):
        points, self.tags = route
        self.follower = RouteFollower(self.base, points, lambda: self.previous, corner_lookahead_m=0.65)
        self.active_arc = self.tags[0]

    def decide(self, *args, **kwargs):
        if self.completed or self.failed:
            return self._stop(self.failed or "lap_complete")
        scan_age_s = kwargs.get("scan_age_s", 0.0)
        if scan_age_s < -0.3 or scan_age_s > self.config["max_scan_age_s"]:
            self.blocked_since = None
            return self._stop("scan_too_old")
        pose = self.get_pose()
        if pose is None:
            self.blocked_since = None
            return self._stop("route_pose_unavailable")
        if self.previous and (distance(pose, self.previous) > MAX_POSE_STEP_M or
                              abs(wrap(pose[2] - self.previous[2])) > math.radians(35)):
            self.failed = "route_pose_jump"
            return self._stop(self.failed)
        self.previous = pose
        now = self.clock()
        if now < self.wait_until:
            return self._stop("race_gear_settle")
        if self.back_to is not None:
            return self._backtrack(pose, args, now)
        if self.follower is None:
            route = self.course.departure(pose, self.blocked)
            if route is None:
                self.failed = "race_no_legal_lap"
                return self._stop(self.failed)
            self._use_route(route)
        decision = self.follower.decide(*args, scan_age_s=scan_age_s)
        if decision["reason"] == "route_complete":
            self.completed = True
            decision = self._stop("lap_complete")
            decision["race_cleared_arc"] = self.active_arc
            return decision
        if self.follower.failed:
            self.failed = self.follower.failed
            return decision
        target_arc = self.tags[self.follower.index]
        if not self.trace or distance(pose, self.trace[-1][0]) >= TRACE_SPACING_M:
            self.trace.append((pose, target_arc))
        decision.update(race_arc=target_arc, race_x_m=pose[0], race_y_m=pose[1], race_yaw_rad=pose[2])
        if decision["linear"] > 0:
            if target_arc != self.active_arc:
                decision["race_cleared_arc"] = self.active_arc
                self.active_arc = target_arc
            if target_arc in self.caution:
                decision["linear"] = min(decision["linear"], self.config["slow_speed"])
        if decision["reason"] not in BLOCK_REASONS:
            self.blocked_since = None
            if decision["reason"] == "route_behind_car":
                self.failed = decision["reason"]
            return decision
        if self.blocked_since is None:
            self.blocked_since = now
        if now - self.blocked_since < BLOCK_CONFIRM_S:
            return decision
        return self._blocked(target_arc, now)

    def _blocked(self, arc, now):
        self.blocked.add(arc)
        self.blocked_since = None
        for index in range(len(self.trace) - 2, -1, -1):
            pose, key = self.trace[index]
            route = self.course.from_trace(pose, key, self.blocked)
            if route is not None:
                self.back_to, self.back_index = index, len(self.trace) - 1
                self.wait_until = now + GEAR_SETTLE_S
                break
        else:
            self.failed = "race_no_legal_detour"
        decision = self._stop(self.failed or "race_block_confirmed")
        decision["race_blocked_arc"] = arc
        decision.update(race_x_m=self.previous[0], race_y_m=self.previous[1], race_yaw_rad=self.previous[2])
        return decision

    def _backtrack(self, pose, args, now):
        checkpoint, key = self.trace[self.back_to]
        if self.back_index <= self.back_to + 1 and distance(checkpoint, pose) <= 0.09:
            route = self.course.from_trace(pose, key, self.blocked,
                                           approach_m=JUNCTION_APPROACH_M - 0.10)
            if route is None:
                self.failed = "race_rejoin_unavailable"
                return self._stop(self.failed)
            self._use_route(route)
            self.trace = self.trace[:self.back_to + 1]
            self.back_to = self.back_index = None
            self.wait_until = now + GEAR_SETTLE_S
            return self._stop("race_junction_reached")
        # Advance only in reverse order along the driven poses, even where branches are close.
        while self.back_index > self.back_to and distance(pose, self.trace[self.back_index][0]) <= 0.13:
            self.back_index -= 1
        target = self.trace[self.back_index][0]
        if distance(pose, target) > REVERSE_LOOKAHEAD_M + 0.09:
            self.failed = "race_reverse_off_trace"
            return self._stop(self.failed)
        look = self.back_index
        while look > self.back_to and distance(pose, self.trace[look][0]) < REVERSE_LOOKAHEAD_M:
            look -= 1
        target = self.trace[look][0]
        error = wrap(heading(pose, target) + math.pi - pose[2])
        if abs(error) > math.radians(50):
            self.failed = "race_reverse_heading"
            return self._stop(self.failed)
        steer = min(self.config["max_steer"], 0.4)
        angular = max(-steer, min(steer, -self.config["steer_gain"] * error))
        if not self.reverse.reverse_is_clear(args, angular):
            return self._stop("race_reverse_not_clear")
        return {"state": "reverse", "reason": "race_backtrack", "linear": -self.reverse.params["back_speed"],
                "angular": angular, "race_x_m": pose[0], "race_y_m": pose[1], "race_yaw_rad": pose[2]}
