# -*- coding: utf-8 -*-
"""Plan the road ahead from the map and drive it: junction choice and slowing before corners.

Pure standard library, Python 2.7 and 3.6+, no ROS. Sits on top of runtime.road_graph (centre-line
graph of the occupancy grid), runtime.smartcity_route.RouteFollower (waypoint tracking with LiDAR
detours around obstacles) and a base follower (GapFollower or CenteringFollower).

Each scan: locate the car on the graph, keep a short route ahead along the centre line (replanned
when it is nearly used up), let RouteFollower track it, then cap the speed so the car is slow enough
when it reaches the next corner. If there is no pose, no graph, the car is off the graph or the map ends
(a partial map), the base follower drives instead and the log says why (``route_mode``).

The turn at each junction comes from ``turns`` (a queue of "left" / "straight" / "right") and then
``default_turn``. Something that reads a sign can call ``push_turn`` or ``set_turns``; nothing here
recognises signs.

The speed cap only ever LOWERS the speed the follower already chose. The deceleration it assumes
(``decel_mps2``) is not measured on the car.
"""
from __future__ import division

import math
import threading
import time

from runtime.road_graph import build_graph
from runtime.smartcity_route import RouteFollower

TURNS = ("left", "straight", "right")
REPLAN_FAILURES = ("route_complete", "route_off_track", "route_pose_jump", "route_start_mismatch")
MIN_FIRST_STEP_M = 0.05
GIVE_UP_REASONS = ("route_blocked", "route_behind_car")

DEFAULTS = {
    "horizon_m": 6.0,        # how far ahead the route is planned
    "replan_m": 2.0,         # plan again when less than this is left
    "max_offset_m": 0.8,     # farther than this from the centre line the car counts as off the graph
    "min_route_m": 0.8,      # a plan shorter than this is not worth following (map end)
    "decel_mps2": 0.25,      # ASSUMED deceleration used to start slowing before a corner
    "full_turn_deg": 60.0,   # a corner this sharp (or sharper) is taken at slow_speed
    "corner_lead_m": 0.15,   # reach the corner speed this far before the corner
    "look_corner_m": 3.0,    # corners farther away than this are ignored
    "hold_base_scans": 12,   # after the route follower gives up on an obstacle, the base follower drives this many scans
}


def validate_params(params):
    merged = dict(DEFAULTS)
    merged.update(params or {})
    unknown = sorted(set(merged) - set(DEFAULTS))
    if unknown:
        raise ValueError("unknown planner keys: {}".format(", ".join(unknown)))
    for key, value in merged.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or math.isnan(value) or math.isinf(value):
            raise ValueError("{} must be a finite number".format(key))
        if value <= 0:
            raise ValueError("{} must be positive".format(key))
    return merged


def corner_speed_cap(corners, car_s, cruise, slow, params):
    """Highest speed that still lets the car be at the corner's speed when it gets there.

    corners: [{distance_m (along the plan), angle_deg}], car_s: the car's position along the plan.
    Returns (cap, next corner distance, next corner angle); cap is ``cruise`` when nothing is near."""
    cap, nearest = cruise, (None, None)
    for corner in corners:
        ahead = corner["distance_m"] - car_s
        if ahead < -0.3 or ahead > params["look_corner_m"]:
            continue
        sharp = min(1.0, abs(corner["angle_deg"]) / params["full_turn_deg"])
        target = cruise - (cruise - slow) * sharp
        room = max(0.0, ahead - params["corner_lead_m"])
        allowed = math.sqrt(target * target + 2.0 * params["decel_mps2"] * room)
        cap = min(cap, allowed)
        if nearest[0] is None or ahead < nearest[0]:
            nearest = (ahead, corner["angle_deg"])
    return max(slow, cap) if corners else cruise, nearest[0], nearest[1]


def _progress(points, x, y, start=0):
    """Arc length along ``points`` of the point nearest (x, y), searching from segment ``start``."""
    best, best_s, along = None, 0.0, 0.0
    for i in range(len(points) - 1):
        (ax, ay), (bx, by) = points[i], points[i + 1]
        dx, dy = bx - ax, by - ay
        span = math.hypot(dx, dy)
        if i >= start and span > 1e-9:
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (span * span)))
            d = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
            if best is None or d < best:
                best, best_s = d, along + t * span
        along += span
    return best_s


class PlannedRouteFollower(object):
    def __init__(self, base, get_graph, get_pose, turns=(), default_turn="straight", params=None):
        if default_turn not in TURNS:
            raise ValueError("default_turn must be one of {}".format(", ".join(TURNS)))
        self.base = base
        self.config = base.config
        self.get_graph, self.get_pose = get_graph, get_pose
        self.params = validate_params(params)
        self.turns = []
        self.set_turns(turns)
        self.default_turn = default_turn
        self.follower = None
        self.plan = None
        self.plan_points = None
        self._consumed = 0
        self._last_s = 0.0
        self._hold = 0
        self._force_replan = True

    @property
    def high_speed_trial(self):
        return getattr(self.base, "high_speed_trial", False)

    def set_turns(self, turns):
        turns = list(turns)
        for turn in turns:
            if turn not in TURNS:
                raise ValueError("turns must be left, straight or right, got {!r}".format(turn))
        self.turns = turns
        self._force_replan = True

    def push_turn(self, turn):
        self.set_turns(self.turns + [turn])

    def lost_scan(self):
        return self.base.lost_scan()

    # ----- one scan -----------------------------------------------------------------------------

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0):
        args = (angle_min, angle_increment, ranges, range_min, range_max)
        pose, graph = self.get_pose(), self.get_graph()
        if self._hold > 0:
            self._hold -= 1
            return self._fallback(args, scan_age_s, "route_blocked")
        if pose is None or graph is None:
            return self._fallback(args, scan_age_s, "no_pose" if pose is None else "no_graph")
        for attempt in range(2):
            if self._needs_plan(pose):
                reason = self._replan(graph, pose)
                if reason:
                    return self._fallback(args, scan_age_s, reason)
            decision = self.follower.decide(*args, scan_age_s=scan_age_s)
            if self.follower.failed in REPLAN_FAILURES and attempt == 0:
                self._force_replan = True
                continue
            break
        if decision["reason"] in GIVE_UP_REASONS:
            # The route follower cannot pass (a narrow gap, an obstacle on the centre line): the base follower
            # chooses freely for a while, and the route is planned again from wherever the car ends up.
            self._hold = int(self.params["hold_base_scans"])
            return self._fallback(args, scan_age_s, "route_blocked")
        self._consume_turns()
        return self._annotate(decision, pose)

    def _fallback(self, args, scan_age_s, why):
        self.follower, self.plan = None, None
        self._force_replan = True
        decision = self.base.decide(*args, scan_age_s=scan_age_s)
        decision["route_mode"] = "base_" + why
        return decision

    def _needs_plan(self, pose):
        if self.follower is None or self._force_replan:
            return True
        remaining = self.plan["length_m"] - self._last_s
        if remaining >= self.params["replan_m"]:
            return False
        return not (self.follower.detour_side and remaining > 0.5)

    def _replan(self, graph, pose):
        params = self.params
        plan = graph.plan_ahead(pose, turns=self.turns, default_turn=self.default_turn,
                                horizon_m=params["horizon_m"], max_offset_m=params["max_offset_m"])
        if plan is None:
            return "off_graph"
        if plan["length_m"] < params["min_route_m"]:
            return "map_ends"
        points = [(pose[0], pose[1])]
        for x, y in plan["points"]:
            if math.hypot(x - points[-1][0], y - points[-1][1]) >= MIN_FIRST_STEP_M:
                points.append((x, y))
        if len(points) < 2:
            return "map_ends"
        self.plan, self.plan_points, self._consumed = plan, plan["points"], 0
        self.follower = RouteFollower(self.base, points[:100], self.get_pose)
        self._shift = len(points) - len(plan["points"])
        self._last_s = 0.0
        self._force_replan = False
        return None

    def _consume_turns(self):
        """A junction the car has driven past uses up the instruction it was given."""
        if self.follower is None or self.plan is None:
            return
        junctions = self.plan["junctions"]
        while self._consumed < len(junctions):
            junction = junctions[self._consumed]
            if self.follower.index <= junction["index"] + self._shift:
                break
            if junction["queued"] and self.turns:
                self.turns.pop(0)
            self._consumed += 1

    def _annotate(self, decision, pose):
        plan, params = self.plan, self.params
        self._last_s = max(self._last_s, _progress(self.plan_points, pose[0], pose[1])) if self.plan_points else 0.0
        cruise, slow = self.config["cruise_speed"], self.config["slow_speed"]
        cap, ahead, angle = corner_speed_cap(plan["corners"], self._last_s, cruise, slow, params)
        if decision["linear"] > cap:
            decision["linear"] = cap
        decision["route_mode"] = "planned"
        decision["plan_left_m"] = round(plan["length_m"] - self._last_s, 2)
        decision["plan_half_width_m"] = round(plan["half_width_m"], 3)
        decision["plan_corner_m"] = None if ahead is None else round(ahead, 2)
        decision["plan_corner_deg"] = angle
        decision["plan_speed_cap"] = round(cap, 3)
        decision["plan_turns"] = list(self.turns[:3])
        return decision


class GraphRefresher(object):
    """Rebuilds the road graph from the newest map in a background thread, so the driving loop never waits.

    ``get_grid()`` returns None or (stamp, cells, width, height, resolution, origin); the graph is only
    rebuilt when the stamp changes. ``graph`` is the latest finished graph (None until the first one)."""

    def __init__(self, get_grid, interval_s=5.0, **build_options):
        self.get_grid, self.interval_s, self.build_options = get_grid, interval_s, build_options
        self.graph = None
        self.stamp = None
        self.build_s = None
        self.error = None
        self._stop = threading.Event()
        self._first = threading.Event()
        self._thread = threading.Thread(target=self._run, name="road-graph")
        self._thread.daemon = True

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()

    def wait_first(self, timeout_s):
        return self._first.wait(timeout_s)

    def refresh(self):
        """One rebuild if the map changed; returns True when a new graph was made."""
        grid = self.get_grid()
        if grid is None or grid[0] == self.stamp:
            return False
        stamp, cells, width, height, resolution, origin = grid
        began = time.time()
        try:
            graph = build_graph(cells, width, height, resolution, origin, **self.build_options)
        except (ValueError, IndexError, TypeError) as exc:
            self.error = "{}: {}".format(type(exc).__name__, exc)
            return False
        self.build_s = time.time() - began
        self.graph, self.stamp, self.error = graph, stamp, None
        self._first.set()
        return True

    def _run(self):
        while not self._stop.is_set():
            self.refresh()
            self._stop.wait(self.interval_s)
