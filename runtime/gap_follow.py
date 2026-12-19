# -*- coding: utf-8 -*-
"""Follow the gap: steer towards the nearest heading that is free, from one LiDAR scan.

Pure standard library, Python 2.7 and 3.6+, no ROS. Same interface as
obstacle_avoidance.Avoider, so the node can use either. No obstacle size is
needed: only the car's own half width.

For each heading from straight ahead out to max_heading_deg on both sides it
measures how far a car-wide straight corridor is free. Straight ahead is kept
while it is free for slow_distance_m; otherwise the heading that turns least
among those free that far is taken (failing that, one free for go_distance_m).

Known limits: LiDAR only; no lane markings, no memory of the road, cannot
reverse, and the car's real turning radius is not measured. At a junction it
takes the easier turn, not the one a sign asks for.
"""
from __future__ import division

import io
import json
import math

from runtime.obstacle_avoidance import (
    AVOID_LEFT, AVOID_RIGHT, FORWARD, SLOW, STOP, _is_number, obstacle_clusters, scan_points)
from runtime.smartcity_speed import MAX_UNCALIBRATED_SPEED_MPS

FLOAT_KEYS = (
    "lidar_yaw_deg", "lidar_x_m", "lidar_y_m",
    "car_half_width_m", "car_front_m", "safety_margin_m",
    "stop_distance_m", "go_distance_m", "slow_distance_m", "look_ahead_m",
    "cluster_gap_m", "min_valid_fraction", "max_scan_age_s",
    "cruise_speed", "slow_speed", "steer_gain", "max_steer",
    "max_heading_deg", "heading_step_deg",
)
INT_KEYS = ("min_cluster_points",)
POSITIVE_KEYS = (
    "car_half_width_m", "car_front_m", "stop_distance_m", "go_distance_m", "slow_distance_m",
    "look_ahead_m", "cluster_gap_m", "max_scan_age_s", "steer_gain", "max_steer",
    "max_heading_deg", "heading_step_deg", "min_cluster_points",
)
NOTE_KEYS = ("schema_version", "provenance")
# Optional, so a config written before they existed still loads. creep_speed: the least speed commanded while the
# heading is still passable (above stop_distance_m + CREEP_MARGIN_M, which is 0.01 m); 0 keeps the old behaviour where adaptive speed
# falls to zero as the clearance falls to stop_distance_m, which made the car crawl at 1 cm/s beside an obstacle.
# steer_rate: the most the angular command may change between two scans (0 = off). side_hold_scans: after the car
# turns to one side it keeps to that side for this many scans while that side still has an open heading (0 = off).
# Both stop the zig-zag seen 17/12: heading flipped between -45 and +35 degrees every 0.1 to 0.5 s, full lock each way.
OPTIONAL_FLOAT_KEYS = ("creep_speed", "steer_rate", "side_hold_scans")
CREEP_MARGIN_M = 0.01  # about one scan of travel at creep speed; a wider band left the car stalled inside it
KEEP_SIDE_PENALTY_DEG = 20.0  # how much harder a turn may be before the car changes its mind
TRIAL_CLEAR_SCANS = 4
TRIAL_SPEED_STEP_MPS = 0.10
TRIAL_MAX_SCAN_AGE_S = 0.30
TRIAL_FRONT_SECTOR_COS = math.cos(math.radians(8.0))


def validate_config(config):
    """Return the parameters only; every one is required, unknown keys are errors."""
    unknown = sorted(set(config) - set(FLOAT_KEYS) - set(INT_KEYS) - set(NOTE_KEYS) - set(OPTIONAL_FLOAT_KEYS))
    if unknown:
        raise ValueError("unknown config keys: {}".format(", ".join(unknown)))
    missing = sorted(set(FLOAT_KEYS + INT_KEYS) - set(config))
    if missing:
        raise ValueError("missing config keys: {}".format(", ".join(missing)))
    for key in FLOAT_KEYS:
        if not _is_number(config[key]):
            raise ValueError("{} must be a finite number".format(key))
    for key in INT_KEYS:
        if isinstance(config[key], bool) or not isinstance(config[key], int):
            raise ValueError("{} must be an integer".format(key))
    for key in POSITIVE_KEYS:
        if config[key] <= 0:
            raise ValueError("{} must be positive".format(key))
    for key in ("safety_margin_m", "cruise_speed", "slow_speed"):
        if config[key] < 0:
            raise ValueError("{} must not be negative".format(key))
    if not config["stop_distance_m"] < config["go_distance_m"] <= config["slow_distance_m"] <= config["look_ahead_m"]:
        raise ValueError("need stop_distance_m < go_distance_m <= slow_distance_m <= look_ahead_m")
    for key in OPTIONAL_FLOAT_KEYS:
        if key in config and not _is_number(config[key]):
            raise ValueError("{} must be a finite number".format(key))
    if config.get("creep_speed", 0.0) < 0 or config.get("creep_speed", 0.0) > config["slow_speed"]:
        raise ValueError("creep_speed must be between 0 and slow_speed")
    if config.get("steer_rate", 0.0) < 0 or config.get("side_hold_scans", 0.0) < 0:
        raise ValueError("steer_rate and side_hold_scans must not be negative")
    return dict((key, config[key]) for key in FLOAT_KEYS + INT_KEYS + tuple(k for k in OPTIONAL_FLOAT_KEYS if k in config))


def load_config(path):
    with io.open(path, encoding="utf-8") as stream:
        return validate_config(json.load(stream))


class GapFollower(object):
    def __init__(self, config, allowed_sides=("left", "right"), adaptive_speed=False, braking_profile=None):
        self.config = validate_config(config)
        if not set(allowed_sides) <= set(("left", "right")):
            raise ValueError("allowed_sides must be a subset of left, right")
        self.side = 0  # +1 turning left, -1 turning right, 0 straight
        self.adaptive_speed = adaptive_speed
        self.braking_profile = braking_profile
        self.high_speed_trial = (adaptive_speed and braking_profile is None and
                                 self.config["cruise_speed"] > MAX_UNCALIBRATED_SPEED_MPS)
        self.clear_scans = 0
        if self.high_speed_trial:
            self.config["max_scan_age_s"] = min(self.config["max_scan_age_s"], TRIAL_MAX_SCAN_AGE_S)
        self.previous_heading = 0.0
        self._last_angular = 0.0
        self._hold_left = 0
        # Headings, in the CAR frame now (degrees, + is left), that proved impossible to drive through: a list of
        # (centre_deg, half_width_deg). Set by runtime/recovery.py after the car got stuck facing one; free mode only.
        self.banned_headings = []
        step, limit = self.config["heading_step_deg"], self.config["max_heading_deg"]
        headings = [0.0]
        for index in range(1, int(limit // step) + 1):
            if "left" in allowed_sides:
                headings.append(index * step)
            if "right" in allowed_sides:
                headings.append(-index * step)
        self._headings = [(h, math.cos(math.radians(h)), math.sin(math.radians(h))) for h in headings]

    def free_by_heading(self, points):
        """Clear distance, from the front bumper, of a car-wide corridor towards each heading."""
        config = self.config
        half = config["car_half_width_m"] + config["safety_margin_m"]
        front, far = config["car_front_m"], config["look_ahead_m"]
        reach = (far + front + half) ** 2
        near = [(x, y) for x, y in points if x * x + y * y <= reach]
        free = {}
        for heading, cos, sin in self._headings:
            nearest = far
            for x, y in near:
                ahead = x * cos + y * sin - front
                if 0.0 < ahead < nearest and abs(y * cos - x * sin) <= half:
                    nearest = ahead
            free[heading] = nearest
        return free

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0,
               target_heading=None, detour=None, cornering=False, direction_only=False):
        config = self.config
        points, valid = scan_points(angle_min, angle_increment, ranges, range_min, range_max, config)
        clusters = obstacle_clusters(points, config)
        free = self.free_by_heading([point for cluster in clusters for point in cluster])
        if self.high_speed_trial or detour is not None or direction_only:
            # An isolated close return in the straight corridor still limits a fast approach.
            front = config["car_front_m"]
            half = config["car_half_width_m"] + config["safety_margin_m"]
            for x, y in points:
                if x > front and abs(y) <= half:
                    free[0.0] = min(free[0.0], x - front)
        heading = 0.0
        if scan_age_s > config["max_scan_age_s"]:
            state, reason = self._stop("scan_too_old")
        elif valid < config["min_valid_fraction"]:
            state, reason = self._stop("too_few_valid_returns")
        elif target_heading is None:
            state, reason, heading = self._choose(free)
        else:
            def observed(heading):
                return self._heading_observed(angle_min, angle_increment, ranges, range_min, range_max, heading)

            if direction_only:
                state, reason, heading = self._choose_direction(free, target_heading, observed, cornering)
            else:
                state, reason, heading = self._choose_route(free, target_heading, detour, observed, cornering)
        linear, angular = self._command(state, heading)
        if self.adaptive_speed and state != STOP:
            available = min(free[0.0], free[heading])
            if available <= config["stop_distance_m"]:
                state, reason = self._stop("obstacle_too_close")
                heading, linear, angular = 0.0, 0.0, 0.0
            else:
                linear = self._adaptive_linear(available, angular)
                creep = config.get("creep_speed", 0.0)
                if creep and linear < creep and available > config["stop_distance_m"] + CREEP_MARGIN_M:
                    linear = creep  # never crawl below this while the heading is passable; stop rules still apply
                if config["cruise_speed"] > MAX_UNCALIBRATED_SPEED_MPS and state != FORWARD:
                    self.clear_scans = 0
                    linear = min(linear, config["slow_speed"])
                elif self.high_speed_trial:
                    front_observed = self._heading_observed(angle_min, angle_increment, ranges, range_min, range_max)
                    linear = min(linear, self._trial_linear_limit(available, front_observed))
                if self.braking_profile is not None:
                    linear = min(linear, self.braking_profile.speed_limit(available))
                    if linear == 0:
                        state, reason = self._stop("braking_clearance")
                        heading, angular = 0.0, 0.0
        if reason in ("route_corner", "route_detour", "route_rejoin", "route_direction_turn", "route_direction_avoid"):
            linear = min(linear, config["slow_speed"])
        rate = config.get("steer_rate", 0.0)
        if state == STOP:
            self._last_angular = 0.0
        elif rate:
            angular = max(self._last_angular - rate, min(self._last_angular + rate, angular))
            self._last_angular = angular
        return {
            "state": state, "reason": reason, "linear": linear, "angular": angular,
            "heading_deg": heading,
            # Clear distance per heading (degrees, + is left), so a log shows which directions were blocked.
            "profile_m": dict((str(int(round(h))), round(free[h], 2)) for h in free),
            "free_m": {
                "left": round(max([free[h] for h in free if h > 0] or [0.0]), 3),
                "center": round(free[0.0], 3),
                "right": round(max([free[h] for h in free if h < 0] or [0.0]), 3),
            },
            "valid_fraction": round(valid, 3), "clusters": len(clusters),
        }

    def lost_scan(self):
        state, reason = self._stop("no_scan")
        return {"state": state, "reason": reason, "linear": 0.0, "angular": 0.0}

    def _stop(self, reason):
        self.side = 0
        self.previous_heading = 0.0
        self.clear_scans = 0
        return STOP, reason

    def _heading_observed(self, angle_min, increment, ranges, range_min, range_max, heading=0.0):
        observed, total = 0, 0
        start = angle_min + math.radians(self.config["lidar_yaw_deg"] - heading)
        for index, distance in enumerate(ranges):
            if math.cos(start + index * increment) >= TRIAL_FRONT_SECTOR_COS:
                total += 1
                observed += range_min <= distance <= range_max
        return total > 0 and observed * 2 >= total

    def _trial_linear_limit(self, available, front_observed):
        ceiling = self.config["cruise_speed"]
        far = self.config["look_ahead_m"]
        long_clearance = (self.config["slow_distance_m"] + far) / 2
        low_speed = MAX_UNCALIBRATED_SPEED_MPS
        if available <= long_clearance or not front_observed:
            self.clear_scans = 0
            return low_speed
        self.clear_scans += 1
        if self.clear_scans < TRIAL_CLEAR_SCANS:
            return low_speed
        by_space = low_speed + (ceiling - low_speed) * (available - long_clearance) / (far - long_clearance)
        by_ramp = low_speed + (self.clear_scans - TRIAL_CLEAR_SCANS + 1) * TRIAL_SPEED_STEP_MPS
        return min(by_space, by_ramp)

    def _adaptive_linear(self, available, angular):
        config = self.config
        stop, go, clear = config["stop_distance_m"], config["go_distance_m"], config["slow_distance_m"]
        slow, cruise = config["slow_speed"], config["cruise_speed"]
        if available < go:
            # Slow further even when the current heading is still passable.
            clearance_speed = slow * (available - stop) / (go - stop)
        elif available >= clear:
            clearance_speed = cruise
        else:
            clearance_speed = slow + (cruise - slow) * (available - go) / (clear - go)
        turn_speed = cruise - (cruise - slow) * abs(angular) / config["max_steer"]
        return min(clearance_speed, turn_speed)

    def _allowed(self, heading):
        return not any(abs(heading - centre) <= half for centre, half in self.banned_headings)

    def _choose(self, free):
        config = self.config
        center = free[0.0]
        if self._hold_left > 0:
            self._hold_left -= 1
        if center < config["stop_distance_m"]:
            return self._stop("obstacle_too_close") + (0.0,)
        if (self.adaptive_speed and self.previous_heading
                and config["slow_distance_m"] <= center < config["slow_distance_m"] + 0.08
                and free[self.previous_heading] >= config["slow_distance_m"]
                and self._allowed(self.previous_heading)):
            state = AVOID_LEFT if self.previous_heading > 0 else AVOID_RIGHT
            return state, "keep_gap_heading", self.previous_heading
        if center >= config["slow_distance_m"] and self._allowed(0.0):
            self.side = 0
            self._hold_left = 0
            self.previous_heading = 0.0
            return FORWARD, "clear", 0.0
        # Turn early (an Ackermann car needs room): first look for a heading that is free as
        # far as "straight on" would need, then settle for one clearly better than ahead.
        # A banned heading is never chosen, even when the LiDAR says it is clear: that is how the car got stuck.
        candidates = [h for h in free if self._allowed(h)]
        if not candidates:
            return self._stop("blocked_direction") + (0.0,)
        better = center + 0.1
        best = max(free[h] for h in candidates)
        open_headings = [h for h in candidates if free[h] >= config["slow_distance_m"]]
        if not open_headings:
            open_headings = [h for h in candidates if free[h] >= max(config["go_distance_m"], better)]
        if not open_headings:
            if best < better:
                if not self._allowed(0.0):
                    return self._stop("blocked_direction") + (0.0,)  # slowly straight on is the banned way
                self.previous_heading = 0.0
                return SLOW, "no_better_heading", 0.0
            open_headings = [h for h in candidates if free[h] >= best - 0.05]

        def cost(h):
            other_side = self.side and h * self.side < 0
            return (abs(h) + (KEEP_SIDE_PENALTY_DEG if other_side else 0.0), -free[h], -h)

        if self._hold_left > 0 and self.side:
            same_side = [h for h in open_headings if h * self.side > 0]
            if same_side:
                open_headings = same_side
        heading = min(open_headings, key=cost)
        new_side = 1 if heading > 0 else -1
        if new_side != self.side:
            self._hold_left = int(config.get("side_hold_scans", 0))
        self.side = new_side
        self.previous_heading = heading
        if heading > 0:
            return AVOID_LEFT, "gap_left", heading
        return AVOID_RIGHT, "gap_right", heading

    def _choose_route(self, free, target, detour=None, observed=None, cornering=False):
        config = self.config
        if free[0.0] < config["stop_distance_m"]:
            return self._stop("obstacle_too_close") + (0.0,)
        if abs(target) > 65.0:
            return self._stop("route_behind_car") + (0.0,)
        desired = max(-45.0, min(45.0, target))
        forward = [h for h in free if abs(h) <= 45.0]
        nearest = min(forward, key=lambda h: abs(h - desired))
        candidates = [h for h in forward if abs(h - desired) <= 15.0 and free[h] >= config["go_distance_m"]]
        mode = "route_corner" if cornering else "route_tracking"
        if detour is not None:
            probe, side, can_rejoin = detour
            if side and can_rejoin and free[nearest] >= config["go_distance_m"]:
                candidates = [h for h in candidates if probe(h) is not None and observed(h)]
                if candidates:
                    mode = "route_rejoin"
            if mode != "route_rejoin" and (side or free[nearest] < config["go_distance_m"]):
                heading = self._detour_heading(forward, free, desired, probe, side, observed)
                if heading is None:
                    return self._stop("route_blocked") + (0.0,)
                candidates = [heading]
                mode = "route_detour"
        if not candidates:
            return self._stop("route_blocked") + (0.0,)
        heading = min(candidates, key=lambda h: (abs(h - desired), -free[h]))
        if heading == 0:
            state = FORWARD if mode == "route_tracking" and free[0.0] >= config["slow_distance_m"] else SLOW
        else:
            state = AVOID_LEFT if heading > 0 else AVOID_RIGHT
        return state, mode, heading

    def _choose_direction(self, free, target, observed, cornering):
        config = self.config
        if free[0.0] <= config["stop_distance_m"]:
            return self._stop("obstacle_too_close") + (0.0,)
        desired = max(-45.0, min(45.0, target))
        headings = [h for h in free if abs(h) <= 45.0 and free[h] >= config["go_distance_m"]]
        if abs(target) > 65.0:
            headings = [h for h in headings if h * target > 0.0 and abs(h) >= 15.0]

        def score(heading):
            changes_side = heading * self.previous_heading < 0.0 and abs(heading - desired) > 15.0
            return (abs(heading - desired) + (KEEP_SIDE_PENALTY_DEG if changes_side else 0.0), -free[heading])

        heading = next((h for h in sorted(headings, key=score) if observed(h)), None)
        if heading is None:
            return self._stop("route_blocked") + (0.0,)
        self.previous_heading = heading
        mode = "route_direction"
        if abs(heading - desired) > 15.0:
            mode = "route_direction_avoid"
        elif cornering or abs(target) > 35.0:
            mode = "route_direction_turn"
        if heading == 0.0:
            state = FORWARD if mode == "route_direction" and free[0.0] >= config["slow_distance_m"] else SLOW
        else:
            state = AVOID_LEFT if heading > 0.0 else AVOID_RIGHT
        return state, mode, heading

    def _detour_heading(self, headings, free, desired, probe, side, observed):
        candidates = []
        for heading in headings:
            if free[heading] < self.config["go_distance_m"]:
                continue
            offset = probe(heading)
            if offset is None or (side and side * offset < 0.10) or (not side and abs(offset) < 0.12):
                continue
            # Maintain lateral room to clear the obstacle until the path back opens.
            score = (abs(abs(offset) - 0.28), abs(heading - desired), -free[heading])
            candidates.append((score, heading))
        for _, heading in sorted(candidates):
            if observed(heading):
                return heading
        return None

    def _command(self, state, heading):
        config = self.config
        if state == STOP:
            return 0.0, 0.0
        if state == FORWARD:
            return config["cruise_speed"], 0.0
        steer = config["steer_gain"] * math.radians(heading)
        limit = config["max_steer"]
        return config["slow_speed"], max(-limit, min(limit, steer))
