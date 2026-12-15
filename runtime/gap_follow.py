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
KEEP_SIDE_PENALTY_DEG = 20.0  # how much harder a turn may be before the car changes its mind


def validate_config(config):
    """Return the parameters only; every one is required, unknown keys are errors."""
    unknown = sorted(set(config) - set(FLOAT_KEYS) - set(INT_KEYS) - set(NOTE_KEYS))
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
    return dict((key, config[key]) for key in FLOAT_KEYS + INT_KEYS)


def load_config(path):
    with io.open(path, encoding="utf-8") as stream:
        return validate_config(json.load(stream))


class GapFollower(object):
    def __init__(self, config, allowed_sides=("left", "right")):
        self.config = validate_config(config)
        if not set(allowed_sides) <= set(("left", "right")):
            raise ValueError("allowed_sides must be a subset of left, right")
        self.side = 0  # +1 turning left, -1 turning right, 0 straight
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

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0):
        config = self.config
        points, valid = scan_points(angle_min, angle_increment, ranges, range_min, range_max, config)
        clusters = obstacle_clusters(points, config)
        free = self.free_by_heading([point for cluster in clusters for point in cluster])
        heading = 0.0
        if scan_age_s > config["max_scan_age_s"]:
            state, reason = self._stop("scan_too_old")
        elif valid < config["min_valid_fraction"]:
            state, reason = self._stop("too_few_valid_returns")
        else:
            state, reason, heading = self._choose(free)
        linear, angular = self._command(state, heading)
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
        return STOP, reason

    def _choose(self, free):
        config = self.config
        center = free[0.0]
        if center < config["stop_distance_m"]:
            return self._stop("obstacle_too_close") + (0.0,)
        if center >= config["slow_distance_m"]:
            self.side = 0
            return FORWARD, "clear", 0.0
        # Turn early (an Ackermann car needs room): first look for a heading that is free as
        # far as "straight on" would need, then settle for one clearly better than ahead.
        better = center + 0.1
        best = max(free.values())
        open_headings = [h for h in free if free[h] >= config["slow_distance_m"]]
        if not open_headings:
            open_headings = [h for h in free if free[h] >= max(config["go_distance_m"], better)]
        if not open_headings:
            if best < better:
                return SLOW, "no_better_heading", 0.0
            open_headings = [h for h in free if free[h] >= best - 0.05]

        def cost(h):
            other_side = self.side and h * self.side < 0
            return (abs(h) + (KEEP_SIDE_PENALTY_DEG if other_side else 0.0), -free[h], -h)

        heading = min(open_headings, key=cost)
        self.side = 1 if heading > 0 else -1
        if heading > 0:
            return AVOID_LEFT, "gap_left", heading
        return AVOID_RIGHT, "gap_right", heading

    def _command(self, state, heading):
        config = self.config
        if state == STOP:
            return 0.0, 0.0
        if state == FORWARD:
            return config["cruise_speed"], 0.0
        steer = config["steer_gain"] * math.radians(heading)
        limit = config["max_steer"]
        return config["slow_speed"], max(-limit, min(limit, steer))
