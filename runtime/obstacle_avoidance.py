# -*- coding: utf-8 -*-
"""LiDAR obstacle avoidance: decide forward / slow / avoid left / avoid right / stop.

Pure standard library, Python 2.7 and 3.6+, no ROS. It only returns a
decision; publishing a command is the caller's job.

Car frame: x forward, y left, origin at base_footprint. ``lidar_yaw_deg`` turns
laser angles into car angles. Command sign: positive ``angular`` steers left
(seen on jetracer-5 with the wheels raised).

Known limits: LiDAR only. It does not see lane markings or objects below the
scan plane, treats "no return" as free space, and does not steer back to the
lane after avoiding. Lane following has to supply that later.
"""
from __future__ import division

import io
import json
import math

FORWARD = "forward"
SLOW = "slow"
AVOID_LEFT = "avoid_left"
AVOID_RIGHT = "avoid_right"
STOP = "stop"
STRIP_TOLERANCE_M = 0.1  # depth noise allowed on the face of the obstacle ahead
SIDES = ("left", "right")

FLOAT_KEYS = (
    "lidar_yaw_deg", "lidar_x_m", "lidar_y_m",
    "car_half_width_m", "car_front_m", "safety_margin_m",
    "stop_distance_m", "slow_distance_m", "look_ahead_m", "lane_shift_m",
    "cluster_gap_m", "min_valid_fraction", "max_scan_age_s",
    "cruise_speed", "slow_speed", "avoid_steer",
)
INT_KEYS = ("min_cluster_points", "clear_cycles")
POSITIVE_KEYS = (
    "car_half_width_m", "car_front_m", "stop_distance_m", "slow_distance_m", "look_ahead_m",
    "lane_shift_m", "cluster_gap_m", "max_scan_age_s", "min_cluster_points", "clear_cycles",
)
NON_NEGATIVE_KEYS = ("safety_margin_m", "cruise_speed", "slow_speed", "avoid_steer")
NOTE_KEYS = ("schema_version", "provenance")


def _is_number(value):
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and not math.isinf(value) and not math.isnan(value))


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
    for key in NON_NEGATIVE_KEYS:
        if config[key] < 0:
            raise ValueError("{} must not be negative".format(key))
    if not 0.0 <= config["min_valid_fraction"] <= 1.0:
        raise ValueError("min_valid_fraction must be between 0 and 1")
    if not config["stop_distance_m"] < config["slow_distance_m"] <= config["look_ahead_m"]:
        raise ValueError("need stop_distance_m < slow_distance_m <= look_ahead_m")
    return dict((key, config[key]) for key in FLOAT_KEYS + INT_KEYS)


def load_config(path):
    with io.open(path, encoding="utf-8") as stream:
        return validate_config(json.load(stream))


def scan_points(angle_min, angle_increment, ranges, range_min, range_max, config):
    """Valid returns in the car frame, in scan order, and the fraction of valid beams."""
    yaw = math.radians(config["lidar_yaw_deg"])
    points, valid, total = [], 0, 0
    for index, distance in enumerate(ranges):
        total += 1
        distance = float(distance)
        if math.isnan(distance) or math.isinf(distance) or not range_min <= distance <= range_max:
            continue
        valid += 1
        angle = angle_min + index * angle_increment + yaw
        x = config["lidar_x_m"] + distance * math.cos(angle)
        y = config["lidar_y_m"] + distance * math.sin(angle)
        # Returns from inside the car's own outline are the car, not obstacles.
        if x <= config["car_front_m"] and abs(y) <= config["car_half_width_m"] and x >= -config["car_front_m"]:
            continue
        points.append((x, y))
    return points, (valid / total if total else 0.0)


def obstacle_clusters(points, config):
    """Group neighbouring returns; drop groups too small to be more than noise."""
    gap = config["cluster_gap_m"]

    def close(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1]) <= gap

    clusters = []
    for point in points:
        if clusters and close(clusters[-1][-1], point):
            clusters[-1].append(point)
        else:
            clusters.append([point])
    # A full scan is a circle: the last group may continue into the first one.
    if len(clusters) > 1 and close(clusters[-1][-1], clusters[0][0]):
        clusters[0] = clusters.pop() + clusters[0]
    return [cluster for cluster in clusters if len(cluster) >= config["min_cluster_points"]]


def nearest_blocker(clusters, offset_y, config, half=None):
    """(clear distance, blocker) for a straight corridor centred on offset_y.

    The distance is measured from the front bumper. ``blocker`` is None when the
    corridor is clear, else it describes the object that limits it, so a log can
    show why: the limiting point, the object's extent and its number of returns.
    """
    if half is None:
        half = config["car_half_width_m"] + config["safety_margin_m"]
    front = config["car_front_m"]
    nearest, point, found = config["look_ahead_m"], None, None
    for cluster in clusters:
        for x, y in cluster:
            ahead = x - front
            if 0.0 < ahead < nearest and abs(y - offset_y) <= half:
                nearest, point, found = ahead, (x, y), cluster
    if found is None:
        return nearest, None
    xs = [x - front for x, _ in found]
    ys = [y for _, y in found]
    return nearest, {
        "ahead_m": round(nearest, 3), "y_m": round(point[1], 3),
        "from_nose_m": [round(min(xs), 3), round(max(xs), 3)],
        "span_y_m": [round(min(ys), 3), round(max(ys), 3)],
        "points": len(found),
    }


def free_distance(clusters, offset_y, config):
    """Clear distance ahead of the front bumper in a straight corridor centred on offset_y."""
    return nearest_blocker(clusters, offset_y, config)[0]


def side_blocker(clusters, side, center_free, config):
    """Like nearest_blocker for the lane ``side`` (+1 left, -1 right) the car would move into.

    When lane_shift_m is more than twice the half width, there is a strip between
    the centre corridor and the side corridor that neither of them looks at. A
    return there that is clearly nearer than the obstacle ahead (a wall or kerb
    alongside) blocks that side too; the edges of the obstacle itself do not.
    """
    shift = config["lane_shift_m"]
    half = config["car_half_width_m"] + config["safety_margin_m"]
    free, blocker = nearest_blocker(clusters, side * shift, config)
    if shift > 2.0 * half:
        strip_free, strip_blocker = nearest_blocker(
            clusters, side * shift / 2.0, config, half=shift / 2.0 - half)
        if strip_free < center_free - STRIP_TOLERANCE_M and strip_free < free:
            return strip_free, strip_blocker
    return free, blocker


class Avoider(object):
    """Keeps the chosen side between scans so the car does not weave left and right."""

    def __init__(self, config, allowed_sides=SIDES):
        self.config = validate_config(config)
        if not set(allowed_sides) <= set(SIDES):
            raise ValueError("allowed_sides must be a subset of left, right")
        self.allowed_sides = tuple(side for side in SIDES if side in allowed_sides)
        self.side = None
        self._clear = 0

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0):
        config = self.config
        points, valid = scan_points(angle_min, angle_increment, ranges, range_min, range_max, config)
        clusters = obstacle_clusters(points, config)
        free, blockers = {}, {}
        free["center"], blockers["center"] = nearest_blocker(clusters, 0.0, config)
        for name, side in (("left", 1), ("right", -1)):
            free[name], blockers[name] = side_blocker(clusters, side, free["center"], config)
        if scan_age_s > config["max_scan_age_s"]:
            state, reason = self._stop("scan_too_old")
        elif valid < config["min_valid_fraction"]:
            state, reason = self._stop("too_few_valid_returns")
        else:
            state, reason = self._choose(free)
        linear, angular = self._command(state)
        return {
            "state": state, "reason": reason, "linear": linear, "angular": angular,
            "free_m": dict((key, round(value, 3)) for key, value in free.items()),
            "valid_fraction": round(valid, 3), "clusters": len(clusters),
            "blockers": blockers,
        }

    def lost_scan(self):
        """Decision for when scans stop arriving: there is nothing to measure."""
        state, reason = self._stop("no_scan")
        return {"state": state, "reason": reason, "linear": 0.0, "angular": 0.0}

    def _stop(self, reason):
        self.side, self._clear = None, 0
        return STOP, reason

    def _choose(self, free):
        stop, slow = self.config["stop_distance_m"], self.config["slow_distance_m"]
        center = free["center"]
        if center < stop:
            return self._stop("obstacle_too_close")
        if self.side is not None:
            self._clear = self._clear + 1 if center >= slow else 0
            if self._clear >= self.config["clear_cycles"]:
                self.side, self._clear = None, 0
                return FORWARD, "clear_after_avoiding"
            if free[self.side] >= stop:
                return self._avoid_state(), "keeping_side"
            self.side, self._clear = None, 0
        if center >= slow:
            return FORWARD, "clear"
        open_sides = [side for side in self.allowed_sides if free[side] >= slow]
        if open_sides:
            self.side = max(open_sides, key=lambda side: free[side])  # ties go left
            self._clear = 0
            return self._avoid_state(), "obstacle_ahead"
        return SLOW, "obstacle_ahead_no_open_side"

    def _avoid_state(self):
        return AVOID_LEFT if self.side == "left" else AVOID_RIGHT

    def _command(self, state):
        config = self.config
        if state == STOP:
            return 0.0, 0.0
        if state == FORWARD:
            return config["cruise_speed"], 0.0
        if state == SLOW:
            return config["slow_speed"], 0.0
        steer = config["avoid_steer"]
        return config["slow_speed"], steer if state == AVOID_LEFT else -steer
