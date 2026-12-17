# -*- coding: utf-8 -*-
"""Keep the car in the middle of the road from one LiDAR scan. No camera, no map.

Pure standard library, Python 2.7 and 3.6+, no ROS. Wraps a GapFollower and has
the same interface (``decide``, ``lost_scan``, ``config``), so the node and the
route follower can use either.

Why: follow-the-gap steers to the *nearest free heading*, so on a straight road
it drifts until a wall is close and then hugs it. This adds the missing term:
the lateral position between the walls.

How, on each scan whose front is clear (the wrapped follower said ``clear``):
  1. Take returns beside the car (x from x_back_m to x_front_m, up to side_max_m
     away) on each side and fit a wall line y = a + b*x to the nearest band.
  2. Both walls: aim at the midpoint of the two lines ``lookahead_m`` ahead.
     One wall (junction or opening on the other side): aim at half_road_m from
     that wall, so an opening does not pull the car into it. No wall: straight.
  3. steer = steer_gain * atan2(y_target, lookahead_m), limited and smoothed.
When the front is not clear (a corner, an obstacle) the wrapped follower decides
unchanged. Positive angular steers left, y is positive to the left.

Known limits: LiDAR only, so it needs walls or objects beside the road; it does
not choose which way to turn at a junction; the half-road width is a parameter,
not measured live; the car's real turning radius is not measured.
"""
from __future__ import division

import math

from runtime.obstacle_avoidance import FORWARD, scan_points

DEFAULTS = {
    "half_road_m": 0.38,     # distance from the road centre to a wall; used when only one wall is seen
    "side_max_m": 0.80,      # a return farther than this to the side is not a wall of this road
    "open_m": 0.65,          # a wall nearer than this counts as a wall; farther means an opening
    "x_back_m": -0.25,       # side window, car frame: behind the LiDAR ...
    "x_front_m": 0.75,       # ... to ahead of it
    "lookahead_m": 0.70,     # distance ahead of the LiDAR where the centre is aimed at
    "min_points": 5,         # returns needed to call something a wall
    "band_m": 0.12,          # returns this close to the nearest wall distance belong to it
    "min_span_m": 0.30,      # shorter wall pieces give no slope, only a distance
    "max_wall_deg": 35.0,    # steeper fitted walls are treated as noise
    "max_steer": 0.35,       # centring steering limit (the follower's own max_steer still applies)
    "smoothing": 0.6,        # weight of the new steering value against the previous one
}


def validate_params(params):
    merged = dict(DEFAULTS)
    merged.update(params or {})
    unknown = sorted(set(merged) - set(DEFAULTS))
    if unknown:
        raise ValueError("unknown centering keys: {}".format(", ".join(unknown)))
    for key, value in merged.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or math.isnan(value) or math.isinf(value):
            raise ValueError("{} must be a finite number".format(key))
    for key in ("half_road_m", "side_max_m", "open_m", "lookahead_m", "band_m", "min_span_m", "max_steer",
                "max_wall_deg", "min_points"):
        if merged[key] <= 0:
            raise ValueError("{} must be positive".format(key))
    if not 0.0 < merged["smoothing"] <= 1.0:
        raise ValueError("smoothing must be in (0, 1]")
    if merged["x_back_m"] >= merged["x_front_m"]:
        raise ValueError("x_back_m must be less than x_front_m")
    return merged


def _median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    return ordered[middle] if len(ordered) % 2 else 0.5 * (ordered[middle - 1] + ordered[middle])


def fit_wall(points, sign, params):
    """Wall on one side (+1 left, -1 right) as (a, b, count), y = a + b*x in the car frame, or None."""
    side = [(x, y) for x, y in points
            if params["x_back_m"] <= x <= params["x_front_m"] and 0.05 < sign * y <= params["side_max_m"]]
    if len(side) < params["min_points"]:
        return None
    distances = sorted(sign * y for _, y in side)
    reference = _median(distances[:max(int(params["min_points"]), len(distances) // 2)])
    if reference > params["open_m"]:
        return None
    wall = [(x, y) for x, y in side if abs(sign * y - reference) <= params["band_m"]]
    if len(wall) < params["min_points"]:
        return None
    xs = [x for x, _ in wall]
    ys = [y for _, y in wall]
    mean_x, mean_y = sum(xs) / len(xs), sum(ys) / len(ys)
    spread = sum((x - mean_x) ** 2 for x in xs)
    slope = 0.0
    if max(xs) - min(xs) >= params["min_span_m"] and spread > 1e-9:
        slope = sum((x - mean_x) * (y - mean_y) for x, y in wall) / spread
        limit = math.tan(math.radians(params["max_wall_deg"]))
        slope = max(-limit, min(limit, slope))
    return mean_y - slope * mean_x, slope, len(wall)


def centre_target(left, right, params):
    """(mode, lateral offset of the centre at the car, lateral position of the centre at the lookahead)."""
    ahead = params["lookahead_m"]
    if left and right:
        return ("both", (left[0] + right[0]) / 2.0,
                ((left[0] + left[1] * ahead) + (right[0] + right[1] * ahead)) / 2.0)
    if left:
        return "left", left[0] - params["half_road_m"], left[0] + left[1] * ahead - params["half_road_m"]
    if right:
        return "right", right[0] + params["half_road_m"], right[0] + right[1] * ahead + params["half_road_m"]
    return "open", 0.0, 0.0


class CenteringFollower(object):
    def __init__(self, gap, params=None):
        self.gap = gap
        self.config = gap.config
        self.params = validate_params(params)
        self.previous = 0.0

    @property
    def high_speed_trial(self):
        return self.gap.high_speed_trial

    def lost_scan(self):
        self.previous = 0.0
        return self.gap.lost_scan()

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0, **kwargs):
        decision = self.gap.decide(angle_min, angle_increment, ranges, range_min, range_max,
                                   scan_age_s=scan_age_s, **kwargs)
        if (kwargs.get("target_heading") is not None or decision["state"] != FORWARD
                or decision["reason"] != "clear"):
            self.previous = decision["angular"]
            decision["center_mode"] = "follow_gap"
            return decision
        config, params = self.config, self.params
        points, _ = scan_points(angle_min, angle_increment, ranges, range_min, range_max, config)
        left, right = fit_wall(points, 1, params), fit_wall(points, -1, params)
        mode, offset, target_y = centre_target(left, right, params)
        heading = math.atan2(target_y, params["lookahead_m"])
        limit = min(params["max_steer"], config["max_steer"])
        wanted = max(-limit, min(limit, config["steer_gain"] * heading))
        angular = params["smoothing"] * wanted + (1.0 - params["smoothing"]) * self.previous
        self.previous = angular
        cruise, slow = config["cruise_speed"], config["slow_speed"]
        decision["linear"] = min(decision["linear"], cruise - (cruise - slow) * abs(angular) / config["max_steer"])
        decision["angular"] = angular
        decision["heading_deg"] = math.degrees(heading)
        decision["reason"] = "center_" + mode
        decision["center_mode"] = mode
        decision["center_offset_m"] = round(offset, 3)  # centre of the road relative to the car, + is to the left
        decision["center_left_m"] = round(left[0], 3) if left else None
        decision["center_right_m"] = round(-right[0], 3) if right else None
        decision["center_wall_deg"] = round(math.degrees(math.atan(
            (left[1] + right[1]) / 2.0 if left and right else (left or right or (0, 0))[1])), 1)
        return decision
