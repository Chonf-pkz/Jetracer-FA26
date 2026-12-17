# -*- coding: utf-8 -*-
"""Bounded back-up recovery for a car that has stopped and cannot find a way on.

Pure standard library, Python 2.7 and 3.6+, no ROS. Wraps any follower with the usual interface
(``decide``, ``lost_scan``, ``config``) and returns the same kind of decision dict.

When the wrapped follower has been stopped for ``stuck_s`` with a reason it makes sense to back out of
(``route_blocked``, ``obstacle_too_close`` ...) the car:
  1. checks with the LiDAR that there is room behind it (the rear corridor, measured from the car's
     REAR END, which must be given: ``car_rear_m``);
  2. drives straight back, slowly, at most ``back_distance_m`` and never closer than ``rear_stop_m`` to
     anything behind;
  3. waits ``settle_s`` standing still, then hands control back (the wrapped follower, and its route if
     it has one, decide again from where the car is now).
Each try is counted. After ``max_attempts`` tries without ``progress_s`` of moving forward in between, it
gives up and the car stays stopped (``recovery_exhausted``). It never backs out for a sensor fault
(old scan, too few returns, lost scan), because then nothing behind the car can be trusted either.

What is NOT known yet on the car: that a negative ``linear.x`` reverses it, how far it keeps rolling after
the stop command in reverse, the car's rear end behind the LiDAR, and whether the body or battery hides
the LiDAR's view backwards. The distance backed is the command's speed times the time, not measured.
Test it with the wheels raised first.
"""
from __future__ import division

import math
import time

from runtime.obstacle_avoidance import STOP

REVERSE = "reverse"
RECOVERABLE = ("route_blocked", "route_behind_car", "obstacle_too_close", "no_better_heading")
SENSOR_FAULTS = ("scan_too_old", "too_few_valid_returns", "no_scan")

DEFAULTS = {
    "stuck_s": 1.0,           # stopped (or crawling) this long with a recoverable reason before backing out
    "crawl_speed": 0.03,     # m/s: commanded speed below this, without a stop, counts as stuck
    "back_distance_m": 0.35,  # the furthest one try goes back
    "min_back_m": 0.15,      # less room than this is not worth a try
    "back_speed": 0.15,      # m/s, commanded (the car's reverse speed is not measured)
    "back_steer": 0.0,       # steering while backing; 0 = straight (reverse steering sign is not verified)
    "rear_margin_m": 0.10,   # keep this much between the car's rear end and whatever is behind
    "rear_stop_m": 0.08,     # abort the move if the rear gap drops below this
    "look_back_m": 1.0,      # how far behind the car the LiDAR is asked to look
    "rear_tolerance_m": 0.03,  # returns up to this far inside the measured rear end still count as an obstacle
    "settle_s": 0.3,         # standing still after the move
    "max_attempts": 3,       # tries before giving up
    "progress_s": 3.0,       # driving forward this long resets the count of tries
}


def validate_params(params):
    merged = dict(DEFAULTS)
    merged.update(params or {})
    unknown = sorted(set(merged) - set(DEFAULTS))
    if unknown:
        raise ValueError("unknown recovery keys: {}".format(", ".join(unknown)))
    for key, value in merged.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or math.isnan(value) or math.isinf(value):
            raise ValueError("{} must be a finite number".format(key))
    for key in DEFAULTS:
        if key != "back_steer" and merged[key] <= 0:
            raise ValueError("{} must be positive".format(key))
    if merged["back_speed"] > 0.2:
        raise ValueError("back_speed above 0.2 m/s is not allowed for a recovery move")
    if abs(merged["back_steer"]) > 0.6:
        raise ValueError("back_steer must be within +-0.6")
    if merged["min_back_m"] > merged["back_distance_m"]:
        raise ValueError("min_back_m must not exceed back_distance_m")
    if merged["rear_stop_m"] >= merged["rear_margin_m"] + merged["min_back_m"]:
        raise ValueError("rear_stop_m must be less than rear_margin_m + min_back_m")
    return merged


class BackUpRecovery(object):
    def __init__(self, base, car_rear_m, params=None, clock=time.time):
        """car_rear_m: distance from the LiDAR centre to the car's rear end, measured with a ruler."""
        if isinstance(car_rear_m, bool) or not isinstance(car_rear_m, (int, float)) or not 0.02 <= car_rear_m <= 0.6:
            raise ValueError("car_rear_m (LiDAR centre to rear end) must be measured, between 0.02 and 0.6 m")
        self.base = base
        self.config = base.config
        self.car_rear_m = float(car_rear_m)
        self.params = validate_params(params)
        self.clock = clock
        self.attempts = 0
        self.total_backups = 0
        self._phase = "drive"
        self._stuck_since = None
        self._moving_since = None
        self._target_m = 0.0
        self._travelled_m = 0.0
        self._last = None
        self._until = 0.0
        self._why = None
        self._rear = None

    @property
    def high_speed_trial(self):
        return getattr(self.base, "high_speed_trial", False)

    def lost_scan(self):
        self._abort()
        return self.base.lost_scan()

    # ----- one scan -----------------------------------------------------------------------------

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0, **kwargs):
        args = (angle_min, angle_increment, ranges, range_min, range_max)
        now = self.clock()
        self._rear = self.rear_free_m(args)  # also logged on every decision, to check on an empty floor
        if self._phase != "drive" and scan_age_s > self.config["max_scan_age_s"]:
            self._abort()
            decision = self.base.decide(*args, scan_age_s=scan_age_s, **kwargs)
            return self._tag(decision)
        if self._phase == "back":
            return self._back(args, now)
        if self._phase == "settle":
            if now < self._until:
                return self._standing("recovery_settle")
            self._phase = "drive"
            self._reset_base()
        decision = self.base.decide(*args, scan_age_s=scan_age_s, **kwargs)
        return self._drive(decision, args, now)

    # ----- driving, watching for a stuck car ----------------------------------------------------

    def _drive(self, decision, args, now):
        params = self.params
        stopped = decision["linear"] == 0.0 and decision["state"] == STOP
        # Not stopped but commanded to move slower than crawl_speed: the adaptive speed falls to ~0 as the clearance
        # falls to the stop distance, so the car sits beside an obstacle at 0.01 m/s and never reaches "stop".
        crawling = 0.0 < decision["linear"] < params["crawl_speed"] and decision["state"] != STOP
        if decision["linear"] > 0.0 and not crawling:
            self._stuck_since = None
            self._moving_since = self._moving_since if self._moving_since is not None else now
            if now - self._moving_since >= params["progress_s"]:
                self.attempts = 0
            return self._tag(decision)
        self._moving_since = None
        if decision["reason"] in SENSOR_FAULTS or not (crawling or (stopped and decision["reason"] in RECOVERABLE)):
            self._stuck_since = None
            return self._tag(decision)
        if self._stuck_since is None:
            self._stuck_since = now
        if now - self._stuck_since < params["stuck_s"]:
            return self._tag(decision)
        self._stuck_since = None
        if self.attempts >= params["max_attempts"]:
            return self._tag(decision, "recovery_exhausted")
        room = self._rear - params["rear_margin_m"]
        if room < params["min_back_m"]:
            return self._tag(decision, "recovery_no_room", rear_free=room + params["rear_margin_m"])
        self.attempts += 1
        self.total_backups += 1
        self._why = "crawl" if crawling else decision["reason"]
        self._target_m = min(params["back_distance_m"], room)
        self._travelled_m = 0.0
        self._last = now
        self._phase = "back"
        return self._reversing(room + params["rear_margin_m"])

    def _back(self, args, now):
        params = self.params
        step = min(max(now - self._last, 0.0), 0.3) if self._last is not None else 0.0
        self._last = now
        self._travelled_m += step * params["back_speed"]
        rear = self._rear
        if rear < params["rear_stop_m"]:
            self._finish()
            return self._standing("recovery_rear_blocked", rear_free=rear)
        if self._travelled_m >= self._target_m:
            self._finish()
            return self._standing("recovery_done", rear_free=rear)
        return self._reversing(rear)

    def _finish(self):
        self._phase, self._until = "settle", self.clock() + self.params["settle_s"]

    def _abort(self):
        self._phase = "drive"
        self._stuck_since = None
        self._moving_since = None

    def _reset_base(self):
        reset = getattr(self.base, "reset", None)
        if callable(reset):
            reset()
        else:
            for name in ("follower", "plan"):  # a planned route restarts from the new position
                if hasattr(self.base, name):
                    setattr(self.base, name, None)
            if hasattr(self.base, "_force_replan"):
                self.base._force_replan = True
            if hasattr(self.base, "_hold"):
                self.base._hold = 0
            node = self.base  # a gap follower inside keeps its turning side; start the next try with no preference
            for _ in range(4):
                if hasattr(node, "_hold_left"):
                    node.side, node._hold_left, node._last_angular = 0, 0, 0.0
                    break
                node = getattr(node, "gap", None) or getattr(node, "base", None)
                if node is None:
                    break
            if hasattr(self.base, "previous"):  # RouteFollower: it was not called while backing, so the pose
                self.base.previous = None       # moved by the whole back-up and would read as a pose jump

    # ----- what is behind the car ---------------------------------------------------------------

    def rear_free_m(self, args):
        """Clear distance behind the car's rear end, in a straight corridor as wide as the car (+ margin).

        Works on the raw returns, not scan_points(): that drops everything inside the car's assumed outline,
        which would hide something right behind a rear end shorter than ``car_front_m``."""
        angle_min, increment, ranges, range_min, range_max = args
        config = self.config
        yaw = math.radians(config["lidar_yaw_deg"])
        half = config["car_half_width_m"] + config["safety_margin_m"]
        nearest = self.params["look_back_m"]
        for index, distance in enumerate(ranges):
            distance = float(distance)
            if math.isnan(distance) or math.isinf(distance) or not range_min <= distance <= range_max:
                continue
            angle = angle_min + index * increment + yaw
            x = config["lidar_x_m"] + distance * math.cos(angle)
            y = config["lidar_y_m"] + distance * math.sin(angle)
            behind = -x - self.car_rear_m  # beyond the rear end
            if behind <= -self.params["rear_tolerance_m"]:
                continue  # well inside the car's own outline
            if behind < nearest and abs(y) <= half:
                nearest = max(behind, 0.0)
        return nearest

    # ----- decisions ----------------------------------------------------------------------------

    def _reversing(self, rear_free):
        params = self.params
        return {
            "state": REVERSE, "reason": "recovery_backup", "linear": -params["back_speed"],
            "angular": params["back_steer"], "heading_deg": 0.0,
            "free_m": {"left": None, "center": None, "right": None},
            "recovery_attempt": self.attempts, "recovery_after": self._why,
            "recovery_target_m": round(self._target_m, 3), "recovery_travelled_m": round(self._travelled_m, 3),
            "recovery_rear_free_m": round(rear_free, 3),
        }

    def _standing(self, reason, rear_free=None):
        decision = {"state": STOP, "reason": reason, "linear": 0.0, "angular": 0.0, "heading_deg": 0.0,
                    "free_m": {"left": None, "center": None, "right": None},
                    "recovery_attempt": self.attempts, "recovery_after": self._why,
                    "recovery_travelled_m": round(self._travelled_m, 3)}
        if rear_free is not None:
            decision["recovery_rear_free_m"] = round(rear_free, 3)
        return decision

    def _tag(self, decision, reason=None, rear_free=None):
        if reason is not None:
            decision = dict(decision, reason=reason)
        decision["recovery_attempt"] = self.attempts
        decision["recovery_rear_free_m"] = round(self._rear if rear_free is None else rear_free, 3)
        return decision
