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

Turning round in a dead end (optional, off unless ``kturn_after`` > 0; design in docs/smartcity-quay-dau.md).
Backing straight out of a dead end only brings the car back to the same blocked way. When the straight
back-ups have been tried ``kturn_after`` times and the way ahead is still shut, the car turns round in
several strokes instead: reverse with the wheels one way, forward with the other, and so on, each stroke
ending when the LiDAR says the swept outline would come within ``kturn_stop_m`` of something, or at
``kturn_stroke_m``. It is done as soon as the straight corridor ahead is free for ``kturn_clear_m``; after
``kturn_max_strokes`` it gives up and the attempt is counted like any other.
Measured on jetracer-5 on 19/12 with tools/turn_test.py (one run per value, four of them cut short by the
LiDAR guard): the steering saturates, 0.4 and 0.6 give the same 0.42 m rear-axle turning radius (about 20
degrees); a reverse pass with the SAME command turns the heading the OTHER way (the wheel angle is kept,
not inverted). So to turn the heading by ``d`` (+1 left, -1 right) the command is ``angular = +d * steer``
going forward and ``angular = -d * steer`` going backward. One pair of runs only.
"""
from __future__ import division

import math
import time

from runtime.obstacle_avoidance import STOP

REVERSE = "reverse"
KTURN_FORWARD = "kturn_forward"
RECOVERABLE = ("route_blocked", "route_behind_car", "obstacle_too_close", "no_better_heading", "blocked_direction")
STEER_SATURATION = 0.4   # |angular| from which the steering is at full lock. MEASURED 19/12: 0.4 and 0.6 gave the same radius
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
    "progress_s": 3.0,       # driving forward this long resets the count of tries ...
    "progress_m": 0.6,       # ... and only if it also went this far forward (estimated from the commands), at least
                             # back_distance_m + 0.2: creeping back into the wall it just backed away from is no progress
    # ---- turning round in several strokes; kturn_after 0 = off (the behaviour above is unchanged) ----
    "kturn_after": 0,        # straight back-ups tried before turning round; 0 = never turn round
    "kturn_steer": 0.4,      # |angular| in a stroke. MEASURED 19/12: 0.4 and 0.6 both give the full lock
    "kturn_radius_m": 0.42,  # rear-axle turning radius at full lock. MEASURED 19/12 (0.422 / 0.423 / 0.427 / 0.402 m)
    "rear_axle_m": 0.135,    # rear axle behind the LiDAR centre. RULER 18/12, not checked by a second person
    "kturn_speed": 0.15,     # m/s, commanded (the real speed measured 19/12 was 0.13)
    "kturn_stroke_m": 0.45,  # the furthest one stroke goes (open loop: speed times time)
    "kturn_min_stroke_m": 0.10,  # a stroke with less swept room than this is not worth starting
    "kturn_margin_m": 0.02,  # kept between the swept outline (LiDAR-measured nose, tail, half width) and anything
    "kturn_stop_m": 0.06,    # stop a stroke when the swept room ahead drops below this (the car coasts)
    "kturn_settle_s": 0.6,   # standing still between strokes (the speed controller needs neutral to change direction)
    "kturn_max_strokes": 7,  # strokes in one turn round. Simulated 0.58 m dead end: this rule needs 6 to 7 (a planner 3 to 4)
    "kturn_clear_m": 0.6,    # the corridor ahead free this far = facing a way out, so the turn is done
    # ---- remembering where the car got stuck, so the follower does not pick the same way again ----
    "ban_s": 0,              # 0 = off. Seconds the direction the car was facing when it got stuck stays banned
    "ban_after": 0,          # the direction is banned only when this many tries were already made: 0 = at the first stuck
                             # (but then a narrow door the car faced too close to see is banned too: back up and look first)
    "ban_half_deg": 25.0,    # the banned sector is this many degrees either side of that direction
    "speed_factor": 0.87,    # real speed / commanded speed, MEASURED 19/12 (0.85 to 0.89); only used to estimate heading
}
ZERO_OK = ("back_steer", "kturn_after", "ban_s", "ban_after")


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
        if key not in ZERO_OK and merged[key] <= 0:
            raise ValueError("{} must be positive".format(key))
    if merged["back_speed"] > 0.2:
        raise ValueError("back_speed above 0.2 m/s is not allowed for a recovery move")
    if abs(merged["back_steer"]) > 0.6:
        raise ValueError("back_steer must be within +-0.6")
    if merged["kturn_after"] < 0 or merged["kturn_after"] != int(merged["kturn_after"]):
        raise ValueError("kturn_after must be a whole number, 0 or more")
    if merged["kturn_after"] and merged["kturn_after"] >= merged["max_attempts"]:
        raise ValueError("kturn_after must be less than max_attempts, or no attempt is left to turn round")
    if merged["kturn_steer"] > 0.6:
        raise ValueError("kturn_steer must be at most 0.6")
    if merged["kturn_speed"] > 0.2:
        raise ValueError("kturn_speed above 0.2 m/s is not allowed for a recovery move")
    if merged["kturn_min_stroke_m"] > merged["kturn_stroke_m"]:
        raise ValueError("kturn_min_stroke_m must not exceed kturn_stroke_m")
    if not 0 < merged["ban_half_deg"] <= 60:
        raise ValueError("ban_half_deg must be within (0, 60]")
    if merged["ban_after"] < 0 or merged["ban_after"] >= merged["max_attempts"]:
        raise ValueError("ban_after must be within 0 and max_attempts - 1")
    if merged["ban_s"] < 0 or merged["ban_s"] > 120:
        raise ValueError("ban_s must be within 0 and 120 s")
    if not 0.3 <= merged["speed_factor"] <= 1.2:
        raise ValueError("speed_factor must be within 0.3 and 1.2")
    if merged["kturn_clear_m"] > merged["look_back_m"]:
        raise ValueError("kturn_clear_m must not exceed look_back_m (the LiDAR is only asked to look that far)")
    if merged["min_back_m"] > merged["back_distance_m"]:
        raise ValueError("min_back_m must not exceed back_distance_m")
    if merged["rear_stop_m"] >= merged["rear_margin_m"] + merged["min_back_m"]:
        raise ValueError("rear_stop_m must be less than rear_margin_m + min_back_m")
    return merged


def _inside(rect, x, y):
    return rect[0] <= x <= rect[1] and abs(y) <= rect[2]


def swept_clearance(points, body, outline, centre, heading_per_m, max_m, step_m=0.02):
    """How far the car can move along a circle before ``outline`` touches one of ``points``.

    Everything is in the car frame now (x forward, y left, the LiDAR centre at the origin). ``body`` and ``outline``
    are (x_min, x_max, half_width): the car itself and the car plus the safety margin. A point inside ``body`` is the
    car's own parts and is ignored. ``centre`` is the turning centre (on the rear axle line). ``heading_per_m`` is the
    heading change in rad per metre of path, positive counter-clockwise: the car turns about ``centre`` by that
    angle, which for the fixed points is the same as turning them the other way. Returns metres, in steps of
    ``step_m``, at most ``max_m``; 0.0 when the very first step already touches something."""
    cx, cy = centre
    candidates = [(x - cx, y - cy) for x, y in points if not _inside(body, x, y)]
    steps = int(math.ceil(max_m / step_m - 1e-9))
    for k in range(1, steps + 1):
        angle = heading_per_m * k * step_m
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        for dx, dy in candidates:
            if _inside(outline, cx + dx * cos_a + dy * sin_a, cy - dx * sin_a + dy * cos_a):
                return min((k - 1) * step_m, max_m)
    return max_m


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
        self._kt = None  # the turn round in progress: {"turn", "gear", "stroke", "travelled", "arc", "ended"}
        self._yaw = 0.0          # heading estimated from the commands (rad, + left), NOT measured: no odometry here
        self._command = (0.0, 0.0)
        self._command_at = None
        self._bans = []          # (heading in the estimated frame, expires_at, half width in degrees)
        self._forward_m = 0.0    # estimated distance driven forward since the last try began

    @property
    def high_speed_trial(self):
        return getattr(self.base, "high_speed_trial", False)

    def lost_scan(self):
        self._abort()
        self._command, self._command_at = (0.0, 0.0), self.clock()
        return self.base.lost_scan()

    # ----- one scan -----------------------------------------------------------------------------

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0, **kwargs):
        now = self.clock()
        self._integrate(now)
        decision = self._decide(angle_min, angle_increment, ranges, range_min, range_max, scan_age_s, now, kwargs)
        self._command, self._command_at = (decision["linear"], decision["angular"]), now
        return decision

    def _decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s, now, kwargs):
        args = (angle_min, angle_increment, ranges, range_min, range_max)
        self._rear = self.rear_free_m(args)  # also logged on every decision, to check on an empty floor
        if self._phase != "drive" and scan_age_s > self.config["max_scan_age_s"]:
            self._abort()
            self._apply_bans(now)
            decision = self.base.decide(*args, scan_age_s=scan_age_s, **kwargs)
            return self._tag(decision)
        if self._phase == "back":
            return self._back(args, now)
        if self._phase == "kturn_move":
            return self._kturn_move(args, now)
        if self._phase == "kturn_wait":
            return self._kturn_wait(args, now)
        if self._phase == "settle":
            if now < self._until:
                return self._standing("recovery_settle")
            self._phase = "drive"
            self._reset_base()
        self._apply_bans(now)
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
            if (now - self._moving_since >= params["progress_s"]
                    and self._forward_m >= max(params["progress_m"], params["back_distance_m"] + 0.2)):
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
        if self.attempts >= params["ban_after"]:
            self._ban_here(now)
        if self.attempts >= params["max_attempts"]:
            return self._tag(decision, "recovery_exhausted")
        if params["kturn_after"] and (self.attempts >= params["kturn_after"] or decision["reason"] == "blocked_direction"):
            # blocked_direction: the only ways forward are banned (they already failed once), so another straight
            # back-up cannot help; turning round is the next thing to try
            turning = self._start_kturn(args, now, "crawl" if crawling else decision["reason"])
            if turning is not None:
                return turning  # otherwise (way ahead free, or no room to swing) the plain back-up below is tried
        room = self._rear - params["rear_margin_m"]
        if room < params["min_back_m"]:
            return self._tag(decision, "recovery_no_room", rear_free=room + params["rear_margin_m"])
        self.attempts += 1
        self.total_backups += 1
        self._forward_m = 0.0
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
        self._kt = None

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

    # ----- remembering where the car got stuck ---------------------------------------------------

    def _integrate(self, now):
        """Advance the heading estimate by the last command held since the previous scan. Open loop: the speed is
        ``speed_factor`` times the command and the turning rate is speed / radius times the steering, saturating at
        STEER_SATURATION (all measured on 19/12, one run each). Going back with the same steering turns the other way."""
        if self._command_at is None:
            return
        step = min(max(now - self._command_at, 0.0), 0.3)
        linear, angular = self._command
        lock = max(-1.0, min(1.0, angular / STEER_SATURATION))
        self._yaw += linear * self.params["speed_factor"] * lock / self.params["kturn_radius_m"] * step
        if linear > 0.0:
            self._forward_m += linear * self.params["speed_factor"] * step

    def _ban_here(self, now):
        """The car is stuck facing this way: ban it for ``ban_s`` seconds, whatever the LiDAR says about it."""
        if not self.params["ban_s"]:
            return
        self._bans = [ban for ban in self._bans if ban[1] > now][-3:]
        self._bans.append((self._yaw, now + self.params["ban_s"], self.params["ban_half_deg"]))

    def _banned_now(self, now):
        out = []
        for heading, expires, half in self._bans:
            if expires > now:  # the banned direction as seen from the car's present heading, in -180..180 degrees
                relative = math.degrees(heading - self._yaw)
                out.append((((relative + 180.0) % 360.0) - 180.0, half))
        return out

    def _ahead_banned(self, now):
        return any(abs(centre) <= half for centre, half in self._banned_now(now))

    def _follower(self):
        node = self.base
        for _ in range(4):
            if hasattr(node, "banned_headings"):
                return node
            node = getattr(node, "gap", None) or getattr(node, "base", None)
            if node is None:
                break
        return None

    def _apply_bans(self, now):
        follower = self._follower()
        if follower is not None and self.params["ban_s"]:
            follower.banned_headings = self._banned_now(now)

    # ----- turning round in several strokes -----------------------------------------------------

    def _points(self, args):
        """The valid returns as car-frame points (x forward, y left), no further than ``look_back_m``."""
        angle_min, increment, ranges, range_min, range_max = args
        config = self.config
        yaw = math.radians(config["lidar_yaw_deg"])
        reach = self.params["look_back_m"]
        points = []
        for index, distance in enumerate(ranges):
            distance = float(distance)
            if math.isnan(distance) or math.isinf(distance) or not range_min <= distance <= min(range_max, reach):
                continue
            angle = angle_min + index * increment + yaw
            points.append((config["lidar_x_m"] + distance * math.cos(angle),
                           config["lidar_y_m"] + distance * math.sin(angle)))
        return points

    def _front_free(self, points):
        """Clear distance ahead of the car's nose, in a straight corridor as wide as the car (+ margin)."""
        config = self.config
        half = config["car_half_width_m"] + config["safety_margin_m"]
        nearest = self.params["look_back_m"]
        for x, y in points:
            ahead = x - config["car_front_m"]
            if ahead <= -self.params["rear_tolerance_m"]:
                continue
            if ahead < nearest and abs(y) <= half:
                nearest = max(ahead, 0.0)
        return nearest

    def _stroke_clear(self, points, gear, turn):
        """Swept room (m, at most one stroke) for a stroke in ``gear`` (+1 forward, -1 back) that turns the
        heading toward ``turn`` (+1 left, -1 right). The wheels point to ``turn * gear``."""
        config, params = self.config, self.params
        margin = params["kturn_margin_m"]
        half = config["car_half_width_m"]
        body = (-self.car_rear_m, config["car_front_m"], half)
        outline = (-self.car_rear_m - margin, config["car_front_m"] + margin, half + margin)
        wheels = turn * gear
        radius = params["kturn_radius_m"]
        centre = (config["lidar_x_m"] - params["rear_axle_m"], config["lidar_y_m"] + wheels * radius)
        return swept_clearance(points, body, outline, centre, gear * wheels / radius, params["kturn_stroke_m"])

    def _start_kturn(self, args, now, why):
        """Begin turning round, or return None when it makes no sense or there is no room (the caller then
        falls back to the plain back-up)."""
        params = self.params
        points = self._points(args)
        if self._front_free(points) >= params["kturn_clear_m"] and not self._ahead_banned(now):
            return None  # the way ahead is open: backing and deciding again is enough
        best = None
        for turn in (1, -1):  # left unless right has clearly more room
            room = self._stroke_clear(points, -1, turn)
            if best is None or room > best[0] + 0.02:
                best = (room, turn)
        if best[0] < params["kturn_min_stroke_m"]:
            return None
        self.attempts += 1
        self.total_backups += 1
        self._forward_m = 0.0
        self._why = why
        self._kt = {"turn": best[1], "gear": -1, "stroke": 1, "travelled": 0.0, "arc": best[0], "ended": None}
        self._travelled_m = 0.0
        self._target_m = params["kturn_stroke_m"]
        self._last = now
        self._phase = "kturn_move"
        return self._kturn_command()

    def _kturn_move(self, args, now):
        params, kt = self.params, self._kt
        points = self._points(args)
        step = min(max(now - self._last, 0.0), 0.3)
        self._last = now
        kt["travelled"] += step * params["kturn_speed"]
        kt["arc"] = self._stroke_clear(points, kt["gear"], kt["turn"])
        if kt["gear"] > 0 and self._front_free(points) >= params["kturn_clear_m"] and not self._ahead_banned(now):
            kt["ended"] = "clear"
        elif kt["arc"] < params["kturn_stop_m"]:
            kt["ended"] = "blocked"
        elif kt["travelled"] >= params["kturn_stroke_m"]:
            kt["ended"] = "length"
        else:
            return self._kturn_command()
        self._phase, self._until = "kturn_wait", now + params["kturn_settle_s"]
        return self._kturn_standing("recovery_kturn_stroke_end")

    def _kturn_wait(self, args, now):
        params, kt = self.params, self._kt
        if now < self._until:
            return self._kturn_standing("recovery_kturn_wait")
        points = self._points(args)
        if self._front_free(points) >= params["kturn_clear_m"] and not self._ahead_banned(now):
            return self._kturn_end("recovery_kturn_done")
        if kt["stroke"] >= params["kturn_max_strokes"]:
            return self._kturn_end("recovery_kturn_failed")
        gear = -kt["gear"]
        room = self._stroke_clear(points, gear, kt["turn"])
        if room < params["kturn_min_stroke_m"]:
            return self._kturn_end("recovery_kturn_no_room")
        kt.update(gear=gear, stroke=kt["stroke"] + 1, travelled=0.0, arc=room, ended=None)
        self._last = now
        self._phase = "kturn_move"
        return self._kturn_command()

    def _kturn_end(self, reason):
        decision = self._kturn_standing(reason)
        self._finish()  # stand still for settle_s, then the wrapped follower decides again from here
        self._kt = None
        return decision

    def _kturn_fields(self):
        kt = self._kt
        return {"kturn_stroke": kt["stroke"], "kturn_turn": "left" if kt["turn"] > 0 else "right",
                "kturn_gear": kt["gear"], "kturn_arc_clear_m": round(kt["arc"], 3),
                "kturn_travelled_m": round(kt["travelled"], 3), "kturn_ended": kt["ended"]}

    def _kturn_command(self):
        params, kt = self.params, self._kt
        wheels = kt["turn"] * kt["gear"]  # +1: wheels left. Going back with the wheels left turns the heading right.
        decision = {
            "state": REVERSE if kt["gear"] < 0 else KTURN_FORWARD, "reason": "recovery_kturn",
            "linear": kt["gear"] * params["kturn_speed"], "angular": wheels * params["kturn_steer"],
            "heading_deg": 0.0, "free_m": {"left": None, "center": None, "right": None},
            "recovery_attempt": self.attempts, "recovery_after": self._why,
            "recovery_rear_free_m": round(self._rear or 0.0, 3),
        }
        decision.update(self._kturn_fields())
        return decision

    def _kturn_standing(self, reason):
        decision = {"state": STOP, "reason": reason, "linear": 0.0, "angular": 0.0, "heading_deg": 0.0,
                    "free_m": {"left": None, "center": None, "right": None},
                    "recovery_attempt": self.attempts, "recovery_after": self._why,
                    "recovery_rear_free_m": round(self._rear or 0.0, 3)}
        decision.update(self._kturn_fields())
        return decision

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

    def reverse_is_clear(self, args, angular):
        """Require rear scan coverage and clearance for this particular reverse steering command."""
        angle_min, increment, ranges, range_min, range_max = args
        config, params = self.config, self.params
        start = angle_min + math.radians(config["lidar_yaw_deg"])
        sector_edge = -math.cos(math.radians(30))
        total, valid = 0, 0
        for index, value in enumerate(ranges):
            if math.cos(start + index * increment) <= sector_edge:
                total += 1
                valid += range_min <= value <= range_max and not math.isinf(value)
        if total < 5 or valid * 2 < total or self.rear_free_m(args) < params["rear_margin_m"]:
            return False
        if abs(angular) < 1e-6:
            return True
        margin = params["rear_margin_m"]
        half = config["car_half_width_m"]
        body = (-self.car_rear_m, config["car_front_m"], half)
        outline = (-self.car_rear_m - margin, config["car_front_m"] + 0.02, half + config["safety_margin_m"])
        radius = params["kturn_radius_m"] * STEER_SATURATION / angular
        centre = (config["lidar_x_m"] - params["rear_axle_m"], config["lidar_y_m"] + radius)
        look = params["rear_stop_m"]
        return swept_clearance(self._points(args), body, outline, centre, -1.0 / radius, look) >= look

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
        if self.params["ban_s"]:
            decision["recovery_yaw_deg"] = round(math.degrees(self._yaw), 1)
            decision["recovery_banned_deg"] = [round(c, 1) for c, _ in self._banned_now(self._command_at or self.clock())]
        return decision
