"""Metric lane tracking and traffic rule checks for shadow-mode playback."""

import math

import cv2
import numpy as np


def _stop(reason, direction=None):
    return {"reason": reason, "direction": direction, "target_speed_mps": 0.0,
            "steering_rad": 0.0, "clear_distance_m": 0.0}


def _project(points, matrix):
    homogeneous = np.column_stack((points, np.ones(len(points)))) @ matrix.T
    with np.errstate(divide="ignore", invalid="ignore"):
        return homogeneous[:, :2] / homogeneous[:, 2:]


def stopping_speed(distance, decel, delay):
    """Maximum speed that can react and still brake within distance."""
    return max(0.0, math.sqrt((decel * delay) ** 2 + 2 * decel * max(0.0, distance))
               - decel * delay)


class ReverseRecovery:
    """Propose one straight repositioning move in the replay planner."""

    def __init__(self, config):
        self.speed = config["speed_mps"]
        self.distance = config["distance_m"]
        self.margin = config["rear_margin_m"]
        self.timeout = config["timeout_s"]
        self.max_age = config["max_sensor_age_s"]
        limits = ((self.speed, .10), (self.distance, .15), (self.margin, .5),
                  (self.timeout, 2.), (self.max_age, .3))
        if not all(type(value) in (int, float) and 0 < value <= maximum for value, maximum in limits):
            raise ValueError("Invalid shadow reverse speed, distance, clearance or time limits")
        self.active = None
        self.attempted = set()
        self.recheck_since = None
        self.wait_for_sign = False

    def _hold(self, reason, frame_id):
        self.active = None
        self.recheck_since = frame_id
        return _stop(reason)

    def step(self, forward, rules, road_verified):
        info = rules.get("reverse")
        info = info if isinstance(info, dict) else {}
        frame = rules.get("frame_id")
        encounter = info.get("encounter_id")
        signal = rules.get("traffic_light")
        restricted = (not road_verified or rules.get("no_entry") is True
                      or signal in ("red", "yellow")
                      or (rules.get("light_required") is True and signal != "green")
                      or (rules.get("stop_required") is True and rules.get("stop_completed") is not True))
        if self.recheck_since is not None:
            newer = type(frame) is int and frame > self.recheck_since
            speed, odometry_age = info.get("speed_mps"), info.get("odometry_age_s")
            stopped = (type(speed) in (int, float) and abs(speed) <= .02
                       and type(odometry_age) in (int, float) and 0 <= odometry_age <= self.max_age)
            if (newer and stopped and not restricted and info.get("recheck_complete") is True
                    and rules.get("sign_occluded") is not True
                    and (not self.wait_for_sign or rules.get("sign_confirmed") is True)):
                self.recheck_since = None
                self.wait_for_sign = False
            else:
                return _stop("reverse_waiting_for_recheck")

        occluded = (rules.get("sign_expected") is True and rules.get("sign_occluded") is True)
        tight = (rules.get("corner_confirmed") is True
                 and forward["reason"] in ("turn_too_tight", "edge_clearance"))
        if self.active is None:
            if restricted or not (tight or occluded):
                return forward
            if type(encounter) is not str or not encounter or encounter in self.attempted:
                return _stop("reverse_no_new_encounter")

        names = ("time_s", "odometry_m", "speed_mps", "rear_clear_m", "scan_age_s", "odometry_age_s")
        samples = tuple(info.get(name) for name in names)
        fresh = (all(type(value) in (int, float) and math.isfinite(value) for value in samples)
                 and 0 <= info["scan_age_s"] <= self.max_age
                 and 0 <= info["odometry_age_s"] <= self.max_age)
        usable = (not restricted and fresh and info.get("rear_corridor_confirmed") is True
                  and type(frame) is int and frame >= 0)
        if not usable:
            if self.active is not None:
                return self._hold("reverse_aborted", self.active["frame"])
            return _stop("reverse_rear_unverified")

        now, odom, speed, rear, _, _ = samples
        if self.active is None:
            if abs(speed) > .02 or rear < self.margin + self.distance:
                return _stop("reverse_not_stationary_or_clear")
            self.attempted.add(encounter)
            self.wait_for_sign = occluded
            self.active = dict(start=now, time=now, odom=odom, frame=frame, encounter=encounter,
                               reason="reverse_to_reobserve_sign" if occluded else "reverse_for_tight_corner")
        else:
            move = self.active
            travelled = move["odom"] - odom
            if (encounter != move["encounter"] or not 0 < now - move["time"] <= self.max_age
                    or frame <= move["frame"]
                    or rear <= self.margin or not -self.speed - .02 <= speed <= .02 or travelled < -.01):
                return self._hold("reverse_aborted", frame)
            if travelled >= self.distance or now - move["start"] >= self.timeout:
                return self._hold("reverse_recheck", frame)
            move.update(time=now, frame=frame)
        return {"reason": self.active["reason"], "direction": None,
                "target_speed_mps": -self.speed, "steering_rad": 0.0,
                "clear_distance_m": max(0.0, rear - self.margin)}


class GroundPlanner:
    """Plan for one confirmed corridor in rear-axle (right, forward) metres."""

    PARAMETERS = ("wheelbase_m", "front_overhang_m", "rear_overhang_m", "half_width_m",
                  "edge_margin_m", "lookahead_m", "max_speed_mps", "braking_mps2",
                  "lateral_mps2", "delay_s", "max_steering_rad", "max_blind_m")

    def __init__(self, config):
        self.car = {key: float(config["vehicle"][key]) for key in self.PARAMETERS}
        if (not all(math.isfinite(v) and v > 0 for v in self.car.values())
                or self.car["max_steering_rad"] >= math.pi / 2):
            raise ValueError("Vehicle dimensions and limits must be valid positive measurements")
        self.pose_id = config["camera_pose_id"]
        self.recovery = ReverseRecovery(config["reverse_recovery"]) if "reverse_recovery" in config else None
        image = np.asarray(config["image_points"], dtype=np.float64)
        ground = np.asarray(config["ground_points_m"], dtype=np.float64)
        if (not isinstance(self.pose_id, str) or not self.pose_id or image.ndim != 2
                or ground.shape != image.shape or image.shape[1] != 2 or len(image) < 6
                or not np.all(np.isfinite(ground)) or not np.all((0 <= image) & (image <= 1))):
            raise ValueError("Provide at least six matched normalized image/ground points and a camera pose ID")
        # The final two measured points are withheld to check the fitted homography.
        self.matrix, _ = cv2.findHomography(image[:-2], ground[:-2], 0)
        if self.matrix is None or not np.isfinite(self.matrix).all():
            raise ValueError("Ground calibration could not be fitted")
        error = np.linalg.norm(_project(image, self.matrix) - ground, axis=1)
        limit = float(config["max_calibration_error_m"])
        if not math.isfinite(limit) or limit <= 0 or not np.all(error <= limit):
            raise ValueError("Ground calibration exceeds the configured point error")

    def _bounds(self, lane):
        result = []
        for key in ("left", "right"):
            points = _project(lane[key]["points"], self.matrix)
            if not np.isfinite(points).all() or np.any(points[:, 1] < 0):
                return None
            order = np.argsort(points[:, 1])
            points = points[order]
            if len(points) < 3 or np.any(np.diff(points[:, 1]) <= 0):
                return None
            result.append(points)
        return result

    def _swept_distance(self, curvature, boundaries, near, far):
        car = self.car
        half = car["half_width_m"] + car["edge_margin_m"]
        front = car["wheelbase_m"] + car["front_overhang_m"]
        step = min(0.03, car["edge_margin_m"] / 2)
        allowed = 0.0
        for distance in np.arange(0.0, far, step):
            angle = curvature * distance
            if abs(angle) >= math.pi / 2:
                break
            sine, cosine = math.sin(angle), math.cos(angle)
            x = (1 - cosine) / curvature if abs(curvature) > 1e-8 else 0.0
            y = sine / curvature if abs(curvature) > 1e-8 else distance
            local_x = np.array([-half, half, -half, half])
            local_y = np.array([front, front, -car["rear_overhang_m"], -car["rear_overhang_m"]])
            xs = x + cosine * local_x + sine * local_y
            ys = y - sine * local_x + cosine * local_y
            if np.max(ys) > far:
                break
            # Below the image's near limit, reuse the nearest measured section.
            ys = np.maximum(ys, near)
            left, right = (np.interp(ys, side[:, 1], side[:, 0]) for side in boundaries)
            if np.any(xs <= left) or np.any(xs >= right):
                break
            allowed = float(distance)
        return allowed

    def plan(self, lane, rules):
        """Return proposed commands only. Rules must be assigned to the ego lane."""
        rules = rules or {}
        road_verified = rules.get("camera_pose_id") == self.pose_id and rules.get("ego_lane") is True
        forward = self._plan_forward(lane, rules, road_verified)
        return self.recovery.step(forward, rules, road_verified) if self.recovery else forward

    def _plan_forward(self, lane, rules, road_verified):
        if not road_verified:
            return _stop("unverified_pose_or_lane")
        direction = rules.get("required_direction")
        if rules.get("no_entry") is True:
            return _stop("no_entry", direction)
        if direction is not None and (direction not in ("left", "right", "straight")
                                      or direction != rules.get("corridor_direction")):
            return _stop("awaiting_required_corridor", direction)
        if not lane or lane.get("status") != "pair":
            return _stop("lane_unobserved", direction)
        boundaries = self._bounds(lane)
        if boundaries is None:
            return _stop("invalid_lane_projection", direction)
        near = max(side[0, 1] for side in boundaries)
        far = min(side[-1, 1] for side in boundaries)
        lookahead = self.car["lookahead_m"]
        if near > min(lookahead, self.car["max_blind_m"]) or far < lookahead:
            return _stop("insufficient_lane_visibility", direction)
        left, right = (float(np.interp(lookahead, side[:, 1], side[:, 0])) for side in boundaries)
        target_x = (left + right) / 2
        curvature = 2 * target_x / (target_x ** 2 + lookahead ** 2)
        steering = math.atan(self.car["wheelbase_m"] * curvature)
        if abs(steering) > self.car["max_steering_rad"]:
            return _stop("turn_too_tight", direction)
        allowed = self._swept_distance(curvature, boundaries, near, far)
        if allowed <= 0:
            return _stop("edge_clearance", direction)
        light = rules.get("traffic_light")
        need_stop = ((rules.get("light_required") is True and light != "green")
                     or light in ("red", "yellow")
                     or (rules.get("stop_required") is True and rules.get("stop_completed") is not True))
        reason = "follow_corridor"
        if need_stop:
            distance = rules.get("distance_to_stop_m")  # from front bumper
            if not isinstance(distance, (int, float)) or not math.isfinite(distance):
                return _stop("stop_line_unverified", direction)
            allowed = min(allowed, distance - self.car["edge_margin_m"])
            reason = "approach_stop" if allowed > 0 else "hold_stop"
        legal_limit = rules.get("speed_limit_mps", self.car["max_speed_mps"])
        if not isinstance(legal_limit, (int, float)) or not math.isfinite(legal_limit) or legal_limit <= 0:
            return _stop("invalid_speed_limit", direction)
        lateral_limit = math.sqrt(self.car["lateral_mps2"] / max(abs(curvature), 1e-8))
        speed = min(self.car["max_speed_mps"], legal_limit, lateral_limit,
                    stopping_speed(allowed, self.car["braking_mps2"], self.car["delay_s"]))
        return {"reason": reason, "direction": direction, "target_speed_mps": speed,
                "steering_rad": steering if speed else 0.0, "clear_distance_m": max(0.0, allowed)}
