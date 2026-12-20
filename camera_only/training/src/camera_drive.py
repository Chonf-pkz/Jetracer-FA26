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
        if not rules or rules.get("camera_pose_id") != self.pose_id or rules.get("ego_lane") is not True:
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
