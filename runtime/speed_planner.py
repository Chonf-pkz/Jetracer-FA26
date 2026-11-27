"""Opt-in speed targets from metric lane geometry and vehicle calibration."""

import hashlib
import json
import math
from bisect import bisect_left
from numbers import Real
from pathlib import Path


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _calibrated_value(config, name, positive):
    value = config.get(name)
    if not _finite(value) or value < 0 or (positive and value == 0):
        bound = 'positive' if positive else 'nonnegative'
        raise ValueError('Speed planner {} must be finite and {}'.format(name, bound))
    return float(value)


class SpeedPlanner(object):
    """Compute a speed envelope with enough room to slow before a visible constraint.

    Inputs are longitudinal distance, signed curvature and signed lateral
    clearance in meters, inverse meters and meters respectively. A nonempty
    input must describe a continuous, reliable lane in front of the vehicle.
    Only verified metric speed enables a throttle recommendation.
    """

    def __init__(self, config, sha256=None):
        if (not isinstance(config, dict) or type(config.get('schema_version')) is not int
                or config['schema_version'] != 1):
            raise ValueError('Expected Speed planner calibration schema_version 1')
        self.braking_mps2 = _calibrated_value(config, 'braking_mps2', positive=True)
        self.lateral_accel_mps2 = _calibrated_value(config, 'lateral_accel_mps2', positive=True)
        self.max_speed_mps = _calibrated_value(config, 'max_speed_mps', positive=True)
        self.response_delay_s = _calibrated_value(config, 'response_delay_s', positive=False)
        self.min_clearance_m = _calibrated_value(config, 'min_clearance_m', positive=True)
        self.straight_curvature_per_m = _calibrated_value(config, 'straight_curvature_per_m', positive=False)
        self.straight_distance_m = _calibrated_value(config, 'straight_distance_m', positive=True)
        gap_config = {'max_sample_gap_m': config.get('max_sample_gap_m', .30)}
        self.max_sample_gap_m = _calibrated_value(gap_config, 'max_sample_gap_m', positive=True)
        self.speed_feedback_gain = _calibrated_value(config, 'speed_feedback_gain', positive=False)

        curve = config.get('throttle_to_speed')
        if (not isinstance(curve, (tuple, list)) or len(curve) < 2
                or any(not isinstance(pair, (tuple, list)) or len(pair) != 2
                       or not all(_finite(value) for value in pair) for pair in curve)):
            raise ValueError('throttle_to_speed must contain calibrated throttle/speed pairs')
        throttle, speeds = (tuple(float(value) for value in column) for column in zip(*curve))
        if (throttle[0] != 0 or speeds[0] != 0 or throttle[-1] > 1 or speeds[-1] < self.max_speed_mps
                or any(b <= a for a, b in zip(throttle, throttle[1:]))
                or any(b <= a for a, b in zip(speeds, speeds[1:]))):
            raise ValueError('throttle_to_speed must increase from [0, 0], cover max_speed_mps and stay within full throttle')
        self._throttle = throttle
        self._speeds = speeds
        self._braking_distance_factor = math.sqrt(2.) * math.sqrt(self.braking_mps2)
        self.max_throttle = throttle[-1]
        self.sha256 = sha256

    @classmethod
    def load(cls, path):
        content = Path(path).read_bytes()
        return cls(json.loads(content.decode('utf-8-sig')), hashlib.sha256(content).hexdigest())

    def _throttle_for_speed(self, target_speed):
        index = bisect_left(self._speeds, target_speed)
        if index == 0:
            return self._throttle[0]
        low_speed, high_speed = self._speeds[index - 1:index + 1]
        fraction = (target_speed - low_speed) / (high_speed - low_speed)
        low_throttle, high_throttle = self._throttle[index - 1:index + 1]
        return low_throttle + fraction * (high_throttle - low_throttle)

    def _speed_before(self, distance, limit, approach_speed, delay_s):
        available = max(0., distance - approach_speed * delay_s)
        from_approach = math.hypot(limit, self._braking_distance_factor * math.sqrt(available))
        # Solve v * delay + (v² - limit²) / (2 * deceleration) <= distance.
        # This also budgets delay after accelerating to the proposed speed.
        no_delay = math.hypot(limit, self._braking_distance_factor * math.sqrt(distance))
        braking_delay = self.braking_mps2 * delay_s
        denominator = math.hypot(no_delay, braking_delay) + braking_delay
        from_target = no_delay * (no_delay / denominator) if denominator > 0 else 0.
        return min(from_approach, max(limit, from_target))

    def recommend(self, samples, speed_mps=None, extra_delay_s=0.):
        """Add measured software delay to the calibrated actuation delay for this frame."""
        if not _finite(extra_delay_s) or extra_delay_s < 0:
            raise ValueError('extra_delay_s must be finite and nonnegative')
        delay_s = self.response_delay_s + float(extra_delay_s)
        if not math.isfinite(delay_s):
            raise ValueError('Effective response delay must be finite')
        speed = float(speed_mps) if _finite(speed_mps) and speed_mps >= 0 else None
        result = dict(status='lane_unavailable', speed_mps=speed, target_speed_mps=None,
                      target_throttle=None, allow_boost=False, curve_distance_m=None,
                      clearance_m=None, visible_distance_m=None, effective_response_delay_s=delay_s)
        if not isinstance(samples, (tuple, list)) or len(samples) < 3:
            return result

        last_distance = 0.
        curve_distance = None
        clearance = math.inf
        # Unknown speed uses the worst calibrated approach speed for telemetry.
        approach_speed = self.max_speed_mps if speed is None else speed
        target = self.max_speed_mps
        for point in samples:
            if (not isinstance(point, (tuple, list)) or len(point) != 3
                    or not all(_finite(value) for value in point)):
                return result
            distance, curvature, margin = map(float, point)
            if distance <= last_distance or distance - last_distance > self.max_sample_gap_m + 1e-9:
                return result
            last_distance = distance
            clearance = min(clearance, margin)
            magnitude = abs(curvature)
            if curve_distance is None and magnitude > self.straight_curvature_per_m:
                curve_distance = distance

            limit = min(self.max_speed_mps, math.sqrt(self.lateral_accel_mps2 / magnitude)) if magnitude else self.max_speed_mps
            if margin < self.min_clearance_m:
                limit = 0.
            target = min(target, self._speed_before(distance, limit, approach_speed, delay_s))

        # The last usable marking is the end of verified stopping distance.
        target = min(target, self._speed_before(last_distance, 0., approach_speed, delay_s))
        horizon = max(0., last_distance - max(approach_speed, target) * delay_s)
        result.update(status='speed_unavailable', target_speed_mps=target, curve_distance_m=curve_distance,
                      clearance_m=clearance, visible_distance_m=last_distance)
        if speed is None:
            return result

        tracking = speed <= target
        throttle = self._throttle_for_speed(target) + self.speed_feedback_gain * (target - speed)
        result.update(status='tracking' if tracking else 'slow_down',
                      target_throttle=min(self.max_throttle, max(0., throttle)),
                      allow_boost=(tracking and target > 0 and curve_distance is None
                                   and clearance >= self.min_clearance_m and horizon >= self.straight_distance_m))
        return result
