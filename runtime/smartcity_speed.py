"""Per-vehicle braking measurements for the Smartcity LiDAR speed limit."""

import io
import json
import socket

from runtime.obstacle_avoidance import _is_number


MAX_TRIAL_SPEED_MPS = 0.80
MAX_UNCALIBRATED_SPEED_MPS = 0.30


BRAKING_TEST_STOP_M, BRAKING_TEST_GO_M = 0.6, 0.8


def is_braking_test_config(config):
    """True for a gap config made by tools/make_braketest_config.py: constant speed, stop 0.6 m, go and slow 0.8 m,
    no side heading to turn to. Only such a config may drive above 0.30 m/s without a braking profile."""
    try:
        return (config["cruise_speed"] == config["slow_speed"] and config["max_heading_deg"] <= 5.0
                and config["stop_distance_m"] == BRAKING_TEST_STOP_M
                and config["go_distance_m"] == config["slow_distance_m"] == BRAKING_TEST_GO_M)
    except KeyError:
        return False


class BrakingProfile(object):
    def __init__(self, path):
        with io.open(path, encoding="utf-8") as stream:
            document = json.load(stream)
        if not isinstance(document, dict) or document.get("vehicle") != socket.gethostname():
            raise ValueError("braking profile is for a different vehicle")
        self.margin_m = document.get("margin_m")
        if not _is_number(self.margin_m) or self.margin_m <= 0:
            raise ValueError("braking profile requires a positive clearance margin_m")
        rows = document.get("measurements")
        if not isinstance(rows, list) or len(rows) < 2:
            raise ValueError("braking profile needs at least two measured speed/distance pairs")
        self.samples = []
        last_speed, worst_distance = 0, 0
        for row in rows:
            if not isinstance(row, list) or len(row) != 2 or not all(_is_number(value) for value in row):
                raise ValueError("expected measured speed_mps and stopping distance_m at every row")
            speed, distance = row
            if not last_speed < speed <= MAX_TRIAL_SPEED_MPS or distance <= 0:
                raise ValueError("braking profile speeds must increase and distances must be positive")
            worst_distance = max(worst_distance, distance)
            self.samples.append((speed, worst_distance + self.margin_m))
            last_speed = speed
        if self.samples[0][0] > MAX_UNCALIBRATED_SPEED_MPS:
            raise ValueError("braking profile must start at a measured speed at or below 0.30 m/s")

    def speed_limit(self, clearance_m):
        return max([speed for speed, distance in self.samples if distance <= clearance_m] or [0.0])


def validate_trial_speeds(cruise, slow, adaptive, profile_path=None, look_ahead_m=None):
    if not all(_is_number(value) for value in (cruise, slow)) or not (
            0 < slow <= min(cruise, MAX_UNCALIBRATED_SPEED_MPS) and cruise <= MAX_TRIAL_SPEED_MPS):
        raise ValueError("need 0 < slow <= cruise <= 0.80 m/s and slow <= 0.30 m/s")
    if cruise <= MAX_UNCALIBRATED_SPEED_MPS:
        return None
    if not adaptive:
        raise ValueError("adaptive_speed_required: speeds above 0.30 m/s require adaptive speed")
    if profile_path is None:
        return None
    profile = BrakingProfile(profile_path)
    if look_ahead_m is not None and profile.speed_limit(look_ahead_m) < cruise:
        raise ValueError("braking_profile_out_of_range: measured range does not support requested speed")
    return profile
