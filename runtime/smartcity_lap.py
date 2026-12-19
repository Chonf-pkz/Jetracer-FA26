"""Stop a LiDAR-mapped lap when the car returns to its starting pose."""

from __future__ import division

import math


class ReturnToStart(object):
    def __init__(self, base, get_pose, leave_m=0.70, return_m=0.30,
                 min_travel_m=5.0, heading_tolerance_deg=45.0, confirm_scans=3):
        self.base, self.get_pose = base, get_pose
        self.config = base.config
        self.leave_m, self.return_m = leave_m, return_m
        self.min_travel_m = min_travel_m
        self.heading_tolerance_deg = heading_tolerance_deg
        self.confirm_scans = confirm_scans
        self.start = self.previous = None
        self.travel_m = 0.0
        self.left_start = self.completed = False
        self.confirmed = 0

    @property
    def high_speed_trial(self):
        return getattr(self.base, "high_speed_trial", False)

    def lost_scan(self):
        return self.base.lost_scan()

    def decide(self, *args, **kwargs):
        if self.completed:
            return self._complete()
        decision = self.base.decide(*args, **kwargs)
        pose = self.get_pose()
        if pose is None or decision["reason"] in ("scan_too_old", "too_few_valid_returns", "no_scan"):
            self.confirmed = 0
            return decision
        if self.start is None:
            self.start = pose
        if self.previous is not None:
            step = math.hypot(pose[0] - self.previous[0], pose[1] - self.previous[1])
            if step > 0.20:  # SLAM pose jump is not distance travelled
                self.confirmed = 0
                self.previous = pose
                return decision
            self.travel_m += step
        self.previous = pose
        distance = math.hypot(pose[0] - self.start[0], pose[1] - self.start[1])
        self.left_start = self.left_start or distance >= self.leave_m
        yaw_error = math.degrees(math.atan2(math.sin(pose[2] - self.start[2]),
                                           math.cos(pose[2] - self.start[2])))
        arrived = (self.left_start and self.travel_m >= self.min_travel_m
                   and distance <= self.return_m and abs(yaw_error) <= self.heading_tolerance_deg)
        self.confirmed = self.confirmed + 1 if arrived else 0
        decision["lap_distance_m"] = round(distance, 3)
        decision["lap_travel_m"] = round(self.travel_m, 3)
        decision["lap_left_start"] = self.left_start
        if self.confirmed >= self.confirm_scans:
            self.completed = True
            return self._complete()
        return decision

    def _complete(self):
        return {"state": "stop", "reason": "lap_complete", "linear": 0.0, "angular": 0.0,
                "heading_deg": 0.0, "lap_travel_m": round(self.travel_m, 3), "lap_left_start": True}
