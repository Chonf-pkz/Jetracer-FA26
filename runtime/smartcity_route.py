"""Waypoint guidance in the current ROS map frame, without ROS dependencies."""

from __future__ import division

import io
import json
import math

from runtime.obstacle_avoidance import _is_number

WAYPOINT_RADIUS_M = 0.20
MAX_ROUTE_DEVIATION_M = 0.35
MAX_POSE_STEP_M = 0.15
DETOUR_REJOIN_RADIUS_M = 0.10
DETOUR_LOOKAHEAD_M = 0.60
DETOUR_KEEP_DIRECTION_COS = math.cos(math.radians(20.0))
CORNER_LOOKAHEAD_M = 0.85
CORNER_EXIT_M = 0.35
MAX_PREVIEW_TURN_COS = math.cos(math.radians(135.0))


def route_points(document):
    points = document.get("points")
    if not isinstance(points, list) or not 2 <= len(points) <= 100:
        raise ValueError("route needs 2 to 100 points")
    for point in points:
        if not isinstance(point, (list, tuple)) or len(point) != 2 or not all(_is_number(v) for v in point):
            raise ValueError("route contains an invalid XY point")
    if any(tuple(a) == tuple(b) for a, b in zip(points, points[1:])):
        raise ValueError("consecutive route points must be distinct")
    return [tuple(point) for point in points]


def load_route(path, run_id, map_source=None):
    with io.open(path, encoding="utf-8") as stream:
        document = json.load(stream)
    if not run_id or document.get("run_id") != run_id or document.get("frame") != "map":
        raise ValueError("route was not drawn on the current ROS run's map")
    if map_source is not None and document.get("map_source") != map_source:
        raise ValueError("the SLAM node changed since the route was saved")
    return route_points(document)


def live_pose(listener, rospy):
    stamp = listener.getLatestCommonTime("map", "base_footprint")
    age = (rospy.Time.now() - stamp).to_sec()
    if age < -0.3 or age > 0.5:
        return None
    position, q = listener.lookupTransform("map", "base_footprint", stamp)
    yaw = math.atan2(2*(q[3]*q[2] + q[0]*q[1]), 1 - 2*(q[1]*q[1] + q[2]*q[2]))
    return position[0], position[1], yaw


def segment_coordinates(x, y, start, direction):
    dx, dy = x - start[0], y - start[1]
    ux, uy = direction
    return dx*ux + dy*uy, dy*ux - dx*uy


def segment_direction(start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    distance = math.hypot(dx, dy)
    return (dx / distance, dy / distance), distance


def is_corner(incoming, outgoing):
    turn_cos = sum(a * b for a, b in zip(incoming, outgoing))
    return MAX_PREVIEW_TURN_COS <= turn_cos < DETOUR_KEEP_DIRECTION_COS


class RouteFollower(object):
    def __init__(self, gap, points, get_pose, direction_only=False, corner_lookahead_m=CORNER_LOOKAHEAD_M):
        self.gap, self.points, self.get_pose = gap, points, get_pose
        self.config = gap.config
        self.direction_only = direction_only
        self.corner_lookahead_m = corner_lookahead_m
        self.index = 1 if direction_only else 0
        self.leg_origin = None
        self.previous = None
        self.failed = None
        self.detour_side = 0
        self.detour_until_m = 0.0

    def lost_scan(self):
        return self.gap.lost_scan()

    def _stop(self, reason):
        decision = self.lost_scan()
        decision["reason"] = reason
        return decision

    def start_distance(self, pose):
        return math.hypot(pose[0] - self.points[0][0], pose[1] - self.points[0][1])

    def _next_segment(self):
        if self.index + 1 >= len(self.points):
            return None, 0.0
        return segment_direction(self.points[self.index], self.points[self.index + 1])

    def _passed_corner(self, x, y):
        if self.index == 0:
            return False
        outgoing, _ = self._next_segment()
        if outgoing is None:
            return False
        start, corner = self.points[self.index - 1:self.index + 1]
        incoming, _ = segment_direction(start, corner)
        if not is_corner(incoming, outgoing):
            return False
        # A rounded turn can miss the waypoint radius. Advance only after crossing the
        # bisector into the outgoing segment, still near this waypoint, never by nearest point.
        entry_progress, _ = segment_coordinates(x, y, corner, incoming)
        exit_progress, _ = segment_coordinates(x, y, corner, outgoing)
        return exit_progress >= 0.0 and entry_progress + exit_progress >= 0.0

    def decide(self, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s=0.0):
        if self.failed:
            return self._stop(self.failed)
        if scan_age_s > self.config["max_scan_age_s"]:
            return self._stop("scan_too_old")
        pose = self.get_pose()
        if pose is None:
            return self._stop("route_pose_unavailable")
        if self.index == 0:
            distance = self.start_distance(pose)
            if distance > WAYPOINT_RADIUS_M:
                self.failed = "route_start_mismatch"
                decision = self._stop(self.failed)
                decision["route_start_distance_m"] = distance
                return decision
        x, y, yaw = pose
        if self.previous and math.hypot(x - self.previous[0], y - self.previous[1]) > MAX_POSE_STEP_M:
            self.failed = "route_pose_jump"
            return self._stop(self.failed)
        self.previous = (x, y)
        if self.direction_only:
            return self._follow_direction(pose, angle_min, angle_increment, ranges,
                                          range_min, range_max, scan_age_s)
        while self.index < len(self.points):
            target_x, target_y = self.points[self.index]
            waypoint_distance = math.hypot(target_x - x, target_y - y)
            keep_detour = False
            passed_waypoint = False
            if self.detour_side:
                start, end = self.points[self.index - 1:self.index + 1]
                direction, length = segment_direction(start, end)
                next_direction, _ = self._next_segment()
                keep_detour = (next_direction is not None and
                               sum(a * b for a, b in zip(direction, next_direction)) >= DETOUR_KEEP_DIRECTION_COS)
                if keep_detour:
                    along, lateral = segment_coordinates(x, y, start, direction)
                    passed_waypoint = along >= length and abs(lateral) <= MAX_ROUTE_DEVIATION_M
            rounded_corner = (WAYPOINT_RADIUS_M < waypoint_distance <= MAX_ROUTE_DEVIATION_M and
                              self._passed_corner(x, y))
            if not passed_waypoint and not rounded_corner and waypoint_distance > WAYPOINT_RADIUS_M:
                break
            self.index += 1
            if keep_detour:
                self.detour_until_m -= length
            else:
                self.detour_side = 0
        if self.index == len(self.points):
            self.failed = "route_complete"
            return self._stop(self.failed)
        start = self.points[self.index - 1]
        direction, length = segment_direction(start, (target_x, target_y))
        along, lateral = segment_coordinates(x, y, start, direction)
        deviation = math.hypot(lateral, along - min(max(along, 0.0), length))
        if deviation > MAX_ROUTE_DEVIATION_M:
            self.failed = "route_off_track"
            return self._stop(self.failed)
        can_rejoin = self.detour_side and along >= self.detour_until_m
        if can_rejoin and abs(lateral) <= DETOUR_REJOIN_RADIUS_M:
            self.detour_side = 0
        next_direction, next_length = self._next_segment()
        approaching_turn = (next_direction is not None and is_corner(direction, next_direction) and
                            length - along < self.corner_lookahead_m)
        can_pass = (next_direction is not None and
                    sum(a * b for a, b in zip(direction, next_direction)) >= DETOUR_KEEP_DIRECTION_COS)
        leaving_turn = False
        if self.index >= 2 and along < CORNER_EXIT_M:
            previous_direction, _ = segment_direction(self.points[self.index - 2], start)
            leaving_turn = is_corner(previous_direction, direction)
        if self.detour_side or approaching_turn:
            lookahead = max(along, 0) + (self.corner_lookahead_m if approaching_turn else DETOUR_LOOKAHEAD_M)
            if (can_pass or approaching_turn) and lookahead > length:
                extra = min(next_length, lookahead - length)
                target_x += extra * next_direction[0]
                target_y += extra * next_direction[1]
            else:
                lookahead = min(length, lookahead)
                target_x = start[0] + lookahead * direction[0]
                target_y = start[1] + lookahead * direction[1]

        probe_length = DETOUR_LOOKAHEAD_M if can_pass else min(DETOUR_LOOKAHEAD_M, max(0.25, length - along))

        def detour_offset(heading):
            turn = yaw + math.radians(heading)
            forward, offset = segment_coordinates(
                x + probe_length * math.cos(turn), y + probe_length * math.sin(turn), start, direction)
            at_next_point = math.hypot(forward - length, offset) <= WAYPOINT_RADIUS_M
            if (forward > along + 0.10 and (can_pass or forward <= length or at_next_point) and
                    abs(offset) <= MAX_ROUTE_DEVIATION_M):
                return offset
            return None

        angle = math.atan2(target_y - y, target_x - x) - yaw
        target_heading = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
        decision = self.gap.decide(angle_min, angle_increment, ranges, range_min, range_max,
                                   scan_age_s=scan_age_s, target_heading=target_heading,
                                   detour=(detour_offset, self.detour_side, can_rejoin),
                                   cornering=(approaching_turn or leaving_turn))
        if decision["reason"] == "route_detour" and not self.detour_side:
            offset = detour_offset(decision["heading_deg"])
            self.detour_side = 1 if offset > 0.0 else -1
            self.detour_until_m = along + self.config["go_distance_m"] + self.config["car_front_m"] + 0.20
        decision.update(route_waypoint=self.index + 1, route_x_m=x, route_y_m=y,
                        route_deviation_m=deviation, route_detour_side=self.detour_side,
                        route_target_heading_deg=target_heading, route_yaw_deg=math.degrees(yaw))
        return decision

    def _follow_direction(self, pose, angle_min, angle_increment, ranges, range_min, range_max, scan_age_s):
        x, y, yaw = pose
        if self.leg_origin is None:
            self.leg_origin = (x, y)
        start, end = self.points[self.index - 1:self.index + 1]
        direction, length = segment_direction(start, end)
        progress, _ = segment_coordinates(x, y, self.leg_origin, direction)
        outgoing, _ = self._next_segment()
        switch_margin = (min(WAYPOINT_RADIUS_M, length * 0.22)
                         if outgoing is not None and is_corner(direction, outgoing) else 0.0)
        if progress >= length - switch_margin:
            if outgoing is None:
                self.failed = "route_complete"
                return self._stop(self.failed)
            self.index += 1
            self.leg_origin = (x, y)
            start, end = self.points[self.index - 1:self.index + 1]
            direction, length = segment_direction(start, end)
            progress = 0.0
            outgoing, _ = self._next_segment()

        desired_yaw = math.atan2(direction[1], direction[0])
        cornering = False
        remaining = length - progress
        lookahead = min(CORNER_LOOKAHEAD_M, length * 0.80)
        if outgoing is not None and remaining < lookahead:
            turn = math.atan2(outgoing[1], outgoing[0]) - desired_yaw
            turn = math.atan2(math.sin(turn), math.cos(turn))
            cornering = abs(turn) > math.radians(20)
            if cornering:
                mix = (lookahead - remaining) / (lookahead - min(WAYPOINT_RADIUS_M, length * 0.22))
                desired_yaw += turn * min(mix, 1.0)
        angle = desired_yaw - yaw
        target = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
        decision = self.gap.decide(angle_min, angle_increment, ranges, range_min, range_max,
                                   scan_age_s=scan_age_s, target_heading=target,
                                   cornering=cornering, direction_only=True)
        _, lateral = segment_coordinates(x, y, start, direction)
        decision.update(route_waypoint=self.index + 1, route_x_m=x, route_y_m=y,
                        route_target_heading_deg=target, route_yaw_deg=math.degrees(yaw),
                        route_deviation_m=abs(lateral), route_progress_m=progress,
                        route_segment_length_m=length)
        return decision
