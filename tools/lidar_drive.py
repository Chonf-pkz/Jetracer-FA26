"""LiDAR obstacle avoidance without ROS, for a car that has no ROS installed. Python 3.6.

On a car with ROS use lidar_drive_ros.py: it drives with the Pilot below, which therefore also runs on Python 2.7.

Reads the RPLIDAR A1 on /dev/ttyACM1 directly, runs the same follow-the-gap logic as decision_node.py --gap and
sends speed and steering to the motor board on /dev/ttyACM0 with the protocol of Waveshare's jetracer.cpp.

  python3 lidar_drive.py                    watch only: prints and logs decisions, the motor port is never opened
  python3 lidar_drive.py --bench            WHEELS OFF THE GROUND: left 2 s, right 2 s, then backward 2 s at 0.15 m/s
  python3 lidar_drive.py --drive --speed V  drives itself until Ctrl+C (or --duration seconds)

It keeps to the middle between walls, plans turns with the car's real turning circle, and when the way is closed
searches the LiDAR picture for the quickest way out, forward and back, as often as needed. --speed is the top speed in
m/s; the clear way ahead limits it. No map, no lap detection, no lane markings; it does not see anything below the
LiDAR plane or nearer than 0.15 m. The motor runs in its own process, which sends zero speed when commands stop
arriving for 0.4 s or this program dies. If the Wi-Fi drops the car can go on for a while: stay beside it.
"""
from __future__ import division, print_function

import argparse
import heapq
import math
import multiprocessing
import os
import signal
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = HERE if os.path.isdir(os.path.join(HERE, "runtime")) else os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)

from runtime.decision_log import DecisionLog  # noqa: E402
from runtime.gap_follow import GapFollower, load_config  # noqa: E402
from runtime.lidar_centering import CenteringFollower  # noqa: E402
from runtime.obstacle_avoidance import AVOID_LEFT, AVOID_RIGHT, SLOW, scan_points  # noqa: E402
from runtime.smartcity_speed import MAX_TRIAL_SPEED_MPS  # noqa: E402

PORT = "/dev/ttyACM1"
MOTOR_PORT = "/dev/ttyACM0"
BINS = 360
RANGE_MIN_M, RANGE_MAX_M = 0.15, 12.0
MIN_SWEEP_POINTS = 60
MAX_ANGULAR = 0.9
TURN_GAIN = 6.5          # 1/m of path curvature per unit of angular AT ANY SPEED: eight runs of 26/12, and 19/12
MAX_REVERSE_MPS = 0.25
MIN_TURN_RADIUS_M = 0.42  # measured on jetracer-5
ASSUMED_BRAKING = 1.0    # m/s2, on purpose far below jetracer-5, which stopped from 0.8 m/s in 0.13 m (smartcity_braking.json)
ASSUMED_REACTION_S = 0.35  # one sweep plus the motor's lag, NOT MEASURED
AVOID_SPEED_MPS = 0.22
ARC_TOP_MPS = 0.40
REAR_AXLE_M = 0.135      # rear axle behind the LiDAR, ruler, jetracer-5
CURVATURES = tuple(1.0 / r for r in (0.45, 0.6, 0.9, 1.6))  # left turns, 1/m; the tightest leaves some reserve
PLAN_HALF_M = 0.12       # half the car's width (0.09) plus 3 cm
PLAN_FRONT_M = 0.15      # nose (0.13) plus 2 cm
PLAN_FAR_M = 1.5
PLAN_MIN_M = 0.50        # less way than this to go is a dead end
BENCH_SPEED_MPS = 0.15
COMMAND_TIMEOUT_S = 0.4
clock_s = getattr(time, "monotonic", lambda: os.times()[4])  # Python 2.7 has no time.monotonic
DESCRIPTOR = b"\xa5\x5a\x05\x00\x00\x40\x81"


class SweepParser(object):
    """Bytes of the RPLIDAR standard scan -> one list of 360 ranges per turn, as rplidarNode orders them."""

    def __init__(self):
        self.buffer, self.started, self.sweep = bytearray(), False, None

    def resync(self):
        """Forget what was read before a pause: it is old."""
        del self.buffer[:]
        self.sweep = None

    def feed(self, data):
        self.buffer += data
        buf, sweeps = self.buffer, []
        if not self.started:
            at = buf.find(DESCRIPTOR)
            if at < 0:
                del buf[:-len(DESCRIPTOR)]
                return sweeps
            del buf[:at + len(DESCRIPTOR)]
            self.started = True
        i = 0
        while i + 5 <= len(buf):
            if (buf[i] & 1) == (buf[i] >> 1 & 1) or not buf[i + 1] & 1:
                i += 1  # lost a byte: slide until the check bits fit again
                self.sweep = None
                continue
            if buf[i] & 1:
                if self.sweep is not None and self.sweep[1] >= MIN_SWEEP_POINTS:
                    sweeps.append(self.sweep[0])
                self.sweep = [[float("inf")] * BINS, 0]
            distance = (buf[i + 3] | buf[i + 4] << 8) / 4000.0
            if self.sweep is not None and RANGE_MIN_M <= distance <= RANGE_MAX_M:
                # The sensor turns clockwise and rplidarNode publishes pi - angle, with bin 0 at -pi.
                index = int(round(-(buf[i + 1] >> 1 | buf[i + 2] << 7) / 64.0)) % BINS
                self.sweep[0][index] = min(self.sweep[0][index], distance)
                self.sweep[1] += 1
            i += 5
        del buf[:i]
        return sweeps


def braking_speed(room):
    """Speed (m/s) from which the car can stop within ``room`` metres, with the ASSUMED braking and reaction."""
    lag = ASSUMED_BRAKING * ASSUMED_REACTION_S
    return math.sqrt(lag * lag + 2 * ASSUMED_BRAKING * max(0.0, room)) - lag


class FastGapFollower(GapFollower):
    """The top speed comes from the distance needed to stop, instead of 0.30 m/s until 1.45 m are clear."""

    def _trial_linear_limit(self, available, front_observed):
        if not front_observed:
            self.clear_scans = 0
            return 0.30  # nothing seen ahead may be a dark or shiny object
        self.clear_scans += 1
        by_braking = braking_speed(available - self.config["stop_distance_m"])
        return min(self.config["cruise_speed"], by_braking, 0.30 + 0.10 * self.clear_scans)


def straight_room(points):
    """Way free straight ahead for the car at the origin; points are (x, y) in its frame."""
    room = PLAN_FAR_M
    for x, y in points:
        if x > 0.0 and -PLAN_HALF_M <= y <= PLAN_HALF_M and x - PLAN_FRONT_M < room:
            room = x - PLAN_FRONT_M
    return max(0.0, room)


def arc_room(points, curvature):
    """Way (m, along the rear axle's path) the car can drive on a left turn before it touches a point."""
    radius = 1.0 / curvature
    nose = PLAN_FRONT_M + REAR_AXLE_M
    inner = radius - PLAN_HALF_M
    outer = math.hypot(nose, radius + PLAN_HALF_M)
    corner = math.hypot(nose, inner)
    room = math.pi / 2
    for x, y in points:
        ahead, across = x + REAR_AXLE_M, radius - y
        distance = math.hypot(ahead, across)
        if not inner <= distance <= outer:
            continue
        # Where on the car a point at this distance from the turning centre touches: the nose, or the inner side.
        if distance >= corner:
            touch = math.asin(min(1.0, nose / distance))
        else:
            touch = math.acos(min(1.0, inner / distance))
        angle = math.atan2(ahead, across) - touch
        if angle < 0.0:
            if x > 0.0 and x < PLAN_FRONT_M and 0.0 < y <= PLAN_HALF_M:
                return 0.0  # already beside the inner side
            continue
        room = min(room, angle)
    return room * radius


def after_arc(points, curvature, way):
    """The points as seen by the car after ``way`` metres of a left turn."""
    radius, turn = 1.0 / curvature, way * curvature
    c, s = math.cos(turn), math.sin(turn)
    out = []
    for x, y in points:
        dx, dy = x + REAR_AXLE_M - radius * s, y - radius * (1.0 - c)
        out.append((dx * c + dy * s - REAR_AXLE_M, dy * c - dx * s))
    return out


def plan_way(points, side=0, banned=()):
    """Best of: straight on, turn now, or go on a little and turn at full lock.

    Returns (way free in m, curvature to steer now (+ left), final heading in degrees), or None when nothing goes on
    for PLAN_MIN_M. ``side`` is the side of the last turn; changing it costs."""
    seen, near = set(), []
    for x, y in points:
        cell = (round(x / 0.05), round(y / 0.05))
        if cell not in seen and -0.3 < x < 1.8 and abs(y) < 1.6:
            seen.add(cell)
            near.append((x, y))
    mirror = [(x, -y) for x, y in near]

    def allowed(heading):
        return not any(abs(heading - centre) <= half for centre, half in banned)

    plans = []
    ahead = straight_room(near)
    if allowed(0.0):
        plans.append((ahead, ahead, 0.0, 0.0))
    for sign, cloud in ((1, near), (-1, mirror)):
        cost = 0.25 if side and sign != side else 0.0
        for first in (0.0, 0.15, 0.30, 0.45):
            if first and first > ahead - 0.03:
                break
            shifted = [(x - first, y) for x, y in cloud] if first else cloud
            for curvature in (CURVATURES if not first else CURVATURES[:1]):
                room = arc_room(shifted, curvature)
                for way in (0.20, 0.40, 0.60, 0.75):
                    if way > room - 0.03:
                        break
                    heading = sign * math.degrees(way * curvature)
                    if not allowed(heading):
                        continue
                    total = first + way + straight_room(after_arc(shifted, curvature, way))
                    score = min(total, PLAN_FAR_M) - cost - 0.10 * way * curvature - 0.05 * bool(first)
                    plans.append((score, total, 0.0 if first else sign * curvature, heading))
    plans = [plan for plan in plans if plan[1] >= PLAN_MIN_M]
    return max(plans)[1:] if plans else None


class ArcFollower(FastGapFollower):
    """While the way ahead is clear: the gap follower. Otherwise plan with the car's real turning circle, because
    straight corridors to the side say nothing about whether the car can turn into them."""

    turn_side, turn_kept = 0, 0

    def decide(self, *args, **kwargs):
        decision = super(ArcFollower, self).decide(*args, **kwargs)
        self.turn_kept = max(0, self.turn_kept - 1)
        if decision["reason"] in ("clear", "scan_too_old", "too_few_valid_returns"):
            return decision
        points, _ = scan_points(*(args[:5] + (self.config,)))
        plan = plan_way(points, self.turn_side if self.turn_kept else 0, self.banned_headings)
        if plan is None:
            self._stop("obstacle_too_close")
            return dict(decision, state="stop", reason="obstacle_too_close", linear=0.0, angular=0.0, heading_deg=0.0)
        total, curvature, heading = plan
        speed = max(self.config["creep_speed"], min(ARC_TOP_MPS, self.config["cruise_speed"], braking_speed(total - 0.30)))
        if heading:
            self.turn_side, self.turn_kept = (1 if heading > 0 else -1), 12
        state = SLOW if not curvature else AVOID_LEFT if curvature > 0 else AVOID_RIGHT
        return dict(decision, state=state, reason="arc_turn" if curvature else "arc_straight", linear=speed,
                    angular=speed * curvature, heading_deg=heading, plan_way_m=round(total, 2))


class Eyes(CenteringFollower):
    def reset(self):
        """Called by the recovery after a move. Without it recovery.py sets ``previous`` to None and the next centring
        step fails."""
        self.previous = 0.0
        self.gap.side, self.gap._hold_left, self.gap._last_angular = 0, 0, 0.0
        self.gap.turn_kept = 0


# ----- getting out of a dead end: search over short pieces of driving, forward and back -----------------------------
CELL_M = 0.02            # grid of the places where the car's outline would touch a LiDAR point
GRID_M = 1.7             # half the grid's side
GRID_N = int(2 * GRID_M / CELL_M) + 1
CIRCLES_X = (-0.11, -0.0135, 0.083)  # three circles cover the car (LiDAR frame: tail -0.157, nose 0.13, half width 0.09)
BODY_RADII_M = (0.12, 0.11, 0.10)    # 0.102 just covers it; the first one that lets the car stand where it is, is used
LOCK_RADIUS_M = 0.45
STEP_M = 0.10
OPEN_WAY_M = 1.0         # straight way that counts as "out"
MANOEUVRE_MPS = 0.25
GEAR_COST_S = 1.0        # stopping, settling and starting the other way
MAX_NODES = 6000


def touch_grid(points, radius):
    reach = int(math.ceil(radius / CELL_M))
    disc = [dx * GRID_N + dy for dx in range(-reach, reach + 1) for dy in range(-reach, reach + 1)
            if math.hypot(dx, dy) * CELL_M <= radius]
    grid, seen = bytearray(GRID_N * GRID_N), set()
    low, high = reach, GRID_N - reach - 1
    for x, y in points:
        ix, iy = int(round((x + GRID_M) / CELL_M)), int(round((y + GRID_M) / CELL_M))
        if low <= ix <= high and low <= iy <= high and (ix, iy) not in seen:
            seen.add((ix, iy))
            base = ix * GRID_N + iy
            for offset in disc:
                grid[base + offset] = 1
    return grid


def fits(grid, x, y, yaw):
    """True when the car with its LiDAR at x, y touches nothing. Outside the grid counts as not known, so no."""
    c, s = math.cos(yaw), math.sin(yaw)
    for ahead in CIRCLES_X:
        ix, iy = int((x + ahead * c + GRID_M) / CELL_M + 0.5), int((y + ahead * s + GRID_M) / CELL_M + 0.5)
        if not (0 <= ix < GRID_N and 0 <= iy < GRID_N) or grid[ix * GRID_N + iy]:
            return False
    return True


def moved(x, y, yaw, way, curvature):
    """LiDAR pose after ``way`` metres (negative: back) of the rear axle on a curve."""
    ax, ay = x - REAR_AXLE_M * math.cos(yaw), y - REAR_AXLE_M * math.sin(yaw)
    turn = way * curvature
    ax += way * math.cos(yaw + turn / 2)
    ay += way * math.sin(yaw + turn / 2)
    yaw += turn
    return ax + REAR_AXLE_M * math.cos(yaw), ay + REAR_AXLE_M * math.sin(yaw), yaw


def way_ahead(grid, x, y, yaw, far=OPEN_WAY_M):
    c, s, way = math.cos(yaw), math.sin(yaw), 0.0
    while way < far:
        px, py = x + (way + 0.06 + CIRCLES_X[2]) * c, y + (way + 0.06 + CIRCLES_X[2]) * s
        if abs(px) >= GRID_M - CELL_M or abs(py) >= GRID_M - CELL_M:
            return far  # further than the grid shows: taken as open
        if grid[int((px + GRID_M) / CELL_M + 0.5) * GRID_N + int((py + GRID_M) / CELL_M + 0.5)]:
            return way
        way += 0.06
    return far


def find_way_out(points, closed=()):
    """Quickest list of (gear, curvature, metres) that ends facing OPEN_WAY_M of road, else the furthest back-up.

    ``closed``: (x, y, heading) of dead ends in the car's frame, at the wall. Facing one of them is no way out unless
    the way goes past it. Returns (moves, found, nodes)."""
    for radius in BODY_RADII_M:
        grid = touch_grid(points, radius)
        if fits(grid, 0.0, 0.0, 0.0):
            break
    else:
        # Something is already within the outline: leave it out, it can only be moved away from.
        grid = touch_grid([(x, y) for x, y in points if not (-0.2 < x < 0.17 and abs(y) < 0.13)], radius)
        if not fits(grid, 0.0, 0.0, 0.0):
            return [], False, 0

    def leads_out(x, y, yaw):
        if way_ahead(grid, x, y, yaw) < OPEN_WAY_M:
            return False
        for cx, cy, heading in closed:
            c, s = math.cos(heading), math.sin(heading)
            ahead, side = (cx - x) * c + (cy - y) * s, (cy - y) * c - (cx - x) * s
            if ahead > OPEN_WAY_M - 0.1 and abs(side) < 0.35 and math.cos(yaw - heading) > 0.6:
                return False
        return True

    lock = 1.0 / LOCK_RADIUS_M
    start = (0.0, 0.0, 0.0)
    best_cost, parent, done = {}, {}, set()
    queue, count, furthest = [(0.0, 0, start, 0, 0.0, None)], 0, (0.0, None)
    nodes = 0
    while queue and nodes < MAX_NODES:
        cost, _, pose, gear, curvature, came = heapq.heappop(queue)
        x, y, yaw = pose
        key = (int(round(x / 0.06)), int(round(y / 0.06)), int(round(yaw / 0.2618)) % 24, gear)
        if key in done:
            continue
        done.add(key)
        parent[key] = came
        nodes += 1
        if gear and leads_out(x, y, yaw):
            return moves_to(parent, key), True, nodes
        back = -x - 0.5 * abs(yaw)
        if back > furthest[0]:
            furthest = (back, key)
        for next_gear in (1, -1):
            change = GEAR_COST_S if gear and next_gear != gear else 0.0
            for bend in (0.0, lock, -lock):
                half = moved(x, y, yaw, next_gear * STEP_M / 2, bend)
                if not fits(grid, *half):
                    continue
                full = moved(x, y, yaw, next_gear * STEP_M, bend)
                if not fits(grid, *full):
                    continue
                count += 1
                heapq.heappush(queue, (cost + STEP_M / MANOEUVRE_MPS + change + (0.15 if bend != curvature else 0.0),
                                       count, full, next_gear, bend, (key, next_gear, bend)))
    if furthest[1] is not None and furthest[0] > 0.15:
        return moves_to(parent, furthest[1]), False, nodes
    return [], False, nodes


def moves_to(parent, key):
    steps = []
    while parent[key] is not None:
        key, gear, bend = parent[key]
        steps.append((gear, bend))
    moves = []
    for gear, bend in reversed(steps):
        if moves and moves[-1][0] == gear and moves[-1][1] == bend:
            moves[-1][2] += STEP_M
        else:
            moves.append([gear, bend, STEP_M])
    return [tuple(move) for move in moves]


class WayOut(object):
    """Follower that takes over when ``base`` has stopped in front of something, until the car faces open road."""

    STUCK_S = 0.25
    SETTLE_S = 0.45
    CLOSED_S = 25.0

    def __init__(self, base, clock, speed_factor=0.87):
        self.base, self.clock, self.speed_factor = base, clock, speed_factor
        self.pose = (0.0, 0.0, 0.0)  # estimated from the commands
        self.sent, self.sent_at = (0.0, 0.0), None
        self.closed = []  # (x, y, heading, expires) in the estimated frame
        self.search_s, self.searches = 0.0, 0
        self.lost_scan()

    def lost_scan(self):
        self.stuck_since, self.moves, self.left, self.until, self.escaping = None, [], 0.0, 0.0, False
        self.sent = (0.0, 0.0)
        return self.base.lost_scan()

    def _advance(self, now):
        if self.sent_at is not None:
            linear, curvature = self.sent
            way = linear * self.speed_factor * min(0.3, max(0.0, now - self.sent_at))
            self.pose = moved(*(self.pose + (way, curvature)))
            self.left -= abs(way)
        self.sent_at = now

    def _closed_here(self, now):
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        self.closed = [item for item in self.closed if item[3] > now]
        return [((cx - x) * c + (cy - y) * s, (cy - y) * c - (cx - x) * s, heading - yaw)
                for cx, cy, heading, _ in self.closed]

    def _result(self, decision, linear, curvature):
        self.sent = (linear, curvature)
        return dict(decision, linear=linear, angular=abs(linear) * curvature)

    def _stand(self, reason, **extra):
        self.sent = (0.0, 0.0)
        return dict(extra, state="stop", reason=reason, linear=0.0, angular=0.0, heading_deg=0.0)

    def decide(self, *args, **kwargs):
        now = self.clock()
        self._advance(now)
        decision = self.base.decide(*args, **kwargs)
        if decision["reason"] in ("scan_too_old", "too_few_valid_returns"):
            self.moves = []
            self.sent = (0.0, 0.0)
            return decision
        points, _ = scan_points(*(args[:5] + (self.base.config,)))
        go = decision["linear"] > 0.0 and not self._into_closed(decision, now)
        if go and self.escaping:  # in the middle of turning round only a long way counts
            go = self._way(decision) >= 1.2
        if self.moves and not (go and self.moves[0][0] > 0):
            return self._follow(points, now)
        if now < self.until and not self.moves:
            return self._stand("way_out_settle")
        if go:
            self.stuck_since, self.moves, self.escaping = None, [], False
            self.sent = (decision["linear"], decision["angular"] / decision["linear"])
            return decision
        if self.stuck_since is None:
            self.stuck_since = now
        if now - self.stuck_since < self.STUCK_S:
            self.sent = (0.0, 0.0)
            return dict(decision, linear=0.0, angular=0.0)
        return self._search(points, now)

    @staticmethod
    def _way(decision):
        return decision.get("plan_way_m") or decision["free_m"]["center"]

    def _into_closed(self, decision, now):
        """Driving back into a road that was found closed a moment ago (and not past what closed it)."""
        final = math.radians(decision.get("heading_deg", 0.0))
        for x, y, heading in self._closed_here(now):
            if 0.0 < x < 1.5 and abs(y) < 0.35 and math.cos(heading - final) > 0.7 and self._way(decision) < x + 0.1:
                return True
        return False

    def _search(self, points, now):
        # Remember where the road was closed: the wall ahead of the nose, in the direction the car faces.
        ahead = min([x for x, y in points if x > PLAN_FRONT_M and abs(y) <= PLAN_HALF_M] or [9.0])
        x, y, yaw = self.pose
        if ahead < 0.8 and not any(cx * cx + cy * cy < 0.8 and math.cos(h) > 0.8 for cx, cy, h in self._closed_here(now)):
            self.closed.append((x + ahead * math.cos(yaw), y + ahead * math.sin(yaw), yaw, now + self.CLOSED_S))
        began = time.time()
        closed = self._closed_here(now)
        moves, found, nodes = find_way_out(points, closed)
        if not moves and closed:
            moves, found, nodes = find_way_out(points)  # the marked road may be the only one
            self.closed = []
        self.search_s, self.searches = time.time() - began, self.searches + 1
        self.stuck_since = now  # search again after STUCK_S when there is no way at all
        extra = dict(way_out_found=found, way_out_nodes=nodes, way_out_s=round(self.search_s, 3),
                     way_out_moves=[[g, round(c, 2), round(m, 2)] for g, c, m in moves[:8]])
        if not moves:
            return self._stand("way_out_none", **extra)
        self.moves, self.left, self.escaping = moves, moves[0][2], True
        return self._stand("way_out_plan", **extra)

    def _follow(self, points, now):
        gear, curvature, _ = self.moves[0]
        if self.left <= 0.02:
            self.moves.pop(0)
            if not self.moves:
                return self._end(now, "way_out_done")
            if self.moves[0][0] != gear:
                return self._end(now, "way_out_turn")  # stand still, look again and plan the rest from there
            gear, curvature, self.left = self.moves[0]
        near = [(x, y) for x, y in points if abs(x) < 0.5 and abs(y) < 0.5]
        for radius in BODY_RADII_M[1:] + (0.092, 0.085):
            grid = touch_grid(near, radius)
            if fits(grid, 0.0, 0.0, 0.0):
                break
        room = 0.0
        while room < 0.24 and fits(grid, *moved(0.0, 0.0, 0.0, gear * (room + 0.03), curvature)):
            room += 0.03
        if room < 0.085:
            return self._end(now, "way_out_blocked")
        # Slow for the last bit, whether it ends at a wall or where the next move turns back.
        last = len(self.moves) == 1 or self.moves[1][0] != gear
        speed = MANOEUVRE_MPS if room > 0.20 and not (last and self.left < 0.12) else min(0.15, MANOEUVRE_MPS)
        state = "reverse" if gear < 0 else "way_out_forward"
        return self._result({"state": state, "reason": "way_out", "heading_deg": 0.0, "way_out_left_m": round(self.left, 2)},
                            gear * speed, curvature)

    def _end(self, now, reason):
        self.moves, self.until, self.stuck_since = [], now + self.SETTLE_S, now - self.STUCK_S
        self.base.reset()
        self.escaping = reason != "way_out_done"
        return self._stand(reason)


class Pilot(object):
    """Sweeps in, (decision, linear, angular) out."""

    # Everything here means angular / linear as the path's curvature, but the car takes the wheel angle from angular
    # alone: at 0.15 m/s that is the same, at 0.5 m/s it steers three times too hard. TURN_GAIN here corrects it. None
    # keeps the commands of the runs of 26/12 as they were.
    turn_gain = None

    def __init__(self, config, speed=None, stop_distance=0.25, clock=clock_s):
        config = dict(config, stop_distance_m=stop_distance)
        if speed is not None:
            slow = min(AVOID_SPEED_MPS, speed)
            config.update(cruise_speed=speed, slow_speed=slow, creep_speed=min(0.10, slow))
        gap = ArcFollower(config, adaptive_speed=True)
        self.config = gap.config
        # The road is 0.58 m wide (vehicle_geometry.json), so with one wall in sight the middle is 0.29 m from it.
        self.eyes = Eyes(gap, {"half_road_m": 0.29})
        self.recovery = WayOut(self.eyes, clock)
        self.previous = None

    def fill(self, ranges):
        """About a quarter of the 1 degree bins get no point in one turn; take those from the turn before."""
        previous, self.previous = self.previous, ranges
        if previous is None:
            return ranges
        return [old if math.isinf(new) else new for new, old in zip(ranges, previous)]

    def decide(self, ranges, driving=True):
        follower = self.recovery if driving else self.eyes
        decision = follower.decide(-math.pi, 2 * math.pi / BINS, self.fill(ranges), RANGE_MIN_M, RANGE_MAX_M)
        linear, angular = decision["linear"], self.steer(decision)
        if self.turn_gain and linear:
            angular = max(-0.4, min(0.4, angular / abs(linear) / self.turn_gain))  # full lock is at about 0.34
        return decision, linear, angular

    def lost(self):
        self.previous = None
        return self.recovery.lost_scan(), 0.0, 0.0

    @staticmethod
    def steer(decision):
        """The follower's steering was tuned near 0.15 m/s and the centring near 0.35 m/s. The board turns angular
        into a wheel angle as atan(wheelbase * angular / speed) (fits the 19/12 turn tests on jetracer-5, all at
        0.15 m/s), so a faster car needs more angular for the same wheels."""
        linear, angular = decision["linear"], decision["angular"]
        if linear <= 0 or decision["reason"].startswith(("way_out", "arc")):
            return angular
        tuned_at = 0.35 if decision["reason"].startswith("center_") else 0.15
        angular *= max(1.0, linear / tuned_at)
        limit = min(MAX_ANGULAR, max(0.4, linear / MIN_TURN_RADIUS_M))
        return max(-limit, min(limit, angular))


def frame(kind, payload):
    body = bytearray([0xAA, 0x55, len(payload) + 5, kind]) + payload
    return bytes(body + bytearray([sum(body) & 0xFF]))


def velocity_frame(linear, angular):
    # jetracer.cpp also sends the forward speed in the second (sideways) field.
    x, yaw = int(linear * 1000), int(angular * 1000)
    return frame(0x11, struct.pack(">3h", x, x, yaw))


# What /jetracer sends at start on jetracer-5: PID 350, 120, 0, linear correction 1.0, servo bias 0; steering curve.
SETUP = (frame(0x12, struct.pack(">5h", 350, 120, 0, 1000, 0)),
         frame(0x13, struct.pack("<4f", -0.016073, 0.176183, -23.428084, 1500.0)))


def read_telemetry(buf):
    """Remove complete board frames from buf; return the last valid one as a dict, or None."""
    latest = None
    while True:
        at = buf.find(b"\xaa\x55")
        if at < 0:
            del buf[:-1]
            return latest
        del buf[:at]
        if len(buf) < 3 or len(buf) < buf[2]:
            return latest
        size = buf[2]
        if size < 43 or sum(buf[:size - 1]) & 0xFF != buf[size - 1]:
            del buf[:2]
            continue
        odom, wheels = struct.unpack(">3h", bytes(buf[22:28])), struct.unpack(">4h", bytes(buf[34:42]))
        latest = {"odom_x_m": odom[0] / 1000.0, "odom_y_m": odom[1] / 1000.0, "odom_yaw_rad": odom[2] / 1000.0,
                  "wheel_left": wheels[0], "wheel_right": wheels[1], "set_left": wheels[2], "set_right": wheels[3]}
        del buf[:size]


def motor_loop(pipe, write, read, clock=clock_s):
    """Send the newest (linear, angular) at 50 Hz and report telemetry at 10 Hz.

    Zero speed when commands stop arriving, on None, on a bad command and when the pipe closes.
    """
    command, last, buf, reported = (0.0, 0.0), clock(), bytearray(), 0.0
    try:
        while True:
            if pipe.poll(0.02):
                try:
                    command = pipe.recv()
                except EOFError:
                    return
                if command is None:
                    return
                if not (-MAX_REVERSE_MPS <= command[0] <= MAX_TRIAL_SPEED_MPS and abs(command[1]) <= MAX_ANGULAR):
                    return
                last = clock()
            elif clock() - last > COMMAND_TIMEOUT_S:
                command = (0.0, 0.0)
            write(velocity_frame(*command))
            buf += read()
            telemetry = read_telemetry(buf)
            if telemetry and clock() - reported >= 0.1:
                reported = clock()
                pipe.send(telemetry)
    except (BrokenPipeError, ConnectionResetError):
        pass  # the main program died; stop below
    finally:
        for _ in range(15):
            write(velocity_frame(0.0, 0.0))
            time.sleep(0.02)


def motor_process(pipe, parent_end, port):
    import fcntl
    from lidar_raw_check import read_for, set_raw
    parent_end.close()  # otherwise this process would never see the pipe close
    for name in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
        signal.signal(name, signal.SIG_IGN)  # the parent stops us through the pipe
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        set_raw(fd, 115200)

        def write(data):
            try:
                os.write(fd, data)
            except BlockingIOError:
                pass  # the board is not reading; the next command comes in 20 ms

        def read():
            try:
                return os.read(fd, 4096)
            except BlockingIOError:
                return b""

        for data in SETUP:
            time.sleep(0.02)
            write(data)
        write(velocity_frame(0.0, 0.0))
        if read_telemetry(bytearray(read_for(fd, 1.5))) is None:
            raise RuntimeError("the motor board on {} sends no telemetry".format(port))
    except Exception as exc:
        pipe.send("motor not available: {!r}".format(exc))
        return
    pipe.send("ready")
    motor_loop(pipe, write, read)


class Motor(object):
    def __init__(self, port=MOTOR_PORT):
        self.telemetry = None
        self.pipe, child = multiprocessing.Pipe()
        self.process = multiprocessing.Process(target=motor_process, args=(child, self.pipe, port))
        self.process.start()
        child.close()
        try:
            answer = self.pipe.recv() if self.pipe.poll(10) else "motor process did not answer in 10 s"
        except EOFError:
            answer = "motor process died while starting"
        if answer != "ready":
            self.close()
            raise RuntimeError(answer)

    def send(self, linear, angular):
        self.pipe.send((linear, angular))
        while self.pipe.poll():
            self.telemetry = self.pipe.recv()

    def close(self):
        try:
            self.pipe.send(None)
        except (OSError, ValueError):
            pass
        self.process.join(3)
        if self.process.is_alive():
            print("WARNING: motor process is still running. LIFT THE CAR and switch it off.")
        self.pipe.close()


def open_lidar(port):
    import fcntl
    from lidar_raw_check import read_for, set_dtr, set_raw
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        set_raw(fd, 115200)
        try:
            set_dtr(fd, False)
        except OSError:
            pass  # a pseudo-terminal in the tests has no DTR line
        os.write(fd, b"\xa5\x25")
        read_for(fd, 0.2)
        os.write(fd, b"\xa5\x40")
        read_for(fd, 2.0)
        os.write(fd, b"\xa5\x20")
    except Exception:
        os.close(fd)
        raise
    return fd


def nearest(ranges, centre_deg, half_deg=15):
    """Nearest return around a car heading (0 ahead, + left). Bin i is heading i because the LiDAR is mounted
    turned by 180 degrees (lidar_yaw_deg) and bin 0 is -pi."""
    best = min(ranges[(centre_deg + d) % BINS] for d in range(-half_deg, half_deg + 1))
    return "  -  " if math.isinf(best) else "{:.2f}m".format(best)


def describe(decision, linear, angular, ranges):
    near = "" if ranges is None else "front={} left={} right={} back={}".format(
        *[nearest(ranges, h) for h in (0, 90, 270, 180)])
    return "{:13s} {:26s} heading={:4.0f} v={:+.2f} turn={:+.2f} {}".format(
        decision["state"], decision["reason"], decision.get("heading_deg", 0), linear, angular, near)


def millimetres(ranges):
    """For the log: 0 where there is no return."""
    return None if ranges is None else [0 if math.isinf(r) else int(r * 1000) for r in ranges]


def run(args, motor=None):
    import select
    import termios
    pilot = Pilot(load_config(args.config), args.speed, args.stop_distance)
    if getattr(args, "steer_fix", False):
        pilot.turn_gain = TURN_GAIN
    max_age = pilot.config["max_scan_age_s"]
    os.makedirs(args.log_dir, exist_ok=True)
    path = os.path.join(args.log_dir, "decision_noros_{}.jsonl".format(time.strftime("%Y%m%dT%H%M%S")))
    log = DecisionLog(path, asynchronous=True)
    fd, parser, sweeps, last_state, last_print, last_kick = None, SweepParser(), 0, None, 0.0, 0.0
    try:
        fd = open_lidar(args.port)
        began = last_sweep = time.monotonic()
        go_at = began + args.countdown if motor else None
        end = None if args.duration is None else began + args.duration + (args.countdown if motor else 0)
        while end is None or time.monotonic() < end:
            data = os.read(fd, 4096) if select.select([fd], [], [], 0.05)[0] else b""
            now = time.monotonic()
            complete = parser.feed(data) if data else []
            driving = motor is not None and now >= go_at
            if complete:
                last_sweep, sweeps = now, sweeps + len(complete)
                ranges = complete[-1]
                decision, linear, angular = pilot.decide(ranges, driving)
                if time.monotonic() - now > 0.2:  # after a search the bytes waiting are old
                    termios.tcflush(fd, termios.TCIFLUSH)
                    parser.resync()
            elif now - last_sweep > max_age:
                ranges, (decision, linear, angular) = None, pilot.lost()
                if motor is not None and sweeps == 0 and now >= go_at:
                    print("Refused: no LiDAR data before the start.")
                    return 1
                if now - max(last_sweep, last_kick) > 2.0:  # ask the LiDAR to start again
                    last_kick, parser = now, SweepParser()
                    os.write(fd, b"\xa5\x25")
                    time.sleep(0.05)
                    os.write(fd, b"\xa5\x20")
            else:
                continue
            if not driving:
                linear = angular = 0.0
            telemetry = None
            if motor is not None:
                motor.send(linear, angular)
                telemetry = motor.telemetry
            log.log(dict(decision, driving=driving, sent_linear=linear, sent_angular=angular, telemetry=telemetry,
                         ranges_mm=millimetres(ranges)), {
                "scan": time.time() if complete else None})
            if (decision["state"], decision["reason"]) != last_state or now - last_print > 1.0:
                last_state, last_print = (decision["state"], decision["reason"]), now
                wait = "" if driving or motor is None else "  start in {:.0f}".format(go_at - now)
                print(describe(decision, linear, angular, ranges) + wait, flush=True)
        seconds = time.monotonic() - began
        print("DONE: {} sweeps in {:.0f} s = {:.1f} Hz".format(sweeps, seconds, sweeps / seconds))
        return 0 if sweeps else 1
    finally:
        if motor is not None:
            motor.close()
        if fd is not None:
            try:
                os.write(fd, b"\xa5\x25")
            finally:
                os.close(fd)
        log.close()
        print("Log: " + path)


def bench(motor):
    """Wheels off the ground. Shows which way steering turns and whether the wheels turn forward."""
    try:
        for label, speed, angular, seconds in (
                ("LEFT, rear wheels FORWARD", BENCH_SPEED_MPS, 0.4, 2.0), ("RIGHT, rear wheels FORWARD", BENCH_SPEED_MPS, -0.4, 2.0),
                ("STRAIGHT, everything stands still", 0.0, 0.0, 1.0),
                ("STRAIGHT, rear wheels BACKWARD", -BENCH_SPEED_MPS, 0.0, 2.0)):
            print("Front wheels " + label)
            sys.stdout.flush()
            end = clock_s() + seconds
            while clock_s() < end:
                motor.send(speed, angular)
                time.sleep(0.05)
            print("   board reports: {}".format(motor.telemetry))
        print("BENCH DONE")
        return 0
    finally:
        motor.close()


def add_drive_args(parser):
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--bench", action="store_true")
    mode.add_argument("--drive", action="store_true")
    parser.add_argument("--speed", type=float, help="top speed in m/s, at most {}; required with --drive".format(
        MAX_TRIAL_SPEED_MPS))
    parser.add_argument("--duration", type=float, help="seconds; default: until Ctrl+C when driving, 20 when watching")
    parser.add_argument("--countdown", type=float, default=5.0)
    parser.add_argument("--stop-distance", type=float, default=0.25, help="metres ahead of the bumper (default 0.25)")
    parser.add_argument("--steer-fix", action="store_true",
                        help="steer by what the car really does with angular (measured 26/12); for more than 0.3 m/s")
    local = os.path.join(HERE, "smartcity_gap.json")
    parser.add_argument("--config", default=local if os.path.isfile(local) else
                        os.path.join(ROOT, "configs", "smartcity_gap.json"))
    parser.add_argument("--log-dir", default=os.path.join(ROOT, "logs"))


def check_drive_args(parser, args):
    if args.drive:
        if args.speed is None or not 0.06 <= args.speed <= MAX_TRIAL_SPEED_MPS:
            parser.error("--drive needs --speed from 0.06 to {} m/s".format(MAX_TRIAL_SPEED_MPS))
    elif args.speed is not None:
        parser.error("--speed only goes with --drive")
    if args.duration is None and not args.drive:
        args.duration = 20.0
    if args.duration is not None and args.duration <= 0:
        parser.error("--duration must be above 0")
    if not 3 <= args.countdown <= 30:
        parser.error("--countdown must be 3 to 30")
    if not 0.2 <= args.stop_distance < 0.6:
        parser.error("--stop-distance must be 0.2 to 0.6")
    return args


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_drive_args(parser)
    parser.add_argument("--port", default=PORT)
    parser.add_argument("--motor-port", default=MOTOR_PORT)
    return check_drive_args(parser, parser.parse_args(argv))


def stop_on_signals():
    """End like Ctrl+C on SIGTERM and SIGHUP, unless nohup already told the program to ignore the hang-up."""
    def stop(_signum, _frame):
        raise KeyboardInterrupt

    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name) and signal.getsignal(getattr(signal, name)) != signal.SIG_IGN:
            signal.signal(getattr(signal, name), stop)


def main(argv=None):
    args = parse_args(argv)
    stop_on_signals()
    try:
        motor = Motor(args.motor_port) if args.bench or args.drive else None
        return bench(motor) if args.bench else run(args, motor)
    except KeyboardInterrupt:
        print("STOPPED")
        return 130
    except (OSError, RuntimeError) as exc:
        print("Stopped: {}".format(exc))
        return 1


if __name__ == "__main__":
    sys.exit(main())
