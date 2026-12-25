"""V12 turn geometry: when to steer, whether it fits, when to reverse.

Pure arithmetic without camera or motor, so the same code runs on the car, in
the tests and in tools/simulate_turns_v12.py.

Floor frame of one turn, mirrored so the turn always goes to +x. The inside
island corner is (0, 0). The car arrives in +y direction on the road
-road < x < 0 and leaves in +x direction through 0 < y < arm. A pose is the
middle of the rear axle and the heading psi (0 = arriving, 90 deg = leaving).
"""
from collections import namedtuple
import math

import numpy as np


Pose = namedtuple("Pose", "x y psi")
Place = namedtuple("Place", "road arm tee")     # Clear widths. tee: road ends beyond the arm.


class Geometry:
    def __init__(self, cfg):
        self.cfg = cfg
        half, front, rear = .5*cfg["car_width_m"], cfg["car_front_m"], cfg["car_rear_m"]
        side = np.linspace(-rear, front, 13)
        end = np.linspace(-half, half, 7)
        # Points around the body: (ahead of the rear axle, to the right).
        self.body = np.array([(a, s) for s in (-half, half) for a in side]
                             + [(a, s) for a in (-rear, front) for s in end[1:-1]]).T

    def clearance(self, x, y, psi, place):
        """Smallest distance body to paint for each pose; negative = overlap."""
        ahead, right = self.body
        s, c = np.sin(psi)[:, None], np.cos(psi)[:, None]
        px = np.asarray(x)[:, None]+ahead*s+right*c
        py = np.asarray(y)[:, None]+ahead*c-right*s

        def block(dx, dy):
            # Distance to a quarter plane; dx, dy > 0 inside it.
            inside = (dx > 0) & (dy > 0)
            return np.where(inside, -np.minimum(dx, dy),
                            np.hypot(np.maximum(0., -dx), np.maximum(0., -dy)))
        near = block(px, -py)
        far = block(px, py-place.arm)
        other = px+place.road
        if place.tee:
            other = np.minimum(other, np.where(px < 0, place.arm-py, 9.))
        else:
            # The opposite side road is open floor, its two corners are not.
            other = np.minimum(block(-place.road-px, -py), block(-place.road-px, py-place.arm))
        return np.minimum(np.minimum(near, far), other).min(axis=1)

    @staticmethod
    def arc(pose, radius, end, forward=True, step=.05):
        """Poses while turning to heading `end`. Reversing uses opposite lock."""
        n = max(2, int(abs(end-pose.psi)/step)+2)
        psi = np.linspace(pose.psi, end, n)
        sign = 1. if forward else -1.
        return (pose.x+sign*radius*(math.cos(pose.psi)-np.cos(psi)),
                pose.y+sign*radius*(np.sin(psi)-math.sin(pose.psi)), psi)

    @staticmethod
    def straight(pose, length, n=5):
        s = np.linspace(0., length, n)
        return (pose.x+s*math.sin(pose.psi), pose.y+s*math.cos(pose.psi), np.full(n, pose.psi))

    @staticmethod
    def last(path):
        return Pose(float(path[0][-1]), float(path[1][-1]), float(path[2][-1]))

    def forward(self, pose, place, lead=0.):
        """(distance, clearance) along: lead straight, full lock, straight out."""
        cfg = self.cfg
        parts = []
        if lead > 0.:
            parts.append(self.straight(pose, lead))
            pose = self.last(parts[-1])
        end = math.radians(cfg["turn_end_deg"])
        if pose.psi < end:
            parts.append(self.arc(pose, cfg["turn_radius_m"], end))
            pose = self.last(parts[-1])
        # The lane centre corrects the rest after the exit; judge a short piece.
        parts.append(self.straight(Pose(pose.x, pose.y, max(pose.psi, .5*math.pi)), .12, 4))
        x, y, psi = (np.concatenate(v) for v in zip(*parts))
        return (np.concatenate(([0.], np.cumsum(np.hypot(np.diff(x), np.diff(y))))),
                self.clearance(x, y, psi, place))

    def fits(self, pose, place, lead=0.):
        return float(self.forward(pose, place, lead)[1].min())

    def start_now(self, pose, place):
        """True at the point where waiting any longer stops helping."""
        lead = self.cfg["steer_lag_m"]
        now = self.fits(pose, place, lead)
        later = [self.fits(pose, place, lead+d) for d in (.02, .04, .07)]
        return now >= max(later)-.002, max([now]+later)

    def room(self, pose, place, minimum):
        """Distance the car may still roll in this arc before `minimum`."""
        s, c = self.forward(pose, place)
        bad = np.flatnonzero(c < minimum)
        return float(s[bad[0]]) if len(bad) else float("inf")

    def best_reverse(self, pose, place):
        """(yaw to gain, worst clearance) of one reverse with opposite lock."""
        cfg = self.cfg
        radius, best = cfg["reverse_radius_m"], (0., -1.)
        most = min(math.radians(cfg["turn_end_deg"])-pose.psi, cfg["reverse_max_m"]/radius)
        for gain in np.arange(math.radians(8.), most+.01, math.radians(3.)):
            back = self.arc(pose, radius, pose.psi+gain, forward=False)
            # The first moment is where the car already stands.
            c = float(self.clearance(*back, place=place)[1:].min())
            if c < cfg["reverse_clearance_m"]-.02:
                break
            value = min(c, self.fits(self.last(back), place))
            if value > best[1]+.002:
                best = (float(gain), value)
        return best


class TurnDriver:
    """Decides steering side, motor direction and stop for one turn.

    modes: wait, forward, brake, reverse, settle, done, failed. `gear` is what
    the motor may do now: 1 forward, 0 neutral, -1 slow reverse. Reversing is
    decided here without the operator. Yaw is measured; distance in an arc is
    yaw times radius, so a car that does not move cannot complete a turn.
    """
    def __init__(self, cfg, place):
        self.cfg, self.place, self.geo = cfg, place, Geometry(cfg)
        self.mode, self.gear, self.steer = "wait", 1, 0.
        self.pose = None
        self.since = self.last = 0.
        self.speed = cfg["speed_mps"]
        self.reverses = 0
        self.best = self.clear = None
        self.reason = ""
        self.goal = self.started_psi = self.moved = self.settled_psi = 0.
        self.events = []

    def _to(self, mode, stamp, gear, steer):
        self.mode, self.since, self.gear, self.steer = mode, stamp, gear, steer

    def _note(self, stamp, kind, **values):
        self.events.append(dict(values, t=round(stamp, 3), event=kind, psi_deg=round(
            math.degrees(self.pose.psi), 1), x_m=round(self.pose.x, 3), y_m=round(self.pose.y, 3)))

    def fail(self, stamp, reason):
        self.reason = reason
        self._to("failed", stamp, 0, 0.)

    def wait(self, stamp, pose, speed):
        """Approach: the camera still measures the corner."""
        self.pose, self.last, self.speed = pose, stamp, speed
        go, self.best = self.geo.start_now(pose, self.place)
        self.clear = self.best
        if go:
            # The wheels need time to reach full lock; the car rolls on meanwhile.
            self.pose = self.geo.last(self.geo.straight(pose, self.cfg["steer_lag_m"]))
            self._to("forward", stamp, 1, self.cfg["turn_steer"])
            self._note(stamp, "turn", clearance_m=round(self.best, 3))
        return go

    def _roll(self, stamp, psi):
        """Advance the pose along the current arc to a newly measured heading."""
        dt, self.last = stamp-self.last, stamp
        if self.mode == "forward" and self.steer == 0.:
            x, y, _ = Geometry.straight(Pose(self.pose.x, self.pose.y, psi), self.speed*dt, 2)
            self.pose = Pose(float(x[-1]), float(y[-1]), psi)
            return
        radius = self.cfg["turn_radius_m"]
        if self.mode in ("reverse", "settle"):
            radius = self.cfg["reverse_radius_m"]
        path = Geometry.arc(self.pose, radius, psi, self.mode in ("forward", "brake"))
        self.pose = Geometry.last(path)

    def drive(self, stamp, psi):
        """psi: measured heading in this frame, radians, positive to the turn."""
        cfg = self.cfg
        if self.mode in ("done", "failed", "wait"):
            return
        self._roll(stamp, psi)
        waited = stamp-self.since
        if self.mode == "forward":
            if psi >= math.radians(cfg["turn_end_deg"]):
                self._to("done", stamp, 1, 0.)
                return
            self.clear = self.geo.fits(self.pose, self.place)
            self.steer = cfg["turn_steer"]
            if self.clear < cfg["min_clearance_m"]+.01:
                # Cutting the inside corner: roll straight on first, then turn.
                ahead = max(self.geo.fits(self.pose, self.place, d) for d in (.03, .07))
                if ahead > self.clear+.004:
                    self.clear, self.steer = ahead, 0.
                    if ahead >= -cfg["paint_tolerance_m"]:
                        return
            if self.clear >= cfg["min_clearance_m"] or not cfg["reverse_enabled"]:
                return
            room = self.geo.room(self.pose, self.place, cfg["min_clearance_m"])
            if room > cfg["brake_m"]:
                return
            if self.reverses >= cfg["reverse_limit"]:
                if self.clear < -cfg["paint_tolerance_m"]:
                    self.fail(stamp, "reverse_limit")
                return
            gain, value = self.geo.best_reverse(self.pose, self.place)
            if value < self.clear+.01:
                if self.clear < -cfg["paint_tolerance_m"]:
                    self.fail(stamp, "turn_no_room")
                return
            self._to("brake", stamp, 0, cfg["turn_steer"])
            self._note(stamp, "brake", forward_clearance_m=round(self.clear, 3),
                       reverse_clearance_m=round(value, 3))
        elif self.mode == "brake":
            # Neutral first: the ESC needs it, and the wheels turn over at rest.
            if waited >= .5*cfg["neutral_s"]:
                self.steer = -cfg["turn_steer"]
            if waited < cfg["neutral_s"]:
                return
            gain, value = self.geo.best_reverse(self.pose, self.place)
            if gain <= 0. or value < -cfg["paint_tolerance_m"]:
                self.fail(stamp, "reverse_no_room")
                return
            self.reverses += 1
            self.goal, self.started_psi = psi+gain, psi
            self.clear = value
            self._to("reverse", stamp, -1, -cfg["turn_steer"])
            self._note(stamp, "reverse", steer=-cfg["turn_steer"], clearance_m=round(value, 3),
                       distance_m=round(gain*cfg["reverse_radius_m"], 3),
                       goal_deg=round(math.degrees(self.goal), 1))
        elif self.mode == "reverse":
            coast = cfg["reverse_coast_m"]/cfg["reverse_radius_m"]
            if psi < self.started_psi-math.radians(8.):
                self.fail(stamp, "reverse_wrong_way")
            elif psi >= self.goal-coast:
                self._to("settle", stamp, 0, -cfg["turn_steer"])
            elif waited >= cfg["reverse_max_s"]:
                if psi-self.started_psi < math.radians(4.):
                    self.fail(stamp, "reverse_no_motion")
                else:
                    self._to("settle", stamp, 0, -cfg["turn_steer"])
        elif self.mode == "settle":
            if waited >= .6*cfg["neutral_s"]:
                self.steer = cfg["turn_steer"]
            if waited < cfg["neutral_s"]:
                return
            self.clear = self.geo.fits(self.pose, self.place)
            self._to("forward", stamp, 1, cfg["turn_steer"])
            self._note(stamp, "forward", clearance_m=round(self.clear, 3))
