"""V12 sign guide: one confirmed order, one locked corner, one planned turn.

V10 still reads the arrow panels and decides when an order is confirmed. From
then on V12 follows the inside corner in metres and TurnDriver decides when to
steer and when to reverse. When V12 has no corner, V10 behaves as before.
"""
from collections import namedtuple
import math

import cv2
import numpy as np

from .jet5_corner_v12 import CornerTrack
from .jet5_lane_v11 import PausedSignGuide
from .jet5_signs import (BAN, LEFT, RIGHT, STRAIGHT, VisualTurn, _border_across_exit,
                         _post_ahead)
from .jet5_turn_v12 import Place, Pose, TurnDriver


Ban = namedtuple("Ban", "x y w h")
# Turn reasons of V10 which a locked V12 corner makes void.
V10_TURN_REASONS = ("corner_unverified", "corner_lost", "corner_blocked", "corner_tight",
                    "junction_unverified", "perimeter_unverified", "turn_unverified")


def _bar(crop):
    """One white bar across the middle of red paint, also when tilted."""
    patch = cv2.resize(crop, (24, 24), interpolation=cv2.INTER_AREA).astype(np.int16)
    b, g, r = cv2.split(patch)
    color = r-g
    ink = (color < .55*np.percentile(color, 70)) & (g > 95)
    return (ink[8:16, 5:19].any(axis=0).mean() > .85 and ink[8:16, 5:19].mean() > .13
            and ink[3:7, 8:16].mean() < .12 and ink[17:21, 8:16].mean() < .12)


def read_ban(frame):
    """Nearest no-entry disk: red, round, one white bar. A lamp has no bar."""
    small = cv2.resize(frame[24:240], (320, 108), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(small.astype(np.int16))
    red = ((r-g > 37) & (r-b > 34) & (r > 100)).astype(np.uint8)
    if red.sum() < 60:
        return None
    best = None
    # V10 closes gaps of 5 rows. The bar of a near sign is thicker than that
    # and used to cut the disk in two halves.
    for tall in (5, 13):
        closed = cv2.morphologyEx(cv2.copyMakeBorder(red, 14, 14, 0, 0, cv2.BORDER_CONSTANT, value=0),
                                  cv2.MORPH_CLOSE, np.ones((tall, 5), np.uint8))[14:-14]
        for c in cv2.findContours(closed.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
            x, y, w, h = cv2.boundingRect(c)
            if (not 12 <= h <= 70 or not .60*h <= w <= 1.25*h or x < 2 or x+w >= 319
                    or y < 1 or y+h >= 107 or not .64 <= cv2.contourArea(c)/(w*h) <= .89):
                continue
            if (best is None or 2*h > best.h) and _bar(frame[2*(y+12):2*(y+12+h), 2*x:2*(x+w)]):
                best = Ban(2*x+w, 2*(y+12)+h, 2*w, 2*h)
    return best


class SignGuideV12(PausedSignGuide):
    def __init__(self, cfg, center):
        PausedSignGuide.__init__(self)
        self.v12 = cfg
        self.center = center
        self.track = CornerTrack(cfg)
        self.other = None              # Left corner while a no-entry sign waits.
        self.order = self.order_from = ""
        self.order_h = 0
        self.order_seen = None
        self.sign_z = None             # Estimated distance to the sign, metres.
        self.ban = None
        self.ban_hits = 0
        self.ban_seen = None
        self.driver = None
        self.eye = None
        self.psi0 = 0.
        self.psi_seen = 0.
        self.now = None

    # ---- state read by the assist, overlay and log --------------------------
    @property
    def side(self):
        return {LEFT: -1, RIGHT: 1}.get(self.order, 0)

    @property
    def wide_offset(self):
        """Signed shift of the road-centre target, away from the turn."""
        if not self.v12["wide_enabled"] or not self.side or not self.track.locked or self.driver:
            return 0.
        wide = self.center.width is not None and self.center.width > .5
        return -self.side*self.v12["wide_outer_m" if wide else "wide_inner_m"]

    @property
    def gear(self):
        return self.driver.gear if self.driver is not None else 1

    @property
    def direction(self):
        if self.driver is not None or self.order_from == BAN:
            return self.order
        return PausedSignGuide.direction.fget(self)

    @property
    def yaw(self):
        if self.driver is not None and self.driver.pose is not None:
            return self.side*math.degrees(self.driver.pose.psi)
        return PausedSignGuide.yaw.fget(self)

    @property
    def visible_corner(self):
        track = self.track
        if track.locked and track.z is not None and track.z > .22 and track.row is not None:
            u, v = track.view.pixel(self.side*track.x, track.z, track.row)
            if 0 <= u < 640 and 0 <= v < 360:
                return int(round(float(u))), int(round(float(v)))
        return None if self.order else PausedSignGuide.visible_corner.fget(self)

    def report(self):
        track, driver = self.track, self.driver
        pose = driver.pose if driver is not None else None
        return {
            "v12_order": self.order, "v12_order_from": self.order_from,
            "v12_mode": driver.mode if driver is not None else ("locked" if track.locked else ""),
            "corner_source": track.source if self.order else "",
            "corner_z_m": track.z, "corner_side_m": track.x, "corner_speed_mps": track.speed,
            "pose_x_m": pose.x if pose else None, "pose_y_m": pose.y if pose else None,
            "turn_psi_deg": math.degrees(pose.psi) if pose else None,
            "turn_clearance_m": driver.clear if driver is not None else None,
            "reverse_count": driver.reverses if driver is not None else 0,
            "ban_px": self.ban.h if self.ban is not None else "",
            "v12_event": self.event,
        }

    @property
    def event(self):
        """One line of the last decision of this turn, for the log."""
        if self.driver is None or not self.driver.events:
            return ""
        return " ".join("{}={}".format(k, v) for k, v in sorted(self.driver.events[-1].items()))

    # ---- orders -------------------------------------------------------------
    def _clear_order(self):
        self.order = self.order_from = ""
        self.order_h, self.order_seen, self.sign_z = 0, None, None
        self.track.reset()
        self.other = None

    def _give_order(self, name, source, stamp, h):
        if name != self.order:
            speed = self.track.speed
            if self.other is not None and name == LEFT:
                self.track = self.other
            else:
                self.track.reset(1 if name == RIGHT else -1)
                self.track.speed = speed
            self.other = None
            self.order, self.order_h = name, 0
        self.order_from, self.order_seen = source, stamp
        self.order_h = max(self.order_h, h)

    def _read_arrow(self, stamp):
        p = self.panel
        if p is None or self.hits < 3 or self.seen != stamp or self.stage == "exit":
            return
        if p.name == STRAIGHT:
            # Straight past this junction: an older order is void.
            if self.order and self.order_from != BAN and p.h >= .9*self.order_h:
                self._clear_order()
            return
        if p.name != self.order and self.order and self.order_from != BAN:
            # A smaller, more distant arrow cannot replace the nearer one.
            if p.h < .95*self.order_h and stamp-self.order_seen < 1.5:
                return
        self._give_order(p.name, "arrow", stamp, p.h)
        self.sign_z = self.v12["sign_px_m"]/p.h

    def _read_no_entry(self, frame, stamp):
        cfg = self.v12
        ban = read_ban(frame)
        # A confirmed sign on the left island moves out through the left edge.
        edge = 30 if self.order_from == BAN else 140
        self.ban = ban if ban is not None and ban.h >= 28 and ban.x >= edge else None
        if self.ban is not None:
            self.ban_hits += 1
            self.ban_seen = stamp
        elif self.ban_seen is None or stamp-self.ban_seen > .4:
            self.ban_hits = 0
        if self.order_from == "arrow" and self.order:
            return                      # An arrow states the way more exactly.
        if (self.panel is not None and self.panel.name == STRAIGHT and self.hits >= 3
                and self.ban is not None and self.panel.h >= .9*self.ban.h):
            return                      # The disk belongs to a side road.
        if self.ban is not None and self.ban_hits >= cfg["no_entry_frames"]:
            if self.order_from != BAN:
                # Straight on is forbidden. The way out is the right opening,
                # or the left one when only that exists.
                self._give_order(RIGHT, BAN, stamp, self.ban.h)
                self.other = CornerTrack(cfg)
                self.other.reset(-1)
            self.order_seen, self.order_h = stamp, max(self.order_h, self.ban.h)
            self.sign_z = cfg["sign_px_m"]/self.ban.h
        if self.order_from == BAN and self.other is not None and self.other.locked and (
                not self.track.locked and self.other.z < .50):
            self._give_order(LEFT, BAN, stamp, self.order_h)

    def _guard_no_entry(self, stamp):
        """Never pass a no-entry sign without a turn that has begun."""
        if self.order_from != BAN or self.track.locked:
            return
        ban = self.ban
        beside = self.ban_seen is not None and stamp-self.ban_seen > .5 and self.order_h >= 44
        if beside or ban is not None and (ban.h >= self.v12["no_entry_stop_px"]
                                          or abs(ban.x-320)+ban.w/2. >= 305 and ban.h >= 44):
            self.reason = "no_entry_no_turn"

    # ---- corner and turn ------------------------------------------------------
    def _range(self):
        """Where the corner of this sign can be, from the size of the sign."""
        if self.sign_z is None:
            return .15, 1.0
        if self.order_from == BAN:
            return max(.10, self.sign_z-.80), min(1.35, self.sign_z+.05)
        return max(.10, self.sign_z-.75), min(1.35, self.sign_z+.42)

    def _place(self):
        wide = self.center.width is not None and self.center.width > .5
        if not wide and self.track.tee:
            return Place(.40, .60, True)
        return Place(.60 if wide else .40, self.v12["opening_m"], False)

    def _psi(self, frame, stamp):
        """Heading against the road: tape while visible, picture motion after."""
        if self.eye is None:
            self.eye = VisualTurn(frame, stamp)
            self.psi0 = self.track.heading or 0.
        else:
            self.eye.update(frame, stamp)
        moved = math.radians(self.v12["yaw_scale"]*self.eye.degrees)*self.side
        if self.driver is None and self.track.heading is not None:
            self.psi0 += .2*(self.track.heading-moved-self.psi0)
        self.psi_seen = self.psi0+moved
        return self.psi_seen

    def _pose(self, psi):
        """Rear axle in the turn frame of jet5_turn_v12."""
        s, c = math.sin(psi), math.cos(psi)
        x, z = self.track.x, self.track.z+self.v12["camera_ahead_of_rear_axle_m"]
        return Pose(-(x*c+z*s), -(-x*s+z*c), psi)

    def _follow_corner(self, frame, stamp):
        track, horizon = self.track, self.center.horizon
        if horizon is None or not 130. <= horizon <= 200.:
            horizon = self.v12["horizon_default"]
        track.update(frame, stamp, horizon, self._range())
        if self.other is not None and not track.locked:
            self.other.update(frame, stamp, horizon, self._range())

    def _plan(self, frame, stamp):
        """Close to a locked corner: hold the heading and wait for the turn."""
        track = self.track
        self.stage, self.entry, self.risk = "align", "v12_"+self.order_from, .60
        if self.posts >= 3:
            self.reason = "sign_post_ahead"
            return
        if track.lost:
            # Losing sight alone never stops the car, this limit does.
            self.reason = "corner_memory_expired"
            return
        psi = self._psi(frame, stamp)
        waiting = TurnDriver(self.v12, self._place()) if self.driver is None else self.driver
        if waiting.wait(stamp, self._pose(psi), track.speed):
            self.driver = waiting
            self.stage = "turn"
            self.started = self.progress_time = stamp
            self.frontier = psi
            self.request = self.side*waiting.steer
            return
        # Straighten against the road without following the network into
        # the opening: psi should reach zero within about 25 cm.
        steer = -math.degrees(psi)*.026
        self.request = self.side*max(-.25, min(.25, steer))

    def _drive_turn(self, frame, stamp):
        driver = self.driver
        psi = self._psi(frame, stamp)
        self.stage, self.risk = "turn", .50
        moving = driver.mode in ("forward", "reverse")
        if psi > self.frontier+math.radians(3.) or not moving or driver.steer == 0.:
            self.frontier, self.progress_time = max(self.frontier, psi), stamp
        if (moving and stamp-self.eye.tracked > .7 or stamp-self.progress_time > 2.2
                or stamp-self.started > 24.):
            self.reason = "turn_unverified"
            return
        before = driver.mode
        driver.drive(stamp, psi)
        if driver.mode != before:
            self.progress_time = stamp
        if driver.mode == "failed":
            self.reason = driver.reason
            return
        if driver.mode == "done":
            self.border_across = _border_across_exit(frame)
            if self.border_across:
                # Heading target reached but a border still lies across.
                driver.mode, driver.steer = "forward", .70
                if psi >= math.radians(98.):
                    self.reason = "turn_exit_blocked"
                    return
            else:
                self._finish(stamp)
                return
        self.request = self.side*driver.steer

    def _finish(self, stamp):
        self._reset_track()
        self._clear_order()
        self.driver = self.eye = None
        self.ban_hits, self.ban = 0, None
        self.stage, self.started = "exit", stamp
        self.settle_until = stamp+1.
        self.request = 0.

    def observe(self, frame, stamp, perimeter=None, right_lane=False):
        clock = stamp-self.paused
        gap = self.now is not None and not 0 < clock-self.now <= .30
        self.now = clock
        if self.reason:
            self.request, self.risk = None, 0.
            return
        busy = self.driver is not None or self.eye is not None
        if gap:
            if busy:
                self.request, self.reason = None, "turn_frame_gap"
                return
            self._clear_order()
        if frame.shape[:2] != (360, 640):
            PausedSignGuide.observe(self, frame, stamp, perimeter, right_lane)
            return
        if busy:
            # One turn at a time. No new sign is read until it is complete.
            self.request, self.risk, self.last = None, 0., clock
            if self.driver is not None:
                self._drive_turn(frame, clock)
                return
            self.posts = self.posts+1 if _post_ahead(frame) else 0
            self._follow_corner(frame, clock)
            self._plan(frame, clock)
            return
        if self.track.locked:
            self.bans = 0              # The planned turn leaves before the sign.
        PausedSignGuide.observe(self, frame, stamp, perimeter, right_lane)
        if self.stage in ("turn", "exit") and not self.track.locked:
            return
        if self.track.locked and self.reason in V10_TURN_REASONS:
            self.reason = ""
        if self.reason:
            return
        self._read_arrow(clock)
        if self.v12["no_entry_enabled"]:
            self._read_no_entry(frame, clock)
        if not self.order:
            return
        self._follow_corner(frame, clock)
        self._guard_no_entry(clock)
        track = self.track
        if track.lost and self.order_from == BAN:
            self.reason = "no_entry_no_turn"
            return
        if track.lost or not track.locked and clock-self.order_seen > 3.:
            self._clear_order()
            return
        if not track.locked:
            return
        # V10 must not start its own, earlier turn for the same corner.
        self.stage, self.near, self.far_row, self.request = "approach", 0, 0, None
        self.shoulder_hits, self.wait_disk_until = 0, None
        if track.z <= self.v12["plan_from_m"]:
            self._plan(frame, clock)

    def adjust(self, desired, tau):
        if self.request is not None:
            return self.request, min(.065, tau)
        if self.order and self.track.locked:
            # Room to move to the outside; the road centre leads.
            return max(-.30, min(.30, desired)), tau
        return PausedSignGuide.adjust(self, desired, tau)
