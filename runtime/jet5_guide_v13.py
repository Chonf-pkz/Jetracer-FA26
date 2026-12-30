"""V13 guide = V12 + one rule: a turn sign means that there is an opening.

When V12 would stop, or drive past, because it does not find that opening, the
car looks for it: it reverses along the way it came, or creeps on with the
camera turned to the side of the sign, and then turns exactly as V12 does.
"""
import math

import cv2
import numpy as np

from .jet5_corner_v13 import CornerTrackV13
from .jet5_guide_v12 import BAN, SignGuideV12, V10_TURN_REASONS
from .jet5_signs import STRAIGHT
from .jet5_turn_v12 import Place


# V12 stops which only say that the opening was not found or not judged well.
RECOVER = set(V10_TURN_REASONS) | {
    "turn_no_room", "reverse_limit", "corner_memory_expired", "no_entry_no_turn"}


def more_points(frame_gray):
    """Weak points of a bare wall. The V12 threshold left 4 of them, or none."""
    return cv2.goodFeaturesToTrack(frame_gray, 48, .004, 7, blockSize=5)


class Look:
    """neutral -> back -> settle -> (found) or peek -> neutral -> back ..."""
    def __init__(self, cfg, why, stamp, back, steer):
        self.cfg, self.why = cfg, why
        self.back = back               # Distance this car may reverse, metres.
        self.back_steer = steer        # Signed, positive = right.
        self.moved = 0.
        self.found = self.failed = False
        self._to("neutral" if back >= .08 else "peek", stamp)

    def _to(self, mode, stamp):
        self.mode, self.since = mode, stamp
        self.moved = 0. if mode in ("back", "peek") else self.moved

    @property
    def gear(self):
        return {"back": -1, "peek": 1}.get(self.mode, 0)


class SignGuideV13(SignGuideV12):
    def __init__(self, cfg, center):
        SignGuideV12.__init__(self, cfg, center)
        self.track = CornerTrackV13(cfg)
        self.look = None
        self.looks = 0                 # Reverse nudges spent on this order.
        self.odo = 0.                  # Metres driven and not yet reversed.
        self.sign_odo = 0.
        self.near_sign_odo = None
        self.last_clock = None
        self.found_by = ""
        self.look_why = ""
        self.peek_steer = 0.
        self.unseen = self.reckoned = 0.
        self.psi_stamp = None

    # ---- state for assist, notebook and log -----------------------------------
    @property
    def gear(self):
        return self.look.gear if self.look is not None else SignGuideV12.gear.fget(self)

    @property
    def direction(self):
        return self.order if self.look is not None else SignGuideV12.direction.fget(self)

    def report(self):
        out = SignGuideV12.report(self)
        look = self.look
        if look is not None:
            out["v12_mode"] = "look_"+look.mode
        out.update(look_mode=look.mode if look is not None else "", look_why=self.look_why,
                   look_count=self.looks, look_moved_m=look.moved if look is not None else None,
                   sign_z_m=self._sign_now(), found_by=self.found_by)
        return out

    # ---- orders -----------------------------------------------------------------
    def _clear_order(self):
        SignGuideV12._clear_order(self)
        self.look, self.looks, self.near_sign_odo = None, 0, None
        self.look_why = self.found_by = ""

    def _give_order(self, name, source, stamp, h):
        fresh = name != self.order
        SignGuideV12._give_order(self, name, source, stamp, h)
        self.sign_odo = self.odo
        if fresh:
            self.looks, self.near_sign_odo = 0, None
            self.look_why = self.found_by = ""

    def _sign_now(self):
        return None if self.sign_z is None else self.sign_z-(self.odo-self.sign_odo)

    def _range(self):
        low, high = SignGuideV12._range(self)
        sign = self._sign_now()
        if sign is None:
            return low, high
        if self.look is not None:
            # Never take a farther opening while searching for this one.
            low, high = .10, max(.45, min(1., sign+.15))
        return low, high, sign

    def _place(self):
        place = SignGuideV12._place(self)
        # An inner road is .40 wide: no car on it has a border this far away.
        # V12 forgot the outer road without a horizon and turned .25 m early.
        psi = self.psi_seen
        side = self.track.x*math.cos(psi)+self.track.z*math.sin(psi)
        if place.road < .5 and not place.tee and side > self.v12["inner_road_max_side_m"]:
            return Place(.60, self.v12["opening_m"], False)
        return place

    def _psi(self, frame, stamp):
        track, first = self.track, self.eye is None
        if first and track.heading is None and track.known_heading is not None and (
                track.by_far or self.looks):
            track.heading = track.known_heading
        tracked = None if first else self.eye.tracked
        before = None if first else (self.eye.last, self.eye.image)
        psi = SignGuideV12._psi(self, frame, stamp)
        if not first and self.eye.tracked == tracked and self.eye.last != before[0]:
            moved = self._weak_motion(before[1], self.eye.image)
            if moved is not None:
                self.eye.degrees += moved
                self.eye.tracked = stamp
                psi = self.psi_seen = self.psi0+math.radians(
                    self.v12["yaw_scale"]*self.eye.degrees)*self.side
        dt = 0. if first or self.psi_stamp is None else max(0., min(.2, stamp-self.psi_stamp))
        self.psi_stamp = stamp
        if first:
            self.unseen = self.reckoned = 0.
        elif self.eye.tracked != tracked:
            self.unseen = 0.
        else:
            self.unseen += dt
        driver, cfg = self.driver, self.v12
        if (driver is not None and driver.mode == "forward" and driver.steer > 0.
                and self.unseen > cfg["yaw_wait_s"] and self.reckoned < cfg["yaw_reckon_s"]):
            # A bare wall gives no points. The car still turns: count its arc.
            self.reckoned += dt
            self.eye.degrees += self.side*math.degrees(
                cfg["yaw_reckon_gain"]*cfg["speed_mps"]/cfg["turn_radius_m"])*dt
            self.eye.tracked = stamp
            self.unseen = cfg["yaw_wait_s"]+1e-6
            psi = self.psi_seen = self.psi0+math.radians(
                cfg["yaw_scale"]*self.eye.degrees)*self.side
        return psi

    @staticmethod
    def _weak_motion(previous, current):
        """The V10 yaw step on weaker points, with the same agreement test."""
        points = more_points(previous)
        if points is None or len(points) < 6:
            return None
        new, ok, error = cv2.calcOpticalFlowPyrLK(previous, current, points, None,
                                                  winSize=(15, 15), maxLevel=2)
        good = (ok[:, 0] > 0) & (error[:, 0] < 18)
        a, b = points[good, 0, 0], new[good, 0, 0]
        if len(a) < 5:
            return None
        angles = np.degrees(np.arctan((a-120.)/148.)-np.arctan((b-120.)/148.))
        step = float(np.median(angles))
        near = np.count_nonzero(abs(angles-step) < 1.)
        return step if abs(step) <= 14. and near >= max(4, .5*len(a)) else None

    def _finish(self, stamp):
        SignGuideV12._finish(self, stamp)
        self.looks = 0

    # ---- search -------------------------------------------------------------------
    def _begin_look(self, why, stamp):
        cfg, driver = self.v12, self.driver
        back = min(cfg["look_back_m"], self.odo)
        # The same lock leads back along the way the car came.
        steer = self.peek_steer
        self.peek_steer = 0.
        self.looks += 1
        if driver is not None and driver.pose is not None and driver.pose.psi > math.radians(8.):
            steer = self.side*cfg["turn_steer"]
        heading = self.track.known_heading
        speed = cfg["speed_mps"]
        self._reset_track()
        self.driver = self.eye = None
        self.track.reset(self.side)
        self.track.speed, self.track.known_heading = speed, heading
        self.reason, self.look_why = "", why
        self.look = Look(cfg, why, stamp, back, steer)
        self.stage, self.entry = "search", "v13_look"

    def _may_look(self):
        return (self.v12["search_enabled"] and self.side != 0
                and self.looks < self.v12["look_limit"])

    def _look(self, frame, stamp, dt):
        cfg, look, track = self.v12, self.look, self.track
        self.stage, self.risk, self.last = "search", 0., stamp
        self.order_seen = stamp
        waited = stamp-look.since
        track.backing = look.mode == "back" or look.mode == "settle"
        track.speed = {"back": -cfg["look_back_speed_mps"], "peek": cfg["speed_mps"]}.get(look.mode, 0.)
        if look.mode == "back":
            step = cfg["look_back_speed_mps"]*dt if waited > .10 else 0.
            look.moved += step
            self.odo -= step
        elif look.mode == "peek":
            look.moved += cfg["speed_mps"]*dt
            self.odo += cfg["speed_mps"]*dt
        horizon = self.center.horizon
        if horizon is None or not 130. <= horizon <= 200.:
            horizon = cfg["horizon_default"]
        track.update(frame, stamp, horizon, self._range())
        seen = track.locked and track.z is not None
        self.request = 0.
        if look.mode == "neutral":
            self.request = look.back_steer if waited > .4 else 0.
            if waited >= cfg["neutral_s"]:
                look._to("back", stamp)
        elif look.mode == "back":
            self.request = look.back_steer
            enough = seen and track.z >= cfg["look_enough_z_m"]
            if enough or look.moved+cfg["reverse_coast_m"] >= look.back or waited >= cfg["look_back_s"]:
                self.odo = max(0., self.odo-cfg["reverse_coast_m"])
                look._to("settle", stamp)
        elif look.mode == "settle":
            if waited >= cfg["neutral_s"]:
                if seen:
                    self._found(stamp)
                else:
                    self._go_on(stamp) or look._to("peek", stamp)
        elif look.mode == "peek":
            # First look towards the side of the sign, later straight on.
            self.peek_steer = self.side*cfg["look_steer"] if self.looks < 2 else 0.
            self.request = self.peek_steer
            if seen:
                self._found(stamp)
            elif look.moved >= cfg["look_peek_m"] or (
                    self.order_from == BAN and (self._sign_now() or 0.) < .30):
                if self.looks < cfg["look_limit"]:
                    self._begin_look(look.why, stamp)
                else:
                    self.reason, self.request = "opening_not_found", None

    def _keep_order(self, clock):
        """A sign ahead stays valid until the car has reached it."""
        sign = self._sign_now()
        if not self.order or sign is None:
            return None
        if not self.track.locked and self.driver is None:
            self.order_seen = clock
        return self.order, self.order_from, self.order_h, sign, self.looks

    def _go_on(self, stamp):
        """The sign is still far ahead: the opening may simply come later."""
        sign = self._sign_now()
        if sign is None or sign <= self._sign_limit() or self.look.why not in ("opening_unseen", "corner_lost"):
            return False
        self._end_look()
        return True

    def _end_look(self):
        self.look = self.near_sign_odo = None
        self.track.backing = False
        self.track.speed = self.v12["speed_mps"]
        self.stage, self.request = "lane", None

    def _sign_limit(self):
        """No corner so near to the sign: the opening was missed.

        Every further look happens nearer to the sign, never twice in a place.
        """
        cfg, width = self.v12, self.center.width
        first = cfg["look_sign_outer_m" if width is not None and width > .5 else "look_sign_m"]
        return max(.05, first-cfg["look_step_m"]*self.looks)

    def _found(self, stamp):
        self.found_by = "look_"+self.look.mode+"_"+self.track.source
        self._end_look()
        self.peek_steer = 0.
        self.track.trace.clear()
        self.track.trace.append((stamp, self.track.z))

    def observe(self, frame, stamp, perimeter=None, right_lane=False):
        clock = stamp-self.paused
        dt = 0. if self.last_clock is None else clock-self.last_clock
        self.last_clock = clock
        if self.look is not None and not self.reason:
            self.now = clock
            if not 0. < dt <= .30 or frame.shape[:2] != (360, 640):
                self.request, self.reason = None, "turn_frame_gap"
                return
            self._look(frame, clock, dt)
            return
        if 0. < dt <= .30 and self.gear > 0:
            self.odo = min(3., self.odo+self.v12["speed_mps"]*dt)
        elif 0. < dt <= .30 and self.gear < 0:
            self.odo = max(0., self.odo-self.v12["look_back_speed_mps"]*dt)
        kept = self._keep_order(clock) if self.v12["search_enabled"] and 0. < dt <= .30 else None
        SignGuideV12.observe(self, frame, stamp, perimeter, right_lane)
        if kept and not self.order and not self.reason and self.stage not in ("turn", "exit") and not (
                self.panel is not None and self.panel.name == STRAIGHT):
            # V12 forgets the sign here and drives past its opening.
            self._give_order(kept[0], kept[1], clock, kept[2])
            self.sign_z, self.looks = kept[3], kept[4]
            self.reason = "corner_lost"
        if self.reason:
            if self.reason in RECOVER | {"turn_unverified"} and self.order and self._may_look():
                self._begin_look(self.reason, clock)
            elif self.reason == "corner_lost":
                self.request, self.reason = None, "opening_not_found"
            return
        if not self.order or self.track.locked or self.driver is not None or self.stage == "exit":
            self.near_sign_odo = None
            return
        sign = self._sign_now()
        if sign is None or sign > self._sign_limit() or self.stage == "turn":
            return
        if self.near_sign_odo is None:
            self.near_sign_odo = self.odo
        elif self.odo-self.near_sign_odo >= self.v12["look_after_m"]:
            if self._may_look():
                self._begin_look("opening_unseen", clock)
            else:
                self.request, self.reason = None, "opening_not_found"

    def adjust(self, desired, tau):
        if self.look is not None:
            return self.request or 0., min(.065, tau)
        return SignGuideV12.adjust(self, desired, tau)
