"""V13.2 guide = V13.1 without five faults found on the contest course of 2026-12-26.

1. No entry: V10 stopped as soon as the disk stood ahead, before a corner could
   be locked, and the right side was tried although it is the mat's red edge.
2. A sign directly behind a turn has left the picture when the turn is over.
   It is read during the turn and used afterwards.
3. An arrow belongs to the opening beside it, not to an earlier junction.
4. A red border far ahead after a turn is the next bend, not a blocked exit.
5. A short arm ends in a crossing road and its sign stands beside the car, never
   in the picture after a turn. The car backs up once until it can read it.
Each has its switch in jet5_v13_2.json. All off = V13.1.
"""
import math

import cv2
import numpy as np

from . import jet5_signs as v10
from .jet5_corner_v12 import X0, STEP
from .jet5_guide_v12 import BAN
from .jet5_guide_v13 import Look
from .jet5_guide_v13_1 import LeftTrack, SignGuideV13_1
from .jet5_signs import LEFT, RIGHT, STRAIGHT, _border_across_exit


def red_edge(view, frame, horizon, side):
    """The mat's own edge runs along this side: white tape, red outside it.

    Looked up on the floor from .30 to .85 m ahead. An opening would leave a gap
    of .40 m, an island is hatched and the border across a T is farther away.
    """
    view.white(frame, horizon, side)               # Fills the lookup tables.
    mx, my, seen = view.maps[side]
    small = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA)
    flat = cv2.remap(small, mx, my, cv2.INTER_LINEAR).astype(np.int16)
    b, g, r = cv2.split(flat)
    red = (r-g > 37) & (r-b > 34) & (r > 100) & seen
    white = (np.minimum(np.minimum(b, g), r) > 150) & (abs(b-r) < 58) & seen
    top, bottom = int((1.45-.85)/STEP), int((1.45-.30)/STEP)
    red, white = red[top:bottom], white[top:bottom]
    first = np.where(red.any(axis=1), np.argmax(red, axis=1), 0)
    good = 0
    for row in range(len(first)):
        c = first[row]
        # Two pixels of red paint at least, tape directly before it, on this side.
        if c > (0.-X0)/STEP and red[row, c:c+3].sum() >= 2 and white[row, max(0, c-7):c].sum() >= 2:
            good += 1
    return good >= .60*len(first)


def border_distance(frame, view, horizon):
    """Metres from the camera to the red paint straight ahead, or None."""
    small = cv2.resize(frame, (160, 90), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(small[:, 66:94].astype(np.int16))
    red = ((r-g > 29) & (r-b > 22) & (r > 96)).sum(axis=1) >= 14
    rows = np.flatnonzero(red[:88])
    if not len(rows):
        return None
    zs = np.arange(.10, 2.5, .01)
    _, v = view.pixel(0.*zs, zs, horizon)
    near = np.flatnonzero(v <= 4.*rows[-1]+4.)
    return float(zs[near[0]]) if len(near) else None


class SignGuideV13_2(SignGuideV13_1):
    def __init__(self, cfg, center):
        SignGuideV13_1.__init__(self, cfg, center)
        self.right_closed = 0
        self.deferred = 0
        self.coming = None             # (name, hits, x, y): sign seen during a turn.
        self.next_used = 0
        self.from_turn = False         # This order was read during the last turn.
        self.border_m = None
        self.turned_odo = None         # Odometer at the end of the last turn.
        self.blind_arm = 0
        self.sign_from, self.sign_seen = None, []

    def report(self):
        return dict(SignGuideV13_1.report(self), right_closed=self.right_closed,
                    next_sign=self.coming[0] if self.coming else "", next_used=self.next_used)

    def _clear_order(self):
        SignGuideV13_1._clear_order(self)
        self.right_closed = 0
        self.from_turn = False

    # ---- 1. no entry ------------------------------------------------------------
    def _read_no_entry(self, frame, stamp):
        SignGuideV13_1._read_no_entry(self, frame, stamp)
        self._check_right_side(frame, stamp)

    def _check_right_side(self, frame, stamp, decide=True):
        cfg = self.v12
        if (not cfg["ban_side_enabled"] or self.order_from != BAN or self.order != RIGHT
                or self.track.locked or self.other is None):
            self.right_closed = 0
            return
        horizon = self.center.horizon
        if horizon is None or not 130. <= horizon <= 200.:
            horizon = cfg["horizon_default"]
        closed = red_edge(self.track.view, frame, horizon, 1)
        self.right_closed = self.right_closed+1 if closed else max(0, self.right_closed-1)
        if decide and self.right_closed >= cfg["ban_side_hits"]:
            left = self.other
            self._give_order(LEFT, BAN, stamp, self.order_h)
            if isinstance(left, LeftTrack):
                left.second = False    # Now the only track: V13 rules.

    def _defer_stop(self):
        """V12 stops on its own at no_entry_stop_px when no turn has begun."""
        ban = self.ban
        if self.order_from == BAN:
            self.deferred = 0
            if ban is None or ban.h < self.v12["no_entry_stop_px"]:
                self.bans = 0
        elif not self.order and self.bans and self.deferred < self.v12["ban_defer_frames"] and not (
                self.panel is not None and self.panel.name == STRAIGHT):
            self.deferred += 1         # Not confirmed yet: a few pictures only.
            self.bans = 0
        elif not self.bans:
            self.deferred = 0

    # ---- 2. the sign behind a turn -------------------------------------------------
    def _look_ahead_in_turn(self, frame):
        """Place each readable arrow on the floor of this turn."""
        pose = self.driver.pose
        if pose is None or pose.psi < math.radians(8.) or self.driver.mode == "failed":
            return
        cfg, best = self.v12, None
        s, c = math.sin(pose.psi), math.cos(pose.psi)
        for p in v10.read_panels(frame):
            if p.name == BAN or p.h < 34:
                continue
            ahead = cfg["sign_px_m"]/p.h
            right = self.side*ahead*(p.x-320.)/cfg["lens_focal"]*1.06
            along = cfg["camera_ahead_of_rear_axle_m"]+ahead
            x, y = pose.x+along*s+right*c, pose.y+along*c-right*s
            # Beside the road the car turns into, on its right-hand island tip.
            beside = -.20 < y < .06 if self.side > 0 else .34 < y < .62
            if .22 < x < 1.0 and beside and (best is None or x < best[1]):
                best = p.name, x, y
        if best is None:
            return
        old = self.coming
        if old is None or old[0] != best[0] or math.hypot(old[2]-best[1], old[3]-best[2]) > .22:
            self.coming = best[0], 1, best[1], best[2]
        else:
            self.coming = best[0], old[1]+1, .5*(old[2]+best[1]), .5*(old[3]+best[2])

    def _finish(self, stamp):
        pose, side, coming = self.driver.pose, self.side, self.coming
        SignGuideV13_1._finish(self, stamp)
        self.coming = None
        self.turned_odo, self.blind_arm = self.odo, 0
        if coming is None or coming[1] < self.v12["next_sign_hits"] or pose is None or coming[0] == STRAIGHT:
            return
        ahead = coming[2]-pose.x-self.v12["camera_ahead_of_rear_axle_m"]
        if ahead < -.05:
            return
        self.next_used += 1
        self._give_order(coming[0], "arrow", stamp, 40)
        self.sign_z = max(.05, ahead)
        self.from_turn = True

    def _read_arrow(self, stamp):
        p, sign = self.panel, self._sign_now()
        if (self.from_turn and p is not None and sign is not None and self.order
                and self.v12["sign_px_m"]/p.h > max(0., sign)+.25):
            return                     # A sign farther on. The near one comes first.
        SignGuideV13_1._read_arrow(self, stamp)

    # ---- 3. which opening ------------------------------------------------------------
    def _range(self):
        out = SignGuideV13_1._range(self)
        sign = self._sign_now()
        if (not self.v12["sign_near_corner_enabled"] or sign is None or self.order_from == BAN
                or self.look is not None):
            return out
        low = sign-self.v12["sign_past_corner_m"]
        return (max(out[0], low),)+tuple(out[1:])

    # ---- 4. the bend behind a turn ------------------------------------------------------
    def _drive_turn(self, frame, stamp):
        if self.v12["next_sign_enabled"]:
            self._look_ahead_in_turn(frame)
        SignGuideV13_1._drive_turn(self, frame, stamp)
        cfg = self.v12
        if (cfg["far_border_enabled"] and self.driver is not None and self.border_across
                and self.reason in ("", "turn_exit_blocked")
                and self.psi_seen >= math.radians(cfg["turn_end_deg"])):
            self.border_m = border_distance(frame, self.track.view, self.center.horizon or cfg["horizon_default"])
            # The bend begins .4 m ahead of a car which has just left the turn.
            if self.border_m is not None and self.border_m > cfg["far_border_m"]:
                self.reason = ""
                self._finish(stamp)

    def _rebase(self):
        """V13 stops its odometer at 3 m; from then on no sign came nearer."""
        if self.odo > 2.:
            self.odo -= 1.
            self.sign_odo -= 1.
            for name in ("near_sign_odo", "turned_odo"):
                if getattr(self, name) is not None:
                    setattr(self, name, getattr(self, name)-1.)

    def observe(self, frame, stamp, perimeter=None, right_lane=False):
        if self.v12["ban_side_enabled"] and self.driver is None and self.look is None:
            self._defer_stop()
        self._rebase()
        SignGuideV13_1.observe(self, frame, stamp, perimeter, right_lane)
        if self.driver is None and self.stage != "turn":
            self.coming = None
        if self.v12["back_to_sign_enabled"]:
            self._check_blind_arm(frame, stamp-self.paused)

    # ---- 5. a sign beside the car -----------------------------------------------------
    def _check_blind_arm(self, frame, clock):
        if (self.turned_odo is None or self.reason or self.look is not None or self.driver is not None
                or self.stage == "exit"):
            return
        if self.order or self.panel is not None or self.odo-self.turned_odo > .30:
            self.turned_odo = None     # A sign is known, or this arm is long.
            return
        cfg = self.v12
        far = border_distance(frame, self.track.view, self.center.horizon or cfg["horizon_default"])
        across = far is not None and .50 < far < cfg["arm_end_m"] and _border_across_exit(frame)
        self.blind_arm = self.blind_arm+1 if across else 0
        if self.blind_arm >= 3:
            self.turned_odo = None
            self.look_why, self.sign_from, self.sign_seen = "sign_beside", None, []
            self.look = Look(cfg, "sign_beside", clock, min(cfg["back_to_sign_m"], self.odo), 0.)
            self.stage, self.entry = "search", "v13_2_sign"

    def _look(self, frame, stamp, dt):
        look, cfg = self.look, self.v12
        if look.why != "sign_beside":
            SignGuideV13_1._look(self, frame, stamp, dt)
            if self.look is look and look.mode in ("settle", "peek") and not self.reason and self.order == RIGHT:
                # Standing still it only counts: the full rest comes before driving on.
                self._check_right_side(frame, stamp, look.mode == "peek")
                if self.order == LEFT:     # The right side is closed: look to the left.
                    self._end_look()
            return
        self.stage, self.risk, self.last, self.request = "search", 0., stamp, 0.
        waited = stamp-look.since
        if look.mode == "neutral":
            if waited >= cfg["neutral_s"]:
                look._to("back", stamp)
        elif look.mode == "back":
            step = cfg["look_back_speed_mps"]*dt if waited > .10 else 0.
            look.moved += step
            self.odo = max(0., self.odo-step)
            if self._read_beside(frame) and self.sign_from is None:
                self.sign_from = look.moved
            clear = self.sign_from is not None and look.moved-self.sign_from >= .10
            if clear or look.moved+cfg["reverse_coast_m"] >= look.back or waited >= cfg["back_to_sign_s"]:
                self.sign_seen = []
                look._to("settle", stamp)
        elif look.mode == "settle":
            # The car stands. Read here, moving on would lose the sign again.
            p = self._read_beside(frame)
            if p is not None:
                self.sign_seen.append(p)
            if waited >= cfg["neutral_s"]:
                names = [p.name for p in self.sign_seen]
                self._end_look()
                if len(names) >= 4 and len(set(names)) == 1 and names[0] != STRAIGHT:
                    size = float(np.median([p.h for p in self.sign_seen]))
                    self._give_order(names[0], "arrow", stamp, int(size))
                    self.sign_z = cfg["sign_px_m"]/size
                    self.from_turn = True
        else:
            self._end_look()

    @staticmethod
    def _read_beside(frame):
        found = [p for p in v10.read_panels(frame) if p.name != BAN and p.x >= 300 and p.h >= 34]
        return max(found, key=lambda p: p.h) if found else None
