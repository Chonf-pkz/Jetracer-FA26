"""V13 corner track: an opening is also known by its opposite tip.

V12 already saw that tip in every failed run of 2026-12-24 but refused it when
it was farther than 0.62 m, and measured no heading from it.
"""
import math

import numpy as np

from .jet5_corner_v12 import STEP, X0, Z1, Corner, CornerTrack, TopView, _norms, find_corners


def tip_heading(paint, tip):
    """Heading against the island tape beyond an opposite tip, radians."""
    rows, middles, x = [], [], tip.x
    first, last = int((Z1-tip.z-.05)/STEP), max(0, int((Z1-tip.z-.38)/STEP))
    for r in range(first, last, -1):
        lo = max(0, int((x-.05-X0)/STEP))
        cols = np.flatnonzero(paint[r, lo:int((x+.10-X0)/STEP)])
        if 2 <= len(cols) <= 6 and cols[-1]-cols[0] == len(cols)-1:
            rows.append(r)
            middles.append(X0+(lo+cols.mean()+.5)*STEP)
            x += .2*(middles[-1]-.025-x)
    if len(rows) < 9:
        return None
    z = Z1-(np.array(rows)+.5)*STEP
    slope, base = np.polyfit(z, middles, 1)
    if np.abs(np.array(middles)-base-slope*z).max() > .02 or abs(slope) > .35:
        return None
    return -math.atan(slope)


class _View(TopView):
    last = None

    def white(self, frame, horizon, side):
        self.last = TopView.white(self, frame, horizon, side)
        return self.last


class CornerTrackV13(CornerTrack):
    backing = False                    # The search is reversing: z grows.

    def __init__(self, cfg):
        CornerTrack.__init__(self, cfg)
        self.view = _View(cfg)

    def reset(self, side=0):
        CornerTrack.reset(self, side)
        self.by_far = False
        self.known_heading = None

    def _near_of(self, tip, heading):
        """Inside corner which belongs to an opposite tip, in the car frame."""
        psi, gap = heading or 0., self.cfg["opening_m"]
        return tip.x+gap*math.sin(psi), tip.z-gap*math.cos(psi)

    def _tips(self):
        paint, seen = self.view.last
        norm = self.view.norms.setdefault(self.side, (_norms(seen, False), _norms(seen, True)))[1]
        return paint, [p for p in find_corners(paint, seen, True, .90, norm)
                       if .34 <= p.z <= self.cfg["far_tip_max_m"]]

    def _start_from_tip(self, frame, stamp, horizon, high, sign):
        """True while an opposite tip is being confirmed or has been taken."""
        # Right after a turn the horizon estimate reads some 8 rows too low.
        middle, span = self.cfg["horizon_default"], self.cfg["tip_horizon_span"]
        horizon = max(middle-span, min(middle+span, horizon))
        self.view.white(frame, horizon, self.side)
        paint, tips = self._tips()
        for tip in sorted(tips, key=lambda p: p.z):
            heading = tip_heading(paint, tip)
            if heading is None:
                continue
            x, z = self._near_of(tip, heading)
            # Outer road: the sign stands beside its opening. Inner road: it
            # stands behind the junction, on the far island.
            outer = x*math.cos(heading)+z*math.sin(heading) > self.cfg["inner_road_max_side_m"]
            low = max(-self.cfg["far_tip_behind_m"],
                      sign-self.cfg["sign_beside_m" if outer else "sign_beyond_m"])
            if not low <= z <= high or not .05 < x < .55:
                continue
            if z < 0. and self._next_corner(paint, high):
                continue               # Its opening is behind, the next is in view.
            self.from_far += 1
            if self.from_far >= self.cfg["far_tip_hits"]:
                self._start(Corner(x, z, tip.score), stamp, horizon)
                self.locked, self.source, self.by_far = True, "far_tip", True
                self.heading = self.known_heading = heading
            return True
        # One unread picture does not hand the search to a farther corner.
        self.from_far = max(0, self.from_far-1)
        return self.from_far > 0

    def _next_corner(self, paint, high):
        seen = self.view.last[1]
        return any(.30 <= p.z <= high for p in find_corners(
            paint, seen, False, .90, self.view.norms[self.side][0]))

    def update(self, frame, stamp, horizon, wanted=None):
        due = horizon is not None and (self.looked is None or stamp-self.looked >= .085)
        if self.z is None and due and wanted is not None and len(wanted) == 3:
            if self._start_from_tip(frame, stamp, horizon, wanted[1], wanted[2]):
                self.last = self.looked = stamp
                return
        CornerTrack.update(self, frame, stamp, horizon, wanted and wanted[:2])
        if self.z is None or not due:
            return
        if self.backing and not self.locked and self.hits >= self.cfg["corner_lock_hits"]:
            self.locked = True         # V12 only accepts a corner that approaches.
        if self.source == "near":
            self.by_far = False
        elif self.by_far and self.source == "far_tip":
            paint, tips = self._tips()
            tips = [p for p in tips if abs(p.z-self.offset-self.z) < .14]
            if tips:
                tip = min(tips, key=lambda p: abs(p.z-self.offset-self.z))
                heading = tip_heading(paint, tip)
                if heading is not None:
                    self.heading = heading
                    self.x += .4*(self._near_of(tip, heading)[0]-self.x)
        if self.heading is not None:
            self.known_heading = self.heading
