"""V11 road centre. Reads the two white borders and the yellow dashes.

A straight line on the floor projects to x = a + b*y. For a level camera at
height h its lateral offset at the camera is h*b whatever the camera pitch,
and two parallel lines meet on the horizon. The horizon is therefore measured
on the run itself: the mount moved between recorded runs (about 85 px).
"""
from collections import deque, namedtuple
import math

import cv2
import numpy as np


Border = namedtuple("Border", "a b support")        # x = a + b*y at 640x360.
Center = namedtuple("Center", "x z source width")   # Metres from the camera.


def paint(frame):
    small = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA).astype(np.int16)
    b, g, r = cv2.split(small)
    white = (np.minimum(np.minimum(b, g), r) > 152) & (abs(b-r) < 55)
    yellow = (r > 133) & (g > 100) & (r-b > 58) & (g-b > 34)
    return white, yellow


# Points of different stripes alternate, so evenly spaced samples can join two
# stripes in every pair. Fixed random pairs keep the result repeatable.
_PAIRS = np.random.RandomState(5).random_sample((700, 2))


def _fit(points, side):
    """Most supported line through border points, deterministic."""
    if len(points) < 9:
        return None
    pts = np.array(points, dtype=np.float64)
    ys, xs = pts[:, 0], pts[:, 1]
    order = np.argsort(ys, kind="stable")
    ys, xs = ys[order], xs[order]
    n = len(ys)
    ii, jj = (_PAIRS*(n*.6, n)).astype(int).T
    good = ys[jj]-ys[ii] >= 14
    ii, jj = ii[good], jj[good]
    if not len(ii):
        return None
    slope = (xs[jj]-xs[ii])/(ys[jj]-ys[ii])
    # Lateral offset of 3 cm to 65 cm on the proper side.
    keep = (side*slope > .25) & (side*slope < 6.5)
    ii, slope = ii[keep], slope[keep]
    if not len(ii):
        return None
    start = xs[ii]-slope*ys[ii]
    error = abs(xs[None]-start[:, None]-slope[:, None]*ys[None])
    close = error < 2.0+.35*abs(slope[:, None])
    support = close.sum(axis=1)
    if support.max() < 9:
        return None
    # Several stripes can qualify. Prefer the one nearest to the car.
    choices = np.flatnonzero(support >= max(9, .62*support.max()))
    k = choices[np.argmin(abs(slope[choices]))]
    inside = close[k]
    if np.ptp(ys[inside]) < 17 or len(np.unique(ys[inside])) < 8:
        return None
    b, a = np.polyfit(ys[inside], xs[inside], 1)
    if side*b <= 0:
        return None
    # Half resolution to full resolution: x' = 2x, y' = 2y.
    return Border(2.*a, float(b), int(inside.sum()))


def read_borders(white, horizon=None):
    """Inner edges of the nearest white stripe on each side."""
    top = 56 if horizon is None else int(max(36, min(140, horizon/2.+9)))
    region = white[top:176:2]
    padded = np.zeros((region.shape[0], region.shape[1]+2), np.int8)
    padded[:, 1:-1] = region
    change = np.diff(padded, axis=1)
    rows, starts = np.nonzero(change == 1)
    _, ends = np.nonzero(change == -1)
    if not len(rows):
        return None, None
    width = ends-starts
    y = top+2*rows
    if horizon is None:
        fits = (width >= 3) & (width <= 62)
    else:
        # A 5 cm stripe is half as wide as its row is below the horizon.
        expected = .25*(2*y-horizon)
        clipped = (starts == 0) | (ends == 320)
        fits = ((width >= np.maximum(2, .35*expected)) | clipped & (width >= 2)) & (
            width <= 2.6*expected+2)
    # A crosswalk row contains several bars. Its bar edges point to the
    # vanishing point just like a border, so ignore the whole row.
    crowded = np.bincount(rows[fits & (width >= 4)], minlength=region.shape[0]) >= 4
    fits &= ~crowded[rows]
    left = [(v, e) for v, e in zip(y[fits & (ends < 318)], ends[fits & (ends < 318)])]
    right = [(v, s) for v, s in zip(y[fits & (starts > 1)], starts[fits & (starts > 1)])]
    return _fit(left, -1), _fit(right, 1)


def vanishing_row(left, right):
    if left is None or right is None or right.b-left.b < 1.6:
        return None
    row = (left.a-right.a)/(right.b-left.b)
    return row if 40 <= row <= 235 else None


class RoadCenter:
    """Continuous centre target with a bounded blend into lane steering."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.rows = deque(maxlen=21)
        self.last = None
        self.center = None
        self.steering = 0.
        self.weight = 0.
        self.source = "none"
        self.seen = None
        self.jumps = 0
        self.width = None
        self.width_seen = None
        self.left = self.right = None

    @property
    def horizon(self):
        return float(np.median(self.rows)) if len(self.rows) >= 3 else None

    def hint(self, row):
        """A horizon measured independently from crosswalk spacing."""
        if row is not None and 40 <= row <= 235:
            self.rows.append(row)

    def ground(self, x, y, horizon):
        scale = self.cfg["camera_height_m"]/max(8., y-horizon)
        return (x-320.)*scale, self.cfg["camera_focal_px"]*scale

    def _line(self, border, horizon):
        """Offset at the camera and lateral change per metre ahead."""
        return (border.b*self.cfg["camera_height_m"],
                (border.a+border.b*horizon-320.)/self.cfg["camera_focal_px"])

    def _yellow(self, yellow, horizon, look):
        top = int(max(36, min(150, horizon/2.+12)))
        points = []
        for c in cv2.findContours(yellow[top:176].astype(np.uint8), cv2.RETR_EXTERNAL,
                                  cv2.CHAIN_APPROX_SIMPLE)[-2]:
            x, y, w, h = cv2.boundingRect(c)
            if w < 3 or h < 2 or cv2.contourArea(c) < 5 or x <= 0 or x+w >= 320:
                continue
            px, pz = self.ground(2*x+w, 2*(top+y)+h, horizon)
            # Dash size on the floor: 3 by 9 cm in any orientation.
            if not .018 < w*2.*pz/self.cfg["camera_focal_px"] < .17 or not .18 < pz < 1.35:
                continue
            # Our own dashes run ahead. Those of a road crossing at a T lie
            # sideways and must not pull the car across the junction.
            far = self.ground(320, 2*(top+y), horizon)[1]
            near = self.ground(320, 2*(top+y+h), horizon)[1]
            across = w*2.*pz/self.cfg["camera_focal_px"]
            if abs(px) < .75 and across < 1.1*(far-near):
                points.append((pz, px))
        if not points:
            return None
        points.sort()
        # Follow the chain of dashes away from the car, 27 cm apart. A dash
        # of the crossing road must not bend the target.
        chain = [points[0]]
        for z, x in points[1:]:
            dz, dx = z-chain[-1][0], x-chain[-1][1]
            if dz > .10 and math.hypot(dz, dx) < .48 and abs(dx) < 1.1*dz:
                chain.append((z, x))
        zs, xs = zip(*chain)
        if zs[0] > look+.35:
            return None
        z = min(max(look, zs[0]), zs[-1])
        return Center(float(np.interp(z, zs, xs)), z, "yellow", .60)

    def _measure(self, white, yellow, stamp):
        cfg, look = self.cfg, self.cfg["center_lookahead_m"]
        left, right = read_borders(white, self.horizon)
        row = vanishing_row(left, right)
        if row is not None and (self.horizon is None or abs(row-self.horizon) < 40):
            self.rows.append(row)
        self.left, self.right = left, right
        horizon = self.horizon
        if horizon is None:
            return None, "no_horizon"
        dashes = self._yellow(yellow, horizon, look)
        sides = []
        for border in (left, right):
            sides.append(self._line(border, horizon) if border is not None else None)
        both = None
        if left is not None and right is not None:
            (lx, ls), (rx, rs) = sides
            heading = .5*(ls+rs)
            width = (rx-lx)/math.hypot(1., heading)
            if abs(rs-ls) < .30 and (.32 <= width <= .43 or .50 <= width <= .72):
                # 0.43-0.50 m fits neither road and is left undecided.
                self.width, self.width_seen = (.40 if width <= .43 else .60), stamp
                both = Center(.5*(lx+rx)+look*heading, look, "two_borders", width)
        for side, line in zip((-1, 1), sides):
            # A centre line never lies closer than 18 cm to either border.
            if dashes is not None and line is not None and (
                    -side*(dashes.x-line[0]-dashes.z*line[1]) < .18):
                dashes = None
        if dashes is not None:
            self.width, self.width_seen = .60, stamp
            return dashes, "yellow"
        if both is not None:
            return both, "two_borders"
        if self.width_seen is None or stamp-self.width_seen > cfg["width_memory_s"]:
            # One border and unknown width: leave the lane network alone.
            return None, "one_border" if left or right else "no_paint"
        half = .5*self.width
        single = None
        for side, border, line in ((-1, left, sides[0]), (1, right, sides[1])):
            if border is None or border.support < 14 or abs(line[1]) > .9:
                continue
            x = line[0]+look*line[1]-side*half*math.hypot(1., line[1])
            if single is None or border.support > single[1]:
                single = (Center(x, look, "left_border" if side < 0 else "right_border",
                                 self.width), border.support)
        if single is not None:
            return single[0], single[0].source
        return None, "no_paint"

    def _pursuit(self, center):
        cfg = self.cfg
        z = center.z+cfg["camera_ahead_of_rear_axle_m"]
        curvature = 2.*center.x/(center.x**2+z**2)
        degrees = math.degrees(math.atan(cfg["wheelbase_m"]*curvature))
        limit = cfg["center_max_steer"]
        return max(-limit, min(limit, degrees*cfg["steer_per_degree"]))

    def update(self, frame, stamp, allowed=True):
        cfg = self.cfg
        dt = 0. if self.last is None else stamp-self.last
        fresh = 0 < dt <= .30
        self.last = stamp
        if not fresh:
            self.weight, self.seen, self.jumps = 0., None, 0
            dt = 0.
        center, source = self._measure(*(paint(frame)+(stamp,)))
        self.center = center
        if not allowed:
            self.weight, self.seen, self.source = 0., None, "sign_control"
            return
        if center is not None:
            wanted = self._pursuit(center)
            if self.seen is None:
                self.steering, self.jumps = wanted, 0
            elif abs(wanted-self.steering) > cfg["center_jump"]:
                # A sudden new target needs repeated agreement.
                self.jumps += 1
                if self.jumps < cfg["center_jump_frames"]:
                    center, source = None, "jump_check"
                else:
                    # Start the blend again from lane steering.
                    self.steering, self.weight, self.jumps = wanted, 0., 0
            else:
                self.jumps = 0
                self.steering += (wanted-self.steering)*(1.-math.exp(-dt/cfg["center_smooth_s"]))
        step = dt/cfg["center_blend_s"]
        if center is not None:
            self.seen = stamp
            self.weight = min(1., self.weight+step)
            self.source = source
        elif self.seen is not None and stamp-self.seen <= cfg["center_memory_s"]:
            self.source = "memory" if source != "jump_check" else source
        else:
            self.weight = max(0., self.weight-step)
            self.source = source
            if self.weight == 0.:
                self.seen = None
