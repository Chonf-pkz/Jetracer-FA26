"""V12 inside corner of a side road, measured on the floor.

The image is flattened to a top view with the lens distortion removed. There
an island corner is a right angle of 5 cm white tape: a stripe along the road
which ends in a stripe going sideways. Working in metres lets the tracker ask
the physical question "is this the same corner, one step closer?" and keep
counting distance after the corner has left the picture.

Lens values: fitted on 11 frames of the V11 runs of 2026-12-24 against the
7x3 m drawing (camera_only/sim/assets/sa-ban-7x3m.svg). They hold for this camera only.
"""
from collections import deque, namedtuple
import math

import cv2
import numpy as np


# side=+1 right, -1 left. x: distance beside the camera, z: ahead of it.
Corner = namedtuple("Corner", "x z score")

STEP = .0125                          # Metres per pixel of the top view.
X0, X1, Z0, Z1 = -.20, .60, .20, 1.45


class TopView:
    """Fixed lookup from the floor to the picture, renewed with the pitch."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.row = None
        self.maps, self.norms = {}, {}

    def pitch(self, horizon):
        cfg = self.cfg
        return math.atan((cfg["lens_center_y"]-horizon-cfg["lens_horizon_bias"])/cfg["lens_focal"])

    def pixel(self, x, z, horizon):
        """Floor point to 640x360 pixel."""
        cfg, a = self.cfg, self.pitch(horizon)
        h, f = cfg["lens_height_m"], cfg["lens_focal"]
        x, z = np.asarray(x, np.float64), np.asarray(z, np.float64)
        depth = z*math.cos(a)+h*math.sin(a)
        u, v = x/depth, (h*math.cos(a)-z*math.sin(a))/depth
        bend = 1.+cfg["lens_k1"]*np.minimum(1.3, u*u+v*v)
        return 320.+f*u*bend, cfg["lens_center_y"]+f*v*bend

    def white(self, frame, horizon, side):
        """Top view of white paint, mirrored so the wanted side is on the right."""
        row = int(round(horizon))
        if row != self.row:
            self.row, self.maps, self.norms = row, {}, {}
        if side not in self.maps:
            xs = np.arange(X0, X1, STEP)+STEP/2.
            zs = np.arange(Z1, Z0, -STEP)-STEP/2.
            u, v = self.pixel(*(tuple(np.meshgrid(side*xs, zs))+(row,)))
            self.maps[side] = (((u-.5)/2.).astype(np.float32), ((v-.5)/2.).astype(np.float32),
                               (u >= 2) & (u < 638) & (v < 357))
        mx, my, seen = self.maps[side]
        small = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA)
        flat = cv2.remap(small, mx, my, cv2.INTER_LINEAR).astype(np.int16)
        b, g, r = cv2.split(flat)
        paint = (np.minimum(np.minimum(b, g), r) > 150) & (abs(b-r) < 58)
        return paint & seen, seen


def _template(angle, far):
    """+1 white expected, -1 road expected, 0 anything. Corner in the middle."""
    n = 13
    grid = (np.arange(-n, n+1))*STEP
    x, z = np.meshgrid(grid, -grid)      # Row 0 is the farthest.
    c, s = math.cos(angle), math.sin(angle)
    x, z = c*x-s*z, s*x+c*z
    if far:
        z = -z
    out = np.zeros(x.shape, np.float32)
    # The island lies at x > 0, z < 0. Its tape is .05 wide.
    tape = (x > .008) & (z < -.008) & ((x < .042) | (z > -.042))
    road = (x < -.012) | (z > .012)
    out[tape & (x < .15) & (z > -.15)] = 1.
    out[road & (x < .15) & (x > -.10) & (z > -.15) & (z < .10)] = -1.
    return out


_ANGLES = tuple(math.radians(a) for a in (-9., 0., 9.))
_TEMPLATES = {far: [_template(a, far) for a in _ANGLES] for far in (False, True)}


def _pad(image):
    return cv2.copyMakeBorder(image.astype(np.float32), 13, 13, 13, 13, cv2.BORDER_CONSTANT, value=0)


def _norms(seen, far):
    """Visible weight of every template position; fixed for one camera pitch."""
    valid, out = _pad(seen), []
    for t in _TEMPLATES[far]:
        on, off = (t > 0).astype(np.float32), (t < 0).astype(np.float32)
        n_on = np.maximum(1., cv2.matchTemplate(valid, on, cv2.TM_CCORR))
        n_off = np.maximum(1., cv2.matchTemplate(valid, off, cv2.TM_CCORR))
        # Enough of both arms and of the road must be inside the picture.
        hidden = (n_on < .55*on.sum()) | (n_off < .55*off.sum())
        out.append((on, off, n_on, n_off, hidden))
    return out


def find_corners(paint, seen, far=False, minimum=.78, norms=None):
    """Right-angled island tips, nearest first."""
    white, best = _pad(paint), None
    for on, off, n_on, n_off, hidden in norms or _norms(seen, far):
        score = (cv2.matchTemplate(white, on, cv2.TM_CCORR)/n_on
                 - 1.3*cv2.matchTemplate(white, off, cv2.TM_CCORR)/n_off)
        score[hidden] = -1.
        best = score if best is None else np.maximum(best, score)
    top = cv2.dilate(best, np.ones((9, 9), np.uint8))
    rows, cols = np.nonzero((best >= top) & (best >= minimum))
    found = []
    for r, c in zip(rows, cols):
        x, z = X0+(c+.5)*STEP, Z1-(r+.5)*STEP
        if .06 <= x <= .52:
            found.append(Corner(float(x), float(z), float(best[r, c])))
    return sorted(found, key=lambda p: p.z)


def tape_heading(paint, corner):
    """Heading of the car against the tape leading to a near corner, radians.

    Positive when the car already points towards the side of the turn.
    """
    rows, middles = [], []
    x = corner.x
    for r in range(int((Z1-corner.z+.05)/STEP), int(min(paint.shape[0], (Z1-corner.z+.40)/STEP))):
        lo = max(0, int((x-.05-X0)/STEP))
        cols = np.flatnonzero(paint[r, lo:int((x+.10-X0)/STEP)])
        # Only rows with one tape width: hatching and the sign base are wider.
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


class CornerTrack:
    """One corner, followed by continuity and then by distance driven."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.view = TopView(cfg)
        self.reset()

    def reset(self, side=0):
        self.side = side
        self.x = self.z = self.last = self.seen = None
        self.trace = deque(maxlen=80)
        self.hits = 0
        self.locked = False
        self.source = "none"
        self.speed = self.cfg["speed_mps"]
        self.nearer = None
        self.nearer_hits = 0
        self.blind = 0.
        self.near_seen = self.looked = None
        self.heading = None
        self.row = None
        self.far_hits = self.alone = 0
        self.from_far = 0
        self.offset = self.cfg["opening_m"]

    def _learn_speed(self):
        points = [p for p in self.trace if p[0] >= self.last-3.]
        if len(points) < 6 or points[-1][0]-points[0][0] < 1.2:
            return
        t, z = np.array(points).T
        slope = -np.polyfit(t, z, 1)[0]
        low, high = self.cfg["speed_min_mps"], self.cfg["speed_max_mps"]
        if low <= slope <= high:
            self.speed += .25*(slope-self.speed)

    def update(self, frame, stamp, horizon, wanted=None):
        """wanted: (nearest, farthest) distance where a new corner may start."""
        dt = 0. if self.last is None else stamp-self.last
        self.last = stamp
        if self.z is not None:
            # Between looks, and after the corner left the picture, count distance.
            step = self.speed*dt
            self.z -= step
            self.blind += step
        if horizon is None or self.looked is not None and stamp-self.looked < .085:
            return
        self.looked = stamp
        if self.locked and self.row is not None:
            # Border lines get short beside a corner and the horizon estimate jumps.
            horizon = max(self.row-3., min(self.row+3., horizon))
        paint, seen = self.view.white(frame, horizon, self.side)
        if self.side not in self.view.norms:
            self.view.norms[self.side] = _norms(seen, False), _norms(seen, True)
        near_norm, far_norm = self.view.norms[self.side]
        low = self.cfg["corner_score"]
        near = find_corners(paint, seen, False, low, near_norm)
        far = find_corners(paint, seen, True, low, far_norm)
        self.heading = None
        if self.z is None:
            low, high = wanted or (.15, 1.25)
            fits = [p for p in near if low <= p.z <= high]
            if fits:
                self._start(fits[0], stamp, horizon)
                return
            # Started beside the opening: only its opposite tip is in view.
            fits = [p for p in far if .30 <= p.z < .62 and p.score > .9
                    and p.z-self.offset >= low-.30]
            self.from_far = self.from_far+1 if fits else 0
            if self.from_far >= 2*self.cfg["corner_lock_hits"]:
                self._start(Corner(fits[0].x, fits[0].z-self.offset, fits[0].score), stamp, horizon)
                self.locked, self.source = True, "far_tip"
            return
        gate = min(.12, .05+.5*self.blind)
        match = [p for p in near if abs(p.z-self.z) < gate and abs(p.x-self.x) < .09]
        beyond = [p for p in far if abs(p.z-self.offset-self.z) < .10 and abs(p.x-self.x) < .12]
        self.source = "memory"
        if match:
            p = min(match, key=lambda q: abs(q.z-self.z)+abs(q.x-self.x))
            self.z += .5*(p.z-self.z)
            self.x += .4*(p.x-self.x)
            self.trace.append((stamp, p.z))
            self.seen = self.near_seen = stamp
            self.blind = 0.
            self.hits += 1
            self.source = "near"
            self.heading = tape_heading(paint, p)
            self._learn_speed()
            if .30 < p.z < .85:
                if any(.28 < q.z-p.z < .68 and abs(q.x-p.x) < .12 for q in far):
                    self.far_hits += 1
                else:
                    self.alone += 1
                if beyond:
                    # The measured opening also absorbs the remaining lens error.
                    width = min(beyond, key=lambda q: abs(q.z-self.offset-self.z)).z-p.z
                    self.offset += .15*(max(.32, min(.48, width))-self.offset)
        elif beyond and self.locked:
            # The opposite tip of the same opening stays visible longer.
            p = min(beyond, key=lambda q: abs(q.z-self.offset-self.z))
            # Lens error shrinks as that tip comes close: return to the true width.
            real = self.cfg["opening_m"]
            width = real+(self.offset-real)*max(0., min(1., (p.z-.45)/.35))
            self.z += .25*(p.z-width-self.z)
            self.seen = stamp
            self.blind *= .5
            self.source = "far_tip"
        if not self.locked:
            travelled = self.trace[0][1]-self.trace[-1][1]
            if self.hits >= self.cfg["corner_lock_hits"] and travelled > -.02:
                self.locked = True
            elif stamp-self.seen > .5:
                side, speed = self.side, self.speed
                self.reset(side)
                self.last, self.speed = stamp, speed
                return
        self._prefer_nearer(near, stamp, wanted, horizon)

    def _start(self, corner, stamp, horizon):
        self.x, self.z, self.row = corner.x, corner.z, horizon
        self.seen = self.near_seen = stamp
        self.trace.clear()
        self.trace.append((stamp, corner.z))
        self.hits, self.locked, self.source, self.blind = 1, False, "near", 0.
        self.nearer, self.nearer_hits = None, 0

    def _prefer_nearer(self, near, stamp, wanted, horizon):
        """Never jump to a farther corner. A nearer one must repeat itself."""
        low = wanted[0] if wanted else .15
        closer = [p for p in near if low <= p.z < self.z-.15]
        if not closer or self.locked and self.z < .45:
            self.nearer_hits = 0
            return
        p = closer[0]
        same = self.nearer is not None and abs(p.z-self.nearer.z) < .06 and abs(p.x-self.nearer.x) < .06
        self.nearer_hits = self.nearer_hits+1 if same else 1
        self.nearer = p
        if self.nearer_hits >= self.cfg["corner_lock_hits"]:
            self._start(p, stamp, horizon)
            self.hits = self.cfg["corner_lock_hits"]
            self.locked = True

    @property
    def tee(self):
        """No opposite tip where one belongs: the road ends in a crossing road."""
        return self.alone >= 6 and self.far_hits < .25*self.alone

    @property
    def lost(self):
        return (self.locked and self.last is not None and (self.blind > self.cfg["corner_memory_m"]
                                 or self.last-self.seen > self.cfg["corner_memory_s"]))
