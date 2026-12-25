"""Lane and corner feedback for the 640x360 JetRacer 5 mount."""
from collections import namedtuple

import cv2
import numpy as np


LaneCue = namedtuple('LaneCue', ('risk', 'source'))
NONE = LaneCue(0., 'none')
JET5_LANE_SHA256 = 'e7846e333cd547bbbdf0455a66c8c86f5551916cdc163477dc6c27c91afc11c7'
ASSIST_VERSION = 10
DEPARTURES = ('red_zone', 'hatched_zone', 'opposite_lane')
PREVIEW = ('red_curve', 'island_left', 'island_right', 'island_front')


def _hatching(b, g, r):
    # Thin blue-green paint must stand out from the local colour cast. A
    # uniform blue reflection, white crosswalk or dark shadow is insufficient.
    chroma = b - r
    contrast = chroma - cv2.blur(chroma, (11, 7))
    return ((b > 100) & (b < 235) & (g > r + 4) &
            (chroma > 17) & (contrast > 7))


def _on_island(hatch, white):
    # Several strokes on both sides of the projected path, extending right
    # up to the car. An island only visible beyond a junction does not count.
    near = hatch[15:, 48:112]
    if (near.sum() < 53 or near[:, 20:44].sum() < 12
            or white[-10:, 52:108].sum() > 40):
        return False
    return (near[:, :20].sum() >= 10 and near[:, 44:].sum() >= 10
            and np.count_nonzero(near[-7:].any(axis=1)) >= 5
            and hatch[:15, 48:112].sum() >= 28)


def _red_shoulder(white, red):
    # Follow a white-to-red transition down the image. A horizontal band
    # at the far end of a T junction does not identify a side of the road.
    if red[14:, 90:].sum() < 120:
        return NONE
    transition = white[:, :-6] & red[:, 4:-2] & red[:, 6:]
    x = np.argmax(transition, axis=1)
    mid = x[10:20]
    near = x[25:]
    if (mid > 0).sum() < 6 or (near > 0).sum() < 6:
        return NONE
    a, z = np.median(mid[mid > 0]), np.median(near[near > 0])
    if 42 < a < 117 and 72 < z < 143 and -3 <= z-a <= 48:
        return LaneCue(min(1., (117.-a)/28., (143.-z)/22.), 'red_edge')
    return NONE


def _curve_ahead(white, red):
    """A red shoulder bending across the path, before it reaches the bumper."""
    edge = red[28:78] & (white[29:79] | white[30:80] | white[31:81])
    present = np.any(edge, axis=0)
    rows = 77 - np.argmax(edge[::-1], axis=0)
    bands = []
    for lo, hi in ((20, 46), (65, 95), (114, 140)):
        vals = rows[lo:hi][present[lo:hi]]
        bands.append(float(np.median(vals)) if len(vals) >= 10 else 0.)
    left, mid, right = bands
    # Reject transverse T junctions and the far wall. The shoulder must
    # recede to the left. Its right end can leave the image late in a bend.
    if (left and mid >= 39 and mid-left >= 1 and
            (right-mid >= 8 or (not right and mid >= 55 and mid-left >= 10))):
        return LaneCue(min(1., (mid-36.)/15.), 'red_curve')
    return NONE


def _island_ahead(white, hatch, left_shoulder=False):
    """Find the road-facing side of a long white stripe on either side.

    The contour winding supplies the side. Require blue-green strokes
    outside the stripe and a clearer strip inside. Crosswalk bars can
    be close to an island but are short and nearly vertical.
    """
    if not left_shoulder and np.count_nonzero(hatch[36:83]) < 8:
        return NONE
    mask = white.astype(np.uint8)
    mask[:36] = 0
    mask[83:] = 0
    density = cv2.boxFilter(hatch.astype(np.uint8), cv2.CV_16U, (38, 13),
                            normalize=False, borderType=cv2.BORDER_CONSTANT)
    risks = [0., 0.]
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
        _, _, width, height = cv2.boundingRect(contour)
        # In perspective even a short, isolated zebra bar can slope just
        # like a side stripe and have island paint on its far side.
        if height < 12 or max(width, height) < 36:
            continue
        points = cv2.approxPolyDP(contour, 1.65, True)[:, 0, :].tolist()
        if left_shoulder and width >= 52:
            # An island after an opening first appears as an L. The
            # hatching becomes visible only later than the white lip.
            for j, (x, y) in enumerate(points):
                a, b = points[j-1]
                u, v = points[(j+1) % len(points)]
                if (62 <= x <= 101 and 44 <= y <= 68 and y-b >= 9
                        and -2 <= x-a <= .60*(y-b) and u-x >= 47
                        and abs(v-y) <= .13*(u-x) and u >= 148):
                    return LaneCue(min(.85, (106.-x)/38.), 'island_front')
        for (x, y), (u, v) in zip(points, points[1:] + points[:1]):
            if abs(v-y) < 11:
                continue
            side = 1 if v > y else -1
            if side < 0:
                x, y, u, v = u, v, x, y
            slope = (u-x)*side/(v-y)
            if not .22 <= slope <= 3.8 and not (-.1 <= slope < .22 and v-y >= 24):
                continue
            # Mirror left edges, so a smaller x always means less clearance.
            start = x if side > 0 else 159-x
            if start + (v-y)*slope < 64:
                continue
            # Evaluate near row 52, limiting extrapolation past a clipped end.
            row = min(v+5, max(y-5, 52))
            gap = start + (row-y)*slope - 80.
            risk = min(1., (27. + .85*(row-52) - gap)/24.)
            if risk <= 0:
                continue
            ys = np.arange(y, v+1)
            xs = np.rint(x+(ys-y)*slope*side).astype(int)
            valid = (xs >= 20) & (xs <= 139)
            ys, xs = ys[valid], xs[valid]
            outside = density[ys, xs+19*side]
            inside = density[ys, xs-19*side]
            if ((outside >= inside+5) & (outside >= 6)).sum() >= max(5, .38*len(xs)):
                index = int(side > 0)
                risks[index] = max(risks[index], risk)
    if abs(risks[0]-risks[1]) < .06:
        return NONE
    return LaneCue(max(risks), 'island_left' if risks[0] > risks[1] else 'island_right')


def _road_above(image):
    """Check the pitch assumption behind the preview distances.

    On the older, upward-facing mount this strip contains furniture and
    the wall. Look for road paint, not brightness alone, above row 41.
    """
    b, g, r = cv2.split(image[28:46])
    red = (r > 95) & (r-g > 25) & (r-b > 24)
    yellow = (r > 134) & (g > 115) & (r-b > 72) & (g-b > 49)
    white = (np.minimum(np.minimum(b, g), r) > 152) & (abs(b-r) < 55)
    dark = (r < 139) & (g < 139) & (b < 144)
    contact = red[:12] & (white[1:13] | white[2:14] | white[3:15])
    stripe = white[7:13] & dark[4:10] & dark[10:16]
    return (np.any(contact, axis=0).sum() >= 16 or yellow[7:13, 12:148].sum() >= 6
            or (dark[7:13].mean() > .60 and stripe.sum() >= 8))


def _road_image(frame):
    if frame.shape[1]*9 != frame.shape[0]*16:
        return None
    return cv2.resize(frame, (160, 90), interpolation=cv2.INTER_AREA).astype(np.int16)


Perimeter = namedtuple("Perimeter", "shoulder_x divider_x opposite")
LeftBorder = namedtuple("LeftBorder", "x divider_x bend opposite")


def _border_fit(white, red, max_slope):
    """Fit the receding shoulder in a right-facing (possibly reflected) view."""
    edge = white[:24, 86:-7] & red[:24, 91:-2] & red[:24, 93:]
    rows = np.flatnonzero(edge.any(axis=1))
    if len(rows) < 9 or rows[0] > 6:
        return None
    xs = np.argmax(edge[rows], axis=1)+86
    # Require a receding side stripe, not a T or a sign.
    slope = (float(np.median(xs[-3:]))-np.median(xs[:3]))/(rows[-2]-rows[1])
    if not .7 <= slope <= max_slope:
        return None
    shoulder = float(np.median(xs-slope*(rows-9)))
    if np.count_nonzero(abs(xs-shoulder-slope*(rows-9)) < 4) < 8:
        return None
    return shoulder, slope


def _two_way(image):
    """Check both directions of travel. Require red, white and yellow paint."""
    b, g, r = cv2.split(image[37:83])
    red = (r > 110) & (r-g > 35) & (r-b > 33)
    right = red[:24, 90:].sum() >= 48 and red[:24, 45:85].sum() <= 15
    left = red[:24, :65].sum() >= 48 and red[12:, 60:95].sum() < 10
    if not (left or right):
        return None, None
    white = (np.minimum(np.minimum(b, g), r) > 160) & (abs(b-r) < 53)
    edge = _border_fit(white, red, 2.9) if right else None
    other = _border_fit(white[:, ::-1], red[:, ::-1], 7.5) if left and not edge else None
    if not edge and not other:
        return None, None
    shoulder = edge[0] if edge else 159.-other[0]
    yellow = (r > 133) & (g > 100) & (r-b > 64) & (g-b > 38)
    dashes, bend = [], False
    for c in cv2.findContours(yellow.astype(np.uint8), cv2.RETR_EXTERNAL,
                              cv2.CHAIN_APPROX_SIMPLE)[-2]:
        x, y, w, h = cv2.boundingRect(c)
        center = x + .5*w
        if (other and 3.6 <= other[1] and 24 <= center <= 133 and y >= 6
                and h >= 3 and w >= max(14, 2.45*h) and cv2.contourArea(c) > 28):
            bend = True
            dashes.append((y+.5*h, center))
            continue
        if ((x <= 1 and (w < 12 or h < 8)) or w < 4 or h < 3 or not .42*h < w < 3*h
                or cv2.contourArea(c) < 8 or x+w >= 151):
            continue
        if (edge and center < shoulder-16) or (other and shoulder+22 < center < 116):
            dashes.append((y+.5*h, center))
    if not dashes:
        return None, None
    # Farther down the image the same dash projects farther away from
    # the optical axis. Prefer a measurement near the reference row.
    y, x = min(dashes, key=lambda pt: abs(pt[0]-9))
    divider = x + .85*(y-9)*max(-1., min(1., (80.-x)/40.))
    if other:
        if bend or other[1] <= 3.3:
            opposite = (not bend and shoulder >= 25 and len(dashes) >= 2
                        and min(xx for yy, xx in dashes) >= 96
                        and max(dashes)[0]-min(dashes)[0] >= 12)
            return None, LeftBorder(shoulder, divider, bend, opposite)
        return None, None
    # Only flag the wrong side on a straight with two distinct dashes
    # to the right. One dash can be displaced by yaw or partly clipped.
    opposite = (shoulder >= 137 and len(dashes) >= 2
                and min(xx for yy, xx in dashes) >= 90
                and max(dashes)[0]-min(dashes)[0] >= 12)
    return Perimeter(shoulder, divider, opposite), None


def lane_cue(frame):
    """Single-image check without the continuous AUTO run's pitch history."""
    image = _road_image(frame)
    return _lane_cue(image, _road_above(image)) if image is not None else NONE


def _lane_cue(image, preview, free_lane=True):
    """Preserve near-field stops even when a more distant boundary is visible."""
    b, g, r = cv2.split(image)
    if not preview:
        return _near_cue(b[55:], g[55:], r[55:], _hatching(b[55:], g[55:], r[55:]))
    hatch = _hatching(b, g, r)
    near = _near_cue(b[55:], g[55:], r[55:], hatch[55:])
    if near.source in DEPARTURES or near.source == 'on_divider':
        return near
    white = (np.minimum(np.minimum(b, g), r) > 155) & (abs(b-r) < 55)
    red = (r > 100) & (r-g > 30) & (r-b > 27)
    if red[36:78, 65:95].any():
        curve = _curve_ahead(white, red)
        if curve.risk:
            return curve
    # Compression at a red/white edge can create a thin blue fringe.
    if red[36:83].any():
        hatch &= cv2.dilate(red.astype(np.uint8), np.ones((9, 9), np.uint8)) == 0
    left_shoulder = free_lane and red[32:57, :54].sum() >= 32 and red[43:70, 62:96].sum() < 10
    island = _island_ahead(white, hatch, left_shoulder)
    if near.source == 'red_edge' and island.source != 'island_right':
        return near
    return island if island.risk else near


def _near_cue(b, g, r, hatch):
    red = (r > 122) & (r-g > 40) & (r-b > 39)
    if red[-10:, 70:90].sum() >= 140 and red[-18:, 60:100].sum() >= 360:
        return LaneCue(1., 'red_zone')
    white = (np.minimum(np.minimum(b, g), r) > 166) & (abs(b-r) < 49)
    if _on_island(hatch, white):
        return LaneCue(1., 'hatched_zone')
    shoulder = _red_shoulder(white, red)
    if shoulder.risk:
        return shoulder
    b, g, r = b[:32], g[:32], r[:32]
    white = white[:32]
    yellow = (r > 133) & (g > 100) & (r-b > 64) & (g-b > 38)
    # Break ties towards the nearest side of a stripe, ignoring single pixels.
    marks = white[:, :-1] & white[:, 1:]
    # Keep following the same stripe when its far end crosses the optical
    # axis. At this point searching only the right half loses the edge.
    right = np.argmax(marks[:, 54:], axis=1) + 54
    left = 79 - np.argmax(marks[:, 79::-1], axis=1)
    has_right = np.any(marks[:, 54:], axis=1)
    has_left = np.any(marks[:, :80], axis=1)
    rows = np.arange(32)
    # Reject wide crosswalks, glare and ambiguous junctions.
    if np.count_nonzero(white.sum(axis=1)>35) >= 3:
        return NONE
    # A dash under the camera, with open road to the right. Never infer
    # two-way traffic from the absence of paint on a one-way section.
    if (yellow[9:, 56:91].sum() >= 22 and not yellow[:, 95:].any()
            and not white[10:, 82:126].any() and not red[10:, 82:126].any()
            and hatch[10:, 82:126].sum() < 12):
        y, x = np.nonzero(yellow[9:, 56:91])
        if np.ptp(y) >= 4 and np.ptp(x) < 21:
            return LaneCue(min(1., (float(np.median(x))+4.)/22.), 'on_divider')
    if np.count_nonzero(has_right) < 16:
        return NONE
    start = np.median(right[:10][has_right[:10]]) if has_right[:10].sum() >= 4 else None
    end = np.median(right[-10:][has_right[-10:]]) if has_right[-10:].sum() >= 4 else None
    if start is None or end is None or end < 80 or not -6 < end-start < 42:
        return NONE
    reference = start + (end-start)*(rows-4.5)/22.
    if np.count_nonzero(has_right & (abs(reference-right)<4)) < 16:
        return NONE
    # Require independent evidence of which side is drivable. In particular
    # a red shoulder remains visible even in the gaps between yellow dashes.
    if np.count_nonzero(yellow[:, 62:]) > 4:
        return NONE
    beyond = (np.arange(160)[None, :] - right[:, None])
    band = (beyond > 5) & (beyond < 31) & has_right[:, None]
    if np.count_nonzero((red[:32] & band).sum(axis=1) >= 5) >= 14:
        source = 'red_edge'
    elif np.count_nonzero(yellow[:, :62]) >= 6:
        source = 'divider'
    elif np.count_nonzero(hatch[:32] & band) >= 20:
        source = 'island_edge'
    elif start >= 84 and np.count_nonzero(has_left & (left<43) & has_right) >= 12:
        source = 'borders'
    else:
        return NONE
    # Perspective at the near and far ends of the measured band.
    offset = min(125.-end, 110.-start)
    if offset <= 0:
        return NONE
    strength = min(1., offset/17.)
    return LaneCue(strength, source)


class Jet5LaneAssist:
    """Bounded lateral feedback before the existing steering rate limiter."""
    def __init__(self, follow_signs=False):
        self.signs = None
        if follow_signs:
            from .jet5_signs import SignGuide
            self.signs = SignGuide()
        self.previous = NONE
        self.previous_stamp = None
        self.cue = NONE
        self.count = 0
        self.stop_reason = ''
        self.hold_start = True
        self.road_hits = 0
        self.preview_until = None
        self.preview_active = False
        self.perimeter = None
        self.left_border = None
        self.last_right_island = None

    def observe(self, frame, stamp):
        image = _road_image(frame)
        if (image is None or self.previous_stamp is None
                or not 0 < stamp-self.previous_stamp <= .18):
            self.road_hits, self.preview_until = 0, None
            self.last_right_island = None
        self.road_hits = self.road_hits+1 if image is not None and _road_above(image) else 0
        # The distant markings disappear behind posts and during close bends.
        # Retain calibration only, never a steering request from an old frame.
        if self.road_hits >= 3:
            self.preview_until = stamp + 5.
        self.preview_active = self.preview_until is not None and stamp < self.preview_until
        free_lane = self.signs is None or (self.signs.stage == 'lane' and not self.signs.straight_hold)
        raw = _lane_cue(image, self.preview_active, free_lane) if image is not None else NONE
        self.perimeter, self.left_border = _two_way(image) if self.preview_active else (None, None)
        if not free_lane and self.signs.stage not in ('confirm', 'through'):
            self.last_right_island = None
        elif self.cue.source == 'island_right' and raw.source == 'island_right':
            self.last_right_island = stamp
        right_lane = False
        if self.left_border is not None:
            border, divider, bend, opposite = self.left_border
            on_approach = self.signs is None or self.signs.stage in (
                'lane', 'confirm', 'through', 'approach', 'align')
            # A stripe in front of the car at a T does not imply a bend.
            # Require a recent right island and clearance for the wheels.
            if opposite and on_approach and raw.source not in DEPARTURES:
                raw = LaneCue(1., 'opposite_lane')
            elif raw.source in ('none', 'on_divider') and self._right_clear(image):
                right_lane = not bend and 0 <= border <= 32 and 32 <= divider <= 82
                if (bend and self.last_right_island is not None
                        and 0 < stamp-self.last_right_island < 6.
                        and free_lane):
                    raw = LaneCue(min(1., .75+max(0., border)/65.), 'right_bend')
                elif not bend and 0 <= border <= 32 and 55 < divider < 98:
                    raw = LaneCue(min(1., (divider-52.)/27.), 'left_border_drift')
        if self.perimeter and raw.source in ('none', 'on_divider'):
            shoulder, divider, opposite = self.perimeter
            # A glint anywhere on the road used to veto the entire yellow
            # dash. Require room to the right and corroborating shoulder.
            risk = min(1., (shoulder-115.)/21., (divider-50.)/26.)
            if opposite and (self.signs is None or self.signs.stage == 'lane'):
                raw = LaneCue(1., 'opposite_lane')
            elif risk > .08 and divider < 99. and not opposite and self._right_clear(image):
                raw = LaneCue(risk, 'yellow_drift')
        cue = self.confirm(raw, stamp)
        if self.signs is not None and not self.stop_reason:
            self.signs.observe(frame, stamp, perimeter=self.perimeter, right_lane=right_lane)
            self.stop_reason = self.signs.reason
        return cue

    @staticmethod
    def _right_clear(image):
        # Ignore isolated highlights but never push into another stripe
        # or onto the island if the near-field detector is undecided.
        b, g, r = cv2.split(image[65:83, 82:126])
        brightness = np.minimum(np.minimum(b, g), r)
        white = (brightness > 190) & (abs(b-r) < 49)
        stripe = white[:, 1:] & white[:, :-1]
        red = (r > 122) & (r-g > 40) & (r-b > 39)
        return (np.count_nonzero(stripe.any(axis=1)) < 8 and (brightness > 166).mean() < .18
                and red.sum() < 8 and _hatching(b, g, r).sum() < 12)

    def confirm(self, cue, stamp):
        consecutive = (self.previous_stamp is not None and
                       0 < stamp-self.previous_stamp <= .18 and
                       self.previous.source == cue.source)
        self.count = self.count + 1 if consecutive else 1
        if cue.source in DEPARTURES:
            self.cue = cue
            if self.count >= 4:
                self.stop_reason = cue.source
        else:
            self.hold_start = False
            self.cue = (LaneCue(min(cue.risk, self.previous.risk), cue.source)
                        if consecutive else NONE)
        self.previous = cue
        self.previous_stamp = stamp
        return self.cue

    def adjust(self, desired, previous, tau):
        # Suppress small corrections and return the wheels to centre sooner.
        magnitude = abs(desired)
        weak = max(0., min(1., (.36-magnitude)/.18))
        adjusted = desired * (1. - .50*weak)
        if self.cue.risk and self.cue.source not in DEPARTURES + PREVIEW + (
                'yellow_drift', 'left_border_drift', 'right_bend'):
            # Positive steering is right. V2 only attenuated a right turn,
            # leaving zero demand unchanged even as the car crossed the edge.
            direction = 1. if self.cue.source == 'on_divider' else -1.
            strength = self.cue.risk
            if direction * adjusted < 0:
                adjusted *= 1. - .75*strength
            if direction * adjusted < .25:
                feedback = .16 if direction > 0 else .24
                adjusted += direction * strength * min(feedback, .25-direction*adjusted)
            tau = min(tau, .075)
        if abs(adjusted) < abs(previous) and abs(adjusted)<.25:
            tau = min(tau, .07)
        if magnitude > .36 and magnitude > abs(previous):
            tau = min(tau, .055)
        if self.signs is not None:
            advised, tau = self.signs.adjust(adjusted, tau)
            # Do not steer further towards a confirmed shoulder or island.
            if (self.cue.source in ('red_edge', 'island_edge', 'divider', 'borders')
                    and self.cue.risk > .60):
                advised = min(advised, adjusted, 0.)
            adjusted = advised
        # Correct even under a straight/approach steering cap. Never push
        # right during the intentional crossing of the divider on a left.
        if self.cue.source == 'yellow_drift' and (
                self.signs is None or self.signs.stage in ('lane', 'confirm', 'through')
                or (self.signs.stage in ('approach', 'align') and self.signs.direction == 'left')):
            adjusted = max(adjusted, .21*self.cue.risk)
            tau = min(tau, .075)
        if self.cue.source == 'right_bend' and (self.signs is None or self.signs.stage == 'lane'):
            adjusted = max(adjusted, .62*self.cue.risk)
            tau = min(tau, .065)
        if self.cue.source == 'left_border_drift':
            if self.signs is None or self.signs.stage in ('lane', 'confirm', 'through'):
                adjusted = max(adjusted, .21*self.cue.risk)
            elif self.signs.direction == 'right' and self.signs.stage in ('approach', 'align'):
                # Keep off the yellow line but never undo clearance from
                # a tight or stale inside corner.
                corner = self.signs.visible_corner
                if (corner and corner[0] >= 490 and corner[1] <= 228
                        and self.left_border and self.left_border.divider_x >= 74):
                    adjusted = max(adjusted, .14*self.cue.risk)
        if self.cue.source in PREVIEW:
            # Apply this after sign guidance. A straight instruction must
            # still allow avoiding an island, and a turn must not cut it.
            direction = 1. if self.cue.source == 'island_left' else -1.
            risk = self.cue.risk
            bound = (.67 if self.cue.source == 'red_curve' else .46) * risk
            if direction * adjusted < bound:
                weight = min(1., 2.25*risk)
                adjusted += weight * (direction*bound - adjusted)
                tau = min(tau, .06)
            # The network can predict the next bend while the wheel is
            # still alongside the island. Cap those early steering spikes.
            if (self.cue.source == 'island_right' and self.count >= 3 and risk >= .15
                    and (self.signs is None or self.signs.stage in ('lane', 'confirm', 'through'))):
                adjusted = min(adjusted, .035)
        return adjusted, tau
