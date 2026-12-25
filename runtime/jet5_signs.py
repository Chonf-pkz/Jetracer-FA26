"""Camera-only sign guidance for the low-speed, 640x360 JetRacer 5 notebook.

Read the stem on the current frame. The optional background detector is much
slower on Nano, so its old boxes are deliberately kept out of the motor path.
"""
from collections import namedtuple

import cv2
import numpy as np


Panel = namedtuple("Panel", "name x y w h")
# All reported pixels are in a 640x360 image.
LEFT, RIGHT, STRAIGHT, BAN = "left", "right", "straight", "no_entry"


def _glyph(crop, red):
    """Measure the white ink relative to the paint, inside the circular rim."""
    patch = cv2.resize(crop, (24, 24), interpolation=cv2.INTER_LINEAR)
    b, g, r = cv2.split(patch.astype(np.int16))
    color = r - g if red else b - r
    ink = (color < .62 * np.percentile(color, 80)) & (g > 111)
    if red:
        if (ink[11:13, 4:20].mean() > .76 and ink[4:8, 6:18].mean() < .12
                and ink[16:20, 6:18].mean() < .12):
            return BAN
        return None
    stem = ink[10:19, 4:20]
    _, xs = np.nonzero(stem)
    if (len(xs) < 9 or len(xs) > 45 or np.count_nonzero(stem.any(axis=1)) < 7
            or np.std(xs) > 2.0):
        return None
    offset = xs.mean() - 7.5
    head = ink[3:9, 4:20]
    if offset > 2.2 and head[:, :8].sum() >= 8:
        return LEFT
    if offset < -2.2 and head[:, 8:].sum() >= 8:
        return RIGHT
    if abs(offset) < 1.5 and head[:, 5:11].sum() >= 7:
        return STRAIGHT
    return None


def _blue_disk(b, g, r):
    return (b-r > 36) & (b-g > 13) & (g-r > 7) & (b > 93)


def read_panels(frame):
    """Find front-facing disks, excluding clipped signs and the road below."""
    if frame.shape[:2] != (360, 640):
        return []
    # Segment at half resolution and inspect only the few matching full-size ROIs.
    small = cv2.resize(frame[24:240], (320, 108), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(small.astype(np.int16))
    blue = _blue_disk(b, g, r)
    red = (r-g > 37) & (r-b > 34) & (r > 110)
    panels, oblique = [], []
    for is_red, mask in ((False, blue), (True, red)):
        closed = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE,
                                  np.ones((5, 5), np.uint8))
        contours = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        for contour in contours:
            x, y, w, h = cv2.boundingRect(contour)
            if (not 12 <= h <= 75 or not (.48 if is_red else .45)*h <= w <= 1.25*h or x < 2
                    or x+w >= 319 or y < 1 or y+h >= 107
                    or not .51 <= cv2.contourArea(contour)/(w*h) <= .89):
                continue
            y += 12
            glyph = _glyph(frame[2*y:2*(y+h), 2*x:2*(x+w)], is_red)
            if glyph:
                panel = Panel(glyph, 2*x+w, 2*y+h, 2*w, 2*h)
                if not is_red and w < .63*h:
                    oblique.append(panel)
                else:
                    panels.append(panel)
    # On perpendicular approaches the nearer disk looks narrow. Accept
    # that view only in a separated pair at the actual right island tip.
    for p in oblique:
        if (p.name == RIGHT and p.h >= 60 and p.x >= 400
                and any(q.name == LEFT and p.h >= 1.3*q.h and abs(p.y-q.y) < .5*p.h
                        and (p.w+q.w)/2 < q.x-p.x < 1.6*p.h for q in panels)):
            tip = _inside_corner(frame, RIGHT)
            if tip and 0 < p.x-4*tip[0] < 2*p.h and p.y < 4*tip[1] < p.y+1.8*p.h:
                panels.append(p)
    return panels


def _far_edge(frame):
    """Image row of a transverse red border beyond a T, not the side strip."""
    b, g, r = cv2.split(frame[100:280:2, 100:540:2].astype(np.int16))
    red = (r-g > 28) & (r-b > 22) & (r > 100)
    rows = np.flatnonzero(red.sum(axis=1) > 100)
    return 100 + 2*int(rows[-1]) if len(rows) else 0


def _inside_corner(frame, direction, tracked=None):
    """Return the convex tip of the inside white line in a mirrored 160x90 view.

    The tip has one arm going down and out and one going across the road
    shoulder. A crosswalk bar alone has no diagonal arm. If a zebra touches
    the line it can add a nearer vertex. Prefer the farther one.
    """
    image = cv2.resize(frame, (160, 90), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(image.astype(np.int16))
    white = (np.minimum(np.minimum(r, g), b) > 155) & (abs(b-r) < 55)
    white[:36] = False
    white[83:] = False
    mask = (white[:, ::-1] if direction == LEFT else white).astype(np.uint8)
    tips = []
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
        x0, _, width, height = cv2.boundingRect(c)
        if height < 6 or (width < 34 and x0+width < 151):
            continue
        pts = cv2.approxPolyDP(c, 1.7, True)[:, 0, :].tolist()
        for j, (x, y) in enumerate(pts):
            u, v = pts[(j+1) % len(pts)]
            a, h = pts[j-1]
            if abs(a-x) <= 4 and abs(h-y) <= 4:
                # A rounded paint corner can add a short bevel.
                a, h = pts[j-2]
            following = (tracked is not None and x >= 115 and y >= 56
                         and abs(tracked[0]-x) <= 8 and abs(tracked[1]-y) <= 5)
            if following and abs(u-x) <= 4 and 0 < v-y <= 4:
                u, v = pts[(j+2) % len(pts)]
            # On a diagonal approach the far arm gets steeper as the
            # tip moves down. Do not acquire a new tip from this shape.
            oblique = following and a-x >= 16 and 0 < y-h <= .72*(a-x)
            if (x >= 65 and y >= 37 and v-y >= 5 and 3 <= u-x < 4.*(v-y)
                    and a-x >= 9 and (abs(h-y) <= .35*(a-x) or oblique)):
                tips.append((x, y))
    return min(tips, key=lambda p: p[1]) if tips else None


def _crosswalk(frame):
    """Look for spaced white bars at comparable depths across the path."""
    image = cv2.resize(frame, (160, 90), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(image[40:83].astype(np.int16))
    white = ((np.minimum(np.minimum(b, g), r) > 158) & (abs(b-r) < 52)).astype(np.uint8)
    bars = []
    for c in cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
        x, y, w, h = cv2.boundingRect(c)
        if (x+w <= 115 and 7 <= w <= 34 and 6 <= h <= 26
                and .55*h <= w <= 3*h and cv2.contourArea(c) >= .35*w*h):
            bars.append((x+w/2., y+h/2., w))
    for x, y, w in bars:
        if 56 <= x <= 98 and any(20 < x-u < 62 and abs(y-v) <= 6
                                   and x-u > .5*(w+width)+2 for u, v, width in bars):
            return True
    return False


def _post_ahead(frame):
    # When a disk grows past read_panels' size limit, do not hand control
    # straight back to the lane network with the stand in the vehicle path.
    b, g, r = cv2.split(frame[54:176:4, 244:396:4].astype(np.int16))
    blue = _blue_disk(b, g, r)
    return blue.mean() > .48 and blue[:, 13:25].mean() > .45


def stopped_view(frame):
    """Report the current view only. No sign track survives a reversal."""
    labels = {LEFT: "trái", RIGHT: "phải", STRAIGHT: "thẳng", BAN: "cấm vào"}
    panels = sorted(read_panels(frame), key=lambda p: -p.h)
    if not panels:
        return "chưa thấy biển rõ"
    names = ", ".join(labels[p.name] for p in panels)
    if any(p.name == BAN for p in panels):
        return names + " · kiểm tra hướng cấm"
    ahead = [p for p in panels if p.x >= 300 and p.h >= 28]
    if not ahead or (len(ahead) > 1 and ahead[1].h >= .82*ahead[0].h):
        return names + " · chưa phân biệt được hướng"
    p = ahead[0]
    if p.name == STRAIGHT:
        return names
    corner = _inside_corner(frame, p.name)
    return names + " · biển gần " + labels[p.name] + (
        " · thấy góc đảo" if corner else " · chưa thấy góc đảo")


def _border_across_exit(frame):
    """A long, nearly horizontal red/white boundary still blocks the path.

    The motion estimate can reach its target before the road is aligned.
    Check paint on both sides and in front, not a red object or a shoulder
    receding steeply to the side. All coordinates below are at 160x90.
    """
    small = cv2.resize(frame, (160, 90), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(small[28:85].astype(np.int16))
    red = (r-g > 29) & (r-b > 22) & (r > 96)
    white = (r > 151) & (g > 145) & (b > 145) & (abs(b-r) < 55)
    edge = red[:-4] & (white[1:-3] | white[2:-2] | white[3:-1] | white[4:])
    present = np.any(edge, axis=0)
    if (present[12:44].sum() < 12 or present[60:100].sum() < 24
            or present[108:140].sum() < 12):
        return False
    rows = np.argmax(edge, axis=0)
    left = np.median(rows[12:44][present[12:44]])
    right = np.median(rows[108:140][present[108:140]])
    return bool(abs(right-left) <= 14)


class VisualTurn:
    """Integrate horizontal bearing changes of tracked background corners.

    Use the camera FOV from the Jet5 sim calibration. This is an estimate,
    not an encoder. A stalled turn or insufficient tracks must not prolong
    a steering request indefinitely.
    """
    def __init__(self, frame, stamp):
        self.start = self.last = self.tracked = stamp
        self.image = self._gray(frame)
        self.degrees = 0.

    @staticmethod
    def _gray(frame):
        gray = cv2.cvtColor(cv2.resize(frame, (240, 135)), cv2.COLOR_BGR2GRAY)
        # Ignore the top status line and rapidly expanding near road.
        # The live callback supplies unannotated BGR.
        return gray[9:57].copy()

    def update(self, frame, stamp):
        if stamp - self.last < .095:
            return
        current = self._gray(frame)
        previous, self.image = self.image, current
        self.last = stamp
        points = cv2.goodFeaturesToTrack(previous, 48, .012, 7, blockSize=5)
        if points is None or len(points) < 4:
            return
        new, ok, error = cv2.calcOpticalFlowPyrLK(
            previous, current, points, None, winSize=(15, 15), maxLevel=2)
        good = (ok[:, 0] > 0) & (error[:, 0] < 18)
        before, after = points[good, 0], new[good, 0]
        if len(before) < 4:
            return
        # 78 degrees horizontal FOV, fx = 120/tan(39 degrees).
        angles = np.degrees(np.arctan((before[:, 0]-120.)/148.) -
                            np.arctan((after[:, 0]-120.)/148.))
        delta = float(np.median(angles))
        if abs(delta) > 14. or np.count_nonzero(abs(angles-delta) < 2.) < 4:
            return
        self.tracked = stamp
        self.degrees += delta


class SignGuide:
    """Short-lived, confirmed instructions for a single AUTO run.

    A panel starts a track only on the approach side. Once tracked it can
    move towards the centre as the car drifts. A second, more distant sign
    cannot displace the current instruction. All times are monotonic seconds.
    """
    def __init__(self):
        self.panel = self.last = self.seen = self.turn = None
        self.stage = "lane"
        self.hits = self.near = self.bans = 0
        self.started = self.frontier = self.progress_time = 0.
        self.far_row = 0
        self.reason = ""
        self.request = None
        self.risk = 0.
        self.entry = ""
        self.border_across = False
        self.clear_frames = 0
        self.first_x = self.first_h = 0
        self.settle_until = 0.
        self.straight_until = 0.
        self.corner = self.corner_seen = None
        self.posts = self.obstructed = 0
        self.first_corner = None
        self.advance_until = 0.
        self.shoulder_hits = 0
        self.wait_disk_until = None

    def _reset_track(self):
        self.panel = self.seen = self.turn = None
        self.stage = "lane"
        self.hits = self.near = 0
        self.far_row = 0
        self.entry = ""
        self.border_across = False
        self.clear_frames = 0
        self.corner = self.corner_seen = None
        self.first_corner = None
        self.advance_until = 0.
        self.shoulder_hits = 0
        self.wait_disk_until = None
        self.obstructed = 0

    @property
    def direction(self):
        return self.panel.name if self.panel else ""

    @property
    def visible_corner(self):
        """Only report tips actually observed on this image, in camera pixels."""
        if self.corner is not None and self.corner_seen == self.last:
            x, y = self.corner
            return (4*(159-x if self.direction == LEFT else x), 4*y)
        return None

    @property
    def straight_hold(self):
        return (self.stage in ("lane", "confirm", "through") and self.last is not None
                and self.last < self.straight_until)

    @property
    def yaw(self):
        return self.turn.degrees if self.turn is not None else 0.

    def _curve(self, frame, stamp):
        self.turn.update(frame, stamp)
        side = -1 if self.direction == LEFT else 1
        progress = side * self.yaw
        if progress > self.frontier + 3.:
            self.frontier, self.progress_time = progress, stamp
        if (stamp-self.turn.tracked > .7 or stamp-self.progress_time > 2.0
                or progress < -6. or stamp-self.started > 14.):
            self.reason = "turn_unverified"
            return
        if progress >= 54.:
            self.border_across = _border_across_exit(frame)
            self.clear_frames = 0 if self.border_across else self.clear_frames + 1
        if progress >= 68.:
            if self.clear_frames >= 2:
                self.stage = "exit"
                self.started = stamp
                self.settle_until = stamp + 1.
                self.request = 0.
                return
            if progress >= 94.:
                self.reason = "turn_exit_blocked"
                return
        self.risk = .50
        demand = .70 if self.border_across else .52
        self.request = side * (.80 if progress < 54. else demand)

    def _start_turn(self, frame, stamp, entry):
        self.stage = "turn"
        self.entry = entry
        self.turn = VisualTurn(frame, stamp)
        self.started = self.progress_time = stamp
        self.frontier = 0.
        self._curve(frame, stamp)

    def _align(self, frame, stamp, tip, right_lane=False):
        """The arrow specifies the direction. The road sets the turn point."""
        self.risk = .55
        if stamp-self.started > 7.:
            self.reason = "corner_unverified"
            return
        if tip is None:
            self.near = self.obstructed = 0
            last_tip = max(self.started, self.corner_seen or self.started)
            if stamp-last_tip > 1.:
                self.reason = "corner_lost"
            return
        x, y = tip
        # A different island, or a zebra merging into the contour, must not
        # complete a previously armed turn. Check fresh, matching estimates.
        if (self.corner is not None and stamp-self.corner_seen <= .4
                and (abs(x-self.corner[0]) > 14 or abs(y-self.corner[1]) > 6)):
            self.near = self.obstructed = 0
            return
        matches = self.corner is not None and 0 < stamp-self.corner_seen <= .2
        if self.first_corner is None:
            self.first_corner = tip
        self.corner, self.corner_seen = tip, stamp
        # A tip near the bottom needs more lateral separation than a
        # distant one. Do not pivot over the paint or the sign base.
        tight = (y >= 56 and x < 91) or (y >= 69 and x < 123)
        self.obstructed = self.obstructed+1 if matches and tight else 0
        if self.obstructed >= 3:
            self.reason = "corner_blocked" if x < 91 else "corner_tight"
            return
        # On the two-way perimeter a left turn spans the opposing lane.
        # Its inside corner can leave through the side long before row 70.
        # A stationary or newly acquired clipped blob is insufficient.
        outward = (x >= 146 and x-self.first_corner[0] >= 10
                   and y-self.first_corner[1] >= 6)
        perimeter = self.entry == "shoulder" and self.direction == LEFT
        side_clear = outward and y >= (49 if perimeter else 62)
        # On a two-way approach with the red border on our left the
        # right island can pass out of view before reaching row 62.
        # Require a tracked, departing disk AND a moving corner. A
        # newly detected or head-on island is not clearance to turn.
        # Check disk age when arming. A second matching corner sample
        # can land just beyond that deadline at the recorder's 8 Hz rate.
        age = stamp-self.seen if self.seen is not None else float("inf")
        fresh_disk = 0 < age <= 2.4
        completing = self.near == 1 and matches and 0 < age <= 2.6
        wide = (right_lane and self.direction == RIGHT and not self.far_row
                and self.panel.x >= 560 and self.panel.h >= 54
                and (fresh_disk or completing) and outward and y >= 53
                and x-self.first_corner[0] >= 14 and y-self.first_corner[1] >= 8)
        clear = (x >= 123 and y >= 71) or side_clear or wide
        self.near = self.near+1 if clear and matches else 0
        if self.near >= 2:
            # The camera is ahead of the rear wheels. Allow the inside
            # wheels to advance before applying lock, at the Jet5 test speed.
            self.stage = "advance"
            if wide and not side_clear:
                self.entry = "wide_right"
            # Leave the rear wheel room to pass a stand next to a wide
            # right turn. A low-speed approach still needs time after
            # the corner disappears at the side of the camera.
            delay = 1.45 if self.entry == "wide_right" else (.85 if x < 135 or side_clear else .65)
            self.advance_until = stamp + delay
            self.obstructed = 0

    def _advance(self, frame, stamp, panels):
        """Keep the approach heading while the inside corner passes the camera."""
        self.risk = .65
        tip = _inside_corner(frame, self.direction)
        if tip is not None:
            x, y = tip
            if (y >= 65 and x < 121) or (self.entry in ("perimeter", "wide_right")
                                         and y >= 56 and x < 91):
                self.obstructed += 1
                if self.obstructed >= 2:
                    self.reason = "corner_tight"
                return
            if self.corner is not None and y >= self.corner[1]-3 and abs(x-self.corner[0]) < 16:
                self.corner, self.corner_seen = tip, stamp
        self.obstructed = 0
        if self.wait_disk_until is not None:
            # At the left exit from a two-way road the camera loses the
            # island long before the axle reaches it. Use the approaching
            # shoulder sign to verify progress instead of steering on time.
            current = self._match(panels)
            if current is not None:
                self.panel, self.seen = current, stamp
            if stamp > self.wait_disk_until or stamp-self.seen > .45 or _far_edge(frame):
                self.reason = "perimeter_unverified"
                return
            ready = current is not None and current.x >= 550 and current.h >= 80
            self.near = self.near+1 if ready else 0
            if self.near < 2:
                return
            self.wait_disk_until = None
            self.advance_until = stamp + .70
        if stamp >= self.advance_until:
            self._start_turn(frame, stamp, self.entry)

    def _match(self, panels):
        old = self.panel
        nearby = [p for p in panels if p.name == old.name and
                  abs(p.x-old.x) < max(38, old.h) and abs(p.y-old.y) < 32
                  and .72*old.h <= p.h <= 1.4*old.h]
        return min(nearby, key=lambda p: abs(p.x-old.x)) if nearby else None

    def _perimeter_entry(self, frame, stamp, perimeter, tip):
        """Left across the opposing lane. The island can be outside the FOV.

        Require both the red/white shoulder and a yellow dash. Do not
        reinterpret a lost corner on a one-way road as permission to turn.
        """
        if (perimeter is None or perimeter.opposite or self.entry != "shoulder"
                or self.direction != LEFT or self.far_row or tip is not None or _far_edge(frame)):
            self.shoulder_hits = 0
            return False
        p = self.panel
        growing = p.x >= self.first_x+20 and p.h >= self.first_h+6
        if self.corner is None:
            near = self.seen == stamp and p.x >= 490 and p.h >= 70 and growing
            # A restart very close to a previously readable disk can leave
            # only the rim. Require NEW blue pixels at the right boundary
            # at the tracked height. A static close disk cannot arm a turn.
            if (0 < stamp-self.seen <= .60 and p.x >= 560 and p.h >= 92
                    and p.x+p.w//2 < 628):
                rim = frame[p.y-p.h//2:p.y+p.h//2:2, 624:640:2]
                blue = _blue_disk(*cv2.split(rim.astype(np.int16)))
                near = blue.mean() > .25 and blue[:, -4:].mean() > .15
        else:
            # A visible corner must have moved down AND out. Never discard
            # tight/central geometry just because the sign is getting large.
            x, y = self.corner
            near = (self.first_corner is not None and x >= 146 and y >= 45
                    and x-self.first_corner[0] >= 8 and y-self.first_corner[1] >= 4
                    and stamp-self.corner_seen <= .6 and stamp-self.seen <= .8
                    and p.x >= 570 and p.h >= 60 and growing)
            # A tip first visible at the extreme edge has little room
            # to move. Require motion in both axes and a fresh, growing
            # panel on this image. Never use a stale or central tip.
            if (self.first_corner and self.first_corner[0] >= 143 and x >= 147
                    and x-self.first_corner[0] >= 2 and y > self.first_corner[1]
                    and stamp-self.corner_seen <= 1.1 and self.seen == stamp):
                near = near or (p.x >= 480 and p.h >= 62 and growing)
        self.shoulder_hits = self.shoulder_hits+1 if near else 0
        if self.shoulder_hits < 2:
            return False
        self.stage, self.entry = "advance", "perimeter"
        self.near = 0
        if p.x < 550 or (p.h < 80 and p.x < 570):
            self.wait_disk_until = stamp + 2.60
        self.advance_until = stamp + (.85 if p.h < 80 else .70)
        self.obstructed = 0
        self.risk = .65
        return True

    def observe(self, frame, stamp, perimeter=None, right_lane=False):
        self.request, self.risk = None, 0.
        if self.reason:
            return
        if self.last is not None and not 0 < stamp-self.last <= .30:
            if self.stage in ("turn", "crossing", "align", "advance"):
                self.reason = "turn_frame_gap"
                return
            self._reset_track()
            self.bans = self.posts = 0
            self.straight_until = self.settle_until = 0.
        self.last = stamp
        # Never take an old steering request into a new mode or camera format.
        if frame.shape[:2] != (360, 640):
            self.reason = "sign_camera_size"
            return
        panels = read_panels(frame)
        blocked = any(p.name == BAN and p.h >= 48 and abs(p.x-320) < 85
                      and p.w >= .78*p.h for p in panels)
        self.bans = self.bans+1 if blocked else 0
        if self.bans >= 3:
            self.reason = "no_entry_ahead"
            return
        self.posts = self.posts+1 if _post_ahead(frame) else 0
        if self.posts >= 3:
            self.reason = "sign_post_ahead"
            return
        if self.stage == "exit":
            if stamp-self.started < .60:
                return
            self._reset_track()
        if self.stage == "turn":
            self._curve(frame, stamp)
            return
        if self.stage == "advance":
            self._advance(frame, stamp, panels)
            return
        if self.stage == "align":
            # V7 froze the panel when entering align and lost the only
            # usable range cue when the inside corner was off screen.
            current = self._match(panels)
            if current is not None:
                self.panel, self.seen = current, stamp
            tracked = self.corner if self.corner_seen is not None and stamp-self.corner_seen <= .2 else None
            tip = _inside_corner(frame, self.direction, tracked)
            if self.entry == "zebra" and _crosswalk(frame):
                # A stripe end can masquerade as the inside corner. Do
                # not start a left arc until the crosswalk moves through.
                self.risk = .65
                if stamp-self.started > 3.:
                    self.reason = "junction_unverified"
                return
            if self.entry == "zebra":
                self.entry = "corner"
                self.started = stamp
            if not self._perimeter_entry(frame, stamp, perimeter, tip):
                self._align(frame, stamp, tip, right_lane)
            return
        if self.stage == "crossing":
            # On an inner T the roadside sign leaves view *before* the car
            # passes the zebra. Wait for the far border to move down.
            row = _far_edge(frame)
            self.near = self.near+1 if row >= self.far_row+22 else 0
            if self.near >= 2:
                self._start_turn(frame, stamp, "crossing")
            elif stamp-self.started > 6.:
                self.reason = "junction_unverified"
            return
        arrows = [p for p in panels if p.name != BAN]
        current = None
        if self.panel is not None:
            old = self.panel
            current = self._match(arrows)
            if current is None:
                missing = stamp-self.seen
                if self.stage == "through" and missing < 1.0:
                    return
                if self.stage == "through":
                    self.settle_until = stamp + .8
                if (self.stage == "approach" and self.far_row and old.h >= 60
                        and old.x >= 464 and missing >= .18):
                    self.stage = "crossing"
                    self.started, self.near = stamp, 0
                    return
                if self.stage == "approach" and missing < .42:
                    self.near = 0
                    return
                self._reset_track()
        if current is None:
            choices = sorted((p for p in arrows if p.x >= 300 and p.h >= 28),
                             key=lambda p: -p.h)
            if not choices or (len(choices) > 1 and choices[1].h >= .82*choices[0].h):
                return
            current = choices[0]
            self.first_x, self.first_h = current.x, current.h
            self.stage = "confirm"
        self.panel, self.seen = current, stamp
        self.hits += 1
        if self.hits < 3:
            return
        if current.name == STRAIGHT:
            # Even a distant confirmed arrow must limit steering. Waiting for
            # 42 px let the lane model countersteer hard after the previous turn.
            self.stage = "through"
            # On the perimeter the arrow is clipped before the car passes
            # the sign base. V6 released steering into the crossing. Hold
            # only on a close outward track. Edge avoidance still has priority.
            if current.x >= 540 and current.h >= 70 and current.x >= self.first_x+35:
                self.straight_until = stamp + 5.
            return

        self.stage = "approach"
        self.straight_until = 0.
        # On the two-way perimeter the sign is on the red shoulder. An
        # inner T has a crosswalk and requires more forward travel first.
        if current.h < 46:
            return
        b, g, r = cv2.split(frame[160:320:4, 400:640:4].astype(np.int16))
        shoulder = np.count_nonzero((r-g > 43) & (r-b > 45) & (r > 120)) > 45
        # A transverse stripe can also overlap the shoulder ROI. Its full
        # width makes it better evidence for a T than a red pixel count.
        if not self.far_row:
            self.far_row = _far_edge(frame)
        tip = _inside_corner(frame, current.name)
        if (current.name == LEFT and current.h >= 76 and current.x >= 340
                and not shoulder and not self.far_row and _crosswalk(frame)
                and (tip is None or tip[0] >= 138)
                and _inside_corner(frame, RIGHT) is not None):
            self.stage, self.entry = "align", "zebra"
            self.started, self.near = stamp, 0
            self.corner = self.first_corner = self.corner_seen = None
            self.risk = .65
            return
        if tip is not None:
            if (current.name == LEFT and shoulder and self.first_corner is None
                    and perimeter is not None and tip[0] >= 140):
                self.first_corner = tip
            self.corner, self.corner_seen = tip, stamp
        # A sign can leave the FOV long before the inside corner. Keep the
        # confirmed instruction while driving past the base, even on a T.
        recent = self.corner_seen is not None and stamp-self.corner_seen <= .30
        if (recent and current.h >= 54 and current.x >= 340
                and (current.name == RIGHT or not self.far_row)):
            self.stage = "align"
            self.entry = "shoulder" if shoulder and current.name == LEFT else "corner"
            self.started, self.near = stamp, 0
            self._align(frame, stamp, tip)
            return
        entry = "near"
        if self.far_row and current.x >= 320:
            # A close T sign can grow beyond the detector's size range before
            # disappearing. Begin the left arc while the stand is still visible.
            ready = (current.name == LEFT and current.h >= 104 and current.x >= 420
                     and current.h >= self.first_h+20 and _far_edge(frame) >= self.far_row+8)
            entry = "t_approach"
        elif current.name == RIGHT:
            # Do not cut into the stand while it still lies ahead of us.
            ready = current.h >= 78 and current.x >= 465
        else:
            ready = (current.h >= (64 if shoulder else 86)
                     or (current.h >= 48 and current.x < 320))
            # The outside lane can clip the disk before two 64 px sightings.
            # Require a growing, outward-moving track and an actual shoulder.
            if (shoulder and current.x >= 568 and current.h >= 56
                    and current.h >= self.first_h+12 and current.x >= self.first_x+48):
                ready = True
                entry = "shoulder"
        self.near = self.near+1 if ready else 0
        if (shoulder and current.name == LEFT and not self.far_row and perimeter is not None
                and current.h >= 60 and tip is None):
            self.stage, self.entry = "align", "shoulder"
            self.started, self.near = stamp, 0
            self._perimeter_entry(frame, stamp, perimeter, tip)
            return
        if self.near >= 2:
            # Starting very close on a two-way road may leave the inside
            # corner just outside the frame. Avoid a blind cut across yellow.
            if (shoulder and current.name == LEFT and not self.far_row
                    and np.count_nonzero(cv2.inRange(frame[160:335:4, :400:4],
                                                    (0, 110, 135), (90, 255, 255))) >= 10):
                self.stage, self.entry = "align", "shoulder"
                self.started, self.near = stamp, 0
                return
            self._start_turn(frame, stamp, entry)

    def adjust(self, desired, tau):
        if self.request is not None:
            return self.request, min(.065, tau)
        if self.stage == "advance":
            return 0., min(tau, .06)
        if self.stage == "align":
            away = 1. if self.direction == LEFT else -1.
            adjusted = max(-.03, min(.08, away*.22*desired))
            if self.corner is not None and self.last-self.corner_seen <= .18:
                x, y = self.corner
                target = min(135., 106. + .90*(y-40))
                adjusted = max(adjusted, min(.30, (target-x)*.013))
            return away*adjusted, min(tau, .075)
        if (self.straight_hold or self.stage in ("exit", "through", "crossing")
                or (self.last is not None and self.last < self.settle_until)):
            # Blend back to lane keeping instead of applying the full lane
            # prediction on the very next frame after exiting a turn.
            adjusted = max(-.12, min(.12, .3*desired))
            if self.straight_hold:
                adjusted = max(-.12, min(.035, .18*desired))
            if self.stage == "through" and self.seen == self.last and self.first_x >= 375:
                # A tracked right-hand post sliding across the centre means
                # the car is aiming at its base. Bias away from the island.
                adjusted = min(adjusted, max(-.24, (self.panel.x-370.)/520.))
            return adjusted, min(tau, .075)
        if self.stage == "approach" and self.panel.h >= 36:
            desired = max(-.12, min(.12, desired))
            if self.direction == LEFT:
                return min(.03, desired), tau
            if self.direction == RIGHT:
                return max(-.03, desired), tau
        return desired, tau
