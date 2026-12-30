"""V11 traffic light gate: a throttle lock that never touches steering.

The lamp colour is read from the current frame inside the control loop. The
YOLO detector (about 1.6 s per image on the Nano) is not consulted here.
All thresholds come from jet5_v11.json. They were set on recorded frames and
have NOT been calibrated on the car.
"""
from collections import namedtuple

import cv2
import numpy as np


Lamp = namedtuple("Lamp", "color x y w h")  # Centre and size, 640x360 pixels.
Zebra = namedtuple("Zebra", "row distance spacing")  # Near edge and metres.
BAR_PITCH_M = .10  # Course drawing: 4 cm bars with 6 cm gaps.


def _hanging(y, h, horizon):
    """The lens hangs well above the camera, a roadside disk is level with it.

    Height over the horizon divided by the lens size does not depend on
    distance. Measured on recorded frames it is about 3 to 5. Without a
    horizon accept only the top of the image.
    """
    if horizon is None:
        return y+h/2. < 95
    return 2.*h <= horizon-y <= 8.*h


def _disk(contour, cfg):
    x, y, w, h = cv2.boundingRect(contour)
    if not cfg["lamp_min_px"]/2. <= h <= 32 or not .42*h <= w <= 1.4*h:
        return None
    area = cv2.contourArea(contour)
    # Both numbers are biased low for a contour through pixel centres.
    if area < .56*(w-1)*(h-1):
        return None
    return x, y, w, h


def read_lamps(frame, cfg, horizon=None):
    """Lit lamps large enough to belong to the junction ahead."""
    limit = 190 if horizon is None else int(max(60, min(210, horizon-4)))
    image = cv2.resize(frame[:limit//2*2], (320, limit//2), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(image.astype(np.float32))
    level = cfg["lamp_min_level"]
    red = ((r > cfg["lamp_red_ratio"]*g) & (r > cfg["lamp_red_ratio"]*b) & (r > level)
           & (abs(g-b) < .24*r))
    green = ((g > cfg["lamp_green_ratio"]*r) & (g > cfg["lamp_green_ratio"]*b) & (g > level))
    lamps = []
    for color, mask in (("red", red), ("green", green)):
        if not mask.any():
            continue
        contours = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)[-2]
        for contour in contours:
            box = _disk(contour, cfg)
            if box is None:
                continue
            x, y, w, h = box
            # A no-entry disk has a white bar. A lamp is evenly coloured.
            if mask[y:y+h, x:x+w].mean() < .60:
                continue
            core = mask[y+h//3:y+h-h//3, x+w//4:x+w-w//4]
            if core.size and core.mean() < .90:
                continue
            if not _hanging(2*y+h, 2*h, horizon) and y > 1:
                continue
            lamps.append(Lamp(color, 2*x+w, 2*y+h, 2*w, 2*h))
    return sorted(lamps, key=lambda p: -p.h)


def read_zebra(frame, cfg, horizon=None):
    """Nearest crosswalk across our own path, or None.

    Four bars share a depth and are evenly spaced. The spacing gives the
    distance without knowing the camera pitch. Crosswalks on the side arms
    show bars stacked down the image and are ignored.
    """
    top = 110 if horizon is None else int(max(80, min(260, horizon+12)))
    top = top//2*2
    small = cv2.resize(frame[top:], (320, (360-top)//2), interpolation=cv2.INTER_AREA).astype(np.int16)
    b, g, r = cv2.split(small)
    white = ((np.minimum(np.minimum(b, g), r) > 150) & (abs(b-r) < 55)).astype(np.uint8)
    bars = []
    for c in cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
        x, y, w, h = cv2.boundingRect(c)
        if (not 5 <= w <= 60 or not 3 <= h <= 34 or x <= 0 or x+w >= 320
                or cv2.contourArea(c) < .42*(w-1)*(h-1)):
            continue
        # The far edge of the bar gives a point not skewed by perspective.
        bars.append((x+w/2., y+h/2., w, h, y+h))
    best = None
    for i, first in enumerate(bars):
        row = sorted(p for p in bars if abs(p[1]-first[1]) <= max(3., .30*first[3])
                     and .5*first[3] <= p[3] <= 2.*first[3])
        if len(row) < 3:
            continue
        xs = np.array([p[0] for p in row])
        gaps = np.diff(xs)
        spacing = float(np.median(gaps))
        keep = np.count_nonzero(abs(gaps-spacing) < .28*spacing)
        widths = np.median([p[2] for p in row])
        if spacing < 14 or keep < 2 or not .28*spacing <= widths <= .95*spacing:
            continue
        if not (xs[0]-spacing < 160 < xs[-1]+spacing):
            continue
        centre = float(np.median([p[1] for p in row]))
        near = float(np.median([p[4] for p in row]))
        # Convert to 640x360. Bars are measured at their centre row.
        middle = cfg["camera_focal_px"]*BAR_PITCH_M/(2.*spacing)
        zebra = Zebra(top+2.*near, max(.0, middle-.05), 2.*spacing)
        if best is None or zebra.row > best.row:
            best = zebra
            best_centre = top+2.*centre
    if best is None:
        return None, None
    # The same spacing calibrates the horizon on this image.
    return best, best_centre - best.spacing*cfg["camera_height_m"]/BAR_PITCH_M


class LightGate:
    """idle -> approach -> hold -> go -> committed -> idle.

    hold stops the motor, slow asks for the minimum throttle and reason is
    logged on every frame. Steering is never read or written here.

    A junction without lights is simply one where no red lamp is ever read:
    the gate stays idle and does not lock. An unlit lamp therefore also reads
    as "no light". Once a red has stopped the car only a stable green, or the
    operator, releases it.
    """
    def __init__(self, cfg):
        self.cfg = cfg
        self.state, self.reason, self.color = "idle", "no_light", ""
        self.hold = self.slow = False
        self.lamp = self.lit = self.lit_seen = self.last = None
        self.reds = self.greens = 0
        self.zebra = self.zebra_seen = self.horizon_hint = None
        self.commit_until = 0.

    def _near_enough(self, lamp, distance):
        """Is this the lamp of the crosswalk ahead, or of a later junction?"""
        cfg = self.cfg
        expected = cfg["lamp_size_px_m"]/(distance+cfg["lamp_beyond_crosswalk_m"])
        return lamp.h >= .70*expected

    def _choose(self, lamps):
        lamps = [p for p in lamps if p.h >= self.cfg["lamp_min_px"]]
        if self.state == "hold" and self.lit is not None:
            # Only the lamp which stopped the car can release it.
            old = self.lit
            lamps = [p for p in lamps if abs(p.x-old.x) < 2.2*old.h+12
                     and abs(p.y-old.y) < 1.6*old.h+10 and .5 < p.h/float(old.h) < 2.]
        if not lamps:
            return None
        reds = [p for p in lamps if p.color == "red" and p.h >= .62*lamps[0].h]
        return reds[0] if reds else lamps[0]

    def update(self, frame, stamp, horizon=None, turning=False, two_way=False):
        cfg = self.cfg
        if self.last is not None and not 0 < stamp-self.last <= .5:
            # Never carry a colour streak across a camera gap. A stop stays.
            self.reds = self.greens = 0
        self.last = stamp
        zebra, self.horizon_hint = read_zebra(frame, cfg, horizon)
        if two_way:
            # The dashed outer road has no crosswalk. Glare can resemble one.
            zebra = self.horizon_hint = None
        if zebra is not None:
            self.zebra, self.zebra_seen = zebra, stamp
        self.lamp = self._choose(read_lamps(frame, cfg, horizon))
        self.color = self.lamp.color if self.lamp else ""
        if self.lamp is None:
            self.greens = 0
            if self.lit_seen is None or stamp-self.lit_seen > cfg["lamp_lost_s"]:
                self.reds = 0
        else:
            self.lit, self.lit_seen = self.lamp, stamp
            if self.color == "red":
                self.reds, self.greens = self.reds+1, 0
            else:
                self.reds, self.greens = 0, self.greens+1
        self._decide(stamp, turning)
        return self.hold

    def _set(self, state, reason, hold=False, slow=False):
        self.state, self.reason, self.hold, self.slow = state, reason, hold, slow

    def _decide(self, stamp, turning):
        cfg = self.cfg
        if self.state == "hold":
            if self.greens >= cfg["green_frames"]:
                self._set("go", "green_go")
            else:
                self._set("hold", {"red": "wait_red", "green": "wait_green_confirm"}.get(
                    self.color, "wait_unreadable"), hold=True)
            return
        if self.state == "committed":
            if stamp < self.commit_until:
                self._set("committed", "inside_junction")
                return
            self.zebra = self.zebra_seen = None
            self._set("idle", "no_light")
        if turning:
            self.reds = self.greens = 0
            self._set("idle" if self.state != "go" else "go", "turning")
            return
        seen = None if self.zebra_seen is None else stamp-self.zebra_seen
        distance = self.zebra.distance if seen is not None and seen <= cfg["crosswalk_memory_s"] else None
        lost = self.lit_seen is None or stamp-self.lit_seen > cfg["lamp_lost_s"]
        if self.reds >= cfg["red_frames"]:
            lamp = self.lit
            if distance is None:
                # The crosswalk is under the car, or this lamp faces another
                # road. A very large lamp without any crosswalk still stops.
                if lamp.h >= cfg["lamp_stop_px"] and (seen is None or seen > 6.):
                    self._set("hold", "stop_red_close", hold=True)
                else:
                    self._set(self.state if self.state == "go" else "idle",
                              "red_no_crosswalk", slow=True)
            elif not self._near_enough(lamp, distance):
                self._set("approach", "red_far", slow=True)
            elif (distance <= cfg["stop_distance_m"]
                    # Stop early while the lamp can still be seen changing.
                    or lamp.y-lamp.h/2. <= cfg["lamp_margin_px"]
                    or lamp.x+lamp.w/2. >= 640-cfg["lamp_margin_px"]):
                self._set("hold", "stop_red", hold=True)
            else:
                self._set("approach", "red_ahead", slow=True)
            return
        if self.greens >= cfg["green_frames"] and distance is not None:
            self._set("go", "green_ahead")
            return
        if self.state == "go":
            if not lost:
                self.hold = self.slow = False
                return
            # Out of view while still far away: keep watching for a new red.
            leaving = (self.lit.y-self.lit.h/2. <= 2*cfg["lamp_margin_px"]
                       or self.lit.x+self.lit.w/2. >= 640-2*cfg["lamp_margin_px"])
            if leaving or distance is None or distance <= cfg["stop_distance_m"]+.05:
                self.commit_until = stamp + cfg["commit_s"]
                self._set("committed", "inside_junction")
                return
        self._set("idle", "lamp_" + self.color if self.color else "no_light")
