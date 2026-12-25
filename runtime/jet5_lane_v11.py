"""Jet5 V11 = V10 edge safety and sign turns + road centre + traffic light.

V10 modules are imported unchanged. Two switches in jet5_v11.json (or the
JET5_V11_CONFIG file) turn the additions off independently. With both off the
steering path is the V10 code.
"""
import json
import math
import os
from pathlib import Path

from . import jet5_lane as v10
from .jet5_center_v11 import RoadCenter
from .jet5_light_v11 import LightGate
from .jet5_signs import SignGuide


ASSIST_VERSION = 11
JET5_LANE_SHA256 = v10.JET5_LANE_SHA256
CONFIG = Path(__file__).with_name("jet5_v11.json")


def load_config(path=None):
    path = Path(path or os.environ.get("JET5_V11_CONFIG") or CONFIG)
    default = json.loads(CONFIG.read_text(encoding="utf-8"))
    cfg = dict(default, **json.loads(path.read_text(encoding="utf-8")))
    unknown = sorted(set(cfg)-set(default))
    if unknown:
        raise ValueError("jet5_v11.json: không rõ tham số " + ", ".join(unknown))
    for key, value in cfg.items():
        switch = isinstance(default[key], bool)
        if switch != isinstance(value, bool) or not switch and not (
                isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
            raise ValueError("jet5_v11.json: giá trị sai ở " + key)
    return cfg


class PausedSignGuide(SignGuide):
    """V10 guide whose clock stands still while a red light holds the car.

    Its corner, turn and sign timeouts measure driving. A long red would
    otherwise end in corner_lost although nothing moved.
    """
    paused = 0.

    def observe(self, frame, stamp, perimeter=None, right_lane=False):
        SignGuide.observe(self, frame, stamp-self.paused, perimeter, right_lane)


class Jet5LaneAssistV11(v10.Jet5LaneAssist):
    def __init__(self, follow_signs=False, config=None):
        v10.Jet5LaneAssist.__init__(self, follow_signs)
        self.cfg = config or load_config()
        if follow_signs:
            self.signs = PausedSignGuide()
        self.center = RoadCenter(self.cfg)
        self.light = LightGate(self.cfg)
        self.light_hold = False
        self.hold_stamp = None

    @property
    def center_weight(self):
        return self.center.weight if self.cfg["center_enabled"] else 0.

    @property
    def slow(self):
        return self.cfg["light_enabled"] and self.light.slow

    def observe(self, frame, stamp):
        cfg, signs = self.cfg, self.signs
        stage = signs.stage if signs is not None else "lane"
        if cfg["center_enabled"] or cfg["light_enabled"]:
            # An arrow through a junction, or a turn, belongs to the guide.
            free = stage in ("lane", "confirm", "through", "approach") and not self.light_hold
            self.center.update(frame, stamp, allowed=free)
        if cfg["light_enabled"]:
            held = self.light_hold
            self.light_hold = self.light.update(
                frame, stamp, self.center.horizon, stage in ("turn", "exit", "crossing"),
                self.center.center is not None and self.center.center.source == "yellow")
            self.center.hint(self.light.horizon_hint)
            if self.hold_stamp is not None and held and signs is not None:
                signs.paused += max(0., stamp-self.hold_stamp)
            self.hold_stamp = stamp
        if not cfg["center_enabled"]:
            if self.light_hold:
                guide, self.signs = self.signs, None
                try:
                    return v10.Jet5LaneAssist.observe(self, frame, stamp)
                finally:
                    self.signs = guide
            return v10.Jet5LaneAssist.observe(self, frame, stamp)
        return self._observe_center(frame, stamp)

    def _observe_center(self, frame, stamp):
        """V10 observe without the right-lane target and opposite-lane stop."""
        image = v10._road_image(frame)
        if (image is None or self.previous_stamp is None
                or not 0 < stamp-self.previous_stamp <= .18):
            self.road_hits, self.preview_until = 0, None
        self.road_hits = self.road_hits+1 if image is not None and v10._road_above(image) else 0
        if self.road_hits >= 3:
            self.preview_until = stamp + 5.
        self.preview_active = self.preview_until is not None and stamp < self.preview_until
        guide = self.signs
        free_lane = guide is None or (guide.stage == "lane" and not guide.straight_hold)
        raw = v10._lane_cue(image, self.preview_active, free_lane) if image is not None else v10.NONE
        if raw.source == "on_divider":
            raw = v10.NONE  # Driving over the dashes is now intended.
        self.perimeter, self.left_border = (v10._two_way(image) if self.preview_active
                                            else (None, None))
        # Kept for the V10 turn geometry only: it states that the right island
        # belongs to a two-way road, never where the car should drive.
        right_lane = False
        if self.left_border is not None:
            border, divider, bend, opposite = self.left_border
            right_lane = (not bend and 0 <= border <= 32 and 32 <= divider <= 82
                          and raw == v10.NONE and self._right_clear(image))
        if self.perimeter is not None:
            self.perimeter = self.perimeter._replace(opposite=False)
        cue = self.confirm(raw, stamp)
        if guide is not None and not self.stop_reason and not self.light_hold:
            guide.observe(frame, stamp, perimeter=self.perimeter, right_lane=right_lane)
            self.stop_reason = guide.reason
        return cue

    def adjust(self, desired, previous, tau):
        weight = self.center_weight
        if weight:
            wanted = (1.-weight)*desired + weight*self.center.steering
            # V10 halves small requests to calm the network. The measured
            # centre is already smooth, so undo exactly that attenuation.
            size = abs(wanted)
            gain = 2.*size if size <= .09 else math.sqrt(.36*size) if size < .36 else size
            damped = math.copysign(gain, wanted)
            desired = (1.-weight)*desired + weight*damped
        # Edge avoidance and sign turns follow and keep the last word.
        return v10.Jet5LaneAssist.adjust(self, desired, previous, tau)
