"""Jet5 V12 = V11 + corner lock, late wide turn, no-entry sign, own reverse.

V10 and V11 modules are imported unchanged. Every addition has its own switch
in jet5_v12.json (or the JET5_V12_CONFIG file). V11 keeps jet5_v11.json.
"""
import json
import math
import os
from pathlib import Path

from . import jet5_lane as v10
from . import jet5_lane_v11 as v11
from .jet5_center_v11 import RoadCenter
from .jet5_guide_v12 import SignGuideV12
from .jet5_light_v11 import LightGate


ASSIST_VERSION = 12
JET5_LANE_SHA256 = v10.JET5_LANE_SHA256
CONFIG = Path(__file__).with_name("jet5_v12.json")
LIMITS = {"reverse_throttle": .10, "reverse_limit": 2, "reverse_max_m": .30, "reverse_max_s": 2.5,
          "turn_steer": .85}


def load_config(path=None):
    path = Path(path or os.environ.get("JET5_V12_CONFIG") or CONFIG)
    default = json.loads(CONFIG.read_text(encoding="utf-8"))
    cfg = dict(default, **json.loads(path.read_text(encoding="utf-8")))
    unknown = sorted(set(cfg)-set(default))
    if unknown:
        raise ValueError("jet5_v12.json: không rõ tham số " + ", ".join(unknown))
    for key, value in cfg.items():
        switch = isinstance(default[key], bool)
        ok = isinstance(value, bool) if switch else (
            isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
            and (value > 0 or key == "lens_k1" or value == 0 and key in (
                "paint_tolerance_m", "wide_inner_m", "wide_outer_m", "reverse_limit")))
        if not ok or value > LIMITS.get(key, float("inf")):
            raise ValueError("jet5_v12.json: giá trị sai ở " + key)
    if cfg["neutral_s"] < .65:
        raise ValueError("jet5_v12.json: neutral_s phải từ 0.65 giây")
    return cfg


class WideCenter(RoadCenter):
    """V11 centre with a target that can move to the outside of a turn."""
    shift = 0.

    def _pursuit(self, center):
        return RoadCenter._pursuit(self, center._replace(x=center.x+self.shift))


class LightGateV12(LightGate):
    """The outer road has no lamps: a red box beside it must not hold the car."""
    outer_seen = near_red = None
    outer_filter = lost_hold = True

    def update(self, frame, stamp, horizon=None, turning=False, two_way=False):
        if two_way:
            self.outer_seen = stamp
        return LightGate.update(self, frame, stamp, horizon, turning, two_way)

    def _decide(self, stamp, turning):
        was = self.state
        LightGate._decide(self, stamp, turning)
        if (self.outer_filter and self.reason == "stop_red_close" and was != "hold" and self.outer_seen is not None
                and stamp-self.outer_seen < 2.):
            self._set("idle", "red_outer_road", slow=True)
        self._keep_lost_red(stamp, was, turning)

    def _keep_lost_red(self, stamp, was, turning):
        """A red read all the way to the crosswalk stays red when it is lost.

        V11 went back to "no light" after lamp_lost_s and could drive on.
        """
        if self.reason == "red_ahead" and self.reds >= 5:
            self.near_red = stamp
        if (self.lost_hold and was == "approach" and self.state == "idle" and not self.color
                and not turning and self.near_red is not None and stamp-self.near_red < 1.
                and self.zebra is not None and self.zebra.distance <= self.cfg["stop_distance_m"]+.10):
            self._set("hold", "stop_red_lost", hold=True)


class Jet5LaneAssistV12(v11.Jet5LaneAssistV11):
    def __init__(self, follow_signs=False, config=None, base=None):
        v11.Jet5LaneAssistV11.__init__(self, follow_signs, base)
        self.v12 = config or load_config()
        self.center = WideCenter(self.cfg)
        self.light = LightGateV12(self.cfg)
        self.light.outer_filter = self.v12["outer_red_filter_enabled"]
        self.light.lost_hold = self.v12["red_lost_hold_enabled"]
        # Lock, timing and reverse belong together; without them V11 remains.
        self.planned = follow_signs and self.v12["corner_lock_enabled"] and self.v12["late_turn_enabled"]
        if self.planned:
            self.signs = SignGuideV12(self.v12, self.center)

    @property
    def gear(self):
        """1 forward, 0 neutral, -1 slow reverse. A red light keeps neutral."""
        if not self.planned or self.stop_reason or self.light_hold:
            return 0 if self.stop_reason or self.light_hold else 1
        return self.signs.gear

    @property
    def turning_locked(self):
        return self.planned and self.signs.driver is not None

    @property
    def slow(self):
        # Restart from the lowest speed after a reverse.
        return v11.Jet5LaneAssistV11.slow.fget(self) or (
            self.turning_locked and (self.gear < 1 or self.signs.driver.reverses > 0))

    def observe(self, frame, stamp):
        if self.planned:
            wanted = self.signs.wide_offset
            self.center.shift += max(-.004, min(.004, wanted-self.center.shift))
        return v11.Jet5LaneAssistV11.observe(self, frame, stamp)

    def adjust(self, desired, previous, tau):
        if self.turning_locked and self.signs.driver.mode in ("brake", "reverse", "settle"):
            # Edge avoidance assumes forward motion. Reversing it is wrong.
            return self.signs.request or 0., min(tau, .065)
        return v11.Jet5LaneAssistV11.adjust(self, desired, previous, tau)

    def report(self):
        if self.planned:
            return dict(self.signs.report(), wide_shift_m=self.center.shift, gear=self.gear)
        return {}
