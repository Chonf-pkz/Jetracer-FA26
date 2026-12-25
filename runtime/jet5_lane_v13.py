"""Jet5 V13 = V12 + searching for the opening a turn sign promises.

V10, V11 and V12 modules and their json files are imported unchanged. With
search_enabled false in jet5_v13.json every decision is the V12 code.
"""
import json
import math
import os
from pathlib import Path

from . import jet5_lane as v10
from . import jet5_lane_v12 as v12
from .jet5_guide_v13 import SignGuideV13


ASSIST_VERSION = 13
JET5_LANE_SHA256 = v10.JET5_LANE_SHA256
CONFIG = Path(__file__).with_name("jet5_v13.json")
LIMITS = {"look_back_m": .35, "look_back_s": 2.5, "look_limit": 3, "look_steer": .60,
          "look_peek_m": .30, "far_tip_max_m": 1.0, "yaw_reckon_s": 2.0, "yaw_reckon_gain": 1.0}


def load_config(path=None):
    path = Path(path or os.environ.get("JET5_V13_CONFIG") or CONFIG)
    default = json.loads(CONFIG.read_text(encoding="utf-8"))
    cfg = dict(default, **json.loads(path.read_text(encoding="utf-8")))
    unknown = sorted(set(cfg)-set(default))
    if unknown:
        raise ValueError("jet5_v13.json: không rõ tham số " + ", ".join(unknown))
    for key, value in cfg.items():
        switch = isinstance(default[key], bool)
        ok = isinstance(value, bool) if switch else (
            isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and value > 0)
        if not ok or value > LIMITS.get(key, float("inf")):
            raise ValueError("jet5_v13.json: giá trị sai ở " + key)
    return cfg


class Jet5LaneAssistV13(v12.Jet5LaneAssistV12):
    def __init__(self, follow_signs=False, config=None, base=None, search=None):
        v12.Jet5LaneAssistV12.__init__(self, follow_signs, config, base)
        self.v13 = search or load_config()
        self.searching = self.planned and self.v13["search_enabled"]
        if self.searching:
            self.signs = SignGuideV13(dict(self.v12, **self.v13), self.center)

    @property
    def look(self):
        return self.signs.look if self.searching else None

    @property
    def slow(self):
        return self.look is not None or v12.Jet5LaneAssistV12.slow.fget(self)

    def adjust(self, desired, previous, tau):
        if self.look is not None and self.look.gear < 1:
            # Edge avoidance assumes forward motion. Reversing it is wrong.
            return self.signs.request or 0., min(tau, .065)
        return v12.Jet5LaneAssistV12.adjust(self, desired, previous, tau)
