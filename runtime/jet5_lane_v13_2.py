"""Jet5 V13.2 = V13.1 with the guide corrected on the contest course."""
import json
import math
import os
from pathlib import Path

from .jet5_guide_v13_2 import SignGuideV13_2
from .jet5_lane_v13 import JET5_LANE_SHA256, load_config  # noqa: F401
from .jet5_lane_v13_1 import Jet5LaneAssistV13_1


ASSIST_VERSION = "13.2"
CONFIG = Path(__file__).with_name("jet5_v13_2.json")


def load_course(path=None):
    path = Path(path or os.environ.get("JET5_V13_2_CONFIG") or CONFIG)
    default = json.loads(CONFIG.read_text(encoding="utf-8"))
    cfg = dict(default, **json.loads(path.read_text(encoding="utf-8")))
    unknown = sorted(set(cfg)-set(default))
    if unknown:
        raise ValueError("jet5_v13_2.json: không rõ tham số " + ", ".join(unknown))
    for key, value in cfg.items():
        switch = isinstance(default[key], bool)
        if switch != isinstance(value, bool) or not switch and not (
                isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
            raise ValueError("jet5_v13_2.json: giá trị sai ở " + key)
    return cfg


class Jet5LaneAssistV13_2(Jet5LaneAssistV13_1):
    def __init__(self, follow_signs=False, config=None, base=None, search=None, course=None):
        Jet5LaneAssistV13_1.__init__(self, follow_signs, config, base, search)
        self.v13_2 = dict(load_course(), **(course or {}))
        if self.searching:
            cfg = dict(self.v12, **dict(self.v13, **self.v13_2))
            if cfg["sign_near_corner_enabled"]:
                cfg["sign_beyond_m"] = min(cfg["sign_beyond_m"], cfg["sign_past_corner_m"])
            self.signs = SignGuideV13_2(cfg, self.center)
