"""Jet5 V13.1 = V13 with the guide that survives a no-entry sign."""
from .jet5_guide_v13_1 import SignGuideV13_1
from .jet5_lane_v13 import JET5_LANE_SHA256, Jet5LaneAssistV13, load_config  # noqa: F401


ASSIST_VERSION = "13.1"


class Jet5LaneAssistV13_1(Jet5LaneAssistV13):
    def __init__(self, follow_signs=False, config=None, base=None, search=None):
        Jet5LaneAssistV13.__init__(self, follow_signs, config, base, search)
        if self.searching:
            self.signs = SignGuideV13_1(dict(self.v12, **self.v13), self.center)
