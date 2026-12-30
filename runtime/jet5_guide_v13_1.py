"""V13.1 guide = V13 without its two faults at a no-entry sign.

V12 follows a second, left corner while a no-entry sign waits.
1. V13 widened the range it hands to a corner track to three values. That second
   track was still the V12 class, takes two, and raised ValueError in every picture.
2. V13 confirms the right corner later than V12, so the left one could be taken first.
"""
from .jet5_corner_v13 import CornerTrackV13
from .jet5_guide_v13 import SignGuideV13


class LeftTrack(CornerTrackV13):
    """The second track: V12 rules (two values), V13 attributes if it is chosen."""
    second = True

    def update(self, frame, stamp, horizon, wanted=None):
        if self.second and wanted is not None:
            wanted = wanted[:2]
        CornerTrackV13.update(self, frame, stamp, horizon, wanted)


class SignGuideV13_1(SignGuideV13):
    def _read_no_entry(self, frame, stamp):
        before, right = self.other, self.track
        # V13 confirms the right corner some pictures later than V12. The left one
        # must not win that race: it only counts while nothing is seen on the right.
        wait = before is not None and before.locked and (right.z is not None or right.from_far > 0)
        if wait:
            before.locked = False
        SignGuideV13._read_no_entry(self, frame, stamp)
        if wait:
            before.locked = True
        if self.other is not None and self.other is not before:
            self.other = LeftTrack(self.v12)
            self.other.reset(-1)
        elif before is not None and self.track is before:
            before.second = False      # Now the only track: back to V13 rules.

    def _begin_look(self, why, stamp):
        SignGuideV13._begin_look(self, why, stamp)
        if self.other is not None:
            self.other.reset(-1)       # The car moves without this track.
