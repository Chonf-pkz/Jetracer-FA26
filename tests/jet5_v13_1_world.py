"""V13 course with signs painted into the picture. No order is ever handed over.

Whatever the guide knows about a sign it has read from the pixels, as on the car.
"""
import math

import cv2
import numpy as np

import jet5_v13_world as base
from jet5_v13_world import CFG, CROSS, OUTER, TEE, World  # noqa: F401
from runtime.jet5_lane_v13_1 import Jet5LaneAssistV13_1
from runtime.jet5_turn_v12 import Pose  # noqa: F401


BLUE, WHITE = (190, 95, 25), (232, 232, 232)
SHAPES = {
"left": [[(16, 18.5), (14, 18.5), (14, 8.2), (9.5, 8.2), (9.5, 9.7), (5, 7), (9.5, 5.1),
              (9.5, 5.8), (16, 5.8)]],
    "straight": [[(10.8, 18.5), (10.8, 9), (8, 9), (12, 4), (16, 9), (13.2, 9), (13.2, 18.5)]],
}
SHAPES["right"] = [[(24-x, y) for x, y in SHAPES["left"][0]]]


def paint(image, kind, x, y, h):
    """A disk of h pixels. no_entry looks like the one in jet5_v12_world."""
    color = (45, 45, 205) if kind == "no_entry" else BLUE
    cv2.circle(image, (int(16*x), int(16*y)), int(8*h), color, -1, cv2.LINE_AA, 4)
    if kind == "no_entry":
        cv2.rectangle(image, (int(x-.40*h), int(y-.09*h)), (int(x+.40*h), int(y+.09*h)), WHITE, -1)
        return
    for shape in SHAPES[kind]:
        q = np.array([(x+(a/24.-.5)*h, y+(b/24.-.5)*h) for a, b in shape])
        cv2.fillPoly(image, [np.round(16*q).astype(np.int32)], WHITE, cv2.LINE_AA, 4)


class SignWorld(World):
    """signs: (kind, x, y) on the floor, x and y in the turn frame."""
    def __init__(self, place, side=1, signs=(), zebra=None):
        World.__init__(self, place, side)
        self.signs = signs
        self.zebra, self.light = zebra, ""     # Near edge of a crosswalk, colour of its lamp.
        if zebra is not None:
            self.floor += [(WHITE, x-.02, x+.02, zebra, zebra+.12)
                           for x in np.arange(-place.road+.05, -.03, .10)]
        self.last = None

    def frame(self, pose):
        image = World.frame(self, pose)
        s, c = math.sin(pose.psi), math.cos(pose.psi)
        for kind, x, y in self.signs:
            px, py = x-pose.x-.17*s, y-pose.y-.17*c
            right, ahead = px*c-py*s, px*s+py*c
            if ahead > .15:
                u, v = self._pixel(right, .125, ahead)
                paint(image, kind, float(u) if self.side > 0 else 639-float(u), float(v),
                      CFG["sign_px_m"]/ahead)
        if self.light:
            ahead = self.zebra-pose.y-.17+.37
            size = 18./max(.1, ahead)
            color = (40, 40, 235) if self.light == "red" else (70, 225, 60)
            cv2.circle(image, (380, int(163-4.2*size)), int(size/2), color, -1, cv2.LINE_AA)
        self.last = image
        return image


def drive(world, pose, make=Jet5LaneAssistV13_1, **options):
    """The closed loop of V13, with another assist and without any order."""
    saved = base.Jet5LaneAssistV13
    base.Jet5LaneAssistV13 = make
    try:
        return base.drive(world, pose, 13, order_y=99., **options)
    finally:
        base.Jet5LaneAssistV13 = saved
