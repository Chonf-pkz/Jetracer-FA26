"""Read a lane target and stable sign evidence from successive camera frames."""
from collections import namedtuple
import math

import cv2
import numpy as np


Lane = namedtuple("Lane", "near_x near_y far_x far_y steering")


def lane_target(mask):
    height, width = mask.shape[:2]
    paint = cv2.resize((mask != 0).astype(np.uint8), (320, 240), interpolation=cv2.INTER_AREA)
    paint = cv2.morphologyEx(paint, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    rows = []
    for y in range(132, 196, 4):
        tiles = paint[y - 1:y + 2].max(axis=0)
        left = np.flatnonzero(tiles[:145])
        right = np.flatnonzero(tiles[175:]) + 175
        if not len(left) or not len(right):
            continue
        a, b = int(left[-1]), int(right[0])
        if not 92 <= b - a <= 300:
            continue
        rows.append((y, a, b))
    if len(rows) < 5 or rows[-1][0] - rows[0][0] < 20:
        return None
    data = np.asarray(rows, dtype=np.float32)
    if np.any(np.abs(np.diff(data[:, 1:], axis=0)) > 36):
        return None
    far, near = np.median(data[:3], axis=0), np.median(data[-3:], axis=0)
    if near[2] - near[1] < far[2] - far[1] - 12:
        return None
    far_x, near_x = float(far[1:].mean()), float(near[1:].mean())
    # Positive is a target to the right of the image midpoint.
    turn = (near_x - 160) / 140. + (far_x - near_x) / 100.
    return Lane(round(near_x * width / 320), round(float(near[0]) * height / 240),
                round(far_x * width / 320), round(float(far[0]) * height / 240),
                max(-1., min(1., turn)))


class SignEvidence:
    def __init__(self):
        self.pending = None
        self.count = 0

    def update(self, hits, frame_shape):
        height, width = frame_shape[:2]
        relevant = []
        for hit in hits:
            x0, y0, x1, y1 = hit["bbox"]
            x = (x0 + x1) / (2 * width)
            if not .12 < x < .92 or y1 / height < .43 or y1 - y0 < height * .075:
                continue
            if hit.get("source") not in ("arrow", "color") and hit.get("score", 0) < .38:
                continue
            relevant.append((hit["class"], x, (y0 + y1) / (2 * height)))
        if len(relevant) != 1:
            self.pending = None
            self.count = 0
            return "conflict" if len(relevant) > 1 else None
        name, x, y = relevant[0]
        stable = (self.pending is not None and self.pending[0] == name
                  and math.hypot(self.pending[1] - x, self.pending[2] - y) < .12)
        self.pending = (name, x, y)
        self.count = self.count + 1 if stable else 1
        return name if self.count >= 3 else None
