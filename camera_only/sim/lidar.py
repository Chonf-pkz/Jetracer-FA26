"""Planar LiDAR in the 3D scene: whatever crosses the scan plane is seen, lower things are not."""
import math

import numpy as np

BINS = 360


def slice_faces(faces, height):
    """Segments (x1, y1, x2, y2) where the scene's flat faces cross the plane z = height."""
    out = []
    for face in faces:
        v = np.asarray(face.vertices, float)
        above = v[:, 2] > height
        if above.all() or not above.any():
            continue
        cut = []
        for i in np.flatnonzero(above != np.roll(above, -1)):
            a, b = v[i], v[(i + 1) % len(v)]
            cut.append((a + (b - a) * (height - a[2]) / (b[2] - a[2]))[:2])
        if len(cut) == 2:
            out.append(np.r_[cut[0], cut[1]])
    return np.array(out).reshape(-1, 4)


class Lidar:
    """RPLIDAR A1 as tools/lidar_drive.SweepParser delivers it: bin i is heading i degrees, + to the left."""

    def __init__(self, scene, settings, range_min=.15, range_max=12.):
        self.cfg = settings
        self.range_min, self.range_max = range_min, range_max
        self.update(scene)

    def update(self, scene):
        self.segments = slice_faces(scene.faces, self.cfg["height_m"])

    def scan(self, before, after, rng):
        """``before`` and ``after`` are (x, y, yaw) of the rear axle at both ends of the sweep: the car moves while
        the sensor turns, so the picture is slightly skewed as on the car."""
        bins = np.arange(BINS)
        part = ((-bins) % BINS) / BINS  # the sensor turns clockwise, starting ahead
        yaw = before[2] + (after[2] - before[2]) * part
        ahead = self.cfg["ahead_of_rear_axle_m"]
        ox = before[0] + (after[0] - before[0]) * part + ahead * np.cos(yaw)
        oy = before[1] + (after[1] - before[1]) * part + ahead * np.sin(yaw)
        angle = yaw - np.radians(bins)  # the world's yaw grows clockwise (y down)
        ranges = np.full(BINS, math.inf)
        for part in np.split(np.arange(BINS), 12) if len(self.segments) else ():  # small arrays are much faster
            dx, dy = np.cos(angle[part])[:, None], np.sin(angle[part])[:, None]
            x1, y1, x2, y2 = self.segments.T
            ex, ey = x2 - x1, y2 - y1
            rx, ry = x1 - ox[part, None], y1 - oy[part, None]
            d = dx * ey - dy * ex
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (rx * ey - ry * ex) / d
                u = (rx * dy - ry * dx) / d
            t[~((t > 0) & (u >= 0) & (u <= 1))] = math.inf
            ranges[part] = t.min(axis=1)
        ranges = ranges + rng.normal(0., self.cfg["noise_m"], BINS)
        ranges[(rng.random(BINS) < self.cfg["missing"]) | ~(ranges >= self.range_min)
               | (ranges > self.range_max)] = math.inf
        return ranges.tolist()
