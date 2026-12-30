"""Drive past an obstacle that leaves a gap little wider than the car, with a gentle S-bend. Python 3.6 and numpy.

tools/lidar_drive.py plans "straight on, then one turn" with 3 cm to spare on each side. That refuses a 28 cm gap beside
a box in the 40 cm road, because the car first has to move about 5 cm sideways. Here a fixed set of S-bends is checked
against the LiDAR points at every sweep, so an error in one step is corrected in the next.

Used for Bai 3 only (runtime/jet5_decide.py). SIMULATED ONLY, never run on the car.
"""
import math

import numpy as np

from runtime.obstacle_avoidance import scan_points

NOSE_M, TAIL_M, HALF_M = 0.13, 0.157, 0.09  # from the LiDAR centre, configs/vehicle_geometry.json
AXLE_M = 0.135         # rear axle behind the LiDAR
RADII_M = (0.45, 0.7, 1.2, 2.5)
WAYS_M = (0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35)
FAR_M = 1.25           # an S-bend must stay free for this long
NEAR_M = 0.75          # or this long, when the choice is between that and stopping: two boxes, one after the other
STEP_M = 0.04
MIN_CLEAR_M = 0.022    # on each side; the LiDAR's noise and one step of delay eat about 1.5 cm
KEEP_CLEAR_M = 0.015   # enough to finish what was begun
GOOD_CLEAR_M = 0.08    # more than this is not worth a sharper bend; with 0.05 at 0.3 m/s a badly steering car hit a corner
OPEN_SPEED_MPS, SPEED_MPS, TIGHT_SPEED_MPS = 0.35, 0.22, 0.15  # by the clearance found
CELL_M = 0.02
X_M, Y_M = (-0.30, 1.50), (-0.60, 0.60)


def body_distance(x, y):
    """Distance of points (car frame) from the car's outline; 0 inside."""
    dx = np.maximum(np.maximum(x - NOSE_M, -TAIL_M - x), 0.0)
    return np.hypot(dx, np.maximum(np.abs(y) - HALF_M, 0.0))


def poses(bend, first, second):
    """LiDAR x, y, heading along: ``first`` metres on ``bend``, ``second`` metres on the opposite bend, then straight."""
    ax, ay, yaw, out, way = -AXLE_M, 0.0, 0.0, [], 0.0
    while way < FAR_M:
        out.append((ax + AXLE_M * math.cos(yaw), ay + AXLE_M * math.sin(yaw), yaw))
        middle = way + STEP_M / 2
        turn = STEP_M * (bend if middle < first else -bend if middle < first + second else 0.0)
        ax += STEP_M * math.cos(yaw + turn / 2)
        ay += STEP_M * math.sin(yaw + turn / 2)
        yaw += turn
        way += STEP_M
    return np.array(out)


def clearance(path, x, y):
    """Smallest distance of each point from the car anywhere on the path."""
    c, s = np.cos(path[:, 2:3]), np.sin(path[:, 2:3])
    dx, dy = x[None] - path[:, 0:1], y[None] - path[:, 1:2]
    return body_distance(dx * c + dy * s, dy * c - dx * s).min(axis=0)


class Bends(object):
    """All S-bends, with the clearance of every 2 cm cell of the floor worked out beforehand."""

    def __init__(self):
        self.nx, self.ny = (int(round((high - low) / CELL_M)) for low, high in (X_M, Y_M))
        gx, gy = np.meshgrid(X_M[0] + CELL_M * (np.arange(self.nx) + 0.5), Y_M[0] + CELL_M * (np.arange(self.ny) + 0.5),
                             indexing="ij")
        gx, gy = gx.ravel().astype(np.float32), gy.ravel().astype(np.float32)
        self.bend, self.paths = [0.0], [poses(0.0, 0.0, 0.0)]
        for radius in RADII_M:
            for first in WAYS_M:
                for second in (0.0,) + WAYS_M:
                    if abs(first - second) / radius <= math.radians(25):
                        self.bend.append(1.0 / radius)
                        self.paths.append(poses(1.0 / radius, first, second))
        cut = self.cut = int(round(NEAR_M / STEP_M))
        near = [clearance(path[:cut].astype(np.float32), gx, gy) for path in self.paths]
        far = [np.minimum(row, clearance(path[cut:].astype(np.float32), gx, gy)) for row, path in zip(near, self.paths)]
        self.paths += [path * (1.0, -1.0, -1.0) for path in self.paths[1:]]
        self.bend = np.array(self.bend + [-b for b in self.bend[1:]])
        self.end_yaw = np.array([path[-1, 2] for path in self.paths])
        # the same bends to the right: mirror
        self.near, self.far = (np.array(rows + [row.reshape(self.nx, self.ny)[:, ::-1].ravel() for row in rows[1:]],
                                        np.float32) for rows in (near, far))

    def best(self, points, side=0.0, least=MIN_CLEAR_M, short=False):
        """(curvature to steer now, clearance) of the best bend, or None."""
        p = np.array(points, np.float64).reshape(-1, 2)
        ix, iy = np.floor((p[:, 0] - X_M[0]) / CELL_M).astype(int), np.floor((p[:, 1] - Y_M[0]) / CELL_M).astype(int)
        near = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        if not near.any():
            return 0.0, GOOD_CLEAR_M
        p = p[near]
        rough = (self.near if short else self.far)[:, np.unique(ix[near] * self.ny + iy[near])].min(axis=1)
        choice = None
        for i in np.argsort(-self._score(rough, side))[:12]:
            clear = float(clearance(self.paths[i][:self.cut if short else None], p[:, 0], p[:, 1]).min())  # the cells are only good to a centimetre
            score = self._score(np.array([clear]), side, i)[0]
            if clear >= least and (choice is None or score > choice[0]):
                choice = score, float(self.bend[i]), clear
        return None if choice is None else choice[1:]

    def _score(self, clear, side, index=slice(None)):
        bend = self.bend[index]
        return (np.minimum(clear, GOOD_CLEAR_M) - 0.004 * np.abs(bend) - 0.01 * np.abs(self.end_yaw[index])
                - 0.004 * (bend * side < 0))


class NarrowGap(object):
    """Follower between lidar_drive's Eyes and its WayOut. Speaks up only when ``base`` wants to stop or to turn away."""

    def __init__(self, base, bends=None):
        self.base, self.bends = base, bends or Bends()
        self.side, self.active = 0.0, 0

    @property
    def config(self):
        return self.base.config

    def reset(self):
        self.side, self.active = 0.0, 0
        self.base.reset()

    def lost_scan(self):
        self.side, self.active = 0.0, 0
        return self.base.lost_scan()

    def decide(self, *args, **kwargs):
        decision = self.base.decide(*args, **kwargs)
        self.active = max(0, self.active - 1)
        if decision["reason"] != "obstacle_too_close" and not decision["reason"].startswith("arc_"):
            return decision
        points, _ = scan_points(*(args[:5] + (self.config,)))
        least = KEEP_CLEAR_M if self.active else MIN_CLEAR_M
        best, way = self.bends.best(points, self.side, least), FAR_M
        if best is None and decision["linear"] <= 0.0:
            best, way = self.bends.best(points, self.side, least, short=True), NEAR_M
        if best is None:
            return decision
        curvature, clear = best
        self.side, self.active = curvature, 8
        speed = TIGHT_SPEED_MPS if clear < 0.04 or way == NEAR_M else SPEED_MPS if clear < GOOD_CLEAR_M else OPEN_SPEED_MPS
        speed = min(self.config["cruise_speed"], speed)
        return dict(decision, state="slow", reason="arc_narrow", linear=speed, angular=speed * curvature, heading_deg=0.0,
                    plan_way_m=way, narrow_clear_m=round(clear, 3))
