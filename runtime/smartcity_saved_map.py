"""Saved F2 map/route pairs and seeded 2-D LiDAR registration (Python 2.7/3)."""

from __future__ import division

import base64
import hashlib
import io
import itertools
import json
import math

from runtime.obstacle_avoidance import _is_number
from runtime.smartcity_route import route_points


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(parent, child):
    x, y, angle = parent
    dx, dy, turn = child
    c, s = math.cos(angle), math.sin(angle)
    return x + c*dx - s*dy, y + s*dx + c*dy, wrap(angle + turn)


def inverse(pose):
    x, y, angle = pose
    c, s = math.cos(angle), math.sin(angle)
    return -c*x - s*y, s*x - c*y, -angle


def pose_tuple(values):
    if not isinstance(values, (list, tuple)) or len(values) != 3 or not all(map(_is_number, values)):
        raise ValueError("expected finite [x_m, y_m, yaw_rad]")
    return tuple(values)


def read_json(path):
    with io.open(path, encoding="utf-8") as stream:
        return json.load(stream)


class SavedGrid(object):
    def __init__(self, grid):
        self.width, self.height = grid["width"], grid["height"]
        self.resolution = grid["resolution"]
        self.origin = pose_tuple(grid["origin"])
        if (not isinstance(self.width, int) or not isinstance(self.height, int) or
                min(self.width, self.height) <= 0 or self.width*self.height > 4_000_000 or
                not _is_number(self.resolution) or self.resolution <= 0):
            raise ValueError("invalid saved grid geometry")
        encoded = grid["cells"].encode("ascii")
        self.cells = bytearray(base64.b64decode(encoded))
        if len(self.cells) != self.width*self.height or base64.b64encode(self.cells) != encoded:
            raise ValueError("saved grid cells do not match grid geometry")
        self.document = {"width": self.width, "height": self.height, "resolution": float(self.resolution),
                         "origin": list(map(float, self.origin)), "cells": encoded.decode("ascii")}
        canonical = json.dumps(self.document, sort_keys=True, separators=(",", ":")).encode("ascii")
        self.map_id = hashlib.sha256(canonical).hexdigest()
        self._cos, self._sin = math.cos(self.origin[2]), math.sin(self.origin[2])

    def cell(self, x, y):
        x, y = x - self.origin[0], y - self.origin[1]
        col = int(math.floor((self._cos*x + self._sin*y)/self.resolution))
        row = int(math.floor((-self._sin*x + self._cos*y)/self.resolution))
        if 0 <= col < self.width and 0 <= row < self.height:
            return row*self.width + col
        return None

    def free(self, x, y):
        index = self.cell(x, y)
        return index is not None and self.cells[index] <= 35


def make_saved_map(grid, points):
    grid = SavedGrid(grid)
    points = route_points({"points": points})
    return {"schema_version": 1, "frame": "map", "map_id": grid.map_id,
            "grid": grid.document, "points": points}


def load_saved_map(path):
    document = read_json(path)
    if not isinstance(document, dict) or document.get("schema_version") != 1 or document.get("frame") != "map":
        raise ValueError("unsupported F2 saved map format")
    grid = SavedGrid(document["grid"])
    if document.get("map_id") != grid.map_id:
        raise ValueError("saved map identity does not match its cells")
    return grid, route_points(document)


def scan_returns(angle_min, increment, ranges, range_min, range_max, mount):
    """Return a bounded, evenly spaced sample of LiDAR endpoints in base_footprint."""
    x, y, yaw = pose_tuple(mount)
    beams = []
    for index, radius in enumerate(ranges):
        radius = float(radius)
        if _is_number(radius) and max(0.16, range_min) <= radius < min(5.0, range_max):
            theta = angle_min + index*increment + yaw
            beams.append((x + radius*math.cos(theta), y + radius*math.sin(theta)))
    if len(beams) > 96:
        beams = [beams[i*len(beams)//96] for i in range(96)]
    return beams


class ScanMatcher(object):
    """Local correlative search around a user-provided approximate stationary pose."""

    def __init__(self, grid):
        self.grid = grid
        self.field = bytearray(len(grid.cells))
        radius = min(6, max(1, int(math.ceil(0.14/grid.resolution))))
        offsets = [(dx, dy, int(100*math.exp(-0.5*(math.hypot(dx, dy)*grid.resolution/0.07)**2)))
                   for dy in range(-radius, radius + 1) for dx in range(-radius, radius + 1)]
        for index, cell in enumerate(grid.cells):
            if not 65 <= cell <= 100:
                continue
            row, col = divmod(index, grid.width)
            for dx, dy, weight in offsets:
                if 0 <= col+dx < grid.width and 0 <= row+dy < grid.height:
                    other = (row + dy)*grid.width + col + dx
                    self.field[other] = max(self.field[other], weight)

    def score(self, endpoints, pose):
        x, y, yaw = pose
        if not self.grid.free(x, y):
            return 0.0
        c, s = math.cos(yaw), math.sin(yaw)
        weight = 0
        for px, py in endpoints:
            index = self.grid.cell(x + c*px - s*py, y + s*px + c*py)
            if index is not None:
                weight += self.field[index]
        return weight/(100.0*len(endpoints))

    def match(self, endpoints, seed):
        if len(endpoints) < 24:
            raise ValueError("scan_match_too_few_returns")
        sectors = {int((math.atan2(y, x)+math.pi)/(math.pi/4)) % 8 for x, y in endpoints}
        if len(sectors) < 3:
            raise ValueError("scan_match_insufficient_angular_coverage")
        seed = pose_tuple(seed)

        def search(center, offsets, angles):
            for dx, dy, yaw in itertools.product(offsets, offsets, angles):
                pose = (center[0]+dx, center[1]+dy, wrap(center[2]+math.radians(yaw)))
                yield self.score(endpoints, pose), pose

        def separated(left, right):
            return (math.hypot(left[0]-right[0], left[1]-right[1]) >= 0.20 or
                    abs(wrap(left[2]-right[2])) >= math.radians(14))

        coarse = sorted(search(seed, [i*0.09 for i in range(-4, 5)], range(-25, 26, 5)), reverse=True)
        peaks = []
        for score, pose in coarse:
            if score > 0 and all(separated(pose, other) for _, other in peaks):
                peaks.append((score, pose))
                if len(peaks) == 5:
                    break
        fine = [item for _, peak in peaks
                for item in search(peak, [-0.04, -0.02, 0.0, 0.02, 0.04], [-4, -2, 0, 2, 4])]
        if not fine:
            raise ValueError("scan_match_low_score")
        best, pose = max(fine)
        alternative = max([score for score, other in coarse + fine if separated(pose, other)] or [0.0])
        if best < 0.48:
            raise ValueError("scan_match_low_score ({:.2f})".format(best))
        if best - alternative < 0.035:
            raise ValueError("scan_match_ambiguous ({:.2f} vs {:.2f})".format(best, alternative))
        if (max(abs(pose[0]-seed[0]), abs(pose[1]-seed[1])) >= 0.38 or
                abs(wrap(pose[2]-seed[2])) >= math.radians(27)):
            raise ValueError("scan_match_at_search_edge")
        return pose, {"score": best, "alternative_score": alternative, "returns": len(endpoints)}


def registration(grid, run_id, map_source, live_pose, matched_pose, result):
    return {"schema_version": 1, "map_id": grid.map_id, "run_id": run_id, "map_source": map_source,
            "saved_from_live": compose(pose_tuple(matched_pose), inverse(pose_tuple(live_pose))),
            "match": result}


def load_registration(path, grid, run_id, map_source):
    data = read_json(path)
    if (not isinstance(data, dict) or data.get("schema_version") != 1 or data.get("map_id") != grid.map_id or
            not run_id or data.get("run_id") != run_id or data.get("map_source") != map_source):
        raise ValueError("saved_map_relocalize: align this saved map in the current ROS session")
    return pose_tuple(data.get("saved_from_live"))
