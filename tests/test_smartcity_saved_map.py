import base64
import json
import math

import pytest

from runtime.smartcity_saved_map import (
    SavedGrid, ScanMatcher, compose, load_registration, load_saved_map, make_saved_map, registration,
)


def board(*, symmetric=False):
    width, height = 150, 100
    cells = bytearray(width*height)
    for row in range(height):
        for column in range(width):
            boundary = row in (3, height-4) or (not symmetric and column in (3, width-4))
            obstacles = not symmetric and ((28 <= column <= 31 and 15 <= row <= 47) or
                                           (70 <= column <= 84 and 74 <= row <= 82))
            if boundary or obstacles:
                cells[row*width+column] = 100
    return SavedGrid({"width": width, "height": height, "resolution": 0.05, "origin": [0, 0, 0],
                      "cells": base64.b64encode(cells).decode("ascii")})


def raycast(grid, pose):
    x, y, yaw = pose
    result = []
    for degrees in range(-180, 180, 4):
        angle = math.radians(degrees)
        c, s = math.cos(yaw+angle), math.sin(yaw+angle)
        for step in range(8, 178):
            radius = 0.022*step
            cell = grid.cell(x+radius*c, y+radius*s)
            if cell is None:
                break
            if grid.cells[cell] >= 65:
                result.append((radius*math.cos(angle), radius*math.sin(angle)))
                break
    return result


def test_relocalizes_a_scan_and_keeps_the_saved_route_after_ros_restart(tmp_path):
    grid = board()
    truth = (2.39, 2.81, 0.41)
    match, quality = ScanMatcher(grid).match(raycast(grid, truth), (2.62, 2.71, 0.25))
    assert match == pytest.approx(truth, abs=0.10)
    assert quality["score"] > quality["alternative_score"]
    bundle = tmp_path / "map.json"
    bundle.write_text(json.dumps(make_saved_map(grid.document, [(2.4, 2.8), (4, 2)])), encoding="utf-8")
    saved_grid, points = load_saved_map(bundle)
    assert saved_grid.map_id == grid.map_id and points[1] == (4, 2)

    live_pose = (0.12, -0.08, -0.20)
    path = tmp_path / "registration.json"
    path.write_text(json.dumps(registration(grid, "new-run", "gmapping", live_pose, match, quality)),
                    encoding="utf-8")
    transform = load_registration(path, saved_grid, "new-run", "gmapping")
    assert compose(transform, live_pose) == pytest.approx(match)
    with pytest.raises(ValueError, match="saved_map_relocalize"):
        load_registration(path, saved_grid, "another-run", "gmapping")
    with pytest.raises(ValueError, match="saved_map_relocalize"):
        load_registration(path, saved_grid, "new-run", "new-gmapping")


def test_refuses_confident_looking_but_unconstrained_corridor():
    grid = board(symmetric=True)
    truth = (3.75, 2.47, 0)
    with pytest.raises(ValueError, match="ambiguous"):
        ScanMatcher(grid).match(raycast(grid, truth), truth)
