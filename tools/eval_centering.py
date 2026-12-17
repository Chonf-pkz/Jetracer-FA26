#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Check runtime/lidar_centering.py against a saved F2 map, offline (laptop, no ROS, no car).

Scans are ray-cast from the saved occupancy grid, so the walls are the real ones LiDAR drew
on the sa ban (cells that are occupied or unknown count as walls; the grid is 5 cm).

1. open loop: put the car on every Nth pose of the recorded path, build the scan, run the
   centering code, compare its measured offset with perpendicular distances read straight from
   the map, and check that the steering points back towards the road centre.
2. closed loop (--simulate): a kinematic car drives on the map with the centring follower or the
   plain gap follower. The steering-to-turn-rate model is an ASSUMPTION (--yaw-gain, --min-radius):
   the car's real turning radius is not measured. Use it to compare the two followers, not as a
   prediction of the car.

Not a result on the car. Usage: python tools/eval_centering.py tools/f2_recorded_map.json --simulate
"""
from __future__ import division, print_function

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from runtime import gap_follow, lidar_centering  # noqa: E402
from runtime.smartcity_saved_map import SavedGrid  # noqa: E402

BEAMS = 360
RANGE_MIN, RANGE_MAX, STEP_M = 0.15, 4.0, 0.02
DT = 0.125  # 8 Hz scans


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))] if ordered else float("nan")


class World(object):
    def __init__(self, grid):
        self.grid = grid

    def solid(self, x, y):
        index = self.grid.cell(x, y)
        return index is None or self.grid.cells[index] > 35

    def ray(self, x, y, angle, limit=RANGE_MAX):
        c, s = math.cos(angle), math.sin(angle)
        distance = STEP_M
        while distance < limit:
            if self.solid(x + distance * c, y + distance * s):
                return distance
            distance += STEP_M
        return float("inf")

    def scan(self, x, y, yaw, lidar_yaw_deg):
        increment = 2 * math.pi / BEAMS
        offset = yaw + math.radians(lidar_yaw_deg)
        ranges = [self.ray(x, y, offset - math.pi + i * increment) for i in range(BEAMS)]
        return -math.pi, increment, ranges

    def sides(self, x, y, yaw):
        """True perpendicular distances to the walls on the left and right of the car."""
        return self.ray(x, y, yaw + math.pi / 2, 1.5), self.ray(x, y, yaw - math.pi / 2, 1.5)

    def touching(self, x, y, radius):
        return any(self.solid(x + radius * math.cos(a), y + radius * math.sin(a))
                   for a in [k * math.pi / 4 for k in range(8)]) or self.solid(x, y)


def path_yaws(path, span=8):
    yaws = []
    for i in range(len(path)):
        a, b = path[max(0, i - span)], path[min(len(path) - 1, i + span)]
        yaws.append(math.atan2(b[1] - a[1], b[0] - a[0]))
    return yaws


def new_follower(config, centering):
    gap = gap_follow.GapFollower(config)
    return lidar_centering.CenteringFollower(gap) if centering else gap


def open_loop(world, path, config, every):
    yaws = path_yaws(path)
    follower = new_follower(config, True)
    modes, errors, agree, disagree, offsets = {}, [], 0, 0, []
    for i in range(0, len(path), every):
        x, y = path[i]
        if world.solid(x, y):
            continue
        left, right = world.sides(x, y, yaws[i])
        if math.isinf(left) or math.isinf(right):
            continue
        truth = (left - right) / 2.0  # + means the road centre is to the left of the car
        offsets.append(abs(truth))
        angle_min, increment, ranges = world.scan(x, y, yaws[i], config["lidar_yaw_deg"])
        follower.previous = 0.0
        decision = follower.decide(angle_min, increment, ranges, RANGE_MIN, RANGE_MAX)
        mode = decision["center_mode"]
        modes[mode] = modes.get(mode, 0) + 1
        if mode == "both":
            errors.append(abs(decision["center_offset_m"] - truth))
        if mode in ("both", "left", "right") and abs(truth) > 0.08:
            if decision["angular"] * truth > 0:
                agree += 1
            else:
                disagree += 1
    return modes, errors, agree, disagree, offsets


def coverage(world, trail, radius=0.25):
    """Share of the map's free cells that lie within ``radius`` of the driven trail (a sa ban coverage proxy)."""
    grid = world.grid
    visited = set()
    reach = int(radius / grid.resolution)
    for x, y in trail:
        index = grid.cell(x, y)
        if index is None:
            continue
        row, col = divmod(index, grid.width)
        for dr in range(-reach, reach + 1):
            for dc in range(-reach, reach + 1):
                if dr * dr + dc * dc <= reach * reach:
                    r, c = row + dr, col + dc
                    if 0 <= r < grid.height and 0 <= c < grid.width:
                        visited.add(r * grid.width + c)
    free = [i for i in range(grid.width * grid.height) if grid.cells[i] <= 35]
    return sum(1 for i in free if i in visited) / len(free) if free else float("nan")


def simulate(world, path, config, centering, args):
    follower = new_follower(config, centering)
    yaws = path_yaws(path)
    x, y, yaw = path[args.start][0], path[args.start][1], yaws[args.start]
    travelled, stopped, deviations, reasons = 0.0, 0, [], {}
    outcome = "time_limit"
    trail = []
    for _ in range(int(args.seconds / DT)):
        if world.touching(x, y, config["car_half_width_m"]):
            outcome = "touched_wall"
            break
        angle_min, increment, ranges = world.scan(x, y, yaw, config["lidar_yaw_deg"])
        decision = follower.decide(angle_min, increment, ranges, RANGE_MIN, RANGE_MAX)
        reasons[decision["reason"]] = reasons.get(decision["reason"], 0) + 1
        left, right = world.sides(x, y, yaw)
        if not (math.isinf(left) or math.isinf(right)):
            deviations.append(abs(left - right) / 2.0)
        speed, steer = decision["linear"], decision["angular"]
        stopped = stopped + 1 if decision["state"] == "stop" or speed == 0.0 else 0
        if stopped >= 16:
            outcome = "stopped:" + decision["reason"]
            break
        rate = max(-speed / args.min_radius, min(speed / args.min_radius, steer * args.yaw_gain))
        yaw += rate * DT
        x += speed * math.cos(yaw) * DT
        y += speed * math.sin(yaw) * DT
        travelled += speed * DT
        trail.append((x, y))
    return outcome, travelled, deviations, reasons, coverage(world, trail)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("map", help="JSON with grid and path, e.g. tools/f2_recorded_map.json")
    parser.add_argument("--config", default=os.path.join(os.path.dirname(HERE), "configs", "smartcity_gap.json"))
    parser.add_argument("--every", type=int, default=6, help="open loop: use every Nth pose of the path")
    parser.add_argument("--simulate", action="store_true", help="also run the closed-loop comparison")
    parser.add_argument("--start", type=int, default=0, help="path index where the simulated car starts")
    parser.add_argument("--seconds", type=float, default=240.0)
    parser.add_argument("--yaw-gain", type=float, default=1.0, help="ASSUMED turn rate (rad/s) per unit angular")
    parser.add_argument("--min-radius", type=float, default=0.40, help="ASSUMED tightest turn radius, m")
    args = parser.parse_args(argv)

    with open(args.map) as stream:
        document = json.load(stream)
    world = World(SavedGrid(document["grid"]))
    path = [tuple(point) for point in document["path"]]
    config = gap_follow.load_config(args.config)

    modes, errors, agree, disagree, offsets = open_loop(world, path, config, args.every)
    total = sum(modes.values())
    print("OPEN LOOP on {} poses of the recorded path (map: {})".format(total, document.get("source", "?")))
    print("  how far the recorded path was from the road centre (map truth): median {:.2f} m, p90 {:.2f} m".format(
        percentile(offsets, 0.5), percentile(offsets, 0.9)))
    print("  walls seen by the centring code: " + ", ".join(
        "{} {:.0f}%".format(name, 100.0 * count / total) for name, count in sorted(modes.items())))
    if errors:
        print("  offset error where both walls are seen (n={}): median {:.3f} m, p90 {:.3f} m".format(
            len(errors), percentile(errors, 0.5), percentile(errors, 0.9)))
    if agree + disagree:
        print("  steering points back to the centre: {}/{} poses that were more than 8 cm off".format(
            agree, agree + disagree))
    if args.simulate:
        print("CLOSED LOOP (assumed turn model: yaw rate = {:g} x angular, radius >= {:g} m)".format(
            args.yaw_gain, args.min_radius))
        for name, centering in (("gap only", False), ("centering", True)):
            outcome, travelled, deviations, reasons, covered = simulate(world, path, config, centering, args)
            print("  {:10s} {:5.1f} m driven, ended: {}; off-centre median {:.2f} m, p90 {:.2f} m, max {:.2f} m; "
                  "free map cells visited {:.0f}%".format(
                      name, travelled, outcome, percentile(deviations, 0.5), percentile(deviations, 0.9),
                      max(deviations) if deviations else float("nan"), 100.0 * covered))
            print("             reasons: " + ", ".join(
                "{} {}".format(k, v) for k, v in sorted(reasons.items(), key=lambda kv: -kv[1])[:6]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
