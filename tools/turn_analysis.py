#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read tools/turn_test.py logs and work out how the car really turns (laptop; needs numpy).

For every pass it matches each LiDAR scan with the next one (ICP) to get the car's own motion between the two
scans: forward speed and yaw rate. Their ratio is the radius of the circle the LiDAR centre drives on:

    R_lidar = |speed| / |yaw rate|

and the rear axle centre, which is where the textbook turning radius is measured, is on a circle of
R_rear = sqrt(R_lidar^2 - d^2) with d = how far the LiDAR sits ahead of the rear axle (configs/vehicle_geometry.json).
The steering angle of an Ackermann car follows: delta = atan(wheelbase / R_rear).

Reverse steering: the sign of the yaw rate depends on the LiDAR frame (it may be mirrored), so it is never read on
its own. Run a forward pass and a reverse pass with the SAME angular command: if their yaw rates have opposite signs
the car keeps the steering angle when reversing (the usual car); if they have the same sign, /jetracer flips it.

Only what the scans show is reported, and every number carries its spread. A pass is refused when too few scan
pairs fit well. This is a measurement from the LiDAR alone: it has not been checked against a tape measure.

  python tools/turn_analysis.py D:/JetRacer-bags/turntest_*.jsonl
  python tools/turn_analysis.py D:/JetRacer-bags --out configs/vehicle_geometry.json
"""
from __future__ import print_function

import argparse
import glob
import io
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GEOMETRY = os.path.join(HERE, "..", "configs", "vehicle_geometry.json")
MAX_POINT_RANGE_M = 3.0     # far points move a lot per degree of yaw and are noisy
MIN_POINT_RANGE_M = 0.20    # the car's own body and the LiDAR's blind zone
PAIR_STEP = 2               # match scan k with scan k+2: twice the motion, the same scan noise
MIN_PAIRS = 6               # scan pairs a pass needs, after the car has picked up speed
SETTLE_S = 1.0              # skip the first second of a pass: the car is still speeding up
MAX_RMS_M = 0.03            # a scan pair that does not fit this well is dropped
MIN_YAW_RATE = 0.05         # rad/s; below this the pass is a straight line and has no radius
MAX_SPREAD = 0.25           # relative spread (MAD / median) allowed on speed and yaw rate


def scan_points(ranges, angle_min, increment, range_min, range_max):
    values = np.array([np.nan if r is None else float(r) for r in ranges])
    angles = angle_min + increment * np.arange(len(values))
    low, high = max(range_min, MIN_POINT_RANGE_M), min(range_max, MAX_POINT_RANGE_M)
    good = np.isfinite(values) & (values >= low) & (values <= high)
    return np.column_stack((values[good] * np.cos(angles[good]), values[good] * np.sin(angles[good])))


def _normals(points, span=2, max_gap_m=0.15):
    """Unit normal of the scan line at every point, from the points ``span`` before and after it (nan where the
    line is broken: an edge, or a jump to something else)."""
    normals = np.full(points.shape, np.nan)
    if len(points) <= 2 * span:
        return normals
    before, after = points[:-2 * span], points[2 * span:]
    tangent = after - before
    length = np.linalg.norm(tangent, axis=1)
    steps = np.linalg.norm(points[1:] - points[:-1], axis=1)
    worst = np.array([steps[i:i + 2 * span].max() for i in range(len(points) - 2 * span)])
    good = (length > 1e-6) & (worst <= max_gap_m)
    unit = np.zeros_like(tangent)
    unit[good] = tangent[good] / length[good][:, None]
    normals[span:-span][good] = np.column_stack((-unit[good, 1], unit[good, 0]))
    return normals


def icp(source, target, guess=(0.0, 0.0, 0.0), iterations=40, trim=0.8):
    """Move ``source`` onto ``target`` (point-to-line ICP: a point may slide along a wall, only the distance to the
    wall counts). Returns (yaw, tx, ty, rms, kept) for p_target = R(yaw) p_source + t, or None."""
    yaw, tx, ty = guess
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    shift = np.array([tx, ty])
    normals = _normals(target)
    rms, kept = None, 0
    for step in range(iterations):
        moved = source @ rotation.T + shift
        d2 = ((moved[:, None, :] - target[None, :, :]) ** 2).sum(axis=2)
        nearest = d2.argmin(axis=1)
        distance = np.sqrt(d2[np.arange(len(moved)), nearest])
        normal = normals[nearest]
        usable = np.isfinite(normal[:, 0])
        gate = max(0.5 * 0.8 ** step, 0.06)
        order = np.argsort(np.where(usable, distance, np.inf))[:int(len(distance) * trim)]
        order = order[usable[order] & (distance[order] <= gate)]
        if len(order) < 20:
            return None
        m, q, n = moved[order], target[nearest[order]], normal[order]
        residual = ((m - q) * n).sum(axis=1)
        jacobian = np.column_stack((-n[:, 0] * m[:, 1] + n[:, 1] * m[:, 0], n[:, 0], n[:, 1]))
        solution = np.linalg.lstsq(jacobian, -residual, rcond=None)[0]
        c, s = math.cos(solution[0]), math.sin(solution[0])
        delta = np.array([[c, -s], [s, c]])
        rotation, shift = delta @ rotation, delta @ shift + solution[1:]
        rms, kept = float(np.sqrt((residual ** 2).mean())), len(order)
        if abs(solution[0]) < 1e-6 and np.linalg.norm(solution[1:]) < 1e-6:
            break
    return math.atan2(rotation[1, 0], rotation[0, 0]), float(shift[0]), float(shift[1]), rms, kept


def load(path):
    meta, scans, end = None, [], None
    with io.open(path, encoding="utf-8") as stream:
        for line in stream:
            if not line.strip():
                continue
            record = json.loads(line)
            if record["type"] == "meta":
                meta = record
            elif record["type"] == "scan":
                scans.append(record)
            elif record["type"] == "end":
                end = record
    if meta is None:
        raise ValueError("no meta line: not a turn_test log")
    return meta, scans, end


def _spread(values):
    middle = float(np.median(values))
    return float(np.median(np.abs(np.asarray(values) - middle)) / abs(middle)) if middle else float("inf")


def measure(path, geometry):
    """One pass -> dict. Raises ValueError with the reason when the pass cannot be used."""
    meta, scans, end = load(path)
    if not meta.get("drive"):
        raise ValueError("a shadow run: no command was sent")
    go = [s for s in scans if s["state"] == "go"]
    if len(go) < MIN_PAIRS + 2:
        raise ValueError("only {} scans while driving ({}): the car stopped too early".format(
            len(go), (end or {}).get("reason")))
    start = go[0]["stamp"] + SETTLE_S
    steady = [s for s in go if s["stamp"] >= start]
    points = [scan_points(s["ranges"], s["angle_min"], s["angle_increment"], s["range_min"], s["range_max"])
              for s in steady]
    speeds, rates, rms_list = [], [], []
    guess = (0.0, 0.0, 0.0)
    for index in range(len(steady) - PAIR_STEP):
        if len(points[index]) < 40 or len(points[index + PAIR_STEP]) < 40:
            continue
        found = icp(points[index], points[index + PAIR_STEP], guess)
        if found is None:
            continue
        yaw, tx, ty, rms, _ = found
        if rms > MAX_RMS_M:
            continue
        guess = found[:3]
        dt = steady[index + PAIR_STEP]["stamp"] - steady[index]["stamp"]
        if dt <= 0:
            continue
        # p_target = R p_source + t: t is where the source origin is seen from the target frame, so |t| is the
        # distance the LiDAR moved. Its sign (forward or backward) is not needed: the command gives the direction.
        speeds.append(math.hypot(tx, ty) / dt)
        rates.append(-yaw / dt)  # the scene turns the other way round the car: the car's yaw is minus the fit's
        rms_list.append(rms)
    if len(speeds) < MIN_PAIRS:
        raise ValueError("only {} scan pairs fitted (need {}): the LiDAR saw too little structure, or the "
                         "car moved too little".format(len(speeds), MIN_PAIRS))
    speed, rate = float(np.median(speeds)), float(np.median(rates))
    out = {"file": os.path.basename(path), "linear_cmd": meta["linear"], "angular_cmd": meta["angular"],
           "pairs": len(speeds), "speed_mps": round(speed, 3), "speed_spread": round(_spread(speeds), 3),
           "yaw_rate_rad_s": round(rate, 4), "residual_m": round(float(np.median(rms_list)), 4),
           "ended": (end or {}).get("reason")}
    if _spread(speeds) > MAX_SPREAD:
        raise ValueError("the speed estimate is unsteady (spread {:.0%}): not used".format(_spread(speeds)))
    if abs(rate) < MIN_YAW_RATE:
        out.update(radius_lidar_m=None, radius_rear_axle_m=None, steering_angle_deg=None, straight=True)
        return out
    if _spread(rates) > MAX_SPREAD:
        raise ValueError("the yaw rate is unsteady (spread {:.0%}): not used".format(_spread(rates)))
    radius = speed / abs(rate)
    ahead = geometry["lidar_ahead_of_rear_axle_m"]
    out["yaw_spread"] = round(_spread(rates), 3)
    out["radius_lidar_m"] = round(radius, 3)
    if radius <= ahead:
        out.update(radius_rear_axle_m=None, steering_angle_deg=None, straight=False)
        return out
    rear = math.sqrt(radius ** 2 - ahead ** 2)
    out.update(radius_rear_axle_m=round(rear, 3), straight=False,
               steering_angle_deg=round(math.degrees(math.atan(geometry["wheelbase_m"] / rear)), 1))
    return out


def reverse_steering(results):
    """Compare yaw rates of forward and reverse passes with the same angular command.

    Returns a list of dicts. ``same_wheel_angle`` is True when reversing with +angular turns the heading the
    opposite way to going forward (the steering angle is kept, as on a normal car)."""
    out = []
    forward = [r for r in results if r["linear_cmd"] > 0 and not r.get("straight")]
    for rev in (r for r in results if r["linear_cmd"] < 0 and not r.get("straight")):
        mates = [f for f in forward if abs(f["angular_cmd"] - rev["angular_cmd"]) < 1e-6]
        if not mates:
            continue
        fwd = mates[0]
        out.append({"angular_cmd": rev["angular_cmd"],
                    "same_wheel_angle": fwd["yaw_rate_rad_s"] * rev["yaw_rate_rad_s"] < 0,
                    "radius_forward_m": fwd["radius_lidar_m"], "radius_reverse_m": rev["radius_lidar_m"]})
    return out


def collect(paths):
    files = []
    for path in paths:
        files.extend(sorted(glob.glob(os.path.join(path, "turntest_*.jsonl"))) if os.path.isdir(path)
                     else sorted(glob.glob(path)))
    return files


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="+", help="turntest_*.jsonl files or folders")
    parser.add_argument("--geometry", default=GEOMETRY)
    parser.add_argument("--out", help="write the turning table into this geometry file")
    args = parser.parse_args(argv)
    with io.open(args.geometry, encoding="utf-8") as stream:
        geometry = json.load(stream)
    results, refused = [], []
    for path in collect(args.paths):
        try:
            results.append(measure(path, geometry))
        except ValueError as exc:
            refused.append((os.path.basename(path), str(exc)))
    for name, reason in refused:
        print("Left out: {} ({})".format(name, reason))
    if not results:
        print("No usable pass.", file=sys.stderr)
        return 1
    print("{:28s} {:>6s} {:>6s} {:>6s} {:>8s} {:>8s} {:>8s} {:>8s} {:>6s}".format(
        "pass", "lenh", "lai", "v thuc", "w rad/s", "R lidar", "R truc sau", "goc lai", "cap"))
    for r in results:
        print("{:28s} {:+6.2f} {:+6.2f} {:6.3f} {:+8.3f} {:>8s} {:>8s} {:>8s} {:6d}".format(
            r["file"][:28], r["linear_cmd"], r["angular_cmd"], r["speed_mps"], r["yaw_rate_rad_s"],
            "-" if r.get("radius_lidar_m") is None else "{:.3f}".format(r["radius_lidar_m"]),
            "-" if r.get("radius_rear_axle_m") is None else "{:.3f}".format(r["radius_rear_axle_m"]),
            "-" if r.get("steering_angle_deg") is None else "{:.1f}".format(r["steering_angle_deg"]), r["pairs"]))
    flips = reverse_steering(results)
    for item in flips:
        print("Reverse, angular {:+.2f}: {} (R forward {} m, R reverse {} m)".format(
            item["angular_cmd"],
            "the steering angle is KEPT (heading turns the other way when reversing)" if item["same_wheel_angle"]
            else "the node FLIPS the steering (heading turns the same way as forward)",
            item["radius_forward_m"], item["radius_reverse_m"]))
    if not flips:
        print("No reverse comparison: run a forward and a reverse pass with the same angular command.")
    if args.out:
        geometry["turn_measurements"] = results
        geometry["reverse_steering"] = flips
        geometry["turn_provenance"] = ("Measured with tools/turn_test.py and tools/turn_analysis.py (LiDAR scan "
                                       "matching only, not checked with a tape measure): "
                                       "{} usable passes.".format(len(results)))
        with io.open(args.out, "w", encoding="utf-8") as stream:
            stream.write(json.dumps(geometry, indent=2, sort_keys=False, ensure_ascii=False) + "\n")
        print("Wrote {}".format(args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
