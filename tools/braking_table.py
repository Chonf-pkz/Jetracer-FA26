#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Turn braking runs into smartcity_braking.json (laptop, no ROS, Python 3).

For each run the car drives straight at a wide flat barrier at a fixed speed and brakes on its own. This reads the
decision log of the run, finds the first `stop` decision, and computes how far the car rolled after that decision.
Without a ruler, from the log alone (the node keeps logging while the car stands still):

    stopping distance = free.center at the first stop decision - free.center once the car stands still

(both are LiDAR readings to the same barrier, so car_front_m cancels out). With a ruler reading b, the distance
from the LiDAR centre to the barrier at rest, put it after the path:

    stopping distance = (free.center at that decision + car_front_m used in that run) - b

free.center is measured from the nose the config assumed, so adding that run's car_front_m (read from the log's
.meta.json) gives the LiDAR-to-barrier distance when the command was issued. It includes detection delay, the
control loop and the roll-out, which is what the speed limit needs. The speed is the commanded speed just before
the stop. NOT the real speed: the real speed needs odometry (tools/bag_speed.py).

A run is refused, with the reason, when the log ends before the car stood still, when the car was steering in the
second before the stop (it was going round the barrier, not braking in a straight line), or when its speed had not
settled (it was still accelerating, so the roll-out is too short for that speed).

runs.csv, one run per line, no header:   path_of_decision_log   or   path_of_decision_log,b_in_metres
  python tools/braking_table.py runs.csv --vehicle jetracer-5 --margin 0.10 --out smartcity_braking.json

The worst distance of each speed level goes into the file. Fewer than 5 runs at a level, or a stop that did not
come from the barrier, is reported and the level is left out unless --allow-few is given.
"""
from __future__ import division, print_function

import argparse
import csv
import io
import json
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
from runtime.smartcity_speed import is_braking_test_config  # noqa: E402

MIN_RUNS_PER_LEVEL = 5
SPEED_STEP_MPS = 0.025  # commanded speeds closer than this belong to one level


def read_records(path):
    with io.open(path, encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def car_front_of(path, override=None):
    if override is not None:
        return override
    meta = path + ".meta.json"
    with io.open(meta, encoding="utf-8") as stream:
        return float(json.load(stream)["config"]["car_front_m"])


def first_stop(records):
    """(index, speed_before, free_center) of the first stop that follows driving forward, or None."""
    for index in range(1, len(records)):
        before, now = records[index - 1]["decision"], records[index]["decision"]
        if now.get("state") == "stop" and before.get("linear", 0.0) > 0.0 and now.get("driving"):
            free = (now.get("free_m") or {}).get("center")
            if free is None:
                return None
            return index, float(before["linear"]), float(free), now.get("reason")
    return None


APPROACH_LOW_M, APPROACH_HIGH_M = 0.9, 1.9   # the clearance window used to estimate the real speed
MIN_APPROACH_POINTS = 8
MAX_CLEARANCE_RISE_M = 0.05   # between two scans; more than this is a turn or a barrier that is not square
ACCELERATING_RATIO = 1.10   # the second half of the approach faster than the first by this much: still speeding up


def approach_speed(records, stop_index):
    """Real speed of the car in m/s from how fast the clearance to the barrier fell while driving at constant
    command, and whether it was still speeding up. Needs no odometry: the barrier does not move."""
    points = []
    for record in records[:stop_index]:
        decision = record["decision"]
        free = (decision.get("free_m") or {}).get("center")
        if decision.get("state") in ("forward", "slow") and free is not None and APPROACH_LOW_M <= free <= APPROACH_HIGH_M:
            points.append((record["wall_s"], free))
    if len(points) < MIN_APPROACH_POINTS:
        raise ValueError("too short a run-up before the barrier ({} scans between {:.1f} and {:.1f} m): start the car "
                         "further from it".format(len(points), APPROACH_LOW_M, APPROACH_HIGH_M))

    rise = max(b[1] - a[1] for a, b in zip(points, points[1:]))
    if rise > MAX_CLEARANCE_RISE_M:
        raise ValueError("the clearance rose by {:.2f} m during the approach: the car turned or the barrier is not "
                         "square, so the real speed cannot be trusted".format(rise))

    def slope(part):
        mean_t = sum(p[0] for p in part) / float(len(part))
        mean_f = sum(p[1] for p in part) / float(len(part))
        spread = sum((p[0] - mean_t) ** 2 for p in part)
        return -sum((p[0] - mean_t) * (p[1] - mean_f) for p in part) / spread if spread else 0.0

    half = len(points) // 2
    first, second = slope(points[:half]), slope(points[half:])
    return slope(points), first > 0 and second > ACCELERATING_RATIO * first


REST_SCANS = 8          # the car counts as standing still when the last 8 decisions are all stop with 0 speed
REST_SPREAD_M = 0.02    # and the clearance ahead varies by no more than this
STEADY_SCANS = 6        # speed must be steady over the 6 decisions before the stop
STEADY_TOLERANCE_MPS = 0.02
STRAIGHT_SCANS = 8      # no steering over the 8 decisions before the stop (one second)
STRAIGHT_ANGULAR = 0.1


def rest_free(records, stop_index):
    """Clearance once the car stands still: the first window of REST_SCANS stop decisions after the stop command
    whose clearance varies by at most REST_SPREAD_M. Later decisions are not used, so moving the car or the barrier
    at the end of the run does not matter."""
    for start in range(stop_index, len(records) - REST_SCANS + 1):
        window = [r["decision"] for r in records[start:start + REST_SCANS]]
        if any(d.get("state") != "stop" or d.get("linear", 0.0) != 0.0 for d in window):
            continue
        frees = [(d.get("free_m") or {}).get("center") for d in window]
        if any(f is None for f in frees) or max(frees) - min(frees) > REST_SPREAD_M:
            continue
        return sorted(frees)[len(frees) // 2]
    raise ValueError("the car never stood still for {} scans after the stop; run the node for longer".format(REST_SCANS))


def check_straight_and_steady(records, stop_index, speed):
    before = [r["decision"] for r in records[max(0, stop_index - STRAIGHT_SCANS):stop_index]]
    # The test config only has headings of up to 5 degrees, so an "avoid" state is a small nudge, not a way round
    # the barrier; what counts is how hard the car steers.
    if any(abs(d.get("angular", 0.0)) > STRAIGHT_ANGULAR for d in before):
        raise ValueError("the car was steering just before the stop: it was going round the barrier. "
                         "Use a wider barrier or a wall")
    recent = [d.get("linear", 0.0) for d in before[-STEADY_SCANS:]]
    if len(recent) < STEADY_SCANS or any(abs(v - speed) > STEADY_TOLERANCE_MPS for v in recent):
        raise ValueError("speed was not steady before the stop (needs a longer run-up before the barrier)")


def measure(path, b_m=None, car_front_override=None):
    records = read_records(path)
    found = first_stop(records)
    if found is None:
        raise ValueError("no stop after driving forward in {}".format(path))
    index, speed, free, reason = found
    check_straight_and_steady(records, index, speed)
    real_speed, accelerating = approach_speed(records, index)
    if accelerating:
        raise ValueError("the car was still speeding up before the stop: start it further from the barrier")
    front = car_front_of(path, car_front_override)
    if b_m is None:
        rest = rest_free(records, index)
        distance, b_m, source = free - rest, rest + front, "log"
    else:
        distance, source = free + front - b_m, "ruler"
    return {"log": os.path.basename(path), "speed_mps": round(speed, 3), "speed_real_mps": round(real_speed, 3),
            "free_center_m": round(free, 3),
            "car_front_m": front, "b_m": round(b_m, 3), "stopping_distance_m": round(distance, 3),
            "reason": reason, "b_from": source}


def build(rows, vehicle, margin_m, allow_few=False):
    levels = []
    for row in sorted(rows, key=lambda r: r["speed_mps"]):
        if levels and row["speed_mps"] - levels[-1][0] <= SPEED_STEP_MPS:
            levels[-1][1].append(row)
        else:
            levels.append((row["speed_mps"], [row]))
    measurements, notes = [], []
    for speed, group in levels:
        distances = [r["stopping_distance_m"] for r in group]
        top = max(r["speed_mps"] for r in group)
        if min(distances) <= 0:
            notes.append("{:.2f} m/s: a run gives a distance of {:.3f} m or less; b was measured wrongly or the "
                         "stop did not come from the barrier. Level left out.".format(speed, min(distances)))
            continue
        if len(group) < MIN_RUNS_PER_LEVEL and not allow_few:
            notes.append("{:.2f} m/s: {} run(s), need {}. Level left out.".format(speed, len(group), MIN_RUNS_PER_LEVEL))
            continue
        measurements.append([round(top, 3), round(max(distances), 3)])
    document = {"vehicle": vehicle, "margin_m": margin_m, "measurements": measurements}
    return document, notes


def is_braking_test(meta):
    """The meta file drops the config's notes (provenance), so a test log is recognised by what the config of
    tools/make_braketest_config.py sets: constant speed, no side heading, stop 0.6 m, go and slow 0.8 m."""
    return (is_braking_test_config(meta.get("config", {})) and not meta.get("adaptive_speed")
            and not meta.get("recover"))


def logs_of_the_test(directory):
    """Decision logs in `directory` made with the configs of tools/make_braketest_config.py, oldest first."""
    found = []
    for name in sorted(os.listdir(directory)):
        if not (name.startswith("decision_") and name.endswith(".jsonl")):
            continue
        try:
            with io.open(os.path.join(directory, name + ".meta.json"), encoding="utf-8") as stream:
                meta = json.load(stream)
        except (IOError, OSError, ValueError):
            continue
        if is_braking_test(meta):
            found.append(os.path.join(directory, name))
    return found


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", help="a folder of pulled logs (uses the ones made with make_braketest_config.py, "
                                     "stopping distance from the log alone) or a csv: decision_log_path[,b_metres]")
    parser.add_argument("--vehicle", required=True, help="hostname of the car, e.g. jetracer-5")
    parser.add_argument("--margin", type=float, default=0.10, help="clearance margin added to every distance, m")
    parser.add_argument("--car-front", type=float, help="override car_front_m read from each log's .meta.json")
    parser.add_argument("--out", default="smartcity_braking.json")
    parser.add_argument("--allow-few", action="store_true", help="accept levels with fewer than 5 runs")
    args = parser.parse_args(argv)
    rows = []
    if os.path.isdir(args.runs):  # a bad run is reported and left out; the others still count
        paths = logs_of_the_test(args.runs)
        if not paths:
            print("Refused: no decision log made with the braking-test configs in {}".format(args.runs), file=sys.stderr)
            return 1
        for path in paths:
            try:
                rows.append(measure(path, None, args.car_front))
            except (IOError, OSError, ValueError, KeyError, IndexError) as exc:
                print("Left out: {} ({})".format(os.path.basename(path), exc), file=sys.stderr)
    else:
        with io.open(args.runs, encoding="utf-8", newline="") as stream:
            for line in csv.reader(stream):
                if not line or line[0].strip().startswith("#"):
                    continue
                try:
                    b = float(line[1]) if len(line) > 1 and line[1].strip() else None
                    rows.append(measure(line[0].strip(), b, args.car_front))
                except (IOError, OSError, ValueError, KeyError, IndexError) as exc:
                    print("Refused: {} ({})".format(line, exc), file=sys.stderr)
                    return 1
    print("{:28s} {:>8s} {:>8s} {:>8s} {:>8s} {:>8s} {:>10s}".format(
        "log", "v lenh", "v thuc", "free", "front", "b", "quang dung"))
    for row in rows:
        print("{:28s} {:8.3f} {:8.3f} {:8.3f} {:8.3f} {:8.3f} {:10.3f}  {} (b tu {})".format(
            row["log"][:28], row["speed_mps"], row["speed_real_mps"], row["free_center_m"], row["car_front_m"],
            row["b_m"], row["stopping_distance_m"], row["reason"], "log" if row["b_from"] == "log" else "thuoc"))
    document, notes = build(rows, args.vehicle, args.margin, args.allow_few)
    for note in notes:
        print("Luu y: " + note)
    if len(document["measurements"]) < 2:
        print("Refused: need at least two valid speed levels; nothing written.", file=sys.stderr)
        return 1
    if document["measurements"][0][0] > 0.30:
        print("Refused: the lowest level must be at or below 0.30 m/s.", file=sys.stderr)
        return 1
    with io.open(args.out, "w", encoding="utf-8") as stream:
        json.dump(document, stream, indent=2)
        stream.write("\n")
    print("Wrote {} ({} levels).".format(args.out, len(document["measurements"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
