#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Summarise decision logs into a few numbers, so runs on different days can be compared.

Reads decision_*.jsonl (the newest in ./logs by default; give several paths for a
comparison table). Everything is computed from what the node commanded and saw.
Distance and speed are COMMANDED values (throttle times time), not measured: the
real speed needs a bag with odometry or wheel speed. Python 2.7 or 3.6+, no ROS.
Output is Vietnamese without accents so any terminal can show it.
"""
from __future__ import division, print_function

import argparse
import glob
import io
import json
import os
import sys

MAX_STEP_S = 1.0  # a gap longer than this between two decisions is not driving time
SLOW_GAP_S = 0.3  # a pause between two decisions longer than this (a scan comes every 0.125 s)


def _sign(value):
    return (value > 0) - (value < 0)


def summarise_log(records):
    """Numbers for one run; raises ValueError when there is nothing to summarise."""
    records = [r for r in records if isinstance(r.get("decision"), dict)]
    if len(records) < 2:
        raise ValueError("need at least 2 decisions")
    states, driving_s, distance_m, stops = {}, 0.0, 0.0, []
    reverse_s = reverse_m = 0.0
    backups = exhausted = 0
    min_rear = None
    flips = steer_flips = 0
    centers, max_steer = [], 0.0
    previous_state, previous_sign, previous_reason = None, None, None
    gaps = [b["wall_s"] - a["wall_s"] for a, b in zip(records, records[1:])]
    for index, record in enumerate(records):
        decision = record["decision"]
        state = decision.get("state", "?")
        if index + 1 < len(records):
            step = min(max(records[index + 1]["wall_s"] - record["wall_s"], 0.0), MAX_STEP_S)
        else:
            step = 0.0
        states[state] = states.get(state, 0.0) + step
        linear = float(decision.get("linear", 0.0))
        if decision.get("driving"):
            driving_s += step
            if linear >= 0.0:
                distance_m += step * linear
            else:  # backing out: path length, not subtracted from the way forward
                reverse_s += step
                reverse_m += step * -linear
        if state == "reverse" and previous_state != "reverse":
            backups += 1
        if decision.get("reason") == "recovery_exhausted" and previous_reason != "recovery_exhausted":
            exhausted += 1
        rear = decision.get("recovery_rear_free_m")
        if rear is not None and (min_rear is None or rear < min_rear):
            min_rear = rear
        if previous_state is not None and state != previous_state:
            flips += 1
            if state == "stop":
                stops.append(decision.get("reason", "?"))
        elif previous_state is None and state == "stop":
            stops.append(decision.get("reason", "?"))
        angular = float(decision.get("angular", 0.0))
        max_steer = max(max_steer, abs(angular))
        sign = _sign(angular)
        if previous_sign is not None and sign != previous_sign:
            steer_flips += 1
        previous_state, previous_sign, previous_reason = state, sign, decision.get("reason")
        free = decision.get("free_m")
        if free and free.get("center") is not None:  # reverse decisions carry no forward clearance
            centers.append(free["center"])
    duration = records[-1]["wall_s"] - records[0]["wall_s"]
    minutes = duration / 60.0 if duration > 0 else None
    return {
        "decisions": len(records),
        "duration_s": round(duration, 1),
        "rate_hz": round(len(records) / duration, 1) if duration > 0 else None,
        "driving_s": round(driving_s, 1),
        "commanded_distance_m": round(distance_m, 2),
        "commanded_mean_speed_mps": (round(distance_m / (driving_s - reverse_s), 3)
                                     if driving_s - reverse_s > 0 else None),
        "reverse_s": round(reverse_s, 1),
        "reverse_distance_m": round(reverse_m, 2),
        "backups": backups,
        "recovery_exhausted": exhausted,
        "min_rear_free_m": round(min_rear, 3) if min_rear is not None else None,
        "state_seconds": dict((k, round(v, 1)) for k, v in states.items()),
        "stops": stops,
        "state_changes_per_min": round(flips / minutes, 1) if minutes else None,
        "steer_sign_changes_per_min": round(steer_flips / minutes, 1) if minutes else None,
        "max_abs_steer": round(max_steer, 2),
        "min_center_free_m": round(min(centers), 2) if centers else None,
        "longest_pause_s": round(max(gaps), 2),
        "pauses_over_0_3s": sum(1 for gap in gaps if gap > SLOW_GAP_S),
        # (seconds after the first decision, length) of every pause over SLOW_GAP_S
        "slow_pauses": [(round(a["wall_s"] - records[0]["wall_s"], 1), round(gap, 2))
                        for a, gap in zip(records, gaps) if gap > SLOW_GAP_S],
    }


def format_report(name, summary):
    lines = ["Log: {}".format(name),
             "  thoi gian {} s, {} quyet dinh ({} Hz), lai {} s".format(
                 summary["duration_s"], summary["decisions"], summary["rate_hz"], summary["driving_s"]),
             "  quang duong THEO LENH {} m, toc do TB theo lenh {} m/s (khong phai do that)".format(
                 summary["commanded_distance_m"], summary["commanded_mean_speed_mps"]),
             "  lui khi ket: {} lan, {} s, {} m THEO LENH (khong phai do that), het so lan cho phep {} lan, "
             "khoang trong sau xe nho nhat {} m".format(summary["backups"], summary["reverse_s"],
                                                        summary["reverse_distance_m"], summary["recovery_exhausted"],
                                                        summary["min_rear_free_m"]),
             "  thoi gian moi trang thai (s): " + ", ".join(
                 "{} {}".format(k, v) for k, v in sorted(summary["state_seconds"].items())),
             "  lan dung: {}{}".format(len(summary["stops"]),
                                       " ({})".format(", ".join(summary["stops"])) if summary["stops"] else ""),
             "  doi trang thai {} lan/phut, dao chieu lai {} lan/phut, lai gat nhat {}".format(
                 summary["state_changes_per_min"], summary["steer_sign_changes_per_min"], summary["max_abs_steer"]),
             "  khoang trong phia truoc nho nhat {} m".format(summary["min_center_free_m"]),
             "  ngung giua 2 quyet dinh: dai nhat {} s, {} lan dai hon {} s (LiDAR gui moi 0,125 s)".format(
                 summary["longest_pause_s"], summary["pauses_over_0_3s"], SLOW_GAP_S)]
    if summary["slow_pauses"]:
        lines.append("    luc nao (giay ke tu quyet dinh dau, dai bao nhieu giay): " + ", ".join(
            "{}s ({} s)".format(at, length) for at, length in summary["slow_pauses"]))
    return lines


def format_table(rows):
    header = "{:30s} {:>6s} {:>5s} {:>9s} {:>9s} {:>8s} {:>8s} {:>9s}".format(
        "log", "giay", "dung", "m/s lenh", "m lenh", "doi tt/p", "min truoc", "ngung max")
    lines = [header]
    for name, summary in rows:
        lines.append("{:30s} {:6.1f} {:5d} {:>9} {:>9} {:>8} {:>8} {:>9}".format(
            os.path.basename(name)[:30], summary["duration_s"], len(summary["stops"]),
            summary["commanded_mean_speed_mps"], summary["commanded_distance_m"],
            summary["state_changes_per_min"], summary["min_center_free_m"], summary["longest_pause_s"]))
    return lines


def read_log(path):
    with io.open(path, encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="*", help="decision_*.jsonl (default: newest in --log-dir)")
    parser.add_argument("--log-dir", default="logs")
    parser.add_argument("--json", action="store_true", help="print the numbers as JSON")
    args = parser.parse_args(argv)
    paths = args.logs
    if not paths:
        found = sorted(glob.glob(os.path.join(args.log_dir, "decision_*.jsonl")))
        if not found:
            print("Refused: no decision_*.jsonl in {}".format(args.log_dir), file=sys.stderr)
            return 1
        paths = [found[-1]]
    rows = []
    for path in paths:
        try:
            rows.append((path, summarise_log(read_log(path))))
        except (IOError, OSError, ValueError, KeyError, TypeError) as exc:
            print("Refused: cannot summarise {} ({})".format(path, exc), file=sys.stderr)
            return 1
    if args.json:
        print(json.dumps(dict(rows), indent=2, sort_keys=True))
        return 0
    for name, summary in rows:
        for line in format_report(name, summary):
            print(line)
    if len(rows) > 1:
        print()
        for line in format_table(rows):
            print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
