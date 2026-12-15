#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Print a decision log as readable lines: what the car decided and what blocked it.

Reads the node's decision_*.jsonl (the newest in ./logs by default) and prints
one block whenever the state changes, and otherwise once per --every seconds.
Sides are the car's own (standing behind it). Python 2.7 or 3.6+, no ROS.
Output is Vietnamese without accents so any terminal can show it.
"""
from __future__ import print_function

import argparse
import glob
import io
import json
import os
import sys

NAMES = (("left", "trai"), ("center", "giua"), ("right", "phai"))


def cm(metres):
    return int(round(metres * 100))


def side_of(y):
    return "{} cm ben {}".format(abs(cm(y)), "trai" if y >= 0 else "phai")


def describe(blocker):
    back, front = blocker["from_nose_m"]
    low, high = blocker["span_y_m"]
    return ("cach mui {} cm, {} duong giua xe; vat trai tu {} den {} cm so voi mui, "
            "ngang tu {} den {}; {} diem").format(
                cm(blocker["ahead_m"]), side_of(blocker["y_m"]), cm(back), cm(front),
                side_of(low), side_of(high), blocker["points"])


def format_record(record, seconds):
    decision = record["decision"]
    lines = ["t={:6.1f}s  {:12s} ({}){}".format(
        seconds, decision["state"], decision["reason"], "" if decision.get("driving") else "  [khong lai]")]
    free = decision.get("free_m")
    if not free:
        lines.append("    khong co du lieu LiDAR")
        return lines
    if "heading_deg" in decision:  # follow-the-gap: show the heading taken instead of blockers
        heading = decision["heading_deg"]
        lines.append("    huong chon: {} do ben {}; dat ga {:.2f}, lai {:+.2f}".format(
            abs(int(round(heading))), "trai" if heading >= 0 else "phai",
            decision["linear"], decision["angular"]))
        lines.append("    trong toi da: truoc {:4.2f} m, phia trai {:4.2f} m, phia phai {:4.2f} m".format(
            free["center"], free["left"], free["right"]))
        profile = decision.get("profile_m")
        if profile:
            lines.append("    trong theo huong (do, + la trai): " + "  ".join(
                "{:+d}:{:.2f}".format(h, profile[str(h)]) for h in range(90, -91, -15) if str(h) in profile))
        return lines
    blockers = decision.get("blockers")
    for key, name in NAMES:
        if blockers is None:
            detail = "(log cu, khong ghi vi tri vat)"
        elif blockers[key] is None:
            detail = "trong"
        else:
            detail = "CHAN " + describe(blockers[key])
        lines.append("    {}: {:4.2f} m  {}".format(name, free[key], detail))
    return lines


def summarise(records, every=1.0):
    lines, state, shown, start = [], None, None, None
    for record in records:
        moment = record["wall_s"]
        start = moment if start is None else start
        if record["decision"]["state"] != state or moment - shown >= every:
            state, shown = record["decision"]["state"], moment
            lines.extend(format_record(record, moment - start))
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", nargs="?", help="decision_*.jsonl (default: newest in --log-dir)")
    parser.add_argument("--log-dir", default="logs")
    parser.add_argument("--every", type=float, default=2.0, help="seconds between lines (default 2)")
    args = parser.parse_args(argv)
    path = args.log
    if not path:
        # The name holds the start time, so the last name is the newest run.
        found = sorted(glob.glob(os.path.join(args.log_dir, "decision_*.jsonl")))
        if not found:
            print("Refused: no decision_*.jsonl in {}".format(args.log_dir), file=sys.stderr)
            return 1
        path = found[-1]
    try:
        with io.open(path, encoding="utf-8") as stream:
            records = [json.loads(line) for line in stream if line.strip()]
        lines = summarise(records, args.every)
    except (IOError, OSError, ValueError, KeyError, TypeError) as exc:
        print("Refused: cannot read {} ({})".format(path, exc), file=sys.stderr)
        return 1
    print("Log: {}  ({} quyet dinh)".format(path, len(records)))
    for line in lines:
        print(str(line))
    return 0


if __name__ == "__main__":
    sys.exit(main())
