#!/usr/bin/env python3
"""Run the LiDAR avoidance logic over a recorded bag, on the laptop.

Reads the scans, writes one decision-log line per scan and prints a summary.
Nothing is published and the bag is not changed. The decisions are what the
logic would have chosen for that data; the car did not drive by them.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from runtime.decision_log import DecisionLog  # noqa: E402
from runtime.obstacle_avoidance import Avoider, load_config  # noqa: E402

DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                              "configs", "smartcity_avoidance.json")


def run(bag_path, config_path, log_path, scan_topic="/scan", allowed_sides=("left", "right")):
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    avoider = Avoider(load_config(config_path), allowed_sides)
    moment = [0.0]
    counts, changes = {}, []
    with AnyReader([Path(bag_path)]) as reader:
        connections = [c for c in reader.connections
                       if c.topic == scan_topic and c.msgtype.replace("/msg/", "/") == "sensor_msgs/LaserScan"]
        if not connections:
            raise ValueError("no LaserScan topic {} in the bag".format(scan_topic))
        start = reader.start_time / 1e9
        # The log's clocks are the bag's receive time, so it lines up with the bag.
        with DecisionLog(log_path, wall_clock=lambda: moment[0], monotonic_clock=lambda: moment[0]) as log:
            previous = None
            for connection, stamp_ns, raw in reader.messages(connections=connections):
                message = reader.deserialize(raw, connection.msgtype)
                moment[0] = stamp_ns / 1e9
                stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
                decision = avoider.decide(
                    float(message.angle_min), float(message.angle_increment), message.ranges,
                    float(message.range_min), float(message.range_max), scan_age_s=moment[0] - stamp)
                log.log(decision, {"scan": stamp})
                counts[decision["state"]] = counts.get(decision["state"], 0) + 1
                if decision["state"] != previous:
                    changes.append((round(moment[0] - start, 2), decision))
                    previous = decision["state"]
    return counts, changes


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("--log", required=True, help="new decision log file (never overwritten)")
    parser.add_argument("--config", default=DEFAULT_CONFIG)
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--only-side", choices=("left", "right"), help="forbid avoiding to the other side")
    parser.add_argument("--max-changes", type=int, default=20, help="state changes to print (default 20)")
    args = parser.parse_args(argv)
    sides = (args.only_side,) if args.only_side else ("left", "right")
    try:
        if not os.path.isfile(args.bag):
            raise ValueError("bag not found: {}".format(args.bag))
        counts, changes = run(args.bag, args.config, args.log, args.scan_topic, sides)
    except ImportError as exc:
        print("Missing package ({}). Run: pip install -r requirements-smartcity-laptop.txt".format(exc),
              file=sys.stderr)
        return 1
    except (ValueError, OSError) as exc:
        print("Refused: {}".format(exc), file=sys.stderr)
        return 1
    total = sum(counts.values())
    print("{} scans, {} state changes".format(total, max(0, len(changes) - 1)))
    for state, count in sorted(counts.items()):
        print("  {:12s} {:6d}  ({:.0f}%)".format(state, count, 100.0 * count / total))
    for seconds, decision in changes[:args.max_changes]:
        print("  t={:7.2f}s -> {:12s} {:28s} free L/C/R = {left}/{center}/{right} m".format(
            seconds, decision["state"], decision["reason"], **decision["free_m"]))
    print("Decision log: {}".format(args.log))
    return 0


if __name__ == "__main__":
    sys.exit(main())
