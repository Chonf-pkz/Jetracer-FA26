#!/usr/bin/env python3
"""Check, on the laptop, that the decisions in a bag match its LiDAR scans.

For each record on /smartcity/decision it looks up the scan the record names, so
the log can be shown to use the recorded sensor data (rule 8.6e (ii) and (iii)).
These are measurements: the organiser's thresholds are not known. Read-only.
"""
import argparse
import bisect
import json
import os
import sys

MATCH_S = 1e-5


def analyse(bag_path, scan_topic="/scan", decision_topic="/smartcity/decision"):
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    scans, records, received = [], [], []
    with AnyReader([Path(bag_path)]) as reader:
        wanted = [c for c in reader.connections if c.topic in (scan_topic, decision_topic)]
        for connection, stamp_ns, raw in (reader.messages(connections=wanted) if wanted else ()):
            message = reader.deserialize(raw, connection.msgtype)
            if connection.topic == scan_topic:
                scans.append(message.header.stamp.sec + message.header.stamp.nanosec / 1e9)
            else:
                records.append(json.loads(message.data))
                received.append(stamp_ns / 1e9)
    if not records:
        raise ValueError("no messages on {} in the bag".format(decision_topic))
    if not scans:
        raise ValueError("no messages on {} in the bag".format(scan_topic))
    scans.sort()
    matched, unmatched, without_scan, delays, states = set(), 0, 0, [], {}
    for record, moment in zip(records, received):
        state = record["decision"]["state"]
        states[state] = states.get(state, 0) + 1
        stamp = record["inputs"].get("scan")
        if stamp is None:
            without_scan += 1
            continue
        index = bisect.bisect_left(scans, stamp - MATCH_S)
        if index < len(scans) and scans[index] - stamp <= MATCH_S:
            matched.add(index)
            delays.append(moment - stamp)
        else:
            unmatched += 1
    delays.sort()
    gaps = [b - a for a, b in zip(received, received[1:])]
    return {
        "scans": len(scans), "decisions": len(records), "matched": len(delays),
        "unmatched": unmatched, "without_scan": without_scan, "scans_with_decision": len(matched),
        "delay_median_s": round(delays[len(delays) // 2], 3) if delays else None,
        "delay_max_s": round(delays[-1], 3) if delays else None,
        "largest_gap_s": round(max(gaps), 3) if gaps else None,
        "states": states, "records": records,
    }


def log_matches(records, log_path):
    """How many bag records are identical to the line with the same seq in the node's log file."""
    with open(log_path, encoding="utf-8") as stream:
        lines = {record["seq"]: record for record in map(json.loads, stream)}
    return sum(1 for record in records if lines.get(record["seq"]) == record)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("--log", help="the node's decision_*.jsonl, to compare with the bag")
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--decision-topic", default="/smartcity/decision")
    args = parser.parse_args(argv)
    try:
        if not os.path.isfile(args.bag):
            raise ValueError("bag not found: {}".format(args.bag))
        result = analyse(args.bag, args.scan_topic, args.decision_topic)
        same = log_matches(result["records"], args.log) if args.log else None
    except ImportError as exc:
        print("Missing package ({}). Run: pip install -r requirements-smartcity-laptop.txt".format(exc),
              file=sys.stderr)
        return 1
    except (ValueError, KeyError, TypeError, OSError) as exc:
        print("Refused: {}".format(exc), file=sys.stderr)
        return 1
    print("scans in bag:              {}".format(result["scans"]))
    print("decisions in bag:          {}".format(result["decisions"]))
    print("  matched to a bag scan:   {}".format(result["matched"]))
    print("  scan not found in bag:   {}  (a few at the start or end are possible)".format(result["unmatched"]))
    print("  made without a scan:     {}".format(result["without_scan"]))
    print("scans that got a decision: {}/{}".format(result["scans_with_decision"], result["scans"]))
    print("scan stamp -> decision recorded: median {} s, max {} s".format(
        result["delay_median_s"], result["delay_max_s"]))
    print("largest gap between decisions: {} s".format(result["largest_gap_s"]))
    print("states: {}".format(", ".join("{}={}".format(k, v) for k, v in sorted(result["states"].items()))))
    if same is not None:
        print("identical to the node's log: {}/{}".format(same, result["decisions"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
