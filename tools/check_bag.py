"""Report timing facts about topics in a ROS 1 bag. Read-only.

Written to run under Python 2.7 or 3 because ROS Melodic's ``rosbag`` module is
usually Python 2 only. Run it with whichever interpreter can ``import rosbag``.

It measures message counts, rates, gaps, coverage, and the header stamp against
the recording time. No pass/fail threshold is built in: the competition's
thresholds live in the BTC Technical Guideline. Supply them with --min-rate and
--max-gap once known. A clean report does not prove that sensor data was used
by the decision pipeline (rule 8.6e (ii)).
"""

from __future__ import print_function, division

import argparse
import json
import os
import struct
import sys


class CheckError(Exception):
    pass


def open_bag(path):
    try:
        import rosbag
    except ImportError as exc:
        raise CheckError(
            "Cannot import rosbag ({}). Source the ROS environment and use the "
            "interpreter that can run: python -c 'import rosbag'".format(exc))
    try:
        return rosbag.Bag(path, "r")
    except Exception as exc:  # rosbag raises several unrelated exception types
        raise CheckError("Cannot open {}: {}".format(path, exc))


def _median(values):
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[middle]
    return (ordered[middle - 1] + ordered[middle]) / 2.0


def _header(data):
    """Return (stamp_seconds, frame_id) from a serialized message with a Header first."""
    if len(data) < 16:
        return None
    seq, secs, nsecs = struct.unpack("<III", data[:12])
    (length,) = struct.unpack("<I", data[12:16])
    frame_id = data[16:16 + length].decode("utf-8", "replace")
    return secs + nsecs * 1e-9, frame_id


def analyze_topic(bag, topic, bag_start):
    times, stamps, lags, frame_ids = [], [], [], set()
    zero_stamps = non_monotonic = 0
    msg_type = None
    has_header = False
    for _topic, raw, moment in bag.read_messages(topics=[topic], raw=True):
        if msg_type is None:
            msg_type = raw[0]
            has_header = bool(getattr(raw[4], "_has_header", False))
        received = moment.to_sec()
        times.append(received)
        if has_header:
            parsed = _header(raw[1])
            if parsed is None:
                continue
            stamp, frame_id = parsed
            frame_ids.add(frame_id)
            if stamp == 0:
                zero_stamps += 1
                continue
            if stamps and stamp < stamps[-1]:
                non_monotonic += 1
            stamps.append(stamp)
            lags.append(received - stamp)
    result = {"topic": topic, "type": msg_type, "count": len(times), "header": None}
    if not times:
        return result
    span = times[-1] - times[0]
    gaps = sorted(((b - a, a - bag_start) for a, b in zip(times, times[1:])), reverse=True)
    result.update({
        "first_s": times[0] - bag_start,
        "last_s": times[-1] - bag_start,
        "span_s": span,
        "mean_rate_hz": (len(times) - 1) / span if span > 0 else None,
        "max_gap_s": gaps[0][0] if gaps else 0.0,
        "largest_gaps": [{"gap_s": g, "at_s": at} for g, at in gaps[:3]],
    })
    if has_header:
        result["header"] = {
            "zero_stamps": zero_stamps,
            "non_monotonic_stamps": non_monotonic,
            "frame_ids": sorted(frame_ids),
            "recorded_minus_stamp_s": (
                {"min": min(lags), "median": _median(lags), "max": max(lags)} if lags else None),
        }
    return result


def check(bag, topics, min_rate=None, max_gap=None):
    min_rate, max_gap = min_rate or {}, max_gap or {}
    start, end = bag.get_start_time(), bag.get_end_time()
    present = bag.get_type_and_topic_info()[1]
    report = {"bag_duration_s": end - start, "bag_topics": {}, "topics": [], "failures": []}
    for name in sorted(present):
        report["bag_topics"][name] = {"type": present[name][0], "count": present[name][1]}
    for topic in topics:
        if topic not in present:
            report["topics"].append({"topic": topic, "count": 0, "header": None, "missing": True})
            report["failures"].append(
                "{}: no messages in bag (it never published during the run, or it was not recorded)".format(topic))
            continue
        item = analyze_topic(bag, topic, start)
        report["topics"].append(item)
        if item["count"] == 0:
            report["failures"].append("{}: no messages".format(topic))
            continue
        duration = report["bag_duration_s"]
        item["coverage"] = item["span_s"] / duration if duration > 0 else None
        rate = item["mean_rate_hz"]
        if topic in min_rate and (rate is None or rate < min_rate[topic]):
            report["failures"].append("{}: mean rate {} Hz below {}".format(topic, rate, min_rate[topic]))
        if topic in max_gap and item["max_gap_s"] > max_gap[topic]:
            report["failures"].append("{}: max gap {:.3f}s above {}".format(
                topic, item["max_gap_s"], max_gap[topic]))
    seen = [t for t in report["topics"] if t["count"]]
    if len(seen) > 1:
        report["common_window_s"] = max(0.0, min(t["last_s"] for t in seen) - max(t["first_s"] for t in seen))
    report["thresholds_supplied"] = bool(min_rate or max_gap)
    return report


def _fmt(value, spec="{:.3f}"):
    return "n/a" if value is None else spec.format(value)


def format_report(report):
    lines = ["Bag duration: {} s".format(_fmt(report["bag_duration_s"], "{:.2f}"))]
    for item in report["topics"]:
        lines.append("")
        lines.append("{}  [{}]".format(item["topic"], item.get("type") or "?"))
        if not item["count"]:
            lines.append("  MISSING or EMPTY")
            continue
        lines.append("  messages: {}  mean rate: {} Hz  coverage of bag: {}".format(
            item["count"], _fmt(item["mean_rate_hz"], "{:.2f}"), _fmt(item.get("coverage"), "{:.1%}")))
        lines.append("  first at {} s, last at {} s, largest gap {} s".format(
            _fmt(item["first_s"], "{:.2f}"), _fmt(item["last_s"], "{:.2f}"), _fmt(item["max_gap_s"])))
        for gap in item["largest_gaps"]:
            lines.append("    gap {} s at {} s".format(_fmt(gap["gap_s"]), _fmt(gap["at_s"], "{:.2f}")))
        header = item["header"]
        if header is None:
            lines.append("  no Header in this message type (no stamp to compare)")
        else:
            lag = header["recorded_minus_stamp_s"]
            lines.append("  header: zero stamps {}, non-monotonic {}, frame_id {}".format(
                header["zero_stamps"], header["non_monotonic_stamps"], header["frame_ids"]))
            if lag:
                lines.append("  recorded minus stamp: min {} / median {} / max {} s".format(
                    _fmt(lag["min"]), _fmt(lag["median"]), _fmt(lag["max"])))
    if "common_window_s" in report:
        lines.append("")
        lines.append("Window where all checked topics overlap: {} s".format(_fmt(report["common_window_s"], "{:.2f}")))
    lines.append("")
    if not report["thresholds_supplied"]:
        lines.append("No thresholds supplied: these are measurements, not a compliance result.")
    lines.append("FAILURES:" if report["failures"] else "No failures against the checks given.")
    lines.extend("  " + failure for failure in report["failures"])
    return "\n".join(lines)


def _pairs(values, label):
    parsed = {}
    for value in values or []:
        name, sep, number = value.rpartition("=")
        if not sep or not name.startswith("/"):
            raise CheckError("{} expects /TOPIC=NUMBER, got {!r}".format(label, value))
        try:
            parsed[name] = float(number)
        except ValueError:
            raise CheckError("{} expects /TOPIC=NUMBER, got {!r}".format(label, value))
    return parsed


def _write_new(path, text):
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    with os.fdopen(descriptor, "w") as stream:
        stream.write(text)


def main(argv=None, opener=open_bag):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("--topic", action="append", default=[], metavar="/NAME",
                        help="topic to check; repeat for each")
    parser.add_argument("--min-rate", action="append", metavar="/TOPIC=HZ")
    parser.add_argument("--max-gap", action="append", metavar="/TOPIC=SECONDS")
    parser.add_argument("--json-output", help="save the report; existing files are not overwritten")
    args = parser.parse_args(argv)
    try:
        if not args.topic:
            raise CheckError("Give at least one --topic; none are assumed")
        min_rate, max_gap = _pairs(args.min_rate, "--min-rate"), _pairs(args.max_gap, "--max-gap")
        if not os.path.isfile(args.bag):
            raise CheckError("No such bag file: {}".format(args.bag))
        bag = opener(args.bag)
        try:
            report = check(bag, args.topic, min_rate, max_gap)
        finally:
            close = getattr(bag, "close", None)
            if close:
                close()
        print(format_report(report))
        if args.json_output:
            _write_new(args.json_output, json.dumps(report, indent=2, sort_keys=True) + "\n")
            print("Saved {}".format(args.json_output))
    except (CheckError, OSError) as exc:
        print("Bag check failed: {}".format(exc), file=sys.stderr)
        return 2
    return 1 if report["failures"] else 0


if __name__ == "__main__":
    sys.exit(main())
