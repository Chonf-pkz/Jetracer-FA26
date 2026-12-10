"""Record a ROS 1 bag of chosen topics for one run. Never commands the car.

The wrapper only subscribes (through ``rosbag record``). It refuses to start
when a chosen topic has no publisher, when the bag would overwrite a file, or
when free disk space is below the guard. A recording does not by itself prove
the competition's log requirement (rule 8.6e); it is raw material for
``tools/check_bag.py`` and for the BTC's Technical Guideline format.
"""

from __future__ import print_function

import argparse
import datetime
import json
import math
import os
import re
import shutil
import socket
import subprocess
import sys

TOPIC_RE = re.compile(r"^/[A-Za-z0-9_][A-Za-z0-9_/]*$")
LABEL_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")
LIMITATIONS = (
    "Raw recording only. It does not show that sensor data entered the decision "
    "pipeline, and the BTC Technical Guideline defines the accepted log format."
)


PRESET_KEYS = {"schema_version", "description", "topics", "allow_idle", "expected_mb_per_s", "provenance"}
SPACE_MARGIN = 1.25  # keep 25% above the estimated size before accepting a timed run


class RecordError(Exception):
    pass


def load_preset(path):
    """Read a preset of verified topics; unknown keys and bad values are errors."""
    try:
        with open(path, encoding="utf-8") as stream:
            document = json.load(stream)
    except (OSError, ValueError) as exc:
        raise RecordError("Cannot read preset {}: {}".format(path, exc))
    if not isinstance(document, dict):
        raise RecordError("Preset {} must be a JSON object".format(path))
    unknown = sorted(set(document) - PRESET_KEYS)
    if unknown:
        raise RecordError("Preset {} has unknown keys: {}".format(path, ", ".join(unknown)))
    topics, idle = document.get("topics"), document.get("allow_idle", [])
    for key, value in (("topics", topics), ("allow_idle", idle)):
        if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
            raise RecordError("Preset {}: {} must be a list of topic names".format(path, key))
    if not topics:
        raise RecordError("Preset {}: topics is empty".format(path))
    rate = document.get("expected_mb_per_s")
    if rate is not None and (isinstance(rate, bool) or not isinstance(rate, (int, float))
                             or not math.isfinite(rate) or rate <= 0):
        raise RecordError("Preset {}: expected_mb_per_s must be a positive number".format(path))
    return {"topics": topics, "allow_idle": idle, "expected_mb_per_s": rate}


def _run(argv, timeout=20):
    try:
        result = subprocess.run(
            argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            universal_newlines=True, timeout=timeout, check=False,
        )
    except (OSError, ValueError, subprocess.TimeoutExpired) as exc:
        raise RecordError("Cannot run {}: {}".format(argv[0], exc))
    if result.returncode != 0:
        detail = result.stderr.strip() or result.stdout.strip() or "no detail"
        raise RecordError("{} failed: {}".format(" ".join(argv), detail))
    return result.stdout


def parse_topic_info(text):
    """Parse the output of ``rostopic info``."""
    info = {"type": None, "publishers": [], "subscribers": []}
    section = None
    for raw in text.splitlines():
        line = raw.strip()
        if line.startswith("Type:"):
            info["type"] = line.split(":", 1)[1].strip() or None
        elif line.startswith("Publishers:"):
            section = info["publishers"]
        elif line.startswith("Subscribers:"):
            section = info["subscribers"]
        elif line.startswith("*") and section is not None:
            fields = line.lstrip("* ").split()
            if fields:
                section.append(fields[0])
    return info


def preflight(topics, run, idle=()):
    """Return one record per topic, or raise listing every problem found.

    ``idle`` names command topics (such as a velocity command) that legitimately
    have no publisher until something drives the car; they must still be known
    to the ROS master with a message type.
    """
    records, problems = [], []
    for name in topics:
        try:
            info = parse_topic_info(run(["rostopic", "info", name]))
        except RecordError as exc:
            problems.append("{}: {}".format(name, exc))
            continue
        if not info["type"]:
            problems.append("{}: rostopic info gave no message type".format(name))
        elif not info["publishers"] and name not in idle:
            problems.append(
                "{}: no publisher right now. Start the driver first; this alone "
                "does not prove the sensor is absent".format(name))
        records.append(dict(info, name=name, idle_allowed=(name in idle and not info["publishers"])))
    if problems:
        raise RecordError("Preflight failed:\n  " + "\n  ".join(problems))
    return records


def _existing_parent(path):
    path = os.path.abspath(path)
    while not os.path.exists(path):
        parent = os.path.dirname(path)
        if parent == path:
            break
        path = parent
    return path


def _write_new_json(path, document):
    with open(path, "x", encoding="utf-8") as stream:
        stream.write(json.dumps(document, ensure_ascii=False, indent=2, sort_keys=True) + "\n")


def _iso(moment):
    return moment.isoformat().replace("+00:00", "Z")


def build_command(bag_path, topics, duration=None, lz4=False):
    command = ["rosbag", "record", "-O", bag_path]
    if duration is not None:
        command.append("--duration={}".format(duration))
    if lz4:
        command.append("--lz4")
    return command + list(topics)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", action="append", default=[], metavar="/NAME",
                        help="topic to record; repeat for each topic (no defaults are guessed)")
    parser.add_argument("--preset", metavar="FILE",
                        help="JSON with verified topics (see configs/); --topic values are added to it")
    parser.add_argument("--expect-mb-per-s", type=float, metavar="N",
                        help="expected bag growth in MB/s (decimal); a timed run is refused if "
                             "the free space cannot hold it with a 25%% margin")
    parser.add_argument("--allow-idle", action="append", default=[], metavar="/NAME",
                        help="a --topic that may have no publisher yet (for example a command topic)")
    parser.add_argument("--label", default="run", help="letters, digits, _ and - (max 40)")
    parser.add_argument("--output-dir", default="runs")
    parser.add_argument("--duration", type=int, help="stop automatically after N seconds")
    parser.add_argument("--lz4", action="store_true", help="compress with lz4 (uses CPU)")
    parser.add_argument("--min-free-gb", type=float, default=1.0,
                        help="refuse to start below this free space (default 1.0)")
    parser.add_argument("--dry-run", action="store_true",
                        help="run the preflight and print the command; record nothing")
    return parser.parse_args(argv)


def main(argv=None, which=None, run=None, popen=None, now=None, disk_usage=None):
    which = which or shutil.which
    run = run or _run
    popen = popen or subprocess.Popen
    now = now or (lambda: datetime.datetime.now(datetime.timezone.utc))
    disk_usage = disk_usage or shutil.disk_usage
    args = parse_args(argv)
    try:
        return _record(args, which, run, popen, now, disk_usage)
    except (RecordError, OSError) as exc:
        print("Recording refused: {}".format(exc), file=sys.stderr)
        return 1


def _record(args, which, run, popen, now, disk_usage):
    rate = args.expect_mb_per_s
    extra_topics = list(args.topic)
    if args.preset:
        preset = load_preset(args.preset)
        args.topic = preset["topics"] + args.topic
        args.allow_idle = preset["allow_idle"] + args.allow_idle
        if rate is None:
            rate = preset["expected_mb_per_s"]
    if rate is not None and (not math.isfinite(rate) or rate <= 0):
        raise RecordError("--expect-mb-per-s must be a positive number")
    if not args.topic:
        raise RecordError("Give at least one --topic; none are assumed")
    if len(set(args.topic)) != len(args.topic):
        raise RecordError("Duplicate --topic values")
    for name in args.topic:
        if not TOPIC_RE.match(name):
            raise RecordError("Invalid topic name: {!r}".format(name))
    for name in args.allow_idle:
        if name not in args.topic:
            raise RecordError("--allow-idle {} is not among the --topic values".format(name))
    if not LABEL_RE.match(args.label):
        raise RecordError("Invalid --label: use letters, digits, _ and - (max 40)")
    if args.duration is not None and args.duration <= 0:
        raise RecordError("--duration must be positive")
    if not which("rosbag") or not which("rostopic"):
        raise RecordError(
            "ROS 1 CLI unavailable; source the car's ROS environment first. "
            "This does not mean the camera or LiDAR is absent")

    records = preflight(args.topic, run, args.allow_idle)
    started = now()
    stem = "{}_{}".format(args.label, started.strftime("%Y%m%dT%H%M%SZ"))
    bag_path = os.path.join(args.output_dir, stem + ".bag")
    for candidate in (bag_path, bag_path + ".active", bag_path + ".meta.json"):
        if os.path.exists(candidate):
            raise RecordError("Refusing to overwrite {}".format(candidate))
    free_bytes = disk_usage(_existing_parent(args.output_dir)).free
    free_gb = free_bytes / float(1024 ** 3)
    if free_gb < args.min_free_gb:
        raise RecordError("Only {:.2f} GB free (guard {:.2f} GB)".format(free_gb, args.min_free_gb))
    projection = None
    if rate is not None:
        bytes_per_s = rate * 1e6
        projection = {"expected_mb_per_s": rate, "free_space_lasts_s": free_bytes / bytes_per_s}
        if args.duration is not None:
            needed = bytes_per_s * args.duration * SPACE_MARGIN
            projection["needed_with_margin_bytes"] = int(needed)
            if free_bytes < needed:
                raise RecordError(
                    "A {}s run at the expected {} MB/s needs about {:.2f} GB with a {:.0%} margin, "
                    "but only {:.2f} GB is free".format(
                        args.duration, rate, needed / float(1024 ** 3), SPACE_MARGIN - 1, free_gb))

    command = build_command(bag_path, args.topic, args.duration, args.lz4)
    print("Topics:")
    for record in records:
        print("  {}  [{}]  publishers: {}".format(
            record["name"], record["type"],
            ", ".join(record["publishers"]) or "none (idle allowed)"))
    print("Free space: {:.2f} GB".format(free_gb))
    if projection:
        print("At the expected {} MB/s the free space lasts about {:.1f} min (an estimate, not a guarantee)".format(
            rate, projection["free_space_lasts_s"] / 60.0))
        if args.preset and extra_topics:
            print("Warning: the rate was measured for the preset topics only; extra topics change it")
    print("Command: {}".format(" ".join(command)))
    if args.dry_run:
        print("DRY RUN: nothing recorded, no file created")
        return 0

    if not os.path.isdir(args.output_dir):
        os.makedirs(args.output_dir)
    _write_new_json(bag_path + ".meta.json", {
        "schema_version": 1,
        "started_utc": _iso(started),
        "label": args.label,
        "bag": bag_path,
        "command": command,
        "topics": records,
        "preset": args.preset,
        "space_projection": projection,
        "host": socket.gethostname(),
        "environment": {key: os.environ.get(key) for key in ("ROS_DISTRO", "ROS_VERSION")},
        "limitations": LIMITATIONS,
    })

    print("Recording. Press Ctrl+C once to stop and let rosbag close the file.")
    process = popen(command)
    try:
        returncode = process.wait()
    except KeyboardInterrupt:
        # The terminal already sent SIGINT to rosbag; wait for it to finalize.
        returncode = process.wait()
    finalized = os.path.exists(bag_path)
    leftover = os.path.exists(bag_path + ".active")
    _write_new_json(bag_path + ".end.json", {
        "finished_utc": _iso(now()),
        "returncode": returncode,
        "finalized": finalized and not leftover,
        "bag_size_bytes": os.path.getsize(bag_path) if finalized else None,
        "active_file_left_behind": leftover,
    })
    if leftover or not finalized:
        print("Bag is not finalized ({}.active left or file missing). "
              "Do not delete it; send this message back.".format(bag_path), file=sys.stderr)
        return 1
    if returncode != 0:
        print("rosbag exited with code {}".format(returncode), file=sys.stderr)
        return 1
    print("Saved {}".format(bag_path))
    return 0


if __name__ == "__main__":
    sys.exit(main())
