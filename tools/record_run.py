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


class RecordError(Exception):
    pass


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
    free_gb = disk_usage(_existing_parent(args.output_dir)).free / float(1024 ** 3)
    if free_gb < args.min_free_gb:
        raise RecordError("Only {:.2f} GB free (guard {:.2f} GB)".format(free_gb, args.min_free_gb))

    command = build_command(bag_path, args.topic, args.duration, args.lz4)
    print("Topics:")
    for record in records:
        print("  {}  [{}]  publishers: {}".format(
            record["name"], record["type"],
            ", ".join(record["publishers"]) or "none (idle allowed)"))
    print("Free space: {:.2f} GB".format(free_gb))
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
