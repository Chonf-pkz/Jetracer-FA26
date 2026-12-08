"""Read active ROS topic names and message types without changing car state."""

from __future__ import print_function

import argparse
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path


LIMITATIONS = (
    "Topic names and message types only. This does not show publish rate, "
    "continuity, timestamps, frame IDs, or that any topic feeds the decision "
    "pipeline. A missing topic is not proof that the sensor is absent."
)


class ProbeError(Exception):
    pass


def _command(argv):
    try:
        result = subprocess.run(
            argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            universal_newlines=True, timeout=20, check=False,
        )
    except (OSError, ValueError, subprocess.TimeoutExpired) as exc:
        # ValueError covers undecodable CLI output under a non-UTF-8 locale.
        raise ProbeError("Cannot run {}: {}".format(argv[0], exc))
    if result.returncode != 0:
        detail = result.stderr.strip() or result.stdout.strip() or "no detail"
        raise ProbeError("{} failed: {}".format(" ".join(argv), detail))
    return result.stdout


def collect_topics(ros="auto", which=None, command=None):
    """Return an inventory; callers may inject fake CLI functions for tests."""
    which = which or shutil.which
    command = command or _command
    has_ros1 = bool(which("rostopic"))
    has_ros2 = bool(which("ros2"))
    if ros == "auto":
        if has_ros1 and has_ros2:
            raise ProbeError("Both ROS CLIs found; select --ros 1 or --ros 2")
        ros = "1" if has_ros1 else "2" if has_ros2 else None
    if ros is None or (ros == "1" and not has_ros1) or (ros == "2" and not has_ros2):
        raise ProbeError(
            "ROS CLI unavailable; source the car's ROS environment first. "
            "This does not mean the camera or LiDAR is absent: they may use "
            "a direct API instead of ROS."
        )

    topics = []
    if ros == "1":
        names = [line.strip() for line in command(["rostopic", "list"]).splitlines()]
        for name in names:
            if not name:
                continue
            if not name.startswith("/"):
                raise ProbeError("Unexpected ROS 1 topic name: {}".format(name))
            try:
                msg_type = command(["rostopic", "type", name]).strip()
            except ProbeError as exc:
                # One unreadable topic must not hide the others; keep it visible.
                topics.append({"name": name, "type": None, "error": str(exc)})
                continue
            if not msg_type:
                topics.append({"name": name, "type": None,
                               "error": "rostopic type returned no message type"})
                continue
            topics.append({"name": name, "type": msg_type})
    else:
        for line in command(["ros2", "topic", "list", "-t"]).splitlines():
            if not line.strip():
                continue
            match = re.match(r"^(/\S+)\s+\[([^\]]+)\]$", line.strip())
            if not match:
                raise ProbeError("Unexpected ROS 2 topic line: {}".format(line))
            topics.append({"name": match.group(1), "type": match.group(2)})

    names = [topic["name"] for topic in topics]
    if len(names) != len(set(names)):
        raise ProbeError("Duplicate topic names in ROS output")
    return {
        "schema_version": 1,
        "captured_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat().replace("+00:00", "Z"),
        "ros": ros,
        "environment": {key: os.environ.get(key) for key in ("ROS_DISTRO", "ROS_VERSION")},
        "limitations": LIMITATIONS,
        "topics": sorted(topics, key=lambda topic: topic["name"]),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros", choices=("auto", "1", "2"), default="auto")
    parser.add_argument("--output", type=Path, help="Save JSON; existing files are not overwritten")
    args = parser.parse_args(argv)
    try:
        inventory = collect_topics(args.ros)
        unreadable = [topic["name"] for topic in inventory["topics"] if topic.get("error")]
        if unreadable:
            print("Warning: message type unreadable for: {}".format(", ".join(unreadable)),
                  file=sys.stderr)
        payload = json.dumps(inventory, ensure_ascii=False, indent=2) + "\n"
        if args.output:
            with args.output.open("x", encoding="utf-8") as stream:
                stream.write(payload)
            print(str(args.output))
        else:
            sys.stdout.write(payload)
    except (ProbeError, OSError) as exc:
        print("Topic inventory failed: {}".format(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
