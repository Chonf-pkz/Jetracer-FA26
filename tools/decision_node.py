#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ROS 1 node: run the LiDAR avoidance logic live on the car.

It subscribes to the scan, decides, writes a decision log and publishes the same
record on /smartcity/decision so that `rosbag record` keeps it next to the
camera and LiDAR (rule 8.6e (ii)).

By default (shadow mode) it publishes NO drive command and the car does not move.
With --drive it also sends each decision to /cmd_vel, so the car drives itself:
straight, around obstacles, or stop. It does not follow lanes, does not return to
its line after avoiding and does not see anything below the LiDAR plane.
Ctrl+C sends a stop; if the node dies, /jetracer stops the car after 1 s.

The camera is not an input of this decision; it is only recorded in the bag.

Python 2.7 (the car's working rospy) or 3.6+.
"""
from __future__ import print_function

import argparse
import hashlib
import io
import json
import os
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
# In the repo `runtime` is next to tools/; on the car it is next to this file.
ROOT = HERE if os.path.isdir(os.path.join(HERE, "runtime")) else os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from runtime import gap_follow  # noqa: E402
from runtime.decision_log import DecisionLog  # noqa: E402
from runtime.obstacle_avoidance import Avoider, load_config  # noqa: E402

DECISION_TOPIC = "/smartcity/decision"
WATCHDOG_HZ = 10
DRIVE_TOPIC = "/cmd_vel"
MAX_DRIVE_S = 300.0  # the longest timed run in the rules; a self-driving run always ends by itself
COUNTDOWN_S = 3
MAX_COUNTDOWN_S = 60  # long enough to start the recorder after this node, before the car moves


class Decider(object):
    """Turns scans into logged, published decisions. Knows nothing about ROS setup."""

    def __init__(self, avoider, log, publish, now, drive=None):
        """``drive(linear, angular)`` sends a command to the car; None means shadow mode."""
        self._avoider, self._log, self._publish, self._now = avoider, log, publish, now
        self._drive = drive
        # Re-entrant: the shutdown hook can interrupt the main thread while it holds the lock.
        self._lock = threading.RLock()
        self._last_scan_at = now()
        self._state = None
        self._closed = False

    def on_scan(self, message):
        with self._lock:
            if self._closed:
                return
            now = self._now()
            self._last_scan_at = now
            stamp = message.header.stamp.to_sec()
            decision = self._avoider.decide(
                message.angle_min, message.angle_increment, message.ranges,
                message.range_min, message.range_max, scan_age_s=now - stamp)
            self._emit(decision, stamp)

    def watchdog(self):
        with self._lock:
            if self._closed or self._now() - self._last_scan_at <= self._avoider.config["max_scan_age_s"]:
                return
            self._emit(self._avoider.lost_scan(), None)

    def halt(self):
        """Stop the car and send nothing but that from now on."""
        with self._lock:
            drive, self._drive = self._drive, None
            if drive:
                drive(0.0, 0.0)

    def close(self):
        with self._lock:
            self.halt()
            self._closed = True
            self._log.close()

    def _emit(self, decision, stamp):
        if self._drive:
            self._drive(decision["linear"], decision["angular"])
        record = self._log.log(dict(decision, driving=self._drive is not None), {"scan": stamp})
        self._publish(json.dumps(record, sort_keys=True))
        if decision["state"] != self._state:
            self._state = decision["state"]
            print("{:12s} {}  free={}".format(self._state, decision["reason"], decision.get("free_m", "-")))


def _sha256(path):
    with open(path, "rb") as stream:
        return hashlib.sha256(stream.read()).hexdigest()


def _default_config(name):
    local = os.path.join(HERE, name)
    return local if os.path.isfile(local) else os.path.join(ROOT, "configs", name)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gap", action="store_true",
                        help="follow the largest free heading instead of the fixed avoidance lanes")
    parser.add_argument("--config", help="default: smartcity_avoidance.json, or smartcity_gap.json with --gap")
    parser.add_argument("--log-dir", default="logs")
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--only-side", choices=("left", "right"), help="forbid avoiding to the other side")
    parser.add_argument("--duration", type=float, help="stop automatically after N seconds")
    parser.add_argument("--drive", action="store_true",
                        help="SEND DRIVE COMMANDS: the car moves. Needs --duration (at most {:.0f} s)".format(
                            MAX_DRIVE_S))
    parser.add_argument("--countdown", type=int, default=COUNTDOWN_S,
                        help="seconds to wait before the car moves, {}..{} (default {}); use a long one to "
                             "start the recorder after this node".format(COUNTDOWN_S, MAX_COUNTDOWN_S, COUNTDOWN_S))
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    try:
        import rospy
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
    except ImportError as exc:
        print("ROS is not importable ({}). Source the car's ROS setup.bash first.".format(exc), file=sys.stderr)
        return 1
    if args.drive and not (args.duration and 0 < args.duration <= MAX_DRIVE_S):
        print("Refused: --drive needs --duration between 0 and {:.0f} seconds".format(MAX_DRIVE_S), file=sys.stderr)
        return 1
    if not COUNTDOWN_S <= args.countdown <= MAX_COUNTDOWN_S:
        print("Refused: --countdown must be between {} and {} seconds".format(COUNTDOWN_S, MAX_COUNTDOWN_S),
              file=sys.stderr)
        return 1
    mode = "drive" if args.drive else "shadow, no drive command"
    sides = (args.only_side,) if args.only_side else ("left", "right")
    logic = "gap_follow" if args.gap else "obstacle_avoidance"
    args.config = args.config or _default_config("smartcity_gap.json" if args.gap else "smartcity_avoidance.json")
    try:
        config = gap_follow.load_config(args.config) if args.gap else load_config(args.config)
        if not os.path.isdir(args.log_dir):
            os.makedirs(args.log_dir)
        started = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        log_path = os.path.join(args.log_dir, "decision_{}.jsonl".format(started))
        log = DecisionLog(log_path, asynchronous=True)  # a busy disk must not stall the driving loop
    except (ValueError, IOError, OSError) as exc:
        print("Refused: {}".format(exc), file=sys.stderr)
        return 1
    # Which parameters and code made these decisions.
    meta = json.dumps({
        "started_utc": started, "host": socket.gethostname(), "mode": mode,
        "scan_topic": args.scan_topic, "decision_topic": DECISION_TOPIC, "allowed_sides": list(sides),
        "config": config, "config_sha256": _sha256(args.config),
        "logic": logic,
        "logic_sha256": _sha256(os.path.join(ROOT, "runtime", logic + ".py")),
    }, indent=2, sort_keys=True)
    with io.open(log_path + ".meta.json", "w", encoding="utf-8") as stream:
        stream.write(meta.decode("utf-8") if isinstance(meta, bytes) else meta)

    rospy.init_node("smartcity_decision")
    publisher = rospy.Publisher(DECISION_TOPIC, String, queue_size=50)
    drive = None
    if args.drive:
        from geometry_msgs.msg import Twist
        command_publisher = rospy.Publisher(DRIVE_TOPIC, Twist, queue_size=1)

        def drive(linear, angular):
            command = Twist()
            command.linear.x, command.angular.z = linear, angular
            command_publisher.publish(command)

        try:
            for left in range(args.countdown, 0, -1):
                if left <= COUNTDOWN_S or left % 5 == 0:
                    print("DRIVE mode: the car starts in {} s (Ctrl+C to cancel)".format(left))
                rospy.sleep(1.0)
        except rospy.ROSInterruptException:
            log.close()
            print("Cancelled; nothing was sent.")
            return 0
    method = gap_follow.GapFollower if args.gap else Avoider
    decider = Decider(method(config, sides), log, publisher.publish, rospy.get_time, drive)
    rospy.on_shutdown(decider.halt)  # runs while the publishers are still open
    rospy.Subscriber(args.scan_topic, LaserScan, decider.on_scan, queue_size=1)
    if args.drive:
        print("DRIVE mode: sending commands for {:.0f} s. Log: {}".format(args.duration, log_path))
    else:
        print("SHADOW mode: no drive command is sent. Log: {}".format(log_path))
    began, rate = rospy.get_time(), rospy.Rate(WATCHDOG_HZ)
    try:
        while not rospy.is_shutdown():
            if args.duration and rospy.get_time() - began >= args.duration:
                break
            decider.watchdog()
            rate.sleep()
    except rospy.ROSInterruptException:
        pass
    finally:
        decider.close()
    print("Stopped. Log: {}".format(log_path))
    return 0


if __name__ == "__main__":
    sys.exit(main())
