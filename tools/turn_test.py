#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ROS 1 node: ONE short, measured pass to learn how the car turns (F4 / dead-end turn-around).

It sends a constant command to /cmd_vel (forward or reverse, with a steering value) for a few seconds,
records every LiDAR scan with the command next to it, and stops by itself. tools/turn_analysis.py then
reads the log and works out the real turning radius and whether steering is the same in reverse. Nothing
else is needed: no ruler, no stopwatch.

Safe by construction (this car has no bumper and no brake):
  * without --drive nothing is sent: it only listens and logs, so the guard can be checked first;
  * |linear| <= 0.20, |angular| <= 0.60 (the same steering limit the autonomous code already uses),
    at most 8 s, a countdown of at least 3 s, and one pass per run so you reposition the car in between;
  * it refuses to start when no /scan message arrives within 3 s;
  * the guard looks at the LiDAR in the direction of travel (+-100 degrees, so the sides count when turning)
    and stops the car when anything is closer than --stop-m (default 0.30 m from the LiDAR centre);
  * it stops when the scans stop for 0.5 s, on Ctrl+C, and /jetracer stops the car 1 s after the last
    command if this node dies.
Leave a free area of about 1.2 m across, with walls or furniture in view of the LiDAR (an empty
open field gives the analysis nothing to measure against). Someone stands next to the car.

  python tools/turn_test.py --linear 0.15 --angular 0.4 --seconds 5 --drive

Python 2.7 (the car's working rospy) or 3.6+.
"""
from __future__ import print_function

import argparse
import io
import json
import math
import os
import sys
import threading
import time

COMMAND_TOPIC = "/cmd_vel"
MAX_LINEAR = 0.20
MIN_LINEAR = 0.10
MAX_ANGULAR = 0.60
MAX_SECONDS = 8.0
MIN_COUNTDOWN_S = 3
MAX_COUNTDOWN_S = 60
SCAN_PREFLIGHT_S = 3.0
MAX_SCAN_AGE_S = 0.5      # no scan for this long: stop
SEND_HZ = 10              # /jetracer zeroes the command after 1 s without a message
REST_S = 2.0              # keep logging after the stop, so the analysis sees the car standing still
GUARD_SECTOR_DEG = 100.0  # half-width of the sector watched in the direction of travel
LIDAR_YAW_DEG = 180.0     # configs/smartcity_gap.json: the LiDAR 0 degree axis points to the car's rear


def validate_pass(linear, angular, seconds, stop_m, countdown):
    """Raise ValueError when the requested pass is outside what this tool is allowed to do."""
    if not MIN_LINEAR <= abs(linear) <= MAX_LINEAR:
        raise ValueError("|linear| must be between {:.2f} and {:.2f} m/s".format(MIN_LINEAR, MAX_LINEAR))
    if abs(angular) > MAX_ANGULAR:
        raise ValueError("|angular| must be at most {:.2f}".format(MAX_ANGULAR))
    if not 0 < seconds <= MAX_SECONDS:
        raise ValueError("--seconds must be between 0 and {:.0f}".format(MAX_SECONDS))
    if not 0.2 <= stop_m <= 1.0:
        raise ValueError("--stop-m must be between 0.2 and 1.0 m")
    if not MIN_COUNTDOWN_S <= countdown <= MAX_COUNTDOWN_S:
        raise ValueError("--countdown must be between {} and {} s".format(MIN_COUNTDOWN_S, MAX_COUNTDOWN_S))


def nearest_in_travel_m(angle_min, increment, ranges, range_min, range_max, travel_sign, lidar_yaw_deg=LIDAR_YAW_DEG):
    """Smallest valid LiDAR return within +-GUARD_SECTOR_DEG of the direction of travel, from the LiDAR centre.

    travel_sign +1 = forward (the car's front is car-frame angle 0), -1 = reverse (angle 180)."""
    centre = 0.0 if travel_sign > 0 else math.pi
    half = math.radians(GUARD_SECTOR_DEG)
    yaw = math.radians(lidar_yaw_deg)
    nearest = None
    for index, distance in enumerate(ranges):
        distance = float(distance)
        if math.isnan(distance) or math.isinf(distance) or not range_min <= distance <= range_max:
            continue
        angle = angle_min + index * increment + yaw - centre
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if abs(angle) <= half and (nearest is None or distance < nearest):
            nearest = distance
    return nearest


class Pass(object):
    """The state of one pass: 'go' until the time is up or the guard trips, then 'rest', then 'done'."""

    def __init__(self, linear, angular, seconds, stop_m, now):
        self.linear, self.angular, self.seconds, self.stop_m = linear, angular, seconds, stop_m
        self._now = now
        self._lock = threading.RLock()
        self.began = now()
        self.last_scan_at = self.began
        self.state = "go"
        self.reason = None
        self.rest_began = None
        self.nearest_m = None

    def on_scan(self, nearest_m):
        with self._lock:
            now = self._now()
            self.last_scan_at = now
            self.nearest_m = nearest_m
            if self.state == "go" and nearest_m is not None and nearest_m < self.stop_m:
                self._stop("obstacle_too_close", now)

    def tick(self):
        """Call at SEND_HZ; returns the (linear, angular) to send now."""
        with self._lock:
            now = self._now()
            if self.state == "go":
                if now - self.last_scan_at > MAX_SCAN_AGE_S:
                    self._stop("no_scan", now)
                elif now - self.began >= self.seconds:
                    self._stop("time_up", now)
            elif self.state == "rest" and now - self.rest_began >= REST_S:
                self.state = "done"
            return self.command()

    def command(self):
        with self._lock:
            return (self.linear, self.angular) if self.state == "go" else (0.0, 0.0)

    def abort(self, reason):
        with self._lock:
            if self.state == "go":
                self._stop(reason, self._now())

    def _stop(self, reason, now):
        self.state, self.reason, self.rest_began = "rest", reason, now


def _round(values):
    out = []
    for value in values:
        value = float(value)
        out.append(None if math.isnan(value) or math.isinf(value) else round(value, 3))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--linear", type=float, required=True, help="m/s command, negative = reverse")
    parser.add_argument("--angular", type=float, required=True,
                        help="steering command, positive = left when going forward (verified 14/12)")
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--stop-m", type=float, default=0.30, help="stop when anything is closer than this (from the LiDAR)")
    parser.add_argument("--drive", action="store_true", help="SEND COMMANDS: the car moves. Without it, only listens")
    parser.add_argument("--countdown", type=int, default=5)
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--log-dir", default="logs")
    args = parser.parse_args(argv)
    try:
        validate_pass(args.linear, args.angular, args.seconds, args.stop_m, args.countdown)
    except ValueError as exc:
        print("Refused: {}".format(exc), file=sys.stderr)
        return 1

    import rospy
    from sensor_msgs.msg import LaserScan
    rospy.init_node("turn_test", anonymous=True)
    if not os.path.isdir(args.log_dir):
        os.makedirs(args.log_dir)
    log_path = os.path.join(args.log_dir, "turntest_{}.jsonl".format(time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())))
    travel_sign = 1 if args.linear > 0 else -1

    drive = None
    if args.drive:
        from geometry_msgs.msg import Twist
        publisher = rospy.Publisher(COMMAND_TOPIC, Twist, queue_size=1)

        def drive(linear, angular):
            command = Twist()
            command.linear.x, command.angular.z = linear, angular
            publisher.publish(command)

    try:
        try:
            rospy.wait_for_message(args.scan_topic, LaserScan, timeout=SCAN_PREFLIGHT_S)
        except rospy.ROSException:
            raise ValueError("no_scan_before_start: no {} message in {:.0f} s; nothing was sent".format(
                args.scan_topic, SCAN_PREFLIGHT_S))
        if args.drive:
            for left in range(args.countdown, 0, -1):
                print("DRIVE: the car moves in {} s (Ctrl+C to cancel)".format(left))
                rospy.sleep(1.0)
    except ValueError as exc:
        print("Refused: {}".format(exc), file=sys.stderr)
        return 1
    except rospy.ROSInterruptException:
        print("Cancelled; nothing was sent.")
        return 0

    stream = io.open(log_path, "w", encoding="utf-8")

    def write(record):
        text = json.dumps(record, sort_keys=True)
        stream.write(text.decode("utf-8") if isinstance(text, bytes) else text)
        stream.write(u"\n")
        stream.flush()

    run = Pass(args.linear, args.angular, args.seconds, args.stop_m, rospy.get_time)
    write({"type": "meta", "tool": "turn_test", "linear": args.linear, "angular": args.angular,
           "seconds": args.seconds, "stop_m": args.stop_m, "drive": args.drive, "scan_topic": args.scan_topic,
           "guard_sector_deg": GUARD_SECTOR_DEG, "lidar_yaw_deg": LIDAR_YAW_DEG, "send_hz": SEND_HZ,
           "started_unix": time.time()})
    lock = threading.RLock()
    log_open = {"yes": True}  # a dict: Python 2.7 has no nonlocal

    def halt():
        with lock:
            run.abort("interrupted")
            if drive:
                for _ in range(3):  # a stop that a one-slot publisher queue could drop is sent again
                    drive(0.0, 0.0)
                    time.sleep(0.03)

    def on_scan(message):
        with lock:
            if not log_open["yes"]:  # a late scan after the log was closed: rospy still calls us until exit
                return
            nearest =nearest_in_travel_m(message.angle_min, message.angle_increment, message.ranges,
                                          message.range_min, message.range_max, travel_sign)
            run.on_scan(nearest)
            linear, angular = run.command()
            write({"type": "scan", "t": rospy.get_time(), "stamp": message.header.stamp.to_sec(),
                   "state": run.state, "cmd_linear": linear if args.drive else 0.0,
                   "cmd_angular": angular if args.drive else 0.0, "nearest_m": nearest,
                   "angle_min": message.angle_min, "angle_increment": message.angle_increment,
                   "range_min": message.range_min, "range_max": message.range_max,
                   "ranges": _round(message.ranges)})

    rospy.on_shutdown(halt)
    rospy.Subscriber(args.scan_topic, LaserScan, on_scan, queue_size=1)
    print("{} pass: linear {:+.2f}, angular {:+.2f}, {:.1f} s. Log: {}".format(
        "DRIVE" if args.drive else "SHADOW (no command)", args.linear, args.angular, args.seconds, log_path))
    rate = rospy.Rate(SEND_HZ)
    try:
        while not rospy.is_shutdown():
            with lock:
                linear, angular = run.tick()
                if drive:
                    drive(linear, angular)
                finished = run.state == "done"
            if finished:
                break
            rate.sleep()
    except rospy.ROSInterruptException:
        pass
    finally:
        halt()
        with lock:  # on_scan writes under this lock, so it can never hit a closed file
            write({"type": "end", "reason": run.reason or "interrupted", "nearest_m": run.nearest_m})
            log_open["yes"] = False
            stream.close()
    print("Stopped ({}). Log: {}".format(run.reason or "interrupted", log_path))
    return 0


if __name__ == "__main__":
    sys.exit(main())
