#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""The driver of lidar_drive.py on a car WITH ROS 1: /scan in, /cmd_vel out. Python 2.7 (the car's rospy) or 3.6.

Start `roslaunch jetracer slam.launch` (or the F2 notebook's ROS button) first; this program opens no serial port.

  thi.sh                              watch only: decides and logs, /cmd_vel is never advertised
  thi.sh --bench                      WHEELS OFF THE GROUND: left, right, stand still, backward
  thi.sh --drive --speed V            drives itself until Ctrl+C (or --duration seconds)
  thi.sh --drive --speed V --steer-fix   the same with the steering corrected for the speed
  thi.sh --drive --speed V --bag      also records /scan, /cmd_vel, the decisions and /odom_raw with rosbag
  thi.sh --selftest                   no ROS needed, nothing moves: escapes from a simulated dead end

Every decision is written to logs/decision_<UTC>.jsonl and published on /smartcity/decision with the stamp of the scan
it came from. Commands are repeated at 20 Hz by a thread that sends zero when decisions stop for 0.4 s; /jetracer
itself stops the car 1 s after the last command. It refuses to drive when another node publishes /cmd_vel.
"""
from __future__ import division, print_function

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import lidar_drive as ld  # noqa: E402
from runtime.decision_log import DecisionLog  # noqa: E402

SCAN_TOPIC, DRIVE_TOPIC, DECISION_TOPIC, ODOM_TOPIC = "/scan", "/cmd_vel", "/smartcity/decision", "/odom_raw"
CAMERA_TOPIC = "/csi_cam_0/image_raw"
COMMAND_HZ = 20.0
SCAN_WAIT_S = 5.0
CAMERA_BAG_GB = 6.0  # 240 s of raw camera pictures were 4.45 GB (13/12)


def say(text):
    print(text)
    sys.stdout.flush()


def to_bins(message, yaw_deg):
    """Any LaserScan -> 360 ranges, bin i = car heading i degrees (0 ahead, + left)."""
    out = [float("inf")] * ld.BINS
    low, high = max(ld.RANGE_MIN_M, message.range_min), min(ld.RANGE_MAX_M, message.range_max)
    for i, distance in enumerate(message.ranges):
        if low <= distance <= high:  # false for nan and inf
            index = int(round(math.degrees(message.angle_min + i * message.angle_increment) + yaw_deg)) % ld.BINS
            if distance < out[index]:
                out[index] = distance
    return out


class Commander(object):
    """Keeps sending the newest command; the same interface as lidar_drive.Motor."""

    def __init__(self, publish):
        self.publish, self.telemetry = publish, None
        self.lock, self.command, self.at, self.closed = threading.Lock(), (0.0, 0.0), ld.clock_s(), False
        self.thread = threading.Thread(target=self._loop)
        self.thread.daemon = True
        self.thread.start()

    def _loop(self):
        while True:
            with self.lock:
                if self.closed:
                    return
                if ld.clock_s() - self.at > ld.COMMAND_TIMEOUT_S:
                    self.command = (0.0, 0.0)
                self.publish(*self.command)
            time.sleep(1.0 / COMMAND_HZ)

    def send(self, linear, angular):
        if not (-ld.MAX_REVERSE_MPS <= linear <= ld.MAX_TRIAL_SPEED_MPS and abs(angular) <= ld.MAX_ANGULAR):
            linear = angular = 0.0  # also for nan
        with self.lock:
            self.command, self.at = (linear, angular), ld.clock_s()
            if not self.closed:
                self.publish(linear, angular)

    def close(self):
        with self.lock:
            already, self.closed = self.closed, True
        for _ in range(0 if already else 10):
            self.publish(0.0, 0.0)
            time.sleep(0.03)


class Driver(object):
    """One step per scan. Knows nothing about ROS except the shape of a LaserScan."""

    def __init__(self, pilot, log, publish, motor=None, yaw_deg=180.0, wall=time.time):
        self.pilot, self.log, self.publish, self.motor = pilot, log, publish, motor
        self.yaw_deg, self.wall = yaw_deg, wall
        self.max_age = pilot.config["max_scan_age_s"]
        self.scans, self.last_state, self.last_print = 0, None, 0.0

    def step(self, message, driving, note=""):
        """``message`` None: no usable scan for too long."""
        stamp = None if message is None else message.header.stamp.to_sec()
        if message is not None and self.wall() - stamp > self.max_age:
            message = None
        if message is None:
            ranges, (decision, linear, angular) = None, self.pilot.lost()
        else:
            self.scans += 1
            ranges = to_bins(message, self.yaw_deg)
            decision, linear, angular = self.pilot.decide(ranges, driving)
        if not driving:
            linear = angular = 0.0
        if self.motor is not None:
            self.motor.send(linear, angular)
        record = self.log.log(dict(decision, driving=driving, sent_linear=linear, sent_angular=angular,
                                   telemetry=None if self.motor is None else self.motor.telemetry,
                                   ranges_mm=ld.millimetres(ranges)), {"scan": stamp})
        self.publish(json.dumps(record, sort_keys=True))
        state, now = (decision["state"], decision["reason"]), ld.clock_s()
        if state != self.last_state or now - self.last_print > 1.0:
            self.last_state, self.last_print = state, now
            say(ld.describe(decision, linear, angular, ranges) + note)


def check_drive_topic(state, me):
    """``state`` is rosgraph's getSystemState(): refuse a second driver and a missing motor node."""
    publishers, subscribers = [dict((topic, nodes) for topic, nodes in part) for part in state[:2]]
    others = sorted(set(publishers.get(DRIVE_TOPIC, [])) - set([me]))
    if others:
        raise RuntimeError("{} already gets commands from {}. Stop that program first".format(
            DRIVE_TOPIC, ", ".join(others)))
    if not subscribers.get(DRIVE_TOPIC):
        raise RuntimeError("no node listens to {}: /jetracer is not running".format(DRIVE_TOPIC))


def mounting_yaw(rospy, frame):
    """The LiDAR's yaw in degrees from the car's own /tf, or None."""
    try:
        import tf
        listener = tf.TransformListener()
        listener.waitForTransform("base_footprint", frame, rospy.Time(0), rospy.Duration(3.0))
        _, rotation = listener.lookupTransform("base_footprint", frame, rospy.Time(0))
        return math.degrees(tf.transformations.euler_from_quaternion(rotation)[2])
    except Exception as exc:
        say("Note: LiDAR mounting not read from /tf ({}); check left and right by hand".format(exc))
        return None


def start_bag(path, camera):
    disk = os.statvfs(os.path.dirname(path))
    free = disk.f_bavail * disk.f_frsize / 1e9
    if free < (CAMERA_BAG_GB if camera else 0.5):
        raise RuntimeError("only {:.1f} GB free, not enough for the bag".format(free))
    topics = [SCAN_TOPIC, DRIVE_TOPIC, DECISION_TOPIC, ODOM_TOPIC] + ([CAMERA_TOPIC] if camera else [])
    # Its own session, so that Ctrl+C does not close the bag before the car's last commands.
    def own_session():
        os.setsid()
        signal.signal(signal.SIGINT, signal.SIG_DFL)  # started with & from a script it would be ignored: no clean end

    return subprocess.Popen(["rosbag", "record", "-O", path] + topics, preexec_fn=own_session)


def stop_bag(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    end = ld.clock_s() + 15
    while process.poll() is None and ld.clock_s() < end:
        time.sleep(0.1)
    if process.poll() is None:
        say("WARNING: rosbag is still closing the file; do not switch the car off yet")


def run(args):
    import rosgraph
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    if not rosgraph.is_master_online():
        raise RuntimeError("ROS is not running. Start slam.launch first")
    rospy.init_node("smartcity_lidar_drive", disable_signals=True)
    newest, motor, bag, log = [None], None, None, None
    rospy.Subscriber(SCAN_TOPIC, LaserScan, lambda message: newest.__setitem__(0, message), queue_size=1)
    try:
        if args.drive or args.bench:
            check_drive_topic(rosgraph.Master(rospy.get_name()).getSystemState(), rospy.get_name())
        if not args.bench:
            end = ld.clock_s() + SCAN_WAIT_S
            while newest[0] is None:
                if ld.clock_s() > end:
                    raise RuntimeError("no {} in {:.0f} s: the LiDAR node sends nothing".format(SCAN_TOPIC, SCAN_WAIT_S))
                time.sleep(0.02)
            yaw = mounting_yaw(rospy, newest[0].header.frame_id)
            if yaw is not None:
                off = abs((yaw - args.lidar_yaw + 180.0) % 360.0 - 180.0)
                say("LiDAR: {} beams, turned {:.0f} degrees".format(len(newest[0].ranges), yaw))
                if off > 5.0:
                    raise RuntimeError("this car's /tf says the LiDAR is turned {0:.0f} degrees, not {1:.0f}. Check left "
                                       "and right by hand with --lidar-yaw {0:.0f}".format(yaw, args.lidar_yaw))
        if args.drive or args.bench:
            command_publisher = rospy.Publisher(DRIVE_TOPIC, Twist, queue_size=1)

            def send(linear, angular):
                command = Twist()
                command.linear.x, command.angular.z = linear, angular
                command_publisher.publish(command)

            motor = Commander(send)

            def on_odom(message):
                motor.telemetry = {"speed_mps": round(message.twist.twist.linear.x, 3),
                                   "yaw_rate": round(message.twist.twist.angular.z, 3)}

            rospy.Subscriber(ODOM_TOPIC, Odometry, on_odom, queue_size=1)
            end = ld.clock_s() + 5
            while not command_publisher.get_num_connections():
                if ld.clock_s() > end:
                    raise RuntimeError("/jetracer did not connect to {}".format(DRIVE_TOPIC))
                time.sleep(0.05)
        if args.bench:
            return ld.bench(motor)

        if not os.path.isdir(args.log_dir):
            os.makedirs(args.log_dir)
        name = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        path = os.path.join(os.path.abspath(args.log_dir), "decision_{}.jsonl".format(name))
        decisions = rospy.Publisher(DECISION_TOPIC, String, queue_size=50)
        if args.bag or args.bag_camera:
            bag = start_bag(os.path.join(os.path.abspath(args.log_dir), "run_{}.bag".format(name)), args.bag_camera)
        log = DecisionLog(path, asynchronous=True)
        pilot = ld.Pilot(ld.load_config(args.config), args.speed, args.stop_distance)
        if args.steer_fix:
            pilot.turn_gain = ld.TURN_GAIN
        driver = Driver(pilot, log, decisions.publish, motor, args.lidar_yaw)
        began = last = ld.clock_s()
        go_at = began + args.countdown if args.drive else None
        end = None if args.duration is None else began + args.duration + (args.countdown if args.drive else 0)
        while not rospy.is_shutdown() and (end is None or ld.clock_s() < end):
            message, newest[0] = newest[0], None
            now = ld.clock_s()
            driving = go_at is not None and now >= go_at
            if message is None and now - last <= driver.max_age:
                time.sleep(0.005)
                continue
            last = now  # without scans: one stop decision per max_age
            driver.step(message, driving, "" if driving or go_at is None else "  start in {:.0f}".format(go_at - now))
            if bag is not None and bag.poll() is not None:
                say("WARNING: rosbag has ended by itself, this run is not being recorded")
                bag = None
        seconds = ld.clock_s() - began
        say("DONE: {} scans in {:.0f} s = {:.1f} Hz".format(driver.scans, seconds, driver.scans / seconds))
        return 0 if driver.scans else 1
    finally:
        if motor is not None:
            motor.close()
        if bag is not None:
            time.sleep(0.5)  # the final zero commands belong in the bag
            stop_bag(bag)
        if log is not None:
            log.close()
            say("Log: " + path)
        rospy.signal_shutdown("done")


def selftest(config, seconds=40.0):
    """Drive a point-wall model of a closed 0.4 m road with side roads behind the car. Returns 0 when it gets out."""
    def wall(x1, y1, x2, y2):
        n = int(math.hypot(x2 - x1, y2 - y1) / 0.02) + 1
        return [(x1 + (x2 - x1) * i / n, y1 + (y2 - y1) * i / n) for i in range(n + 1)]

    points = wall(0.6, -0.2, 0.6, 0.2) + wall(-4, -0.2, -4, 0.2)
    for s in (0.2, -0.2):
        points += wall(-4, s, -1.0, s) + wall(-0.5, s, 0.6, s)
        points += wall(-1.0, s, -1.0, 15 * s) + wall(-0.5, s, -0.5, 15 * s)
    pose, clock, dt = (0.0, 0.0, 0.0), [0.0], 0.13
    pilot = ld.Pilot(ld.load_config(config), 0.5, clock=lambda: clock[0])
    times, reversed_m, closest = [], 0.0, 9.0
    while clock[0] < seconds:
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        ranges = [float("inf")] * ld.BINS
        for px, py in points:
            ahead, left = (px - x) * c + (py - y) * s, (py - y) * c - (px - x) * s
            r = math.hypot(ahead, left)
            # How far the wall is outside the car's outline (negative: touched).
            closest = min(closest, max(ahead - 0.13, -0.157 - ahead, abs(left) - 0.09))
            if r >= ld.RANGE_MIN_M:
                i = int(round(math.degrees(math.atan2(left, ahead)))) % ld.BINS
                ranges[i] = min(ranges[i], r)
        began = time.time()
        decision, linear, angular = pilot.decide(ranges)
        times.append(time.time() - began)
        way = 0.87 * linear * dt
        reversed_m += max(0.0, -way)
        pose = ld.moved(x, y, yaw, way, angular / abs(linear) if linear else 0.0)
        clock[0] += dt
        if abs(pose[1]) > 1.2:
            break
    out = abs(pose[1]) > 1.2 and reversed_m > 0.2 and closest > 0.0
    normal = sorted(times)
    say("SELFTEST {} python {}: left the dead end in {:.0f} s, {:.1f} m backward, nearest wall {:.0f} mm".format(
        "OK" if out else "FAILED", sys.version.split()[0], clock[0], reversed_m, closest * 1000))
    say("  one decision: typical {:.0f} ms, 9 of 10 under {:.0f} ms, longest (search, standing still) {:.0f} ms; "
        "a scan takes 125 ms".format(normal[len(normal) // 2] * 1000, normal[len(normal) * 9 // 10] * 1000,
                                     normal[-1] * 1000))
    return 0 if out else 1


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ld.add_drive_args(parser)
    parser.add_argument("--selftest", action="store_true")
    parser.add_argument("--lidar-yaw", type=float, default=180.0, help="how the LiDAR is turned on the car (default 180)")
    parser.add_argument("--bag", action="store_true", help="record the run with rosbag, without the camera")
    parser.add_argument("--bag-camera", action="store_true", help="the same with camera pictures: about 1.1 GB a minute")
    return ld.check_drive_args(parser, parser.parse_args(argv))


def main(argv=None):
    args = parse_args(argv)
    if args.selftest:
        return selftest(args.config)
    ld.stop_on_signals()
    try:
        return run(args)
    except KeyboardInterrupt:
        say("STOPPED")
        return 130
    except (OSError, IOError, RuntimeError, ValueError, ImportError) as exc:
        say("Stopped: {}".format(exc))
        return 1


if __name__ == "__main__":
    sys.exit(main())
