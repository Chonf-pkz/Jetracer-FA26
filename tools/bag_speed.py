#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Speed of a run from a bag: wheel odometry against the commanded speed. Laptop only (needs rosbags).

Uses /odom_raw (nav_msgs/Odometry) and /cmd_vel. /odom_raw is NOT yet calibrated against a
tape measure on jetracer-5: before trusting these numbers, drive a marked straight distance and
compare. Output is Vietnamese without accents so any terminal can show it.
"""
import argparse
import math
import sys

MOVING_MPS = 0.02  # twist below this counts as standing still
MAX_STEP_S = 1.0   # a longer gap between messages is not counted as time


def odom_stats(samples):
    """samples: (seconds, x, y, linear_x) in time order."""
    if len(samples) < 2:
        raise ValueError("need at least 2 odometry messages")
    path, moving = 0.0, 0.0
    for (t0, x0, y0, v0), (t1, x1, y1, _) in zip(samples, samples[1:]):
        path += math.hypot(x1 - x0, y1 - y0)
        if abs(v0) > MOVING_MPS:
            moving += min(max(t1 - t0, 0.0), MAX_STEP_S)
    return {
        "duration_s": round(samples[-1][0] - samples[0][0], 1),
        "path_m": round(path, 2),
        "net_m": round(math.hypot(samples[-1][1] - samples[0][1], samples[-1][2] - samples[0][2]), 2),
        "moving_s": round(moving, 1),
        "mean_speed_while_moving_mps": round(path / moving, 3) if moving > 0 else None,
        "max_twist_mps": round(max(abs(s[3]) for s in samples), 3),
    }


def cmd_stats(samples):
    """samples: (seconds, linear_x) in time order."""
    commanded, weighted = 0.0, 0.0
    for (t0, v0), (t1, _) in zip(samples, samples[1:]):
        step = min(max(t1 - t0, 0.0), MAX_STEP_S)
        if v0 > 0:
            commanded += step
            weighted += step * v0
    return {
        "commanded_s": round(commanded, 1),
        "mean_commanded_mps": round(weighted / commanded, 3) if commanded > 0 else None,
    }


def read_bag(path, odom_topic, cmd_topic):
    from pathlib import Path
    if not Path(path).is_file():
        raise OSError("bag file does not exist: {}".format(path))
    from rosbags.highlevel import AnyReader
    odom, cmd = [], []
    with AnyReader([Path(path)]) as reader:
        wanted = [c for c in reader.connections if c.topic in (odom_topic, cmd_topic)]
        if not any(c.topic == odom_topic for c in wanted):
            raise ValueError("{} is not in the bag".format(odom_topic))
        for connection, stamp, raw in reader.messages(connections=wanted):
            message = reader.deserialize(raw, connection.msgtype)
            if connection.topic == odom_topic:
                position = message.pose.pose.position
                odom.append((stamp / 1e9, position.x, position.y, message.twist.twist.linear.x))
            else:
                cmd.append((stamp / 1e9, message.linear.x))
    return odom, cmd


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("--odom-topic", default="/odom_raw")
    parser.add_argument("--cmd-topic", default="/cmd_vel")
    args = parser.parse_args(argv)
    try:
        odom, cmd = read_bag(args.bag, args.odom_topic, args.cmd_topic)
        odom_result = odom_stats(odom)
        cmd_result = cmd_stats(cmd) if len(cmd) > 1 else None
    except (OSError, ValueError, KeyError) as exc:
        print("Refused: cannot read speed from {} ({})".format(args.bag, exc), file=sys.stderr)
        return 1
    print("Bag: {}".format(args.bag))
    print("  {} ({} tin): {} s, di duoc {} m (thang {} m), dang chay {} s".format(
        args.odom_topic, len(odom), odom_result["duration_s"], odom_result["path_m"], odom_result["net_m"],
        odom_result["moving_s"]))
    print("  TOC DO theo {} khi dang chay: {} m/s (cao nhat {} m/s); CHUA hieu chinh bang thuoc".format(
        args.odom_topic, odom_result["mean_speed_while_moving_mps"], odom_result["max_twist_mps"]))
    if cmd_result:
        print("  {}: lenh tien {} s, ga trung binh {} m/s".format(
            args.cmd_topic, cmd_result["commanded_s"], cmd_result["mean_commanded_mps"]))
    else:
        print("  {}: khong co lenh trong bag".format(args.cmd_topic))
    return 0


if __name__ == "__main__":
    sys.exit(main())
