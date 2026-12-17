#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Read-only: how far the LiDAR sees straight ahead and straight behind the car.

Use it to measure car_front_m / car_rear_m without a ruler on the body: push the car by hand until its nose
touches a flat wall, run this, read "ahead". Then turn the car round (tail to a wall) and read "behind".
It only subscribes to /scan. It publishes nothing and sends no motor command. Python 2.7 and 3.

  python measure_clearance.py                 # 3 s, +-6 degrees cone, lidar_yaw_deg from configs/smartcity_gap.json
  python measure_clearance.py --yaw 180 --cone 6 --seconds 3

A reading of "nothing" means the wall is closer than the LiDAR's minimum range (range_min of /scan): then put a
spacer of known thickness between wall and nose, and subtract it.
"""
from __future__ import division, print_function

import argparse
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def cone_min(angle_min, increment, ranges, range_min, range_max, centre_deg, half_deg):
    """Nearest valid return within +-half_deg of centre_deg (laser frame, degrees), or None."""
    best = None
    for index, distance in enumerate(ranges):
        distance = float(distance)
        if math.isnan(distance) or math.isinf(distance) or not range_min <= distance <= range_max:
            continue
        angle = math.degrees(angle_min + index * increment)
        offset = (angle - centre_deg + 180.0) % 360.0 - 180.0
        if abs(offset) <= half_deg and (best is None or distance < best):
            best = distance
    return best


def median(values):
    values = sorted(values)
    return values[len(values) // 2] if values else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--yaw", type=float, help="lidar_yaw_deg (default: from configs/smartcity_gap.json)")
    parser.add_argument("--cone", type=float, default=6.0, help="half width of the cone, degrees")
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--topic", default="/scan")
    parser.add_argument("--spacer", type=float, default=0.0,
                        help="thickness (m) of a flat spacer put between the car and the wall; subtracted from the result")
    args = parser.parse_args(argv)
    yaw = args.yaw
    if yaw is None:
        here = os.path.dirname(os.path.abspath(__file__))
        # on the car the files sit flat next to decision_node.py; in the repo they are in configs/
        for path in (os.path.join(here, "smartcity_gap.json"), os.path.join(ROOT, "configs", "smartcity_gap.json")):
            if os.path.isfile(path):
                with open(path) as stream:
                    yaw = json.load(stream)["lidar_yaw_deg"]
                break
        else:
            print("smartcity_gap.json not found next to this script: pass --yaw 180", file=sys.stderr)
            return 2
    import rospy
    from sensor_msgs.msg import LaserScan
    rospy.init_node("measure_clearance", anonymous=True, disable_signals=True)
    ahead, behind, total, seen_min = [], [], [0], []

    def on_scan(msg):
        total[0] += 1
        seen_min.append(msg.range_min)
        # car angle a (0 = ahead) is laser angle a - yaw
        for store, car_deg in ((ahead, 0.0), (behind, 180.0)):
            value = cone_min(msg.angle_min, msg.angle_increment, msg.ranges, msg.range_min, msg.range_max,
                             car_deg - yaw, args.cone)
            if value is not None:
                store.append(value)

    rospy.Subscriber(args.topic, LaserScan, on_scan, queue_size=1)
    rospy.sleep(args.seconds)
    print("scans: {}   lidar_yaw_deg: {}   cone: +-{} deg   LiDAR range_min: {} m   spacer: {} m".format(
        total[0], yaw, args.cone, seen_min[0] if seen_min else "?", args.spacer))
    for name, store in (("ahead", ahead), ("behind", behind)):
        if store:
            print("{:7s} median {:.3f} m   min {:.3f} m   max {:.3f} m   ({} of {} scans had a return)".format(
                name, median(store), min(store), max(store), len(store), total[0]))
            if args.spacer:
                print("{:7s} minus spacer: {:.3f} m".format("", median(store) - args.spacer))
        else:
            print("{:7s} nothing in range ({} scans)".format(name, total[0]))
    return 0 if total[0] else 1


if __name__ == "__main__":
    sys.exit(main())
