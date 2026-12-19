"""Write the gap configs for the braking test (F2 test 4): one file per speed, nothing else changed.

The car drives straight at a wide flat barrier at a constant commanded speed and has to stop by itself. For that
the usual avoidance must not get in the way, so each file, taken from configs/smartcity_gap.json:
  * cruise_speed = slow_speed = the speed under test, no creep floor;
  * go_distance_m = slow_distance_m = 0.8 and stop_distance_m = 0.6, so the car stops while still 0.6 to 0.8 m away;
  * max_heading_deg = 5, so there is no side heading to turn to: at the barrier the only choice is stop;
  * steer_rate and side_hold_scans off.
Run it with decision_node.py --gap --braking-test --config <file> --drive --duration N (no --adaptive-speed, no
--recover), then read the logs with tools/braking_table.py. Speeds up to 0.80 m/s are allowed here, but above 0.30
m/s only with --braking-test, which refuses any config that is not one of these. Test run only: these files are
never used for the exam.

  python tools/make_braketest_config.py --out-dir configs
"""
from __future__ import print_function

import argparse
import io
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from runtime.smartcity_speed import MAX_TRIAL_SPEED_MPS  # noqa: E402
DEFAULT_SOURCE = os.path.join(HERE, "..", "configs", "smartcity_gap.json")
SPEEDS = (0.15, 0.20, 0.25, 0.30)
STOP_M, GO_M = 0.6, 0.8


def make(config, speed):
    result = dict(config)
    result.update(cruise_speed=speed, slow_speed=speed, stop_distance_m=STOP_M, go_distance_m=GO_M,
                  slow_distance_m=GO_M, max_heading_deg=5.0, steer_rate=0.0, side_hold_scans=0)
    result.pop("creep_speed", None)
    result["provenance"] = ("BRAKING TEST, not for the exam. Made by tools/make_braketest_config.py from "
                            "smartcity_gap.json: constant speed {:.2f} m/s, stops 0.6 to 0.8 m before a barrier, "
                            "no side heading. ".format(speed) + str(config.get("provenance", "")))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source", default=DEFAULT_SOURCE)
    parser.add_argument("--out-dir", default=".")
    parser.add_argument("--speeds", type=float, nargs="+", default=list(SPEEDS))
    args = parser.parse_args(argv)
    with io.open(args.source, encoding="utf-8") as stream:
        config = json.load(stream)
    for speed in args.speeds:
        if not 0.0 < speed <= MAX_TRIAL_SPEED_MPS:
            print("Refused: the braking test goes up to {:.2f} m/s only".format(MAX_TRIAL_SPEED_MPS), file=sys.stderr)
            return 1
    if not os.path.isdir(args.out_dir):
        os.makedirs(args.out_dir)
    for speed in args.speeds:
        path = os.path.join(args.out_dir, "smartcity_braketest_{:.2f}.json".format(speed))
        with io.open(path, "w", encoding="utf-8") as stream:
            stream.write(json.dumps(make(config, speed), indent=2, sort_keys=False) + "\n")
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
