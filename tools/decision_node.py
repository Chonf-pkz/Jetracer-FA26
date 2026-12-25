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
import math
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
from runtime.lidar_centering import CenteringFollower  # noqa: E402
from runtime.decision_log import DecisionLog  # noqa: E402
from runtime.obstacle_avoidance import Avoider, load_config  # noqa: E402
from runtime.recovery import BackUpRecovery  # noqa: E402
from runtime.smartcity_planner import GraphRefresher, PlannedRouteFollower  # noqa: E402
from runtime.smartcity_lap import ReturnToStart  # noqa: E402
from runtime.smartcity_race import DIRECTIONS, RaceFollower, setup_race  # noqa: E402
from runtime.smartcity_route import RouteFollower, WAYPOINT_RADIUS_M, live_pose, load_route  # noqa: E402
from runtime.smartcity_saved_map import compose, load_registration, load_saved_map  # noqa: E402
from runtime.smartcity_speed import MAX_TRIAL_SPEED_MPS, is_braking_test_config, validate_trial_speeds  # noqa: E402

DECISION_TOPIC = "/smartcity/decision"
WATCHDOG_HZ = 10
DRIVE_TOPIC = "/cmd_vel"
MAX_DRIVE_S = 300.0  # the longest timed run in the rules; a self-driving run always ends by itself
COUNTDOWN_S = 3
BRAKING_TEST_MAX_S = 30.0
SCAN_PREFLIGHT_S = 3.0  # --drive refuses to start the countdown when no scan arrives within this long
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
        self._reason = None
        self._waypoint = None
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
        waypoint = decision.get("route_waypoint")
        if (decision["state"] != self._state or waypoint != self._waypoint or
                (decision["reason"] != self._reason and
                 (decision["state"] == "stop" or decision["reason"].startswith("route_")))):
            self._state = decision["state"]
            self._reason = decision["reason"]
            self._waypoint = waypoint
            context = "  waypoint={}".format(waypoint) if waypoint is not None else ""
            print("{:12s} {}{}  free={}".format(self._state, self._reason, context, decision.get("free_m", "-")))


def _sha256(path):
    with open(path, "rb") as stream:
        return hashlib.sha256(stream.read()).hexdigest()


def _default_config(name):
    local = os.path.join(HERE, name)
    return local if os.path.isfile(local) else os.path.join(ROOT, "configs", name)


def check_route_start(route, rospy, attempts=1):
    for attempt in range(attempts):
        pose = route.get_pose()
        if pose is not None:
            if not route.direction_only:
                distance = route.start_distance(pose)
                if distance > WAYPOINT_RADIUS_M:
                    raise ValueError("route_start_mismatch: {:.2f} m from the first point (limit {:.2f} m)".format(
                        distance, WAYPOINT_RADIUS_M))
            return
        if attempt + 1 < attempts:
            rospy.sleep(0.1)
    raise ValueError("route_pose_unavailable: no recent map pose")


def check_race_start(race, rospy, attempts=1):
    for attempt in range(attempts):
        pose = race.get_pose()
        if pose is not None:
            if race.course.departure(pose, race.blocked) is None:
                raise ValueError("race_no_legal_lap: check the starting position, heading and open course arcs")
            return
        if attempt + 1 < attempts:
            rospy.sleep(0.1)
    raise ValueError("race_pose_unavailable: no recent pose in the course map session")


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gap", action="store_true",
                        help="follow the largest free heading instead of the fixed avoidance lanes")
    parser.add_argument("--config", help="default: smartcity_avoidance.json, or smartcity_gap.json with --gap")
    parser.add_argument("--adaptive-speed", action="store_true", help="adjust gap speed for clearance and steering")
    parser.add_argument("--center", action="store_true",
                        help="with --gap: keep the car between the walls using the LiDAR (runtime/lidar_centering.py)")
    parser.add_argument("--auto-route", action="store_true",
                        help="with --gap: plan the road ahead from the live /map and pose (runtime/smartcity_planner.py): "
                             "centre line, the junction turns from --turns, slowing before corners")
    parser.add_argument("--return-to-start", action="store_true",
                        help="with --auto-route: stop after leaving and returning to the starting pose")
    parser.add_argument("--race-course", help="directed course JSON in the current F2 map frame")
    parser.add_argument("--race-phase", choices=("practice", "official"))
    parser.add_argument("--race-attempt", type=int, choices=(1, 2, 3))
    parser.add_argument("--race-direction", choices=DIRECTIONS,
                        help="official laps 1 and 2 are forward and reverse; lap 3 defaults to the faster completed direction")
    parser.add_argument("--turns", default="",
                        help="with --auto-route: turns for the next junctions, e.g. left,straight,right")
    parser.add_argument("--default-turn", default="straight", choices=("left", "straight", "right"),
                        help="with --auto-route: turn at a junction once --turns has run out")
    parser.add_argument("--recover", action="store_true",
                        help="with --gap: when stuck (route_blocked, obstacle_too_close ...) back straight out a "
                             "short way, if the LiDAR sees room behind, then decide again (runtime/recovery.py). "
                             "Needs --car-rear-m. Reverse is NOT verified on the car: raise the wheels first")
    parser.add_argument("--car-rear-m", type=float,
                        help="with --recover: ruler-measured distance from the LiDAR centre to the car's rear end, m")
    parser.add_argument("--back-distance", type=float, default=0.6,
                        help="with --recover: the furthest one back-up goes, m (default 0.6; never closer than the rear "
                             "margin to what is behind). Backing further lets the LiDAR see a narrow door it faced too close to")
    parser.add_argument("--avoid-blocked", action="store_true",
                        help="with --recover: the first time the car is stuck it only backs up (0.6 m) to look again; if "
                             "it gets stuck again the direction it was facing is banned for 12 s, so the follower picks "
                             "another way instead of the same gap (free gap mode only). Does not turn the car round: in "
                             "a dead end it still gives up after 3 tries")
    parser.add_argument("--kturn", action="store_true",
                        help="with --recover (includes --avoid-blocked): back up once to look; if it is stuck again, ban "
                             "that direction and turn round in several strokes (reverse and forward with opposite "
                             "steering, the LiDAR ending each stroke), up to 4 tries in all. Dead ends. Needs room to "
                             "swing about 0.6 m across; the car moves forward AND back: stay beside it")
    parser.add_argument("--braking-test", action="store_true",
                        help="the braking test (F2 test 4): drive straight at a barrier at the constant speed of a config "
                             "from tools/make_braketest_config.py, up to 0.80 m/s, and stop by itself. Needs --gap "
                             "--drive, a soft wide barrier, a person beside the car; no other mode option, at most "
                             "{:.0f} s. The only way to drive above 0.30 m/s without a braking profile".format(
                                 BRAKING_TEST_MAX_S))
    parser.add_argument("--map-topic", default="/map")
    parser.add_argument("--map-refresh-s", type=float, default=5.0,
                        help="with --auto-route: rebuild the road graph from the newest map this often")
    parser.add_argument("--braking-profile", help="per-vehicle measured speed/stopping-distance JSON")
    parser.add_argument("--route-file", help="waypoints saved on the current ROS map by the F2 dashboard")
    parser.add_argument("--saved-map", help="F2 saved map and route bundle")
    parser.add_argument("--registration", help="F2 registration for the current ROS session")
    parser.add_argument("--route-direction", action="store_true",
                        help="use the saved route's directions and lengths from the vehicle's current position")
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
    needs_gap = (args.adaptive_speed or args.center or args.auto_route or args.recover or args.route_file or args.saved_map or
                 args.braking_profile or args.race_course)
    if needs_gap and not args.gap:
        print("Refused: F2 route, centering and adaptive speed options require --gap.", file=sys.stderr)
        return 1
    if args.braking_test:
        others = (args.adaptive_speed or args.center or args.auto_route or args.recover or args.route_file or
                  args.saved_map or args.braking_profile or args.route_direction or args.race_course)
        if not (args.gap and args.drive) or others:
            print("Refused: --braking-test needs --gap and --drive and no route, centering, recovery, adaptive "
                  "speed or braking-profile option.", file=sys.stderr)
            return 1
        if args.duration > BRAKING_TEST_MAX_S:
            print("Refused: --braking-test runs at most {:.0f} s.".format(BRAKING_TEST_MAX_S), file=sys.stderr)
            return 1
    if args.recover and not args.car_rear_m:
        print("Refused: --recover needs --car-rear-m (measure LiDAR centre to rear end with a ruler).", file=sys.stderr)
        return 1
    if args.car_rear_m is not None and not (args.recover or args.race_course):
        print("Refused: --car-rear-m only goes with --recover or --race-course.", file=sys.stderr)
        return 1
    if (args.kturn or args.avoid_blocked) and not args.recover:
        print("Refused: --kturn and --avoid-blocked only go with --recover.", file=sys.stderr)
        return 1
    turns = [t.strip() for t in args.turns.split(",") if t.strip()]
    if any(t not in ("left", "straight", "right") for t in turns) or (turns and not args.auto_route):
        print("Refused: --turns needs --auto-route and only left, straight or right.", file=sys.stderr)
        return 1
    if args.auto_route and (args.route_file or args.saved_map or args.route_direction):
        print("Refused: --auto-route cannot be combined with a drawn or saved route.", file=sys.stderr)
        return 1
    if args.return_to_start and not args.auto_route:
        print("Refused: --return-to-start requires --auto-route.", file=sys.stderr)
        return 1
    if args.race_course:
        if (args.auto_route or args.route_file or args.saved_map or args.recover or
                args.race_phase is None or args.race_attempt is None or args.car_rear_m is None):
            print("Refused: a race course needs --race-phase, --race-attempt and --car-rear-m, and supplies its "
                  "own routing and reverse recovery.", file=sys.stderr)
            return 1
    elif args.race_phase or args.race_attempt or args.race_direction:
        print("Refused: race options require --race-course.", file=sys.stderr)
        return 1
    if args.route_direction and not (args.route_file or args.saved_map):
        print("Refused: --route-direction requires a live or saved route.", file=sys.stderr)
        return 1
    if bool(args.saved_map) != bool(args.registration) or (args.saved_map and args.route_file):
        print("Refused: use --saved-map and --registration together, or select a live route.", file=sys.stderr)
        return 1
    mode = "drive" if args.drive else "shadow, no drive command"
    sides = (args.only_side,) if args.only_side else ("left", "right")
    logic = "gap_follow" if args.gap else "obstacle_avoidance"
    args.config = args.config or _default_config("smartcity_gap.json" if args.gap else "smartcity_avoidance.json")
    route = None
    race = None
    race_meta = None
    braking_profile = None
    high_speed_trial = False
    centering_params = None
    recovery_params = None
    planner_params = None
    saved_grid = None
    try:
        config = gap_follow.load_config(args.config) if args.gap else load_config(args.config)
        if args.braking_test:
            if not is_braking_test_config(config) or config["cruise_speed"] > MAX_TRIAL_SPEED_MPS:
                raise ValueError("--braking-test needs a config from tools/make_braketest_config.py with a constant "
                                 "speed of at most {:.2f} m/s".format(MAX_TRIAL_SPEED_MPS))
        elif args.gap and (args.drive or args.adaptive_speed or args.route_file or args.saved_map or args.braking_profile):
            braking_profile = validate_trial_speeds(config["cruise_speed"], config["slow_speed"], args.adaptive_speed,
                                                    args.braking_profile, config["look_ahead_m"])
        rospy.init_node("smartcity_decision")
        if args.gap:
            avoider = gap_follow.GapFollower(config, sides, adaptive_speed=args.adaptive_speed,
                                           braking_profile=braking_profile)
            high_speed_trial = avoider.high_speed_trial
            if args.center:
                avoider = CenteringFollower(avoider)
                centering_params = avoider.params
        else:
            avoider = Avoider(config, sides)
        graph_source = None
        lap = None
        if args.auto_route:
            import tf
            from nav_msgs.msg import OccupancyGrid
            latest = {}
            rospy.Subscriber(args.map_topic, OccupancyGrid, lambda message: latest.update(message=message),
                             queue_size=1)
            listener = tf.TransformListener()

            def get_grid():
                message = latest.get("message")
                if message is None:
                    return None
                info = message.info
                q = info.origin.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return ((message.header.stamp.to_nsec(), info.width, info.height), message.data, info.width,
                        info.height, info.resolution, (info.origin.position.x, info.origin.position.y, yaw))

            def get_pose():
                try:
                    return live_pose(listener, rospy)
                except tf.Exception:
                    return None

            graph_source = GraphRefresher(get_grid, args.map_refresh_s).start()
            print("Waiting for {} to build the road graph ...".format(args.map_topic))
            if not graph_source.wait_first(15.0):
                raise ValueError("no {} message in 15 s, so no road graph".format(args.map_topic))
            avoider = PlannedRouteFollower(avoider, lambda: graph_source.graph, get_pose, turns, args.default_turn)
            planner_params = avoider.params
            if args.return_to_start:
                lap = ReturnToStart(avoider, get_pose)
                avoider = lap
            print("Road graph: {} (built in {:.2f} s)".format(graph_source.graph.summary(), graph_source.build_s))
        if args.race_course:
            import rosgraph
            import tf
            course, race_meta = setup_race(args.race_course, args.log_dir, args.race_phase,
                                          args.race_attempt, args.race_direction)
            master = rosgraph.Master(rospy.get_name())

            def course_session():
                try:
                    return [rospy.get_param("/run_id", ""), master.lookupNode("/slam_gmapping")]
                except (rosgraph.MasterError, socket.error):
                    return None

            if course_session() != race_meta["session"]:
                raise ValueError("race_course_session_mismatch: course belongs to a different SLAM session")
            listener = tf.TransformListener()
            current_session = [True]

            def verify_course_session(_event):
                current_session[0] = current_session[0] and course_session() == race_meta["session"]

            monitor = rospy.Timer(rospy.Duration(0.5), verify_course_session)
            rospy.on_shutdown(monitor.shutdown)

            def get_race_pose():
                try:
                    return live_pose(listener, rospy) if current_session[0] else None
                except tf.Exception:
                    return None

            race = RaceFollower(avoider, course, get_race_pose, args.car_rear_m,
                                race_meta["learned_blocked"], race_meta["learned_caution"])
            race_meta["car_rear_m"] = race.reverse.car_rear_m
            check_race_start(race, rospy, attempts=30)
            avoider = race
        if args.route_file or args.saved_map:
            import rosgraph
            import tf
            map_source = rosgraph.Master(rospy.get_name()).lookupNode("/slam_gmapping")
            run_id = rospy.get_param("/run_id", "")
            if args.saved_map:
                saved_grid, points = load_saved_map(args.saved_map)
                transform = load_registration(args.registration, saved_grid, run_id, map_source)
                registration_current = [True]

                def verify_session(_event):
                    try:
                        same_run = (rospy.get_param("/run_id", "") == run_id and
                                    rosgraph.Master(rospy.get_name()).lookupNode("/slam_gmapping") == map_source)
                    except (rosgraph.MasterError, socket.error):
                        same_run = False
                    registration_current[0] = registration_current[0] and same_run

                registration_monitor = rospy.Timer(rospy.Duration(0.5), verify_session)
                rospy.on_shutdown(registration_monitor.shutdown)
            else:
                points = load_route(args.route_file, run_id, map_source)
            listener = tf.TransformListener()

            def get_pose():
                try:
                    if saved_grid is not None and not registration_current[0]:
                        return None
                    current = live_pose(listener, rospy)
                    if saved_grid is not None and current is not None:
                        current = compose(transform, current)
                        if not saved_grid.free(*current[:2]):
                            return None
                    return current
                except tf.Exception:
                    return None

            route = RouteFollower(avoider, points, get_pose, direction_only=args.route_direction)
            check_route_start(route, rospy, attempts=30)
            avoider = route
        if args.recover:  # outermost, so it sees the final decision of whatever drives
            recovery_options = {"back_distance_m": args.back_distance}
            if args.kturn:
                recovery_options.update(kturn_after=1, max_attempts=4, ban_s=12, ban_after=1)
            elif args.avoid_blocked:
                recovery_options.update(ban_s=12, ban_after=1)
            avoider = BackUpRecovery(avoider, args.car_rear_m, recovery_options)
            recovery_params = dict(avoider.params, car_rear_m=avoider.car_rear_m)
        if not os.path.isdir(args.log_dir):
            os.makedirs(args.log_dir)
        started = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        log_path = os.path.join(args.log_dir, "decision_{}.jsonl".format(started))
        log = DecisionLog(log_path, asynchronous=True)  # a busy disk must not stall the driving loop
    except (ValueError, IOError, OSError, ImportError, KeyError, TypeError) as exc:
        print("Refused: {}".format(exc), file=sys.stderr)
        return 1
    # Which parameters and code made these decisions.
    meta = json.dumps({
        "started_utc": started, "host": socket.gethostname(), "mode": mode,
        "scan_topic": args.scan_topic, "decision_topic": DECISION_TOPIC, "allowed_sides": list(sides),
        "config": config, "config_sha256": _sha256(args.config),
        "logic": logic,
        "logic_sha256": _sha256(os.path.join(ROOT, "runtime", logic + ".py")),
        "adaptive_speed": args.adaptive_speed,
        "auto_route": args.auto_route,
        "return_to_start": args.return_to_start,
        "race": race_meta,
        "race_sha256": _sha256(os.path.join(ROOT, "runtime", "smartcity_race.py")) if race_meta else None,
        "lap_sha256": _sha256(os.path.join(ROOT, "runtime", "smartcity_lap.py")) if args.return_to_start else None,
        "turns": turns, "default_turn": args.default_turn,
        "planner_params": planner_params,
        "planner_sha256": _sha256(os.path.join(ROOT, "runtime", "smartcity_planner.py")) if args.auto_route else None,
        "road_graph_sha256": _sha256(os.path.join(ROOT, "runtime", "road_graph.py")) if args.auto_route else None,
        "map_topic": args.map_topic if args.auto_route else None,
        "braking_test": args.braking_test,
        "recover": args.recover, "recovery_params": recovery_params,
        "recovery_sha256": _sha256(os.path.join(ROOT, "runtime", "recovery.py")) if args.recover else None,
        "centering": args.center,
        "centering_params": centering_params,
        "centering_sha256": _sha256(os.path.join(ROOT, "runtime", "lidar_centering.py")) if args.center else None,
        "high_speed_trial": high_speed_trial,
        "effective_max_scan_age_s": avoider.config["max_scan_age_s"],
        "braking_limits": braking_profile.samples if braking_profile is not None else None,
        "route_sha256": _sha256(args.route_file) if args.route_file else None,
        "route_direction": args.route_direction,
        "saved_map_id": saved_grid.map_id if saved_grid is not None else None,
        "saved_map_sha256": _sha256(args.saved_map) if args.saved_map else None,
        "registration_sha256": _sha256(args.registration) if args.registration else None,
    }, indent=2, sort_keys=True)
    with io.open(log_path + ".meta.json", "w", encoding="utf-8") as stream:
        stream.write(meta.decode("utf-8") if isinstance(meta, bytes) else meta)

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
            try:  # 18/12: three runs counted down and "drove" 25 s with no /scan at all; say so before the car waits
                rospy.wait_for_message(args.scan_topic, LaserScan, timeout=SCAN_PREFLIGHT_S)
            except rospy.ROSException:
                raise ValueError("no_scan_before_start: no {} message in {:.0f} s; check rostopic hz {} and the "
                                 "LiDAR, nothing was sent".format(args.scan_topic, SCAN_PREFLIGHT_S, args.scan_topic))
            for left in range(args.countdown, 0, -1):
                if left <= COUNTDOWN_S or left % 5 == 0:
                    print("DRIVE mode: the car starts in {} s (Ctrl+C to cancel)".format(left))
                rospy.sleep(1.0)
            if route is not None:
                check_route_start(route, rospy)
            if race is not None:
                check_race_start(race, rospy)
        except ValueError as exc:
            log.close()
            print("Refused: {}".format(exc), file=sys.stderr)
            return 1
        except rospy.ROSInterruptException:
            log.close()
            print("Cancelled; nothing was sent.")
            return 0
    decider = Decider(avoider, log, publisher.publish, rospy.get_time, drive)
    rospy.on_shutdown(decider.halt)  # runs while the publishers are still open
    rospy.Subscriber(args.scan_topic, LaserScan, decider.on_scan, queue_size=1)
    if recovery_params:  # which recovery is really running (the code on the car can be older than the laptop's)
        print("Recovery: back {back_distance_m} m, turn round from try {kturn_after} (0 = never), ban {ban_s} s after "
              "try {ban_after}, {max_attempts} tries".format(**recovery_params))
    if race_meta is not None:
        print("Race {phase} lap {attempt}: {direction}; learned blocked arcs: {learned_blocked}".format(**race_meta))
    if args.drive:
        print("DRIVE mode: sending commands for {:.0f} s. Log: {}".format(args.duration, log_path))
    else:
        print("SHADOW mode: no drive command is sent. Log: {}".format(log_path))
    began, rate = rospy.get_time(), rospy.Rate(WATCHDOG_HZ)
    try:
        while not rospy.is_shutdown():
            if lap is not None and lap.completed:
                break
            if route is not None and route.failed:
                break
            if race is not None and (race.completed or race.failed):
                break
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
