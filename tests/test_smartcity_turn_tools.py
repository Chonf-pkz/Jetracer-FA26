"""tools/turn_test.py (the pass that drives the car) and tools/turn_analysis.py (what it measures).

All of this is simulation: a car with a known turning radius is driven through a made-up room and ray-cast
into LiDAR scans, then the analysis has to get the radius and the reverse-steering answer back. It says nothing
about the real car until a pass is run on it."""
import json
import math
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from tools import turn_analysis, turn_test

GEOMETRY = {"wheelbase_m": 0.155, "lidar_ahead_of_rear_axle_m": 0.135}
SCAN_DT = 0.125

# A 4 x 3 m room with two boxes, so a scan has corners to hold on to in every direction.
SEGMENTS = []
for rect in ((0, 0, 4, 3), (2.5, 0.4, 3.1, 1.0), (0.5, 2.0, 1.3, 2.5), (3.2, 2.2, 3.8, 2.8)):
    x0, y0, x1, y1 = rect
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    SEGMENTS += [(corners[i], corners[(i + 1) % 4]) for i in range(4)]


def cast(origin, heading, mirrored, beams=360):
    ranges = []
    for index in range(beams):
        angle = -math.pi + index * 2 * math.pi / beams
        world = heading - angle if mirrored else heading + angle
        direction = np.array([math.cos(world), math.sin(world)])
        best = np.inf
        for (ax, ay), (bx, by) in SEGMENTS:
            edge = np.array([bx - ax, by - ay])
            denominator = direction[0] * edge[1] - direction[1] * edge[0]
            if abs(denominator) < 1e-12:
                continue
            diff = np.array([ax - origin[0], ay - origin[1]])
            along = (diff[0] * edge[1] - diff[1] * edge[0]) / denominator
            across = (diff[0] * direction[1] - diff[1] * direction[0]) / denominator
            if along > 0 and 0 <= across <= 1:
                best = min(best, along)
        ranges.append(best)
    return ranges


def write_pass(directory, name, linear, angular, rear_radius, speed, yaw_sign, mirrored=False, seconds=5.0,
               start=(1.0, 1.0, 0.1), drive=True, seed=1):
    """Simulate one pass and write it the way turn_test.py would. ``yaw_sign`` is the sign of the yaw rate."""
    rng = np.random.default_rng(seed)
    x, y, theta = start
    omega = yaw_sign * abs(speed) / rear_radius
    path = Path(directory) / name
    count = int((seconds + turn_test.REST_S) / SCAN_DT)
    lines = [json.dumps({"type": "meta", "tool": "turn_test", "linear": linear, "angular": angular,
                         "drive": drive, "seconds": seconds})]
    for index in range(count):
        t = index * SCAN_DT
        moving = t < seconds
        origin = (x + 0.135 * math.cos(theta), y + 0.135 * math.sin(theta))
        ranges = cast(origin, theta + math.pi, mirrored)
        ranges = [None if not math.isfinite(r) else round(r + rng.normal(0, 0.004), 3) for r in ranges]
        lines.append(json.dumps({"type": "scan", "t": t, "stamp": t, "state": "go" if moving else "rest",
                                 "cmd_linear": linear if moving else 0.0, "cmd_angular": angular,
                                 "angle_min": -math.pi, "angle_increment": 2 * math.pi / 360,
                                 "range_min": 0.15, "range_max": 12.0, "ranges": ranges, "nearest_m": 1.0}))
        if moving:
            for _ in range(25):
                step = SCAN_DT / 25
                x += math.copysign(abs(speed), linear) * math.cos(theta) * step
                y += math.copysign(abs(speed), linear) * math.sin(theta) * step
                theta += omega * step
    lines.append(json.dumps({"type": "end", "reason": "time_up"}))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return str(path)


class AnalysisTests(unittest.TestCase):
    def test_a_forward_left_arc_gives_back_the_radius_and_the_steering_angle(self):
        with tempfile.TemporaryDirectory() as directory:
            result = turn_analysis.measure(
                write_pass(directory, "turntest_a.jsonl", 0.15, 0.4, rear_radius=0.40, speed=0.13, yaw_sign=1),
                GEOMETRY)
        expected_lidar = math.hypot(0.40, 0.135)
        self.assertAlmostEqual(result["radius_lidar_m"], expected_lidar, delta=0.1 * expected_lidar)
        self.assertAlmostEqual(result["radius_rear_axle_m"], 0.40, delta=0.05)
        self.assertAlmostEqual(result["speed_mps"], 0.13, delta=0.02)
        self.assertGreater(result["yaw_rate_rad_s"], 0)
        self.assertAlmostEqual(result["steering_angle_deg"], math.degrees(math.atan(0.155 / 0.40)), delta=3.0)

    def test_a_tight_right_arc_has_a_negative_yaw_rate(self):
        with tempfile.TemporaryDirectory() as directory:
            result = turn_analysis.measure(
                write_pass(directory, "turntest_b.jsonl", 0.15, -0.6, rear_radius=0.28, speed=0.13, yaw_sign=-1),
                GEOMETRY)
        self.assertLess(result["yaw_rate_rad_s"], 0)
        self.assertAlmostEqual(result["radius_rear_axle_m"], 0.28, delta=0.05)

    def test_a_straight_pass_has_a_speed_and_no_radius(self):
        with tempfile.TemporaryDirectory() as directory:
            result = turn_analysis.measure(
                write_pass(directory, "turntest_c.jsonl", 0.15, 0.0, rear_radius=1e9, speed=0.13, yaw_sign=1,
                           start=(0.6, 1.5, 0.0), seconds=5.0), GEOMETRY)
        self.assertTrue(result["straight"])
        self.assertIsNone(result["radius_rear_axle_m"])
        self.assertAlmostEqual(result["speed_mps"], 0.13, delta=0.025)

    def test_reverse_that_keeps_the_steering_angle_is_told_apart_from_one_that_flips_it(self):
        for mirrored in (False, True):  # the LiDAR frame may be mirrored; the answer must not depend on it
            with tempfile.TemporaryDirectory() as directory:
                forward = turn_analysis.measure(write_pass(
                    directory, "turntest_f.jsonl", 0.15, 0.4, 0.40, 0.13, +1, mirrored), GEOMETRY)
                for flips, expected_same in ((False, True), (True, False)):
                    # same wheel angle: reversing turns the heading the other way (yaw sign -1 for +angular)
                    reverse = turn_analysis.measure(write_pass(
                        directory, "turntest_r.jsonl", -0.15, 0.4, 0.40, 0.13, +1 if flips else -1, mirrored),
                        GEOMETRY)
                    answer = turn_analysis.reverse_steering([forward, reverse])
                    self.assertEqual(len(answer), 1)
                    self.assertEqual(answer[0]["same_wheel_angle"], expected_same, (mirrored, flips))

    def test_a_shadow_run_and_a_pass_that_stopped_at_once_are_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            shadow = write_pass(directory, "turntest_s.jsonl", 0.15, 0.4, 0.4, 0.13, 1, drive=False, seconds=1.0)
            with self.assertRaisesRegex(ValueError, "shadow"):
                turn_analysis.measure(shadow, GEOMETRY)
            short = write_pass(directory, "turntest_t.jsonl", 0.15, 0.4, 0.4, 0.13, 1, seconds=0.5)
            with self.assertRaisesRegex(ValueError, "stopped too early"):
                turn_analysis.measure(short, GEOMETRY)

    def test_command_line_prints_a_table_and_writes_the_geometry_file(self):
        with tempfile.TemporaryDirectory() as directory:
            write_pass(directory, "turntest_a.jsonl", 0.15, 0.4, 0.40, 0.13, 1)
            geometry = Path(directory) / "geometry.json"
            geometry.write_text(json.dumps({"wheelbase_m": 0.155, "lidar_ahead_of_rear_axle_m": 0.135}), "utf-8")
            code = turn_analysis.main([directory, "--geometry", str(geometry), "--out", str(geometry)])
            written = json.loads(geometry.read_text("utf-8"))
        self.assertEqual(code, 0)
        self.assertEqual(len(written["turn_measurements"]), 1)
        self.assertIn("not checked with a tape measure", written["turn_provenance"])


class GuardTests(unittest.TestCase):
    @staticmethod
    def ring(**spots):
        """360 beams, all 3 m, with {car-frame angle in degrees: distance} overrides (LiDAR yaw 180)."""
        ranges = [3.0] * 360
        for degrees, distance in spots.items():
            car = float(degrees.replace("a", "").replace("m", "-"))
            ranges[int(round(car)) % 360] = distance  # index i is LiDAR angle -180+i deg = car angle i deg (yaw 180)
        return -math.pi, 2 * math.pi / 360, ranges

    def test_forward_watches_the_front_and_reverse_watches_the_rear(self):
        angle_min, increment, ranges = self.ring(a0=0.25, a180=0.9)
        front = turn_test.nearest_in_travel_m(angle_min, increment, ranges, 0.15, 12.0, +1)
        rear = turn_test.nearest_in_travel_m(angle_min, increment, ranges, 0.15, 12.0, -1)
        self.assertAlmostEqual(front, 0.25)
        self.assertAlmostEqual(rear, 0.9)

    def test_the_sides_count_while_turning_but_not_what_is_far_behind(self):
        angle_min, increment, ranges = self.ring(a90=0.28, a150=0.1)
        self.assertAlmostEqual(turn_test.nearest_in_travel_m(angle_min, increment, ranges, 0.15, 12.0, +1), 0.28)

    def test_nothing_valid_in_the_sector_gives_none(self):
        self.assertIsNone(turn_test.nearest_in_travel_m(-math.pi, 0.1, [float("inf")] * 63, 0.15, 12.0, +1))


class PassStateTests(unittest.TestCase):
    def setUp(self):
        self.now = [0.0]
        self.run = turn_test.Pass(0.15, 0.4, 5.0, 0.30, lambda: self.now[0])

    def advance(self, seconds, nearest=2.0, scans=True):
        end = self.now[0] + seconds
        while self.now[0] < end - 1e-9:
            self.now[0] += 0.1
            if scans:
                self.run.on_scan(nearest)
            self.run.tick()

    def test_it_drives_for_the_time_then_rests_then_is_done(self):
        self.advance(1.0)
        self.assertEqual(self.run.command(), (0.15, 0.4))
        self.advance(4.2)
        self.assertEqual((self.run.state, self.run.reason, self.run.command()), ("rest", "time_up", (0.0, 0.0)))
        self.advance(turn_test.REST_S + 0.3)
        self.assertEqual(self.run.state, "done")

    def test_something_close_stops_it_at_once(self):
        self.advance(0.5)
        self.advance(0.1, nearest=0.25)
        self.assertEqual((self.run.reason, self.run.command()), ("obstacle_too_close", (0.0, 0.0)))

    def test_lost_scans_stop_it(self):
        self.advance(0.3)
        self.advance(0.8, scans=False)
        self.assertEqual((self.run.reason, self.run.command()), ("no_scan", (0.0, 0.0)))

    def test_abort_stops_it_and_a_stopped_pass_never_restarts(self):
        self.run.abort("interrupted")
        self.run.on_scan(2.0)
        self.assertEqual((self.run.state, self.run.command()), ("rest", (0.0, 0.0)))


class LimitTests(unittest.TestCase):
    def test_limits(self):
        turn_test.validate_pass(0.15, 0.4, 5.0, 0.30, 5)
        turn_test.validate_pass(-0.15, -0.6, 8.0, 0.30, 3)
        for bad in ((0.25, 0.4, 5.0, 0.30, 5), (0.05, 0.4, 5.0, 0.30, 5), (0.15, 0.7, 5.0, 0.30, 5),
                    (0.15, 0.4, 9.0, 0.30, 5), (0.15, 0.4, 0.0, 0.30, 5), (0.15, 0.4, 5.0, 0.1, 5),
                    (0.15, 0.4, 5.0, 0.30, 2)):
            with self.assertRaises(ValueError, msg=str(bad)):
                turn_test.validate_pass(*bad)


def run_main(arguments, scan_arrives=True, nearest=2.0, loop=True):
    """Run turn_test.main against a fake ROS with a clock that moves by 0.1 s per Rate.sleep and one scan per step."""
    state = {"time": 100.0, "callback": None, "commands": [], "topics": []}
    rospy = types.ModuleType("rospy")
    rospy.ROSInterruptException = type("ROSInterruptException", (Exception,), {})
    rospy.ROSException = type("ROSException", (Exception,), {})
    rospy.init_node = lambda name, anonymous=False: None

    def wait_for_message(topic, kind, timeout=None):
        if not scan_arrives:
            raise rospy.ROSException("timeout")
        return object()

    def scan_message():
        stamp = state["time"]
        return types.SimpleNamespace(
            angle_min=-math.pi, angle_increment=2 * math.pi / 360, range_min=0.15, range_max=12.0,
            ranges=[nearest] * 360, header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda: stamp)))

    def sleep_step():
        state["time"] += 0.1
        if state["callback"]:
            state["callback"](scan_message())

    rospy.wait_for_message = wait_for_message
    rospy.sleep = lambda seconds: None
    rospy.get_time = lambda: state["time"]
    rospy.Rate = lambda hz: types.SimpleNamespace(sleep=sleep_step)
    rospy.is_shutdown = lambda: not loop
    rospy.on_shutdown = lambda hook: None

    def subscribe(topic, kind, callback, queue_size=1):
        state["callback"] = callback

    rospy.Subscriber = subscribe
    rospy.Publisher = lambda topic, kind, queue_size: (state["topics"].append(topic) or types.SimpleNamespace(
        publish=lambda data: state["commands"].append((data.linear.x, data.angular.z))))
    modules = {"rospy": rospy}
    for package, name, kind in (("sensor_msgs", "LaserScan", object), ("geometry_msgs", "Twist", lambda: types.SimpleNamespace(
            linear=types.SimpleNamespace(x=None), angular=types.SimpleNamespace(z=None)))):
        module = types.ModuleType(package + ".msg")
        setattr(module, name, kind)
        modules[package], modules[package + ".msg"] = types.ModuleType(package), module
    with tempfile.TemporaryDirectory() as directory, mock.patch.dict(sys.modules, modules), \
            mock.patch.object(turn_test.time, "sleep", lambda s: None):
        code = turn_test.main(arguments + ["--log-dir", directory])
        logs = list(Path(directory).glob("turntest_*.jsonl"))
        records = [json.loads(line) for line in logs[0].read_text("utf-8").splitlines()] if logs else []
    return code, state, records


class NodeTests(unittest.TestCase):
    def test_a_drive_pass_sends_the_command_then_stops_and_logs_every_scan_with_its_command(self):
        code, state, records = run_main(["--linear", "0.15", "--angular", "0.4", "--seconds", "3", "--drive"])
        self.assertEqual(code, 0)
        self.assertEqual(state["topics"], ["/cmd_vel"])
        self.assertIn((0.15, 0.4), state["commands"])
        self.assertEqual(state["commands"][-1], (0.0, 0.0))
        self.assertEqual(records[0]["type"], "meta")
        self.assertEqual(records[-1], {"type": "end", "reason": "time_up", "nearest_m": 2.0})
        scans = [r for r in records if r["type"] == "scan"]
        self.assertTrue(any(s["state"] == "go" and s["cmd_linear"] == 0.15 for s in scans))
        self.assertTrue(any(s["state"] == "rest" and s["cmd_linear"] == 0.0 for s in scans))
        self.assertEqual(len(scans[0]["ranges"]), 360)

    def test_without_drive_nothing_is_published_at_all(self):
        code, state, records = run_main(["--linear", "0.15", "--angular", "0.4", "--seconds", "2"])
        self.assertEqual((code, state["topics"], state["commands"]), (0, [], []))
        self.assertFalse(records[0]["drive"])
        self.assertTrue(all(r["cmd_linear"] == 0.0 for r in records if r["type"] == "scan"))

    def test_a_wall_in_the_way_stops_the_pass_early(self):
        code, state, records = run_main(["--linear", "0.15", "--angular", "0.0", "--seconds", "5", "--drive"],
                                        nearest=0.25)
        self.assertEqual(records[-1]["reason"], "obstacle_too_close")
        self.assertNotIn((0.15, 0.0), [c for c in state["commands"] if c != (0.0, 0.0)][3:])

    def test_it_refuses_before_the_countdown_without_a_scan_and_refuses_out_of_range_values(self):
        code, state, records = run_main(["--linear", "0.15", "--angular", "0.4", "--drive"], scan_arrives=False)
        self.assertEqual((code, state["commands"], records), (1, [], []))
        for arguments in (["--linear", "0.5", "--angular", "0.4"], ["--linear", "0.15", "--angular", "0.9"],
                          ["--linear", "0.15", "--angular", "0.4", "--seconds", "20"]):
            code, state, records = run_main(arguments)
            self.assertEqual((code, state["commands"], records), (1, [], []))


if __name__ == "__main__":
    unittest.main()
