"""Tests for tools/decision_node.py and tools/check_decisions.py. Simulated only, no car."""
import json
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

from runtime.decision_log import DecisionLog
from runtime.obstacle_avoidance import Avoider, load_config
from tools import decision_node

CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      "configs", "smartcity_avoidance.json")


def scan(stamp, distance=3.0):
    header = types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda: stamp))
    return types.SimpleNamespace(header=header, angle_min=-3.14159, angle_increment=0.01,
                                 ranges=[distance] * 628, range_min=0.15, range_max=12.0)


class DeciderTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = os.path.join(directory.name, "d.jsonl")
        self.clock = [100.0]
        self.published = []
        self.decider = decision_node.Decider(
            Avoider(load_config(CONFIG)), DecisionLog(self.path), self.published.append, lambda: self.clock[0])
        self.addCleanup(self.decider.close)

    def lines(self):
        with open(self.path, encoding="utf-8") as stream:
            return [json.loads(line) for line in stream]

    def test_published_record_is_the_logged_line_and_names_the_scan(self):
        self.decider.on_scan(scan(99.9))
        self.assertEqual([json.loads(text) for text in self.published], self.lines())
        self.assertEqual(self.lines()[0]["inputs"], {"scan": 99.9})
        self.assertEqual(self.lines()[0]["decision"]["state"], "forward")

    def test_old_scan_stops(self):
        self.decider.on_scan(scan(90.0))
        self.assertEqual(self.lines()[0]["decision"]["reason"], "scan_too_old")

    def test_watchdog_stops_only_after_scans_go_missing(self):
        self.decider.on_scan(scan(100.0))
        self.clock[0] = 100.3
        self.decider.watchdog()
        self.assertEqual(len(self.lines()), 1)
        self.clock[0] = 101.0
        self.decider.watchdog()
        last = self.lines()[-1]
        self.assertEqual((last["decision"]["state"], last["decision"]["reason"]), ("stop", "no_scan"))
        self.assertEqual((last["decision"]["linear"], last["inputs"]["scan"]), (0.0, None))

    def test_nothing_is_written_after_close(self):
        self.decider.close()
        self.decider.on_scan(scan(100.0))
        self.decider.watchdog()
        self.assertEqual(self.lines(), [])


class DriveTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.sent, self.published, self.clock = [], [], [100.0]
        self.decider = decision_node.Decider(
            Avoider(load_config(CONFIG)), DecisionLog(os.path.join(directory.name, "d.jsonl")),
            self.published.append, lambda: self.clock[0], lambda v, w: self.sent.append((v, w)))
        self.addCleanup(self.decider.close)

    def test_each_decision_is_sent_to_the_car_and_marked_in_the_log(self):
        self.decider.on_scan(scan(100.0))
        self.decider.on_scan(scan(100.0, distance=0.2))
        self.assertEqual(self.sent, [(0.15, 0.0), (0.0, 0.0)])
        self.assertTrue(json.loads(self.published[0])["decision"]["driving"])

    def test_lost_scans_send_a_stop(self):
        self.decider.on_scan(scan(100.0))
        self.clock[0] = 101.0
        self.decider.watchdog()
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_halt_sends_one_stop_and_then_nothing_moves(self):
        self.decider.on_scan(scan(100.0))
        self.decider.halt()
        self.decider.halt()
        self.decider.on_scan(scan(100.0))
        self.assertEqual(self.sent, [(0.15, 0.0), (0.0, 0.0)])
        self.assertFalse(json.loads(self.published[-1])["decision"]["driving"])

    def test_close_stops_the_car(self):
        self.decider.on_scan(scan(100.0))
        self.decider.close()
        self.assertEqual(self.sent[-1], (0.0, 0.0))


def run_node(arguments, extra_modules=None, subscribe=None):
        """Run main() against a fake ROS; return exit code, topics published and commands sent."""
        published, commands = [], []
        rospy = types.ModuleType("rospy")
        rospy.ROSInterruptException = type("ROSInterruptException", (Exception,), {})
        rospy.init_node = lambda name: None
        rospy.Publisher = lambda topic, kind, queue_size: (published.append(topic) or types.SimpleNamespace(
            publish=lambda data: commands.append(data) if topic == "/cmd_vel" else None))
        rospy.on_shutdown = lambda hook: None
        rospy.sleep = lambda seconds: None
        rospy.Subscriber = subscribe or (lambda *args, **kwargs: None)
        rospy.get_time = lambda: 0.0
        rospy.Rate = lambda hz: types.SimpleNamespace(sleep=lambda: None)
        rospy.is_shutdown = lambda: True
        modules = {"rospy": rospy}
        modules.update(extra_modules or {})

        def twist():
            return types.SimpleNamespace(linear=types.SimpleNamespace(x=None), angular=types.SimpleNamespace(z=None))

        for package, name, kind in (("sensor_msgs", "LaserScan", object), ("std_msgs", "String", object),
                                    ("geometry_msgs", "Twist", twist)):
            module = types.ModuleType(package + ".msg")
            setattr(module, name, kind)
            modules[package], modules[package + ".msg"] = types.ModuleType(package), module
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(sys.modules, modules):
            code = decision_node.main(["--config", CONFIG, "--log-dir", directory] + arguments)
            metas = [json.loads(path.read_text(encoding="utf-8")) for path in Path(directory).glob("*.meta.json")]
        return code, published, commands, metas


class NodeWiringTests(unittest.TestCase):
    def test_shadow_mode_only_publishes_the_decision_topic(self):
        code, published, commands, metas = run_node([])
        self.assertEqual((code, published, commands), (0, ["/smartcity/decision"], []))
        self.assertIn("config_sha256", metas[0])

    def test_drive_mode_publishes_cmd_vel_and_ends_with_a_stop(self):
        code, published, commands, metas = run_node(["--drive", "--duration", "5"])
        self.assertEqual((code, published), (0, ["/smartcity/decision", "/cmd_vel"]))
        self.assertEqual((commands[-1].linear.x, commands[-1].angular.z), (0.0, 0.0))
        self.assertEqual(metas[0]["mode"], "drive")

    def test_gap_mode_uses_its_own_config_and_logic(self):
        config = os.path.join(os.path.dirname(CONFIG), "smartcity_gap.json")
        code, published, commands, metas = run_node(["--gap", "--config", config])
        self.assertEqual((code, metas[0]["logic"]), (0, "gap_follow"))
        self.assertIn("go_distance_m", metas[0]["config"])

    def test_countdown_is_limited_and_waits_that_long(self):
        for value in ("2", "61"):
            code, published, commands, metas = run_node(["--drive", "--duration", "10", "--countdown", value])
            self.assertEqual((code, published, metas), (1, [], []))
        code, published, commands, metas = run_node(["--drive", "--duration", "10", "--countdown", "20"])
        self.assertEqual(code, 0)
        self.assertIn("/smartcity/decision", published)  # advertised before the wait, so a recorder can see it

    def test_drive_mode_needs_a_short_duration(self):
        for arguments in (["--drive"], ["--drive", "--duration", "301"], ["--drive", "--duration", "0"]):
            code, published, commands, metas = run_node(arguments)
            self.assertEqual((code, published, metas), (1, [], []))


class CentreAndPlanWiringTests(unittest.TestCase):
    GAP = os.path.join(os.path.dirname(CONFIG), "smartcity_gap.json")

    def test_centering_is_recorded_in_the_meta_file(self):
        code, published, commands, metas = run_node(["--gap", "--config", self.GAP, "--center"])
        self.assertEqual(code, 0)
        self.assertTrue(metas[0]["centering"])
        self.assertIn("half_road_m", metas[0]["centering_params"])
        self.assertEqual(len(metas[0]["centering_sha256"]), 64)

    def test_centering_and_route_options_need_gap_mode(self):
        for arguments in (["--center"], ["--auto-route"], ["--turns", "left"]):
            code, published, commands, metas = run_node(arguments)
            self.assertEqual((code, published, metas), (1, [], []), arguments)

    def test_turns_must_be_valid_and_cannot_mix_with_a_drawn_route(self):
        for arguments in (["--gap", "--auto-route", "--turns", "left,up"],
                          ["--gap", "--auto-route", "--route-file", "x.json"],
                          ["--gap", "--turns", "left"]):
            code, published, commands, metas = run_node(arguments + ["--config", self.GAP])
            self.assertEqual((code, metas), (1, []), arguments)

    def test_auto_route_builds_the_graph_from_the_map_and_logs_the_plan_settings(self):
        from tests.test_smartcity_road_graph import make_city
        cells, width, height = make_city(columns=2, rows=1)
        message = types.SimpleNamespace(
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_nsec=lambda: 5)),
            info=types.SimpleNamespace(
                width=width, height=height, resolution=0.05,
                origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0),
                                             orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))),
            data=tuple(cells))
        tf = types.ModuleType("tf")
        tf.TransformListener = lambda: object()
        tf.Exception = type("TfException", (Exception,), {})
        grid_module = types.ModuleType("nav_msgs.msg")
        grid_module.OccupancyGrid = object

        def subscribe(topic, kind, callback, queue_size=1):
            if topic == "/map":
                callback(message)

        code, published, commands, metas = run_node(
            ["--gap", "--config", self.GAP, "--center", "--auto-route", "--turns", "left,right",
             "--default-turn", "straight"],
            {"tf": tf, "nav_msgs": types.ModuleType("nav_msgs"), "nav_msgs.msg": grid_module}, subscribe)
        self.assertEqual(code, 0)
        self.assertTrue(metas[0]["auto_route"])
        self.assertEqual((metas[0]["turns"], metas[0]["default_turn"]), (["left", "right"], "straight"))
        self.assertIn("decel_mps2", metas[0]["planner_params"])
        self.assertEqual(len(metas[0]["road_graph_sha256"]), 64)

    def test_recovery_needs_the_rear_end_measured_and_is_recorded(self):
        for arguments in (["--gap", "--config", self.GAP, "--recover"],
                          ["--gap", "--config", self.GAP, "--car-rear-m", "0.2"],
                          ["--recover", "--car-rear-m", "0.2"],
                          ["--gap", "--config", self.GAP, "--recover", "--car-rear-m", "5"]):
            code, published, commands, metas = run_node(arguments)
            self.assertEqual((code, metas), (1, []), arguments)
        code, published, commands, metas = run_node(
            ["--gap", "--config", self.GAP, "--center", "--recover", "--car-rear-m", "0.22", "--back-distance", "0.3"])
        self.assertEqual(code, 0)
        self.assertTrue(metas[0]["recover"])
        self.assertEqual(metas[0]["recovery_params"]["car_rear_m"], 0.22)
        self.assertEqual(metas[0]["recovery_params"]["back_distance_m"], 0.3)
        self.assertEqual(len(metas[0]["recovery_sha256"]), 64)

    def test_auto_route_without_a_map_is_refused(self):
        tf = types.ModuleType("tf")
        tf.TransformListener = lambda: object()
        tf.Exception = type("TfException", (Exception,), {})
        grid_module = types.ModuleType("nav_msgs.msg")
        grid_module.OccupancyGrid = object
        with mock.patch("runtime.smartcity_planner.GraphRefresher.wait_first", lambda self, timeout: False):
            code, published, commands, metas = run_node(
                ["--gap", "--config", self.GAP, "--auto-route"],
                {"tf": tf, "nav_msgs": types.ModuleType("nav_msgs"), "nav_msgs.msg": grid_module})
        self.assertEqual((code, metas), (1, []))


try:
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore
    import numpy as np
    HAVE_LIBS = True
except ImportError:  # pragma: no cover
    HAVE_LIBS = False


@unittest.skipUnless(HAVE_LIBS, "rosbags and numpy are needed (requirements-smartcity-laptop.txt)")
class BagTests(unittest.TestCase):
    def test_decisions_are_matched_to_scans_and_shown_in_replay(self):
        from tools import check_decisions, replay_bag
        store = get_typestore(Stores.ROS1_NOETIC)
        kind = store.types
        with tempfile.TemporaryDirectory() as directory:
            bag, log = os.path.join(directory, "t.bag"), os.path.join(directory, "d.jsonl")
            sent = []
            clock = [0.0]
            decider = decision_node.Decider(
                Avoider(load_config(CONFIG)), DecisionLog(log), sent.append, lambda: clock[0])
            with Writer(Path(bag)) as writer:
                scans = writer.add_connection("/scan", "sensor_msgs/msg/LaserScan", typestore=store)
                texts = writer.add_connection("/smartcity/decision", "std_msgs/msg/String", typestore=store)
                for index in range(3):
                    stamp = 10.0 + index * 0.125
                    header = kind["std_msgs/msg/Header"](
                        seq=index, stamp=kind["builtin_interfaces/msg/Time"](sec=10, nanosec=index * 125000000),
                        frame_id="laser_frame")
                    message = kind["sensor_msgs/msg/LaserScan"](
                        header=header, angle_min=-3.14, angle_max=3.14, angle_increment=0.01,
                        time_increment=0.0, scan_time=0.125, range_min=0.15, range_max=12.0,
                        ranges=np.full(628, 3.0, dtype=np.float32), intensities=np.array([], dtype=np.float32))
                    writer.write(scans, int((stamp + 0.01) * 1e9),
                                 store.serialize_ros1(message, scans.msgtype))
                    clock[0] = stamp + 0.02
                    decider.on_scan(scan(stamp))
                    writer.write(texts, int((stamp + 0.03) * 1e9), store.serialize_ros1(
                        kind["std_msgs/msg/String"](data=sent[-1]), texts.msgtype))
            decider.close()
            result = check_decisions.analyse(bag)
            self.assertEqual((result["matched"], result["unmatched"], result["scans_with_decision"]), (3, 0, 3))
            self.assertEqual(result["delay_max_s"], 0.03)
            self.assertEqual(check_decisions.log_matches(result["records"], log), 3)
            replay = replay_bag.build_replay(bag, 8.0, 100, {})
            self.assertEqual(replay["meta"]["topics"]["decision"], "/smartcity/decision")
            self.assertEqual([entry[1] for entry in replay["decision"]], ["forward"] * 3)


if __name__ == "__main__":
    unittest.main()
