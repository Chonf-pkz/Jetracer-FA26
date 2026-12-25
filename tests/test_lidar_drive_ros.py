"""tools/lidar_drive_ros.py against a fake ROS. Simulated only, no car."""
import glob
import json
import math
import os
import signal
import stat
import sys
import tempfile
import threading
import time
import types
import unittest
import warnings
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
import lidar_drive as ld  # noqa: E402
import lidar_drive_ros as node  # noqa: E402

NS = types.SimpleNamespace
CONFIG = str(ROOT / "configs" / "smartcity_gap.json")


def scan(ranges_by_heading, stamp=None, beams=360):
    """A LaserScan as rplidarNode sends it: from -pi, the LiDAR turned by 180 degrees on the car."""
    stamp = time.time() if stamp is None else stamp
    step = 2 * math.pi / (beams - 1)
    ranges = [ranges_by_heading(math.degrees(-math.pi + i * step) + 180.0) for i in range(beams)]
    return NS(header=NS(stamp=NS(to_sec=lambda: stamp), frame_id="laser_frame"), angle_min=-math.pi,
              angle_increment=step, ranges=ranges, range_min=0.15, range_max=12.0)


def road(heading):
    """0.6 m wide road, open ahead and behind."""
    side = abs(math.sin(math.radians(heading)))
    return min(6.0, 0.3 / side if side > 1e-6 else 6.0)


class ScanTests(unittest.TestCase):
    def test_left_is_left_for_any_number_of_beams(self):
        for beams in (360, 720, 1440):
            bins = node.to_bins(scan(lambda h: 0.5 if 80 < h % 360 < 100 else float("inf"), beams=beams), 180.0)
            seen = [i for i, r in enumerate(bins) if not math.isinf(r)]
            self.assertLessEqual(abs(min(seen) - 81), 1, beams)
            self.assertLessEqual(abs(max(seen) - 99), 1, beams)
            self.assertEqual(ld.nearest(bins, 90), "0.50m")
            self.assertEqual(ld.nearest(bins, 270), "  -  ")

    def test_bad_values_are_left_out(self):
        for bad in (float("nan"), float("inf"), 0.0, 0.1, 20.0):
            self.assertTrue(all(math.isinf(r) for r in node.to_bins(scan(lambda h: bad), 180.0)))


class CommanderTests(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.commander = node.Commander(lambda v, w: self.sent.append((v, w)))
        self.addCleanup(self.commander.close)

    def test_repeats_then_stops_when_decisions_stop(self):
        self.commander.send(0.3, 0.1)
        time.sleep(0.25)
        self.assertGreater(self.sent.count((0.3, 0.1)), 3)
        self.assertEqual(self.sent[-1], (0.3, 0.1))
        time.sleep(0.4)
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_impossible_commands_become_a_stop(self):
        for bad in ((0.9, 0.0), (-0.3, 0.0), (0.2, 1.0), (float("nan"), 0.0), (0.2, float("nan"))):
            self.commander.send(*bad)
            self.assertEqual(self.commander.command, (0.0, 0.0), bad)

    def test_nothing_after_close(self):
        self.commander.send(0.3, 0.0)
        self.commander.close()
        count = len(self.sent)
        self.commander.send(0.3, 0.0)
        time.sleep(0.12)
        self.assertEqual((len(self.sent), self.sent[-1]), (count, (0.0, 0.0)))


class FakeRos(object):
    """Enough of rospy for run(): scans arrive at 8 Hz on a thread while ``scans`` is true."""

    def __init__(self, world=road, yaw=180.0, others=(), jetracer=True, scans=True, master=True):
        self.world, self.scans, self.stop = world, scans, False
        self.sent, self.records, self.advertised, self.threads = [], [], [], []
        ros = self

        class Publisher(object):
            def __init__(self, topic, _type, queue_size=None):
                self.topic = topic
                ros.advertised.append(topic)

            def publish(self, message):
                if self.topic == "/cmd_vel":
                    ros.sent.append((message.linear.x, message.angular.z))
                else:
                    ros.records.append(json.loads(message))

            @staticmethod
            def get_num_connections():
                return 1

        def subscriber(topic, _type, callback, queue_size=None):
            if topic == "/scan":
                thread = threading.Thread(target=self.feed, args=(callback,), daemon=True)
                self.threads.append(thread)
                thread.start()

        def listener():
            quaternion = (0.0, 0.0, math.sin(math.radians(yaw) / 2), math.cos(math.radians(yaw) / 2))
            return NS(waitForTransform=lambda *a: None, lookupTransform=lambda *a: ((0, 0, 0), quaternion))

        state = [[["/cmd_vel", list(others)]] if others else [], [["/cmd_vel", ["/jetracer"]]] if jetracer else [], []]
        twist = lambda: NS(linear=NS(x=0.0), angular=NS(z=0.0))  # noqa: E731
        self.modules = {
            "rospy": NS(init_node=lambda *a, **k: None, Subscriber=subscriber, Publisher=Publisher,
                        is_shutdown=lambda: False, signal_shutdown=lambda why: None, get_name=lambda: "/me",
                        Time=lambda t: t, Duration=lambda t: t),
            "rosgraph": NS(is_master_online=lambda: master, Master=lambda name: NS(getSystemState=lambda: state)),
            "tf": NS(TransformListener=listener, transformations=NS(euler_from_quaternion=lambda q: (
                0.0, 0.0, 2 * math.atan2(q[2], q[3])))),
            "geometry_msgs": NS(), "geometry_msgs.msg": NS(Twist=twist),
            "nav_msgs": NS(), "nav_msgs.msg": NS(Odometry=None),
            "sensor_msgs": NS(), "sensor_msgs.msg": NS(LaserScan=None),
            "std_msgs": NS(), "std_msgs.msg": NS(String=None)}

    def feed(self, callback):
        while not self.stop:
            if self.scans:
                callback(scan(self.world))
            time.sleep(0.125)

    def main(self, *argv):
        with tempfile.TemporaryDirectory() as logs, mock.patch.dict(sys.modules, self.modules), \
                mock.patch.object(node, "SCAN_WAIT_S", 0.5), mock.patch.object(node, "say") as said:
            code = node.main(list(argv) + ["--log-dir", logs])
            self.stop = True
            files = glob.glob(os.path.join(logs, "*.jsonl"))
            self.logged = [json.loads(line) for f in files for line in Path(f).read_text().splitlines()]
            self.files = sorted(os.listdir(logs))
        for thread in self.threads:
            thread.join()
        self.said = "\n".join(str(call[0][0]) for call in said.call_args_list)
        return code


class RunTests(unittest.TestCase):
    def test_watching_never_advertises_the_drive_topic(self):
        ros = FakeRos()
        self.assertEqual(ros.main("--duration", "1"), 0)
        self.assertEqual(ros.advertised, ["/smartcity/decision"])
        self.assertFalse(any(r["decision"]["driving"] for r in ros.records))

    def test_drives_after_the_countdown_and_stops_at_the_end(self):
        ros = FakeRos()
        self.assertEqual(ros.main("--drive", "--speed", "0.5", "--countdown", "3", "--duration", "2"), 0)
        speeds = [v for v, _ in ros.sent]
        self.assertGreater(max(speeds), 0.3)
        self.assertLessEqual(max(speeds), 0.5)
        self.assertEqual(ros.sent[-5:], [(0.0, 0.0)] * 5)
        self.assertEqual(ros.records, ros.logged)  # what a bag gets is what the log has
        driven = [r for r in ros.logged if r["decision"]["driving"]]
        self.assertTrue(all(r["inputs"]["scan"] and len(r["decision"]["ranges_mm"]) == 360 for r in driven))
        first = next(i for i, v in enumerate(speeds) if v)
        self.assertGreater(first, 2.5 * node.COMMAND_HZ)  # zeros for the whole countdown

    def test_lost_scans_stop_the_car_and_new_ones_start_it_again(self):
        ros = FakeRos()
        for at, on in ((4.2, False), (5.6, True)):
            timer = threading.Timer(at, lambda on=on: setattr(ros, "scans", on))
            timer.start()
            self.addCleanup(timer.cancel)
        ros.main("--drive", "--speed", "0.3", "--countdown", "3", "--duration", "4")
        reasons = [r["decision"]["reason"] for r in ros.logged]
        self.assertIn("no_scan", reasons)
        lost = len(reasons) - reasons[::-1].index("no_scan")
        self.assertTrue(any(r["decision"]["sent_linear"] > 0 for r in ros.logged[lost:]))

    def test_refusals_send_nothing(self):
        for ros, words in ((FakeRos(others=["/f2"]), "/f2"), (FakeRos(jetracer=False), "/jetracer"),
                           (FakeRos(scans=False), "LiDAR node"), (FakeRos(yaw=0.0), "--lidar-yaw 0"),
                           (FakeRos(master=False), "slam.launch")):
            self.assertEqual(ros.main("--drive", "--speed", "0.5"), 1)
            self.assertIn(words, ros.said)
            self.assertEqual(ros.sent, [])

    def test_bench_turns_left_right_and_goes_back(self):
        ros = FakeRos()
        with mock.patch("builtins.print"):
            self.assertEqual(ros.main("--bench"), 0)
        self.assertEqual([c for i, c in enumerate(ros.sent) if c != (0.0, 0.0) and c != ros.sent[i - 1]],
                         [(0.15, 0.4), (0.15, -0.4), (-0.15, 0.0)])

    @unittest.skipIf(os.name == "nt", "rosbag runs on Linux")
    def test_bag_is_started_before_and_closed_after_the_run(self):
        # As when started with "&" from a script: the interrupt signal is ignored and children inherit that.
        self.addCleanup(signal.signal, signal.SIGINT, signal.signal(signal.SIGINT, signal.SIG_IGN))
        ros = FakeRos()
        with tempfile.TemporaryDirectory() as tools:
            fake = Path(tools) / "rosbag"
            fake.write_text("#!/bin/bash\necho \"$@\" > \"$3.args\"\ntrap 'touch \"$3\"; exit 0' INT\nwhile true; do sleep 0.05; done\n")
            fake.chmod(fake.stat().st_mode | stat.S_IXUSR)
            with mock.patch.dict(os.environ, PATH=tools + os.pathsep + os.environ["PATH"]):
                self.assertEqual(ros.main("--drive", "--speed", "0.3", "--countdown", "3", "--duration", "1", "--bag"), 0)
        self.assertEqual(sum(f.endswith(".bag") for f in ros.files), 1)  # written only on a clean end
        self.assertNotIn("WARNING", ros.said)


class PythonTwoTests(unittest.TestCase):
    def test_everything_the_node_loads_parses_as_python_2(self):
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            try:
                from lib2to3 import pygram, pytree
                from lib2to3.pgen2 import driver
            except ImportError:
                self.skipTest("no lib2to3")
        names = [Path(m.__file__) for n, m in sys.modules.items()
                 if n.startswith("runtime.") and getattr(m, "__file__", None)]
        for path in names + [ROOT / "tools" / "lidar_drive.py", ROOT / "tools" / "lidar_drive_ros.py"]:
            text = path.read_text(encoding="utf-8")
            driver.Driver(pygram.python_grammar_no_print_statement, convert=pytree.convert).parse_string(text + "\n")
            self.assertTrue(text.isascii() or "coding" in text[:60], path)

    def test_selftest(self):
        with mock.patch.object(node, "say") as said:
            self.assertEqual(node.selftest(CONFIG), 0, said.call_args_list)


if __name__ == "__main__":
    unittest.main()
