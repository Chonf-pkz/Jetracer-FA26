import ast
import io
import json
import os
import struct
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch

from tools import check_bag
from tools.check_bag import CheckError, check, format_report, main


class T(object):
    def __init__(self, seconds):
        self.seconds = seconds

    def to_sec(self):
        return self.seconds


class WithHeader(object):
    _has_header = True


class NoHeader(object):
    _has_header = False


def header_bytes(stamp, frame_id="laser", seq=0):
    secs = int(stamp)
    nsecs = int(round((stamp - secs) * 1e9))
    name = frame_id.encode("utf-8")
    return struct.pack("<III", seq, secs, nsecs) + struct.pack("<I", len(name)) + name + b"payload"


class FakeBag(object):
    """Mimics the parts of rosbag.Bag the checker uses; no ROS needed."""

    def __init__(self, topics, start=100.0, end=110.0):
        self.topics, self.start, self.end, self.closed = topics, start, end, False

    def get_start_time(self):
        return self.start

    def get_end_time(self):
        return self.end

    def get_type_and_topic_info(self):
        return {}, dict((name, (spec["type"], len(spec["messages"]), 0, None))
                        for name, spec in self.topics.items())

    def read_messages(self, topics=None, raw=False):
        assert raw is True, "the checker must not deserialize whole messages"
        for name in topics:
            spec = self.topics[name]
            for received, data in spec["messages"]:
                yield name, (spec["type"], data, "md5", 0, spec["cls"]), T(received)

    def close(self):
        self.closed = True


def stamped(times, lag=0.01, frame_id="laser"):
    return [(t, header_bytes(t - lag, frame_id)) for t in times]


def scan_topic(times, **kwargs):
    return {"type": "sensor_msgs/LaserScan", "cls": WithHeader, "messages": stamped(times, **kwargs)}


class CheckBagTests(unittest.TestCase):
    def test_rate_gap_coverage_and_header_lag(self):
        times = [100.0 + i * 0.1 for i in range(101)]  # 10 Hz over 10 s
        report = check(FakeBag({"/scan": scan_topic(times, lag=0.02)}), ["/scan"])
        item = report["topics"][0]
        self.assertEqual(item["count"], 101)
        self.assertAlmostEqual(item["mean_rate_hz"], 10.0, places=6)
        self.assertAlmostEqual(item["max_gap_s"], 0.1, places=6)
        self.assertAlmostEqual(item["coverage"], 1.0)
        self.assertEqual(item["header"]["frame_ids"], ["laser"])
        self.assertAlmostEqual(item["header"]["recorded_minus_stamp_s"]["median"], 0.02, places=6)
        self.assertEqual(report["failures"], [])
        self.assertFalse(report["thresholds_supplied"])

    def test_gap_is_found_and_threshold_fails(self):
        times = [100.0, 100.1, 100.2, 103.0, 103.1]
        report = check(FakeBag({"/scan": scan_topic(times)}), ["/scan"], max_gap={"/scan": 0.5})
        item = report["topics"][0]
        self.assertAlmostEqual(item["largest_gaps"][0]["gap_s"], 2.8, places=6)
        self.assertAlmostEqual(item["largest_gaps"][0]["at_s"], 0.2, places=6)
        self.assertTrue(any("max gap" in f for f in report["failures"]))

    def test_min_rate_threshold(self):
        times = [100.0 + i for i in range(11)]  # 1 Hz
        ok = check(FakeBag({"/scan": scan_topic(times)}), ["/scan"], min_rate={"/scan": 0.5})
        bad = check(FakeBag({"/scan": scan_topic(times)}), ["/scan"], min_rate={"/scan": 5.0})
        self.assertEqual(ok["failures"], [])
        self.assertTrue(any("below" in f for f in bad["failures"]))

    def test_missing_topic_is_a_failure(self):
        report = check(FakeBag({"/scan": scan_topic([100.0, 101.0])}), ["/scan", "/image"])
        self.assertTrue(any(f.startswith("/image: no messages in bag") and "never published" in f
                            for f in report["failures"]))
        self.assertIn("MISSING or EMPTY", format_report(report))

    def test_empty_topic_is_a_failure(self):
        bag = FakeBag({"/scan": {"type": "sensor_msgs/LaserScan", "cls": WithHeader, "messages": []}})
        self.assertIn("/scan: no messages", check(bag, ["/scan"])["failures"])

    def test_header_problems_are_counted(self):
        messages = [(100.0, header_bytes(99.9)), (100.1, header_bytes(0.0)), (100.2, header_bytes(99.5)),
                    (100.3, header_bytes(100.2))]
        bag = FakeBag({"/scan": {"type": "t", "cls": WithHeader, "messages": messages}})
        header = check(bag, ["/scan"])["topics"][0]["header"]
        self.assertEqual(header["zero_stamps"], 1)
        self.assertEqual(header["non_monotonic_stamps"], 1)

    def test_message_without_header_has_no_stamp_statistics(self):
        messages = [(100.0, b"x"), (101.0, b"y")]
        bag = FakeBag({"/cmd_vel": {"type": "geometry_msgs/Twist", "cls": NoHeader, "messages": messages}})
        item = check(bag, ["/cmd_vel"])["topics"][0]
        self.assertIsNone(item["header"])
        self.assertIn("no Header", format_report(check(bag, ["/cmd_vel"])))

    def test_common_window_shows_late_start(self):
        bag = FakeBag({
            "/scan": scan_topic([100.0 + i * 0.5 for i in range(21)]),
            "/image": scan_topic([104.0 + i * 0.5 for i in range(13)]),
        })
        self.assertAlmostEqual(check(bag, ["/scan", "/image"])["common_window_s"], 6.0, places=6)

    def test_report_says_no_thresholds_means_no_compliance_result(self):
        report = check(FakeBag({"/scan": scan_topic([100.0, 101.0])}), ["/scan"])
        self.assertIn("not a compliance result", format_report(report))

    def test_truncated_header_does_not_crash(self):
        bag = FakeBag({"/scan": {"type": "t", "cls": WithHeader, "messages": [(100.0, b"short")]}})
        self.assertEqual(check(bag, ["/scan"])["topics"][0]["count"], 1)


class MainTests(unittest.TestCase):
    def setUp(self):
        self._directory = tempfile.TemporaryDirectory()
        self.addCleanup(self._directory.cleanup)
        self.bag_file = os.path.join(self._directory.name, "x.bag")
        open(self.bag_file, "w").close()

    def run_main(self, argv, bag=None, opener=None):
        out, err = io.StringIO(), io.StringIO()
        opener = opener or (lambda path: bag)
        with redirect_stdout(out), redirect_stderr(err):
            code = main(argv, opener=opener)
        return code, out.getvalue(), err.getvalue()

    def test_exit_codes_and_close(self):
        bag = FakeBag({"/scan": scan_topic([100.0, 101.0])})
        code, out, _ = self.run_main([self.bag_file, "--topic", "/scan"], bag)
        self.assertEqual(code, 0)
        self.assertTrue(bag.closed)
        code, _, _ = self.run_main([self.bag_file, "--topic", "/scan", "--topic", "/nope"], bag)
        self.assertEqual(code, 1)

    def test_missing_file_and_missing_topic_args_are_errors(self):
        self.assertEqual(self.run_main(["nope.bag", "--topic", "/scan"], FakeBag({}))[0], 2)
        self.assertEqual(self.run_main([self.bag_file], FakeBag({}))[0], 2)

    def test_bad_threshold_syntax(self):
        code, _, err = self.run_main([self.bag_file, "--topic", "/scan", "--min-rate", "scan=5"], FakeBag({}))
        self.assertEqual(code, 2)
        self.assertIn("/TOPIC=NUMBER", err)

    def test_opener_failure_is_reported(self):
        def opener(path):
            raise CheckError("Cannot import rosbag (x)")
        code, _, err = self.run_main([self.bag_file, "--topic", "/scan"], opener=opener)
        self.assertEqual(code, 2)
        self.assertIn("rosbag", err)

    def test_json_output_is_written_once_and_never_overwritten(self):
        bag = FakeBag({"/scan": scan_topic([100.0, 101.0])})
        target = os.path.join(self._directory.name, "report.json")
        code, _, _ = self.run_main([self.bag_file, "--topic", "/scan", "--json-output", target], bag)
        self.assertEqual(code, 0)
        with open(target) as stream:
            self.assertEqual(json.load(stream)["topics"][0]["count"], 2)
        code, _, err = self.run_main([self.bag_file, "--topic", "/scan", "--json-output", target], bag)
        self.assertEqual(code, 2)
        with open(target) as stream:
            self.assertEqual(json.load(stream)["topics"][0]["count"], 2)

    def test_rosbag_import_error_is_explained_without_ros(self):
        with patch.dict(sys.modules, {"rosbag": None}):
            with self.assertRaisesRegex(CheckError, "Cannot import rosbag"):
                check_bag.open_bag(self.bag_file)


class Python2CompatibilityTests(unittest.TestCase):
    """check_bag.py must stay importable on Melodic's Python 2.7 (not run here)."""

    def test_no_python3_only_syntax_or_modules(self):
        path = os.path.join(os.path.dirname(check_bag.__file__), "check_bag.py")
        with open(path, encoding="utf-8") as stream:
            tree = ast.parse(stream.read())
        banned_modules = {"pathlib", "statistics", "subprocess", "typing", "dataclasses"}
        for node in ast.walk(tree):
            self.assertNotIsInstance(node, (ast.JoinedStr, ast.AnnAssign, ast.Nonlocal, ast.YieldFrom,
                                            ast.AsyncFunctionDef, ast.Await))
            if isinstance(node, ast.Raise):
                self.assertIsNone(node.cause)
            if isinstance(node, ast.FunctionDef):
                self.assertEqual(node.args.kwonlyargs, [])
                self.assertIsNone(node.returns)
                self.assertTrue(all(a.annotation is None for a in node.args.args))
            if isinstance(node, ast.Import):
                self.assertFalse(banned_modules & {a.name.split(".")[0] for a in node.names})
            if isinstance(node, ast.ImportFrom):
                self.assertNotIn((node.module or "").split(".")[0], banned_modules)


if __name__ == "__main__":
    unittest.main()
