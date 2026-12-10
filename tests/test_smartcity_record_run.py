import datetime
import io
import json
import os
import tempfile
import types
import unittest
from contextlib import redirect_stderr, redirect_stdout

from tools.record_run import RecordError, build_command, load_preset, main, parse_topic_info, preflight

INFO_OK = (
    "Type: sensor_msgs/LaserScan\n\nPublishers: \n * /rplidarNode (http://car:1/)\n\n"
    "Subscribers: \n * /slam_gmapping (http://car:2/)\n\n"
)
INFO_NO_PUBLISHER = "Type: sensor_msgs/LaserScan\n\nPublishers: None\n\nSubscribers: None\n\n"
NOW = datetime.datetime(2026, 12, 10, 1, 2, 3, tzinfo=datetime.timezone.utc)
PLENTY = lambda path: types.SimpleNamespace(free=50 * 1024 ** 3)
CLI = lambda name: "/opt/ros/" + name


def fake_run(table=None):
    def run(argv):
        assert argv[:2] == ["rostopic", "info"], "only read-only rostopic info may be run: {}".format(argv)
        return (table or {}).get(argv[2], INFO_OK)
    return run


class FakeProcess(object):
    def __init__(self, command, create=True, interrupt=False, returncode=0, leave_active=False):
        self.command = command
        self.create, self.interrupt = create, interrupt
        self.returncode, self.leave_active = returncode, leave_active
        self.waits = 0

    def wait(self):
        self.waits += 1
        if self.interrupt and self.waits == 1:
            raise KeyboardInterrupt
        path = self.command[3]
        if self.leave_active:
            open(path + ".active", "w").close()
        elif self.create:
            with open(path, "wb") as stream:
                stream.write(b"bag")
        return self.returncode


class RecordRunTests(unittest.TestCase):
    def setUp(self):
        self._directory = tempfile.TemporaryDirectory()
        self.addCleanup(self._directory.cleanup)
        self.out = os.path.join(self._directory.name, "runs")

    def run_main(self, extra, **kwargs):
        argv = ["--output-dir", self.out] + extra
        stdout, stderr = io.StringIO(), io.StringIO()
        defaults = dict(which=CLI, run=fake_run(), now=lambda: NOW, disk_usage=PLENTY)
        defaults.update(kwargs)
        with redirect_stdout(stdout), redirect_stderr(stderr):
            code = main(argv, **defaults)
        return code, stdout.getvalue(), stderr.getvalue()

    def test_parse_topic_info(self):
        info = parse_topic_info(INFO_OK)
        self.assertEqual(info, {"type": "sensor_msgs/LaserScan", "publishers": ["/rplidarNode"],
                                "subscribers": ["/slam_gmapping"]})
        self.assertEqual(parse_topic_info(INFO_NO_PUBLISHER)["publishers"], [])

    def test_topic_without_publisher_refuses_without_claiming_absence(self):
        with self.assertRaisesRegex(RecordError, "no publisher right now.*does not prove"):
            preflight(["/scan"], fake_run({"/scan": INFO_NO_PUBLISHER}))

    def test_idle_command_topic_is_allowed_only_when_named(self):
        table = {"/cmd_vel": INFO_NO_PUBLISHER}
        records = preflight(["/cmd_vel"], fake_run(table), idle=["/cmd_vel"])
        self.assertTrue(records[0]["idle_allowed"])
        with self.assertRaises(RecordError):
            preflight(["/cmd_vel"], fake_run(table))
        code, out, _ = self.run_main(["--topic", "/scan", "--topic", "/cmd_vel", "--allow-idle", "/cmd_vel",
                                      "--dry-run"], run=fake_run(table))
        self.assertEqual(code, 0)  # /scan has a publisher; only /cmd_vel is idle
        code, out, _ = self.run_main(["--topic", "/cmd_vel", "--allow-idle", "/cmd_vel", "--dry-run"],
                                     run=fake_run(table))
        self.assertEqual(code, 0)
        self.assertIn("none (idle allowed)", out)

    def test_allow_idle_must_name_a_recorded_topic(self):
        code, _, err = self.run_main(["--topic", "/scan", "--allow-idle", "/cmd_vel"],
                                     popen=lambda c: self.fail("must not record"))
        self.assertEqual(code, 1)
        self.assertIn("not among the --topic", err)

    def test_preflight_lists_every_problem(self):
        def run(argv):
            if argv[2] == "/gone":
                raise RecordError("Unknown topic /gone")
            return INFO_NO_PUBLISHER
        with self.assertRaises(RecordError) as caught:
            preflight(["/gone", "/scan"], run)
        self.assertIn("/gone", str(caught.exception))
        self.assertIn("/scan", str(caught.exception))

    def test_dry_run_checks_but_creates_nothing_and_starts_nothing(self):
        started = []
        code, out, _ = self.run_main(["--topic", "/scan", "--dry-run"], popen=started.append)
        self.assertEqual(code, 0)
        self.assertEqual(started, [])
        self.assertFalse(os.path.exists(self.out))
        self.assertIn("DRY RUN", out)

    def test_recording_writes_meta_and_end_files(self):
        made = []
        def popen(command):
            made.append(command)
            return FakeProcess(command)
        code, _, _ = self.run_main(["--topic", "/scan", "--topic", "/tf", "--label", "trial-1",
                                    "--duration", "20", "--lz4"], popen=popen)
        self.assertEqual(code, 0)
        bag = os.path.join(self.out, "trial-1_20261210T010203Z.bag")
        self.assertEqual(made[0], ["rosbag", "record", "-O", bag, "--duration=20", "--lz4", "/scan", "/tf"])
        with open(bag + ".meta.json", encoding="utf-8") as stream:
            meta = json.load(stream)
        self.assertEqual([t["name"] for t in meta["topics"]], ["/scan", "/tf"])
        self.assertEqual(meta["started_utc"], "2026-12-10T01:02:03Z")
        self.assertIn("does not show that sensor data entered", meta["limitations"])
        with open(bag + ".end.json", encoding="utf-8") as stream:
            end = json.load(stream)
        self.assertTrue(end["finalized"])
        self.assertEqual(end["bag_size_bytes"], 3)

    def test_ctrl_c_waits_for_rosbag_to_finish(self):
        process = []
        def popen(command):
            process.append(FakeProcess(command, interrupt=True))
            return process[0]
        code, _, _ = self.run_main(["--topic", "/scan"], popen=popen)
        self.assertEqual(code, 0)
        self.assertEqual(process[0].waits, 2)

    def test_unfinalized_bag_is_reported_not_hidden(self):
        code, _, err = self.run_main(["--topic", "/scan"],
                                     popen=lambda c: FakeProcess(c, leave_active=True))
        self.assertEqual(code, 1)
        self.assertIn("not finalized", err)
        end = [n for n in os.listdir(self.out) if n.endswith(".end.json")][0]
        with open(os.path.join(self.out, end), encoding="utf-8") as stream:
            self.assertFalse(json.load(stream)["finalized"])

    def test_nonzero_rosbag_exit_fails(self):
        code, _, err = self.run_main(["--topic", "/scan"], popen=lambda c: FakeProcess(c, returncode=3))
        self.assertEqual(code, 1)
        self.assertIn("code 3", err)

    def test_existing_bag_is_never_overwritten(self):
        os.makedirs(self.out)
        existing = os.path.join(self.out, "run_20261210T010203Z.bag")
        with open(existing, "w") as stream:
            stream.write("keep")
        code, _, err = self.run_main(["--topic", "/scan"], popen=lambda c: self.fail("must not record"))
        self.assertEqual(code, 1)
        self.assertIn("Refusing to overwrite", err)
        with open(existing) as stream:
            self.assertEqual(stream.read(), "keep")

    def test_low_disk_space_refuses(self):
        low = lambda path: types.SimpleNamespace(free=10 * 1024 ** 2)
        code, _, err = self.run_main(["--topic", "/scan"], disk_usage=low)
        self.assertEqual(code, 1)
        self.assertIn("GB free", err)

    def test_input_validation(self):
        for extra, text in (
            ([], "at least one --topic"),
            (["--topic", "/scan", "--topic", "/scan"], "Duplicate"),
            (["--topic=-O"], "Invalid topic"),
            (["--topic", "scan"], "Invalid topic"),
            (["--topic", "/scan", "--label", "../x"], "Invalid --label"),
            (["--topic", "/scan", "--duration", "0"], "positive"),
        ):
            code, _, err = self.run_main(extra, popen=lambda c: self.fail("must not record"))
            self.assertEqual(code, 1, extra)
            self.assertIn(text, err)

    def test_missing_ros_cli_does_not_claim_sensors_absent(self):
        code, _, err = self.run_main(["--topic", "/scan"], which=lambda name: None)
        self.assertEqual(code, 1)
        self.assertIn("does not mean the camera or LiDAR is absent", err)

    def test_only_read_only_commands_before_recording(self):
        self.run_main(["--topic", "/scan", "--dry-run"], run=fake_run())

    def write_preset(self, **overrides):
        document = {"topics": ["/scan", "/cmd_vel"], "allow_idle": ["/cmd_vel"], "expected_mb_per_s": 18.6}
        document.update(overrides)
        self._preset_count = getattr(self, "_preset_count", 0) + 1
        path = os.path.join(self._directory.name, "preset{}.json".format(self._preset_count))
        with open(path, "w", encoding="utf-8") as stream:
            json.dump(document, stream)
        return path

    def idle_run(self):
        return fake_run({"/cmd_vel": INFO_NO_PUBLISHER})

    def test_preset_supplies_topics_idle_and_rate(self):
        code, out, _ = self.run_main(["--preset", self.write_preset(), "--dry-run"], run=self.idle_run())
        self.assertEqual(code, 0)
        self.assertIn("/scan", out)
        self.assertIn("none (idle allowed)", out)
        self.assertIn("free space lasts about", out)

    def test_extra_topics_are_added_and_warn_that_the_rate_may_not_apply(self):
        code, out, _ = self.run_main(["--preset", self.write_preset(), "--topic", "/imu", "--dry-run"],
                                     run=self.idle_run())
        self.assertEqual(code, 0)
        self.assertIn("/imu", out)
        self.assertIn("measured for the preset topics only", out)

    def test_bad_presets_are_refused(self):
        directory = self._directory.name
        broken = os.path.join(directory, "broken.json")
        with open(broken, "w") as stream:
            stream.write("{not json")
        for path, text in (
            (os.path.join(directory, "missing.json"), "Cannot read preset"),
            (broken, "Cannot read preset"),
            (self.write_preset(surprise=1), "unknown keys"),
            (self.write_preset(topics=[]), "topics is empty"),
            (self.write_preset(topics="/scan"), "list of topic names"),
            (self.write_preset(expected_mb_per_s=-1), "positive number"),
            (self.write_preset(expected_mb_per_s=True), "positive number"),
        ):
            code, _, err = self.run_main(["--preset", path], popen=lambda c: self.fail("must not record"))
            self.assertEqual(code, 1, path)
            self.assertIn(text, err)

    def test_timed_run_is_refused_when_free_space_cannot_hold_the_estimate(self):
        free = lambda gb: (lambda path: types.SimpleNamespace(free=int(gb * 1024 ** 3)))
        argv = ["--topic", "/scan", "--expect-mb-per-s", "18.6", "--duration", "300", "--dry-run"]
        code, _, err = self.run_main(argv, disk_usage=free(5))
        self.assertEqual(code, 1)
        self.assertIn("needs about", err)
        code, _, _ = self.run_main(argv, disk_usage=free(20))
        self.assertEqual(code, 0)

    def test_untimed_run_only_prints_how_long_the_space_lasts(self):
        free = lambda path: types.SimpleNamespace(free=int(10 * 1024 ** 3))
        code, out, _ = self.run_main(["--topic", "/scan", "--expect-mb-per-s", "20", "--dry-run"], disk_usage=free)
        self.assertEqual(code, 0)
        self.assertIn("lasts about 8.9 min", out)

    def test_command_line_rate_overrides_the_preset(self):
        free = lambda path: types.SimpleNamespace(free=int(5 * 1024 ** 3))
        argv = ["--preset", self.write_preset(), "--duration", "300", "--dry-run"]
        code, _, _ = self.run_main(argv + ["--expect-mb-per-s", "1"], run=self.idle_run(), disk_usage=free)
        self.assertEqual(code, 0)
        code, _, _ = self.run_main(argv, run=self.idle_run(), disk_usage=free)
        self.assertEqual(code, 1)

    def test_invalid_expected_rate_is_refused(self):
        for value in ("0", "-3", "nan", "inf"):
            code, _, err = self.run_main(["--topic", "/scan", "--expect-mb-per-s", value])
            self.assertEqual(code, 1, value)
            self.assertIn("positive number", err)

    def test_meta_records_preset_and_space_projection(self):
        preset = self.write_preset()
        code, _, _ = self.run_main(["--preset", preset, "--duration", "20"], run=self.idle_run(),
                                   popen=lambda c: FakeProcess(c))
        self.assertEqual(code, 0)
        meta_name = [n for n in os.listdir(self.out) if n.endswith(".meta.json")][0]
        with open(os.path.join(self.out, meta_name), encoding="utf-8") as stream:
            meta = json.load(stream)
        self.assertEqual(meta["preset"], preset)
        self.assertEqual(meta["space_projection"]["expected_mb_per_s"], 18.6)
        self.assertIn("needed_with_margin_bytes", meta["space_projection"])

    def test_shipped_preset_matches_what_was_verified_on_the_car(self):
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            "configs", "smartcity_record_jetracer5.json")
        preset = load_preset(path)
        self.assertEqual(preset["topics"], ["/scan", "/tf", "/odom", "/csi_cam_0/image_raw", "/cmd_vel"])
        self.assertEqual(preset["allow_idle"], ["/cmd_vel"])
        self.assertAlmostEqual(preset["expected_mb_per_s"], 18.6)

    def test_build_command_without_options(self):
        self.assertEqual(build_command("a.bag", ["/x"]), ["rosbag", "record", "-O", "a.bag", "/x"])


if __name__ == "__main__":
    unittest.main()
