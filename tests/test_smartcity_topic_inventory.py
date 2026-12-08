import io
import json
import unittest
import tempfile
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch

from tools.probe_smartcity_topics import ProbeError, collect_topics, main


class TopicInventoryTests(unittest.TestCase):
    def test_ros1_reads_each_type(self):
        responses = {
            ("rostopic", "list"): "/scan\n/camera/image_raw\n",
            ("rostopic", "type", "/scan"): "sensor_msgs/LaserScan\n",
            ("rostopic", "type", "/camera/image_raw"): "sensor_msgs/Image\n",
        }
        result = collect_topics(which=lambda name: name == "rostopic",
                                command=lambda argv: responses[tuple(argv)])
        self.assertEqual(result["ros"], "1")
        self.assertEqual(result["topics"], [
            {"name": "/camera/image_raw", "type": "sensor_msgs/Image"},
            {"name": "/scan", "type": "sensor_msgs/LaserScan"},
        ])

    def test_ros2_reads_names_and_types(self):
        result = collect_topics(which=lambda name: name == "ros2",
                                command=lambda argv: "/scan [sensor_msgs/msg/LaserScan]\n")
        self.assertEqual(result["ros"], "2")
        self.assertEqual(result["topics"], [
            {"name": "/scan", "type": "sensor_msgs/msg/LaserScan"},
        ])

    def test_missing_or_ambiguous_cli_fails(self):
        with self.assertRaisesRegex(ProbeError, "unavailable"):
            collect_topics(which=lambda name: None)
        with self.assertRaisesRegex(ProbeError, "Both ROS CLIs"):
            collect_topics(which=lambda name: True)

    def test_command_failure_is_not_reported_as_empty_inventory(self):
        def fail(argv):
            raise ProbeError("ROS master unavailable")
        with self.assertRaisesRegex(ProbeError, "ROS master unavailable"):
            collect_topics(ros="1", which=lambda name: name == "rostopic", command=fail)

    def test_missing_cli_message_does_not_claim_sensors_are_absent(self):
        with self.assertRaisesRegex(ProbeError, "does not mean the camera or LiDAR is absent"):
            collect_topics(which=lambda name: None)

    def test_unreadable_type_is_kept_visible_without_dropping_other_topics(self):
        def command(argv):
            if argv == ["rostopic", "list"]:
                return "/a\n/b\n"
            if argv == ["rostopic", "type", "/a"]:
                raise ProbeError("rostopic type /a failed: unknown topic")
            return "sensor_msgs/LaserScan\n"
        result = collect_topics(which=lambda name: name == "rostopic", command=command)
        self.assertEqual(result["topics"], [
            {"name": "/a", "type": None, "error": "rostopic type /a failed: unknown topic"},
            {"name": "/b", "type": "sensor_msgs/LaserScan"},
        ])

    def test_empty_type_is_reported_not_guessed(self):
        def command(argv):
            return "/a\n" if argv == ["rostopic", "list"] else "\n"
        result = collect_topics(which=lambda name: name == "rostopic", command=command)
        self.assertIsNone(result["topics"][0]["type"])
        self.assertIn("no message type", result["topics"][0]["error"])

    def test_only_read_only_ros_commands_are_issued(self):
        issued = []
        def command(argv):
            issued.append(tuple(argv))
            return "/a\n" if argv == ["rostopic", "list"] else "std_msgs/String\n"
        collect_topics(which=lambda name: name == "rostopic", command=command)
        self.assertEqual(issued, [("rostopic", "list"), ("rostopic", "type", "/a")])

    def test_inventory_states_what_it_does_not_prove(self):
        result = collect_topics(which=lambda name: name == "ros2",
                                command=lambda argv: "/scan [sensor_msgs/msg/LaserScan]\n")
        self.assertIn("not proof", result["limitations"])
        self.assertEqual(set(result["environment"]), {"ROS_DISTRO", "ROS_VERSION"})

    def test_malformed_ros2_line_fails_instead_of_being_guessed(self):
        with self.assertRaisesRegex(ProbeError, "Unexpected ROS 2 topic line"):
            collect_topics(which=lambda name: name == "ros2",
                           command=lambda argv: "scan without type\n")

    def test_new_output_file_is_written_and_unreadable_types_warn(self):
        inventory = {"topics": [{"name": "/a", "type": None, "error": "x"}]}
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "topics.json"
            stderr = io.StringIO()
            with patch("tools.probe_smartcity_topics.collect_topics", return_value=inventory):
                with redirect_stderr(stderr), redirect_stdout(io.StringIO()):
                    self.assertEqual(main(["--output", str(output)]), 0)
            self.assertEqual(json.loads(output.read_text(encoding="utf-8")), inventory)
        self.assertIn("/a", stderr.getvalue())

    def test_ros_failure_returns_nonzero_and_writes_nothing(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "topics.json"
            with patch("tools.probe_smartcity_topics.collect_topics",
                       side_effect=ProbeError("no ROS")), redirect_stderr(io.StringIO()):
                self.assertEqual(main(["--output", str(output)]), 1)
            self.assertFalse(output.exists())

    def test_output_file_is_never_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "topics.json"
            output.write_text("keep me", encoding="utf-8")
            with patch("tools.probe_smartcity_topics.collect_topics", return_value={"topics": []}):
                self.assertEqual(main(["--output", str(output)]), 1)
            self.assertEqual(output.read_text(encoding="utf-8"), "keep me")


if __name__ == "__main__":
    unittest.main()
