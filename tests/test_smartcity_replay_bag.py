"""Tests for tools/replay_bag.py using synthetic bags. No car data is involved."""
import contextlib
import io
import json
import os
import re
import tempfile
import unittest
from pathlib import Path

try:
    import numpy as np
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore
    HAVE_LIBS = True
except ImportError:  # pragma: no cover
    HAVE_LIBS = False

if HAVE_LIBS:
    from tools import replay_bag
    TS = get_typestore(Stores.ROS1_NOETIC)
    T = TS.types["builtin_interfaces/msg/Time"]
    HEADER = TS.types["std_msgs/msg/Header"]
    IMAGE = TS.types["sensor_msgs/msg/Image"]
    SCAN = TS.types["sensor_msgs/msg/LaserScan"]
    TWIST = TS.types["geometry_msgs/msg/Twist"]
    VEC3 = TS.types["geometry_msgs/msg/Vector3"]
    ODOM = TS.types["nav_msgs/msg/Odometry"]
    POSE_COV = TS.types["geometry_msgs/msg/PoseWithCovariance"]
    TWIST_COV = TS.types["geometry_msgs/msg/TwistWithCovariance"]
    POSE = TS.types["geometry_msgs/msg/Pose"]
    POINT = TS.types["geometry_msgs/msg/Point"]
    QUAT = TS.types["geometry_msgs/msg/Quaternion"]

SEC = 10 ** 9


def header(seq=0):
    return HEADER(seq=seq, stamp=T(sec=0, nanosec=0), frame_id="f")


def image(value, encoding="rgb8", width=4, height=3):
    channels = 1 if encoding == "mono8" else 3
    data = np.full(width * height * channels, value, dtype=np.uint8)
    return IMAGE(header=header(), height=height, width=width, encoding=encoding, is_bigendian=0,
                 step=width * channels, data=data)


def scan(ranges, range_min=0.15, range_max=12.0):
    return SCAN(header=header(), angle_min=-3.14, angle_max=3.14, angle_increment=0.1, time_increment=0.0,
                scan_time=0.1, range_min=range_min, range_max=range_max,
                ranges=np.array(ranges, dtype=np.float32), intensities=np.array([], dtype=np.float32))


def twist(linear, angular):
    return TWIST(linear=VEC3(x=linear, y=0.0, z=0.0), angular=VEC3(x=0.0, y=0.0, z=angular))


def odom(x, yaw_deg):
    import math
    half = math.radians(yaw_deg) / 2
    pose = POSE(position=POINT(x=x, y=0.0, z=0.0), orientation=QUAT(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)))
    tw = TWIST(linear=VEC3(x=0.0, y=0.0, z=0.0), angular=VEC3(x=0.0, y=0.0, z=0.0))
    return ODOM(header=header(), child_frame_id="b", pose=POSE_COV(pose=pose, covariance=np.zeros(36)),
                twist=TWIST_COV(twist=tw, covariance=np.zeros(36)))


def make_bag(path, items, extra_connections=()):
    """items: list of (topic, ros type, time_s, message)."""
    with Writer(Path(path)) as writer:
        connections = {}
        for topic, msgtype in list(extra_connections) + [(i[0], i[1]) for i in items]:
            if topic not in connections:
                connections[topic] = writer.add_connection(topic, msgtype, typestore=TS)
        for topic, msgtype, seconds, message in sorted(items, key=lambda i: i[2]):
            writer.write(connections[topic], int(seconds * SEC) + 5 * SEC, TS.serialize_ros1(message, msgtype))


CAM, LIDAR, CMD, ODOM_TOPIC = "/csi_cam_0/image_raw", "/scan", "/cmd_vel", "/odom"


@unittest.skipUnless(HAVE_LIBS, "rosbags, numpy and Pillow are needed (requirements-smartcity-laptop.txt)")
class ReplayBagTests(unittest.TestCase):
    def setUp(self):
        self._directory = tempfile.TemporaryDirectory()
        self.addCleanup(self._directory.cleanup)
        self.root = self._directory.name
        self.bag = os.path.join(self.root, "t.bag")
        self.out = os.path.join(self.root, "out")

    def run_main(self, argv):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = replay_bag.main(argv)
        return code, out.getvalue(), err.getvalue()

    def standard_items(self):
        items = []
        for k in range(21):  # 10 Hz camera for 2 s
            items.append((CAM, "sensor_msgs/msg/Image", k * 0.1, image(k * 10)))
        for k in range(9):  # 4 Hz LiDAR
            items.append((LIDAR, "sensor_msgs/msg/LaserScan", k * 0.25, scan([1.0, 2.0, float("inf"), 0.01, 99.0])))
        items.append((CMD, "geometry_msgs/msg/Twist", 0.5, twist(0.3, 0.1)))
        items.append((ODOM_TOPIC, "nav_msgs/msg/Odometry", 0.0, odom(0.0, 0.0)))
        items.append((ODOM_TOPIC, "nav_msgs/msg/Odometry", 1.0, odom(1.5, 90.0)))
        return items

    def load_replay(self):
        text = Path(self.out, "replay.html").read_text(encoding="utf-8")
        match = re.search(r'<script id="data" type="application/json">(.*?)</script>', text, re.S)
        return json.loads(match.group(1)), text

    def test_writes_page_and_meta_with_expected_counts(self):
        make_bag(self.bag, self.standard_items())
        code, out, err = self.run_main([self.bag, "--out-dir", self.out, "--rate", "2"])
        self.assertEqual(code, 0, err)
        data, _ = self.load_replay()
        self.assertEqual(data["meta"]["samples"], 5)  # 0, 0.5, 1.0, 1.5, 2.0 s
        self.assertEqual(data["meta"]["topics"], {"image": CAM, "scan": LIDAR, "cmd": CMD, "odom": ODOM_TOPIC})
        self.assertEqual(data["meta"]["stats"][CAM]["count"], 21)
        self.assertEqual(data["meta"]["stats"][CAM]["rate_hz"], 10.0)
        self.assertTrue(Path(self.out, "replay_meta.json").exists())

    def test_each_sample_uses_latest_message_at_or_before_it_and_reports_age(self):
        make_bag(self.bag, self.standard_items())
        self.run_main([self.bag, "--out-dir", self.out, "--rate", "3"])
        data, _ = self.load_replay()
        times = data["times"]
        self.assertAlmostEqual(times[1], 1 / 3, places=3)
        # sample at 0.333 s: camera frames at 0.3 (age ~33 ms), scan at 0.25 (age ~83 ms)
        self.assertEqual(data["image_age_ms"][1], 33)
        self.assertEqual(data["scan_age_ms"][1], 83)
        self.assertEqual(data["image_age_ms"][0], 0)

    def test_repeated_messages_are_not_encoded_twice(self):
        make_bag(self.bag, self.standard_items())
        self.run_main([self.bag, "--out-dir", self.out, "--rate", "20"])
        data, _ = self.load_replay()
        self.assertLessEqual(len(data["frames"]), 21)
        self.assertLessEqual(len(data["scans"]), 9)
        self.assertEqual(len(data["image_idx"]), len(data["times"]))

    def test_invalid_scan_readings_are_marked_and_valid_ones_kept_in_mm(self):
        make_bag(self.bag, self.standard_items())
        self.run_main([self.bag, "--out-dir", self.out])
        data, _ = self.load_replay()
        self.assertEqual(data["scans"][0]["r"], [1000, 2000, -1, -1, -1])  # inf, below range_min, above range_max

    def test_cmd_and_odom_are_recorded_with_yaw_in_degrees(self):
        make_bag(self.bag, self.standard_items())
        self.run_main([self.bag, "--out-dir", self.out])
        data, _ = self.load_replay()
        self.assertEqual(data["cmd"], [[0.5, 0.3, 0.1]])
        self.assertEqual(data["odom"][0][3], 0.0)
        self.assertAlmostEqual(data["odom"][1][3], 90.0, places=2)
        self.assertEqual(data["odom"][1][1], 1.5)

    def test_missing_command_messages_are_flagged_not_invented(self):
        items = [i for i in self.standard_items() if i[0] != CMD]
        make_bag(self.bag, items, extra_connections=[(CMD, "geometry_msgs/msg/Twist")])
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 0, err)
        data, html = self.load_replay()
        self.assertEqual(data["cmd"], [])
        self.assertEqual(data["meta"]["stats"][CMD]["count"], 0)
        self.assertIn("0 message", html)

    def test_messages_from_every_publisher_of_a_topic_are_kept(self):
        # Real bags hold one connection per publisher, e.g. one per `rostopic pub` call.
        with Writer(Path(self.bag)) as writer:
            camera = writer.add_connection(CAM, "sensor_msgs/msg/Image", typestore=TS)
            writer.write(camera, 5 * SEC, TS.serialize_ros1(image(1), "sensor_msgs/msg/Image"))
            for n, speed in enumerate((0.1, 0.2, 0.0)):
                connection = writer.add_connection(CMD, "geometry_msgs/msg/Twist", typestore=TS,
                                                   callerid="/rostopic_{}".format(n))
                writer.write(connection, (6 + n) * SEC,
                             TS.serialize_ros1(twist(speed, 0.0), "geometry_msgs/msg/Twist"))
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 0, err)
        data, _ = self.load_replay()
        self.assertEqual([row[1] for row in data["cmd"]], [0.1, 0.2, 0.0])
        self.assertEqual(data["meta"]["stats"][CMD]["count"], 3)

    def test_absent_roles_are_reported_as_none(self):
        items = [i for i in self.standard_items() if i[0] in (CAM, LIDAR)]
        make_bag(self.bag, items)
        code, _, _ = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 0)
        data, _ = self.load_replay()
        self.assertIsNone(data["meta"]["topics"]["cmd"])
        self.assertIsNone(data["meta"]["topics"]["odom"])

    def test_ambiguous_topics_require_an_explicit_choice(self):
        items = self.standard_items() + [("/other_cam", "sensor_msgs/msg/Image", 0.0, image(1))]
        make_bag(self.bag, items)
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 1)
        self.assertIn("--image-topic", err)
        self.assertFalse(os.path.exists(self.out))
        code, _, err = self.run_main([self.bag, "--out-dir", self.out, "--image-topic", "/other_cam"])
        self.assertEqual(code, 0, err)
        code, _, err = self.run_main([self.bag, "--out-dir", self.out + "2", "--image-topic", "/scan"])
        self.assertEqual(code, 1)
        self.assertIn("not a sensor_msgs/Image", err)

    def test_existing_nonempty_output_directory_is_refused(self):
        make_bag(self.bag, self.standard_items())
        os.makedirs(self.out)
        Path(self.out, "keep.txt").write_text("x")
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 1)
        self.assertIn("not empty", err)
        self.assertEqual(os.listdir(self.out), ["keep.txt"])

    def test_empty_existing_output_directory_is_accepted(self):
        make_bag(self.bag, self.standard_items())
        os.makedirs(self.out)
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 0, err)

    def test_too_many_samples_is_refused_before_decoding(self):
        make_bag(self.bag, self.standard_items())
        code, _, err = self.run_main([self.bag, "--out-dir", self.out, "--rate", "10", "--max-frames", "5"])
        self.assertEqual(code, 1)
        self.assertIn("--max-frames", err)
        self.assertFalse(os.path.exists(self.out))

    def test_unsupported_image_encoding_is_refused_not_guessed(self):
        items = [(CAM, "sensor_msgs/msg/Image", 0.0, image(1, encoding="bayer_rggb8"))]
        make_bag(self.bag, items)
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 1)
        self.assertIn("bayer_rggb8", err)

    def test_bgr8_and_mono8_images_are_accepted(self):
        for encoding in ("bgr8", "mono8"):
            make_bag(self.bag, [(CAM, "sensor_msgs/msg/Image", 0.0, image(7, encoding=encoding))])
            out = self.out + encoding
            code, _, err = self.run_main([self.bag, "--out-dir", out])
            self.assertEqual(code, 0, err)
            os.remove(self.bag)

    def test_inconsistent_image_size_is_refused(self):
        bad = image(1)
        bad.data = bad.data[:-1]
        make_bag(self.bag, [(CAM, "sensor_msgs/msg/Image", 0.0, bad)])
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 1)
        self.assertIn("Inconsistent image", err)

    def test_data_block_cannot_close_the_script_tag(self):
        make_bag(self.bag, self.standard_items())
        self.run_main([self.bag, "--out-dir", self.out])
        _, html = self.load_replay()
        block = html.split('type="application/json">', 1)[1].split("</script>", 1)[0]
        self.assertNotIn("</", block)

    def test_bag_without_image_or_scan_is_refused(self):
        make_bag(self.bag, [(CMD, "geometry_msgs/msg/Twist", 0.0, twist(0.1, 0.0))])
        code, _, err = self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(code, 1)
        self.assertIn("neither an Image nor a LaserScan", err)

    def test_missing_bag_and_bad_rate_are_refused(self):
        code, _, err = self.run_main([os.path.join(self.root, "nope.bag"), "--out-dir", self.out])
        self.assertEqual(code, 1)
        self.assertIn("not found", err)
        make_bag(self.bag, self.standard_items())
        for rate in ("0", "-1", "nan"):
            code, _, err = self.run_main([self.bag, "--out-dir", self.out, "--rate", rate])
            self.assertEqual(code, 1, rate)

    def test_source_bag_is_not_modified(self):
        make_bag(self.bag, self.standard_items())
        before = Path(self.bag).read_bytes()
        self.run_main([self.bag, "--out-dir", self.out])
        self.assertEqual(Path(self.bag).read_bytes(), before)
        self.assertEqual(sorted(os.listdir(self.root)), ["out", "t.bag"])


if __name__ == "__main__":
    unittest.main()
