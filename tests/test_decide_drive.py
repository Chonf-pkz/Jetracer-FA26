"""The on-car Bai 3 program with a fake camera, fake LiDAR port and fake motor."""
import importlib.util
import json
import os
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tools"), str(ROOT / "tests")]
import decide_drive as dd  # noqa: E402
import lidar_drive  # noqa: E402
from test_lidar_drive import FakeMotor, sweep_bytes  # noqa: E402

PICTURE = types.SimpleNamespace(shape=(360, 640, 3))


class FakeCapture(object):
    def __init__(self, seconds=1e9):
        self.end, self.released = time.monotonic() + seconds, False

    def read(self):
        time.sleep(0.03)
        return (True, PICTURE) if time.monotonic() < self.end else (False, None)

    def release(self):
        self.released = True


class FakeGate(object):
    """Red between two times after its first picture."""
    zebra = zebra_seen = lamp = None
    reason, color, slow, commit_until = "no_light", "", False, 0.0

    def __init__(self, red_from=1e9, red_to=1e9):
        self.red, self.first, self.hold = (red_from, red_to), None, False

    @property
    def state(self):
        return "hold" if self.hold else "idle"

    def update(self, frame, stamp):
        self.first = self.first or stamp
        self.hold = self.red[0] <= stamp - self.first < self.red[1]


class FakeWriter(object):
    def __init__(self):
        self.frames, self.released = 0, False

    def write(self, frame):
        self.frames += 1

    def release(self):
        self.released = True


class CameraTests(unittest.TestCase):
    def test_reads_records_and_closes(self):
        with tempfile.TemporaryDirectory() as logs:
            capture, writer, seen = FakeCapture(), FakeWriter(), []
            camera = dd.LightCamera(logs, capture, writer)
            camera.start(types.SimpleNamespace(gate=FakeGate(), see=lambda *a: seen.append(a)))
            time.sleep(1.0)
            camera.close()
            rows = [json.loads(line) for line in next(Path(logs).glob("camera_*.jsonl")).read_text().splitlines()]
        self.assertEqual(len(rows), len(seen))
        self.assertGreater(len(rows), 8)
        self.assertEqual([r["inputs"]["camera"] for r in rows], [s[2] for s in seen])
        videoed = [r["decision"]["video_frame"] for r in rows if r["decision"]["video_frame"] is not None]
        self.assertEqual(videoed, list(range(writer.frames)))
        self.assertTrue(capture.released and writer.released)

    def test_a_camera_that_does_not_open_leaves_the_motor_stopped(self):
        motor = FakeMotor()
        with tempfile.TemporaryDirectory() as logs:
            args = lidar_drive.parse_args(["--log-dir", logs, "--drive", "--speed", "0.15"])
            original, dd.open_capture = dd.open_capture, lambda: FakeCapture(0)
            try:
                with self.assertRaises(RuntimeError):
                    dd.run(args, motor)
            finally:
                dd.open_capture = original
        self.assertTrue(motor.closed)
        self.assertEqual(motor.sent, [])


@unittest.skipUnless(sys.platform.startswith("linux"), "needs a pseudo-terminal")
class EndToEndTests(unittest.TestCase):
    def drive(self, capture, gate, extra):
        import pty
        import tty
        master, slave = pty.openpty()
        tty.setraw(slave)
        done = threading.Event()

        def lidar():
            seen = b""
            while b"\xa5\x20" not in seen:
                seen += os.read(master, 64)
            os.write(master, lidar_drive.DESCRIPTOR)
            while not done.is_set():
                os.write(master, sweep_bytes(lambda h: 3.0))
                time.sleep(0.125)
        threading.Thread(target=lidar, daemon=True).start()
        motor = FakeMotor()
        with tempfile.TemporaryDirectory() as logs:
            args = lidar_drive.parse_args(["--port", os.ttyname(slave), "--log-dir", logs] + extra)
            code = dd.run(args, motor if args.drive else None, dd.LightCamera(logs, capture, FakeWriter()), gate,
                          narrow=importlib.util.find_spec("numpy") is not None)
            done.set()
            rows = [json.loads(line) for line in next(Path(logs).glob("decision_*.jsonl")).read_text().splitlines()]
            pictures = [json.loads(line) for line in next(Path(logs).glob("camera_*.jsonl")).read_text().splitlines()]
        self.assertTrue(capture.released)
        self.assertIs(lidar_drive.Pilot, dd.LidarPilot)
        return code, motor, rows, pictures

    def test_red_stops_and_green_goes(self):
        # 2.2 s LiDAR start, 3 s countdown, so driving starts about 5.3 s after the first picture
        code, motor, rows, pictures = self.drive(
            FakeCapture(), FakeGate(6.5, 8.5), ["--drive", "--speed", "0.15", "--duration", "5", "--countdown", "3"])
        self.assertEqual(code, 0)
        self.assertTrue(motor.closed)
        driven = [r["decision"] for r in rows if r["decision"]["driving"]]
        moving = [d["sent_linear"] > 0 for d in driven]
        self.assertTrue(moving[0] and moving[-1])
        red = [d for d in driven if d["reason"] == "red_light"]
        self.assertGreater(len(red), 10)
        self.assertEqual({d["sent_linear"] for d in red}, {0.0})
        self.assertTrue(all(d["ranges_mm"] for d in red))  # the LiDAR is logged while waiting too
        stamps = {p["inputs"]["camera"] for p in pictures}
        self.assertTrue(all(r["inputs"]["camera"] in stamps for r in rows))

    def test_camera_lost_stops_the_car(self):
        _, motor, rows, _ = self.drive(
            FakeCapture(6.5), FakeGate(), ["--drive", "--speed", "0.15", "--duration", "4", "--countdown", "3"])
        self.assertTrue(any(linear > 0 for _, linear, _ in motor.sent))
        self.assertEqual(rows[-1]["decision"]["reason"], "camera_lost")
        self.assertEqual([linear for _, linear, _ in motor.sent[-10:]], [0.0] * 10)

    def test_watch_only(self):
        code, _, rows, pictures = self.drive(FakeCapture(), FakeGate(), ["--duration", "1.5"])
        self.assertEqual(code, 0)
        self.assertFalse(any(r["decision"]["sent_linear"] for r in rows))
        self.assertGreater(len(pictures), 20)


if __name__ == "__main__":
    unittest.main()
