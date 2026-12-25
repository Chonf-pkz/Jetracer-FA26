import json
import math
import multiprocessing
import os
import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import lidar_drive as ld  # noqa: E402


def sweep_bytes(distance_at):
    """One turn of the sensor protocol; distance_at takes the car heading (0 ahead, + left)."""
    out = bytearray()
    for raw in range(360):
        q6, d = raw * 64, int(distance_at(-raw % 360) * 4000)
        out += bytes([0x3D if raw == 0 else 0x3E, (q6 << 1 & 0xFF) | 1, q6 >> 7, d & 0xFF, d >> 8])
    return bytes(out)


def box(centre, distance, half=12):
    return lambda h: distance if abs((h - centre + 180) % 360 - 180) <= half else 3.0


def decide(distance_at):
    parser = ld.SweepParser()
    data = ld.DESCRIPTOR + sweep_bytes(distance_at) * 2
    sweeps = [s for i in range(0, len(data), 37) for s in parser.feed(data[i:i + 37])]
    follower = ld.GapFollower(ld.load_config(str(ROOT / "configs" / "smartcity_gap.json")))
    return sweeps, follower.decide(-math.pi, 2 * math.pi / 360, sweeps[0], ld.RANGE_MIN_M, ld.RANGE_MAX_M)


def board_frame(**wheels):
    body = bytearray(42)
    body[0:4] = bytes([0xAA, 0x55, 43, 1])
    struct.pack_into(">3h", body, 22, 1234, -50, 100)
    struct.pack_into(">4h", body, 34, 15, 16, wheels.get("set_left", 0), wheels.get("set_right", 0))
    return bytes(body) + bytes([sum(body) & 0xFF])


def speeds(data):
    """(linear, angular) of every velocity frame, checking each checksum."""
    out, at = [], data.find(b"\xaa\x55\x0b\x11")
    while 0 <= at <= len(data) - 11:
        chunk = data[at:at + 11]
        assert sum(chunk[:10]) & 0xFF == chunk[10]
        x, y, yaw = struct.unpack(">3h", chunk[4:10])
        assert x == y
        out.append((x / 1000.0, yaw / 1000.0))
        at = data.find(b"\xaa\x55\x0b\x11", at + 11)
    return out


class ParserTests(unittest.TestCase):
    def test_sides_match_the_car(self):
        for centre, bin_index in ((0, 0), (90, 90), (270, 270)):
            sweeps, _ = decide(box(centre, 0.5))
            self.assertAlmostEqual(sweeps[0][bin_index], 0.5, places=2)
            self.assertAlmostEqual(sweeps[0][(bin_index + 180) % 360], 3.0, places=2)

    def test_decisions(self):
        self.assertEqual(decide(lambda h: 3.0)[1]["state"], "forward")
        self.assertEqual(decide(box(0, 0.25))[1]["state"], "stop")
        self.assertEqual(decide(box(350, 0.8, 14))[1]["state"], "avoid_left")
        self.assertEqual(decide(box(10, 0.8, 14))[1]["state"], "avoid_right")

    def test_recovers_after_lost_bytes(self):
        parser = ld.SweepParser()
        good = sweep_bytes(lambda h: 2.0)
        found = parser.feed(ld.DESCRIPTOR + good + good[:101] + good[103:] + good * 3)
        self.assertGreaterEqual(len(found), 3)
        self.assertTrue(all(abs(r - 2.0) < 0.01 for r in found[-1] if not math.isinf(r)))


class MotorTests(unittest.TestCase):
    def start(self):
        ours, theirs = multiprocessing.Pipe()
        sent = []
        thread = threading.Thread(target=ld.motor_loop, args=(theirs, sent.append, lambda: b""), daemon=True)
        thread.start()
        ours.send((0.15, 0.4))
        time.sleep(0.15)
        self.assertEqual(speeds(sent[-1]), [(0.15, 0.4)])
        return ours, sent, thread

    def test_frames_match_the_vendor_source(self):
        # Worked by hand from SetVelocity and SetParams in waveshare/jetracer_ros src/jetracer.cpp.
        self.assertEqual(ld.velocity_frame(0.15, -0.2).hex(), "aa550b1100960096ff387e")
        self.assertEqual(ld.SETUP[0].hex()[:28], "aa550f12015e0078000003e80000")
        self.assertEqual(len(ld.SETUP[0]), 15)
        self.assertEqual(len(ld.SETUP[1]), 21)

    def test_telemetry(self):
        buf = bytearray(b"\x55\xaa" + board_frame() + b"\xaa\x55\x2b\x01" + board_frame(set_left=7) + board_frame()[:9])
        got = ld.read_telemetry(buf)
        self.assertEqual((got["odom_x_m"], got["wheel_left"], got["wheel_right"]), (1.234, 15, 16))
        self.assertIsNone(ld.read_telemetry(bytearray(board_frame()[:-1] + b"\x00")))

    def test_stops_when_commands_stop(self):
        _, sent, _ = self.start()
        time.sleep(0.6)
        self.assertEqual(speeds(sent[-1]), [(0.0, 0.0)])

    def test_stops_on_close_and_on_bad_command(self):
        for last in (None, (5.0, 0.0), (-0.3, 0.0), "eof"):
            ours, sent, thread = self.start()
            ours.close() if last == "eof" else ours.send(last)
            thread.join(2)
            self.assertFalse(thread.is_alive())
            self.assertEqual(speeds(sent[-1]), [(0.0, 0.0)])


class ArgumentTests(unittest.TestCase):
    def test_refusals(self):
        for argv in (["--drive"], ["--speed", "0.1"], ["--drive", "--speed", "2"], ["--bench", "--speed", "0.1"],
                     ["--drive", "--speed", "0.1", "--duration", "0"], ["--drive", "--bench", "--speed", "0.1"]):
            with mock.patch("sys.stderr"), self.assertRaises(SystemExit):
                ld.parse_args(argv)


class FakeMotor:
    def __init__(self):
        self.sent, self.closed, self.telemetry = [], False, None

    def send(self, throttle, steering):
        self.sent.append((time.monotonic(), throttle, steering))

    def close(self):
        self.closed = True


@unittest.skipUnless(sys.platform.startswith("linux"), "needs a pseudo-terminal")
class EndToEndTests(unittest.TestCase):
    def run_with(self, scenes, extra):
        """Play each (seconds, distance_at or None) scene through a fake LiDAR port."""
        import pty
        import tty
        master, slave = pty.openpty()
        tty.setraw(slave)
        done = threading.Event()

        def lidar():
            seen = b""
            while b"\xa5\x20" not in seen:
                seen += os.read(master, 64)
            os.write(master, ld.DESCRIPTOR)
            for seconds, scene in scenes:
                end = time.monotonic() + seconds
                while time.monotonic() < end and not done.is_set():
                    if scene is not None:
                        os.write(master, sweep_bytes(scene))
                    time.sleep(0.125)
        threading.Thread(target=lidar, daemon=True).start()
        motor = FakeMotor()
        with tempfile.TemporaryDirectory() as logs:
            args = ld.parse_args(["--port", os.ttyname(slave), "--log-dir", logs] + extra)
            started = time.monotonic()
            code = ld.run(args, motor if args.drive else None)
            done.set()
            rows = [json.loads(line) for line in next(Path(logs).glob("*.jsonl")).read_text().splitlines()]
        return code, motor, rows, started

    def test_board_gets_zero_speed_when_the_program_is_killed(self):
        import pty
        import subprocess
        import tty
        master, slave = pty.openpty()
        tty.setraw(slave)
        received, running = bytearray(), [True]

        def board():
            os.set_blocking(master, False)
            while running[0]:
                try:
                    received.extend(os.read(master, 4096))
                except BlockingIOError:
                    pass
                os.write(master, board_frame())
                time.sleep(0.03)
        threading.Thread(target=board, daemon=True).start()
        code = ("import sys, time; sys.path[:0] = [{!r}]; import lidar_drive as ld; m = ld.Motor({!r})\n"
                "while True: m.send(0.15, 0.2); assert True; time.sleep(0.05)").format(
                    str(ROOT / "tools"), os.ttyname(slave))
        process = subprocess.Popen([sys.executable, "-B", "-c", code])
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and (0.15, 0.2) not in speeds(bytes(received)):
            time.sleep(0.05)
        self.assertIn((0.15, 0.2), speeds(bytes(received)))
        process.kill()
        process.wait()
        time.sleep(1.0)
        running[0] = False
        self.assertIn(ld.SETUP[0], bytes(received))
        self.assertIn(ld.SETUP[1], bytes(received))
        self.assertEqual(speeds(bytes(received))[-10:], [(0.0, 0.0)] * 10)

    def test_watch_only(self):
        code, _, rows, _ = self.run_with([(4, lambda h: 3.0)], ["--duration", "1.5"])
        self.assertEqual(code, 0)
        self.assertGreater(len(rows), 6)
        self.assertFalse(any(r["decision"]["driving"] or r["decision"]["sent_linear"] for r in rows))

    def test_drive_waits_moves_and_stops(self):
        code, motor, rows, started = self.run_with(
            [(4.5, lambda h: 3.0), (1.0, box(0, 0.25)), (1.0, lambda h: 3.0), (3.0, None)],
            ["--drive", "--speed", "0.15", "--duration", "5", "--countdown", "3"])
        self.assertEqual(code, 0)
        self.assertTrue(motor.closed)
        first = next(t for t, throttle, _ in motor.sent if throttle)
        self.assertGreater(first - started, 5.0)  # 2.2 s LiDAR start + 3 s countdown
        self.assertEqual(motor.sent[-1][1], 0.0)
        states = [r["decision"]["reason"] for r in rows if r["decision"]["driving"]]
        self.assertIn("obstacle_too_close", states)
        self.assertIn("no_scan", states)
        for row in rows:
            if row["decision"]["state"] == "stop":
                self.assertEqual(row["decision"]["sent_linear"], 0.0)

    def test_drive_refuses_without_lidar(self):
        code, motor, _, _ = self.run_with([(8, None)], ["--drive", "--speed", "0.15", "--countdown", "3"])
        self.assertEqual(code, 1)
        self.assertFalse(any(throttle for _, throttle, _ in motor.sent))


if __name__ == "__main__":
    unittest.main()
