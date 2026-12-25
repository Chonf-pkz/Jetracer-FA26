"""The ROS-free runner on simulated roads. Simulated only: it proves nothing about grip, braking or the real LiDAR."""
import math
import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
import lidar_drive as ld  # noqa: E402

DT, WHEELBASE, LIDAR_AHEAD = 0.125, 0.155, 0.135
LOCK = math.atan(WHEELBASE / 0.42)


def box(x, y, w, h):
    return [(x, y, x + w, y), (x + w, y, x + w, y + h), (x + w, y + h, x, y + h), (x, y + h, x, y)]


# A closed loop 0.58 m wide: outer walls 4.0 x 2.4 m, one island.
LOOP = box(0, 0, 4.0, 2.4) + box(0.58, 0.58, 2.84, 1.24)
# Boxes at the wall leaving about 0.36 m, on both long sides.
BOXES = box(2.0, 0.0, 0.15, 0.20) + box(2.0, 2.22, 0.2, 0.18) + box(1.0, 2.0 - 0.18, 0.15, 0.20)
DEAD_END = [(0, 0, 3, 0), (0, 0.58, 3, 0.58), (3, 0, 3, 0.58), (0, 0, 0, -1.5), (0, 0.58, 0, 2), (-2, -1.5, 0, -1.5),
            (-2, 2, 0, 2), (-2, -1.5, -2, 2)]

# As on the photos of 25/12: two islands with a cross street between them and panels standing across the road.
TOWN = (box(0, 0, 4.0, 1.74) + box(0.58, 0.58, 1.13, 0.58) + box(2.29, 0.58, 1.13, 0.58)
        + [(3.1, 0, 3.1, 0.58), (0.9, 1.16, 0.9, 1.74)])


def hit(ox, oy, angle, walls):
    dx, dy, best = math.cos(angle), math.sin(angle), float("inf")
    for x1, y1, x2, y2 in walls:
        ex, ey = x2 - x1, y2 - y1
        d = dx * ey - dy * ex
        if abs(d) > 1e-12:
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / d
            if 0 < t < best and 0 <= ((x1 - ox) * dy - (y1 - oy) * dx) / d <= 1:
                best = t
    return best


def touching(x, y, heading, walls):
    c, s = math.cos(heading), math.sin(heading)
    corner = [(x + a * c - b * s, y + a * s + b * c) for a, b in ((-.03, -.09), (.22, -.09), (.22, .09), (-.03, .09))]
    for (ax, ay), (bx, by) in zip(corner, corner[1:] + corner[:1]):
        length = math.hypot(bx - ax, by - ay)
        if hit(ax, ay, math.atan2(by - ay, bx - ax), walls) <= length:
            return True
    return False


def drive(walls, speed, seconds, x, y, heading=0.0, direct_steering=False, missing=0.26, seed=1):
    """direct_steering: the board may instead map angular straight to a wheel angle; both are tried."""
    now, rng = [0.0], random.Random(seed)
    pilot = ld.Pilot(ld.load_config(str(ROOT / "configs" / "smartcity_gap.json")), speed, clock=lambda: now[0])
    v = wheels = path = 0.0
    out = {"touches": 0, "reasons": set(), "top": 0.0, "track": [], "log": []}
    was = False
    command = (0.0, 0.0)
    while now[0] < seconds:
        lx, ly = x + LIDAR_AHEAD * math.cos(heading), y + LIDAR_AHEAD * math.sin(heading)
        ranges = []
        for i in range(ld.BINS):
            r = hit(lx, ly, heading + math.radians(i), walls) if rng.random() > missing else float("inf")
            ranges.append(r + rng.gauss(0, 0.005) if ld.RANGE_MIN_M <= r <= ld.RANGE_MAX_M else float("inf"))
        previous = command
        decision, *command = pilot.decide(ranges)
        out["reasons"].add(decision["reason"])
        for k in range(5):  # the command arrives 0.05 s after the sweep
            linear, angular = previous if k < 2 else command
            if direct_steering:
                want = max(-1.0, min(1.0, angular / 0.4)) * LOCK
            else:
                want = math.atan(WHEELBASE * angular / abs(linear)) if abs(linear) > 0.01 else wheels
            want = max(-LOCK, min(LOCK, want))
            wheels += max(-0.15, min(0.15, want - wheels))
            v += 0.13 * (0.9 * linear - v)
            step = v * DT / 5
            x, y, heading = x + step * math.cos(heading), y + step * math.sin(heading), (
                heading + step * math.tan(wheels) / WHEELBASE)
            path += max(0.0, step)
        touch = touching(x, y, heading, walls)
        out["touches"] += touch and not was
        was = touch
        out["top"] = max(out["top"], v)
        out["track"].append((x, y))
        out["log"].append((now[0], x, y, math.degrees(heading), decision))
        now[0] += DT
    out["mean"] = path / seconds
    return out


class CourseTests(unittest.TestCase):
    def test_empty_loop(self):
        for direct in (False, True):
            slow, fast = (drive(LOOP, v, 40, 1.0, 0.29, direct_steering=direct) for v in (0.3, 0.8))
            self.assertEqual((slow["touches"], fast["touches"]), (0, 0))
            self.assertGreater(fast["mean"], slow["mean"])
            self.assertGreater(fast["top"], 0.45)

    def test_loop_with_boxes_keeps_going(self):
        for direct in (False, True):
            run = drive(LOOP + BOXES, 0.8, 60, 1.0, 0.29, direct_steering=direct)
            self.assertEqual(run["touches"], 0)
            late = run["track"][-160:]
            self.assertGreater(max(x for x, _ in late) - min(x for x, _ in late), 0.5)

    def test_gets_out_of_a_dead_end(self):
        run = drive(DEAD_END, 0.8, 60, 1.0, 0.29)
        self.assertEqual(run["touches"], 0)
        self.assertIn("way_out", run["reasons"])
        self.assertLess(min(x for x, _ in run["track"]), 0.0)

    def test_panels_across_the_road(self):
        for seed in (1, 2):
            run = drive(TOWN, 0.8, 40, 2.3, 0.29, seed=seed)
            self.assertEqual(run["touches"], 0)
            self.assertIn("way_out", run["reasons"])
            self.assertTrue(any(x < 1.2 or y > 1.0 for x, y in run["track"]))  # left the dead end

    def test_starts_too_close_to_a_box(self):
        run = drive(LOOP + box(2.0, 0.0, 0.15, 0.22), 0.8, 30, 1.62, 0.20)
        self.assertEqual(run["touches"], 0)
        self.assertGreater(max(x for x, _ in run["track"]), 2.5)


class WayOutTests(unittest.TestCase):
    @staticmethod
    def seen(walls, x, y):
        out = []
        for i in range(360):
            a = math.radians(i)
            r = hit(x, y, a, walls)
            if ld.RANGE_MIN_M <= r < 3:
                out.append((r * math.cos(a), r * math.sin(a)))
        return out

    def test_backs_out_to_the_side_road(self):
        # A 0.4 m road closed ahead, side road 0.4 m wide behind the car on both sides.
        walls = [(-3, .2, -.9, .2), (-.5, .2, .4, .2), (-3, -.2, -.9, -.2), (-.5, -.2, .4, -.2), (.4, -.2, .4, .2),
                 (-.9, .2, -.9, 3), (-.5, .2, -.5, 3), (-.9, -.2, -.9, -3), (-.5, -.2, -.5, -3)]
        moves, found, _ = ld.find_way_out(self.seen(walls, 0, 0))
        self.assertTrue(found)
        self.assertEqual(moves[0][0], -1)
        x = y = yaw = 0.0
        for gear, curvature, way in moves:  # the plan itself stays clear of the walls
            for _ in range(int(round(way / 0.05))):
                x, y, yaw = ld.moved(x, y, yaw, gear * 0.05, curvature)
                axle = (x - ld.REAR_AXLE_M * math.cos(yaw), y - ld.REAR_AXLE_M * math.sin(yaw))
                self.assertFalse(touching(axle[0], axle[1], yaw, walls))
        self.assertGreater(abs(math.degrees(yaw)), 40)

    def test_a_sealed_box_gives_no_move_into_a_wall(self):
        moves, found, _ = ld.find_way_out(self.seen(box(-.2, -.15, .42, .30), 0, 0))
        self.assertFalse(found)
        self.assertEqual(moves, [])

    def test_a_lost_scan_drops_the_manoeuvre(self):
        pilot = ld.Pilot(ld.load_config(str(ROOT / "configs" / "smartcity_gap.json")), 0.5, clock=lambda: 0.0)
        pilot.recovery.moves = [(-1, 0.0, 0.5)]
        _, linear, angular = pilot.lost()
        self.assertEqual((linear, angular, pilot.recovery.moves), (0.0, 0.0, []))


if __name__ == "__main__":
    unittest.main()
