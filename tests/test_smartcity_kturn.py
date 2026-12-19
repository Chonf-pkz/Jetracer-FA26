"""Tests for the turn-round-in-a-dead-end part of runtime/recovery.py. Simulated only: no car, no ROS.

The simulated car is a kinematic bicycle with the numbers measured on jetracer-5 on 19/12 (rear-axle turning
radius 0.42 m at full lock, the same wheel angle going back, the real speed about 0.87 of the command) and a
speed that follows the command with a lag, so it coasts after a stop. The LiDAR is a ray-caster against straight
walls, mounted turned 180 degrees as on the car. None of this proves the car does the same."""
import math
import os
import unittest

from runtime import gap_follow, recovery

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = gap_follow.load_config(os.path.join(ROOT, "configs", "smartcity_gap.json"))
REAR_M = 0.157          # LiDAR centre to the tail, as passed on the car (--car-rear-m 0.157)
WHEELBASE = 0.155
RADIUS = 0.42           # rear-axle turning radius at full lock, measured
LOCK = math.atan(WHEELBASE / RADIUS)
LIDAR_AHEAD = 0.135     # LiDAR in front of the rear axle (ruler)
ROAD = 0.58
BEAMS = 360
INCREMENT = 2 * math.pi / BEAMS
DT = 0.125              # 8 Hz scans


def ray_hit(ox, oy, angle, segments):
    dx, dy = math.cos(angle), math.sin(angle)
    best = float("inf")
    for (x1, y1, x2, y2) in segments:
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        if abs(denom) < 1e-12:
            continue
        t = ((x1 - ox) * ey - (y1 - oy) * ex) / denom
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / denom
        if t > 0 and 0.0 <= u <= 1.0 and t < best:
            best = t
    return best


class World(object):
    """A road of width ROAD along x, closed by a wall at ``end_x`` (None: open both ways)."""

    def __init__(self, end_x=None, width=ROAD):
        self.width = width
        x_end = 6.0 if end_x is None else end_x
        self.segments = [(-6.0, 0.0, x_end, 0.0), (-6.0, width, x_end, width), (-6.0, 0.0, -6.0, width)]
        if end_x is not None:
            self.segments.append((end_x, 0.0, end_x, width))


class Car(object):
    """Rear-axle pose. The body used for collisions is the real one: ``length`` long, 0.18 m wide."""

    def __init__(self, x, y, heading, length=0.25, tail=0.03):
        self.x, self.y, self.heading = x, y, heading
        self.front, self.tail, self.half = length - tail, tail, 0.09
        self.speed = 0.0

    def lidar(self):
        return (self.x + LIDAR_AHEAD * math.cos(self.heading), self.y + LIDAR_AHEAD * math.sin(self.heading))

    def scan(self, world):
        ox, oy = self.lidar()
        ranges = []
        for i in range(BEAMS):
            laser = -math.pi + i * INCREMENT
            distance = ray_hit(ox, oy, self.heading + laser + math.pi, world.segments)  # laser 0 points to the rear
            ranges.append(distance if 0.15 <= distance <= 12.0 else float("inf"))
        return (-math.pi, INCREMENT, ranges, 0.15, 12.0)

    def move(self, linear, angular, dt=DT):
        """The steering saturates at 0.4 (measured); the real speed is 0.87 of the command and lags it."""
        wheels = max(-1.0, min(1.0, angular / 0.4)) * LOCK
        self.speed += 0.5 * (0.87 * linear - self.speed)
        self.x += self.speed * dt * math.cos(self.heading)
        self.y += self.speed * dt * math.sin(self.heading)
        self.heading += self.speed * dt * math.tan(wheels) / WHEELBASE

    def corners(self):
        c, s = math.cos(self.heading), math.sin(self.heading)
        return [(self.x + lx * c - ly * s, self.y + lx * s + ly * c)
                for lx, ly in ((-self.tail, -self.half), (-self.tail, self.half),
                               (self.front, self.half), (self.front, -self.half))]

    def clearance(self, world, end_x=None):
        """Smallest distance from a body corner to a wall (negative = through it)."""
        gaps = []
        for x, y in self.corners():
            gaps += [y, world.width - y]
            if end_x is not None:
                gaps.append(end_x - x)
        return min(gaps)


class Follower(object):
    """Stands in for the route/gap follower: drives forward when the corridor ahead is free, else stops blocked."""

    def __init__(self):
        self.config = dict(CONFIG)
        self.resets = 0

    def decide(self, angle_min, increment, ranges, range_min, range_max, scan_age_s=0.0, **kwargs):
        nearest = 2.0
        for i, distance in enumerate(ranges):
            if math.isinf(distance):
                continue
            angle = angle_min + i * increment + math.pi
            x, y = distance * math.cos(angle), distance * math.sin(angle)
            if x - self.config["car_front_m"] > 0 and abs(y) <= 0.13:
                nearest = min(nearest, x - self.config["car_front_m"])
        if nearest >= 0.4:
            return {"state": "forward", "reason": "clear", "linear": 0.15, "angular": 0.0, "heading_deg": 0.0}
        return {"state": "stop", "reason": "route_blocked", "linear": 0.0, "angular": 0.0, "heading_deg": 0.0}

    def lost_scan(self):
        return {"state": "stop", "reason": "no_scan", "linear": 0.0, "angular": 0.0}

    def reset(self):
        self.resets += 1


def run_dead_end(length=0.25, tail=0.03, kturn_after=1, params=None, seconds=150.0, width=ROAD, gap_to_wall=0.20,
                 start_y=None):
    """The car drives into a dead end and stops 0.20 m from the wall; run it until it has turned round and left."""
    nose = length - tail
    end_x = nose + gap_to_wall
    world = World(end_x=end_x, width=width)
    car = Car(0.0, width / 2.0 if start_y is None else start_y, 0.0, length=length, tail=tail)
    now = [1000.0]
    settings = {"kturn_after": kturn_after}
    settings.update(params or {})
    rig = recovery.BackUpRecovery(Follower(), REAR_M, settings, clock=lambda: now[0])
    log, worst, exit_at = [], 9.9, None
    for _ in range(int(seconds / DT)):
        now[0] += DT
        decision = rig.decide(*car.scan(world))
        log.append(decision)
        car.move(decision["linear"], decision["angular"])
        worst = min(worst, car.clearance(world, end_x))
        if math.cos(car.heading) < -0.8 and car.x < -0.6:
            exit_at = len(log)
            break
    return {"rig": rig, "car": car, "log": log, "worst": worst, "exit_at": exit_at}


class SweptClearanceTests(unittest.TestCase):
    BODY = (-0.157, 0.13, 0.10)
    OUTLINE = (-0.187, 0.16, 0.13)
    # A turning centre 100 m to the left is, over half a metre, a straight line: forward is +0.01 rad/m, backward -0.01.
    FAR = (-0.135, 100.0)

    def test_a_point_straight_ahead_is_reached_after_the_free_distance(self):
        # the nose outline is at x = 0.16; a point at 0.50 is 0.34 m away
        room = recovery.swept_clearance([(0.50, 0.0)], self.BODY, self.OUTLINE, self.FAR, 0.01, 0.6)
        self.assertAlmostEqual(room, 0.34, delta=0.03)

    def test_the_cars_own_body_is_ignored(self):
        room = recovery.swept_clearance([(0.05, 0.05), (-0.10, -0.08)], self.BODY, self.OUTLINE, self.FAR, 0.01, 0.4)
        self.assertAlmostEqual(room, 0.4, places=6)

    def test_nothing_around_means_the_whole_stroke(self):
        self.assertAlmostEqual(recovery.swept_clearance([], self.BODY, self.OUTLINE, (-0.135, 0.42), 2.38, 0.45), 0.45)

    def test_a_point_already_in_the_margin_and_in_the_way_gives_zero(self):
        self.assertEqual(recovery.swept_clearance([(0.145, 0.0)], self.BODY, self.OUTLINE, self.FAR, 0.01, 0.4), 0.0)

    def test_a_point_in_the_margin_that_the_motion_leaves_behind_does_not_block(self):
        # in the front margin: forward runs into it, backward leaves it
        forward = recovery.swept_clearance([(0.145, 0.0)], self.BODY, self.OUTLINE, self.FAR, 0.01, 0.4)
        backward = recovery.swept_clearance([(0.145, 0.0)], self.BODY, self.OUTLINE, self.FAR, -0.01, 0.4)
        self.assertEqual(forward, 0.0)
        self.assertAlmostEqual(backward, 0.4, places=6)

    def test_the_swept_circle_sees_a_wall_at_the_side_that_a_straight_sweep_misses(self):
        wall = [(x / 100.0, 0.29) for x in range(-30, 31)]  # a wall 0.29 m to the left
        straight = recovery.swept_clearance(wall, self.BODY, self.OUTLINE, self.FAR, 0.01, 0.45)
        turning_left = recovery.swept_clearance(wall, self.BODY, self.OUTLINE, (-0.135, 0.42), 1 / 0.42, 0.45)
        self.assertAlmostEqual(straight, 0.45, places=6)
        self.assertLess(turning_left, 0.45)


class ParameterTests(unittest.TestCase):
    def test_off_by_default_and_checked(self):
        self.assertEqual(recovery.validate_params({})["kturn_after"], 0)
        with self.assertRaises(ValueError):
            recovery.validate_params({"kturn_after": 3})          # no attempt would be left after it
        with self.assertRaises(ValueError):
            recovery.validate_params({"kturn_after": 1.5})
        with self.assertRaises(ValueError):
            recovery.validate_params({"kturn_after": 1, "kturn_steer": 0.7})
        with self.assertRaises(ValueError):
            recovery.validate_params({"kturn_after": 1, "kturn_speed": 0.3})
        with self.assertRaises(ValueError):
            recovery.validate_params({"kturn_after": 1, "kturn_clear_m": 1.5})
        with self.assertRaises(ValueError):
            recovery.validate_params({"kturn_after": 1, "kturn_stroke_m": 0.05})
        self.assertEqual(recovery.validate_params({"kturn_after": 1})["kturn_after"], 1)


class DeadEndTests(unittest.TestCase):
    def test_the_first_try_is_the_plain_back_up_and_the_turn_round_comes_second(self):
        result = run_dead_end()
        reasons = [d["reason"] for d in result["log"]]
        self.assertIn("recovery_backup", reasons)
        self.assertIn("recovery_kturn", reasons)
        self.assertLess(reasons.index("recovery_backup"), reasons.index("recovery_kturn"))

    def test_turns_round_in_the_dead_end_and_drives_out_without_touching_a_wall(self):
        result = run_dead_end()
        self.assertIsNotNone(result["exit_at"], "never turned round; log tail: {}".format(result["log"][-1]))
        self.assertGreater(result["worst"], 0.0, "the real body touched a wall")
        strokes = max(d.get("kturn_stroke", 0) for d in result["log"])
        self.assertLessEqual(strokes, 7)
        self.assertGreaterEqual(strokes, 3)
        self.assertLess(result["exit_at"] * DT, 60.0, "the whole recovery took more than a minute")

    def test_still_turns_round_with_the_longer_body_that_the_ruler_numbers_allow(self):
        result = run_dead_end(length=0.295, tail=0.03)
        self.assertIsNotNone(result["exit_at"], "never turned round; log tail: {}".format(result["log"][-1]))
        self.assertGreater(result["worst"], 0.0)

    def test_it_works_when_the_car_is_off_centre_in_the_dead_end(self):
        for start_y in (0.22, 0.36):
            result = run_dead_end(start_y=start_y)
            self.assertIsNotNone(result["exit_at"], "never turned round from y={}".format(start_y))
            self.assertGreater(result["worst"], 0.0, "touched a wall from y={}".format(start_y))

    def test_strokes_alternate_direction_and_the_wheels_follow_the_measured_reverse_behaviour(self):
        result = run_dead_end()
        moves = [d for d in result["log"] if d["reason"] == "recovery_kturn"]
        self.assertTrue(moves)
        turn = moves[0]["kturn_turn"]
        sign = 1.0 if turn == "left" else -1.0
        for decision in moves:
            self.assertEqual(decision["kturn_turn"], turn)  # one direction for the whole turn round
            steer = 0.4
            if decision["linear"] > 0:   # forward: wheels toward the turn
                self.assertAlmostEqual(decision["angular"], sign * steer)
                self.assertEqual(decision["state"], "kturn_forward")
            else:                        # backing: the wheel angle is kept, so they point the OTHER way
                self.assertAlmostEqual(decision["angular"], -sign * steer)
                self.assertEqual(decision["state"], "reverse")
        gears = []
        for decision in moves:
            gear = 1 if decision["linear"] > 0 else -1
            if not gears or gears[-1] != gear:
                gears.append(gear)
        self.assertEqual(gears[0], -1)  # reverse first: the way ahead is shut
        self.assertTrue(all(a != b for a, b in zip(gears, gears[1:])))

    def test_every_stroke_stands_still_before_changing_direction(self):
        result = run_dead_end()
        previous = None
        for decision in result["log"]:
            gear = 0 if decision["linear"] == 0 else (1 if decision["linear"] > 0 else -1)
            if previous in (1, -1) and gear in (1, -1):
                self.assertEqual(previous, gear, "went straight from one direction to the other")
            if gear != 0 or previous is not None:
                previous = gear
        self.assertIsNotNone(previous)

    def test_decisions_carry_what_is_needed_to_check_the_behaviour_against_the_commands(self):
        result = run_dead_end()
        move = next(d for d in result["log"] if d["reason"] == "recovery_kturn")
        for key in ("kturn_stroke", "kturn_turn", "kturn_gear", "kturn_arc_clear_m", "kturn_travelled_m",
                    "recovery_attempt", "recovery_rear_free_m"):
            self.assertIn(key, move)

    def test_not_started_when_the_way_ahead_is_free(self):
        now = [10.0]
        rig = recovery.BackUpRecovery(Follower(), REAR_M, {"kturn_after": 1}, clock=lambda: now[0])
        car = Car(0.0, ROAD / 2, 0.0)
        world = World(end_x=3.0)
        rig.attempts = 1
        decision = rig._start_kturn(car.scan(world), now[0], "route_blocked")
        self.assertIsNone(decision)
        self.assertEqual(rig.attempts, 1)

    def test_no_room_to_swing_means_the_plain_back_up_instead(self):
        # a road 0.30 m wide: the car (0.26 m with margin) cannot swing the nose round
        result = run_dead_end(width=0.30, seconds=40.0)
        reasons = set(d["reason"] for d in result["log"])
        self.assertNotIn("recovery_kturn", reasons)
        self.assertIn("recovery_backup", reasons)

    def test_a_blocked_way_without_kturn_after_never_turns_round(self):
        result = run_dead_end(kturn_after=0, seconds=60.0)
        reasons = set(d["reason"] for d in result["log"])
        self.assertNotIn("recovery_kturn", reasons)

    def test_gives_up_instead_of_looping_when_the_turn_round_cannot_finish(self):
        result = run_dead_end(params={"kturn_max_strokes": 2}, seconds=80.0)
        reasons = [d["reason"] for d in result["log"]]
        self.assertIn("recovery_kturn_failed", reasons)
        self.assertIn("recovery_exhausted", reasons)

    def test_an_old_scan_during_a_stroke_cancels_it(self):
        now = [10.0]
        world, car = World(end_x=0.465), Car(0.0, ROAD / 2, 0.0)
        rig = recovery.BackUpRecovery(Follower(), REAR_M, {"kturn_after": 1}, clock=lambda: now[0])
        rig.attempts = 1
        first = rig._start_kturn(car.scan(world), now[0], "route_blocked")
        self.assertIsNotNone(first)
        now[0] += DT
        decision = rig.decide(*car.scan(world), scan_age_s=2.0)
        self.assertEqual(decision["linear"], 0.0)
        self.assertEqual(rig._phase, "drive")
        self.assertIsNone(rig._kt)


# ---- remembering where the car got stuck: the banned direction, the heading estimate, the real follower ----

def segments_cross(a, b, c, d):
    def ccw(p, q, r):
        return (r[1] - p[1]) * (q[0] - p[0]) - (q[1] - p[1]) * (r[0] - p[0])
    return ccw(a, c, d) * ccw(b, c, d) < 0 and ccw(a, b, c) * ccw(a, b, d) < 0


class Arena(World):
    """Walls given as segments; the car stops where its body would touch one."""

    def __init__(self, segments):
        self.segments, self.width = segments, 0


class ContactCar(Car):
    contacts = 0

    def move(self, linear, angular, dt=DT, walls=()):
        before = (self.x, self.y, self.heading)
        Car.move(self, linear, angular, dt)
        corners = self.corners()
        for (x1, y1, x2, y2) in walls:
            for i in range(4):
                if segments_cross(corners[i], corners[(i + 1) % 4], (x1, y1), (x2, y2)):
                    self.x, self.y, self.heading = before
                    self.speed = 0.0
                    self.contacts += 1
                    return


def room(width=3.4, height=2.0):
    return [(0, 0, width, 0), (width, 0, width, height), (width, height, 0, height), (0, height, 0, 0)]


def run_arena(segments, start, reached, params, seconds=120.0):
    """The real GapFollower plus the recovery drive a car with contact in the arena until ``reached(car)``.
    Returns (seconds to get there or None, the car, the recovery, the decisions)."""
    follower = gap_follow.GapFollower(gap_follow.load_config(os.path.join(ROOT, "configs", "smartcity_gap.json")),
                                      adaptive_speed=True)
    now = [1000.0]
    rig = recovery.BackUpRecovery(follower, REAR_M, params, clock=lambda: now[0])
    car, world, log = ContactCar(*start), Arena(segments), []
    for step in range(int(seconds / DT)):
        now[0] += DT
        decision = rig.decide(*car.scan(world))
        log.append(decision)
        car.move(decision["linear"], decision["angular"], walls=segments)
        if reached(car):
            return (step + 1) * DT, car, rig, log
    return None, car, rig, log


def dead_end_segments(nose=0.22, gap=0.20, width=ROAD):
    end_x = nose + gap
    return [(-3, 0.0, end_x, 0.0), (-3, width, end_x, width), (end_x, 0, end_x, width), (-3, 0, -3, width)]


def faces_out(car):
    return math.cos(car.heading) < -0.8 and car.x < -1.5


class BannedHeadingTests(unittest.TestCase):
    def follower(self):
        return gap_follow.GapFollower(gap_follow.load_config(os.path.join(ROOT, "configs", "smartcity_gap.json")))

    def free(self, overrides=None):
        free = dict((float(h), 0.5) for h in range(-90, 95, 5))
        free.update(overrides or {})
        return free

    def test_without_a_ban_nothing_changes(self):
        follower = self.follower()
        state, reason, heading = follower._choose(self.free({30.0: 2.0, -30.0: 2.0}))
        self.assertEqual((reason, heading), ("gap_left", 30.0))

    def test_a_banned_heading_is_not_chosen_even_when_the_lidar_says_it_is_clear(self):
        follower = self.follower()
        follower.banned_headings = [(30.0, 10.0)]
        state, reason, heading = follower._choose(self.free({30.0: 2.0, -30.0: 2.0}))
        self.assertEqual((reason, heading), ("gap_right", -30.0))

    def test_a_banned_straight_ahead_is_not_driven_even_when_it_is_clear(self):
        follower = self.follower()
        follower.banned_headings = [(0.0, 25.0)]
        free = dict((float(h), 2.0) for h in range(-90, 95, 5))
        state, reason, heading = follower._choose(free)
        self.assertNotEqual(reason, "clear")
        self.assertGreater(abs(heading), 25.0)

    def test_nowhere_to_go_but_the_banned_way_is_a_stop_not_a_slow_crawl_into_it(self):
        follower = self.follower()
        follower.banned_headings = [(0.0, 25.0)]
        state, reason, heading = follower._choose(self.free())  # everything 0.5 m: no better heading anywhere
        self.assertEqual((state, reason), ("stop", "blocked_direction"))
        follower.banned_headings = [(0.0, 120.0)]               # every heading banned
        self.assertEqual(follower._choose(self.free())[1], "blocked_direction")

    def test_the_stop_reason_is_one_the_recovery_acts_on(self):
        self.assertIn("blocked_direction", recovery.RECOVERABLE)


class HeadingEstimateTests(unittest.TestCase):
    def test_the_estimate_follows_the_simulated_car_through_a_turn_round(self):
        result = run_dead_end(params={"ban_s": 12})
        self.assertIsNotNone(result["exit_at"])
        car, rig = result["car"], result["rig"]
        error = math.atan2(math.sin(rig._yaw - car.heading), math.cos(rig._yaw - car.heading))
        self.assertLess(abs(error), math.radians(25), "estimate {:.0f} deg, truth {:.0f} deg".format(
            math.degrees(rig._yaw), math.degrees(car.heading)))

    def test_the_ban_is_remembered_in_the_world_and_seen_from_the_cars_present_heading(self):
        now = [10.0]
        rig = recovery.BackUpRecovery(Follower(), REAR_M, {"ban_s": 12}, clock=lambda: now[0])
        rig._yaw = math.radians(10.0)
        rig._ban_here(now[0])             # stuck facing 10 degrees
        rig._yaw = math.radians(100.0)    # later the car has turned 90 degrees left
        (centre, half), = rig._banned_now(now[0])
        self.assertAlmostEqual(centre, -90.0, places=6)   # the banned way is now 90 degrees to its right
        self.assertEqual(half, 25.0)

    def test_a_ban_runs_out(self):
        now = [10.0]
        rig = recovery.BackUpRecovery(Follower(), REAR_M, {"ban_s": 12}, clock=lambda: now[0])
        rig._ban_here(now[0])
        self.assertEqual(len(rig._banned_now(now[0] + 11.0)), 1)
        self.assertEqual(rig._banned_now(now[0] + 13.0), [])

    def test_off_by_default_nothing_is_banned_and_no_heading_is_logged(self):
        now = [10.0]
        rig = recovery.BackUpRecovery(Follower(), REAR_M, clock=lambda: now[0])
        rig._ban_here(now[0])
        self.assertEqual(rig._bans, [])


class FollowerInTheArenaTests(unittest.TestCase):
    """The real GapFollower, with contact. Simulation only: this is how the three ways compare, not a car."""

    def test_a_dead_end_with_only_backing_up_gives_up_after_the_allowed_tries_instead_of_looping(self):
        took, car, rig, log = run_arena(dead_end_segments(), (0.0, ROAD / 2, 0.0), faces_out, {}, seconds=100.0)
        self.assertIsNone(took)
        self.assertIn("recovery_exhausted", [d["reason"] for d in log])
        self.assertLessEqual(rig.total_backups, 3)  # it used to back out forever: the count was reset by creeping back

    def test_a_dead_end_is_left_with_the_turn_round_and_the_ban(self):
        took, car, rig, log = run_arena(dead_end_segments(), (0.0, ROAD / 2, 0.0), faces_out,
                                        {"kturn_after": 1, "max_attempts": 4, "ban_s": 12}, seconds=100.0)
        self.assertIsNotNone(took, "did not get out: {}".format(log[-1]))
        self.assertLess(took, 70.0)
        self.assertEqual(car.contacts, 0)

    def test_a_narrow_gap_beside_a_block_with_a_wide_one_on_the_other_side_is_passed(self):
        segments = room() + [(1.2, 0.27, 1.2, 1.1), (1.2, 0.27, 1.4, 0.27), (1.4, 0.27, 1.4, 1.1), (1.2, 1.1, 1.4, 1.1)]
        for start_y in (0.30, 0.40, 0.55):
            for params in ({"kturn_after": 1, "max_attempts": 4, "ban_s": 12}, {"ban_s": 12}):
                took, car, rig, log = run_arena(segments, (0.4, start_y, 0.0), lambda c: c.x >= 2.4, params, seconds=100.0)
                self.assertIsNotNone(took, "did not pass from y={} with {}".format(start_y, params))
                self.assertEqual(car.contacts, 0)

    def test_the_ban_makes_the_follower_stop_rather_than_creep_back_into_the_failed_direction(self):
        took, car, rig, log = run_arena(dead_end_segments(), (0.0, ROAD / 2, 0.0), faces_out, {"ban_s": 12}, seconds=40.0)
        self.assertIn("blocked_direction", [d["reason"] for d in log])


def door_room(door_w, wall_x=1.0, length=2.2, height=1.0, door_y=0.5):
    """A closed room whose right wall has a door of ``door_w`` into a short corridor."""
    lo, hi = door_y - door_w / 2, door_y + door_w / 2
    return [(wall_x - length, 0, wall_x, 0), (wall_x - length, height, wall_x, height), (wall_x - length, 0, wall_x - length, height),
            (wall_x, 0, wall_x, lo), (wall_x, hi, wall_x, height),
            (wall_x, lo, wall_x + 1.6, lo), (wall_x, hi, wall_x + 1.6, hi), (wall_x + 1.6, lo, wall_x + 1.6, hi)]


class BanAfterTests(unittest.TestCase):
    def test_ban_after_must_leave_a_try_to_ban_on(self):
        with self.assertRaises(ValueError):
            recovery.validate_params({"ban_s": 12, "ban_after": 4, "max_attempts": 4})

    def test_a_narrow_door_faced_too_close_is_taken_after_backing_up_to_look(self):
        """Banning the direction at the first stuck bans the door itself: the car backs out, sees it and may not go in."""
        for door in (0.36, 0.45):
            for start in ((0.75, 0.42, 0.0), (0.75, 0.55, 0.0), (0.70, 0.30, 0.2), (0.78, 0.62, -0.15)):
                took, car, rig, log = run_arena(door_room(door), start, lambda c: c.x >= 1.9,
                                                {"back_distance_m": 0.6, "kturn_after": 1, "max_attempts": 4,
                                                 "ban_s": 12, "ban_after": 1}, seconds=80.0)
                self.assertIsNotNone(took, "door {} from {}".format(door, start))
                self.assertLess(took, 40.0)
                self.assertEqual(car.contacts, 0)


if __name__ == "__main__":
    unittest.main()

    def test_banning_at_the_first_stuck_is_what_traps_the_car_at_the_door(self):
        took, car, rig, log = run_arena(door_room(0.36), (0.75, 0.42, 0.0), lambda c: c.x >= 1.9,
                                        {"back_distance_m": 0.6, "kturn_after": 1, "max_attempts": 4, "ban_s": 12},
                                        seconds=80.0)
        self.assertTrue(took is None or took > 40.0, "took {}".format(took))

