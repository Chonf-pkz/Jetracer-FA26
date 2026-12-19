"""Tests for runtime/recovery.py. Simulated scenes only, no car."""
import math
import os
import unittest

from runtime import gap_follow, recovery

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = gap_follow.load_config(os.path.join(ROOT, "configs", "smartcity_gap.json"))
BEAMS = 360
INCREMENT = 2 * math.pi / BEAMS
REAR_M = 0.20  # LiDAR centre to the car's rear end, for these tests


def scan(behind=None, behind_x=None, width_beams=3):
    """A scan with nothing in range except, optionally, a wall behind the car.

    ``behind`` is the clear distance behind the REAR END; ``behind_x`` places the wall at a car-frame x instead.
    The LiDAR is mounted turned 180 degrees (lidar_yaw_deg), so straight behind the car is laser angle 0."""
    ranges = [float("inf")] * BEAMS
    wall = None
    if behind is not None:
        wall = REAR_M + behind
    if behind_x is not None:
        wall = behind_x
    if wall is not None:
        centre = int(round((0.0 + math.pi) / INCREMENT))
        for i in range(centre - width_beams, centre + width_beams + 1):
            ranges[i] = wall
    return (-math.pi, INCREMENT, ranges, 0.15, 12.0)


class StuckBase(object):
    """Stands in for the follower: stopped with a given reason, or driving forward."""

    def __init__(self, reason="route_blocked"):
        self.config = dict(CONFIG)
        self.reason, self.calls, self.resets = reason, 0, 0

    def decide(self, *args, **kwargs):
        self.calls += 1
        if self.reason is None:
            return {"state": "forward", "reason": "clear", "linear": 0.15, "angular": 0.0, "heading_deg": 0.0}
        return {"state": "stop", "reason": self.reason, "linear": 0.0, "angular": 0.0, "heading_deg": 0.0}

    def lost_scan(self):
        return {"state": "stop", "reason": "no_scan", "linear": 0.0, "angular": 0.0}

    def reset(self):
        self.resets += 1


class Rig(object):
    def __init__(self, reason="route_blocked", params=None, rear=REAR_M):
        self.now = [100.0]
        self.base = StuckBase(reason)
        self.recovery = recovery.BackUpRecovery(self.base, rear, params, clock=lambda: self.now[0])

    def step(self, args, dt=0.125, age=0.0):
        self.now[0] += dt
        return self.recovery.decide(*args, scan_age_s=age)

    def run(self, args, seconds, dt=0.125):
        out = []
        for _ in range(int(round(seconds / dt))):
            out.append(self.step(args, dt))
        return out


class RecoveryTests(unittest.TestCase):
    def test_waits_before_backing_out(self):
        rig = Rig()
        wait = rig.recovery.params["stuck_s"]
        early = rig.run(scan(behind=1.5), wait - 0.25)
        self.assertTrue(all(d["linear"] == 0.0 and d["reason"] == "route_blocked" for d in early))
        later = rig.run(scan(behind=1.5), 0.5)
        self.assertTrue(any(d["state"] == "reverse" and d["linear"] < 0 for d in later))

    def test_backs_a_limited_distance_then_stands_still_then_decides_again(self):
        rig = Rig()
        decisions = rig.run(scan(behind=1.5), 12.0)
        first = next(i for i, d in enumerate(decisions) if d["state"] == "reverse")
        reverse = []
        for d in decisions[first:]:
            if d["state"] != "reverse":
                break
            reverse.append(d)
        params = rig.recovery.params
        self.assertTrue(all(d["linear"] == -params["back_speed"] and d["angular"] == 0.0 for d in reverse))
        moved = len(reverse) * 0.125 * params["back_speed"]
        self.assertLessEqual(moved, params["back_distance_m"] + 0.125 * params["back_speed"] + 1e-9)
        self.assertGreater(moved, params["back_distance_m"] - 0.125 * params["back_speed"] - 1e-9)
        reasons = [d["reason"] for d in decisions]
        self.assertIn("recovery_done", reasons)
        self.assertIn("recovery_settle", reasons)
        self.assertGreaterEqual(rig.base.resets, 1)
        done = reasons.index("recovery_done")
        self.assertTrue(all(d["linear"] == 0.0 for d in decisions[done:done + 3]))

    def test_the_rear_gap_is_in_every_decision_so_it_can_be_checked_on_an_empty_floor(self):
        rig = Rig(None)
        decision = rig.step(scan())
        self.assertEqual(decision["recovery_rear_free_m"], rig.recovery.params["look_back_m"])
        self.assertAlmostEqual(rig.step(scan(behind=0.4))["recovery_rear_free_m"], 0.4, delta=0.01)

    def test_no_room_behind_means_no_reverse(self):
        for gap in (0.0, 0.05, 0.2):  # clear distance behind the rear end; needs margin 0.10 + 0.15
            rig = Rig()
            decisions = rig.run(scan(behind=gap), 4.0)
            self.assertFalse(any(d["linear"] < 0 for d in decisions), gap)
            self.assertIn("recovery_no_room", [d["reason"] for d in decisions], gap)
            self.assertEqual(rig.recovery.total_backups, 0)

    def test_distance_is_limited_by_the_room(self):
        rig = Rig()
        decisions = rig.run(scan(behind=0.35), 8.0)
        reverse = [d for d in decisions if d["state"] == "reverse"]
        self.assertTrue(reverse)
        self.assertLessEqual(max(d["recovery_target_m"] for d in reverse), 0.35 - 0.10 + 1e-9)

    def test_something_close_behind_the_rear_end_is_seen_even_if_it_is_inside_the_assumed_outline(self):
        # Rear end 0.03 m behind the LiDAR while car_front_m is 0.15: scan_points() would drop a wall 0.15 m behind
        # the LiDAR as "the car", but it is only 0.12 m behind the rear end, too close to back up.
        rig = Rig(rear=0.03)
        decisions = rig.run(scan(behind_x=0.15), 4.0)
        self.assertFalse(any(d["linear"] < 0 for d in decisions))
        self.assertIn("recovery_no_room", [d["reason"] for d in decisions])

    def test_an_obstacle_appearing_behind_aborts_the_move(self):
        rig = Rig()
        rig.run(scan(behind=1.5), 1.6)
        self.assertEqual(rig.recovery._phase, "back")
        decision = rig.step(scan(behind=0.04))
        self.assertEqual(decision["reason"], "recovery_rear_blocked")
        self.assertEqual(decision["linear"], 0.0)

    def test_gives_up_after_the_allowed_tries(self):
        rig = Rig(params={"settle_s": 0.2})
        decisions = rig.run(scan(behind=1.5), 60.0)
        self.assertEqual(rig.recovery.total_backups, 3)
        self.assertIn("recovery_exhausted", [d["reason"] for d in decisions])
        self.assertEqual(decisions[-1]["linear"], 0.0)

    def test_driving_forward_for_a_while_resets_the_count(self):
        rig = Rig(params={"settle_s": 0.2})
        rig.run(scan(behind=1.5), 4.0)
        self.assertGreaterEqual(rig.recovery.attempts, 1)
        rig.base.reason = None
        rig.run(scan(behind=1.5), 6.0)  # 0.15 m/s x 0.87 x 6 s = 0.78 m, past the 0.55 m that is real progress
        self.assertEqual(rig.recovery.attempts, 0)

    def test_creeping_back_to_where_it_backed_from_is_not_progress(self):
        # 19/12 simulation: back 0.35 m, then creep 5 to 6 s forward into the same wall reset the count every time,
        # so the car backed straight forever and never reached the turn round nor "exhausted"
        rig = Rig(params={"settle_s": 0.2})
        rig.run(scan(behind=1.5), 4.0)
        self.assertGreaterEqual(rig.recovery.attempts, 1)
        rig.base.reason = None
        rig.run(scan(behind=1.5), 3.5)  # 3.5 s of forward driving is longer than progress_s but only 0.46 m
        self.assertGreaterEqual(rig.recovery.attempts, 1)

    def test_sensor_faults_and_finished_routes_never_trigger_a_reverse(self):
        for reason in ("scan_too_old", "too_few_valid_returns", "no_scan", "route_complete", "route_pose_unavailable"):
            rig = Rig(reason)
            decisions = rig.run(scan(behind=1.5), 5.0)
            self.assertFalse(any(d["linear"] < 0 for d in decisions), reason)

    def test_old_scan_during_the_move_stops_it(self):
        rig = Rig()
        rig.run(scan(behind=1.5), 1.6)
        self.assertEqual(rig.recovery._phase, "back")
        decision = rig.step(scan(behind=1.5), age=2.0)
        self.assertEqual(decision["linear"], 0.0)
        self.assertEqual(rig.recovery._phase, "drive")

    def test_lost_scan_cancels_a_move(self):
        rig = Rig()
        rig.run(scan(behind=1.5), 1.6)
        self.assertEqual(rig.recovery.lost_scan()["state"], "stop")
        self.assertEqual(rig.recovery._phase, "drive")

    def test_a_moving_car_is_left_alone(self):
        rig = Rig(None)
        decisions = rig.run(scan(behind=1.5), 5.0)
        self.assertTrue(all(d["linear"] == 0.15 for d in decisions))
        self.assertEqual(rig.recovery.total_backups, 0)

    def test_planned_follower_state_is_reset_after_a_move(self):
        class Planned(StuckBase):
            follower, plan, _force_replan, _hold = "x", "y", False, 5

            reset = None

        base = Planned()
        now = [0.0]
        rec = recovery.BackUpRecovery(base, REAR_M, {"settle_s": 0.2}, clock=lambda: now[0])
        for _ in range(100):
            now[0] += 0.125
            rec.decide(*scan(behind=1.5))
        self.assertEqual((base.follower, base.plan, base._force_replan, base._hold), (None, None, True, 0))

    def test_the_rear_end_must_be_given_and_parameters_are_checked(self):
        base = StuckBase()
        for rear in (None, 0.0, 1.0, True):
            with self.assertRaises(ValueError):
                recovery.BackUpRecovery(base, rear)
        for bad in ({"back_speed": 0.5}, {"back_steer": 0.9}, {"stuck_s": 0}, {"nope": 1},
                    {"min_back_m": 0.5, "back_distance_m": 0.3}):
            with self.assertRaises(ValueError):
                recovery.BackUpRecovery(base, REAR_M, bad)


class CrawlTests(unittest.TestCase):
    """17/12: the car turned left and then sat at 0.0075 m/s beside an obstacle; it never reached 'stop'."""

    class Crawler(StuckBase):
        def decide(self, *args, **kwargs):
            self.calls += 1
            return {"state": "avoid_left", "reason": "gap_left", "linear": self.speed, "angular": 0.3, "heading_deg": 20.0}

        speed = 0.0075

    def rig(self):
        now = [100.0]
        base = self.Crawler()
        return now, base, recovery.BackUpRecovery(base, REAR_M, {"settle_s": 0.2}, clock=lambda: now[0])

    def drive_for(self, now, rec, seconds):
        out = []
        for _ in range(int(round(seconds / 0.125))):
            now[0] += 0.125
            out.append(rec.decide(*scan(behind=1.5)))
        return out

    def test_a_crawl_is_treated_as_stuck_and_backed_out_of(self):
        now, base, rec = self.rig()
        decisions = self.drive_for(now, rec, 3.0)
        reverse = [d for d in decisions if d["state"] == "reverse"]
        self.assertTrue(reverse)
        self.assertEqual(reverse[0]["recovery_after"], "crawl")

    def test_normal_slow_driving_is_left_alone(self):
        now, base, rec = self.rig()
        base.speed = 0.06
        decisions = self.drive_for(now, rec, 6.0)
        self.assertFalse(any(d["linear"] < 0 for d in decisions))
        self.assertEqual(rec.total_backups, 0)

    def test_a_crawl_that_never_ends_gives_up_after_the_allowed_tries(self):
        now, base, rec = self.rig()
        decisions = self.drive_for(now, rec, 60.0)
        self.assertEqual(rec.total_backups, 3)
        self.assertIn("recovery_exhausted", [d["reason"] for d in decisions])


class StuckAtAWallTests(unittest.TestCase):
    """The car faces the end wall 0.45 m away and the planned route turns north: without a way back it stays."""

    @classmethod
    def setUpClass(cls):
        from tests.test_smartcity_planner import DriveTests
        DriveTests.setUpClass()
        cls.drive = DriveTests

    def run_car(self, with_recovery):
        from runtime import lidar_centering, road_graph, smartcity_planner
        from tests.test_smartcity_planner import Car, DT, RANGE_MAX, RANGE_MIN
        from tests.test_smartcity_road_graph import street_y
        world, graph, config = self.drive.world, self.drive.graph, self.drive.config
        car = Car(world, (0.65, street_y(0), math.pi))
        clock = [0.0]
        follower = smartcity_planner.PlannedRouteFollower(
            lidar_centering.CenteringFollower(gap_follow.GapFollower(config)), lambda: graph, car.get_pose,
            ["right"], "straight")
        if with_recovery:
            follower = recovery.BackUpRecovery(follower, REAR_M, clock=lambda: clock[0])
        reasons = set()
        for _ in range(int(60 / DT)):
            clock[0] += DT
            x, y, yaw = car.pose
            if world.touching(x, y, 0.1):
                car.touched = True
                break
            angle_min, increment, ranges = world.scan(x, y, yaw, config["lidar_yaw_deg"])
            decision = follower.decide(angle_min, increment, ranges, RANGE_MIN, RANGE_MAX)
            reasons.add(decision["reason"])
            speed = decision["linear"]
            yaw += max(-abs(speed) / 0.4, min(abs(speed) / 0.4, decision["angular"])) * DT
            car.pose = [x + speed * math.cos(yaw) * DT, y + speed * math.sin(yaw) * DT, yaw]
        return car, follower, reasons

    def test_without_recovery_the_car_stays_stuck(self):
        car, _, reasons = self.run_car(False)
        self.assertFalse(car.touched)
        self.assertLess(car.pose[0], 1.0)
        self.assertIn("obstacle_too_close", reasons)

    def test_with_recovery_it_backs_out_once_and_gets_away(self):
        car, follower, reasons = self.run_car(True)
        self.assertFalse(car.touched)
        self.assertEqual(follower.total_backups, 1)
        self.assertIn("recovery_backup", reasons)
        self.assertGreater(car.pose[0], 2.0)  # on its way north and east along the streets, not at the end wall


class WithAWaypointRouteTests(unittest.TestCase):
    def test_backing_up_is_not_taken_for_a_pose_jump_by_the_route_follower(self):
        from runtime.smartcity_route import RouteFollower
        from tests.test_smartcity_avoidance import ANGLE_MIN, INCREMENT, scan as boxes_scan

        pose = [1.0, 0.0, 0.0]
        route = RouteFollower(gap_follow.GapFollower(CONFIG), [(0, 0), (4, 0)], lambda: tuple(pose),
                              direction_only=True)
        now = [0.0]
        rec = recovery.BackUpRecovery(route, REAR_M, {"settle_s": 0.2}, clock=lambda: now[0])
        wall = boxes_scan([(0.55, -1.5, 1.5)])  # across the front, nothing behind
        reasons = []
        for _ in range(120):
            now[0] += 0.125
            decision = rec.decide(ANGLE_MIN, INCREMENT, wall, 0.15, 12.0)
            reasons.append(decision["reason"])
            if decision["state"] == "reverse":
                pose[0] += decision["linear"] * 0.125  # the car really moves back
        self.assertIn("recovery_done", reasons)
        self.assertLess(pose[0], 1.0 - 0.15)  # it moved back by more than the 0.15 m pose-jump limit
        self.assertNotIn("route_pose_jump", reasons)
        self.assertIsNone(route.failed)


if __name__ == "__main__":
    unittest.main()
