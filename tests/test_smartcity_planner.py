"""Tests for runtime/smartcity_planner.py. Simulated scenes and a kinematic car, no car."""
import base64
import math
import os
import unittest

from runtime import gap_follow, lidar_centering, road_graph, smartcity_planner
from runtime.smartcity_saved_map import SavedGrid
from tests.test_smartcity_road_graph import RES, make_city, street_x, street_y
from tools.eval_centering import DT, RANGE_MAX, RANGE_MIN, World

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "configs", "smartcity_gap.json")
PARAMS = smartcity_planner.DEFAULTS


class CornerSpeedTests(unittest.TestCase):
    def test_nothing_near_means_cruise(self):
        self.assertEqual(smartcity_planner.corner_speed_cap([], 0.0, 0.3, 0.12, PARAMS)[0], 0.3)
        far = [{"distance_m": 9.0, "angle_deg": 90.0}]
        self.assertEqual(smartcity_planner.corner_speed_cap(far, 0.0, 0.3, 0.12, PARAMS)[0], 0.3)

    def test_sharp_corner_is_taken_at_slow_speed_and_slowing_starts_early(self):
        corner = [{"distance_m": 2.0, "angle_deg": 90.0}]
        at_corner = smartcity_planner.corner_speed_cap(corner, 1.9, 0.3, 0.12, PARAMS)[0]
        self.assertAlmostEqual(at_corner, 0.12, places=2)
        before = [smartcity_planner.corner_speed_cap(corner, s, 0.3, 0.12, PARAMS)[0] for s in (0.0, 0.8, 1.4, 1.9)]
        self.assertEqual(before, sorted(before, reverse=True))
        self.assertLessEqual(before[1], 0.3)
        self.assertGreater(before[0], before[-1])

    def test_gentle_corner_slows_less_than_a_sharp_one(self):
        gentle = smartcity_planner.corner_speed_cap([{"distance_m": 1.0, "angle_deg": 25.0}], 0.9, 0.3, 0.12, PARAMS)[0]
        sharp = smartcity_planner.corner_speed_cap([{"distance_m": 1.0, "angle_deg": 90.0}], 0.9, 0.3, 0.12, PARAMS)[0]
        self.assertGreater(gentle, sharp)

    def test_cap_never_goes_below_slow_speed_or_above_cruise(self):
        corner = [{"distance_m": 0.1, "angle_deg": 120.0}]
        cap, ahead, angle = smartcity_planner.corner_speed_cap(corner, 0.0, 0.15, 0.12, PARAMS)
        self.assertGreaterEqual(cap, 0.12)
        self.assertLessEqual(cap, 0.15)
        self.assertEqual((round(ahead, 2), angle), (0.1, 120.0))

    def test_bad_parameters_are_refused(self):
        with self.assertRaises(ValueError):
            smartcity_planner.validate_params({"decel": 0.2})
        with self.assertRaises(ValueError):
            smartcity_planner.validate_params({"decel_mps2": 0})


class RefresherTests(unittest.TestCase):
    def setUp(self):
        cells, self.width, self.height = make_city(columns=2, rows=1)
        self.cells = cells
        self.grid = ["a", cells, self.width, self.height, RES, (0.0, 0.0, 0.0)]

    def test_builds_once_per_map_and_again_when_the_map_changes(self):
        refresher = smartcity_planner.GraphRefresher(lambda: tuple(self.grid))
        self.assertIsNone(refresher.graph)
        self.assertTrue(refresher.refresh())
        self.assertGreater(len(refresher.graph.edges), 0)
        self.assertIsNotNone(refresher.build_s)
        first = refresher.graph
        self.assertFalse(refresher.refresh())
        self.assertIs(refresher.graph, first)
        self.grid[0] = "b"
        self.assertTrue(refresher.refresh())
        self.assertIsNot(refresher.graph, first)

    def test_no_map_yet_and_bad_maps_keep_the_old_graph(self):
        source = [None]
        refresher = smartcity_planner.GraphRefresher(lambda: source[0])
        self.assertFalse(refresher.refresh())
        source[0] = tuple(self.grid)
        refresher.refresh()
        good = refresher.graph
        source[0] = ("c", [0] * 4, self.width, self.height, RES, (0.0, 0.0, 0.0))  # too few cells
        self.assertFalse(refresher.refresh())
        self.assertIs(refresher.graph, good)
        self.assertIn("IndexError", refresher.error)

    def test_background_thread_delivers_the_first_graph(self):
        refresher = smartcity_planner.GraphRefresher(lambda: tuple(self.grid), interval_s=0.05).start()
        try:
            self.assertTrue(refresher.wait_first(5.0))
            self.assertIsNotNone(refresher.graph)
        finally:
            refresher.stop()


class Car(object):
    """A kinematic car on a drawn map. The turn model is an assumption, as in tools/eval_centering.py."""

    def __init__(self, world, pose, min_radius=0.4):
        self.world, self.pose, self.min_radius = world, list(pose), min_radius
        self.touched, self.stopped_steps, self.trail = False, 0, []

    def get_pose(self):
        return tuple(self.pose)

    def run(self, follower, seconds, lidar_yaw_deg):
        decisions = []
        for _ in range(int(seconds / DT)):
            x, y, yaw = self.pose
            if self.world.touching(x, y, 0.1):
                self.touched = True
                break
            angle_min, increment, ranges = self.world.scan(x, y, yaw, lidar_yaw_deg)
            decision = follower.decide(angle_min, increment, ranges, RANGE_MIN, RANGE_MAX)
            decisions.append(decision)
            speed, steer = decision["linear"], decision["angular"]
            rate = max(-speed / self.min_radius, min(speed / self.min_radius, steer))
            yaw += rate * DT
            self.pose = [x + speed * math.cos(yaw) * DT, y + speed * math.sin(yaw) * DT, yaw]
            self.trail.append((self.pose[0], self.pose[1]))
        return decisions


class DriveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cells, width, height = make_city()
        cls.graph = road_graph.build_graph(cells, width, height, RES)
        document = {"width": width, "height": height, "resolution": RES, "origin": [0.0, 0.0, 0.0],
                    "cells": base64.b64encode(bytes(bytearray(255 if v else 0 for v in cells))).decode("ascii")}
        cls.world = World(SavedGrid(document))
        cls.config = gap_follow.load_config(CONFIG)

    def world_with_box(self, x0, x1, y0, y1):
        """The street map with a box that the road graph does not know about (placed after the map was drawn)."""
        cells, width, height = make_city()
        for r in range(int(y0 / RES), int(y1 / RES)):
            for c in range(int(x0 / RES), int(x1 / RES)):
                cells[r * width + c] = 100
        document = {"width": width, "height": height, "resolution": RES, "origin": [0.0, 0.0, 0.0],
                    "cells": base64.b64encode(bytes(bytearray(255 if v else 0 for v in cells))).decode("ascii")}
        return World(SavedGrid(document))

    def test_a_box_on_the_route_is_passed_and_the_turns_are_still_taken(self):
        # A box covering half of the 0.8 m street, 0.4 m in front of where the car joins the route.
        for box in ((1.35, 1.6, 0.1, 0.5), (1.35, 1.6, 0.45, 0.85)):
            car = Car(self.world_with_box(*box), (street_x(0) + 0.25, street_y(0), 0.0))
            follower = self.follower(car, ["left", "right"])
            car.run(follower, 40.0, self.config["lidar_yaw_deg"])
            self.assertFalse(car.touched, box)
            x, y, _ = car.pose
            self.assertAlmostEqual(y, street_y(1), delta=0.25, msg=box)  # on the middle street after the left turn
            self.assertGreater(x, street_x(1) + 0.3, box)

    def follower(self, car, turns, default="straight", graph="graph"):
        base = lidar_centering.CenteringFollower(gap_follow.GapFollower(self.config))
        return smartcity_planner.PlannedRouteFollower(
            base, lambda: self.graph if graph == "graph" else None, car.get_pose, turns, default)

    def test_follows_the_instructed_turns_through_the_streets(self):
        car = Car(self.world, (street_x(0) + 0.9, street_y(0), 0.0))  # bottom street heading east
        follower = self.follower(car, ["left", "right"])
        decisions = car.run(follower, 30.0, self.config["lidar_yaw_deg"])
        self.assertFalse(car.touched)
        modes = set(d["route_mode"] for d in decisions)
        self.assertIn("planned", modes)
        x, y, _ = car.pose
        # left at the first T onto column 1's street, right at the middle street: now on the middle street heading east
        self.assertAlmostEqual(y, street_y(1), delta=0.25)
        self.assertGreater(x, street_x(1) + 0.3)
        self.assertEqual(follower.turns, [])

    def test_the_other_instruction_goes_the_other_way(self):
        car = Car(self.world, (street_x(0) + 0.9, street_y(0), 0.0))
        follower = self.follower(car, ["left", "left"])
        car.run(follower, 30.0, self.config["lidar_yaw_deg"])
        self.assertFalse(car.touched)
        x, y, _ = car.pose
        self.assertLess(x, street_x(1) + 0.2)  # turned left twice: heading west on the middle street, not east

    def test_corners_slow_the_car(self):
        car = Car(self.world, (street_x(0) + 0.9, street_y(0), 0.0))
        follower = self.follower(car, ["left"])
        decisions = car.run(follower, 40.0, self.config["lidar_yaw_deg"])
        planned = [d for d in decisions if d["route_mode"] == "planned"]
        self.assertTrue(planned)
        self.assertTrue(any(d.get("plan_corner_m") is not None for d in planned))
        speeds = [d["linear"] for d in planned]
        self.assertLessEqual(max(speeds), self.config["cruise_speed"] + 1e-9)

    def test_without_a_graph_the_base_follower_drives(self):
        car = Car(self.world, (street_x(0) + 0.9, street_y(0), 0.0))
        follower = self.follower(car, [], graph="none")
        decisions = car.run(follower, 10.0, self.config["lidar_yaw_deg"])
        self.assertTrue(decisions)
        self.assertEqual(set(d["route_mode"] for d in decisions), set(["base_no_graph"]))
        self.assertFalse(car.touched)

    def test_pose_off_the_map_falls_back(self):
        car = Car(self.world, (street_x(0) + 0.9, street_y(0), 0.0))
        follower = self.follower(car, [])
        follower.get_pose = lambda: (30.0, 30.0, 0.0)
        angle_min, increment, ranges = self.world.scan(*car.pose, lidar_yaw_deg=self.config["lidar_yaw_deg"])
        decision = follower.decide(angle_min, increment, ranges, RANGE_MIN, RANGE_MAX)
        self.assertEqual(decision["route_mode"], "base_off_graph")

    def test_turns_can_be_pushed_later(self):
        car = Car(self.world, (street_x(0) + 0.9, street_y(0), 0.0))
        follower = self.follower(car, [])
        follower.push_turn("left")
        self.assertEqual(follower.turns, ["left"])
        with self.assertRaises(ValueError):
            follower.push_turn("u-turn")


if __name__ == "__main__":
    unittest.main()
