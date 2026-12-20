import unittest

from src.camera_drive import GroundPlanner, stopping_speed


class GroundPlannerTests(unittest.TestCase):
    def setUp(self):
        ground = [[-.4, .1], [.4, .1], [.4, 1.2], [-.4, 1.2], [0, .3], [0, 1.0]]
        self.config = {
            "camera_pose_id": "mount-1",
            "ground_points_m": ground,
            "image_points": [[(x + 1) / 2, 1 - y / 2] for x, y in ground],
            "max_calibration_error_m": .005,
            "vehicle": {"wheelbase_m": .25, "front_overhang_m": .07, "rear_overhang_m": .06,
                        "half_width_m": .09, "edge_margin_m": .025, "lookahead_m": .4,
                        "max_speed_mps": .7, "braking_mps2": 1, "lateral_mps2": .7,
                        "delay_s": .2, "max_steering_rad": .5, "max_blind_m": .12},
        }
        self.plan = GroundPlanner(self.config).plan
        self.rules = {"camera_pose_id": "mount-1", "ego_lane": True}

    def lane(self, left=-.24, right=.24, length=1.4, shift=0):
        def side(x):
            return {"points": [[(x + y * shift + 1) / 2, 1 - y / 2]
                               for y in (.06, .3, .6, length)]}
        return {"status": "pair", "left": side(left), "right": side(right)}

    def test_cruise_and_speed_limit(self):
        self.assertAlmostEqual(self.plan(self.lane(), self.rules)["target_speed_mps"], .7)
        self.rules["speed_limit_mps"] = .22
        self.assertAlmostEqual(self.plan(self.lane(), self.rules)["target_speed_mps"], .22)

    def test_corners_or_short_coverage_reduce_speed(self):
        self.assertLess(self.plan(self.lane(length=.52), self.rules)["target_speed_mps"], .7)
        self.assertEqual(self.plan(self.lane(left=-.10, right=.13), self.rules)["reason"], "edge_clearance")

    def test_red_light_requires_real_distance_and_slows_before_line(self):
        self.rules.update(traffic_light="red")
        self.assertEqual(self.plan(self.lane(), self.rules)["reason"], "stop_line_unverified")
        self.rules["distance_to_stop_m"] = .2
        self.assertAlmostEqual(self.plan(self.lane(), self.rules)["target_speed_mps"],
                               stopping_speed(.175, 1, .2))
        self.rules["distance_to_stop_m"] = .02
        self.assertEqual(self.plan(self.lane(), self.rules)["reason"], "hold_stop")

    def test_required_signal_stays_closed_when_missing(self):
        self.rules.update(light_required=True, distance_to_stop_m=.02)
        self.assertEqual(self.plan(self.lane(), self.rules)["target_speed_mps"], 0)
        self.rules["traffic_light"] = "green"
        self.assertGreater(self.plan(self.lane(), self.rules)["target_speed_mps"], 0)

    def test_turn_only_when_corresponding_corridor_is_confirmed(self):
        self.rules.update(required_direction="right", corridor_direction="straight")
        self.assertEqual(self.plan(self.lane(), self.rules)["reason"], "awaiting_required_corridor")
        self.rules["corridor_direction"] = "right"
        self.assertGreater(self.plan(self.lane(shift=.1), self.rules)["steering_rad"], 0)

    def test_stop_for_wrong_pose_or_no_entry(self):
        self.assertEqual(self.plan(self.lane(), dict(self.rules, camera_pose_id="wrong"))["target_speed_mps"], 0)
        self.assertEqual(self.plan(self.lane(), dict(self.rules, no_entry=True))["reason"], "no_entry")

    def test_rejects_moved_calibration_checkpoint(self):
        self.config["image_points"][-1][0] += .2
        with self.assertRaisesRegex(ValueError, "configured point error"):
            GroundPlanner(self.config)
