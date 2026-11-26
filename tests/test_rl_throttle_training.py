"""Small synthetic checks; these are not vehicle or PilotNet validation."""
import json
import contextlib
import io
import tempfile
import unittest
from pathlib import Path

import numpy as np


class RLThrottleTrainingTests(unittest.TestCase):
    def test_td_update_bootstraps_real_next_state_but_not_ended_episodes(self):
        from training.rl_throttle import q_update
        q = np.zeros((3, 4), dtype=np.float64)
        q[1] = [2, 3, 4, 5]
        q_update(q, 0, 2, 1., 1, learning_rate=.5, discount=.9)
        self.assertAlmostEqual(q[0, 2], 2.75)
        q_update(q, 2, 0, -7., 1, learning_rate=1., discount=.9, ended=True)
        self.assertEqual(q[2, 0], -7.)

    def test_policy_leaves_low_support_states_null_and_ties_prefer_less_risk(self):
        from training.rl_throttle import supported_policy
        q = np.array([[1., 0., 4., 0.], [0., 2., 9., 0.], [1., 1., 1., 1.]])
        visits = np.array([[10, 0, 10, 0], [1, 1, 0, 0], [10, 10, 10, 10]])
        self.assertEqual(supported_policy(q, visits, min_state_visits=10, min_action_visits=3), [2, None, 0])

    def test_simulator_is_reactive_and_same_seed_is_reproducible(self):
        from training.rl_sim import ReactiveTrackEnv
        config = {"max_steps": 12, "prediction_noise": 0., "track_length": 100.}
        first, second = ReactiveTrackEnv(config), ReactiveTrackEnv(config)
        self.assertEqual(first.reset(seed=9, stage=3), second.reset(seed=9, stage=3))
        for _ in range(6):
            observation, reward, ended, info = first.step(0)
            other_observation, other_reward, other_ended, other_info = second.step(0)
            self.assertEqual(observation, other_observation)
            self.assertEqual(reward, other_reward)
        self.assertGreater(info["progress_m"], 0.)
        baseline, cautious = ReactiveTrackEnv(config), ReactiveTrackEnv(config)
        baseline.reset(seed=7, stage=0, start_mode="straight")
        cautious.reset(seed=7, stage=0, start_mode="straight")
        for _ in range(6):
            baseline.step(0)
            cautious.step(3)
        self.assertGreater(baseline.progress, cautious.progress)
        self.assertGreater(baseline.speed, cautious.speed)

    def test_timeout_stops_commands_and_rejects_post_terminal_steps(self):
        from training.rl_sim import ReactiveTrackEnv
        environment = ReactiveTrackEnv({"max_steps": 1, "track_length": 100.})
        environment.reset(seed=4, stage=0)
        _, reward, ended, info = environment.step(0)
        self.assertTrue(ended)
        self.assertEqual(info["reason"], "time_limit")
        self.assertTrue(info["truncated"])
        self.assertEqual(environment.applied_throttle, 0.)
        self.assertEqual(environment.applied_steering, 0.)
        with self.assertRaisesRegex(RuntimeError, "reset|ended"):
            environment.step(0)

    def test_reset_observation_matches_zero_last_command_on_notebook(self):
        from training.rl_sim import ReactiveTrackEnv
        environment = ReactiveTrackEnv(min_throttle=.30, max_throttle=.45)
        observation = environment.reset(seed=4, stage=0)
        self.assertIsNone(observation[1])
        self.assertEqual(observation[2:], (0., 0.))
        self.assertEqual(environment.controller.throttle, .30)

    def test_lane_exit_and_completion_issue_stopped_terminal_commands(self):
        from training.rl_sim import ReactiveTrackEnv
        environment = ReactiveTrackEnv()
        environment.reset(seed=4, stage=0)
        environment.offset = 1.
        _, _, ended, info = environment.step(0)
        self.assertTrue(ended)
        self.assertEqual(info["reason"], "lane_exit")
        self.assertEqual(environment.applied_throttle, 0.)
        environment.reset(seed=4, stage=0)
        environment.progress = environment.track.length - .00001
        environment.speed = .5
        _, _, ended, info = environment.step(0)
        self.assertTrue(ended)
        self.assertEqual(info["reason"], "completed")
        self.assertEqual(environment.applied_throttle, 0.)

    def test_curriculum_can_start_in_both_turns_and_offsets(self):
        from training.rl_sim import ReactiveTrackEnv
        environment = ReactiveTrackEnv()
        environment.reset(seed=4, stage=3, start_mode="left")
        self.assertLess(environment.track.curvature(environment.progress), 0.)
        self.assertNotEqual(environment.offset, 0.)
        environment.reset(seed=4, stage=3, start_mode="right")
        self.assertGreater(environment.track.curvature(environment.progress), 0.)

    def test_tiny_train_exports_contract_and_heldout_paired_reports(self):
        from runtime.throttle_policy import STATE_COUNT
        from training.rl_throttle import run_training
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            result = run_training({"episodes": 3, "eval_episodes": 2, "seed": 11,
                                   "min_state_visits": 2, "min_action_visits": 1,
                                   "simulation": {"max_steps": 8, "track_length": 100.}}, output)
            policy = json.loads((output / "throttle_policy.json").read_text())
            self.assertEqual(policy["kind"], "speedtrack_throttle_q")
            self.assertEqual(policy["model_id"], "pilotnet")
            self.assertEqual(len(policy["table"]), STATE_COUNT)
            self.assertTrue(all(action is None or type(action) is int and 0 <= action < 4 for action in policy["table"]))
            self.assertGreater(result["training"]["transitions"], 0)
            self.assertGreater(result["training"]["q_nonzero_entries"], 0)
            self.assertFalse(set(result["training"]["seeds"]) & set(result["evaluation"]["seeds"]))
            pairs = result["evaluation"]["paired_episodes"]
            self.assertEqual(len(pairs), 2)
            for pair in pairs:
                self.assertEqual(pair["baseline"]["seed"], pair["policy"]["seed"])
            self.assertIn("simulation", result["limitation"].lower())
            self.assertNotIn("synthetic_smoke_only", result)

    def test_null_policy_paired_evaluation_matches_baseline_and_reports_common_subset(self):
        from runtime.controller import SPEEDTRACK_CONTROLLER_OPTIONS
        from runtime.throttle_policy import STATE_COUNT
        from training.rl_throttle import evaluate_policy, resolved_config
        config = resolved_config({"eval_episodes": 2, "simulation": {"max_steps": 5}})
        document = dict(schema_version=1, kind="speedtrack_throttle_q", model_id="pilotnet",
                        min_throttle=.2, max_throttle=.45, table=[None] * STATE_COUNT,
                        metadata={"controller_options": dict(SPEEDTRACK_CONTROLLER_OPTIONS)})
        evaluation = evaluate_policy(document, config)
        for pair in evaluation["paired_episodes"]:
            self.assertEqual(pair["baseline"], pair["policy"])
        self.assertEqual(evaluation["paired_comparison"]["completion_rate_delta"], 0.)
        self.assertEqual(evaluation["paired_comparison"]["both_completed_count"], 0)
        self.assertIsNone(evaluation["paired_comparison"]["mean_seconds_delta_both_completed"])

    def test_cli_overrides_config_and_keeps_seed_lists_out_of_console(self):
        from runtime.throttle_policy import ThrottlePolicy
        from training.rl_throttle import main
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "settings.json"
            config.write_text(json.dumps({"episodes": 3000, "eval_episodes": 60}))
            console = io.StringIO()
            with contextlib.redirect_stdout(console):
                main(["--config", str(config), "--output-dir", str(root / "output"),
                      "--episodes", "2", "--eval-episodes", "2", "--max-steps", "6"])
            report = json.loads((root / "output" / "report.json").read_text())
            self.assertEqual(report["config"]["episodes"], 2)
            self.assertEqual(report["config"]["simulation"]["max_steps"], 6)
            self.assertNotIn('"seeds"', console.getvalue())
            self.assertTrue(ThrottlePolicy.load(root / "output" / "throttle_policy.json").supports_limits(.2, .45))


if __name__ == "__main__":
    unittest.main()
