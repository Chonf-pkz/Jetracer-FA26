"""Tests for tools/braking_table.py. Simulated logs only, no car."""
import json
import os
import tempfile
import unittest

from tools import braking_table


def write_log(directory, name, speed, free, front=0.15, rolled=0.30, steering=0.0, rest_scans=10, accelerating=False,
              speeding_up=False, approach=40):
    """`approach` forward decisions at `speed` (the car really moves at 0.88 of it), a stop with `free` clearance, then
    the car standing `rolled` m closer."""
    path = os.path.join(directory, name)
    rows, wall = [], 0.0

    def add(state, linear, free_center, angular=0.0, reason="r"):
        nonlocal wall
        rows.append({"wall_s": wall, "decision": {"state": state, "linear": linear, "angular": angular, "driving": True,
                                                  "reason": reason, "free_m": {"center": free_center}}})
        wall += 0.125

    step = speed * 0.88 * 0.125
    clearance = [free + sum(step * ((0.4 + 1.2 * j / approach) if speeding_up else 1.0) for j in range(i, approach))
                 for i in range(approach)]
    for i in range(approach):
        add("forward", speed * (0.5 + 0.05 * i) if accelerating else speed, clearance[i], angular=steering)
    add("stop", 0.0, free, reason="obstacle_too_close")
    for _ in range(rest_scans):
        add("stop", 0.0, free - rolled, reason="obstacle_too_close")
    with open(path, "w") as stream:
        stream.write("\n".join(json.dumps(r) for r in rows) + "\n")
    with open(path + ".meta.json", "w") as stream:
        json.dump({"config": {"car_front_m": front}}, stream)
    return path


class BrakingTableTests(unittest.TestCase):
    def test_distance_from_the_log_alone_is_the_clearance_lost_after_the_stop_command(self):
        with tempfile.TemporaryDirectory() as d:
            row = braking_table.measure(write_log(d, "a.jsonl", 0.20, 0.60, rolled=0.27))
            self.assertEqual(row["speed_mps"], 0.2)
            self.assertAlmostEqual(row["stopping_distance_m"], 0.27)
            self.assertEqual(row["b_from"], "log")
            # car_front_m cancels out: another value in the log's meta gives the same distance
            other = braking_table.measure(write_log(d, "b.jsonl", 0.20, 0.60, front=0.13, rolled=0.27))
            self.assertAlmostEqual(other["stopping_distance_m"], 0.27)
            self.assertAlmostEqual(other["b_m"], 0.60 - 0.27 + 0.13)

    def test_distance_with_a_ruler_reading_is_free_plus_front_minus_b(self):
        with tempfile.TemporaryDirectory() as d:
            row = braking_table.measure(write_log(d, "a.jsonl", 0.20, 0.30), 0.32)
            self.assertAlmostEqual(row["stopping_distance_m"], 0.30 + 0.15 - 0.32)
            self.assertEqual(row["b_from"], "ruler")
            override = braking_table.measure(write_log(d, "b.jsonl", 0.20, 0.30), 0.32, car_front_override=0.13)
            self.assertAlmostEqual(override["stopping_distance_m"], 0.30 + 0.13 - 0.32)

    def test_a_log_that_ends_before_the_car_stood_still_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, "stood still"):
                braking_table.measure(write_log(d, "a.jsonl", 0.20, 0.60, rest_scans=3))

    def test_moving_the_car_after_it_stood_still_does_not_matter(self):
        with tempfile.TemporaryDirectory() as d:
            path = write_log(d, "a.jsonl", 0.20, 0.60, rolled=0.03)
            with open(path, "a") as stream:  # someone lifts the car away before the node has ended
                for free in (0.17, 2.0):
                    stream.write(json.dumps({"wall_s": 99, "decision": {"state": "forward", "linear": 0.2, "angular": 0.0,
                                                                         "driving": True, "free_m": {"center": free}}}) + "\n")
            row = braking_table.measure(path)
            self.assertAlmostEqual(row["stopping_distance_m"], 0.03)

    def test_the_real_speed_comes_from_how_fast_the_clearance_falls(self):
        with tempfile.TemporaryDirectory() as d:
            row = braking_table.measure(write_log(d, "a.jsonl", 0.30, 0.60))
            self.assertAlmostEqual(row["speed_real_mps"], 0.264, delta=0.005)
            row = braking_table.measure(write_log(d, "b.jsonl", 0.15, 0.60))
            self.assertAlmostEqual(row["speed_real_mps"], 0.132, delta=0.005)

    def test_a_run_up_that_is_too_short_or_still_speeding_up_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, "too short a run-up"):
                braking_table.measure(write_log(d, "a.jsonl", 0.30, 0.60, approach=6))
            with self.assertRaisesRegex(ValueError, "speeding up"):
                braking_table.measure(write_log(d, "b.jsonl", 0.30, 0.60, speeding_up=True))

    def test_a_bump_in_the_clearance_during_the_approach_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            path = write_log(d, "a.jsonl", 0.50, 0.60)
            rows = [json.loads(line) for line in open(path)]
            for row in rows[20:24]:
                row["decision"]["free_m"]["center"] += 0.18
            with open(path, "w") as stream:
                stream.write("\n".join(json.dumps(row) for row in rows) + "\n")
            with self.assertRaisesRegex(ValueError, "clearance rose"):
                braking_table.measure(path)

    def test_a_car_that_was_steering_or_still_accelerating_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, "steering"):
                braking_table.measure(write_log(d, "a.jsonl", 0.20, 0.60, steering=0.3))
            with self.assertRaisesRegex(ValueError, "not steady"):
                braking_table.measure(write_log(d, "b.jsonl", 0.20, 0.60, accelerating=True))

    def test_worst_run_of_each_level_and_levels_with_too_few_runs_are_left_out(self):
        rows = [{"speed_mps": 0.15, "stopping_distance_m": d} for d in (0.10, 0.12, 0.11, 0.13, 0.10)]
        rows += [{"speed_mps": 0.20, "stopping_distance_m": d} for d in (0.20, 0.25, 0.22, 0.21, 0.23)]
        rows += [{"speed_mps": 0.30, "stopping_distance_m": 0.5}] * 2
        document, notes = braking_table.build(rows, "jetracer-5", 0.10)
        self.assertEqual(document["measurements"], [[0.15, 0.13], [0.2, 0.25]])
        self.assertTrue(any("0.30" in n and "need 5" in n for n in notes))
        few, _ = braking_table.build(rows, "jetracer-5", 0.10, allow_few=True)
        self.assertEqual(few["measurements"][-1], [0.3, 0.5])

    def test_a_non_positive_distance_is_reported_not_written(self):
        rows = [{"speed_mps": 0.15, "stopping_distance_m": -0.02}] * 5
        document, notes = braking_table.build(rows, "jetracer-5", 0.10)
        self.assertEqual(document["measurements"], [])
        self.assertTrue(notes)

    def test_run_without_a_stop_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x.jsonl")
            with open(path, "w") as stream:
                stream.write(json.dumps({"wall_s": 0, "decision": {"state": "forward", "linear": 0.1, "driving": True}}) + "\n")
            with open(path + ".meta.json", "w") as stream:
                json.dump({"config": {"car_front_m": 0.15}}, stream)
            with self.assertRaises(ValueError):
                braking_table.measure(path, 0.3)

    def test_end_to_end_with_logs_only_writes_a_file_the_speed_module_accepts(self):
        import socket
        from runtime import smartcity_speed
        with tempfile.TemporaryDirectory() as d:
            lines = []
            for speed, rolled in ((0.15, 0.12), (0.25, 0.30)):
                for i in range(5):
                    lines.append(write_log(d, "r{}_{}.jsonl".format(speed, i), speed, 0.9, rolled=rolled + i * 0.01))
            runs = os.path.join(d, "runs.csv")
            with open(runs, "w") as stream:
                stream.write("\n".join(lines) + "\n")
            out = os.path.join(d, "smartcity_braking.json")
            self.assertEqual(braking_table.main([runs, "--vehicle", "jetracer-5", "--out", out]), 0)
            document = json.load(open(out))
            self.assertEqual(document["measurements"], [[0.15, 0.16], [0.25, 0.34]])
            document["vehicle"] = socket.gethostname()
            json.dump(document, open(out, "w"))
            self.assertEqual(smartcity_speed.BrakingProfile(out).speed_limit(2.0), 0.25)

    def test_a_folder_uses_only_the_braking_test_logs_and_skips_bad_runs(self):
        with tempfile.TemporaryDirectory() as d:
            def mark(path, text):
                if text == "BRAKING TEST x":
                    meta = json.load(open(path + ".meta.json"))
                    meta["config"].update(cruise_speed=0.2, slow_speed=0.2, max_heading_deg=5.0, stop_distance_m=0.6,
                                          go_distance_m=0.8, slow_distance_m=0.8)
                    json.dump(meta, open(path + ".meta.json", "w"))
            for i in range(5):
                mark(write_log(d, "decision_a{}.jsonl".format(i), 0.15, 0.9, rolled=0.10 + 0.01 * i), "BRAKING TEST x")
                mark(write_log(d, "decision_b{}.jsonl".format(i), 0.25, 0.9, rolled=0.30 + 0.01 * i), "BRAKING TEST x")
            mark(write_log(d, "decision_c.jsonl", 0.25, 0.9, steering=0.3), "BRAKING TEST x")   # going round: left out
            mark(write_log(d, "decision_d.jsonl", 0.20, 0.9), "an ordinary run")                # not part of the test
            out = os.path.join(d, "smartcity_braking.json")
            self.assertEqual(braking_table.main([d, "--vehicle", "jetracer-5", "--out", out]), 0)
            self.assertEqual(json.load(open(out))["measurements"], [[0.15, 0.14], [0.25, 0.34]])

    def test_a_folder_without_test_logs_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            write_log(d, "decision_a.jsonl", 0.15, 0.9)
            self.assertEqual(braking_table.main([d, "--vehicle", "jetracer-5", "--out", os.path.join(d, "o.json")]), 1)


if __name__ == "__main__":
    unittest.main()
