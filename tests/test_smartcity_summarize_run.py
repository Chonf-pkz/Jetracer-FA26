"""Tests for tools/summarize_run.py. Simulated logs only, no car."""
import contextlib
import io
import json
import os
import tempfile
import unittest

from tools import summarize_run


def rec(wall, state, linear=0.15, angular=0.0, center=2.0, driving=True, reason="r"):
    return {"wall_s": wall, "decision": {
        "state": state, "reason": reason, "linear": linear, "angular": angular,
        "driving": driving, "free_m": {"center": center, "left": 2.0, "right": 2.0}}}


class SummariseTests(unittest.TestCase):
    def test_counts_time_distance_stops_and_flips(self):
        records = [rec(0.0, "forward"), rec(1.0, "avoid_right", 0.12, -0.2, 0.8),
                   rec(2.0, "forward"), rec(3.0, "stop", 0.0, 0.0, 0.1, reason="obstacle_too_close"),
                   rec(4.0, "stop", 0.0, 0.0, 0.1, reason="obstacle_too_close")]
        s = summarize_run.summarise_log(records)
        self.assertEqual(s["duration_s"], 4.0)
        self.assertEqual(s["commanded_distance_m"], round(0.15 + 0.12 + 0.15, 2))
        self.assertEqual(s["state_seconds"]["stop"], 1.0)
        self.assertEqual(s["stops"], ["obstacle_too_close"])
        self.assertEqual(s["state_changes_per_min"], 45.0)  # 3 changes in 4 s
        self.assertEqual(s["steer_sign_changes_per_min"], 30.0)  # 0 -> -0.2 -> 0: two changes in 4 s
        self.assertEqual(s["min_center_free_m"], 0.1)
        self.assertEqual(s["max_abs_steer"], 0.2)

    def test_shadow_run_has_no_driving_time_and_gaps_are_not_counted(self):
        s = summarize_run.summarise_log([rec(0.0, "forward", driving=False), rec(10.0, "forward", driving=False)])
        self.assertEqual((s["driving_s"], s["commanded_distance_m"], s["commanded_mean_speed_mps"]), (0.0, 0.0, None))
        self.assertEqual(s["state_seconds"]["forward"], 1.0)

    def test_pauses_between_decisions_are_counted_and_placed(self):
        s = summarize_run.summarise_log([rec(0.0, "forward"), rec(0.5, "forward"), rec(1.25, "forward"),
                                         rec(1.5, "forward")])
        self.assertEqual((s["longest_pause_s"], s["pauses_over_0_3s"]), (0.75, 2))
        self.assertEqual(s["slow_pauses"], [(0.0, 0.5), (0.5, 0.75)])
        report = "\n".join(summarize_run.format_report("x", s))
        self.assertIn("0.5s (0.75 s)", report)

    def test_too_short_log_is_refused(self):
        with self.assertRaises(ValueError):
            summarize_run.summarise_log([rec(0.0, "forward")])

    def test_cli_report_table_and_json(self):
        with tempfile.TemporaryDirectory() as folder:
            paths = []
            for name in ("decision_a.jsonl", "decision_b.jsonl"):
                path = os.path.join(folder, name)
                with io.open(path, "w", encoding="utf-8") as stream:
                    for r in (rec(0.0, "forward"), rec(1.0, "avoid_left", 0.12, 0.3), rec(2.0, "forward")):
                        stream.write(json.dumps(r) + "\n")
                paths.append(path)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(summarize_run.main(paths), 0)
            text = out.getvalue()
            self.assertIn("khong phai do that", text)
            self.assertIn("m/s lenh", text)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(summarize_run.main(paths[:1] + ["--json"]), 0)
            self.assertEqual(list(json.loads(out.getvalue()).values())[0]["decisions"], 3)

    def test_unreadable_log_is_refused(self):
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(summarize_run.main(["no-such-file.jsonl"]), 1)


if __name__ == "__main__":
    unittest.main()


class ReverseTests(unittest.TestCase):
    def test_backing_out_is_counted_separately_and_does_not_reduce_the_way_forward(self):
        def rev(wall, linear, reason="recovery_backup", rear=0.6):
            record = rec(wall, "reverse" if linear < 0 else "stop", linear, reason=reason)
            record["decision"]["recovery_rear_free_m"] = rear
            return record
        records = [rec(0.0, "forward"), rec(1.0, "stop", 0.0, reason="blocked_direction"),
                   rev(2.0, -0.10, rear=0.5), rev(3.0, -0.10, rear=0.4), rev(4.0, 0.0, "recovery_done", 0.4),
                   rec(5.0, "forward"), rec(6.0, "forward")]
        s = summarize_run.summarise_log(records)
        self.assertEqual(s["backups"], 1)
        self.assertEqual(s["reverse_s"], 2.0)
        self.assertEqual(s["reverse_distance_m"], 0.2)
        self.assertEqual(s["commanded_distance_m"], 0.30)  # 2 s forward at 0.15, nothing subtracted
        self.assertEqual(s["min_rear_free_m"], 0.4)
        for r in records:
            if r["decision"]["state"] == "reverse":
                r["decision"]["free_m"] = {"left": None, "center": None, "right": None}  # as BackUpRecovery logs it
        self.assertEqual(summarize_run.summarise_log(records)["min_center_free_m"], 2.0)
        self.assertEqual(s["recovery_exhausted"], 0)
        self.assertTrue(any("lui khi ket: 1 lan" in line for line in summarize_run.format_report("x", s)))
