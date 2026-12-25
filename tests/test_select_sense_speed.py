import json

from tools.select_sense_speed import evaluate


def test_selects_fastest_completed_repeated_speed_and_rejects_collisions(tmp_path):
    runs = []
    for speed, durations, collisions in ((0.2, (12, 13), 0), (0.3, (10, 11), 0),
                                          (0.4, (8, 9), 1)):
        for index, duration in enumerate(durations):
            path = tmp_path / ("decision_{}_{}.jsonl".format(speed, index))
            records = [{"wall_s": 0, "decision": {"state": "forward", "reason": "clear",
                                                     "linear": speed, "driving": True,
                                                     "free_m": {"center": 0.05 if speed == 0.4 else 1.0}}},
                       {"wall_s": duration, "decision": {"state": "stop", "reason": "lap_complete",
                                                            "linear": 0, "driving": True, "free_m": {"center": 1.0}}}]
            path.write_text("\n".join(json.dumps(r) for r in records) + "\n", encoding="utf-8")
            path.with_name(path.name + ".meta.json").write_text(
                json.dumps({"mode": "drive", "config": {"cruise_speed": speed}}), encoding="utf-8")
            runs.append({"course": "same", "log": str(path), "cruise_mps": speed,
                         "completed": True, "collisions": collisions, "interventions": 0})
    result = evaluate({"runs": runs})
    assert result["recommended_cruise_mps"] == 0.3
    assert [row["eligible"] for row in result["speeds"]] == [True, True, False]
    for run in runs:
        run["collisions"] = 0
    assert evaluate({"runs": runs})["speeds"][-1]["eligible"] is False


def test_manual_completion_does_not_replace_return_to_start_log(tmp_path):
    runs = []
    for index in range(2):
        path = tmp_path / ("decision_{}.jsonl".format(index))
        records = [{"wall_s": 0, "decision": {"state": "forward", "reason": "clear",
                                              "linear": 0.2, "driving": True, "free_m": {"center": 1.0}}},
                   {"wall_s": 10, "decision": {"state": "stop", "reason": "route_complete",
                                               "linear": 0.0, "driving": True}}]
        path.write_text("\n".join(json.dumps(r) for r in records) + "\n", encoding="utf-8")
        path.with_name(path.name + ".meta.json").write_text(
            json.dumps({"mode": "drive", "config": {"cruise_speed": 0.2}}), encoding="utf-8")
        runs.append({"course": "same", "log": str(path), "cruise_mps": 0.2,
                     "completed": True, "collisions": 0, "interventions": 0})
    result = evaluate({"runs": runs})
    assert result["recommended_cruise_mps"] is None
