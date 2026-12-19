#!/usr/bin/env python3
"""Compare complete SENSE runs on the same course; never infer success from commands alone."""

import argparse
import json
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.summarize_run import read_log, summarise_log


FAULTS = {"no_scan", "scan_too_old", "too_few_valid_returns", "route_pose_unavailable"}


def evaluate(manifest):
    runs = manifest["runs"]
    min_clearance = float(manifest.get("minimum_moving_clearance_m", 0.10))
    if min_clearance < 0:
        raise ValueError("minimum_moving_clearance_m must be nonnegative")
    if not runs or len({run["course"] for run in runs}) != 1:
        raise ValueError("runs must use one identical course and obstacle layout")
    grouped = {}
    for run in runs:
        path = Path(run["log"])
        records = read_log(str(path))
        summary = summarise_log(records)
        meta = json.loads(path.with_name(path.name + ".meta.json").read_text(encoding="utf-8"))
        speed = float(run["cruise_mps"])
        if abs(meta["config"]["cruise_speed"] - speed) > 1e-6 or meta.get("mode") != "drive":
            raise ValueError("speed or drive mode disagrees with log metadata: {}".format(path))
        reasons = {r["decision"].get("reason") for r in records if isinstance(r.get("decision"), dict)}
        moving_clearances = [d["free_m"]["center"] for r in records
                             for d in [r.get("decision", {})]
                             if d.get("driving") and d.get("linear", 0) > 0
                             and isinstance(d.get("free_m"), dict) and d["free_m"].get("center") is not None]
        moving_min = min(moving_clearances) if moving_clearances else None
        completed = run["completed"] is True and (
            not meta.get("return_to_start") or "lap_complete" in reasons)
        clean = (completed and run["collisions"] == 0 and run["interventions"] == 0
                 and summary["recovery_exhausted"] == 0 and not (reasons & FAULTS)
                 and moving_min is not None and moving_min >= min_clearance)
        grouped.setdefault(speed, []).append({"log": str(path), "clean": clean,
                                                "duration_s": summary["duration_s"],
                                                "stop_s": summary["state_seconds"].get("stop", 0.0),
                                                "backups": summary["backups"],
                                                "min_front_m": summary["min_center_free_m"],
                                                "min_moving_front_m": moving_min,
                                                "faults": sorted(reasons & FAULTS)})
    rows = []
    for speed, items in sorted(grouped.items()):
        eligible = len(items) >= 2 and all(item["clean"] for item in items)
        rows.append({"cruise_mps": speed, "runs": len(items), "eligible": eligible,
                     "median_time_s": statistics.median(i["duration_s"] for i in items) if eligible else None,
                     "total_backups": sum(i["backups"] for i in items),
                     "worst_front_m": min(i["min_front_m"] for i in items if i["min_front_m"] is not None)
                     if any(i["min_front_m"] is not None for i in items) else None,
                     "details": items})
    candidates = [row for row in rows if row["eligible"]]
    winner = min(candidates, key=lambda row: (row["median_time_s"], row["total_backups"], row["cruise_mps"])) if candidates else None
    return {"course": runs[0]["course"], "minimum_moving_clearance_m": min_clearance,
            "recommended_cruise_mps": winner["cruise_mps"] if winner else None,
            "reason": "fastest median complete time among clean repeated runs" if winner else
                      "need at least two complete, collision-free, intervention-free runs at one speed",
            "speeds": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", help="JSON with runs: course, log, cruise_mps, completed, collisions, interventions")
    args = parser.parse_args()
    manifest = json.loads(Path(args.manifest).read_text(encoding="utf-8"))
    print(json.dumps(evaluate(manifest), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
