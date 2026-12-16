"""Build the standalone Smartcity F3 editor and trajectory viewer for a laptop."""

import argparse
import base64
import binascii
import csv
import hashlib
import json
import math
from pathlib import Path


TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
GRID_FIELDS = ("width", "height", "resolution", "origin", "cells")
POSE_MATCH_M = 0.002  # The F2 browser path rounds its X/Y coordinates to millimetres.


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def load_recording(map_path, trajectory_path=None):
    recording = json.loads(map_path.read_text(encoding="utf-8"))
    if not isinstance(recording, dict) or not isinstance(recording.get("grid"), dict):
        raise ValueError("expected an F2 recording with a grid")
    grid = {key: recording["grid"][key] for key in GRID_FIELDS}
    width, height = grid["width"], grid["height"]
    if type(width) is not int or type(height) is not int or not 1 <= width * height <= 4_000_000:
        raise ValueError("invalid F2 grid size")
    if width <= 0 or height <= 0 or not finite(grid["resolution"]) or grid["resolution"] <= 0:
        raise ValueError("invalid F2 grid dimensions or resolution")
    origin = grid["origin"]
    if not isinstance(origin, list) or len(origin) != 3 or not all(map(finite, origin)):
        raise ValueError("expected three numeric values for the F2 grid origin")
    if len(base64.b64decode(grid["cells"], validate=True)) != width * height:
        raise ValueError("F2 grid size does not match its cells")
    path = recording.get("path")
    if not isinstance(path, list) or not path or not all(
        isinstance(point, list) and len(point) == 2 and all(map(finite, point)) for point in path
    ):
        raise ValueError("expected the F2 path to contain finite XY pairs")

    if trajectory_path is None:
        trajectory = [[index, x, y, None] for index, (x, y) in enumerate(path)]
    else:
        trajectory = load_timed_trajectory(trajectory_path, path)
    canonical_map = json.dumps(grid, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return {
        "source": str(recording.get("source") or map_path.name),
        "map_id": hashlib.sha256(canonical_map.encode("utf-8")).hexdigest(),
        "grid": grid,
        "timed": trajectory_path is not None,
        "trajectory": trajectory,
    }


def load_timed_trajectory(csv_path, path):
    fields = ("bag_s", "map_x_m", "map_y_m", "map_yaw_deg")
    with csv_path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if not set(fields).issubset(rows.fieldnames or []):
            raise ValueError("trajectory CSV needs {}".format(", ".join(fields)))
        poses = [[float(row[field]) for field in fields] for row in rows]
    if len(poses) != len(path):
        raise ValueError("trajectory CSV has a different sample count from the F2 map")
    previous = -1.0
    for (time_s, x, y, yaw), (ref_x, ref_y) in zip(poses, path):
        if not all(map(finite, (time_s, x, y, yaw))) or time_s < 0 or time_s <= previous:
            raise ValueError("trajectory times must increase and poses must be finite")
        if math.hypot(x - ref_x, y - ref_y) > POSE_MATCH_M:
            raise ValueError("trajectory coordinates do not match this F2 map")
        previous = time_s
    return poses


def render_dashboard(recording):
    template = (TOOLS / "f3_scenario.html").read_text(encoding="utf-8")
    payload = json.dumps(recording, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    return template.replace("__F3_RECORDING__", payload.replace("<", "\\u003c"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=TOOLS / "f2_recorded_map.json")
    parser.add_argument("--trajectory", type=Path, help="matching F2 CSV with bag time and SLAM heading")
    parser.add_argument("--output", type=Path, default=ROOT / "reports" / "smartcity-f3" / "index.html")
    args = parser.parse_args(argv)
    try:
        recording = load_recording(args.map, args.trajectory)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(render_dashboard(recording), encoding="utf-8")
    except (OSError, ValueError, KeyError, TypeError, binascii.Error) as exc:
        parser.exit(1, "F3: {}\n".format(exc))
    print("{} ({} poses; {})".format(args.output, len(recording["trajectory"]),
                                    "bag time" if recording["timed"] else "sample playback"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
