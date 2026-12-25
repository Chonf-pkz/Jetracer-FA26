"""Open-loop replay of recorded V11 runs through V12.

    python tools/replay_jet5_v12.py RECORDS_DIR [run ...] [--csv OUT]

The car in the video was driven by V11. This proves which sign, corner and
moment V12 would have chosen on the same images. It cannot prove the path V12
would have driven: after the first different command the video is wrong.
"""
import argparse
import csv
from pathlib import Path
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay_jet5_v11 import camera_image, controller
from runtime.jet5_lane_v12 import Jet5LaneAssistV12, load_config


def replay(folder, cfg, dense=False):
    rows = list(csv.DictReader((folder/"telemetry.csv").open(encoding="utf-8")))
    video = cv2.VideoCapture(str(folder/"validation_overlay.avi"))
    assist, drive, out, previous = Jet5LaneAssistV12(True, cfg), controller(), [], None
    for row in rows:
        ok, frame = video.read()
        if not ok:
            break
        if not row["raw_model_steering"] or assist.stop_reason:
            continue
        stamp = float(row["elapsed_seconds"])
        begin = time.perf_counter()
        assist.observe(camera_image(frame), stamp)
        spent = 1000*(time.perf_counter()-begin)
        command = drive.update(float(row["raw_model_steering"]),
                               dt=.04 if previous is None else stamp-previous, steering_assist=assist)
        previous = stamp
        out.append(dict(assist.report(), t=stamp, stage=assist.signs.stage, v11_stage=row["sign_stage"],
                        steer=command.steering, v11_steer=float(row["steering_normalized"]),
                        hold=assist.light_hold, light=assist.light.reason, stop=assist.stop_reason,
                        center=assist.center.source, ms=spent))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path)
    parser.add_argument("runs", nargs="*")
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    cfg, everything = load_config(), []
    for folder in sorted(args.records.glob("run_*")):
        if args.runs and not any(r in folder.name for r in args.runs):
            continue
        if not (folder/"validation_overlay.avi").is_file():
            continue
        items = replay(folder, cfg)
        if len(items) < 30:
            continue
        everything += [dict(run=folder.name, **i) for i in items]
        print("\n{}  {} mẫu, {:.1f} s, trung vị {:.1f} ms".format(
            folder.name, len(items), items[-1]["t"], float(np.median([i["ms"] for i in items]))))
        old = next((i["t"] for i in items if i["v11_stage"] == "turn"), None)
        print("  V11 bẻ lái lúc:", "không" if old is None else "{:.2f} s".format(old))
        shown = None
        for i in items:
            state = (i["v12_order"], i["v12_order_from"], i["v12_mode"], i["stage"], i["hold"], i["stop"])
            if state != shown:
                z = i["corner_z_m"]
                print("  {:6.2f}s {:9s} lệnh={:5s} từ={:8s} {:8s} góc={} hở={} lái={:+.2f} {} {} {}".format(
                    i["t"], i["stage"], i["v12_order"] or "-", i["v12_order_from"] or "-", i["v12_mode"] or "-",
                    "-" if z is None else "{:.2f}m".format(z),
                    "-" if i["turn_clearance_m"] is None else "{:+.3f}".format(i["turn_clearance_m"]),
                    i["steer"], "KHÓA GA" if i["hold"] else "", i["stop"], i["v12_event"]))
                shown = state
    if args.csv and everything:
        with args.csv.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, sorted({k for i in everything for k in i}))
            writer.writeheader()
            writer.writerows(everything)


if __name__ == "__main__":
    main()
