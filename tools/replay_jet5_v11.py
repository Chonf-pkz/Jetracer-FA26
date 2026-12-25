"""Open-loop replay of recorded V10 runs through V10 and V11.

    python tools/replay_jet5_v11.py RECORDS_DIR [run ...] [--csv OUT]

The car in the video was driven by V10, so this shows what V11 would have
asked for on the same images. It cannot show the path V11 would have taken.
Uses the overlay video (about 8 Hz, compressed); the recorder dot and the text
are painted out because the camera never sees them.
"""
import argparse
from collections import Counter
import csv
from pathlib import Path
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runtime.controller import AdaptiveDriveController, SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.jet5_lane import Jet5LaneAssist
from runtime.jet5_lane_v11 import Jet5LaneAssistV11, load_config


def camera_image(frame):
    frame = frame.copy()
    frame[:28, 612:] = frame[30:58, 612:]
    text = frame[:146, :400]
    b, g, r = cv2.split(text.astype(np.int16))
    drawn = (abs(g-b) > 60) | (abs(r-b) > 60)
    drawn[:, 300:] &= np.arange(146)[:, None] > 100  # Keep real lamps.
    mask = cv2.dilate(drawn.astype(np.uint8), np.ones((3, 3), np.uint8))
    # Blue sign disks are camera content.
    mask[(b-r) > 40] = 0
    frame[:146, :400] = cv2.inpaint(text, mask, 2, cv2.INPAINT_TELEA)
    return frame


def controller():
    return AdaptiveDriveController(min_throttle=.10, max_throttle=.12, **SPEEDTRACK_CONTROLLER_OPTIONS)


def replay(folder, cfg):
    rows = list(csv.DictReader((folder/"telemetry.csv").open(encoding="utf-8")))
    video = cv2.VideoCapture(str(folder/"validation_overlay.avi"))
    old, new = Jet5LaneAssist(True), Jet5LaneAssistV11(True, cfg)
    drives, out, previous = (controller(), controller()), [], None
    for row in rows:
        ok, frame = video.read()
        if not ok:
            break
        if not row["raw_model_steering"]:
            continue  # Not in AUTO at this sample.
        frame, stamp = camera_image(frame), float(row["elapsed_seconds"])
        dt = .04 if previous is None else stamp-previous
        previous = stamp
        item = dict(t=stamp, logged=float(row["steering_normalized"]), logged_stage=row["sign_stage"])
        for name, assist, drive in (("v10", old, drives[0]), ("v11", new, drives[1])):
            if assist.stop_reason:
                item[name+"_steer"] = ""
                item[name+"_stop"] = assist.stop_reason
                item[name+"_ms"] = ""
                continue
            begin = time.perf_counter()
            assist.observe(frame, stamp)
            item[name+"_ms"] = 1000*(time.perf_counter()-begin)
            command = drive.update(float(row["raw_model_steering"]), dt=dt, steering_assist=assist)
            item[name+"_steer"], item[name+"_stop"] = command.steering, assist.stop_reason
            item[name+"_stage"] = assist.signs.stage
        item.update(center=new.center.source, weight=new.center_weight, wanted=new.center.steering,
                    x=new.center.center.x if new.center.center else "",
                    light=new.light.color, state=new.light.state, reason=new.light.reason,
                    hold=new.light_hold,
                    crosswalk=(new.light.zebra.distance if new.light.zebra
                               and new.light.zebra_seen == stamp else ""))
        out.append(item)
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
        first = next((i for i in items if i["hold"]), None)
        both = [i for i in items if i["v10_steer"] != "" and i["v11_steer"] != "" and not i["hold"]]
        active = [i for i in both if i["weight"] > .5]
        gap = [abs(i["v11_steer"]-i["v10_steer"]) for i in active] or [float("nan")]
        print("\n{}  {} mẫu, {:.1f} s".format(folder.name, len(items), items[-1]["t"]))
        print("  V10 phát lại dừng: {}   V11 dừng: {}".format(
            next((i["v10_stop"] for i in items if i["v10_stop"]), "-"),
            next((i["v11_stop"] for i in items if i["v11_stop"]), "-")))
        print("  đích:", dict(Counter(i["center"] for i in items)))
        print("  giữa đường có tác dụng {}/{} mẫu, lệch lái so với V10 trung vị {:.2f}, lớn nhất {:.2f}".format(
            len(active), len(both), float(np.median(gap)), max(gap)))
        if first:
            print("  KHÓA GA tại t={:.1f}s: {}, cách vạch qua đường {}".format(
                first["t"], first["reason"],
                "{:.2f} m".format(first["crosswalk"]) if first["crosswalk"] != "" else "không thấy"))
        else:
            print("  không khóa ga; lý do đã gặp:", dict(Counter(i["reason"] for i in items)))
        times = [np.array([i[k] for i in items[3:] if i[k] != ""]) for k in ("v10_ms", "v11_ms")]
        print("  thời gian trên máy này: V10 {:.1f} ms, V11 {:.1f} ms (trung vị)".format(*map(np.median, times)))
    if args.csv:
        with args.csv.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, sorted({k for i in everything for k in i}))
            writer.writeheader()
            writer.writerows(everything)


if __name__ == "__main__":
    main()
