"""Open-loop replay of recorded V12 runs through V12 and V13.

    python tools/replay_jet5_v13.py RECORDS_DIR [run ...] [--dense]

The video was driven by V12. After V13 commands something else, above all a
reverse, the pictures no longer match; only the first decision is evidence.
"""
import argparse
import csv
from pathlib import Path
import sys

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay_jet5_v11 import camera_image, controller
from runtime import jet5_guide_v12
from runtime.jet5_signs import VisualTurn
from runtime.jet5_lane_v12 import Jet5LaneAssistV12
from runtime.jet5_lane_v13 import Jet5LaneAssistV13


class LoggedTurn(VisualTurn):
    """Yaw as the car measured it. Status text in the video hides the motion."""
    row = base = None

    def update(self, frame, stamp):
        psi = LoggedTurn.row.get("turn_psi_deg")
        if not psi:
            VisualTurn.update(self, frame, stamp)
            return
        side = 1. if LoggedTurn.row["v12_order"] == "right" else -1.
        value = side*float(psi)/1.08
        if self.base is None:
            self.base = value-self.degrees
        self.degrees, self.tracked, self.last = value-self.base, stamp, stamp


jet5_guide_v12.VisualTurn = LoggedTurn


def replay(folder, make):
    rows = list(csv.DictReader((folder/"telemetry.csv").open(encoding="utf-8")))
    video = cv2.VideoCapture(str(folder/"validation_overlay.avi"))
    assist, drive, out, previous = make(), controller(), [], None
    for row in rows:
        ok, frame = video.read()
        if not ok:
            break
        if not row["raw_model_steering"] or assist.stop_reason:
            continue
        stamp, LoggedTurn.row = float(row["elapsed_seconds"]), row
        assist.observe(camera_image(frame), stamp)
        command = drive.update(float(row["raw_model_steering"]),
                               dt=.04 if previous is None else stamp-previous, steering_assist=assist)
        previous = stamp
        out.append(dict(assist.report(), t=stamp, stage=assist.signs.stage, steer=command.steering,
                        hold=assist.light_hold, stop=assist.stop_reason))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path)
    parser.add_argument("runs", nargs="*")
    args = parser.parse_args()
    for folder in sorted(args.records.glob("run_*")):
        if args.runs and not any(r in folder.name for r in args.runs):
            continue
        print("\n"+folder.name)
        for name, make in (("V12", lambda: Jet5LaneAssistV12(True)), ("V13", lambda: Jet5LaneAssistV13(True))):
            shown = None
            for i in replay(folder, make):
                state = (i["stage"], i["v12_order"], i["v12_mode"], i["hold"], i["stop"])
                if state != shown:
                    z, x, c = i["corner_z_m"], i["corner_side_m"], i["turn_clearance_m"]
                    print("  {} {:6.2f}s {:9s} {:5s} {:9s} {:8s} z={} x={} ho={} lai={:+.2f} {}{} {} {}".format(
                        name, i["t"], i["stage"], i["v12_order"] or "-", i["v12_mode"] or "-", i["corner_source"],
                        "-" if z is None else "{:.2f}".format(z), "-" if x is None else "{:.2f}".format(x),
                        "-" if c is None else "{:+.3f}".format(c), i["steer"], "KHOA GA " if i["hold"] else "",
                        i["stop"], i.get("look_why", ""), i.get("found_by", "")))
                    shown = state


if __name__ == "__main__":
    main()
