"""Replay records through V12, V13.1 and V13.2; an exception is a result, not a crash.

    python tools/replay_jet5_v13_2.py RECORDS_DIR [run ...]
"""
import argparse
from pathlib import Path

import replay_jet5_v13 as base
from runtime.jet5_lane_v12 import Jet5LaneAssistV12

from runtime.jet5_lane_v13_1 import Jet5LaneAssistV13_1
from runtime.jet5_lane_v13_2 import Jet5LaneAssistV13_2

def compare(folder):
    out = {}
    for name, make in (("V12", Jet5LaneAssistV12), ("V13.1", Jet5LaneAssistV13_1), ("V13.2", Jet5LaneAssistV13_2)):
        assists = []

        def build(make=make):
            assists.append(make(True))
            return assists[0]
        try:
            rows, error = base.replay(folder, build), ""
        except Exception as problem:            # noqa: BLE001 - this is what is looked for
            rows, error = [], "{}: {}".format(type(problem).__name__, problem)
        turns = [round(r["t"], 2) for r, q in zip(rows, [None]+rows) if r["stage"] == "turn"
                 and (q is None or q["stage"] != "turn")]
        holds = [r["t"] for r in rows if r["hold"]]
        out[name] = dict(error=error, frames=len(rows), turns=turns, stop=rows[-1]["stop"] if rows else "",
                         stop_t=round(rows[-1]["t"], 2) if rows and rows[-1]["stop"] else None,
                         red=(round(holds[0], 1), round(holds[-1], 1)) if holds else None,
                         search=next((round(r["t"], 2) for r in rows if r.get("look_mode")), None))
    return out

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path)
    parser.add_argument("runs", nargs="*")
    args = parser.parse_args()
    for folder in sorted(args.records.glob("run_*")):
        if not args.runs or any(r in folder.name for r in args.runs):
            for name, i in compare(folder).items():
                print(folder.name[13:19], name, i, flush=True)

if __name__ == "__main__":
    main()
