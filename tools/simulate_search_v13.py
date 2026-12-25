"""V12 against V13 when the opening is not where V12 can lock it.

    python tools/simulate_search_v13.py [--runs 4] [--workers 8] [--csv OUT]

Real code from pixels to steering, on drawn pictures and a kinematic car.
"""
import argparse
import csv
import math
from multiprocessing import Pool
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"tests")]

CASES = {
    "normal": "vao cua binh thuong",
    "beside": "xuat phat khi goc gan da ngoai khung",
    "passed": "bien doc muon, goc gan da ngang xe",
    "after_turn": "vua re xong, xe lech huong, bien ngay truoc mat",
    "glare": "bien ro tu xa nhung vach mat dat chi hien ra khi da sat goc",
    "no_width": "duong ngoai, mat be rong duong",
}


def one(job):
    import cv2
    cv2.setNumThreads(1)
    from jet5_v13_world import CROSS, OUTER, World, drive
    from runtime.jet5_turn_v12 import Pose
    case, seed, version = job
    r = random.Random("{}{}".format(case, seed))
    place = OUTER if case == "no_width" or case not in ("after_turn",) and seed % 2 else CROSS
    side = 1 if (seed//2) % 2 else -1
    x, psi, order_y = -.5*place.road+r.uniform(-.03, .03), r.uniform(-.05, .05), -9.
    y = r.uniform(-1., -.85)
    if case == "beside":
        y, order_y = -.17-r.uniform(.02, .28), -8.
    elif case == "passed":
        order_y = -.17-r.uniform(-.12, .05)
        y = -.75
    elif case == "glare":
        y, clear = -.95, -.17-r.uniform(-.10, .25)
    elif case == "after_turn":
        y, psi, x = -.17-r.uniform(.05, .15), -math.radians(r.uniform(6., 11.)), x-.03
    elif case == "no_width":
        x = -r.uniform(.42, .47)
    sign = (-place.road-.02, r.uniform(.0, .3)) if place is OUTER else (-place.road-.03, place.arm+.04)
    if case in ("beside", "passed") and place is OUTER:
        # Beside the opening as on the course, but in the picture when read.
        sign = (sign[0], r.uniform(.25, .45))
    out = drive(World(place, side), Pose(x, y, psi), version, sign, order_y, seconds=38.,
                speed=r.uniform(.085, .115), radius=r.uniform(.94, 1.07), no_width=case == "no_width",
                blind=(lambda p, seen=[False]: not seen.__setitem__(0, seen[0] or p.y > clear) and not seen[0])
                if case == "glare" else None)
    touch = out["done"] and out["clearance"] < 0
    return dict(case=case, seed=seed, version=version, road=int(1000*place.road), side=side, done=out["done"],
                touch=touch, stop=out["stop"], clearance_cm=round(100*out["clearance"], 1),
                back_cm=round(100*out["back"], 1), seconds=round(out["seconds"], 1), modes=" ".join(out["modes"]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--runs", type=int, default=4)
    p.add_argument("--first", type=int, default=0, help="first random seed")
    p.add_argument("--workers", type=int, default=14)
    p.add_argument("--cases", nargs="*", default=list(CASES))
    p.add_argument("--versions", type=int, nargs="*", default=[12, 13])
    p.add_argument("--csv", type=Path)
    a = p.parse_args()
    jobs = [(c, s, v) for c in a.cases for s in range(a.first, a.first+a.runs) for v in a.versions]
    with Pool(a.workers) as pool:
        rows = []
        for row in pool.imap(one, jobs, chunksize=1):
            print(" ".join(str(row[k]) for k in row), flush=True)
            rows.append(row)
    for c in a.cases:
        for v in a.versions:
            q = [r for r in rows if r["case"] == c and r["version"] == v]
            print("{:11s} V{}: re xong {}/{}, cham vach {}, tu dung {}, chay qua {}, lui nhieu nhat {} cm".format(
                c, v, sum(r["done"] for r in q), len(q), sum(r["touch"] for r in q),
                sum(bool(r["stop"]) for r in q), sum(not r["done"] and not r["stop"] for r in q),
                max(r["back_cm"] for r in q)))
    if a.csv:
        with a.csv.open("w", newline="", encoding="utf-8") as stream:
            w = csv.DictWriter(stream, list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
