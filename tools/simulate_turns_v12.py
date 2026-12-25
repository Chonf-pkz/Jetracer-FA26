"""Monte Carlo of the V12 turn decisions on the 7x3 m drawing.

    python tools/simulate_turns_v12.py [--runs 1000] [--seed 1] [--csv OUT]

Kinematic model of a car whose radius, speed, heading and position differ from
what the code believes. It answers "do these rules fit this road?", not "will
the car follow them?": tyres, floor and servo are only represented by the
ranges below.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runtime.jet5_turn_v12 import Geometry, Place, Pose, TurnDriver

CONFIG = Path(__file__).resolve().parents[1]/"runtime/jet5_v12.json"
# Clear widths from the drawing: arriving road, side road, T ending.
TURNS = [("đường trong vào nhánh 400 (giao lộ)", Place(.40, .40, False)),
         ("vòng ngoài vào nhánh 400", Place(.60, .40, False)),
         ("nhánh 400 ra vòng ngoài (chữ T)", Place(.40, .60, True))]
# What may differ from the car the code believes in.
SPREAD = dict(radius=.08, side=.02, along=.025, heading=2.5, yaw=.06, speed=.12,
              start_side=.03, start_heading=4., coast=.02)


def shape(cfg, wheels):
    # Tyre contact rectangle: track 145 mm plus tyre width, at the axles.
    return Geometry(dict(cfg, car_width_m=.17, car_front_m=.165, car_rear_m=.01) if wheels else cfg)


def run(cfg, place, rng, rule, spread=SPREAD, late=False):
    """One turn. rule: 'v11', 'wide' (forward only) or 'reverse'."""
    def u(key):
        return rng.uniform(-spread[key], spread[key])
    cfg = dict(cfg, reverse_enabled=rule == "reverse")
    dt, speed = .05, .10*(1+u("speed"))
    k_forward = 1/(cfg["turn_radius_m"]*(1+u("radius")))
    k_back = 1/(cfg["reverse_radius_m"]*(1+u("radius")))
    yaw_scale, coast = 1+u("yaw"), max(.01, cfg["reverse_coast_m"]+u("coast"))
    offset = 0. if rule == "v11" else (cfg["wide_outer_m"] if place.road > .5 else cfg["wide_inner_m"])
    x, y = -.5*place.road-offset+u("start_side"), -.62
    if late:
        y = rng.uniform(-.16, .02)      # The corner was confirmed only this late.
    psi = math.radians(u("start_heading"))
    ex, ey, epsi = u("side"), u("along"), math.radians(u("heading"))
    v11_start = rng.uniform(.40, .50)      # Measured on the logged V11 turns.
    driver = TurnDriver(cfg, place)
    wheel = v = 0.
    v, track, t, psi_turn = speed, [], 0., None
    while t < 40.:
        t += dt
        if rule == "v11":
            if psi_turn is None:
                gear, steer = 1, 0.
                if -y <= v11_start:
                    psi_turn = psi
            if psi_turn is not None:
                gear, steer = 1, .80 if math.degrees(psi-psi_turn) < 59. else .52
                if psi-psi_turn > math.radians(76.):
                    break
        else:
            if driver.mode == "wait":
                driver.wait(t, Pose(x+ex, y+ey, psi+epsi), .10)
                psi_turn = psi
            else:
                driver.drive(t, psi_turn+epsi+yaw_scale*(psi-psi_turn))
            if driver.mode in ("done", "failed"):
                break
            gear, steer = driver.gear, driver.steer
        wheel += max(-2.4*dt, min(2.4*dt, steer-wheel))
        target = {1: speed, 0: 0., -1: -2.*speed}[gear]
        # Forward roll-out about 3 cm, reverse coast as measured in the V10 pulses.
        rate = speed**2/(2*.03) if v > 0 else (2*speed)**2/(2*coast)
        v += max(-rate*dt, min(rate*dt, target-v)) if gear == 0 or v*target < 0 else (target-v)*.35
        ds = v*dt
        curve = (k_forward if v >= 0 else k_back)*math.tan(math.radians(19.*wheel/.8))/math.tan(math.radians(19.))
        psi += ds*curve
        x, y = x+ds*math.sin(psi), y+ds*math.cos(psi)
        track.append((x, y, psi))
    track = np.array(track).T
    # Without a camera view of the exit, judge a short straight piece too.
    if driver.mode != "failed":
        end = Geometry.straight(Pose(x, y, .5*math.pi), .15)
        track = np.concatenate((track, np.array(end)), axis=1)
    return dict(wheels=float(shape(cfg, True).clearance(*track, place=place).min()),
                body=float(shape(cfg, False).clearance(*track, place=place).min()),
                reverses=driver.reverses, reason=driver.reason, seconds=t)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    cfg = json.loads(CONFIG.read_text(encoding="utf-8"))
    table = []
    for name, place, late in [t+(False,) for t in TURNS]+[(t[0]+", nhận góc muộn", t[1], True) for t in TURNS]:
        print("\n"+name)
        for rule in ("wide", "reverse") if late else ("v11", "wide", "reverse"):
            rng = np.random.RandomState(args.seed)
            all_ = [run(cfg, place, rng, rule, late=late) for _ in range(args.runs)]
            wheels, body = (np.array([r[k] for r in all_]) for k in ("wheels", "body"))
            row = dict(turn=name, rule=rule, runs=args.runs, wheel_contact=int((wheels < 0).sum()),
                       body_over=int((body < 0).sum()), stopped=sum(bool(r["reason"]) for r in all_),
                       reversed=sum(r["reverses"] > 0 for r in all_),
                       median_cm=round(100*float(np.median(wheels)), 1),
                       p5_cm=round(100*float(np.percentile(wheels, 5)), 1))
            table.append(row)
            print("  {rule:8s} bánh chạm {wheel_contact:4d}/{runs}  thân lấn {body_over:4d}  tự dừng {stopped:3d}"
                  "  có lùi {reversed:4d}  khoảng hở bánh: giữa {median_cm:+.1f} cm, 5% thấp nhất {p5_cm:+.1f} cm".format(**row))
    if args.csv:
        with args.csv.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, list(table[0]))
            writer.writeheader()
            writer.writerows(table)


if __name__ == "__main__":
    main()
