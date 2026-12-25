"""Evaluate JetRacer 5 right-lane tracking in both directions of the SVG perimeter."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from runtime.jet5_routes import controller, map_estimator, camera_step
from .env import JetRacerEnv
from .vehicle_models import Models

RUN = Path(__file__).parent/'runs/jet5-traffic-01'


def divider_gap(corners, east):
    # Continuous 30 mm divider envelope (even across gaps in the yellow dashes).
    # Sample the entire body perimeter at <= 5 mm intervals, not just the axle.
    fraction = np.linspace(0, 1, 51)[:,None,None]
    xy = corners + (np.roll(corners,1,axis=0)-corners)*fraction
    x,y = xy.reshape(-1,2).T
    radius = np.hypot(np.maximum(0,x-6 if east else 1-x), np.maximum(0,1.05-y))
    return float(.535-radius.max() if east else radius.min()-.565)


class MeasuredRoad(JetRacerEnv):
    def corners(self):
        points = super().corners()
        self.gap = min(self.gap, divider_gap(points, self.route.forward[0]>0))
        return points


def run(env, nets, weights, route, profile, seed, folder, calibrated=False):
    env.gap = float('inf')
    east = route=='north-east'
    name = 'north_outer_'+('east' if east else 'west')
    rgb,_ = env.reset(seed=seed,options=dict(scenario=name,camera_profile=profile))
    assert env.route.two_way and not env.steering_stage
    paint = env.layout.texture[:,:,0]>224
    # Explicit calibration experiment. Never feed true vehicle pose to control.
    cal = dict(scale=env.layout.scale, camera=env.camera_settings(profile if calibrated else 'nominal'))
    est = map_estimator(paint, cal, route)
    d = controller(route, est, weights, nets)
    frames = []
    n = detections = 0
    while True:
        steer,gas,stage = camera_step(d,rgb)
        if n%15 == 0:
            _, boxes = nets.detect(rgb)
            detections += len(boxes)
        if profile=='nominal' and n in (0,35,52,70):
            frames.append(rgb.copy())
        rgb,_,done,expired,info = env.step([steer,gas])
        est.advance(steer,gas)
        n += 1
        if done or expired:
            break
    if frames:
        cv2.imwrite(str(folder/(route+'.jpg')),np.hstack(frames)[:,:,::-1])
    clean = bool(info['completed'] and not info['line_contacts'] and
                 not info['collisions'] and env.gap>0)
    return dict(route=route,profile=profile,calibrated=calibrated,seed=seed,clean=clean,reason=info['reason'],
                gap_mm=round(env.gap*1000,2),contacts=info['line_contacts'],
                collisions=info['collisions'],steps=n,lane=d.counts['mobilenet'],
                yolo=(n+14)//15,advisory_boxes=detections)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=Path('.local/jet5-two-way'))
    p.add_argument('--seed',type=int,default=72608)
    p.add_argument('--calibrated',action='store_true')
    args = p.parse_args()
    cv2.setNumThreads(1)
    args.out.mkdir(exist_ok=True,parents=True)
    env = MeasuredRoad(split='all')
    env.cfg['camera'].update(width=320,height=180)
    weights = json.loads((RUN/'policy.json').read_text())
    nets = Models()
    assert nets.hashes == weights['model_hashes']
    rows = []
    for i,profile in enumerate(env.camera_profiles):
        for route in ('north-east','north-west'):
            row = run(env,nets,weights,route,profile,args.seed+len(rows),args.out,args.calibrated)
            print(row,flush=True)
            rows.append(row)
            (args.out/'metrics.json').write_text(json.dumps(rows,indent=2))


if __name__ == '__main__':
    main()
