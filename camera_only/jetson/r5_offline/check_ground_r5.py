"""Compare BEV calibration using raw marker pixels and independent test points.

No camera access. Does not change any configuration. An optional NEW candidate
can be saved only when the held-out p95 and coverage checks pass.
"""
import argparse
import csv
import json
from pathlib import Path
import sys
import numpy as np
import cv2
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'models'/'camera_v4'))
from lane_control_r5 import GroundView


def calibrate(config, csv_path):
    view=GroundView(config)
    size=np.array(view.calibration_frame,dtype=float)
    sets=[]
    points=[]
    pixels=[]
    with csv_path.open(encoding='utf-8-sig',newline='') as f:
        for row in csv.DictReader(f):
            if not row['u_px'].strip() and not row['v_px'].strip():
                continue
            if row['set'] not in ('fit','test'):
                raise ValueError('set must be fit or test')
            sets.append(row['set'])
            points.append([float(row[k])*.01 for k in ('x_cm','y_cm')])
            pixels.append([float(row[k]) for k in ('u_px','v_px')])
    fit=np.array(sets)=='fit' if sets else np.zeros(0,bool)
    if fit.sum()<6 or (~fit).sum()<3:
        raise ValueError('Need at least 6 measured fit and 3 independent test points')
    G=np.array(points,dtype=np.float64)
    P=np.array(pixels,dtype=np.float64)/size
    if (not np.isfinite(G).all() or not np.isfinite(P).all() or (P<0).any() or (P>=1).any()
          or len(set(map(tuple,G)))!=len(G) or len(set(map(tuple,P)))!=len(P)):
        raise ValueError('Duplicated, invalid or out-of-image coordinates')
    if (np.ptp(G[fit,0])<.4 or np.ptp(G[fit,1])<.40 or np.ptp(G[~fit,1])<.19
            or np.ptp(G[~fit,0])<.19):
        raise ValueError('Spread both groups across the floor in x and y')
    H,_=cv2.findHomography(view.rectify_points(P[fit]),G[fit],0)
    if H is None or not np.isfinite(H).all() or np.linalg.cond(H)>1e6:
        raise ValueError('Poor conditioning. Recheck measured points')
    # Convert the fitted homography back to the existing four-pixel format,
    # including the distortion model, then validate the actual runtime mapping.
    view.image=np.linalg.inv(H)
    anchor_pixels=view.pixel(config['ground_points_m'],view.calibration_frame[::-1])/size
    if not (anchor_pixels[0,0]<anchor_pixels[1,0] and anchor_pixels[3,0]<anchor_pixels[2,0]
            and min(anchor_pixels[:2,1])>max(anchor_pixels[2:,1])):
        raise ValueError('Unexpected anchor orientation or order')
    candidate=dict(config,image_points=anchor_pixels.tolist())
    values=[]
    print('cm                 median       p95       max')
    for name,cfg in [('old',config),('candidate',candidate)]:
        v=GroundView(cfg)
        errors=np.linalg.norm((v.project(P)-G)*100.,axis=1)
        if not np.isfinite(errors).all():
            raise ValueError('Invalid projection')
        for split,ids in [('fit',fit),('test',~fit)]:
            stats=np.percentile(errors[ids],[50,95,100])
            print('%-17s %6.2f    %6.2f    %6.2f'%((name+' '+split,)+tuple(stats)))
            values.append(stats[1])
    return candidate,values


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv',type=Path)
    p.add_argument('--config',type=Path,default=ROOT/'models'/'camera_v4'/'camera_ground.json')
    p.add_argument('--new',type=Path,help='Optional separate candidate file. Never overwrites an existing path.')
    args=p.parse_args()
    try:
        config=json.loads(args.config.read_text(encoding='utf-8-sig'))
        candidate,vals=calibrate(config,args.csv)
        if max(vals[-2:])>2. or vals[-1]>vals[1]+.05:
            raise ValueError('Candidate failed the 2 cm check or test p95 worsened by more than 0.05 cm. No file written.')
        if args.new:
            with args.new.open('x',encoding='utf-8') as f:
                json.dump(candidate,f,indent=2,ensure_ascii=False,allow_nan=False)
            print('New candidate',args.new,'Review in preview mode.')
    except (KeyError, ValueError, OSError, cv2.error, np.linalg.LinAlgError) as exc:
        p.error(str(exc))
