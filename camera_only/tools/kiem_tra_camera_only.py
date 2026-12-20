"""Inspect JetRacer camera-only recordings and floor control points. No ROS or motors."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys
import zipfile


def summarize(folder, bundle=None):
    records = folder / 'decisions.jsonl'
    counts, snapshots = Counter(), set()
    ages, edges, missing, invalid = [], [], 0, 0
    decision_gaps = {True: [], False: []}
    previous_decision, saved_image = None, False
    prev = None
    with records.open(encoding='utf-8-sig') as stream:
        for i, line in enumerate(stream, 1):
            try:
                row = json.loads(line)
            except ValueError:
                print('Invalid JSON line', i)
                invalid += 1
                continue
            ages.append(float(row['age_s']))
            # Approximate output timing from the receive clock and the rounded
            # processing age. t_s alone is the start of the control iteration.
            received = row.get('received_monotonic_ns')
            current = received/1e9 + ages[-1] if received is not None else None
            if current is not None and previous_decision is not None and current >= previous_decision:
                decision_gaps[saved_image].append(current - previous_decision)
            previous_decision = current
            saved_image = bool(row.get('stop_image') or row.get('event_image'))
            a = row['speed'] > 0
            if prev is True and not a:
                edges.append(row['frame'])
            prev = a
            for name, item in ((row.get('variant', 'A'), row), ('A', row.get('shadow_a')),
                               ('B', row.get('shadow_b')), ('clean_prev', row.get('shadow_clean_prev')),
                               ('clean_r2', row.get('shadow_clean_r2')),
                               ('clean_r3', row.get('shadow_clean_r3'))):
                if item is None:
                    continue
                state = item['status']
                direction = item.get('branch') or '-'
                diag = item.get('perception') or {}
                counts[(name, state, direction)] += 1
                if state == 'branch_unseen':
                    d = diag.get('branch_clear_m')
                    if d == 0:
                        counts[(name, 'branch_zero', direction)] += 1
                    band = 'unknown' if d is None else '<24' if d < .24 else '24-<43' if d < .43 else '>=43'
                    counts[(name, 'branch_cm', direction, band, diag.get('stop_reason', '?'))] += 1
            if row.get('snapshot_skipped'):
                counts[('skipped',row['snapshot_skipped'])] += 1
            if row.get('short_turn_disagreement'):
                counts[('comparison', 'short_turn_disagreement')] += 1
            previous = row.get('shadow_clean_r3') or row.get('shadow_clean_r2') or row.get('shadow_clean_prev')
            if previous and a != (previous['speed'] > 0):
                counts[('comparison', 'clean_go_previous_stop' if a else 'clean_stop_previous_go')] += 1
            b = row.get('shadow_b')
            if b and a != (b['speed'] > 0):
                counts[('AB', 'A_go_B_stop' if a else 'A_stop_B_go')] += 1
            original = row.get('shadow_a')
            if original and a != (original['speed'] > 0):
                counts[('comparison', 'clean_go_A_stop' if a else 'clean_stop_A_go')] += 1
            for key in ('stop_image','stop_mask','event_image','event_mask'):
                if row.get(key):
                    path = folder / Path(row[key]).name
                    if path.is_file():
                        snapshots.add(path)
                    else:
                        missing += 1
    if not ages:
        raise ValueError('No valid decisions')
    ages.sort()
    print('Frames', len(ages), 'invalid', invalid, 'missing images', missing)
    print('Receive-to-decision ms, p50/p95/max', [round(1000*ages[round(q*(len(ages)-1))]) for q in (.5,.95,1)])
    print('Outside age gate', sum(not 0. <= a <= .55 for a in ages))
    for saved, gaps in decision_gaps.items():
        if gaps:
            gaps.sort()
            print('Approx. decision gap ms after', 'snapshot' if saved else 'no snapshot',
                  'n', len(gaps), 'p50/p95/max',
                  [round(1000*gaps[round(q*(len(gaps)-1))]) for q in (.5,.95,1)])
    print('Primary proposed go -> stop', len(edges), 'first frame IDs', edges[:12])
    for key in sorted(counts):
        print(*key, counts[key])
    if bundle:
        files = {records, *snapshots}
        files.update(folder.glob('stop_*.jpg'))
        files.update(folder / name for name in ['motor.log','camera_ground.json','grid.png'])
        with zipfile.ZipFile(str(bundle), 'x', compression=zipfile.ZIP_DEFLATED) as out:
            for path in sorted(files):
                if path.is_file() and not path.is_symlink():
                    out.write(str(path), path.name)
        print('Saved', bundle)


def ground_check(config, points):
    import cv2
    import numpy as np
    models = Path(__file__).resolve().parents[1]/'jetson/models/camera_v4'
    sys.path.insert(0, str(models))
    from lane_control import GroundView
    v = GroundView(json.loads(config.read_text(encoding='utf-8-sig')))
    with points.open(encoding='utf-8-sig', newline='') as f:
        rows = [r for r in csv.DictReader(f) if r['u_px'] or r['v_px']]
    if not rows or {r['set'] for r in rows} != {'fit','test'}:
        raise ValueError('Provide visible markers in both fit and test sets')
    uv = np.float32([[float(r['u_px']),float(r['v_px'])] for r in rows]) / np.float32(v.calibration_frame)
    xy = np.float32([[float(r['x_cm']),float(r['y_cm'])] for r in rows]) / 100
    test = np.array([r['set']=='test' for r in rows])
    if (not np.all((uv >= 0) & (uv < 1)) or not np.isfinite(xy).all()
            or len(np.unique(xy,axis=0)) < len(xy) or len(np.unique(uv,axis=0)) < len(uv)
            or test.sum()<3 or (~test).sum()<6):
        raise ValueError('Need >=6 distinct fit points, >=3 independent test points and valid pixels')
    rectified = v.rectify_points(uv)
    H, _ = cv2.findHomography(rectified[~test], xy[~test], method=0)
    if H is None or not np.isfinite(H).all() or np.linalg.matrix_rank(H) != 3:
        raise ValueError('Invalid grid geometry')
    predictions = {'current': v.project(uv), 'fit': cv2.perspectiveTransform(rectified[None],H)[0]}
    for name, predicted in predictions.items():
        err = (predicted-xy)*100
        dist = np.linalg.norm(err[test],axis=1)
        print(name,'holdout cm p50/p95/max',np.round([np.median(dist),np.percentile(dist,95),max(dist)],2))
        for p,e in zip(xy[test]*100,err[test]):
            print('  x={:+.0f} y={:.0f}  dx={:+.2f} dy={:+.2f}'.format(*p,*e))
    print('No config written. Verify the measured near field and the camera mount.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path,help='Folder containing decisions.jsonl or camera_ground.json')
    p.add_argument('--bundle',type=Path,help='Create a new local zip with logs and snapshots')
    p.add_argument('--points',type=Path,help='CSV with x_cm,y_cm,u_px,v_px,set')
    p.add_argument('--config',type=Path,help='Path to original ground configuration')
    args=p.parse_args()
    if args.points:
        if args.bundle:
            p.error('Use --points separately from --bundle')
        ground_check(args.config or args.folder/'camera_ground.json', args.points)
    else:
        summarize(args.folder,args.bundle)


if __name__=='__main__':
    main()
