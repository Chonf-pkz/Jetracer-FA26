"""Replay sampled camera frames and align the reference ROS steering commands."""

import argparse
from bisect import bisect_right
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np


root = Path(__file__).resolve().parent
models = root.parent/'jetson/models/camera_v4'
sys.path.insert(0,str(models))
from lane_control import LaneController
from navigation_preview import lane_target


def commands_at(source):
    with (source/'cmd_vel.csv').open(newline='') as stream:
        commands = [(int(row['t_ns']), float(row['linear']), float(row['angular']))
                    for row in csv.DictReader(stream)]
    return [row[0] for row in commands], commands


def steer_sign(steering, deadzone=.09):
    return 0 if abs(steering) <= deadzone else (-1 if steering < 0 else 1)


def analyze(rows):
    moving = [row for row in rows if row['manual_speed'] > .01]
    turns = [row for row in moving if row['manual_steer'] != 0]
    supported = [row for row in moving if row['speed'] > 0]
    matches = sum(steer_sign(row['steering']) == steer_sign(row['manual_steer']) for row in supported)
    direction_only = sum(steer_sign(row['steering']) == steer_sign(row['manual_steer']) for row in turns)
    return {
        'frames': len(rows), 'moving_reference': len(moving),
        'manual_turn_frames': len(turns), 'old_target_on_forward': sum(row['old_target'] for row in moving),
        'moving_proposals_on_forward': len(supported),
        'proposal_direction_matches_reference': matches,
        'manual_turn_direction_matches': direction_only,
        'states': Counter(row['status'] for row in rows),
        'route_actions': Counter(row['status']+'/'+str(row['branch']) for row in rows
                                 if row['status'] in ('no_entry_detour','select_branch')),
    }


def replay(source, windows):
    config = json.loads((models/'camera_ground.json').read_text(encoding='utf-8-sig'))
    controller = LaneController(config)
    times, cmds = commands_at(source)
    rows = []
    with (source/'inference.jsonl').open() as input_file:
        for line in input_file:
            row = json.loads(line)
            t_ns, t = int(row['t_ns']), float(row['t_s'])
            frame = cv2.imread(str(source/row['image']))
            mask = cv2.imread(str(source/'masks'/Path(row['image']).with_suffix('.png')))
            assert frame is not None and mask is not None
            raw, refined = mask[:, :, 0] > 0, mask[:, :, 1] > 0
            decision = controller.step(frame, raw, refined, row['signs'], t)
            index = bisect_right(times, t_ns)-1
            ref_speed, ref_steer = cmds[index][1:] if index >= 0 else (0., 0.)
            previous = lane_target(refined)
            rows.append(dict(t=t, image=row['image'], manual_speed=ref_speed, manual_steer=-ref_steer,
                             old_target=previous is not None, active_rule=controller.junction.rule,
                             **decision._asdict()))
    result = analyze(rows)
    result['windows'] = {name: analyze([row for row in rows if start <= row['t'] <= end])
                         for name,start,end in windows}
    print(source.name, json.dumps(result, indent=2))
    with (source/'replay_evaluation.json').open('w') as output:
        json.dump(result, output, indent=2)
    with (source/'replay_decisions.jsonl').open('w') as output:
        output.writelines(json.dumps(row)+'\n' for row in rows)


def compare(sources):
    """Same cached inputs for both controllers. Never overwrite the reference decisions."""
    cfg = json.loads((models/'camera_ground.json').read_text(encoding='utf-8-sig'))
    cv2.setNumThreads(1)
    results = {}
    for source in sources:
        times, cmds = commands_at(source)
        controllers = {key: LaneController(cfg, speed=.12, variant=key)
                       for key in ('A', 'filter', 'B', 'clean_prev', 'clean_r2', 'clean_r3', 'clean')}
        samples = {k: [] for k in controllers}
        lines = (source/'inference.jsonl').read_text().splitlines()
        reference = (source/'replay_decisions.jsonl').read_text().splitlines()
        if len(lines) != len(reference) or not lines:
            raise ValueError('Expected original decisions for every frame')
        for line, baseline in zip(lines, reference):
            row, old = json.loads(line), json.loads(baseline)
            t_ns, t = int(row['t_ns']), float(row['t_s'])
            frame = cv2.imread(str(source/row['image']))
            mask = cv2.imread(str(source/'masks'/Path(row['image']).with_suffix('.png')))
            raw, refined = mask[:,:,0] > 0, mask[:,:,1] > 0
            index = bisect_right(times, t_ns)-1
            speed, steer = cmds[index][1:] if index >= 0 else (0., 0.)
            for key, ctrl in controllers.items():
                dec = ctrl.step(frame, raw, refined, row['signs'], t)
                if key == 'A' and (row['image'] != old['image'] or dec.status != old['status']
                                   or dec.branch != old['branch'] or abs(dec.steering-old['steering']) > 1e-6
                                   or (dec.speed > 0) != (old['speed'] > 0)):
                    raise AssertionError('Reference changed at ' + row['image'])
                diag = ctrl.diagnostics
                samples[key].append(dict(image=row['image'], t=t, manual_speed=speed,
                                         manual_steer=-steer, old_target=old['old_target'],
                                         status=dec.status, branch=dec.branch, steering=dec.steering,
                                         speed=dec.speed, reason=diag.get('stop_reason'),
                                         best=diag['best_clear']['clear_m'],
                                         committed=diag['committed']))
        result = {}
        for key, rows in samples.items():
            stats = analyze(rows)
            fwd = [r for r in rows if r['manual_speed'] > .01]
            stats['direction_table'] = Counter(
                ('L' if r['manual_steer'] < 0 else 'R' if r['manual_steer'] > 0 else 'S') + '/' +
                (('L','S','R')[1+steer_sign(r['steering'])] if r['speed'] else 'stop') for r in fwd)
            stats['right_unseen'] = sum(r['status']=='branch_unseen' and r['branch']=='right' for r in rows)
            stats['right_zero'] = sum(r['status']=='branch_unseen' and r['branch']=='right' and r['best']==0 for r in rows)
            stats['opposite_on_turn'] = sum(r['manual_steer'] * steer_sign(r['steering']) < 0 for r in fwd)
            stats['turn_on_straight'] = sum(r['manual_steer'] == 0 and abs(r['steering']) > .09 for r in fwd)
            stats['go_to_stop'] = sum(a['manual_speed'] > .01 and b['manual_speed'] > .01
                                      and a['speed'] > 0 and b['speed'] == 0 and b['t']-a['t'] < .35
                                      for a,b in zip(rows,rows[1:]))
            stats['stop_reason'] = Counter(r['status']+'/'+r['reason'] for r in rows if not r['speed'])
            stats['branch_below_24'] = Counter(r['branch'] for r in rows if r['status']=='branch_unseen' and r['best'] < .24)
            stats['lane_below_24'] = sum(r['status']=='lane_unseen' and r['best'] < .24 for r in rows)
            stats['zero_best'] = sum(r['status'] in ('lane_unseen','branch_unseen') and r['best']==0 for r in rows)
            stats['committed_then_unseen'] = sum(r['status']=='branch_unseen' and r['committed'] for r in rows)
            result[key] = stats
            print(source.name, key, {m:stats[m] for m in ('moving_proposals_on_forward',
                  'manual_turn_direction_matches','opposite_on_turn','turn_on_straight','go_to_stop',
                  'states','stop_reason','branch_below_24','lane_below_24','zero_best')}, flush=True)
        results[source.name] = result
    (root/'ab_metrics.json').write_text(json.dumps(results, indent=2), encoding='utf8')


def compare_record(archive):
    """Isolate the mask change at saved frames. Never interpolate unsaved images."""
    import zipfile
    from unittest.mock import patch
    import lane_control
    from lane_control import Junction
    report = []
    with zipfile.ZipFile(str(archive)) as z:
        cfg = json.loads(z.read('camera_ground.json'))
        rows = [json.loads(line) for line in z.read('decisions.jsonl').splitlines()]
        revision = rows[0].get('filter_revision', 1)
        baseline = {4: 'clean', 3: 'clean_r3'}.get(rows[0].get('planner_revision'), 'clean_r2' if revision == 2 else 'clean_prev')
        controllers = {key: LaneController(cfg, speed=.12, variant=key)
                       for key in ('A', 'clean_prev', 'clean_r2', 'clean_r3', 'clean')}

        if revision == 2:
            controllers['clean_r3_pc'] = LaneController(cfg, speed=.12, variant='clean_r3')

        def image(name):
            buf = np.frombuffer(z.read(name),np.uint8)
            f = cv2.imdecode(buf,cv2.IMREAD_COLOR)
            if f is None or f.shape[1::-1] != tuple(cfg['frame_size']):
                raise ValueError('Bad recording image: '+name)
            return f

        detour = None
        last, paired, committed, previous = 0., None, None, None
        for r in rows:
            t = r['t_s']
            if previous is not None and not 0 <= t-previous <= .9:
                last, paired, committed = 0., None, None
                detour = None
            if not r['rule'] or r['rule'][0] != 'no_entry':
                detour = None
            diag = r['perception']
            if not diag['committed']:
                committed = None
            elif committed is None:
                committed = previous if previous is not None else t
            key = 'stop' if 'stop_image' in r else 'event' if 'event_image' in r else None
            if key:
                frame = image(r[key+'_image'])
                mask = image(r[key+'_mask'])
                raw, ref = mask[:,:,0]>0, mask[:,:,1]>0
                sample = dict(frame=r['frame'], image=r[key+'_image'], status=r['status'],
                              direction=r['branch'], speed=r['speed'],
                              clear_m=diag['best_clear']['clear_m'], blocker=diag.get('blocker'),
                              reason=diag.get('stop_reason'))
                for variant,c in controllers.items():
                    # Hold sign/commit state fixed to separate geometry from skipped frames.
                    c.junction = Junction()
                    c.junction.rule = tuple(r['rule']) if r['rule'] else None
                    c.junction.last_sign = t
                    c.junction.committed = committed if c.junction.rule else None
                    c.previous_time, c.last, c.last_boundary = previous, last, paired
                    c.detour_branch = detour
                    if (revision == 2 and variant in ('clean_r2', 'clean_r3')) or (revision == 3 and variant == 'clean'):
                        # Both planners use the recorded colour filter. Preserve its
                        # diagnostics for the weak-turn guard and use the exact R mask.
                        real_support = lane_control.orange_support
                        saved_support = (mask[::2,::2,2] > 0).astype(np.uint8)
                        def use_recorded_support(*args, **kwargs):
                            calculated = real_support(*args, **kwargs)
                            sample['mask_diff_pixels'] = int(np.count_nonzero(calculated != saved_support))
                            return saved_support
                        with patch.object(lane_control, 'orange_support', use_recorded_support):
                            d = c.step(frame,raw,ref,None,t)
                    else:
                        d = c.step(frame,raw,ref,None,t)
                    info = c.diagnostics
                    sample[variant] = dict(status=d.status, branch=d.branch,
                        steering=round(d.steering,4), speed=d.speed,
                        selected_m=round(d.clearance,3), clear_m=info['best_clear']['clear_m'],
                        blocker=info.get('blocker'), removed=info['removed'],
                        reason=info.get('stop_reason'))
                if r.get('variant')=='clean':
                    sample['reproduced'] = (sample[baseline]['clear_m']==sample['clear_m']
                                            and sample[baseline]['status']==r['status'])
                report.append(sample)
            if r['speed'] > 0:
                if r['status'] == 'no_entry_detour':
                    detour = {'left': -1, 'straight': 0, 'right': 1}[r['branch']]
                last = r['steering']
                if (diag.get('selected') or {}).get('pairs',0)>=2:
                    paired = t
            elif r['status']=='lane_unseen':
                last *= .7
            previous = t

    stopped = [s for s in report if s['speed']==0]
    stats = dict(archive=archive.name, frames=len(rows), saved=len(report), stops=len(stopped),
                 movement=sum(r['speed']>0 for r in rows),
                 states=Counter(r['status'] for r in rows),
                 reasons=Counter(r['perception'].get('stop_reason') for r in rows if not r['speed']),
                 matching=sum(s.get('reproduced',False) for s in report),
                 baseline=baseline, clearance_matched=sum(s[baseline]['clear_m']==s['clear_m'] for s in report),
                 additional_go=[s['frame'] for s in stopped
                                if s.get('reproduced') and not s[baseline]['speed']
                                and not s.get('clean_r3_pc', s[baseline])['speed'] and s['clean']['speed']>0],
                 zero_before=sum(s['clear_m']==0 for s in stopped),
                 zero_after=sum(s['clean']['clear_m']==0 for s in stopped),
                 released=[s['frame'] for s in stopped if s['clean']['speed']>0],
                 still_stopped=[s['frame'] for s in stopped if not s['clean']['speed']])
    print(json.dumps(stats,indent=2))
    destination = 'record_metrics.json' if revision == 1 else archive.stem + '_metrics.json'
    (root/destination).write_text(json.dumps(dict(summary=stats,samples=report),indent=2),
                                            encoding='utf8')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, nargs='?')
    parser.add_argument('--compare', action='store_true', help='Replay both bags with A, filter only, B, clean_prev, clean_r2, clean_r3 and clean')
    parser.add_argument('--record',type=Path,help='Replay lossless snapshots in a camera-only log ZIP')
    args = parser.parse_args()
    if args.record:
        if args.compare or args.source is not None:
            parser.error('Use --record separately')
        compare_record(args.record)
        sys.exit(0)
    if args.compare:
        sources = sorted((root/'replay').glob('camera_*'))
        if not sources or args.source is not None:
            parser.error('Run --compare without a source, with the two original bags in replay/')
        compare(sources)
        sys.exit(0)
    if args.source is None:
        parser.error('Provide a source or --compare')
    windows = ([('approach_no_entry', 6., 15.), ('outer_repeated_turn', 23., 39.),
                ('signed_junction', 42., 56.)] if '103635' in args.source.name
               else [('outer_repeat_turn_a', 10., 17.), ('outer_repeat_turn_b', 20., 34.)])
    replay(args.source, windows)
