"""Summarize a saved R5 trial without a motor or a vision model."""
import argparse
from collections import Counter,defaultdict
import json
from pathlib import Path

def review(folder):
    phases=Counter()
    stops=Counter()
    groups=defaultdict(list)
    total=stale=armed=go=shadow=errors=0
    max_command = None
    at_half = sent = reverse = 0
    ceilings = Counter()
    resets = []
    eligible = 0
    cruise_blockers = Counter()
    rechecked = []
    with (folder/'decisions.jsonl').open(encoding='utf-8-sig') as f:
        for line in f:
            try:
                r=json.loads(line)
            except ValueError:
                errors+=1
                continue
            if r.get('planner_revision')!=5:
                continue
            total+=1
            armed+=bool(r.get('armed'))
            valid=not r.get('stale',False)
            stale+=not valid
            moving=valid and r.get('speed',0)>0.
            go+=moving
            phases[r['status']]+=1
            if not moving:
                stops[r['status'] if valid else 'stale']+=1
            if 'shadow_clean' in r:
                shadow+=bool(valid and r['shadow_clean']['speed']>0.)
            perception = r.get('perception',{})
            eligible += bool(valid and perception.get('cruise_eligible'))
            cruise_blockers.update(perception.get('cruise_blockers', ()))
            ceilings[r.get('requested_speed_mps')] += 1
            if perception.get('operator_reset'):
                resets.append(r['frame'])
            packet = r.get('motor_packet')
            if valid and r.get('armed') and packet:
                max_command = packet[0] if max_command is None else max(max_command,packet[0])
                at_half += packet[0] == .50
                sent += packet[0] > 0
                reverse += packet[0] < 0
            info=perception.get('turn',{})
            if valid and info.get('entry_reconfirmed'):
                rechecked.append(r['frame'])
            if info.get('side') or r['status']=='exit_confirmed':
                groups[info['id']].append((r['frame'],r['status'],info,valid))
    if not total:
        raise ValueError('No planner_revision=5 rows in this folder')
    print('rows',total,'armed',armed,'valid go proposals',go,'V4 positive if present',shadow,
          'stale',stale,'unreadable',errors)
    print('states',dict(phases))
    print('stops',dict(stops))
    print('requested ceilings',dict(ceilings),'forward packets',sent,'reverse packets',reverse,'manual resets',resets)
    print('maximum bridge packet m/s',max_command,'frames at 0.50',at_half,
          'eligible cruise frames',eligible)
    if cruise_blockers:
        print('cruise blockers',dict(cruise_blockers))
    if rechecked:
        print('entry reconfirmed frames',rechecked)
    for key in sorted(groups):
        seq=groups[key]
        last=seq[-1][2]
        confirmed=any(status=='exit_confirmed' and fresh for _,status,_,fresh in seq)
        print('turn %d  frames %d..%d  side %+d  %s  model %.1f  visual %.1f  flow %d  min/max inliers %d/%d  exit %s  last %s'%(
            key,seq[0][0],seq[-1][0],seq[0][2]['side'],last.get('source'),last['predicted_deg'],
            last['visual_deg'],last['flow_count'],min(v[2]['inliers'] for v in seq),
            max(v[2]['inliers'] for v in seq),confirmed,last.get('fault') or seq[-1][1]))
    print('Exit = software decision only. Confirm the rear axle and tail with external video.')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    review(p.parse_args().folder)
