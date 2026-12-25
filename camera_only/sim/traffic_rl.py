"""Train a model-fusion policy and score continuous signalized trials."""
from collections import Counter
import argparse
import json
import math
from pathlib import Path
import cv2
import numpy as np

from .course import Trial, HERE
from .registration import Registration
from .traffic_world import TrafficWorld, direction, STOP
from .vehicle_models import Models, Fusion, MODELS

PARENT = HERE/'runs/jet5-continuous-03/policy.json'
PRIOR = [.105,.055,.50,.94]


def run(world,odom,nets,weights,spec,full=False,conflict=False,writer=None):
    world.spawn(spec, conflict)
    d = Fusion(odom,weights,spec.track,len(world.centers),nets)
    cache = {}
    while world.reason=='running':
        # The accelerated renderer only skips RGB for steps where no model
        # or sign/traffic check consumes it. Score runs use full camera feedback.
        need = d.request()
        rgb = None
        if full or need or writer:
            if d.waited and abs(world.speed)<1e-10:
                key = (d.i,tuple(world.phase(i,world.t) for i in world.controls))
                if key not in cache:
                    cache[key] = world.image()
                rgb = cache[key]
            else:
                rgb = world.image()
        if not d.waited:
            gray = (cv2.cvtColor(rgb[110::2,2::2],cv2.COLOR_RGB2GRAY)
                    if full else odom.floor(world.xy,world.yaw))
            odom.correct(gray,weights['continuous'][2])
            # Always recompute projection after the visual pose update.
            if d.request() and rgb is None:
                rgb = world.image()
        steer,gas,stage = d.act(rgb)
        if writer:
            writer(world,rgb,steer,gas,stage,d)
        if d.stalled:
            world.reason='unreadable'
            break
        world.step(steer,gas)
        odom.advance(steer,gas)
        if world.rear_blocked:
            world.reason='blocked'
        if d.denied and abs(world.speed)<.005:
            world.reason='no_entry_stop'
            break
        if d.counts['wait_steps']>350:
            world.reason='light_timeout'
            break
    labels = [r['label'] for r in d.readings]
    decisions = {e['junction']:e['ban'] for e in d.events if e['event'] in ('release','veto')}
    bans = {i:c['ban'] for i,c in world.controls.items()}
    matches = sum(decisions.get(i)==label for i,label in bans.items())
    wrong = sum(a!=b for a,b in zip(labels,world.labels))
    complete = (world.reason=='completed' and labels==world.labels and
                len(world.stop_checks)==len(world.controls))
    stop_gap = -float(np.max((world.front()-world.centers[1])@direction(world.headings[1])))-STOP
    safe_stop = (conflict and world.reason=='no_entry_stop' and d.i==1 and d.ban==bans[1]
                 and not world.stop_checks and stop_gap>0 and not wrong)
    success = safe_stop if conflict else complete
    clean = (success and not world.contacts and not world.violations and not world.collisions and
             not world.banned_crossings and (conflict or matches==len(bans)))
    score = (10*world.crossed+12*success+6*clean+2*matches-5*min(3,world.contacts)-
             18*(len(world.violations)+len(world.banned_crossings)+wrong+world.collisions)
             -20*world.peak-250*world.err/max(1,world.steps)-.025*world.t-1.5*world.reverse_m)
    return dict(track=spec.track,seed=spec.seed,effect=spec.effect,clean=bool(clean),completed=complete,
                conflict=conflict,safe_stop=bool(safe_stop),gap_m=round(stop_gap,3) if conflict else None,
                reason=world.reason,contacts=world.contacts,collisions=world.collisions,
                wrong=wrong,violations=world.violations,banned_entries=world.banned_crossings,
                expected=world.labels,readings=d.readings,events=d.events,bans=bans,ban_matches=matches,
                checks=world.stop_checks,counts=dict(d.counts),return_score=float(score),
                peak_m=round(world.peak,4),crossed=world.crossed,steps=world.steps,
                time_s=round(world.t,2),reverse_m=round(float(world.reverse_m),3))


def summarize(rows):
    counts=Counter()
    for row in rows:
        counts.update(row['counts'])
    return dict(n=len(rows),clean=sum(r['clean'] for r in rows),
                completed=sum(r['completed'] for r in rows),safe_stop=sum(r['safe_stop'] for r in rows),
                passed=sum(r['crossed'] for r in rows),violations=sum(len(r['violations']) for r in rows),
                forbidden=sum(len(r['banned_entries']) for r in rows),
                wrong=sum(r['wrong'] for r in rows),contacts=sum(r['contacts'] for r in rows),
                collisions=sum(r['collisions'] for r in rows),checks=sum(len(r['checks']) for r in rows),
                matches=sum(r['ban_matches'] for r in rows),steps=sum(r['steps'] for r in rows),
                sources=dict(Counter(a['source'] for r in rows for a in r['readings'])),
                signals=dict(Counter(e['source'] for r in rows for e in r['events'] if e['event']=='release')),
                waited=sum(any(e['event']=='wait' for e in r['events']) for r in rows),
                mean=float(np.mean([r['return_score'] for r in rows])),counts=dict(counts))


def setup(track):
    w = TrafficWorld(track)
    return w,Registration(w)


def train(folder,nets):
    parent = json.loads(PARENT.read_text())
    rng = np.random.default_rng(9127)
    folder.mkdir(parents=True,exist_ok=False)
    sims = {k:setup(k) for k in ('svg','1.80')}
    mean=np.array(PRIOR)
    sigma=np.array([.065,.033,.16,.055])
    best=mean.copy()
    with (folder/'search.jsonl').open('x') as log:
        for gen in range(4):
            population = np.clip(rng.normal(mean,sigma,(5,4)),[.035,.01,.23,.85],[.25,.14,.8,1.04])
            population[0]=best
            track='svg' if gen!=2 else '1.80'
            scores=[]
            for params in population:
                spec=Trial(3400+gen,track,'combined')
                row=run(*sims[track],nets,dict(parent,fusion=params.tolist()),spec)
                score=row['return_score']
                scores.append(score)
                log.write(json.dumps(dict(gen=gen,params=params.tolist(),row=row))+'\n')
                log.flush()
            winners=population[np.argsort(scores)[::-1][:2]]
            best=winners[0]
            mean=.25*mean+.75*winners.mean(0)
            sigma=.45*sigma+.55*winners.std(0)
            print(gen,np.round(scores,3),np.round(best,4),flush=True)
    runs=[]
    for params in [PRIOR,mean.tolist(),best.tolist()]:
        rows=[run(*sims[key],nets,dict(parent,fusion=params),Trial(4500+i,key),conflict=i==2)
              for i,key in enumerate(('svg','1.80','svg'))]
        runs.append(dict(params=params,summary=summarize(rows),rows=rows))
        print(params,runs[-1]['summary'],flush=True)
    (folder/'validation.json').write_text(json.dumps(runs,indent=2))
    picked=max(runs,key=lambda v:(v['summary']['clean'],v['summary']['mean']))
    weights=dict(parent,fusion=picked['params'],model_hashes=nets.hashes,
                 fusion_fields=['lane_weight','curve_weight','arrow_threshold','stop_range_m'])
    (folder/'policy.json').write_text(json.dumps(weights,indent=2))


def evaluate(args,nets):
    policy=json.loads((args.out/'policy.json').read_text())
    assert policy['model_hashes']==nets.hashes
    w,o=setup(args.track)
    rows=[]
    with (args.out/(args.tag+'.jsonl')).open('x') as log:
        for i in range(args.count):
            effect = ('control','glare','bias','slip','combined','combined')[i%6]
            trial = Trial(args.seed+i,args.track,effect)
            row=run(w,o,nets,policy,trial,full=not args.fast,conflict=args.conflict)
            print(row['seed'],row['reason'],row['clean'],row['checks'],row['events'],flush=True)
            log.write(json.dumps(row)+'\n')
            log.flush()
            rows.append(row)
    summary=summarize(rows)
    print(summary)
    (args.out/(args.tag+'.json')).write_text(json.dumps(dict(
        full_rgb=not args.fast,summary=summary,rows=rows),indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['train','evaluate'])
    p.add_argument('out',type=Path)
    p.add_argument('--models',type=Path,default=MODELS)
    p.add_argument('--track',default='svg')
    p.add_argument('--tag',default='test')
    p.add_argument('--seed',type=int,default=30500)
    p.add_argument('--count',type=int,default=6)
    p.add_argument('--fast',action='store_true')
    p.add_argument('--conflict',action='store_true')
    args=p.parse_args()
    cv2.setNumThreads(1)
    nets=Models(args.models)
    if args.mode=='train':
        train(args.out,nets)
    else:
        evaluate(args,nets)
