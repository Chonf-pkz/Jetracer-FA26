"""CEM over map tracking gains; sign decoding and reverse Q remain frozen."""
import argparse
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from .course import BASE, World, Trial
from .registration import Registration
from .continuous import episode

INITIAL = [.21,.17,.70,.65,.54,.45]
PRIOR = [.175,.13,.98,.68,.5,.426]
EFFECTS = ['control','bias','slip','glare','combined']


def run_batch(worlds, specs, weights, gains, full=False, log=None):
    records = []
    for spec in specs:
        if spec.track not in worlds:
            world = World(spec.track)
            worlds[spec.track] = (world,Registration(world))
        row = episode(*worlds[spec.track],spec,weights,gains,full=full)
        records.append(row)
        if log:
            log.write(json.dumps(row)+'\n')
            log.flush()
    return records


def stats(rows):
    return dict(n=len(rows),clean=sum(r['clean'] for r in rows),
                completed=sum(r['completed'] for r in rows),
                signs=sum(len(r['read']) for r in rows),expected=sum(len(r['expected']) for r in rows),
                crossed=sum(r['crossed'] for r in rows),wrong=sum(r['wrong'] for r in rows),
                contacts=sum(r['contacts'] for r in rows),collisions=sum(r['collisions'] for r in rows),
                steps=sum(r['steps'] for r in rows),reversed=sum(r['reverse_m']>0 for r in rows),
                reasons=dict(Counter(r['reason'] for r in rows)),
                avg_return=round(float(np.mean([r['score'] for r in rows])),4))


def train(out):
    out.mkdir(parents=True,exist_ok=False)
    weights = json.loads(BASE.read_text())
    rng = np.random.default_rng(512)
    worlds = {}
    mean = np.array(PRIOR)
    sigma = np.array([.03,.035,.12,.065,.065,.014])
    lower = [.135,.075,.55,.52,.39,.399]
    upper = [.238,.205,1.,.78,.65,.46]
    champion = mean.copy()
    with (out/'train.jsonl').open('x') as log:
        for gen in range(5):
            # Matched perturbations within each population, new seeds every round.
            specs = [Trial(6000+gen*10+i,key,e) for i,(key,e) in enumerate(
                [('svg','combined'),('1.80','combined'),('1.80','bias' if gen%2 else 'slip'),
                 ('1.80','combined')])]
            batch = np.clip(rng.normal(mean,sigma,(8,6)),lower,upper)
            batch[0] = champion
            batch[1] = INITIAL if not gen else mean
            scores = []
            for gains in batch:
                records = run_batch(worlds,specs,weights,gains)
                stats_row = stats(records)
                score = stats_row['avg_return']
                log.write(json.dumps(dict(gen=gen, gains=gains.tolist(),stats=stats_row,episodes=records))+'\n')
                log.flush()
                scores.append(score)
            elite = batch[np.argsort(scores)[::-1][:3]]
            champion = elite[0]
            mean = .25*mean+.75*elite.mean(0)
            sigma = .3*sigma+.7*elite.std(0)
            print(gen, np.round(scores,2), np.round(champion,4),flush=True)
    validation = [Trial(6800+i, 'svg' if i%3==0 else '1.80') for i in range(9)]
    results = []
    for gains in [INITIAL,PRIOR,mean,champion]:
        rows = run_batch(worlds,validation,weights,gains)
        results.append(dict(params=list(gains),stats=stats(rows),rows=rows))
        print(results[-1]['stats'],flush=True)
    (out/'selection.json').write_text(json.dumps(results,indent=2))
    selected = max(results[1:],key=lambda r:(r['stats']['clean'],r['stats']['avg_return']))
    weights.update(continuous=selected['params'],source=str(BASE.name),training_seed=512,
                   fields=['lookahead_m','latency_s','registration_gain','cruise','bend','radius_m'])
    (out/'policy.json').write_text(json.dumps(weights,indent=2))


def refine(out, previous):
    """Continue from the final learned elite mean and evaluate on fresh seeds."""
    weights = json.loads((previous/'policy.json').read_text())
    parents = json.loads((previous/'selection.json').read_text())
    mean = np.array(parents[2]['params'])
    sigma = np.array([.014,.018,.045,.032,.028,.006])
    rng = np.random.default_rng(753)
    out.mkdir(parents=True, exist_ok=False)
    worlds = {}
    champion = mean.copy()
    with (out/'train.jsonl').open('x') as log:
        for gen in range(3):
            specs = [Trial(7700+gen*10+i,key,'combined') for i,key in enumerate(('svg','1.80','1.80'))]
            batch = np.clip(rng.normal(mean,sigma,(6,6)),[.135,.075,.65,.52,.39,.40],
                            [.21,.175,1.,.77,.63,.44])
            batch[0] = champion
            scores = []
            for gains in batch:
                rows = run_batch(worlds,specs,weights,gains)
                summary = stats(rows)
                log.write(json.dumps(dict(gen=gen,gains=gains.tolist(),stats=summary,episodes=rows))+'\n')
                log.flush()
                scores.append(summary['avg_return'])
            elite = batch[np.argsort(scores)[::-1][:2]]
            champion = elite[0]
            mean = .25*mean+.75*elite.mean(0)
            sigma = .4*sigma+.6*elite.std(0)
            print(gen,np.round(scores,3),np.round(champion,4),flush=True)
    results = []
    validation = [Trial(8500+i,'svg' if i%2==0 else '1.80') for i in range(8)]
    for gains in [INITIAL,parents[2]['params'],mean,champion]:
        rows = run_batch(worlds,validation,weights,gains)
        results.append(dict(params=list(gains),stats=stats(rows),rows=rows))
        print(results[-1]['stats'],flush=True)
    selected = max(results[1:],key=lambda r:(r['stats']['clean'],r['stats']['avg_return']))
    (out/'selection.json').write_text(json.dumps(results,indent=2))
    weights.update(continuous=selected['params'],parent_run=previous.name,refine_seed=753)
    (out/'policy.json').write_text(json.dumps(weights,indent=2))


def evaluate(out, track, seed, count, tag, full, baseline):
    weights = json.loads((out/'policy.json').read_text())
    gains = INITIAL if baseline else weights['continuous']
    specs = [Trial(seed+i,track,EFFECTS[i%5]) for i in range(count)]
    with (out/(tag+'.jsonl')).open('x') as log:
        rows = run_batch({},specs,weights,gains,full,log)
    summary = dict(total=stats(rows),effects={e:stats([r for r in rows if r['effect']==e])
                   for e in EFFECTS if any(r['effect']==e for r in rows)},full_rgb=full,
                   gains=gains,rows=rows)
    (out/(tag+'.json')).write_text(json.dumps(summary,indent=2))
    print(summary['total'])


if __name__=='__main__':
    cv2.setNumThreads(1)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('train','evaluate','refine'))
    parser.add_argument('--previous',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--track',default='svg')
    parser.add_argument('--seed',type=int,default=15100)
    parser.add_argument('--count',type=int,default=20)
    parser.add_argument('--tag',default='eval')
    parser.add_argument('--full',action='store_true')
    parser.add_argument('--baseline',action='store_true')
    args = parser.parse_args()
    if args.mode=='train':
        train(args.out)
    elif args.mode=='refine':
        if not args.previous:
            parser.error('--previous is required for refinement')
        refine(args.out,args.previous)
    else:
        evaluate(args.out,args.track,args.seed,args.count,args.tag,args.full,args.baseline)
