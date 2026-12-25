"""Replay an evaluated episode with model readings. Never issue physical commands."""
import argparse
import json
from pathlib import Path

import cv2

from .course import Trial
from .traffic_rl import setup, run, Models, MODELS
from .replay_continuous import Replay


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('tag')
    p.add_argument('--seed',type=int)
    p.add_argument('--models',type=Path,default=MODELS)
    args=p.parse_args()
    rows=[json.loads(line) for line in (args.out/(args.tag+'.jsonl')).read_text().splitlines()]
    row=next(r for r in rows if args.seed==r['seed']) if args.seed else next(
        r for r in rows if r['clean'] and (r['conflict'] or any(e['event']=='wait' for e in r['events'])))
    nets=Models(args.models)
    policy=json.loads((args.out/'policy.json').read_text())
    w,o=setup(row['track'])
    trial=Trial(row['seed'],row['track'],row['effect'])
    dest=args.out/f"{args.tag}-{row['seed']}.mp4"
    writer=Replay(w,dest)
    try:
        result=run(w,o,nets,policy,trial,full=True,conflict=row['conflict'],writer=writer)
        for key in ('clean','steps','reason','checks','readings','events'):
            assert result[key]==row[key],key
        print(dest,result['steps'],result['events'])
    finally:
        writer.video.release()


if __name__=='__main__':
    cv2.setNumThreads(1)
    main()
