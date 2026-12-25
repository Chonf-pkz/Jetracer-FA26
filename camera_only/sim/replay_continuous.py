"""Create a continuous 10 fps camera and overhead replay from a saved evaluation."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from .course import Trial, World, direction, footprint, HALF
from .continuous import episode
from .registration import Registration


class Replay:
    def __init__(self, world, file):
        self.video = cv2.VideoWriter(str(file),cv2.VideoWriter_fourcc(*'mp4v'),10,(1280,540))
        if not self.video.isOpened():
            raise IOError(file)
        self.map = world.layout.texture[:,:,::-1]
        self.scale = world.sc
        self.base = None

    def __call__(self,w,rgb,steer,gas,stage,d):
        if self.base is None:
            points = np.array([w.start,w.finish,*w.centers])
            mid = (points.min(0)+points.max(0))*.5
            extent = max(np.ptp(points,axis=0))+1.3
            self.offset = mid-extent/2
            self.ratio = 316/extent
            transform = np.column_stack((np.eye(2)*self.ratio/self.scale,-self.offset*self.ratio))
            self.base = cv2.warpAffine(self.map,transform,(316,316))
            for pos in w.signs:
                cv2.circle(self.base,self.xy(pos),4,(245,115,45),-1,cv2.LINE_AA)
        card = np.full((540,1280,3),(32,25,21),np.uint8)
        card[:540,:960] = cv2.resize(rgb[:,:,::-1],(960,540))
        overhead = self.base.copy()
        cv2.polylines(overhead,[np.array([self.xy(p) for p in w.path])],False,(87,223,241),2,cv2.LINE_AA)
        polygon = footprint(w.xy,w.yaw,.215,.035,.18)
        cv2.fillConvexPoly(overhead,np.array([self.xy(p) for p in polygon]),(105,242,150))
        cv2.line(overhead,self.xy(w.xy),self.xy(w.xy+direction(w.yaw)*.27),(55,88,224),2,cv2.LINE_AA)
        card[48:364,962:1278] = overhead
        def label(text,top,color=(235,239,245),size=.55):
            cv2.putText(card,text,(976,top),cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)
        label(f'JET 05   /   {w.trial.track}   /   {w.t:.1f} s',30)
        label(f'{w.crossed}/{len(w.centers)}   {stage.upper()}',396,(97,241,182),.68)
        label(f'Steer {steer:+.2f}    Gas {gas:+.2f}',430)
        label(f'Reverse {100*w.reverse_m:.0f} cm   Lines {w.contacts}',460)
        label('Read   '+' > '.join(a['label'][0].upper() for a in d.readings),491)
        if hasattr(d,'lane_value'):
            label(f'MNet {d.lane_value:+.2f}   Delta {d.blend:+.3f}',521,size=.50)
            cv2.rectangle(card,(0,492),(959,539),(32,25,21),-1)
            lamp = d.light or '-'
            ban = d.ban or '-'
            color = {'red':(72,88,255),'green':(110,255,140)}.get(lamp,(235,239,245))
            text = f'Signal {lamp.upper()}     No entry {ban.upper()}     YOLO calls {d.counts["yolo"]}'
            cv2.putText(card,text,(16,523),cv2.FONT_HERSHEY_SIMPLEX,.67,color,1,cv2.LINE_AA)
        else:
            label(f'Offset {np.degrees(w.bias):+.1f} deg   Slip {100*w.grip_loss:.0f}%',521,size=.50)
        self.video.write(card)

    def xy(self,p):
        return tuple(np.rint((p-self.offset)*self.ratio).astype(int).tolist())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('tag')
    p.add_argument('--seed',type=int)
    args = p.parse_args()
    weights = json.loads((args.out/'policy.json').read_text())
    rows = [json.loads(line) for line in (args.out/(args.tag+'.jsonl')).read_text().splitlines()]
    row = next(r for r in rows if (r['seed']==args.seed if args.seed is not None else
                                   r['effect']=='combined' and r['clean']))
    w = World(row['track'])
    stem = args.tag if args.seed is None else f'{args.tag}-{args.seed}'
    video = Replay(w,args.out/(stem+'.mp4'))
    try:
        trial = Trial(row['seed'],row['track'],row['effect'])
        result = episode(w,Registration(w),trial,weights,weights['continuous'],full=True,writer=video)
        print(result)
        assert result['read']==row['read'] and result['steps']==row['steps'] and result['clean']==row['clean']
    finally:
        video.video.release()


if __name__=='__main__':
    cv2.setNumThreads(1)
    main()
