"""JetRacer 5 map-assisted shadow evaluation. No vehicle object or motor I/O."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np

from .jet5_preview import Preview, Traffic, filtered_boxes, images, save_preview
from .jet5_policy import PULSES
from .jet5_routes import STARTS, controller, map_estimator, camera_step


def validate(weights, hashes):
    if weights['model_hashes'] != hashes:
        raise ValueError('Wrong model pair for this policy')
    if weights['reverse_actions'] != list(PULSES):
        raise ValueError('Unknown reverse action table')
    for name in ('blind', 'partial', 'cropped', 'readable'):
        q = np.asarray(weights['reverse_q'][name], dtype=float)
        if q.shape != (4,) or not np.isfinite(q).all():
            raise ValueError('Invalid Q values')
    for key, length in [('continuous',6), ('fusion',4)]:
        a = np.asarray(weights[key], dtype=float)
        if a.shape != (length,) or not np.isfinite(a).all() or not ((a>0)&(a<=1)).all():
            raise ValueError('Invalid gains '+key)
    if not 0 < weights['limit'] < 1:
        raise ValueError('Invalid steering limit')


class Shadow:
    """Cache both models once per frame. A requested action never updates odometry."""
    def __init__(self, root, route, provider):
        self.models = Preview(root, provider)
        self.weights = json.loads((root/'policy.json').read_text())
        validate(self.weights, dict(lane=self.models.lane.identity['onnx_sha256'],
                 signals=hashlib.sha256((root/'jet5-signals.onnx').read_bytes()).hexdigest()))
        cal = json.loads((root/'map.json').read_text())
        paint = cv2.imread(str(root/'paint.png'), cv2.IMREAD_GRAYSCALE)
        if paint is None or list(paint.shape) != cal['shape']:
            raise ValueError('Missing or invalid SVG paint map')
        self.est = map_estimator(paint, cal, route)
        self.route = route
        self.reset()

    def reset(self):
        self.driver = controller(self.route,self.est,self.weights,self)
        self.traffic = Traffic(self.weights['fusion'][2])
        self.previous = None

    def lane(self, rgb):
        return self.steer

    def detect(self, rgb):
        return self.raw, self.boxes

    def process(self, frame, stamp, independent=False):
        if frame.shape[1]*9 != frame.shape[0]*16:
            raise ValueError('Expected a 16:9 camera image')
        if independent:
            self.reset()
        stale = self.previous is not None and not 0 < stamp-self.previous <= 1.
        self.previous = stamp
        bgr = cv2.resize(frame,(320,180),interpolation=cv2.INTER_AREA)
        start = time.perf_counter()
        self.steer = float(self.models.lane.predict(frame)['steering'])
        mid = time.perf_counter()
        # Preserve small lamps and distant arrows. Only geometry uses 320x180.
        raw = self.models.signs.detect(frame)
        boxes = filtered_boxes(frame,raw,self.models.thresholds)
        def project_boxes(items):
            return [dict(b,bbox=[float(u)*320/frame.shape[1] for u in b['bbox']])
                    for b in items]
        self.raw = project_boxes(raw)
        self.boxes = project_boxes(boxes)
        end = time.perf_counter()
        state = self.traffic.update(self.boxes,stamp,self.steer)
        d = self.driver
        if stale:
            d.hits = d.greens = 0
            d.saw_red = d.confirmed = False
        steer, gas, stage = camera_step(d,cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB))
        # CSI has no measured vehicle motion or rear interlock. Record the
        # hypothetical action separately, including any request to reverse.
        reason = state['reason']
        if stale:
            reason = 'frame_gap'
        elif independent:
            reason = 'independent_image'
        elif not self.est.matched:
            reason = 'map_unverified'
        elif gas < 0 or d.back:
            reason = 'reverse_blocked'
        elif d.denied or d.stalled:
            reason = 'policy_hold'
        candidate = float(steer) if reason=='lane_only' and gas>0 else None
        return dict(motor=False,route=self.route,lane_steering=self.steer,
                    lane_ms=round((mid-start)*1000,1),detector_ms=round((end-mid)*1000,1),
                    boxes=boxes,reason=reason,traffic=state['reason'],light=state['light'],
                    direction=state['direction'],map_edges=bool(self.est.matched),
                    pose=[float(v) for v in (*self.est.xy,self.est.yaw)],
                    policy_stage=stage,policy_turn=d.turn,policy_light=d.light,policy_ban=d.ban,
                    simulated_steering=float(steer),simulated_throttle=float(gas),
                    steering_candidate=candidate, throttle=0.)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--models',type=Path,default=Path('models'))
    p.add_argument('--source',default='demo',help='csi or a directory of independent frames')
    p.add_argument('--route',choices=sorted(STARTS))
    p.add_argument('--seconds',type=int,default=60)
    p.add_argument('--output',type=Path,default=Path('logs'))
    p.add_argument('--detector-provider',choices=['cpu','cuda','auto'],default='cpu')
    args = p.parse_args()
    if args.seconds<1 or (args.source=='csi' and not args.route):
        p.error('Use positive --seconds and specify a known --route for CSI')
    engine = Shadow(args.models,args.route or 'a-north',args.detector_provider)
    folder = args.output/('{}-{}'.format(time.strftime('%Y%m%d-%H%M%S'),engine.route))
    folder.mkdir(parents=True)
    print('Shadow only. Start:',STARTS[engine.route],'Log:',folder,flush=True)
    stream = images(args.source,args.seconds)
    saved = -1
    try:
        with (folder/'frames.jsonl').open('w') as log:
            for i,(name,frame,stamp) in enumerate(stream,1):
                row = engine.process(frame,stamp,args.source!='csi')
                row.update(frame=i,source=name,time_s=round(stamp,3))
                if args.source=='csi' and int(stamp)>saved:
                    saved = int(stamp)
                    row['image'] = 'csi-{:05d}.jpg'.format(i)
                    if not cv2.imwrite(str(folder/row['image']),frame):
                        raise IOError('Cannot save CSI image')
                log.write(json.dumps(row,allow_nan=False)+'\n')
                log.flush()
                save_preview(frame,row,folder)
                print('{} {} RL={} steer={:+.3f} {} {} motor=OFF'.format(
                    i,name,row['policy_stage'],row['simulated_steering'],row['reason'],
                    ','.join(b['class'] for b in row['boxes']) or '-'),flush=True)
    finally:
        stream.close()


if __name__ == '__main__':
    main()
