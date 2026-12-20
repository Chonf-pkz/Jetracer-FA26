"""Offline measurements for the two no-wall bags and the reviewed annotation ZIP."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys
import zipfile
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
MODELS = ROOT.parent/'jetson/models/camera_v4'
sys.path.insert(0, str(MODELS))
import lane_control as lane
from camera_preview_runtime_v2.backend import open_preview_models
from camera_preview_runtime_v2.camera_signs import _iou
from preview_vision import refine_orange_edge, review_arrow_boxes, add_no_entry_candidates

CFG = json.loads((MODELS/'camera_ground.json').read_text(encoding='utf-8-sig'))


def labels():
    totals = defaultdict(lambda: np.zeros(4, np.int64))
    actions, signs = Counter(), Counter()
    with zipfile.ZipFile(ROOT/'annotations_reviewed.zip') as z, open_preview_models(MODELS,.24) as (segment,detect,backend):
        def read(name, mode=1):
            return cv2.imdecode(np.frombuffer(z.read(name),np.uint8),mode)

        for sample in json.loads(z.read('orange_edges.json')):
            if sample['part'] != 'val':
                continue
            frame, truth = read(sample['image']), read(sample['mask'],0)>0
            raw = segment(frame)
            refined = refine_orange_edge(frame,raw)
            for name, mask in [('raw',raw),('refined',refined),('A',lane.orange_support(frame,raw,refined)),
                               ('B',lane.orange_support(frame,raw,refined,True)),('label',truth)]:
                pred = cv2.resize(mask.astype('uint8'),(640,480),interpolation=0)>0
                totals[name] += [(pred&truth).sum(), (pred|truth).sum(), pred.sum(), truth.sum()]
                if name in ('A','B','label'):
                    # One frame, fresh controller, no sign decisions or history.
                    ctrl = lane.LaneController(CFG,.12,variant='B' if name=='B' else 'A')
                    paint = cv2.resize(mask.astype('uint8'),(320,240),interpolation=0)
                    with patch.object(lane,'orange_support',return_value=paint):
                        actions[name] += int(ctrl.step(frame,raw,refined,[],0).speed>0)
        gt = json.loads(z.read('signs_coco.json'))
        names = {c['id']:c['name'] for c in gt['categories']}
        for img in gt['images']:
            if img['split']!='val':
                continue
            frame = read(img['file_name'])
            hits = add_no_entry_candidates(frame,review_arrow_boxes(frame,detect(frame)))
            boxes = [a for a in gt['annotations'] if a['image_id']==img['id']]
            for hit in hits:
                def match(box):
                    x,y,w,h = box['bbox']
                    if names[box['category_id']] != hit['class']:
                        return 0.
                    return _iou([x,y,x+w,y+h],hit['bbox'])
                if boxes and max(map(match,boxes)) >= .5:
                    signs['tp/'+hit['class']] += 1
                    boxes.remove(max(boxes,key=match))
                else:
                    signs['fp/'+hit['class']] += 1
            for box in boxes:
                signs['fn/'+names[box['category_id']]] += 1
    return dict(backend=backend, pixels={k:dict(iou=x/u,precision=x/p,recall=x/t)
                for k,(x,u,p,t) in totals.items()}, proposals=actions, signs=signs)


def odometry(folder):
    t,x,y,q,w = np.loadtxt(folder/'odom.csv',delimiter=',',skiprows=1).T
    theta = np.unwrap(2*np.arctan2(q,w))
    frames = list(map(json.loads,(folder/'inference.jsonl').read_text().splitlines()))
    result = {}
    if '104336' in folder.name:
        # Approximate pixels at the middle stripe of the same crossing in the raw frames.
        idx = [25,29,33,37,40,44]
        uv = [[284,245],[293,254],[302,266],[314,285],[324,306],[342,346]]
        view = lane.GroundView(CFG)
        j = np.searchsorted(t,[int(frames[i]['t_ns']) for i in idx])
        distance = np.hypot(x[j]-x[j[0]],y[j]-y[j[0]])
        xy = view.project(np.asarray(uv)/view.calibration_frame)
        result['stripe'] = dict(frames=idx,uv=uv,ground_m=xy.tolist(),odom_m=distance.tolist())
    import itertools
    rows = list(map(json.loads,(folder/'replay_decisions.jsonl').read_text().splitlines()))
    segments = defaultdict(list)
    def command(row):
        return row['manual_speed'],row['manual_steer']
    seconds = (t-t[0])/1e9
    for (speed,steer), group in itertools.groupby(rows,command):
        g = list(group)
        if len(g)<5 or speed<=0 or abs(steer)<.1:
            continue
        i,j=np.searchsorted(seconds,[g[0]['t']+.25,g[-1]['t']])
        ds=np.hypot(np.diff(x[i:j]),np.diff(y[i:j])).sum()
        da=abs(theta[j-1]-theta[i])
        segments['left' if steer<0 else 'right'].append(float(ds/(da+1e-9)))
    result['estimated_radii_m'] = {k:dict(n=len(r),median=float(np.median(r))) for k,r in segments.items()}
    return result


def pilot(folder,path):
    import onnxruntime as ort
    from PIL import Image
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    model = ort.InferenceSession(str(path),sess_options=opts,providers=['CPUExecutionProvider'])
    key = model.get_inputs()[0].name
    counts = Counter()
    for row in map(json.loads,(folder/'replay_decisions.jsonl').read_text().splitlines()):
        if row['manual_speed']<=.01:
            continue
        bgr = cv2.imread(str(folder/row['image']))
        im = Image.fromarray(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB))
        crop = im.crop((0,round(.32*im.height),im.width,im.height))
        x = np.asarray(crop.resize((200,66),Image.Resampling.BILINEAR),np.float32)/127.5-1.
        steer = float(model.run(None,{key:x.transpose(2,0,1)[None]})[0].ravel()[0])
        pred = np.sign(steer) if abs(steer)>.09 else 0
        ref = np.sign(row['manual_steer'])
        name = ('same' if pred==ref else 'opposite' if pred==-ref else 'neutral') if ref else (
            'false_turn' if pred else 'straight')
        counts[name] += 1
    return counts


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pilot',type=Path)
    args=parser.parse_args()
    cv2.setNumThreads(1)
    bags=sorted((ROOT/'replay').glob('camera_*'))
    output = dict(labels=labels(), odometry={d.name:odometry(d) for d in bags})
    if args.pilot:
        output['pilot'] = {d.name:pilot(d,args.pilot) for d in bags}
    print(json.dumps(output,indent=2))
    (ROOT/'audit_metrics.json').write_text(json.dumps(output,indent=2),encoding='utf-8')
