"""Build the self-contained Nano shadow package with verified JetRacer 5 artifacts."""
import argparse
import ast
import hashlib
import json
from zipfile import ZipFile, ZIP_DEFLATED

import cv2
import numpy as np

from camera_only.sim.layout import Layout, load_config
from camera_only.tools.build_jet5_preview import ROOT, LANE, SIGNALS
from runtime.jet5_rl import validate


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--creep',action='store_true')
    args = parser.parse_args()
    target = ROOT/'.local'/('jet5-rl-creep.zip' if args.creep else 'jet5-rl-shadow.zip')
    files = {}
    if args.creep:
        for name in ('jet5_creep','jetracer_fallback'):
            files['runtime/'+name+'.py'] = ROOT/'runtime'/(name+'.py')
    for name in ('__init__','geometry','predictor','registry','jet5_preview',
                 'jet5_policy','jet5_registration','jet5_routes','jet5_rl'):
        files['runtime/'+name+'.py'] = ROOT/'runtime'/(name+'.py')
    path = 'camera_only/training/src/camera_signs.py'
    files[path] = ROOT/path
    for name in ('manifest.json','model.onnx','split.json'):
        files['models/mobilenet_v3_small/'+name] = LANE/name
    files['models/jet5-signals.onnx'] = SIGNALS/'jet5-signals.onnx'
    policy = ROOT/'camera_only/sim/runs/jet5-traffic-01/policy.json'
    files['models/policy.json'] = policy
    hashes = dict(lane=hashlib.sha256((LANE/'model.onnx').read_bytes()).hexdigest(),
                  signals=hashlib.sha256((SIGNALS/'jet5-signals.onnx').read_bytes()).hexdigest())
    validate(json.loads(policy.read_text()), hashes)
    config = dict(sha256=hashes['signals'],
                  thresholds=json.loads((SIGNALS/'lamp_thresholds.json').read_text()))
    for i in (246,273,302,308,313,336,354,396,399):
        name = 'jet5_{:04d}.jpg'.format(i)
        files['demo/'+name] = SIGNALS/'dataset/images/test'/name
    cfg = load_config()
    layout = Layout.load(cfg)
    paint = np.uint8(layout.texture[:,:,0]>224)*255
    ok, png = cv2.imencode('.png',paint)
    if not ok:
        raise ValueError('Cannot encode map')
    cal = dict(camera=dict(cfg['camera'],width=320,height=180),
               scale=layout.scale,shape=paint.shape)
    with ZipFile(target,'w',ZIP_DEFLATED) as z:
        for dest, src in files.items():
            if dest.endswith('.py'):
                ast.parse(src.read_text(encoding='utf8'),feature_version=(3,6))
            z.write(src,dest)
        z.writestr('models/signals.json',json.dumps(config,indent=2))
        z.writestr('models/map.json',json.dumps(cal,indent=2))
        z.writestr('models/paint.png',png.tobytes())
    with ZipFile(target) as z:
        if z.testzip() is not None:
            raise ValueError('Corrupt package')
    print(target,target.stat().st_size,hashlib.sha256(target.read_bytes()).hexdigest())


if __name__=='__main__':
    main()
