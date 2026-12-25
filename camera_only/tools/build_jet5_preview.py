"""Build the independent Jetson Nano shadow preview from local JetRacer 5 artifacts."""
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[2]
LANE = ROOT / '.local/camera-audit/jetracer5-lane-20261221T135244Z/onnx'
SIGNALS = ROOT / '.local/jet5-detection'


def main():
    target = ROOT / '.local/jet5-preview.zip'
    files = {}
    for name in ('__init__', 'registry', 'predictor', 'geometry', 'jet5_preview'):
        files['runtime/'+name+'.py'] = ROOT / 'runtime' / (name+'.py')
    path = 'camera_only/training/src/camera_signs.py'
    files[path] = ROOT / path
    for name in ('manifest.json','model.onnx','split.json'):
        files['models/mobilenet_v3_small/'+name] = LANE / name
    model = SIGNALS / 'jet5-signals.onnx'
    files['models/jet5-signals.onnx'] = model
    config = dict(sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                  thresholds=json.loads((SIGNALS / 'lamp_thresholds.json').read_text()))
    for index in (246, 302, 313, 354, 396, 399):
        name = 'jet5_{:04d}.jpg'.format(index)
        files['demo/'+name] = SIGNALS / 'dataset/images/test' / name
    with ZipFile(target, 'w', ZIP_DEFLATED) as z:
        for dest, source in files.items():
            z.write(source, dest)
        z.writestr('models/signals.json', json.dumps(config, indent=2))
    with ZipFile(target) as z:
        if z.testzip() is not None:
            raise ValueError('Bad deployment archive')
    print(target, target.stat().st_size, 'bytes')


if __name__ == '__main__':
    main()
