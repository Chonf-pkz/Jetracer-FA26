"""JetRacer 5 shadow mode. Reads frames only, never opens the vehicle or motor."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np

from camera_only.training.src.camera_signs import SignDetector, _iou
from .registry import ModelRegistry

CLASSES = ('straight_only', 'turn_left_only', 'turn_right_only', 'no_entry',
           'traffic_light_red', 'traffic_light_green', 'traffic_light_unknown')


def filtered_boxes(frame, boxes, thresholds):
    """Match the held-out detector evaluation, including cross-class suppression."""
    kept = []
    for raw in boxes:
        box = dict(raw)
        if box['class'].startswith('traffic_light_'):
            x, y, right, bottom = map(round, box['bbox'])
            roi = frame[y:bottom, x:right].astype(np.float32)
            if not roi.size:
                continue
            b, g, r = cv2.split(roi)
            red = (r > 1.25*g) & (r > 1.22*b) & (r > 65)
            green = (g > 1.23*r) & (g > 1.25*b) & (g > 65)
            state = 'red' if red.mean() >= .12 else 'green' if green.mean() >= .12 else 'unknown'
            box['class'] = 'traffic_light_' + state
        if any(_iou(box['bbox'], old['bbox']) > .5 for old in kept):
            continue
        kept.append(box)

    def threshold(name):
        if name == 'traffic_light_unknown':
            return thresholds['dark']
        return thresholds['lit'] if name.startswith('traffic_light_') else thresholds['sign']

    return [b for b in kept if b['score'] >= threshold(b['class'])]


class Traffic:
    """Advisory decisions only. Do not guess the physical branch from a sign box."""
    def __init__(self, arrow_threshold=.5):
        self.arrow_threshold = arrow_threshold
        self.light_hold = False
        self.held_lamp = None
        self.last_green = self.last_arrow = None
        self.greens = self.arrows = 0
        self.previous_time = None

    @staticmethod
    def matches(current, previous):
        return (current is not None and previous is not None and
                current['class'] == previous['class'] and
                _iou(current['bbox'], previous['bbox']) >= .25)

    def update(self, boxes, timestamp, lane):
        if self.previous_time is not None and not 0 < timestamp - self.previous_time <= 1.0:
            self.last_green = self.last_arrow = None
        self.previous_time = timestamp
        lights = [b for b in boxes if b['class'].startswith('traffic_light_')]
        colors = {b['class'].split('_')[-1] for b in lights}
        # A green light on another arm of the junction cannot clear a red.
        restricted = [b for b in lights if b['class'] != 'traffic_light_green']
        if restricted and self.held_lamp is None:
            self.held_lamp = next((b for b in restricted if b['class']=='traffic_light_red'), restricted[0])
        green = lights[0] if len(lights) == 1 and colors == {'green'} else None
        if green and self.held_lamp and _iou(green['bbox'], self.held_lamp['bbox']) < .25:
            green = None
        self.greens = self.greens + 1 if self.matches(green, self.last_green) else int(green is not None)
        self.last_green = green
        if lights:
            self.light_hold = self.greens < 3
            if not self.light_hold:
                self.held_lamp = None

        arrows = [b for b in boxes if b['class'] in CLASSES[:3] and b['score'] >= self.arrow_threshold]
        arrow = arrows[0] if len(arrows) == 1 else None
        self.arrows = self.arrows + 1 if self.matches(arrow, self.last_arrow) else int(arrow is not None)
        self.last_arrow = arrow
        direction = arrow['class'] if self.arrows >= 2 else None
        if self.light_hold:
            reason = 'hold_red' if 'red' in colors else 'wait_green'
        elif any(b['class'] == 'no_entry' for b in boxes):
            reason = 'check_no_entry'
        elif len(arrows) > 1:
            reason = 'ambiguous_arrow'
        elif arrows and not direction:
            reason = 'confirm_arrow'
        elif direction:
            reason = 'review_' + direction
        else:
            reason = 'lane_only'
        return dict(reason=reason, direction=direction, light=sorted(colors),
                    green_hits=self.greens, light_hold=self.light_hold,
                    steering_candidate=lane if reason == 'lane_only' else None)


class Preview:
    def __init__(self, models, provider='auto'):
        import onnxruntime as ort
        self.lane = ModelRegistry(models / 'mobilenet_v3_small').load('mobilenet_v3_small')
        cfg = json.loads((models / 'signals.json').read_text())
        onnx = models / 'jet5-signals.onnx'
        if hashlib.sha256(onnx.read_bytes()).hexdigest() != cfg['sha256']:
            raise ValueError('Signal model checksum mismatch')
        self.thresholds = cfg['thresholds']
        cuda = provider == 'cuda' or (provider == 'auto' and 'CUDAExecutionProvider' in ort.get_available_providers())
        providers = ['CUDAExecutionProvider', 'CPUExecutionProvider'] if cuda else ['CPUExecutionProvider']
        self.signs = SignDetector(onnx, min(self.thresholds.values()), providers)
        if tuple(self.signs.names) != CLASSES:
            raise ValueError('Unexpected detector labels')
        self.traffic = Traffic()
        print('MOTOR OFF | MobileNet {} | YOLO {}'.format(
            self.lane.providers, self.signs.session.get_providers()), flush=True)

    def process(self, frame, timestamp):
        # Both paths consume the same BGR frame. Only MobileNet applies a crop.
        start = time.perf_counter()
        lane = self.lane.predict(frame)['steering']
        mid = time.perf_counter()
        boxes = filtered_boxes(frame, self.signs.detect(frame), self.thresholds)
        end = time.perf_counter()
        state = self.traffic.update(boxes, timestamp, lane)
        return dict(motor=False, lane_steering=lane, boxes=boxes, lane_ms=round((mid-start)*1000, 1),
                    detector_ms=round((end-mid)*1000, 1), **state)


def images(source, seconds):
    if source == 'csi':
        from jetcam.csi_camera import CSICamera
        camera = CSICamera(width=640, height=360, capture_width=1280, capture_height=720, capture_fps=30)
        try:
            start = time.monotonic()
            while time.monotonic()-start < seconds:
                ok, frame = camera.cap.read()
                if not ok or frame is None:
                    raise RuntimeError('CSI capture failed')
                yield 'csi', frame, time.monotonic()-start
        finally:
            camera.cap.release()
    else:
        paths = sorted(p for p in Path(source).iterdir() if p.suffix.lower() in ('.jpg','.jpeg','.png'))
        if not paths:
            raise ValueError('No replay images found')
        for i, path in enumerate(paths):
            frame = cv2.imread(str(path))
            if frame is None:
                raise IOError('Cannot decode ' + str(path))
            # Files have no trustworthy capture cadence. Avoid inferring consecutive
            # green lights from sparsely sampled independent images.
            yield path.name, frame, float(i * 2)


def save_preview(frame, row, folder):
    display = frame.copy()
    for box in row['boxes']:
        x, y, right, bottom = map(round, box['bbox'])
        label = box['class'].replace('traffic_light_', '')
        color = (0, 80, 255) if label in ('red','no_entry') else (0, 220, 255)
        cv2.rectangle(display, (x,y), (right,bottom), color, 2)
        cv2.putText(display, '{} {:.3f}'.format(label,box['score']), (max(0,min(x,445)),max(40,y-5)),
                    cv2.FONT_HERSHEY_SIMPLEX, .43, color, 1, cv2.LINE_AA)
    cv2.rectangle(display, (0,0), (display.shape[1],26), (25,25,25), -1)
    cv2.putText(display, 'MOTOR OFF   lane {:+.3f}   {}'.format(row['lane_steering'],row['reason']),
                (6,19), cv2.FONT_HERSHEY_SIMPLEX, .53, (255,255,255), 1, cv2.LINE_AA)
    tmp = folder / 'frame.tmp.jpg'
    if not cv2.imwrite(str(tmp), display):
        raise IOError('Cannot save preview')
    tmp.replace(folder / 'latest.jpg')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--models', type=Path, default=Path('models'))
    parser.add_argument('--source', default='demo', help='csi or folder of independent images')
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--output', type=Path, default=Path('logs'))
    parser.add_argument('--detector-provider', choices=['auto','cpu','cuda'], default='auto')
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error('seconds must be positive')
    engine = Preview(args.models, args.detector_provider)
    out = args.output / time.strftime('%Y%m%d-%H%M%S')
    out.mkdir(parents=True)
    print('Log:', out, flush=True)
    source = images(args.source, args.seconds)
    try:
        with (out / 'frames.jsonl').open('w') as log:
            for i, (name, frame, stamp) in enumerate(source, 1):
                if args.source != 'csi':
                    engine.traffic = Traffic()
                row = engine.process(frame, stamp)
                row.update(frame=i, source=name, time_s=round(stamp,3))
                log.write(json.dumps(row, allow_nan=False)+'\n')
                log.flush()
                save_preview(frame, row, out)
                print('{} {} lane={:+.3f} {} boxes={} ms={}/{}'.format(
                    i, name, row['lane_steering'], row['reason'],
                    ','.join(b['class'] for b in row['boxes']) or '-',
                    row['lane_ms'], row['detector_ms']), flush=True)
    finally:
        source.close()


if __name__ == '__main__':
    main()
