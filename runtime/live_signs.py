"""Optional, latest-frame sign inference for the live camera dashboard."""
import hashlib
import json
from pathlib import Path
import queue
import threading
import time
from datetime import datetime


class LiveSigns:
    def __init__(self, models, records):
        self.models = Path(models)
        self.records = Path(records)
        self.pending = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.result = ('Đang nạp YOLO', None)
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def submit(self, frame, frame_id, captured, timestamp):
        # The dashboard already owns this raw-frame copy and leaves it unmodified.
        if self.stop_event.is_set() or not self.thread.is_alive():
            return
        try:
            self.pending.get_nowait()
        except queue.Empty:
            pass
        try:
            self.pending.put_nowait((frame, frame_id, captured, timestamp))
        except queue.Full:
            pass

    def close(self):
        self.stop_event.set()

    def run(self):
        try:
            import cv2
            from camera_only.training.src.camera_signs import SignDetector
            from .jet5_preview import filtered_boxes

            config = json.loads((self.models / 'signals.json').read_text())
            artifact = self.models / 'jet5-signals.onnx'
            if hashlib.sha256(artifact.read_bytes()).hexdigest() != config['sha256']:
                raise ValueError('YOLO checksum mismatch')
            thresholds = config['thresholds']
            net = SignDetector(artifact, min(thresholds.values()), threads=1)
            self.records.mkdir(parents=True, exist_ok=True)
            log_path = self.records / datetime.now().strftime('signals-%Y%m%d-%H%M%S-%f.jsonl')
            self.result = ('YOLO sẵn sàng · ' + str(log_path), None)
            with log_path.open('x', encoding='utf-8', buffering=1) as log:
                while not self.stop_event.is_set():
                    try:
                        frame, frame_id, captured, stamp = self.pending.get(timeout=.2)
                    except queue.Empty:
                        continue
                    start = time.monotonic()
                    boxes = filtered_boxes(frame, net.detect(frame), thresholds)
                    done = time.monotonic()
                    if self.stop_event.is_set():
                        return
                    row = dict(frame_id=frame_id, timestamp=stamp, age_ms=round((done-captured)*1000,1),
                               detector_ms=round((done-start)*1000,1), boxes=boxes)
                    log.write(json.dumps(row, allow_nan=False) + '\n')
                    view = frame.copy()
                    for box in boxes:
                        x, y, right, bottom = map(round, box['bbox'])
                        color = (0, 0, 255) if box['class'] in ('no_entry','traffic_light_red') else (0, 210, 255)
                        cv2.rectangle(view, (x,y), (right,bottom), color, 2)
                        cv2.putText(view, '{} {:.2f}'.format(box['class'], box['score']),
                                    (max(0,min(x, view.shape[1]-200)), max(16,y-4)),
                                    cv2.FONT_HERSHEY_SIMPLEX, .42, color, 1, cv2.LINE_AA)
                    ok, jpeg = cv2.imencode('.jpg', view)
                    names = ', '.join(box['class'] for box in boxes) or 'không thấy biển/đèn'
                    status = 'YOLO · ảnh #{} · {:.0f} ms · {} · {}'.format(
                        frame_id, row['age_ms'], names, log_path)
                    self.result = (status, jpeg.tobytes() if ok else None)
                    # Leave a brief CPU break even if one inference exceeds a second.
                    self.stop_event.wait(max(.25, 1.0-(time.monotonic()-start)))
        except Exception as exc:
            self.result = ('YOLO dừng: {}'.format(exc), None)
