"""Traffic sign inference and evidence for road direction on JetRacer."""

import ast
import numbers

import cv2
import numpy as np


ROAD_SIGN_CLASSES = {"road_one_way": "one_way", "road_two_way": "two_way"}


def _letterbox(frame, width, height):
    source_height, source_width = frame.shape[:2]
    scale = min(width / source_width, height / source_height)
    resized_width = max(1, int(round(source_width * scale)))
    resized_height = max(1, int(round(source_height * scale)))
    left = (width - resized_width) // 2
    top = (height - resized_height) // 2
    canvas = np.full((height, width, 3), 114, dtype=np.uint8)
    resized = cv2.resize(frame, (resized_width, resized_height))
    canvas[top:top + resized_height, left:left + resized_width] = resized
    blob = cv2.dnn.blobFromImage(canvas, 1.0 / 255.0, swapRB=True)
    return blob, (left, top, resized_width / source_width, resized_height / source_height)


def _iou(a, b):
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    intersection = width * height
    union = area_a + area_b - intersection
    return intersection / union if union > 0 else 0.0


def decode_boxes(output, names, transform, image_shape, confidence=0.35, nms_iou=0.45):
    """Decode an Ultralytics YOLOv8 detect ONNX output before NMS."""
    output = np.asarray(output)
    columns = 4 + len(names)
    if output.ndim != 3 or output.shape[:2] != (1, columns):
        raise ValueError("Expected YOLOv8 detection output [1, {}, N], got {}".format(
            columns, output.shape))

    rows = output[0].T
    if not np.isfinite(rows).all():
        raise ValueError("Sign detector output contains NaN or infinity")
    classes = np.argmax(rows[:, 4:], axis=1)
    scores = rows[np.arange(len(rows)), classes + 4]
    left, top, scale_x, scale_y = transform
    height, width = image_shape[:2]
    candidates = np.flatnonzero(scores >= confidence)
    order = candidates[np.argsort(-scores[candidates], kind="stable")][:300]
    kept = []
    for index in order:
        cx, cy, box_width, box_height = rows[index, :4]
        box = [
            float(np.clip((cx - box_width / 2 - left) / scale_x, 0, width)),
            float(np.clip((cy - box_height / 2 - top) / scale_y, 0, height)),
            float(np.clip((cx + box_width / 2 - left) / scale_x, 0, width)),
            float(np.clip((cy + box_height / 2 - top) / scale_y, 0, height)),
        ]
        if box[2] <= box[0] or box[3] <= box[1]:
            continue
        label = names[classes[index]]
        if any(item["class"] == label and _iou(box, item["bbox"]) > nms_iou
               for item in kept):
            continue
        kept.append({"class": label, "score": float(scores[index]), "bbox": box})
        if len(kept) == 30:
            break
    return kept


def _class_names(metadata):
    if "names" not in metadata:
        raise ValueError("Sign ONNX is missing class metadata. Export the trained YOLOv8n model.")
    names = ast.literal_eval(metadata["names"])
    if not isinstance(names, dict) or not names or set(names) != set(range(len(names))):
        raise ValueError("Model metadata must map consecutive integer IDs to class names")
    labels = [names[index] for index in range(len(names))]
    if any(not isinstance(label, str) or not label for label in labels):
        raise ValueError("Class names must be nonempty strings")
    if len(set(labels)) != len(labels):
        raise ValueError("Class names must be unique")
    return labels


class SignDetector:
    def __init__(self, model, confidence=0.35, providers=None, threads=2):
        import onnxruntime as ort

        self.confidence = confidence
        providers = providers or ["CPUExecutionProvider"]
        missing = set(providers) - set(ort.get_available_providers())
        if missing:
            raise ValueError("Unavailable ONNX Runtime provider(s): {}".format(", ".join(sorted(missing))))
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        if threads == 1:
            options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.session = ort.InferenceSession(str(model), sess_options=options, providers=providers)
        if self.session.get_providers()[0] != providers[0]:
            raise RuntimeError("ONNX Runtime could not initialize {}".format(providers[0]))
        self.session.disable_fallback()
        inputs = self.session.get_inputs()
        if len(inputs) != 1 or len(self.session.get_outputs()) != 1:
            raise ValueError("Expected one image input and one raw detect output")
        self.input = inputs[0]
        shape = self.input.shape
        if (self.input.type != "tensor(float)" or len(shape) != 4 or shape[:2] != [1, 3]
                or not all(isinstance(size, numbers.Integral) and size > 0 for size in shape[2:])):
            raise ValueError("Sign ONNX needs a static float32 [1, 3, H, W] input")
        self.height, self.width = shape[2:]
        self.names = _class_names(self.session.get_modelmeta().custom_metadata_map)
        output_shape = self.session.get_outputs()[0].shape
        if len(output_shape) != 3 or output_shape[:2] != [1, len(self.names) + 4]:
            raise ValueError("Expected raw YOLOv8 detect output [1, 4+classes, N]")

    def detect(self, frame):
        blob, transform = _letterbox(frame, self.width, self.height)
        output = self.session.run(None, {self.input.name: blob})[0]
        return decode_boxes(output, self.names, transform, frame.shape, self.confidence)


class RoadDirection:
    """Confirm an explicit direction sign across fresh, spatially consistent observations."""

    def __init__(self, scope="ahead", hits=3, ttl=0.8, confidence=0.65):
        if scope not in ("ahead", "current") or hits < 1 or ttl <= 0 or not 0 <= confidence <= 1:
            raise ValueError("Invalid road-direction configuration")
        self.scope = scope
        self.hits = hits
        self.ttl = ttl
        self.confidence = confidence
        self._pending = None
        self._count = 0
        self._seen_at = None

    def _clear(self):
        self._pending = None
        self._count = 0
        self._seen_at = None

    def observe(self, detections, at):
        cues = [item for item in detections
                if item["class"] in ROAD_SIGN_CLASSES and item["score"] >= self.confidence]
        if len(cues) != 1:
            self._clear()
            return
        cue = cues[0]
        same = (self._pending is not None and 0 < at - self._seen_at <= self.ttl
                and cue["class"] == self._pending["class"]
                and _iou(cue["bbox"], self._pending["bbox"]) >= 0.2)
        self._count = self._count + 1 if same else 1
        self._pending = cue
        self._seen_at = at

    def status(self, at):
        fresh = self._seen_at is not None and 0 <= at - self._seen_at <= self.ttl
        evidence = self._pending if fresh and self._count >= self.hits else None
        direction = ROAD_SIGN_CLASSES[evidence["class"]] if evidence else "unknown"
        return {
            "road_direction": direction if self.scope == "current" else "unknown",
            "direction_ahead": direction if self.scope == "ahead" else "unknown",
            "direction_evidence": evidence,
        }
