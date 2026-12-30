"""Image-space observations of markings or road surface for Smart City."""

import cv2
import numpy as np


DEFAULT_LANE_CONFIG = {
    "processing_width": 480,
    "roi": ((0.27, 0.46), (0.73, 0.46), (0.99, 0.98), (0.01, 0.98)),
    "marking_hsv": {"white": (((0, 0, 175), (179, 68, 255)),)},
    "surface_hsv": None,
    "camera_center_x": 0.5,
    "reference_y": 0.86,
    "min_lane_width": 0.16,
    "max_lane_width": 0.92,
}


class LaneDetector:
    """Measure observed boundaries relative to a calibrated camera reference."""

    def __init__(self, config=None):
        config = {} if config is None else dict(config)
        unexpected = config.keys() - DEFAULT_LANE_CONFIG.keys()
        if unexpected:
            raise ValueError("unknown lane options: {}".format(sorted(unexpected)))
        self.config = dict(DEFAULT_LANE_CONFIG, **config)
        self.roi = np.asarray(self.config["roi"], dtype=np.float32)
        if (self.roi.ndim != 2 or self.roi.shape[1] != 2 or len(self.roi) < 3
                or not np.all((0 <= self.roi) & (self.roi <= 1))
                or not cv2.isContourConvex(self.roi)):
            raise ValueError("lane ROI must be a convex polygon in normalized coordinates")

        self.reference_y = float(self.config["reference_y"])
        self.camera_center_x = float(self.config["camera_center_x"])
        if cv2.pointPolygonTest(self.roi, (self.camera_center_x, self.reference_y), False) <= 0:
            raise ValueError("camera lane reference point must be inside the ROI")
        self.processing_width = int(self.config["processing_width"])
        if self.processing_width < 64:
            raise ValueError("processing_width must be at least 64")
        self.min_lane_width = float(self.config["min_lane_width"])
        self.max_lane_width = float(self.config["max_lane_width"])
        if not 0 < self.min_lane_width <= self.max_lane_width <= 1:
            raise ValueError("lane width limits must be ordered fractions of the image width")

        surface = self.config["surface_hsv"]
        self.geometry = "lane_markings" if surface is None else "road_surface"
        palette = self.config["marking_hsv"] if surface is None else {"road_edge": surface}
        self.marking_ranges = []
        for label, ranges in palette.items():
            ranges = np.asarray(ranges)
            if (not isinstance(label, str) or not label or ranges.ndim != 3
                    or ranges.shape[1:] != (2, 3) or not len(ranges)
                    or not np.all((ranges >= 0) & (ranges <= (179, 255, 255)))
                    or not np.all(ranges[:, 0] <= ranges[:, 1])):
                raise ValueError("invalid OpenCV HSV range for marking {!r}".format(label))
            self.marking_ranges.append((label, ranges.astype(np.uint8)))
        if not self.marking_ranges:
            raise ValueError("at least one lane marking HSV range is required")

    def detect(self, frame):
        """Return JSON-ready observations in normalized full-frame coordinates.

        ``center_error`` is center minus camera reference, in image widths. It
        is available for a validated boundary pair. ``confidence`` measures
        line support and is an evidence score, not a calibrated probability.
        """
        if (not isinstance(frame, np.ndarray) or frame.dtype != np.uint8
                or frame.ndim != 3 or frame.shape[2] != 3
                or min(frame.shape[:2]) < 32):
            raise ValueError("expected a BGR uint8 frame at least 32 by 32 pixels")
        height, width = frame.shape[:2]
        if width > self.processing_width:
            height = max(1, round(height * self.processing_width / width))
            width = self.processing_width
            frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)

        mask, markings, roi = self._color_mask(frame)
        lower_y, upper_y = self.roi[:, 1].min(), self.roi[:, 1].max()
        span = float(upper_y - lower_y) * (height - 1)
        result = self._result(self.geometry, "insufficient_markings")
        if self.geometry == "road_surface":
            return self._surface_result(mask, roi, result)

        segments = cv2.HoughLinesP(
            mask, 1, np.pi / 180, threshold=max(9, int(span * 0.12)),
            minLineLength=max(8, int(span * 0.11)), maxLineGap=max(2, int(span * 0.09)),
        )
        if segments is None:
            return result

        return self._marking_result(segments, mask, markings, span, lower_y, upper_y, result)

    def _result(self, geometry, reason):
        return {
            "status": "unknown",
            "reason": reason,
            "geometry": geometry,
            "left": None,
            "right": None,
            "center_error": None,
            "reference_y": self.reference_y,
            "confidence": 0.0,
        }
    def detect_mask(self, mask):
        """Find the observable corridor in an already segmented ego-lane mask."""
        if mask.ndim != 2 or min(mask.shape) < 32:
            raise ValueError("Expected a two-dimensional road mask at least 32 by 32")
        height, width = mask.shape
        mask = (mask > 0).astype(np.uint8) * 255
        if width > self.processing_width:
            size = self.processing_width, round(height * self.processing_width / width)
            mask = cv2.resize(mask, size, interpolation=cv2.INTER_NEAREST)
        roi = self._roi_mask(mask.shape)
        mask = cv2.bitwise_and(mask, roi)
        return self._surface_result(mask, roi, self._result("ego_lane_mask", "no_mask"))

    def _marking_result(self, segments, mask, markings, span, lower_y, upper_y, result):
        height, width = mask.shape
        rows = np.unique(np.rint(np.linspace(lower_y, upper_y, 25) * (height - 1)).astype(int))
        candidates = {"left": [], "right": []}
        row_centers = [_marking_centers(mask[y], width) for y in rows]
        segments = segments.reshape(-1, 4)
        vertical_spans = np.abs(segments[:, 3] - segments[:, 1])
        selected = np.argsort(-vertical_spans, kind="stable")[:48]
        for index in selected:
            x0, y0, x1, y1 = segments[index]
            dy = y1 - y0
            dx = x1 - x0
            if abs(dy) < max(5, span * 0.10, abs(dx) * 0.65):
                continue
            prediction = x0 + (rows - y0) * (dx / dy)
            boundary = self._find_boundary(prediction, rows, row_centers, markings)
            if boundary is None:
                continue
            offset = boundary["x_at_reference"] - self.camera_center_x
            if abs(offset) >= 0.025:
                side = "left" if offset < 0 else "right"
                candidates[side].append(boundary)

        left = self._best_boundary(candidates["left"])
        right = self._best_boundary(candidates["right"])
        result.update(left=left, right=right)
        if left and right:
            if self._consistent_pair(left, right):
                center = (left["x_at_reference"] + right["x_at_reference"]) / 2
                result.update(
                    status="pair", reason=None, center_error=center - self.camera_center_x,
                    confidence=min(left["confidence"], right["confidence"]),
                )
            else:
                result["reason"] = "inconsistent_pair"
        elif left or right:
            result.update(status="single", reason="one_boundary",
                          confidence=(left or right)["confidence"])
        return result

    def _surface_result(self, mask, roi, result):
        height, width = mask.shape
        x = int(round(self.camera_center_x * (width - 1)))
        y = int(round(self.reference_y * (height - 1)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), dtype=np.uint8))
        mask = cv2.bitwise_and(mask, roi)
        if mask[y, x] == 0:
            result["reason"] = "no_surface_at_reference"
            return result

        cv2.floodFill(mask, None, (x, y), 128)
        far_y = int(round(float(self.roi[:, 1].min()) * (height - 1)))
        rows = np.unique(np.rint(np.linspace(far_y, y, 25)).astype(int))
        left_points, right_points = [], []
        for row in rows[::-1]:
            starts, ends = _runs(mask[row] == 128)
            sizeable = ends - starts >= max(3, round(width * 0.04))
            starts, ends = starts[sizeable], ends[sizeable]
            if len(starts) > 1:
                result["reason"] = "ambiguous_surface"
                return result
            if len(starts) == 0:
                break
            left, right = int(starts[0]), int(ends[0] - 1)
            # Clipping at the camera or ROI border is not a visible road edge.
            if left == 0 or right == width - 1 or not (roi[row, left - 1] and roi[row, right + 1]):
                break
            left_points.append([left / (width - 1), row / (height - 1)])
            right_points.append([right / (width - 1), row / (height - 1)])

        span = (left_points[0][1] - left_points[-1][1]) if left_points else 0.0
        if span < 0.15:
            result["reason"] = "road_edges_not_visible"
            return result
        confidence = min(1.0, span / 0.35)
        boundary_class = "lane_edge" if result["geometry"] == "ego_lane_mask" else "road_edge"
        left, right = [{"points": points[::-1], "x_at_reference": points[0][0],
                        "marking": boundary_class, "confidence": confidence}
                       for points in (left_points, right_points)]
        if not self._consistent_pair(left, right):
            result["reason"] = "inconsistent_surface_width"
            return result
        center = (left["x_at_reference"] + right["x_at_reference"]) / 2
        result.update(status="pair", reason=None, left=left, right=right,
                      center_error=center - self.camera_center_x, confidence=confidence)
        return result

    def _roi_mask(self, shape):
        height, width = shape
        roi = np.zeros((height, width), dtype=np.uint8)
        points = np.rint(self.roi * (width - 1, height - 1)).astype(np.int32)
        cv2.fillConvexPoly(roi, points, 255)
        return roi

    def _color_mask(self, frame):
        height, width = frame.shape[:2]
        roi = self._roi_mask((height, width))
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        markings = np.zeros((height, width), dtype=np.int32)
        mask = np.zeros((height, width), dtype=np.uint8)
        for index, (_, ranges) in enumerate(self.marking_ranges, start=1):
            for lower, upper in ranges:
                selected = cv2.bitwise_and(cv2.inRange(hsv, lower, upper), roi)
                markings[(selected != 0) & (markings == 0)] = index
                cv2.bitwise_or(mask, selected, dst=mask)
        return mask, markings, roi

    def _find_boundary(self, prediction, rows, row_centers, markings):
        height, width = markings.shape
        radius = max(3, width * 0.035)
        votes = []
        for y, centers, x in zip(rows, row_centers, prediction):
            if len(centers):
                nearest = centers[np.argmin(abs(centers - x))]
                if abs(nearest - x) <= radius:
                    votes.append((y, nearest))
        if len(votes) < 6:
            return None

        pixels = np.asarray(votes)
        ys = pixels[:, 0] / (height - 1)
        xs = pixels[:, 1] / (width - 1)
        span = ys[-1] - ys[0]
        if span < 0.15 or self.reference_y < ys[0] or self.reference_y > ys[-1] + 0.07:
            return None
        # Extending by at most 7% of the frame height allows a short dashed gap
        # near the reference while retaining the range of observed points.
        degree = 2 if span >= 0.23 and len(votes) >= 10 else 1
        coefficients = np.polyfit(ys - self.reference_y, xs, degree)
        x_at_reference = float(coefficients[-1])
        if not 0 < x_at_reference < 1:
            return None
        residual = xs - np.polyval(coefficients, ys - self.reference_y)
        rmse = float(np.sqrt(np.mean(residual ** 2)))
        if rmse > 0.024:
            return None
        path_y = np.linspace(ys[0], ys[-1], num=8)
        path_x = np.clip(np.polyval(coefficients, path_y - self.reference_y), 0, 1)
        labels = markings[pixels[:, 0], pixels[:, 1]]
        marking_index = int(np.argmax(np.bincount(labels)[1:]))
        confidence = min(1.0, span / 0.40) * min(1.0, len(votes) / 16) * (1 - rmse / 0.048)
        return {
            "points": np.column_stack((path_x, path_y)).tolist(),
            "x_at_reference": x_at_reference,
            "marking": self.marking_ranges[marking_index][0],
            "confidence": float(confidence),
        }

    def _best_boundary(self, boundaries):
        if boundaries:
            return max(boundaries, key=lambda candidate: (
                candidate["confidence"] - 0.20 * abs(candidate["x_at_reference"] - self.camera_center_x)
            ))
        return None

    def _consistent_pair(self, left, right):
        width = right["x_at_reference"] - left["x_at_reference"]
        if not self.min_lane_width <= width <= self.max_lane_width:
            return False
        left_points = np.asarray(left["points"])
        right_points = np.asarray(right["points"])
        near_y = min(self.reference_y, left_points[-1, 1], right_points[-1, 1])
        far_y = max(left_points[0, 1], right_points[0, 1])
        if near_y - far_y < 0.12:
            return False
        overlap = np.linspace(far_y, near_y, 6)
        widths = (np.interp(overlap, right_points[:, 1], right_points[:, 0])
                  - np.interp(overlap, left_points[:, 1], left_points[:, 0]))
        return bool(np.all((widths > 0.03) & (widths <= width + 0.08)))


def _marking_centers(row, width):
    """Find painted runs short enough to be longitudinal markings."""
    starts, ends = _runs(row > 0)
    plausible = (ends - starts >= 2) & (ends - starts <= width * 0.10)
    return (starts[plausible] + ends[plausible] - 1) // 2


def _runs(selected):
    bounds = np.flatnonzero(np.diff(np.r_[False, selected, False]))
    return bounds[::2], bounds[1::2]


class LaneMaskModel:
    """Static RGB ONNX model returning one ego-lane logit per pixel."""

    def __init__(self, model, providers=None):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        providers = providers or ["CPUExecutionProvider"]
        self.session = ort.InferenceSession(str(model), sess_options=options, providers=providers)
        if self.session.get_providers()[0] != providers[0]:
            raise RuntimeError("Could not initialize {} for lane model".format(providers[0]))
        self.session.disable_fallback()
        self.input, = self.session.get_inputs()
        output, = self.session.get_outputs()
        shape = self.input.shape
        if (self.input.type != "tensor(float)" or len(shape) != 4 or shape[:2] != [1, 3]
                or not all(isinstance(n, int) and n >= 32 for n in shape[2:])
                or output.shape != [1, 1, shape[2], shape[3]]):
            raise ValueError("Expected static RGB [1,3,H,W] input and [1,1,H,W] lane logits")
        self.height, self.width = shape[2:]

    def mask(self, frame):
        blob = cv2.dnn.blobFromImage(frame, 1.0 / 255.0, (self.width, self.height), swapRB=True)
        output, = self.session.run(None, {self.input.name: blob})
        if not np.isfinite(output).all():
            raise RuntimeError("Lane model output contains non-finite values")
        height, width = frame.shape[:2]
        return cv2.resize((output[0, 0] > 0).astype(np.uint8), (width, height),
                          interpolation=cv2.INTER_NEAREST)
