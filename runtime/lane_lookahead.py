"""Measure paired lane markings on a calibrated ground plane.

The calibration is valid for one camera resolution and pose. Ground x points
right from the vehicle centreline and y points forward. Lane width is measured
between the marking centres. Clearance combines a near-field estimate of the
vehicle's margin with the space available along the observed lane ahead.
"""

import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np


_SAMPLE_COUNT = 15
_HALF_FIELD_COLUMNS = 128
_LANE_WIDTH_COLUMNS = 64
_CURVE_FIT_SAMPLES = 7


def _number(value, label):
    if type(value) not in (float, int):
        raise ValueError('{} must be finite'.format(label))
    try:
        value = float(value)
    except OverflowError:
        raise ValueError('{} must be finite'.format(label)) from None
    if not math.isfinite(value):
        raise ValueError('{} must be finite'.format(label))
    return value


def _points(data, label):
    if not isinstance(data, list) or len(data) != 4 or any(
        not isinstance(point, list) or len(point) != 2 for point in data
    ):
        raise ValueError('{} requires four coordinate pairs'.format(label))
    points = np.asarray([[_number(value, label) for value in point] for point in data])
    if np.any(np.abs(points) > np.finfo(np.float32).max):
        raise ValueError('{} coordinates are out of range'.format(label))
    points = points.astype(np.float32)
    if len(cv2.convexHull(points)) != 4:
        raise ValueError('{} requires a nondegenerate quadrilateral'.format(label))
    return points


def _color_ranges(data):
    if not isinstance(data, list) or not data:
        raise ValueError('hsv_ranges requires at least one pair of HSV bounds')
    result = []
    for item in data:
        if not isinstance(item, list) or len(item) != 2 or any(
            not isinstance(bound, list) or len(bound) != 3 for bound in item
        ):
            raise ValueError('Each HSV range requires lower and upper HSV triples')
        if any(type(value) is not int for bound in item for value in bound):
            raise ValueError('HSV values must be integers')
        low, high = item
        if any(not 0 <= lo <= hi <= limit for lo, hi, limit in zip(low, high, (179, 255, 255))):
            raise ValueError('HSV range must be ordered within OpenCV HSV bounds')
        result.append((np.asarray(low, dtype=np.uint8), np.asarray(high, dtype=np.uint8)))
    return tuple(result)


class LaneLookahead(object):
    """Return metric samples only when paired markings span the calibrated horizon."""

    @classmethod
    def load(cls, path):
        content = Path(path).read_bytes()
        return cls(json.loads(content.decode('utf-8-sig')), hashlib.sha256(content).hexdigest())

    def __init__(self, calibration, sha256=None):
        if (not isinstance(calibration, dict) or type(calibration.get('schema_version')) is not int
                or calibration['schema_version'] != 1):
            raise ValueError('Expected lane lookahead calibration v1')
        self.sha256 = sha256
        size = calibration.get('frame_size')
        if (not isinstance(size, list) or len(size) != 2
                or any(type(value) is not int or value < 2 for value in size)):
            raise ValueError('frame_size requires positive integer width and height')
        width, height = size
        self._frame_shape = (height, width, 3)
        image = _points(calibration.get('image_points'), 'image_points')
        ground = _points(calibration.get('ground_points_m'), 'ground_points_m')
        if np.any(image < 0) or np.any(image > [width - 1, height - 1]):
            raise ValueError('image_points must be inside the configured frame')
        self._lane_width = _number(calibration.get('lane_width_m'), 'lane_width_m')
        self._half_width = _number(calibration.get('vehicle_half_width_m'), 'vehicle_half_width_m')
        near = _number(calibration.get('near_m'), 'near_m')
        far = _number(calibration.get('far_m'), 'far_m')
        if not 0 < self._half_width < self._lane_width / 2:
            raise ValueError('vehicle_half_width_m must be smaller than half the lane width')
        tolerance = 1e-6
        if not 0 < near < far or near < np.min(ground[:, 1]) - tolerance or far > np.max(ground[:, 1]) + tolerance:
            raise ValueError('Require 0 < near_m < far_m inside the calibrated forward span')
        self._ranges = _color_ranges(calibration.get('hsv_ranges'))

        self._size = (2 * _HALF_FIELD_COLUMNS + 1, _SAMPLE_COUNT)
        self._x_step = self._lane_width / _LANE_WIDTH_COLUMNS
        self._distance = np.linspace(near, far, _SAMPLE_COUNT)
        y_scale = (_SAMPLE_COUNT - 1) / (far - near)
        ground_to_grid = np.asarray([[1 / self._x_step, 0, _HALF_FIELD_COLUMNS],
                                     [0, y_scale, -near * y_scale], [0, 0, 1]])
        self._image_to_grid = ground_to_grid @ cv2.getPerspectiveTransform(image, ground)
        if not np.isfinite(self._image_to_grid).all() or np.linalg.matrix_rank(self._image_to_grid) != 3:
            raise ValueError('Calibration perspective transform is singular')

        # Reject markings outside the area actually covered by calibration.
        # Masking an edge can manufacture narrow strokes, so pairs must also
        # have valid, unpainted pixels to the left and right of both markings.
        polygon = cv2.perspectiveTransform(cv2.convexHull(ground), ground_to_grid)
        if np.max(np.abs(polygon)) >= np.iinfo(np.int32).max:
            raise ValueError('Calibration projects outside the supported raster')
        ground_mask = np.zeros(self._size[::-1], dtype=np.uint8)
        cv2.fillConvexPoly(ground_mask, np.rint(polygon).astype(np.int32), 1)
        raster_x, raster_y = np.meshgrid(np.arange(self._size[0]), np.arange(self._size[1]))
        grid = np.stack((raster_x, raster_y, np.ones_like(raster_x)), axis=-1)
        projected = grid @ np.linalg.inv(self._image_to_grid).T
        homogeneous = projected[:, :, 2]
        calibrated = homogeneous[ground_mask != 0]
        if not calibrated.size or (np.min(calibrated) <= 0 <= np.max(calibrated)):
            raise ValueError('Calibration crosses the camera horizon')
        with np.errstate(divide='ignore', invalid='ignore'):
            source = projected[:, :, :2] / homogeneous[:, :, None]
        self._valid = (ground_mask != 0) & (source >= 0).all(axis=2) & (
            source <= [width - 1, height - 1]
        ).all(axis=2)

        self._curve_fits = []
        for row, distance in enumerate(self._distance):
            start = max(0, min(row - _CURVE_FIT_SAMPLES // 2, _SAMPLE_COUNT - _CURVE_FIT_SAMPLES))
            window = slice(start, start + _CURVE_FIT_SAMPLES)
            y = self._distance[window] - distance
            basis = np.column_stack((y**2, y, np.ones(y.size)))
            self._curve_fits.append((window, np.linalg.pinv(basis), basis))

    def observe(self, frame_bgr):
        """Return ordered (distance, signed curvature, clearance) tuples or no observation."""
        if not isinstance(frame_bgr, np.ndarray) or frame_bgr.dtype != np.uint8 or frame_bgr.shape != self._frame_shape:
            return ()
        birdseye = cv2.warpPerspective(frame_bgr, self._image_to_grid, self._size, flags=cv2.INTER_NEAREST)
        hsv = cv2.cvtColor(birdseye, cv2.COLOR_BGR2HSV)
        marked = np.zeros(self._size[::-1], dtype=np.uint8)
        for lower, upper in self._ranges:
            marked |= cv2.inRange(hsv, lower, upper)
        marked = (marked != 0) & self._valid

        centers, widths, inner_widths = [], [], []
        near_margin = None
        for line, valid in zip(marked, self._valid):
            edges = np.flatnonzero(np.diff(np.concatenate(([False], line, [False]))))
            strokes = [(start, stop) for start, stop in edges.reshape(-1, 2) if stop - start >= 2]
            if len(strokes) != 2:
                return ()
            if any(start == 0 or stop == line.size or not valid[start - 1] or not valid[stop]
                   or stop - start > .25 * _LANE_WIDTH_COLUMNS for start, stop in strokes):
                return ()
            (left_start, left_stop), (right_start, right_stop) = strokes
            left_center = (left_start + left_stop - 1) / 2
            right_center = (right_start + right_stop - 1) / 2
            width = (right_center - left_center) * self._x_step
            if not .65 * self._lane_width <= width <= 1.45 * self._lane_width:
                return ()
            centers.append(((left_center + right_center) / 2 - _HALF_FIELD_COLUMNS) * self._x_step)
            widths.append(width)
            inner_widths.append((right_start - left_stop) * self._x_step)
            if near_margin is None:
                near_margin = min(_HALF_FIELD_COLUMNS - left_stop + .5, right_start - _HALF_FIELD_COLUMNS - .5)
                near_margin *= self._x_step

        if (np.max(np.abs(np.diff(centers))) > .30 * self._lane_width
                or np.max(np.abs(np.diff(widths))) > .25 * self._lane_width):
            return ()
        result = []
        for distance, width, (window, fit, basis) in zip(self._distance, inner_widths, self._curve_fits):
            local = np.asarray(centers[window])
            coefficients = fit @ local
            if np.max(np.abs(basis @ coefficients - local)) > .06 * self._lane_width:
                return ()
            quadratic, slope, _ = coefficients
            slope_scale = math.hypot(1.0, slope)
            curvature = 2 * quadratic / slope_scale**3
            if not result:
                near_margin /= slope_scale
            gap = min(near_margin, width / (2 * slope_scale)) - self._half_width
            result.append((float(distance), float(curvature), float(gap)))
        return tuple(result)
