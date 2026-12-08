"""Measure camera pitch and roll relative to a flat checkerboard on the track.

Use varied checkerboard poses for the one-time lens calibration. Then put the
board flat at track level for each measurement, where its upward normal defines
the reference plane. Pitch is positive when the optical axis points down. Roll
is positive when the board's upward normal leans right in the camera image.
"""

import math
from numbers import Integral, Real

import cv2
import numpy as np


PATTERN_SIZE = (9, 6)
MIN_CALIBRATION_SAMPLES = 8
_SCHEMA_VERSION = 1
_CORNER_COUNT = PATTERN_SIZE[0] * PATTERN_SIZE[1]
_MAX_CALIBRATION_ERROR_PX = 2.0
_MAX_POSE_ERROR_PX = 3.0
_MIN_POSE_SPREAD_DEG = 12.0


def _image_size(value):
    if (not isinstance(value, (list, tuple)) or len(value) != 2
            or any(isinstance(axis, bool) or not isinstance(axis, Integral) or axis <= 0
                   for axis in value)):
        raise ValueError('Expected image size [width, height] in pixels')
    return tuple(int(axis) for axis in value)


def _square_size(value):
    if not isinstance(value, Real) or isinstance(value, bool) or not math.isfinite(value) or value <= 0:
        raise ValueError('Checkerboard square size must be positive millimetres')
    return float(value)


def _frame_size(frame):
    if (not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or not frame.size
            or (frame.ndim != 2 and (frame.ndim != 3 or frame.shape[2] != 3))):
        raise ValueError('Expected a grayscale or BGR uint8 camera frame')
    return frame.shape[1], frame.shape[0]


def _checked_corners(corners, image_size):
    try:
        points = np.asarray(corners, dtype=np.float32)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError('Invalid checkerboard corners') from error
    if points.shape not in ((_CORNER_COUNT, 1, 2), (_CORNER_COUNT, 2)) or not np.isfinite(points).all():
        raise ValueError('Expected all {} checkerboard corners'.format(_CORNER_COUNT))
    points = np.ascontiguousarray(points.reshape(_CORNER_COUNT, 2))
    width, height = image_size
    if ((points < 0).any() or (points[:, 0] >= width).any() or (points[:, 1] >= height).any()):
        raise ValueError('Keep the entire checkerboard visible in the frame')
    columns = PATTERN_SIZE[0]
    outline = points[[0, columns - 1, _CORNER_COUNT - 1, _CORNER_COUNT - columns]]
    if cv2.contourArea(outline) < 0.01 * width * height:
        raise ValueError('Move the checkerboard closer and show its full surface')
    return points.reshape(_CORNER_COUNT, 1, 2)


def find_corners(frame):
    """Return all refined internal corners of a 10-by-7-square checkerboard."""
    image_size = _frame_size(frame)
    try:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        found, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, flags)
        if not found:
            raise ValueError('Cannot see the full checkerboard (9 by 6 internal corners)')
        criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
        refined = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
    except cv2.error as error:
        raise ValueError('OpenCV could not detect the checkerboard') from error
    return _checked_corners(refined, image_size)


def _object_points(square_size_mm):
    columns, rows = PATTERN_SIZE
    points = np.zeros((_CORNER_COUNT, 3), dtype=np.float32)
    points[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2) * square_size_mm
    return points


def _rms_distance(left, right):
    return float(np.sqrt(np.mean(np.sum((left - right) ** 2, axis=-1))))


def _distinct_samples(samples, image_size):
    distinct = []
    # Compare both orderings of the symmetric board before counting a new view.
    minimum_shift_px = 0.015 * math.hypot(*image_size)
    for sample in samples:
        points = _checked_corners(sample, image_size)
        if all(min(_rms_distance(points, other), _rms_distance(points[::-1], other))
               >= minimum_shift_px for other in distinct):
            distinct.append(points)
    if len(distinct) < MIN_CALIBRATION_SAMPLES:
        raise ValueError('Capture at least {} distinct checkerboard views'.format(MIN_CALIBRATION_SAMPLES))
    return distinct


def _intrinsics(camera_matrix, dist_coeffs, image_size):
    try:
        camera_matrix = np.asarray(camera_matrix, dtype=np.float64)
        dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError('Invalid checkerboard camera intrinsics') from error
    if (camera_matrix.shape != (3, 3) or dist_coeffs.size not in (4, 5, 8, 12, 14)
            or not np.isfinite(camera_matrix).all() or not np.isfinite(dist_coeffs).all()
            or not np.allclose(camera_matrix[2], [0, 0, 1])
            or not np.allclose([camera_matrix[0, 1], camera_matrix[1, 0]], [0, 0])):
        raise ValueError('Invalid checkerboard camera intrinsics')
    width, height = image_size
    fx, fy = camera_matrix[0, 0], camera_matrix[1, 1]
    principal_x, principal_y = camera_matrix[:2, 2]
    scale = max(image_size)
    if (not all(0.10 * scale <= focal <= 8.0 * scale for focal in (fx, fy))
            or not 0.55 <= fx / fy <= 1.8
            or not 0 <= principal_x < width or not 0 <= principal_y < height):
        raise ValueError('Unreliable camera intrinsics; vary board tilt and position')
    return camera_matrix, dist_coeffs


def validate_calibration(calibration):
    """Validate a persisted calibration and return a normalized JSON-safe copy."""
    if (not isinstance(calibration, dict) or type(calibration.get('schema_version')) is not int
            or calibration['schema_version'] != _SCHEMA_VERSION):
        raise ValueError('Missing or incompatible camera calibration')
    image_size = _image_size(calibration.get('image_size'))
    square_size_mm = _square_size(calibration.get('square_size_mm'))
    camera_matrix, dist_coeffs = _intrinsics(calibration.get('camera_matrix'),
                                             calibration.get('dist_coeffs'), image_size)
    sample_count = calibration.get('sample_count')
    error_px = calibration.get('reprojection_error_px')
    if (not isinstance(sample_count, Integral) or sample_count < MIN_CALIBRATION_SAMPLES
            or not isinstance(error_px, Real) or isinstance(error_px, bool)
            or not math.isfinite(error_px) or not 0 <= error_px <= _MAX_CALIBRATION_ERROR_PX):
        raise ValueError('Unreliable camera calibration')
    return {
        'schema_version': _SCHEMA_VERSION,
        'camera_matrix': camera_matrix.tolist(),
        'dist_coeffs': dist_coeffs.tolist(),
        'image_size': list(image_size),
        'square_size_mm': square_size_mm,
        'sample_count': int(sample_count),
        'reprojection_error_px': float(error_px),
    }


def calibrate(samples, image_size, square_size_mm):
    """Calibrate with refined corner arrays and return JSON-safe intrinsics."""
    image_size = _image_size(image_size)
    square_size_mm = _square_size(square_size_mm)
    samples = _distinct_samples(samples, image_size)
    points = _object_points(square_size_mm)
    try:
        error_px, camera_matrix, dist_coeffs, rotations, translations = cv2.calibrateCamera(
            [points] * len(samples), samples, image_size, None, None,
        )
        normals = np.asarray([cv2.Rodrigues(rotation)[0][:, 2] for rotation in rotations])
        reprojection_errors = []
        for sample, rotation, translation in zip(samples, rotations, translations):
            projection, _ = cv2.projectPoints(points, rotation, translation, camera_matrix, dist_coeffs)
            reprojection_errors.append(_rms_distance(sample, projection))
    except cv2.error as error:
        raise ValueError('OpenCV could not calibrate the checkerboard views') from error
    if (not math.isfinite(error_px) or error_px > _MAX_CALIBRATION_ERROR_PX
            or any(not math.isfinite(error) or error > _MAX_POSE_ERROR_PX
                   for error in reprojection_errors)):
        raise ValueError('Checkerboard reprojection error is too high; recapture sharp images')
    minimum_dot = np.min(np.abs(normals.dot(normals.T)))
    if minimum_dot > math.cos(math.radians(_MIN_POSE_SPREAD_DEG)):
        raise ValueError('Tilt the checkerboard to capture different viewpoints')
    return validate_calibration({
        'schema_version': _SCHEMA_VERSION,
        'camera_matrix': camera_matrix,
        'dist_coeffs': dist_coeffs,
        'image_size': image_size,
        'square_size_mm': square_size_mm,
        'sample_count': len(samples),
        'reprojection_error_px': error_px,
    })


def measure(frame, calibration):
    """Measure pitch and roll from a checkerboard laid flat on the track."""
    calibration = validate_calibration(calibration)
    if _frame_size(frame) != tuple(calibration['image_size']):
        raise ValueError('Camera resolution differs from calibration; recalibrate at this resolution')
    camera_matrix = np.asarray(calibration['camera_matrix'], dtype=np.float64)
    dist_coeffs = np.asarray(calibration['dist_coeffs'], dtype=np.float64)
    corners = find_corners(frame)
    points = _object_points(calibration['square_size_mm'])
    try:
        solved, rotation, translation = cv2.solvePnP(points, corners, camera_matrix, dist_coeffs)
        if not solved:
            raise ValueError('Could not estimate the checkerboard pose')
        rotation_matrix, _ = cv2.Rodrigues(rotation)
        projection, _ = cv2.projectPoints(points, rotation, translation, camera_matrix, dist_coeffs)
    except cv2.error as error:
        raise ValueError('OpenCV could not estimate the checkerboard pose') from error
    reprojection_error_px = _rms_distance(corners, projection)
    if not math.isfinite(reprojection_error_px) or reprojection_error_px > _MAX_POSE_ERROR_PX:
        raise ValueError('Checkerboard reprojection error is too high; check the board and calibration')
    center = translation.reshape(3)
    if np.any(points.dot(rotation_matrix[2]) + center[2] <= 0):
        raise ValueError('Invalid checkerboard pose')
    normal = rotation_matrix[:, 2]
    # Camera above the track: point the normal from the board toward the lens.
    if normal.dot(-center) < 0:
        normal = -normal
    right, down, forward = normal.tolist()
    return {
        'pitch_deg': math.degrees(math.atan2(-forward, math.hypot(right, down))),
        'roll_deg': math.degrees(math.atan2(right, -down)),
        'reprojection_error_px': reprojection_error_px,
    }
