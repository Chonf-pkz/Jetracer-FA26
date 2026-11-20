"""Convert paired binary lane boundaries to a normalized steering command.

Confidence describes geometric support only; it is not a safety probability.
"""

import math

import numpy as np


class NoLaneDetectedError(ValueError):
    """The mask does not contain enough valid paired boundary rows."""


DEFAULTS = {
    'threshold': 0.5, 'roi_top_fraction': 0.5, 'min_rows': 4,
    'min_boundary_width_fraction': 0.1, 'max_boundary_width_fraction': 0.95,
    'lookahead_fraction': 0.65, 'steering_gain': 1.0,
}


def validate_geometry_config(config):
    if not isinstance(config, dict):
        raise ValueError('segmentation configuration must be a dictionary')
    result = dict(DEFAULTS)
    result.update(config)
    for name in DEFAULTS:
        value = result[name]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
            raise ValueError('segmentation.{} must be finite'.format(name))
    if not 0 < result['threshold'] < 1:
        raise ValueError('segmentation.threshold must be between zero and one')
    if not 0 <= result['roi_top_fraction'] < 1:
        raise ValueError('segmentation.roi_top_fraction must be in [0, 1)')
    if not isinstance(result['min_rows'], int) or result['min_rows'] < 2:
        raise ValueError('segmentation.min_rows must be an integer >= 2')
    if not 0 <= result['lookahead_fraction'] <= 1:
        raise ValueError('segmentation.lookahead_fraction must be in [0, 1]')
    if not 0 < result['min_boundary_width_fraction'] < result['max_boundary_width_fraction'] <= 1:
        raise ValueError('segmentation boundary width fractions must be ordered within (0, 1]')
    if result['steering_gain'] <= 0:
        raise ValueError('segmentation.steering_gain must be positive')
    return result


def mask_to_steering(mask, config=None):
    config = validate_geometry_config(config or {})
    mask = np.asarray(mask)
    if mask.ndim != 2 or min(mask.shape) < 2 or not np.isfinite(mask).all():
        raise ValueError('Lane mask must be a finite two-dimensional image')
    height, width = mask.shape
    top = int(height * config['roi_top_fraction'])
    points, widths = [], []
    for y in range(top, height):
        xs = np.flatnonzero(mask[y] > 0)
        if xs.size < 2:
            continue
        # A filled region is not a pair of lane-boundary annotations.
        breaks = np.flatnonzero(np.diff(xs) > 1)
        if not breaks.size:
            continue
        first = xs[:breaks[0] + 1]
        last = xs[breaks[-1] + 1:]
        left, right = float(np.mean(first)), float(np.mean(last))
        span = (right - left) / float(width - 1)
        if config['min_boundary_width_fraction'] <= span <= config['max_boundary_width_fraction']:
            points.append((y, (left + right) / 2.0))
            widths.append(right - left)
    if len(points) < config['min_rows']:
        raise NoLaneDetectedError('No lane: insufficient rows with paired lane boundaries')
    points = np.asarray(points, dtype=np.float64)
    line = np.polyfit(points[:, 0], points[:, 1], 1)
    target_y = (height - 1) * config['lookahead_fraction']
    target_y = float(np.clip(target_y, points[0, 0], points[-1, 0]))
    center = float(np.polyval(line, target_y))
    steering = (center / float(width - 1) * 2 - 1) * config['steering_gain']
    support = len(points) / float(height - top)
    consistency = max(0.0, 1.0 - float(np.std(widths)) / max(float(np.mean(widths)), 1.0))
    return {'steering': float(np.clip(steering, -1, 1)),
            'lane_confidence': float(np.clip(support * consistency, 0, 1)),
            'lane_center_x': center, 'valid_lane_rows': len(points)}
