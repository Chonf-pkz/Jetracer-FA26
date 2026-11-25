"""Steering-angle calibration from hand-measured wheel angles.

The notebook sets a normalized steering command on a stationary car, a person
measures the real wheel angle (protractor or phone angle app), and this module
fits ``angle_deg = slope * command + intercept``.  Pure Python so it runs on the
Nano (Python 3.6) and in tests without hardware.
"""

import json
import math
import os
from pathlib import Path

DEFAULT_MAX_DEG = 30.0
MIN_POINTS = 3
MAX_PLAUSIBLE_DEG = 60.0


def fit_steering_calibration(points):
    """Fit measured angle against command.

    ``points`` is an iterable of ``(command, measured_deg)``. Positive degrees
    mean the wheels turn the same way a positive command does. Needs at least
    three points that include both signs of command; the command spread must be
    nonzero. Returns a JSON-serializable dict.
    """
    cleaned = []
    for command, degrees in points:
        command, degrees = float(command), float(degrees)
        if not (math.isfinite(command) and math.isfinite(degrees)):
            raise ValueError('Calibration points must be finite')
        if abs(command) > 1.0:
            raise ValueError('Steering command must be within [-1, 1]')
        if abs(degrees) > MAX_PLAUSIBLE_DEG:
            raise ValueError('Measured angle {:.1f} deg is implausible; check units'.format(degrees))
        cleaned.append((command, degrees))
    if len(cleaned) < MIN_POINTS:
        raise ValueError('Need at least {} measured points'.format(MIN_POINTS))
    if not (any(c < 0 for c, _ in cleaned) and any(c > 0 for c, _ in cleaned)):
        raise ValueError('Measure at least one left (negative) and one right (positive) command')
    count = float(len(cleaned))
    mean_x = sum(c for c, _ in cleaned) / count
    mean_y = sum(d for _, d in cleaned) / count
    variance = sum((c - mean_x) ** 2 for c, _ in cleaned)
    if variance < 1e-9:
        raise ValueError('Commands are all identical; cannot fit a slope')
    slope = sum((c - mean_x) * (d - mean_y) for c, d in cleaned) / variance
    intercept = mean_y - slope * mean_x
    if abs(slope) < 1.0:
        raise ValueError('Fitted full-lock angle below 1 deg; measurements look wrong')
    residuals = [d - (slope * c + intercept) for c, d in cleaned]
    rmse = math.sqrt(sum(r * r for r in residuals) / count)
    return {
        'schema_version': 1,
        'max_deg': abs(slope),
        'slope_sign': 1 if slope > 0 else -1,
        'center_offset_command': -intercept / slope,
        'center_offset_deg': intercept,
        'rmse_deg': rmse,
        'max_abs_residual_deg': max(abs(r) for r in residuals),
        'point_count': len(cleaned),
        'points': [{'command': c, 'measured_deg': d} for c, d in cleaned],
    }


def save_calibration(path, result):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.json.tmp')
    with temporary.open('w', encoding='utf-8') as handle:
        json.dump(result, handle, indent=2, sort_keys=True, allow_nan=False)
        handle.write('\n')
    os.replace(str(temporary), str(path))


def load_max_deg(path, default=DEFAULT_MAX_DEG):
    """Return ``max_deg`` from a saved calibration, or ``default`` when unusable."""
    try:
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        value = float(data['max_deg'])
    except (OSError, ValueError, KeyError, TypeError):
        return default
    return value if math.isfinite(value) and 1.0 <= value <= MAX_PLAUSIBLE_DEG else default


def steering_to_degrees(steering, max_deg=DEFAULT_MAX_DEG):
    return float(steering) * float(max_deg)


def angle_error_degrees(metrics, max_deg):
    """Convert normalized ``steering_metrics`` output to degrees (None-safe)."""
    keys = ('mae', 'rmse', 'median_absolute_error', 'p95_absolute_error', 'bias')
    result = {'max_deg': float(max_deg)}
    for key in keys:
        value = metrics.get(key)
        result[key + '_deg'] = None if value is None else float(value) * float(max_deg)
    return result
