"""Portable Q-table for PilotNet's optional throttle risk floor."""

import hashlib
import json
import math
from bisect import bisect_right
from pathlib import Path

from .controller import SPEEDTRACK_CONTROLLER_OPTIONS


RISK_LEVELS = (0.0, 0.35, 0.65, 1.0)
_KIND = 'speedtrack_throttle_q'
_MODEL_ID = 'pilotnet'

# These bins and their order define the observation schema for version 1.
_STEERING_BINS = (0.14, 0.32, 0.52, 0.75)
_TREND_BINS = (-0.04, 0.04)
_LAG_BINS = (0.15, 0.35)
_THROTTLE_BINS = (0.55, 0.80)
_BINS = (_STEERING_BINS, _TREND_BINS, _LAG_BINS, _THROTTLE_BINS)
STATE_COUNT = 5 * 3 * 3 * 3


def state_index(raw_steering, previous_raw, applied_steering, applied_throttle, dt, max_throttle):
    """Encode signals available on the car before updating the controller."""
    previous_raw = raw_steering if previous_raw is None else previous_raw
    values = (raw_steering, previous_raw, applied_steering, applied_throttle, dt, max_throttle)
    if not all(math.isfinite(value) for value in values) or dt <= 0 or max_throttle <= 0:
        raise ValueError('Throttle policy needs finite signals and positive dt/max throttle')
    if (any(abs(steering) > 1 for steering in values[:3])
            or not 0 <= applied_throttle <= 1 or max_throttle > 1):
        raise ValueError('Throttle policy requires normalized controls')

    # Express the slope as change per nominal 30 Hz tick. Bound dt to the same
    # interval as the controller so a stalled camera cannot scale it arbitrarily.
    dt = max(1.0 / 120.0, min(0.2, dt))
    magnitude = abs(raw_steering)
    trend = (magnitude - abs(previous_raw)) / (30.0 * dt)
    lag = abs(raw_steering - applied_steering)
    throttle_fraction = applied_throttle / max_throttle

    index = 0
    for value, bins in zip((magnitude, trend, lag, throttle_fraction), _BINS):
        index = index * (len(bins) + 1) + bisect_right(bins, value)
    return index


class ThrottlePolicy(object):
    """Validate a trained policy and return a bounded external risk floor."""

    def __init__(self, document, sha256=None):
        if (
            not isinstance(document, dict)
            or type(document.get('schema_version')) is not int
            or document['schema_version'] != 1
            or document.get('kind') != _KIND
            or document.get('model_id') != _MODEL_ID
        ):
            raise ValueError('Expected Speedtrack throttle policy v1 for PilotNet')

        metadata = document.get('metadata')
        if not isinstance(metadata, dict) or metadata.get('controller_options') != SPEEDTRACK_CONTROLLER_OPTIONS:
            raise ValueError('Throttle policy controller options differ from this Speedtrack runtime')

        minimum = document.get('min_throttle')
        maximum = document.get('max_throttle')
        if (
            type(minimum) not in (float, int)
            or type(maximum) not in (float, int)
            or not 0 <= minimum < maximum <= 1
        ):
            raise ValueError('Throttle policy needs 0 <= min_throttle < max_throttle <= 1')

        table = document.get('table')
        if not isinstance(table, list) or len(table) != STATE_COUNT:
            raise ValueError('Throttle policy requires {} table entries'.format(STATE_COUNT))
        if any(action is not None and (type(action) is not int or not 0 <= action < len(RISK_LEVELS))
               for action in table):
            raise ValueError('Throttle policy table must contain action indices or null')

        self._minimum = float(minimum)
        self._maximum = float(maximum)
        self._table = tuple(table)
        self.identity = {
            'kind': _KIND,
            'model_id': _MODEL_ID,
            'sha256': sha256,
            'min_throttle': self._minimum,
            'max_throttle': self._maximum,
        }

    @classmethod
    def load(cls, path):
        content = Path(path).read_bytes()
        return cls(json.loads(content.decode('utf-8')), hashlib.sha256(content).hexdigest())

    def supports_limits(self, min_throttle, max_throttle):
        return (math.isclose(min_throttle, self._minimum, rel_tol=0, abs_tol=1e-6)
                and math.isclose(max_throttle, self._maximum, rel_tol=0, abs_tol=1e-6))

    def recommend(self, raw_steering, previous_raw, applied_steering, applied_throttle,
                  dt, min_throttle, max_throttle):
        """Return None for an unsupported state or a different throttle range."""
        if not self.supports_limits(min_throttle, max_throttle):
            return None
        index = state_index(raw_steering, previous_raw, applied_steering, applied_throttle, dt, max_throttle)
        action = self._table[index]
        return None if action is None else RISK_LEVELS[action]
