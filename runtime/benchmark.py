"""Stream software measurements and operator observations to durable run files."""

import copy
import csv
import datetime
from collections import deque
import json
import math
import os
import random
import threading
import time
import uuid
from pathlib import Path


TIMING_FIELDS = ('preprocess_ms', 'inference_ms', 'postprocess_ms', 'total_ms',
                 'callback_to_command_ms')
FRAME_FIELDS = ('timestamp_utc', 'monotonic_s', 'time_s', 'frame_id', 'steering',
                'throttle') + TIMING_FIELDS + ('safety_stop', 'extra_json')
EVENT_FIELDS = ('timestamp_utc', 'monotonic_s', 'time_s', 'kind', 'details_json')


def _utcnow():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def _json_default(value):
    if isinstance(value, Path):
        return str(value)
    if hasattr(value, 'item'):
        return value.item()
    raise TypeError('Cannot serialize {}'.format(type(value).__name__))


def _atomic_json(path, data):
    temporary = path.with_suffix('.json.tmp')
    with temporary.open('w', encoding='utf-8') as handle:
        json.dump(data, handle, indent=2, sort_keys=True, allow_nan=False,
                  default=_json_default)
        handle.write('\n')
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(str(temporary), str(path))


def _numeric(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (ValueError, TypeError):
        return None


def _truth(value):
    return value is True or str(value).lower() in ('1', 'true', 'yes')


def _sector_summary(observed, splits, malformed, unfinished):
    counts = {len(lap) for lap in splits if lap is not None}
    if not observed:
        status = 'observation_disabled'
    elif malformed or len(counts) > 1:
        status = 'inconsistent_markers'
    elif not counts or counts == {1}:
        status = 'no_complete_sector_laps'
    elif None in splits:
        status = 'partial'
    else:
        status = 'available'
    return {'lap_sector_times_s': splits if status in ('available', 'partial') else None,
            'sector_timing_status': status, 'unfinished_sector_markers': unfinished}


class _Stats(object):
    """Exact moments and bounded reservoir quantiles for arbitrarily long runs."""
    def __init__(self, limit=8192):
        self.count, self.total, self.low, self.high = 0, 0.0, None, None
        self.values = []
        self.limit = limit
        self.random = random.Random(0)

    def add(self, value):
        value = _numeric(value)
        if value is None:
            return
        self.count += 1
        self.total += value
        self.low = value if self.low is None else min(self.low, value)
        self.high = value if self.high is None else max(self.high, value)
        if len(self.values) < self.limit:
            self.values.append(value)
        else:
            index = self.random.randrange(self.count)
            if index < self.limit:
                self.values[index] = value

    def summary(self):
        values = sorted(self.values)
        def percentile(fraction):
            if not values:
                return None
            rank = (len(values) - 1) * fraction
            lower, upper = int(math.floor(rank)), int(math.ceil(rank))
            return values[lower] + (values[upper] - values[lower]) * (rank - lower)
        return {'count': self.count, 'mean': self.total / self.count if self.count else None,
                'min': self.low, 'max': self.high, 'p50': percentile(0.5),
                'p95': percentile(0.95),
                'quantile_method': 'exact' if self.count <= self.limit else 'reservoir_8192'}


class BenchmarkRun(object):
    """One AUTO session, with flushed CSV rows and an immutable finish result.

    ``root`` is the runs directory, not a model directory. ``model`` can be a
    loaded predictor or its identity dictionary. Timings describe software only.
    """
    def __init__(self, root, model, settings, event_observation=False):
        self._lock = threading.RLock()
        self.run_id = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex
        self.run_dir = Path(root) / self.run_id
        self.run_dir.mkdir(parents=True, exist_ok=False)
        self._started = time.monotonic()
        self._summary = None
        self._live_frames = deque(maxlen=1024)
        self._live_count = 0
        self._live_stops = 0
        identity = getattr(model, 'identity', model)
        if not isinstance(identity, dict):
            raise TypeError('model must be a predictor or an identity dictionary')
        self.metadata = {'schema_version': 1, 'run_id': self.run_id,
                         'state': 'running', 'started_utc': _utcnow(),
                         'started_monotonic_s': self._started,
                         'model': copy.deepcopy(identity), 'settings': copy.deepcopy(settings),
                         'event_observation': bool(event_observation),
                         'measurement_scope': 'software callback-to-command; not sensor-to-actuator',
                         'throttle_units': 'normalized motor command; not measured vehicle speed'}
        manifest = getattr(model, 'manifest', None)
        if manifest is not None:
            self.metadata['manifest'] = copy.deepcopy(manifest)
        _atomic_json(self.run_dir / 'run.json', self.metadata)
        self._frames = (self.run_dir / 'frames.csv').open('w', newline='', encoding='utf-8')
        self._events = (self.run_dir / 'events.csv').open('w', newline='', encoding='utf-8')
        self._frame_writer = csv.DictWriter(self._frames, fieldnames=FRAME_FIELDS)
        self._event_writer = csv.DictWriter(self._events, fieldnames=EVENT_FIELDS)
        self._frame_writer.writeheader()
        self._event_writer.writeheader()
        self._frames.flush()
        self._events.flush()
        self.event('run_started', source='system')

    def _check_open(self):
        if self._summary is not None or self._frames.closed:
            raise RuntimeError('Benchmark run is already finished')

    def _timestamp(self, row):
        now = time.monotonic()
        relative = row.get('time_s', row.get('elapsed_s', row.get('relative_monotonic_s')))
        if relative is None:
            relative = now - self._started
        relative = _numeric(relative)
        if relative is None or relative < 0:
            raise ValueError('Frame/event time_s must be finite and nonnegative')
        monotonic = row.get('monotonic_s', self._started + relative)
        if _numeric(monotonic) is None:
            raise ValueError('monotonic_s must be finite')
        return row.get('timestamp_utc', _utcnow()), monotonic, relative

    def record_frame(self, row):
        with self._lock:
            self._check_open()
            timestamp, monotonic, relative = self._timestamp(row)
            output = {'timestamp_utc': timestamp, 'monotonic_s': monotonic,
                      'time_s': relative, 'frame_id': row.get('frame_id', ''),
                      'safety_stop': int(_truth(row.get('safety_stop', False)))}
            for key in ('steering', 'throttle') + TIMING_FIELDS:
                value = row.get(key)
                if value is not None:
                    value = _numeric(value)
                    if value is None or key in TIMING_FIELDS and value < 0:
                        raise ValueError('{} must be finite, with nonnegative timings'.format(key))
                output[key] = value
            ignored = set(FRAME_FIELDS) | {'elapsed_s', 'relative_monotonic_s', 'mask'}
            extra = {key: value for key, value in row.items() if key not in ignored}
            output['extra_json'] = json.dumps(extra, default=_json_default, allow_nan=False)
            self._frame_writer.writerow(output)
            self._frames.flush()
            self._live_frames.append(output)
            self._live_count += 1
            self._live_stops += output['safety_stop']

    def live_summary(self):
        """Snapshot all-run counters and the most recent 1,024 frame timings.

        No files are reread. FPS, jitter and timing quantiles describe only the
        bounded recent window; final ``finish`` metrics describe the whole run.
        """
        with self._lock:
            timings = {key: _Stats() for key in TIMING_FIELDS}
            intervals, jitter = _Stats(), _Stats()
            last_time, last_steering, window_stops = None, None, 0
            for row in self._live_frames:
                timestamp, steering = row['time_s'], row['steering']
                if last_time is not None and timestamp > last_time:
                    intervals.add((timestamp - last_time) * 1000)
                if steering is not None and last_steering is not None:
                    jitter.add(abs(steering - last_steering))
                last_time, last_steering = timestamp, steering
                window_stops += row['safety_stop']
                for key in TIMING_FIELDS:
                    timings[key].add(row[key])
            interval_summary = intervals.summary()
            window_size = len(self._live_frames)
            finalized = self._summary is not None
            duration = self._summary['duration_s'] if finalized else max(0.0, time.monotonic() - self._started)
            return {'run_id': self.run_id, 'frame_count': self._live_count,
                    'duration_s': duration, 'window_size': window_size,
                    'window_limit': self._live_frames.maxlen,
                    'window_scope': 'FPS, timing quantiles and jitter cover the recent frame window',
                    'effective_fps': 1000 / interval_summary['mean'] if interval_summary['mean'] else None,
                    'inter_frame_ms': interval_summary,
                    'timings_ms': {key: value.summary() for key, value in timings.items()},
                    'steering_jitter': jitter.summary()['mean'],
                    'safety_stop_count': self._live_stops,
                    'safety_stop_proportion': self._live_stops / float(self._live_count) if self._live_count else None,
                    'window_safety_stop_proportion': window_stops / float(window_size) if window_size else None,
                    'finalized': finalized}

    def event(self, kind, **details):
        with self._lock:
            self._check_open()
            if not isinstance(kind, str) or not kind:
                raise ValueError('Event kind must be a nonempty string')
            timestamp, monotonic, relative = self._timestamp(details)
            self._event_writer.writerow({'timestamp_utc': timestamp,
                                         'monotonic_s': monotonic, 'time_s': relative,
                                         'kind': kind,
                                         'details_json': json.dumps(details, default=_json_default,
                                                                    allow_nan=False)})
            self._events.flush()

    def finish(self, reason='completed'):
        with self._lock:
            if self._summary is not None:
                return copy.deepcopy(self._summary)
            self._check_open()
            elapsed = max(0.0, time.monotonic() - self._started)
            self.event('run_finished', reason=reason, source='system')
            for handle in (self._frames, self._events):
                handle.flush()
                os.fsync(handle.fileno())
                handle.close()
            summary = self._summarize(elapsed, reason)
            _atomic_json(self.run_dir / 'summary.json', summary)
            self.metadata.update({'state': 'finished', 'finished_utc': _utcnow(),
                                  'finish_reason': reason, 'duration_s': elapsed})
            _atomic_json(self.run_dir / 'run.json', self.metadata)
            self._summary = summary
            return copy.deepcopy(summary)

    def _summarize(self, elapsed, reason):
        timings = {key: _Stats() for key in TIMING_FIELDS}
        intervals, jitter = _Stats(), _Stats()
        count, stops, bad_rows = 0, 0, 0
        last_time, last_steering, first_time, last_frame_time = None, None, None, None
        with (self.run_dir / 'frames.csv').open('r', newline='', encoding='utf-8') as handle:
            for row in csv.DictReader(handle):
                timestamp = _numeric(row.get('time_s'))
                if timestamp is None:
                    bad_rows += 1
                    continue
                count += 1
                stops += int(_truth(row.get('safety_stop')))
                if first_time is None:
                    first_time = timestamp
                last_frame_time = timestamp
                if last_time is not None and timestamp > last_time:
                    intervals.add((timestamp - last_time) * 1000)
                last_time = timestamp
                steering = _numeric(row.get('steering'))
                if steering is not None and last_steering is not None:
                    jitter.add(abs(steering - last_steering))
                last_steering = steering
                for key in TIMING_FIELDS:
                    timings[key].add(row.get(key))
        observed = self.metadata['event_observation']
        contacts, interventions = 0, 0
        lap_times, clean_lap_times, last_lap, dirty = [], [], None, False
        sector_seen, sector_malformed, interrupted = False, False, False
        sector_marks, lap_splits, unused_sector_marks = [], [], 0
        with (self.run_dir / 'events.csv').open('r', newline='', encoding='utf-8') as handle:
            for row in csv.DictReader(handle):
                kind, timestamp = row.get('kind'), _numeric(row.get('time_s'))
                if kind == 'line_contact':
                    contacts += 1
                    dirty = True
                elif kind == 'intervention':
                    interventions += 1
                    dirty = True
                    interrupted = True
                elif kind == 'sector':
                    sector_seen = True
                    if last_lap is None:
                        unused_sector_marks += 1
                    else:
                        sector_marks.append(timestamp)
                elif kind == 'lap' and timestamp is not None:
                    if last_lap is not None and timestamp > last_lap:
                        lap_times.append(timestamp - last_lap)
                        if not dirty:
                            clean_lap_times.append(lap_times[-1])
                        points = [last_lap] + sector_marks + [timestamp]
                        valid = all(a is not None and b is not None and a < b
                                    for a, b in zip(points, points[1:]))
                        if interrupted or not valid:
                            sector_malformed |= not valid and not interrupted
                            lap_splits.append(None)
                        else:
                            lap_splits.append([b - a for a, b in zip(points, points[1:])])
                    else:
                        unused_sector_marks += len(sector_marks)
                    last_lap, dirty, interrupted = timestamp, False, False
                    sector_marks = []
        span = (last_frame_time - first_time) if count > 1 else None
        interval_summary = intervals.summary()
        summary = {'schema_version': 1, 'run_id': self.run_id, 'state': 'finished',
                'finish_reason': reason, 'duration_s': elapsed,
                'frame_count': count, 'invalid_frame_rows': bad_rows,
                'frame_span_s': span,
                'effective_fps': 1000 / interval_summary['mean'] if interval_summary['mean'] else None,
                'inter_frame_ms': interval_summary,
                'timings_ms': {key: value.summary() for key, value in timings.items()},
                'steering_jitter': jitter.summary()['mean'],
                'steering_jitter_definition': 'mean absolute change between successive steering commands',
                'safety_stop_count': stops,
                'safety_stop_proportion': stops / float(count) if count else None,
                'lap_count': len(lap_times) if observed else None,
                'lap_times_s': lap_times if observed else None,
                'clean_laps': len(clean_lap_times) if observed else None,
                'clean_lap_times_s': clean_lap_times if observed else None,
                'line_contacts': contacts if observed else None,
                'interventions': interventions if observed else None,
                'event_observation': observed,
                'observation_note': ('Operator-observed events; first lap marker establishes the timing baseline'
                                     if observed else 'Unknown: operator event observation was disabled'),
                'measured_speed': None,
                'measurement_scope': self.metadata['measurement_scope'],
                'model': copy.deepcopy(self.metadata['model']),
                'settings': copy.deepcopy(self.metadata['settings'])}
        if sector_seen:
            summary.update(_sector_summary(observed, lap_splits, sector_malformed,
                                           unused_sector_marks + len(sector_marks)))
        return summary
