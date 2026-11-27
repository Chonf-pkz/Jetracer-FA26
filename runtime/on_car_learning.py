"""Choose bounded throttle trials from completed on-car benchmark evidence."""

import hashlib
import json
import math
import os
import statistics
import tempfile
import threading
from pathlib import Path


PROFILES = ('baseline', 'early_brake', 'straight_plus')
_MIN_RUNS = 2
_MIN_LAPS = 3
_STATE_LOCK = threading.RLock()
_FAIL_REASONS = ('intervention', 'lane_exit', 'off_track', 'safety_stop',
                 'watchdog_no_fresh_command', 'inference_timeout', 'inference_error')


def _context_key(context):
    if not isinstance(context, dict):
        raise ValueError('On-car context must be a JSON object')
    document = json.dumps(context, sort_keys=True, separators=(',', ':'), ensure_ascii=False, allow_nan=False)
    return hashlib.sha256(document.encode('utf-8')).hexdigest()


def _valid_lap_times(values):
    return (isinstance(values, list) and bool(values)
            and all(type(value) in (float, int) and math.isfinite(value) and value > 0 for value in values))


def _benchmark_result(summary):
    if not isinstance(summary, dict) or summary.get('state', 'finished') != 'finished':
        return None
    reason = summary.get('finish_reason')
    if reason in _FAIL_REASONS:
        return {'clean': False, 'lap_times_s': []}
    # A safety stop is recorded by the controller even if human observation
    # was disabled. Completion still requires the full operator event log.
    stops = summary.get('safety_stop_count')
    if type(stops) is int and stops > 0:
        return {'clean': False, 'lap_times_s': []}
    if summary.get('event_observation') is not True:
        return None
    metrics = ['line_contacts', 'interventions', 'safety_stop_count']
    metrics.extend(key for key in ('lane_exits', 'line_exits', 'exit_count') if key in summary)
    counts = [summary.get(key) for key in metrics]
    if any(type(value) is int and value > 0 for value in counts):
        return {'clean': False, 'lap_times_s': []}
    if reason != 'completed' or any(type(value) is not int or value != 0 for value in counts):
        return None
    laps, clean_laps = summary.get('lap_count'), summary.get('clean_laps')
    times = summary.get('lap_times_s')
    if (type(laps) is not int or type(clean_laps) is not int or laps <= 0
            or not 0 <= clean_laps <= laps or not _valid_lap_times(times) or len(times) != laps):
        return None
    if clean_laps < laps:
        return {'clean': False, 'lap_times_s': []}
    return {'clean': True, 'lap_times_s': list(times)}


def _profile_stats(runs):
    result = {}
    for profile in PROFILES:
        evidence = [run for run in runs.values() if run['profile'] == profile]
        clean = [run for run in evidence if run['clean']]
        failures = len(evidence) - len(clean)
        times = [seconds for run in clean for seconds in run['lap_times_s']]
        result[profile] = {'observed_runs': len(evidence), 'clean_runs': len(clean),
                           'clean_laps': len(times), 'failures': failures,
                           'median_lap_s': statistics.median(times) if times else None,
                           'qualified': failures == 0 and len(clean) >= _MIN_RUNS and len(times) >= _MIN_LAPS}
    return result


def _choose(stats):
    baseline, brake, boost = (stats[profile] for profile in PROFILES)
    if baseline['observed_runs'] < _MIN_RUNS or (not baseline['failures'] and not baseline['qualified']):
        return 'baseline'
    if not brake['failures'] and not brake['qualified']:
        return 'early_brake'
    if (baseline['qualified'] or brake['qualified']) and not boost['failures'] and not boost['qualified']:
        return 'straight_plus'
    qualified = [profile for profile in PROFILES if stats[profile]['qualified']]
    return min(qualified, key=lambda profile: stats[profile]['median_lap_s'], default='baseline')


class OnCarLearner(object):
    """Rank opt-in throttle profiles across observed runs; never write a live policy."""

    def __init__(self, path):
        self.path = Path(path)
        with _STATE_LOCK:
            self._read()

    def _read(self):
        try:
            data = json.loads(self.path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return {'schema_version': 1, 'contexts': {}}
        except (ValueError, UnicodeError) as error:
            raise ValueError('Invalid on-car learning file: {}'.format(self.path)) from error
        if (not isinstance(data, dict) or type(data.get('schema_version')) is not int
                or data['schema_version'] != 1 or not isinstance(data.get('contexts'), dict)):
            raise ValueError('Invalid on-car learning state: {}'.format(self.path))
        seen = set()
        for key, entry in data['contexts'].items():
            if (not isinstance(entry, dict) or not isinstance(entry.get('context'), dict)
                    or _context_key(entry['context']) != key or not isinstance(entry.get('runs'), dict)):
                raise ValueError('Invalid on-car learning context: {}'.format(self.path))
            for run_id, run in entry['runs'].items():
                if (not run_id.strip() or run_id in seen or not isinstance(run, dict)
                        or run.get('profile') not in PROFILES or type(run.get('clean')) is not bool
                        or (not _valid_lap_times(run.get('lap_times_s')) if run['clean']
                            else run.get('lap_times_s') != [])):
                    raise ValueError('Invalid on-car learning run: {}'.format(run_id))
                seen.add(run_id)
        return data

    def _write(self, data):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=str(self.path.parent),
                                             prefix=self.path.name + '.', suffix='.tmp', delete=False) as stream:
                temp = Path(stream.name)
                json.dump(data, stream, ensure_ascii=False, allow_nan=False, indent=2)
                stream.write('\n')
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(str(temp), str(self.path))
        finally:
            if temp is not None:
                try:
                    temp.unlink()
                except FileNotFoundError:
                    pass

    def status(self, context):
        key = _context_key(context)
        with _STATE_LOCK:
            entry = self._read()['contexts'].get(key)
        stats = _profile_stats(entry['runs'] if entry else {})
        return {'context_sha256': key, 'recommended_profile': _choose(stats), 'profiles': stats}

    def choose(self, context):
        return self.status(context)['recommended_profile']

    def record(self, context, profile, run_id, summary):
        """Record each run once. Return False for duplicates or incomplete evidence."""
        if profile not in PROFILES or not isinstance(run_id, str) or not run_id.strip():
            raise ValueError('An on-car run needs a valid profile and run ID')
        key = _context_key(context)
        if isinstance(summary, dict) and summary.get('run_id', run_id) != run_id:
            raise ValueError('On-car run ID does not match the benchmark summary')
        evidence = _benchmark_result(summary)
        if evidence is None:
            return False
        with _STATE_LOCK:
            data = self._read()
            contexts = data['contexts']
            if any(run_id in entry['runs'] for entry in contexts.values()):
                return False
            entry = contexts.setdefault(key, {'context': context, 'runs': {}})
            entry['runs'][run_id] = dict(evidence, profile=profile)
            self._write(data)
        return True
