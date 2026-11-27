"""Turn observed, completed Speedtrack laps into offline throttle evidence."""

import csv
import json
import math
from bisect import bisect_right
from collections import defaultdict
from pathlib import Path

from runtime.throttle_policy import RISK_LEVELS, state_index


def _number(value, label):
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        raise ValueError('{} must be a finite number'.format(label)) from None
    if isinstance(value, bool) or not math.isfinite(result):
        raise ValueError('{} must be a finite number'.format(label))
    return result


def _object(value, label):
    if not isinstance(value, dict):
        raise ValueError('{} must be a JSON object'.format(label))
    return value


def _text(value, label):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('{} must be nonempty'.format(label))
    return value


def _sha(value, label):
    digest = _text(value, label).lower()
    if len(digest) != 64 or any(character not in '0123456789abcdef' for character in digest):
        raise ValueError('{} must be a SHA-256 digest'.format(label))
    return digest


def _run_context(metadata, reference):
    if type(metadata.get('schema_version')) is not int or metadata['schema_version'] != 1 or metadata.get('state') != 'finished':
        raise ValueError('Expected a finished v1 benchmark run')
    if metadata.get('event_observation') is not True:
        raise ValueError('Benchmark requires complete operator event observation')
    model = _object(metadata.get('model'), 'model')
    if model.get('model_id') != 'pilotnet':
        raise ValueError('Benchmark requires the PilotNet steering model')
    settings = _object(metadata.get('settings'), 'settings')
    if 'speed_lookahead' in settings and _object(settings['speed_lookahead'], 'speed_lookahead').get('mode') == 'active':
        raise ValueError('Active speed lookahead can override RL actions; use off or shadow runs for contact replay')
    if 'on_car_learning' in settings:
        learning = _object(settings['on_car_learning'], 'on-car learning')
        if (type(learning.get('version')) is not int or learning['version'] != 1
                or learning.get('profile') != 'baseline'):
            raise ValueError('Contact replay requires the version 1 on-car learning baseline profile')
    policy = _object(settings.get('throttle_policy'), 'throttle_policy')
    if (policy.get('mode') != 'active' or policy.get('kind') != reference.identity['kind']
            or policy.get('model_id') != 'pilotnet'):
        raise ValueError('Benchmark requires active PilotNet throttle policy telemetry')

    context = {
        'model': {'model_id': 'pilotnet', 'providers': model.get('providers'),
                  'onnxruntime_version': model.get('onnxruntime_version'),
                  'onnx_sha256': _sha(model.get('onnx_sha256'), 'model.onnx_sha256'),
                  'manifest_sha256': _sha(model.get('manifest_sha256'), 'model.manifest_sha256')},
        'track_label': _text(settings.get('track_label'), 'track_label').strip(),
    }
    for name in ('camera_width', 'camera_height'):
        value = settings.get(name)
        if type(value) is not int or value <= 0:
            raise ValueError('{} must be a positive integer'.format(name))
        context[name] = value
    for name in ('min_throttle', 'max_throttle', 'steering_gain', 'throttle_gain',
                 'steering_controller_gain', 'steering_rate_limit'):
        context[name] = _number(settings.get(name), name)
    if not (reference.supports_limits(context['min_throttle'], context['max_throttle'])
            and reference.supports_limits(_number(policy.get('min_throttle'), 'policy.min_throttle'),
                                          _number(policy.get('max_throttle'), 'policy.max_throttle'))):
        raise ValueError('Benchmark throttle limits must match the reference policy')
    controller = _object(settings.get('controller'), 'controller')
    if not controller:
        raise ValueError('Benchmark requires controller settings')
    context['controller'] = {name: value if isinstance(value, bool) else _number(value, name)
                             for name, value in controller.items()}
    return context, _sha(policy.get('sha256'), 'throttle_policy.sha256')


def _timed_rows(path, fields):
    last_timestamp = -1.
    with path.open(encoding='utf-8-sig', newline='') as handle:
        reader = csv.DictReader(handle)
        if not set(fields).issubset(reader.fieldnames or ()):
            raise ValueError('{} is missing required columns'.format(path.name))
        for row in reader:
            if None in row or any(value is None for value in row.values()):
                raise ValueError('{} contains an incomplete row'.format(path.name))
            timestamp = _number(row['time_s'], '{} time_s'.format(path.name))
            if timestamp < 0 or timestamp < last_timestamp:
                raise ValueError('{} timestamps must be ordered and nonnegative'.format(path.name))
            last_timestamp = timestamp
            yield timestamp, row


def _replay_frame(row, details, max_throttle):
    safety_stop = row['safety_stop']
    low_control_fps = details.get('low_control_fps', False)
    if safety_stop not in ('0', '1') or type(low_control_fps) is not bool:
        raise ValueError('Invalid benchmark safety flag')
    if safety_stop == '1' or low_control_fps:
        return True, None
    if details.get('rl_mode') != 'active':
        raise ValueError('Expected active policy frames in an active benchmark run')
    status = details.get('rl_status')
    if status in ('unsupported_state', 'zero_throttle_warmup'):
        return False, None
    if status != 'supported':
        raise ValueError('Invalid RL status in active benchmark: {}'.format(status))

    previous_raw = details.get('previous_raw_model_steering', '')
    state = state_index(
        _number(details.get('raw_model_steering'), 'raw_model_steering'),
        None if previous_raw is None else _number(previous_raw, 'previous_raw_model_steering'),
        _number(details.get('previous_applied_steering'), 'previous_applied_steering'),
        _number(details.get('previous_applied_throttle'), 'previous_applied_throttle'),
        _number(details.get('control_dt'), 'control_dt'),
        max_throttle,
    )
    risk = _number(details.get('rl_risk_applied'), 'rl_risk_applied')
    if risk not in RISK_LEVELS:
        raise ValueError('Applied RL risk does not match a throttle policy action')
    throttle = _number(row['throttle'], 'throttle')
    if not 0 <= throttle <= 1:
        raise ValueError('Applied throttle must be normalized')
    return False, ((state, RISK_LEVELS.index(risk)), throttle)


def _summarize_lap(duration, contacts, frames, lookback_s):
    covered = set()
    associated = set()
    throttle_by_cell = defaultdict(list)
    for timestamp, cell, throttle in frames:
        first_contact = bisect_right(contacts, timestamp)
        last_contact = bisect_right(contacts, timestamp + lookback_s, lo=first_contact)
        if first_contact < last_contact:
            covered.update(range(first_contact, last_contact))
            associated.add(cell)
        throttle_by_cell[cell].append(throttle)
    if not throttle_by_cell or len(covered) != len(contacts):
        return None
    return {'duration_s': duration, 'contact_count': len(contacts),
            'cells': {cell: (cell in associated, sum(values) / len(values))
                      for cell, values in throttle_by_cell.items()}}


def load_contact_run(path, reference, *, reaction_delay_s, lookback_s, contact_times_s=None):
    """Read a verified benchmark format without modifying the original files.

    Only completed laps are counted. Each state/action contributes at most one
    observation per lap, including when a cell precedes multiple contact marks.
    Reviewed times, when supplied, replace the fixed delay for every contact.
    """
    reaction_delay_s = _number(reaction_delay_s, 'reaction_delay_s')
    lookback_s = _number(lookback_s, 'lookback_s')
    if reaction_delay_s < 0 or lookback_s <= 0:
        raise ValueError('Reaction delay must be nonnegative and lookback must be positive')
    root = Path(path)
    metadata = _object(json.loads((root / 'run.json').read_text(encoding='utf-8-sig')), 'run.json')
    run_id = _text(metadata.get('run_id'), 'run_id')
    context, policy_sha = _run_context(metadata, reference)
    events = [(timestamp, _text(row['kind'], 'event kind')) for timestamp, row in
              _timed_rows(root / 'events.csv', ('time_s', 'kind'))]
    markers = [timestamp for timestamp, kind in events if kind == 'lap']
    if any(right <= left for left, right in zip(markers, markers[1:])):
        raise ValueError('Lap markers must be strictly ordered')
    contacts = [[] for _ in markers[1:]]
    frames = [[] for _ in contacts]
    excluded = {bisect_right(markers, timestamp) - 1 for timestamp, kind in events
                if kind == 'intervention'}
    button_times = [timestamp for timestamp, kind in events if kind == 'line_contact']
    if contact_times_s is None:
        corrected_times = [timestamp - reaction_delay_s for timestamp in button_times]
    else:
        corrected_times = [_number(value, 'reviewed contact time') for value in contact_times_s]
        if len(corrected_times) != len(button_times):
            raise ValueError('Provide one reviewed contact time for each marked contact')
        if (any(not 0 <= corrected <= marked for corrected, marked in zip(corrected_times, button_times))
                or any(right < left for left, right in zip(corrected_times, corrected_times[1:]))):
            raise ValueError('Reviewed contact times must be ordered and between zero and their marks')
    for timestamp, corrected in zip(button_times, corrected_times):
        lap = bisect_right(markers, corrected) - 1
        if 0 <= lap < len(contacts):
            contacts[lap].append(corrected)
        elif lap < 0:
            button_lap = bisect_right(markers, timestamp) - 1
            if 0 <= button_lap < len(contacts):
                excluded.add(button_lap)
    frame_fields = ('time_s', 'throttle', 'safety_stop', 'extra_json')
    frames_without_fps_flag = 0
    for timestamp, row in _timed_rows(root / 'frames.csv', frame_fields):
        lap = bisect_right(markers, timestamp) - 1
        if 0 <= lap < len(frames) and lap not in excluded:
            details = _object(json.loads(row['extra_json']), 'frame extra_json')
            frames_without_fps_flag += int('low_control_fps' not in details)
            stopped, observation = _replay_frame(row, details, context['max_throttle'])
            if stopped:
                excluded.add(lap)
            elif observation is not None:
                cell, throttle = observation
                frames[lap].append((timestamp, cell, throttle))
    laps = []
    for lap, (start, finish) in enumerate(zip(markers, markers[1:])):
        if lap not in excluded:
            summary = _summarize_lap(finish - start, contacts[lap], frames[lap], lookback_s)
            if summary is not None:
                laps.append(summary)
    return {'run_id': run_id, 'context': context, 'policy_sha256': policy_sha,
            'laps': laps, 'excluded_laps': len(contacts) - len(laps),
            'frames_without_fps_flag': frames_without_fps_flag}
