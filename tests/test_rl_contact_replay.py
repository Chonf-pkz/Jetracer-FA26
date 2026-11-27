import csv
import json

import pytest

from runtime.controller import SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.throttle_policy import STATE_COUNT, ThrottlePolicy, state_index


def policy():
    return ThrottlePolicy({
        'schema_version': 1, 'model_id': 'pilotnet', 'kind': 'speedtrack_throttle_q',
        'min_throttle': .2, 'max_throttle': .4, 'table': [0] * STATE_COUNT,
        'metadata': {'controller_options': SPEEDTRACK_CONTROLLER_OPTIONS},
    })


def frame(time_s, risk=0., throttle=.35, **extra):
    details = {'rl_mode': 'active', 'rl_status': 'supported', 'rl_risk_applied': risk,
               'raw_model_steering': .3, 'previous_raw_model_steering': .3,
               'previous_applied_steering': .3, 'previous_applied_throttle': .35,
               'control_dt': .05}
    safety_stop = extra.pop('safety_stop', False)
    details.update(extra)
    return dict(time_s=time_s, throttle=throttle, safety_stop=int(safety_stop),
                extra_json=json.dumps(details))


def make_run(path, frames, events, **overrides):
    settings = dict(track_label='turn-left', camera_width=640, camera_height=480,
                    min_throttle=.2, max_throttle=.4, steering_gain=1., throttle_gain=1.,
                    steering_controller_gain=1.10, steering_rate_limit=2.40,
                    controller=dict(SPEEDTRACK_CONTROLLER_OPTIONS),
                    throttle_policy=dict(kind='speedtrack_throttle_q', model_id='pilotnet',
                                         mode='active', min_throttle=.2, max_throttle=.4,
                                         sha256='c' * 64))
    metadata = dict(schema_version=1, state='finished', run_id='test-run',
                    event_observation=True, settings=settings,
                    model=dict(model_id='pilotnet', onnx_sha256='a' * 64,
                               manifest_sha256='b' * 64))
    metadata.update(overrides)
    (path / 'run.json').write_text(json.dumps(metadata), encoding='utf-8')
    with (path / 'frames.csv').open('w', encoding='utf-8', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=['time_s', 'throttle', 'safety_stop', 'extra_json'])
        writer.writeheader()
        writer.writerows(frames)
    with (path / 'events.csv').open('w', encoding='utf-8', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=['time_s', 'kind'])
        writer.writeheader()
        writer.writerows(dict(time_s=timestamp, kind=kind) for timestamp, kind in events)
    return path


def read(path, delay=.3, **kwargs):
    from training.rl_contact_replay import load_contact_run

    return load_contact_run(path, policy(), reaction_delay_s=delay, lookback_s=.25, **kwargs)


def test_delayed_button_after_lap_end_labels_the_prior_lap_once(tmp_path):
    path = make_run(tmp_path, [frame(.3), frame(1.75), frame(1.79, throttle=.37),
                               frame(2.2, risk=.35, throttle=.25), frame(4.1)],
                    [(0., 'lap'), (2., 'lap'), (2.1, 'line_contact'), (4., 'lap')])
    result = read(path)
    state = state_index(.3, .3, .3, .35, .05, .4)
    first, second = result['laps']
    assert result['policy_sha256'] == 'c' * 64
    assert result['context']['track_label'] == 'turn-left'
    assert 'throttle_policy' not in result['context']
    assert result['excluded_laps'] == 0
    assert result['frames_without_fps_flag'] == 4
    assert first['duration_s'] == 2.
    assert first['contact_count'] == 1
    assert list(first['cells']) == [(state, 0)]
    associated, mean_throttle = first['cells'][(state, 0)]
    assert associated
    assert mean_throttle == pytest.approx((.35 + .35 + .37) / 3)
    assert second == {'duration_s': 2., 'contact_count': 0, 'cells': {(state, 1): (False, .25)}}


def test_unusable_laps_supply_no_negative_samples(tmp_path):
    path = make_run(tmp_path, [frame(.35, safety_stop=True), frame(.55),
                               frame(1.3, low_control_fps=True), frame(1.4),
                               frame(2.45, rl_status='unsupported_state'), frame(2.9),
                               frame(3.4), frame(4.4), frame(5.2)],
                    [(0., 'lap'), (1., 'lap'), (2., 'lap'), (2.8, 'line_contact'),
                     (3., 'lap'), (3.9, 'intervention'), (4., 'lap'), (5., 'lap')])
    result = read(path)
    assert result['excluded_laps'] == 4
    assert len(result['laps']) == 1
    assert result['laps'][0]['contact_count'] == 0


@pytest.mark.parametrize('override, match', [({'state': 'running'}, 'finished'),
                                             ({'event_observation': False}, 'observ'),
                                             ({'model': {'model_id': 'mobilenet_v3'}}, 'PilotNet')])
def test_invalid_run_metadata_fails_before_replay(tmp_path, override, match):
    path = make_run(tmp_path, [], [], **override)
    with pytest.raises(ValueError, match=match):
        read(path)


def test_invalid_active_action_is_not_treated_as_a_clean_frame(tmp_path):
    path = make_run(tmp_path, [frame(.55, risk=.1)], [(0., 'lap'), (1., 'lap')])
    with pytest.raises(ValueError, match='risk'):
        read(path)


def test_active_speed_lookahead_is_not_credited_to_the_rl_throttle_action(tmp_path):
    path = make_run(tmp_path, [frame(.55)], [(0., 'lap'), (1., 'lap')])
    meta_path = path / 'run.json'
    metadata = json.loads(meta_path.read_text())
    metadata['settings']['speed_lookahead'] = {'mode': 'active'}
    meta_path.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='lookahead'):
        read(path)


@pytest.mark.parametrize('learning', [
    {'profile': 'early_brake', 'version': 1},
    {'profile': 'straight_plus', 'version': 1},
    {'profile': 'baseline', 'version': 2},
    {'version': 1},
])
def test_modified_or_unknown_on_car_controls_are_excluded_from_replay(tmp_path, learning):
    path = make_run(tmp_path, [frame(.55)], [(0., 'lap'), (1., 'lap')])
    meta_path = path / 'run.json'
    metadata = json.loads(meta_path.read_text())
    metadata['settings']['on_car_learning'] = learning
    meta_path.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='on-car learning'):
        read(path)


def test_on_car_baseline_preserves_rl_contact_evidence(tmp_path):
    path = make_run(tmp_path, [frame(.55)], [(0., 'lap'), (1., 'lap')])
    expected = read(path)
    meta_path = path / 'run.json'
    metadata = json.loads(meta_path.read_text())
    metadata['settings']['on_car_learning'] = {'profile': 'baseline', 'version': 1}
    meta_path.write_text(json.dumps(metadata))
    assert read(path) == expected


def test_reviewed_contact_times_override_the_common_button_delay(tmp_path):
    path = make_run(tmp_path, [frame(.6), frame(1.1, risk=.35), frame(2.2)],
                    [(0., 'lap'), (1., 'lap'), (1.4, 'line_contact'), (2., 'lap'), (3., 'lap')])
    assert [lap['contact_count'] for lap in read(path, delay=0.)['laps']] == [0, 0]
    result = read(path, delay=0., contact_times_s=[.8])
    assert [lap['contact_count'] for lap in result['laps']] == [1, 0, 0]


@pytest.mark.parametrize('times', [[], [1.0, .9], [1.5], [float('nan')], [-.1]])
def test_bad_reviewed_contact_times_are_not_admitted(tmp_path, times):
    path = make_run(tmp_path, [frame(.6)],
                    [(0., 'lap'), (1.3, 'line_contact'), (2., 'lap')])
    with pytest.raises(ValueError, match='[Cc]ontact'):
        read(path, contact_times_s=times)
