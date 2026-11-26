"""Check that offline contact evidence can only change supported actions."""

import json
from types import SimpleNamespace

from runtime.benchmark import BenchmarkRun
from runtime.controller import SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.throttle_policy import STATE_COUNT, ThrottlePolicy, state_index


def _reference(path):
    document = {
        'schema_version': 1, 'kind': 'speedtrack_throttle_q', 'model_id': 'pilotnet',
        'min_throttle': .20, 'max_throttle': .40,
        'table': [0] * (STATE_COUNT - 1) + [None],
        'metadata': {'controller_options': SPEEDTRACK_CONTROLLER_OPTIONS},
    }
    path.write_text(json.dumps(document), encoding='utf-8')
    return ThrottlePolicy.load(path)


def _runs(reference):
    result = []
    for index in range(4):
        baseline = index < 2
        contact = baseline
        action = 0 if baseline else 1
        throttle = .37 if baseline else .30
        result.append({
            'run_id': str(index), 'context': {'track_label': 'test'},
            'policy_sha256': reference.identity['sha256'] if baseline else 'a' * 64,
            'excluded_laps': 0, 'frames_without_fps_flag': 0,
            'laps': [{
                'duration_s': 5., 'contact_count': int(contact),
                'cells': {
                    (5, action): (contact, throttle),
                    (6, action): (contact, .34),  # Both actions produced the same ga.
                    (7, action): (False, throttle),  # No contact observed.
                },
            }] * 2,
        })
    return result


def test_contact_penalty_can_change_only_a_supported_state(tmp_path, monkeypatch):
    from training import rl_contact

    reference_path = tmp_path / 'reference.json'
    reference = _reference(reference_path)
    initial_contents = reference_path.read_bytes()
    runs = _runs(reference)
    monkeypatch.setattr(rl_contact, 'load_contact_run', lambda path, *a, **kw: runs[int(path.name)])
    output = tmp_path / 'candidate'
    report = rl_contact.run_training(reference_path, [tmp_path / str(i) for i in range(4)], output,
                                     reaction_delay_s=.2)
    candidate_path = output / 'throttle_policy.json'
    candidate = json.loads(candidate_path.read_text(encoding='utf-8'))
    assert report['status'] == 'candidate_exported'
    assert [change['state'] for change in report['changes']] == [5]
    assert candidate['table'][5:8] == [1, 0, 0]
    assert candidate['table'][-1] is None
    assert candidate['metadata']['contact_training']['reference_sha256'] == reference.identity['sha256']
    assert ThrottlePolicy.load(candidate_path).supports_limits(.20, .40)
    assert reference_path.read_bytes() == initial_contents

    report = rl_contact.run_training(reference_path, [tmp_path / str(i) for i in range(4)],
                                     tmp_path / 'zero-penalty', reaction_delay_s=.2, contact_penalty=0.)
    assert report['status'] == 'insufficient_evidence'
    assert not (tmp_path / 'zero-penalty' / 'throttle_policy.json').exists()


def test_reference_only_runs_leave_policy_and_write_report(tmp_path, monkeypatch):
    from training import rl_contact

    reference_path = tmp_path / 'reference.json'
    runs = _runs(_reference(reference_path))
    monkeypatch.setattr(rl_contact, 'load_contact_run', lambda path, *a, **kw: runs[int(path.name)])
    output = tmp_path / 'insufficient'
    report = rl_contact.run_training(reference_path, [tmp_path / '0', tmp_path / '1'], output,
                                     reaction_delay_s=.2)
    assert report['changes'] == []
    assert (output / 'report.json').exists()
    assert not (output / 'throttle_policy.json').exists()


def test_cli_uses_reviewed_contact_times_in_real_benchmark_files(tmp_path, monkeypatch):
    from runtime import benchmark
    from training.rl_contact import main

    reference_path = tmp_path / 'reference.json'
    reference = _reference(reference_path)
    clock = SimpleNamespace(now=0.)
    monkeypatch.setattr(benchmark, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    model = {'model_id': 'pilotnet', 'onnx_sha256': 'b' * 64, 'manifest_sha256': 'c' * 64}
    setup = dict(track_label='speedtrack', camera_width=640, camera_height=480,
                 min_throttle=.2, max_throttle=.4, steering_gain=-1., throttle_gain=1.,
                 steering_controller_gain=1., steering_rate_limit=2.,
                 controller=SPEEDTRACK_CONTROLLER_OPTIONS)
    reviews = ['run_id,contact_index,contact_time_s']
    runs = []
    for run_index in range(4):
        baseline = run_index < 2
        identity = dict(reference.identity, mode='active')
        if not baseline:
            identity['sha256'] = 'a' * 64
        run = BenchmarkRun(tmp_path, model, dict(setup, throttle_policy=identity), event_observation=True)
        run.event('lap', time_s=0.)
        for lap, start in enumerate((0., 5.)):
            run.record_frame(dict(
                time_s=start + 1.9, throttle=.36 if baseline else .28, steering=.3,
                rl_mode='active', rl_status='supported', rl_risk_applied=0. if baseline else .35,
                raw_model_steering=.3, previous_raw_model_steering=.3, previous_applied_steering=.3,
                previous_applied_throttle=.35, control_dt=.05,
            ))
            if baseline:
                run.event('line_contact', time_s=start + 2.4)
                reviews.append('{},{},{}'.format(run.run_id, lap + 1, start + 2.))
            run.event('lap', time_s=start + 5.)
        clock.now += 11.
        run.finish()
        runs.extend(('--run', str(run.run_dir)))

    review_csv = tmp_path / 'reviews.csv'
    review_csv.write_text('\n'.join(reviews), encoding='utf-8')
    output = tmp_path / 'candidate'
    main(['--reference', str(reference_path), '--output-dir', str(output), '--reaction-delay-s', '.65',
          '--contact-times', str(review_csv), *runs])
    state = state_index(.3, .3, .3, .35, .05, .4)
    report = json.loads((output / 'report.json').read_text(encoding='utf-8'))
    assert [(row['state'], row['new_action']) for row in report['changes']] == [(state, 1)]
    assert sum(run['video_reviewed_contacts'] for run in report['runs']) == 4


def test_contact_from_another_policy_does_not_count_against_reference(tmp_path, monkeypatch):
    from training import rl_contact

    reference_path = tmp_path / 'reference.json'
    runs = _runs(_reference(reference_path))
    for index in range(2):
        reference_lap = runs[index]['laps'][0]
        original_cells = dict(reference_lap['cells'])
        reference_lap['cells'][(5, 0)] = (False, .37)
        runs.append(dict(runs[index], run_id=str(index + 4), policy_sha256='f' * 64,
                         laps=[dict(reference_lap, cells=original_cells)] * 6))
    monkeypatch.setattr(rl_contact, 'load_contact_run', lambda path, *a, **kw: runs[int(path.name)])
    report = rl_contact.run_training(reference_path, [tmp_path / str(i) for i in range(6)],
                                     tmp_path / 'candidate', reaction_delay_s=.2)
    assert report['changes'] == []
