import csv
import json
import types

import pytest


def model():
    return {'model_id': 'example', 'onnx_sha256': 'abc', 'providers': ['CPUExecutionProvider']}


def frame(frame_id, time_s, steering=0, safety_stop=False):
    return {'frame_id': frame_id, 'time_s': time_s, 'steering': steering, 'throttle': 0.2,
            'preprocess_ms': 2, 'inference_ms': 10, 'postprocess_ms': 1,
            'total_ms': 13, 'callback_to_command_ms': 15, 'safety_stop': safety_stop}


def test_durable_stream_summary_and_idempotent_finish(tmp_path):
    from runtime.benchmark import BenchmarkRun
    run = BenchmarkRun(tmp_path, model(), {'track_label': 'speedtrack'})
    run.record_frame(frame(0, 0, -0.1))
    run.record_frame(frame(1, 0.1, 0.1, True))
    run.record_frame(frame(2, 0.2, 0.2))
    assert len(list(csv.DictReader((run.run_dir / 'frames.csv').open()))) == 3
    summary = run.finish('stopped')
    assert summary == run.finish('ignored')
    assert summary['finish_reason'] == 'stopped'
    assert summary['frame_count'] == 3
    assert summary['effective_fps'] == pytest.approx(10)
    assert summary['inter_frame_ms']['p50'] == pytest.approx(100)
    assert summary['timings_ms']['callback_to_command_ms']['p95'] == 15
    assert summary['safety_stop_proportion'] == pytest.approx(1 / 3)
    assert summary['steering_jitter'] == pytest.approx(0.15)
    assert summary['line_contacts'] is None
    assert summary['clean_laps'] is None
    assert summary['lap_count'] is None
    assert (run.run_dir / 'summary.json').exists()
    assert json.loads((run.run_dir / 'run.json').read_text())['state'] == 'finished'
    with pytest.raises(RuntimeError, match='finished'):
        run.record_frame(frame(3, 0.3))


def test_operator_markers_produce_laps_and_contacts_only_if_observed(tmp_path):
    from runtime.benchmark import BenchmarkRun
    run = BenchmarkRun(tmp_path, model(), {}, event_observation=True)
    run.event('lap', time_s=1)
    run.event('line_contact', time_s=2)
    run.event('lap', time_s=4)
    run.event('lap', time_s=8)
    run.event('intervention', time_s=9)
    summary = run.finish()
    assert summary['lap_times_s'] == [3, 4]
    assert summary['lap_count'] == 2
    assert summary['clean_laps'] == 1
    assert summary['line_contacts'] == 1
    assert summary['interventions'] == 1
    assert summary['observation_note'].startswith('Operator')


def test_incomplete_and_malformed_runs_do_not_hide_complete_runs(tmp_path):
    from runtime.benchmark import BenchmarkRun
    from runtime.comparison import list_runs, compare_runs
    good = BenchmarkRun(tmp_path, model(), {'track_label': 'a'})
    good.record_frame(frame(0, 0))
    good.finish()
    incomplete = BenchmarkRun(tmp_path, model(), {'track_label': 'b'})
    (tmp_path / 'broken').mkdir()
    (tmp_path / 'broken' / 'run.json').write_text('{broken')
    runs = list_runs(tmp_path)
    assert len(runs) == 2
    assert any(row['state'] == 'running' for row in runs)
    assert compare_runs([good.run_dir])[0]['line_contacts'] is None
    with pytest.raises(ValueError, match='finished'):
        compare_runs([incomplete.run_dir])
    incomplete.finish('interrupted')


def test_comparison_exposes_configuration_mismatches_and_missing_metrics(tmp_path):
    from runtime.benchmark import BenchmarkRun
    from runtime.comparison import compare_runs
    paths = []
    for track in ['a', 'b']:
        run = BenchmarkRun(tmp_path, model(), {'track_label': track})
        run.record_frame(frame(0, 0))
        run.finish()
        paths.append(run.run_dir)
    rows = compare_runs(paths)
    assert all('settings.track_label' in row['comparison_warnings'] for row in rows)
    assert all(row['measured_speed'] is None for row in rows)
    with pytest.raises(ValueError, match='1 to 3'):
        compare_runs([])


def test_empty_run_and_plot_preserve_unknown_values(tmp_path):
    from runtime.benchmark import BenchmarkRun
    from runtime.comparison import plot_comparison
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    run = BenchmarkRun(tmp_path, model(), {}, event_observation=False)
    summary = run.finish('inference_error')
    assert summary['frame_count'] == 0
    assert summary['effective_fps'] is None
    assert summary['safety_stop_proportion'] is None
    figure = plot_comparison([run.run_dir])
    figure.savefig(tmp_path / 'comparison.png')
    assert (tmp_path / 'comparison.png').stat().st_size > 1000
    plt.close(figure)


def test_long_runs_use_bounded_timing_reservoir_and_invalid_rows_are_tolerated(tmp_path):
    from runtime.benchmark import BenchmarkRun
    run = BenchmarkRun(tmp_path, model(), {})
    for index in range(8200):
        run.record_frame(frame(index, index * 0.01))
    with (run.run_dir / 'frames.csv').open('a', newline='') as handle:
        handle.write('partial,csv,row\n')
    summary = run.finish()
    assert summary['frame_count'] == 8200
    assert summary['invalid_frame_rows'] == 1
    assert summary['timings_ms']['inference_ms']['quantile_method'] == 'reservoir_8192'
    assert summary['timings_ms']['inference_ms']['p95'] == 10


def test_invalid_frame_cannot_poison_summary(tmp_path):
    from runtime.benchmark import BenchmarkRun
    run = BenchmarkRun(tmp_path, model(), {})
    bad = frame(0, 0)
    bad['inference_ms'] = float('nan')
    with pytest.raises(ValueError, match='finite'):
        run.record_frame(bad)
    assert run.finish()['frame_count'] == 0


def test_live_summary_is_bounded_and_freezes_after_finish(tmp_path):
    from runtime.benchmark import BenchmarkRun
    run = BenchmarkRun(tmp_path, model(), {})
    assert run.live_summary()['window_size'] == 0
    for index in range(1200):
        row = frame(index, index * 0.01, steering=index / 1200, safety_stop=index < 100)
        row['inference_ms'] = 100 if index < 100 else 10
        run.record_frame(row)
    live = run.live_summary()
    assert live['frame_count'] == 1200
    assert live['window_size'] == live['window_limit'] == 1024
    assert live['effective_fps'] == pytest.approx(100)
    assert live['timings_ms']['inference_ms']['p95'] == 10
    assert live['safety_stop_proportion'] == pytest.approx(100 / 1200)
    assert live['window_safety_stop_proportion'] == 0
    assert live['finalized'] is False
    final = run.finish()
    finished_live = run.live_summary()
    assert finished_live['duration_s'] == final['duration_s']
    assert finished_live['finalized'] is True
    assert finished_live == run.live_summary()


def identity_run(root, model_id='example', manifest_hash='manifest-a', onnx_hash='weights-a',
                 preprocessing=None, steering=None, segmentation=None):
    from runtime.benchmark import BenchmarkRun
    backend = types.SimpleNamespace(
        identity={'model_id': model_id, 'manifest_sha256': manifest_hash,
                  'onnx_sha256': onnx_hash, 'providers': ['CPUExecutionProvider']},
        manifest={'model_id': model_id, 'preprocessing': preprocessing or {'width': 256, 'height': 96},
                  'steering': steering or {'scale': 1.0, 'sign': 1.0},
                  'segmentation': segmentation or {'steering_gain': 1.0}})
    run = BenchmarkRun(root, backend, {})
    run.finish()
    return run.run_dir


def test_same_model_id_changed_manifest_or_weights_warns(tmp_path):
    from runtime.comparison import compare_runs
    original = identity_run(tmp_path)
    contract_changed = identity_run(tmp_path, manifest_hash='manifest-b')
    assert 'model.manifest_sha256' in compare_runs([original, contract_changed])[0]['comparison_warnings']
    weights_changed = identity_run(tmp_path, onnx_hash='weights-b')
    assert 'model.onnx_sha256' in compare_runs([original, weights_changed])[0]['comparison_warnings']


def test_comparison_flags_contract_details_even_when_identity_hash_is_missing(tmp_path):
    from runtime.comparison import compare_runs
    original = identity_run(tmp_path, manifest_hash=None)
    changed = identity_run(tmp_path, manifest_hash=None, steering={'scale': 1.0, 'sign': -1.0})
    warnings = compare_runs([original, changed])[0]['comparison_warnings']
    assert 'manifest.steering.sign' in warnings


def test_distinct_model_contracts_are_visible_without_false_mismatch(tmp_path):
    from runtime.comparison import _comparison_html, compare_runs
    original = identity_run(tmp_path)
    different = identity_run(tmp_path, model_id='pilotnet', manifest_hash='manifest-b',
                             onnx_hash='weights-b', preprocessing={'width': 200, 'height': 66},
                             steering={'scale': 0.5, 'sign': -1.0},
                             segmentation={'steering_gain': 2.0})
    rows = compare_runs([original, different])
    assert rows[0]['comparison_warnings'] == []
    markup = _comparison_html(rows)
    for text in ['Manifest SHA256', 'manifest-a', 'manifest-b', 'Preprocessing', 'width', '200',
                 'Steering calibration', 'sign', 'Segmentation geometry', 'steering_gain']:
        assert text in markup


def test_rl_policy_is_a_labeled_variant_in_a_matched_comparison(tmp_path):
    from runtime.benchmark import BenchmarkRun
    from runtime.comparison import _comparison_html, compare_runs

    identity = {'model_id': 'pilotnet', 'onnx_sha256': 'same-pilotnet', 'providers': ['CPUExecutionProvider']}
    limits = {'track_label': 'speedtrack', 'min_throttle': 0.2, 'max_throttle': 0.45}
    baseline_sha = '0123456789ab' + '0' * 52
    candidate_sha = 'fedcba987654' + '0' * 52
    unobserved = BenchmarkRun(tmp_path, identity, limits)
    baseline = BenchmarkRun(tmp_path, identity, dict(limits, throttle_policy={
        'mode': 'active', 'sha256': baseline_sha,
    }), event_observation=True)
    candidate = BenchmarkRun(tmp_path, identity, dict(limits, throttle_policy={
        'mode': 'active', 'sha256': candidate_sha,
    }), event_observation=True)
    baseline.event('lap', time_s=0)
    baseline.event('line_contact', time_s=1)
    baseline.event('lap', time_s=2)
    baseline.event('lap', time_s=4)
    for run in (baseline, candidate, unobserved):
        run.finish()

    rows = compare_runs([baseline.run_dir, candidate.run_dir])
    assert rows[0]['comparison_warnings'] == []
    markup = _comparison_html(rows)
    assert 'pilotnet [RL active 0123456789ab]' in markup
    assert 'pilotnet [RL active fedcba987654]' in markup
    assert baseline_sha in markup and candidate_sha in markup
    assert 'Clean laps (%)</th><td>50.00</td><td>unknown / not measured</td>' in markup
    assert 'Clean laps (%)</th><td>unknown / not measured</td>' in _comparison_html(
        compare_runs([unobserved.run_dir])
    )
