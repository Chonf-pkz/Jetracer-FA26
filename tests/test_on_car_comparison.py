from runtime.benchmark import BenchmarkRun
from runtime.comparison import _comparison_html, _model_label, compare_runs


def test_on_car_profile_is_visible_and_remains_a_comparison_treatment(tmp_path):
    paths = []
    for profile in (None, 'baseline', 'early_brake'):
        settings = {'min_throttle': .2, 'max_throttle': .6}
        if profile is not None:
            settings['on_car_learning'] = {'profile': profile, 'version': 1}
        run = BenchmarkRun(tmp_path, {'model_id': 'pilotnet'}, settings)
        paths.append(run.run_dir)
        run.finish()

    rows = compare_runs(paths)
    assert all(row['comparable_configuration'] for row in rows)
    assert all(row['comparison_warnings'] == [] for row in rows)
    assert 'On-car learning profile</th><td>off</td><td>baseline</td><td>early_brake</td>' in _comparison_html(rows)
    assert _model_label({'model_id': 'pilotnet'}, {'on_car_learning': {
        'profile': 'straight_plus', 'version': 1,
    }}) == 'pilotnet [On-car straight_plus]'
