import pytest

from runtime.benchmark import BenchmarkRun
from runtime.comparison import _comparison_html, compare_runs


def _run(tmp_path, events, observed=True, settings=None):
    run = BenchmarkRun(tmp_path, {'model_id': 'pilotnet'}, settings or {}, event_observation=observed)
    for kind, timestamp in events:
        run.event(kind, time_s=timestamp)
    return run.run_dir, run.finish()


def test_sector_splits_and_fastest_clean_lap_are_visible(tmp_path):
    directory, summary = _run(tmp_path, [
        ('lap', 1), ('sector', 3), ('line_contact', 4), ('sector', 5), ('lap', 8),
        ('sector', 11), ('sector', 14), ('lap', 17), ('sector', 20),
    ])
    assert summary['lap_times_s'] == [7, 9]
    assert summary['clean_lap_times_s'] == [9]
    assert summary['lap_sector_times_s'] == [[2, 2, 3], [3, 3, 3]]
    assert summary['sector_timing_status'] == 'available'
    assert summary['unfinished_sector_markers'] == 1
    markup = _comparison_html(compare_runs([directory]))
    assert 'Fastest clean lap (s)</th><td>9.00</td>' in markup
    assert 'Sector splits by completed lap (s)' in markup
    assert '[[2.0, 2.0, 3.0], [3.0, 3.0, 3.0]]' in markup


@pytest.mark.parametrize('events', [
    [('lap', 0), ('sector', 2), ('lap', 4), ('lap', 8)],
    [('lap', 0), ('sector', 2), ('sector', 2), ('lap', 4)],
])
def test_inconsistent_sector_markers_make_splits_unknown(tmp_path, events):
    _, summary = _run(tmp_path, events)
    assert summary['sector_timing_status'] == 'inconsistent_markers'
    assert summary['lap_sector_times_s'] is None


def test_interrupted_lap_is_excluded_without_losing_other_splits(tmp_path):
    _, summary = _run(tmp_path, [
        ('lap', 0), ('sector', 2), ('intervention', 3), ('lap', 4),
        ('sector', 6), ('lap', 9),
    ])
    assert summary['lap_sector_times_s'] == [None, [2, 3]]
    assert summary['sector_timing_status'] == 'partial'
    assert summary['clean_lap_times_s'] == [5]


def test_sector_without_closed_observed_lap_is_unknown(tmp_path):
    _, unfinished = _run(tmp_path, [('lap', 0), ('sector', 2)])
    assert unfinished['sector_timing_status'] == 'no_complete_sector_laps'
    assert unfinished['lap_sector_times_s'] is None
    assert unfinished['unfinished_sector_markers'] == 1
    _, unobserved = _run(tmp_path, [('lap', 0), ('sector', 2), ('lap', 4)], observed=False)
    assert unobserved['sector_timing_status'] == 'observation_disabled'
    assert unobserved['lap_sector_times_s'] is None
    assert unobserved['clean_lap_times_s'] is None


def test_benchmark_without_sector_markers_preserves_lap_observations(tmp_path):
    _, summary = _run(tmp_path, [('lap', 0), ('lap', 4)])
    assert summary['lap_times_s'] == [4]
    assert summary['clean_lap_times_s'] == [4]
    assert 'lap_sector_times_s' not in summary
    assert 'sector_timing_status' not in summary


def test_comparison_labels_lookahead_and_checks_only_shared_calibrations(tmp_path):
    plain, _ = _run(tmp_path, [])
    shadow, _ = _run(tmp_path, [], settings={'speed_lookahead': {
        'mode': 'shadow', 'geometry_sha256': 'geo-a', 'planner_sha256': 'plan-a',
    }})
    active, _ = _run(tmp_path, [], settings={'speed_lookahead': {
        'mode': 'active', 'geometry_sha256': 'geo-a', 'planner_sha256': 'plan-a',
    }})
    different, _ = _run(tmp_path, [], settings={'speed_lookahead': {
        'mode': 'active', 'geometry_sha256': 'geo-b', 'planner_sha256': 'plan-a',
    }})
    rows = compare_runs([plain, shadow, active])
    assert all(row['comparison_warnings'] == [] for row in rows)
    markup = _comparison_html(rows)
    assert 'Speed lookahead mode</th><td>off</td><td>shadow</td><td>active</td>' in markup
    assert 'geo-a' in markup and 'plan-a' in markup
    rows = compare_runs([shadow, different])
    assert rows[0]['comparison_warnings'] == ['settings.speed_lookahead.geometry_sha256']
