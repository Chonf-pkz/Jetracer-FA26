import json

import pytest


CONTEXT = {'model': 'pilotnet', 'policy_sha256': 'reference', 'max_throttle': .60}


def summary(*lap_times, **changes):
    return dict({'state': 'finished', 'event_observation': True, 'finish_reason': 'completed',
                 'line_contacts': 0, 'interventions': 0, 'safety_stop_count': 0,
                 'lap_count': len(lap_times), 'clean_laps': len(lap_times),
                 'lap_times_s': list(lap_times)}, **changes)


def test_trials_advance_and_keep_fastest_clean_profile(tmp_path):
    from runtime.on_car_learning import OnCarLearner

    path = tmp_path / 'on-car.json'
    learner = OnCarLearner(path)
    assert learner.choose(CONTEXT) == 'baseline'
    assert learner.record(CONTEXT, 'baseline', 'a', summary(90., 89.))
    assert learner.choose(CONTEXT) == 'baseline'
    assert learner.record(CONTEXT, 'baseline', 'b', summary(89.))
    assert learner.choose(CONTEXT) == 'early_brake'
    assert learner.record(CONTEXT, 'early_brake', 'c', summary(92., 92.))
    assert learner.record(CONTEXT, 'early_brake', 'd', summary(91.))
    assert learner.choose(CONTEXT) == 'straight_plus'
    assert learner.record(CONTEXT, 'straight_plus', 'e', summary(86., 86.))
    assert learner.record(CONTEXT, 'straight_plus', 'f', summary(87.))

    restarted = OnCarLearner(path)
    assert restarted.choose(dict(reversed(list(CONTEXT.items())))) == 'straight_plus'
    boost = restarted.status(CONTEXT)['profiles']['straight_plus']
    assert boost['qualified'] and boost['median_lap_s'] == 86.


def test_failed_boost_disqualified_even_when_later_clean(tmp_path):
    from runtime.on_car_learning import OnCarLearner

    learner = OnCarLearner(tmp_path / 'on-car.json')
    for profile, lap_time in [('baseline', 90.), ('early_brake', 87.)]:
        for run in ('0', '1'):
            assert learner.record(CONTEXT, profile, profile + run, summary(lap_time, lap_time))
    assert learner.choose(CONTEXT) == 'straight_plus'
    assert learner.record(CONTEXT, 'straight_plus', 'lost', summary(finish_reason='intervention', interventions=1))
    assert learner.choose(CONTEXT) == 'early_brake'
    for i in range(3):
        assert learner.record(CONTEXT, 'straight_plus', 'clean{}'.format(i), summary(75., 75.))
    assert learner.choose(CONTEXT) == 'early_brake'


def test_requires_repeated_clean_runs_before_boost_and_contexts_are_isolated(tmp_path):
    from runtime.on_car_learning import OnCarLearner

    learner = OnCarLearner(tmp_path / 'on-car.json')
    assert learner.record(CONTEXT, 'baseline', 'contact', summary(line_contacts=1))
    assert learner.record(CONTEXT, 'baseline', 'intervention', summary(interventions=1))
    assert learner.choose(CONTEXT) == 'early_brake'
    assert learner.record(CONTEXT, 'early_brake', 'one', summary(80., 81., 81.))
    assert learner.choose(CONTEXT) == 'early_brake'
    assert learner.record(CONTEXT, 'early_brake', 'two', summary(81.))
    assert learner.choose(CONTEXT) == 'straight_plus'
    other = dict(CONTEXT, max_throttle=.5)
    assert learner.choose(other) == 'baseline'
    assert learner.status(other)['profiles']['baseline']['observed_runs'] == 0
    assert not learner.record(other, 'baseline', 'one', summary(80., 80.))


def test_incomplete_or_unobserved_labels_cannot_create_a_clean_run(tmp_path):
    from runtime.on_car_learning import OnCarLearner

    path = tmp_path / 'on-car.json'
    learner = OnCarLearner(path)
    assert not learner.record(CONTEXT, 'baseline', 'unknown', summary(90., event_observation=False))
    without_counts = summary(90.)
    del without_counts['line_contacts']
    assert not learner.record(CONTEXT, 'baseline', 'missing', without_counts)
    assert not learner.record(CONTEXT, 'baseline', 'stopped', summary(90., finish_reason='shutdown'))
    assert not learner.record(CONTEXT, 'baseline', 'empty', summary())
    assert not path.exists()
    assert learner.record(CONTEXT, 'baseline', 'exit', summary(exit_count=1))
    assert learner.status(CONTEXT)['profiles']['baseline']['failures'] == 1


def test_duplicate_run_and_interleaved_learner_instances(tmp_path):
    from runtime.on_car_learning import OnCarLearner

    path = tmp_path / 'on-car.json'
    first = OnCarLearner(path)
    second = OnCarLearner(path)
    assert first.record(CONTEXT, 'baseline', 'one', summary(90., 90.))
    assert not second.record(CONTEXT, 'baseline', 'one', summary(90., 90.))
    assert second.record(CONTEXT, 'baseline', 'two', summary(90.))
    assert first.status(CONTEXT)['profiles']['baseline']['observed_runs'] == 2


def test_invalid_state_and_failed_write_preserve_previous_evidence(tmp_path, monkeypatch):
    from runtime import on_car_learning

    path = tmp_path / 'on-car.json'
    learner = on_car_learning.OnCarLearner(path)
    assert learner.record(CONTEXT, 'baseline', 'one', summary(90., 90.))
    old = path.read_bytes()

    def fail_to_commit(*args):
        raise OSError('test failure')

    monkeypatch.setattr(on_car_learning.os, 'replace', fail_to_commit)
    with pytest.raises(OSError, match='test failure'):
        learner.record(CONTEXT, 'baseline', 'two', summary(90.))
    assert path.read_bytes() == old
    assert list(tmp_path.iterdir()) == [path]
    assert learner.status(CONTEXT)['profiles']['baseline']['observed_runs'] == 1

    path.write_text(json.dumps({'schema_version': 1, 'contexts': []}))
    with pytest.raises(ValueError, match='on-car'):
        on_car_learning.OnCarLearner(path)
