import copy
import hashlib
import json
import math

import pytest


CALIBRATION = {
    'schema_version': 1,
    'braking_mps2': 2.0,
    'lateral_accel_mps2': .8,
    'max_speed_mps': 3.0,
    'response_delay_s': .2,
    'min_clearance_m': .1,
    'straight_curvature_per_m': .08,
    'straight_distance_m': 1.0,
    'max_sample_gap_m': .35,
    'throttle_to_speed': [[0, 0], [.2, .5], [.6, 1.5], [1, 3]],
    'speed_feedback_gain': .1,
}


def samples(curvature=0.0, clearance=.25):
    return [(index * .25, curvature, clearance) for index in range(1, 9)]


def test_load_records_hash_and_straight_uses_visible_stopping_distance(tmp_path):
    from runtime.speed_planner import SpeedPlanner

    path = tmp_path / 'planner.json'
    path.write_text(json.dumps(CALIBRATION), encoding='utf-8')
    planner = SpeedPlanner.load(path)
    result = planner.recommend(samples(), speed_mps=1.)

    assert planner.sha256 == hashlib.sha256(path.read_bytes()).hexdigest()
    assert planner.max_throttle == 1.
    assert result['status'] == 'tracking'
    target = result['target_speed_mps']
    assert target * .2 + target ** 2 / 4 == pytest.approx(2.)
    assert .6 < result['target_throttle'] <= 1.
    assert result['allow_boost']
    assert result['curve_distance_m'] is None
    assert result['clearance_m'] == .25


def test_curve_limits_speed_before_entry_even_when_near_lane_is_straight():
    from runtime.speed_planner import SpeedPlanner

    planner = SpeedPlanner(CALIBRATION)
    track = samples()
    track[2] = (.75, -2., .25)
    result = planner.recommend(track, speed_mps=2.)

    assert result['curve_distance_m'] == .75
    assert result['target_speed_mps'] == pytest.approx(math.sqrt(.8 / 2. + 4 * (.75 - .4)))
    assert result['status'] == 'slow_down'
    assert 0. <= result['target_throttle'] < .6
    assert not result['allow_boost']


def test_additional_software_delay_shrinks_straight_speed_and_boost_horizon():
    from runtime.speed_planner import SpeedPlanner

    planner = SpeedPlanner(CALIBRATION)
    baseline = planner.recommend(samples(), speed_mps=1.)
    assert planner.recommend(samples(), speed_mps=1., extra_delay_s=0.) == baseline
    assert baseline['allow_boost']
    assert baseline['effective_response_delay_s'] == .2

    delayed = planner.recommend(samples(), speed_mps=1., extra_delay_s=.8)
    target = delayed['target_speed_mps']
    assert delayed['effective_response_delay_s'] == 1.
    assert target + target ** 2 / 4 == pytest.approx(2.)
    assert target < baseline['target_speed_mps']
    assert delayed['target_throttle'] < baseline['target_throttle']
    assert not delayed['allow_boost']


def test_additional_software_delay_reduces_speed_before_a_visible_curve():
    from runtime.speed_planner import SpeedPlanner

    planner = SpeedPlanner(CALIBRATION)
    track = samples()
    track[2] = (.75, -2., .25)
    delayed = planner.recommend(track, speed_mps=2., extra_delay_s=.10)

    assert delayed['effective_response_delay_s'] == pytest.approx(.3)
    assert delayed['target_speed_mps'] == pytest.approx(1.)
    assert delayed['status'] == 'slow_down'
    assert not delayed['allow_boost']


def test_additional_software_delay_is_logged_without_lane_data():
    from runtime.speed_planner import SpeedPlanner

    result = SpeedPlanner(CALIBRATION).recommend((), extra_delay_s=.07)
    assert result['status'] == 'lane_unavailable'
    assert result['effective_response_delay_s'] == pytest.approx(.27)
    assert result['target_throttle'] is None


@pytest.mark.parametrize('delay', (-.01, float('nan'), float('inf'), True, '0.02', None))
def test_rejects_invalid_software_delay_even_without_lane_data(delay):
    from runtime.speed_planner import SpeedPlanner

    with pytest.raises(ValueError, match='extra_delay_s'):
        SpeedPlanner(CALIBRATION).recommend((), extra_delay_s=delay)


def test_rejects_overflowing_effective_delay():
    from runtime.speed_planner import SpeedPlanner

    planner = SpeedPlanner(dict(CALIBRATION, response_delay_s=1e308))
    with pytest.raises(ValueError, match='response delay'):
        planner.recommend((), extra_delay_s=1e308)


def test_short_visible_path_denies_boost_and_close_edge_requests_stop():
    from runtime.speed_planner import SpeedPlanner

    planner = SpeedPlanner(CALIBRATION)
    short = planner.recommend(samples()[:3], speed_mps=.5)
    target = short['target_speed_mps']
    assert target * .2 + target ** 2 / 4 == pytest.approx(.75)
    assert not short['allow_boost']

    track = samples()
    track[0] = (.25, 0., .05)
    edge = planner.recommend(track, speed_mps=1.5)
    assert edge['clearance_m'] == .05
    assert edge['target_speed_mps'] == 0.
    assert edge['target_throttle'] == 0.
    assert not edge['allow_boost']


def test_missing_speed_preserves_geometry_telemetry_without_throttle_command():
    from runtime.speed_planner import SpeedPlanner

    planner = SpeedPlanner(CALIBRATION)
    track = samples(curvature=.2)

    for speed in (None, float('nan'), -1., True):
        result = planner.recommend(track, speed_mps=speed)
        assert result['status'] == 'speed_unavailable'
        assert result['curve_distance_m'] == .25
        assert result['target_speed_mps'] is not None
        assert result['target_throttle'] is None
        assert not result['allow_boost']


@pytest.mark.parametrize('track', ((), [(1., 0., .2), (1.1, 0., .2), (1.2, 0., .2)],
                                    [(.2, 0., .2), (.3, 0., .2), (.75, 0., .2)],
                                    [(.2, 0., .2), (.3, 0., .2), (.3, 0., .2)],
                                    [(.2, 0., .2), (.3, float('nan'), .2), (.4, 0., .2)]))
def test_incomplete_or_invalid_geometry_reverts_to_existing_controller(track):
    from runtime.speed_planner import SpeedPlanner

    result = SpeedPlanner(CALIBRATION).recommend(track, speed_mps=1.)

    assert result['status'] == 'lane_unavailable'
    assert result['target_speed_mps'] is None
    assert result['target_throttle'] is None
    assert not result['allow_boost']


@pytest.mark.parametrize('updates', ({'schema_version': True}, {'braking_mps2': 0},
                                      {'lateral_accel_mps2': float('inf')}, {'min_clearance_m': -1},
                                      {'throttle_to_speed': [[0, 0], [1, 2], [.9, 3]]},
                                      {'throttle_to_speed': [[0, 0], [1, 3], [1.1, 4]]},
                                      {'throttle_to_speed': [[0, 0], [1, 2]]},
                                      {'throttle_to_speed': [[0, 0], [.5, 2], [1, 2]]}))
def test_invalid_calibration_rejected_at_load(updates):
    from runtime.speed_planner import SpeedPlanner

    config = copy.deepcopy(CALIBRATION)
    config.update(updates)
    with pytest.raises(ValueError):
        SpeedPlanner(config)
