import math

import pytest

from runtime.on_car_throttle import adjust_trial_risk


def trace(angles, interval=.033):
    return tuple((10 + i * interval, value) for i, value in enumerate(angles))


@pytest.mark.parametrize('profile,risk,angles,expected', [
    ('baseline', .25, [.02] * 16, .25),
    ('baseline', .65, [.10, .20, .40], .65),
    ('early_brake', .50, [.30] * 16, .50),
    ('early_brake', .45, [.04, .06, .10, .20], .525),
    ('early_brake', .50, [.30, .10, 0., -.20], .575),
    ('early_brake', .98, [.04, .06, .10, .20], 1.),
    ('straight_plus', .30, [.03] * 16, .25),
    ('straight_plus', .03, [.03] * 16, 0.),
    ('straight_plus', .45, [.04, .06, .10, .20], .525),
    ('straight_plus', .50, [.01] * 10, .50),
    ('straight_plus', .50, [.01] * 13 + [.20, .14, 0.], .50),
])
def test_trial_throttle_adjustments(profile, risk, angles, expected):
    assert adjust_trial_risk(profile, risk, trace(angles), .20, .60) == pytest.approx(expected)


def test_gap_breaks_straight_trace_but_fresh_tail_can_recover():
    stale = trace([.03] * 16, interval=.055)
    assert adjust_trial_risk('straight_plus', .30, stale, .20, .60) == .30
    fresh = tuple((11 + i * .033, .03) for i in range(12))
    assert adjust_trial_risk('straight_plus', .30, stale + fresh, .20, .60) == pytest.approx(.25)


def test_timing_gap_does_not_manufacture_an_entry():
    angles = ((10.0, .02), (10.07, .30))
    assert adjust_trial_risk('early_brake', .30, angles, .20, .60) == .30
    assert adjust_trial_risk('straight_plus', .30, trace([.03] * 16), .20, .20) == .30


@pytest.mark.parametrize('profile,risk,angles,lo,hi', [
    ('unknown', .5, (), .2, .6),
    ('baseline', math.nan, (), .2, .6),
    ('early_brake', 1.01, (), .2, .6),
    ('straight_plus', .5, ((1, math.inf),), .2, .6),
    ('straight_plus', .5, ((1, .1), (1, .2)), .2, .6),
    ('straight_plus', .5, ((1, .1), (0, .2)), .2, .6),
    ('straight_plus', .5, ((1, .1), (2, 1.01)), .2, .6),
    ('straight_plus', .5, (), .6, .2),
    ('straight_plus', .5, (), .2, math.inf),
])
def test_invalid_inputs_rejected(profile, risk, angles, lo, hi):
    with pytest.raises(ValueError):
        adjust_trial_risk(profile, risk, angles, lo, hi)
