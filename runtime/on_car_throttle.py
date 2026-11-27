"""Bounded throttle adjustments for an explicitly armed benchmark trial."""

import math
from numbers import Real


PROFILES = ('baseline', 'early_brake', 'straight_plus')
MAX_SAMPLE_GAP_S = .05
TURN_TRACE_S = .25
STRAIGHT_TRACE_S = .35
STRAIGHT_ANGLE = .12
TURN_ANGLE = .15
TURN_RISE = .07
BRAKE_DELTA = .03
STRAIGHT_DELTA = .02
TIME_TOLERANCE_S = 1e-9


def _finite_number(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _continuous_trace(steering_trace):
    try:
        samples = tuple((timestamp, angle) for timestamp, angle in steering_trace)
    except (TypeError, ValueError) as error:
        raise ValueError('Steering trace requires timestamp and angle pairs') from error
    if any(not _finite_number(timestamp) or not _finite_number(angle) or not -1 <= angle <= 1
           for timestamp, angle in samples):
        raise ValueError('Steering trace requires finite timestamps and angles in [-1, 1]')
    start = 0
    for index, (before, after) in enumerate(zip(samples, samples[1:]), 1):
        interval = after[0] - before[0]
        if interval <= 0:
            raise ValueError('Steering trace timestamps must increase')
        if interval > MAX_SAMPLE_GAP_S + TIME_TOLERANCE_S:
            start = index
    return samples[start:]


def adjust_trial_risk(profile, policy_risk, steering_trace, min_throttle, max_throttle):
    """Modify the policy risk floor using a short trace ending at the current frame.

    Trace entries are ``(monotonic_seconds, signed_raw_steering)``. Small,
    stable steering is a proxy used to limit the experiment. The adaptive
    controller still applies its own risk and throttle bounds afterward.
    """
    if profile not in PROFILES:
        raise ValueError('Unknown on-car trial profile: {}'.format(profile))
    if not all(_finite_number(value) for value in (policy_risk, min_throttle, max_throttle)):
        raise ValueError('Trial risk and throttle limits must be finite')
    if not 0 <= policy_risk <= 1 or not 0 <= min_throttle <= max_throttle <= 1:
        raise ValueError('Trial risk and ordered throttle limits must be in [0, 1]')
    span = max_throttle - min_throttle
    if profile == 'baseline' or not span:
        return policy_risk

    samples = _continuous_trace(steering_trace)
    if len(samples) < 2:
        return policy_risk
    now, current_angle = samples[-1]
    recent_angles = [angle for timestamp, angle in samples if now - timestamp <= TURN_TRACE_S]
    entering_turn = (abs(current_angle) >= TURN_ANGLE
                     and abs(current_angle) - abs(recent_angles[0]) >= TURN_RISE)
    reversed_turn = min(recent_angles) <= -TURN_ANGLE and max(recent_angles) >= TURN_ANGLE
    if entering_turn or reversed_turn:
        return min(1., policy_risk + BRAKE_DELTA / span)

    if profile == 'straight_plus':
        for timestamp, angle in reversed(samples):
            if abs(angle) > STRAIGHT_ANGLE:
                break
            if now - timestamp + TIME_TOLERANCE_S >= STRAIGHT_TRACE_S:
                return max(0., policy_risk - STRAIGHT_DELTA / span)
    return policy_risk
