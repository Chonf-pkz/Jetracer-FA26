"""Regression coverage for the versioned Jetson throttle policy."""
import hashlib
import json

import pytest

from runtime.controller import SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.throttle_policy import RISK_LEVELS, STATE_COUNT, ThrottlePolicy, state_index


def document():
    return {
        "schema_version": 1,
        "kind": "speedtrack_throttle_q",
        "model_id": "pilotnet",
        "min_throttle": 0.2,
        "max_throttle": 0.45,
        "table": [None] * STATE_COUNT,
        "metadata": {"controller_options": dict(SPEEDTRACK_CONTROLLER_OPTIONS)},
    }


def test_policy_replays_a_supported_observation_and_tracks_identity(tmp_path):
    obs = (0.62, 0.50, 0.34, 0.29, 1 / 30)
    index = state_index(*obs, 0.45)
    data = document()
    data["table"][index] = 2
    path = tmp_path / "throttle_policy.json"
    path.write_text(json.dumps(data), encoding="utf-8")

    policy = ThrottlePolicy.load(path)

    assert policy.recommend(*obs, 0.2, 0.45) == RISK_LEVELS[2]
    assert policy.recommend(*obs, 0.2, 0.40) is None
    assert policy.recommend(0.0, None, 0.0, 0.0, 1 / 30, 0.2, 0.45) is None
    assert policy.identity["sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.mark.parametrize(
    "update",
    [
        {"schema_version": True},
        {"model_id": "mobilenet_v3_small"},
        {"min_throttle": 0.45},
        {"max_throttle": float("nan")},
        {"metadata": {"controller_options": dict(SPEEDTRACK_CONTROLLER_OPTIONS, steering_gain=0.9)}},
        {"table": []},
        {"table": [None] * (STATE_COUNT - 1) + [True]},
        {"table": [None] * (STATE_COUNT - 1) + [len(RISK_LEVELS)]},
    ],
)
def test_policy_rejects_malformed_or_incompatible_artifacts(tmp_path, update):
    path = tmp_path / "throttle_policy.json"
    path.write_text(json.dumps(dict(document(), **update)), encoding="utf-8")
    with pytest.raises(ValueError):
        ThrottlePolicy.load(path)


def test_state_distinguishes_approaching_and_exiting_turn_at_different_fps():
    slow = state_index(0.50, 0.40, 0.40, 0.35, 2 / 30, 0.45)
    fast = state_index(0.50, 0.45, 0.40, 0.35, 1 / 30, 0.45)
    exiting = state_index(0.50, 0.60, 0.40, 0.35, 2 / 30, 0.45)
    assert slow == fast
    assert slow != exiting


def test_non_normalized_steering_cannot_match_a_supported_state():
    with pytest.raises(ValueError, match="normalized"):
        state_index(5.0, None, 0.0, 0.2, 1 / 30, 0.45)
