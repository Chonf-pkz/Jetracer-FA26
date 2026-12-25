"""Regression checks for the camera contract and Smart City scoring gates."""

import numpy as np
from gymnasium.utils.env_checker import check_env
import pytest

from .env import JetRacerEnv, reference_action


@pytest.fixture(scope="module")
def env():
    instance = JetRacerEnv(split="all")
    yield instance
    instance.close()


def drive(env, name, controller):
    env.reset(seed=88, options={"scenario": name})
    while not env.ended:
        _, _, _, _, info = env.step(controller(env))
    return info


def straight(_):
    return [0., 1.]


def test_camera_changes_with_motion_and_steering_has_delay(env):
    check_env(env, skip_render_check=True)
    image, _ = env.reset(seed=42, options={"scenario": "a_right_signal"})
    env.step([1., .9])
    assert env.steer == 0.
    for _ in range(3):
        env.step([1., .9])
    assert env.steer > 0.
    assert image.dtype == np.uint8
    assert image.shape == (90, 160, 3)
    assert not np.array_equal(image, env.render())


def test_crossing_red_is_counted_once_and_green_crossing_is_clear(env):
    violation = drive(env, "b_straight_glare", straight)
    assert violation["completed"] == 1
    assert violation["red_lights"] == 1
    waiting = drive(env, "b_straight_glare", reference_action)
    assert waiting["completed"] == 1
    assert waiting["red_lights"] == 0


def test_straight_at_mandatory_left_is_a_wrong_branch(env):
    info = drive(env, "a_left", straight)
    assert info["wrong_branch"] == 1
    assert info["branch_taken"] == "straight"
    assert info["reason"] == "wrong_branch"
    assert info["completed"] == 0


def test_vehicle_footprint_hits_a_solid_obstacle(env):
    env.reset(seed=88, options={"scenario": "a_straight"})
    x, y = env.xy
    env.scene.box("Test solid", (x + .42, y, .055), (.06, .09, .11), (19, 23, 29), solid=True)
    env.camera.prepare_faces()
    while not env.ended:
        _, _, _, _, info = env.step([0., .6])
    assert info["collisions"] == 1
    assert info["reason"] == "collision"



def test_camera_mount_sampling_is_reproducible_and_fixed_during_an_episode():
    env = JetRacerEnv(scenario="a_straight")
    try:
        image, first = env.reset(seed=42)
        repeated, again = env.reset(seed=42)
        assert np.array_equal(repeated, image)
        assert again["camera_pose_deg"] == first["camera_pose_deg"]
        assert first["camera_profile"] == "randomized"
        _, _, _, _, moved = env.step([.3, .5])
        assert moved["camera_pose_deg"] == first["camera_pose_deg"]
        _, another = env.reset(seed=123)
        assert another["camera_pose_deg"] != first["camera_pose_deg"]
    finally:
        env.close()


def test_fixed_camera_profile_changes_only_the_view(env):
    options = {"scenario": "a_left", "camera_profile": "nominal"}
    normal, nominal = env.reset(seed=17, options=options)
    xy = env.xy.copy()
    variant, offset = env.reset(seed=17, options={**options, "camera_profile": "left_lean"})
    assert np.allclose(env.xy, xy)
    assert not np.array_equal(normal, variant)
    assert offset["camera_pose_deg"] == {
        "pitch_down_deg": nominal["camera_pose_deg"]["pitch_down_deg"] + 7.,
        "yaw_right_deg": nominal["camera_pose_deg"]["yaw_right_deg"] - 10.,
        "roll_deg": nominal["camera_pose_deg"]["roll_deg"] - 6.,
    }



def test_steering_stage_holds_reference_throttle_and_excludes_heldout():
    instance = JetRacerEnv(split="train", scenario="a_straight", steering_stage=True)
    try:
        assert instance.action_space.shape == (1,)
        _, info = instance.reset(seed=42)
        assert info["camera_profile"] == "randomized"
        for _ in range(3):
            frame, reward, _, _, info = instance.step([0.])
        assert info["progress_m"] > .02
        assert np.isfinite(reward)
        assert instance.observation_space.contains(frame)
        with pytest.raises(ValueError, match="shape"):
            instance.step([0., 0.])
        with pytest.raises(ValueError, match="No scenarios"):
            JetRacerEnv(split="train", scenario="b_straight_glare", steering_stage=True)
    finally:
        instance.close()



@pytest.mark.parametrize("scenario", ["south_outer_east", "south_outer_west"])
def test_south_training_route_starts_and_stays_on_south_approach(env, scenario):
    from .env import Route

    options = env.cfg["steering_stage"]["extra_train_scenarios"][scenario]
    route = Route(env.layout, options)
    assert route.points[0, 1] > 2.2
    assert route.points[0, 1] == route.points[1, 1]
    assert route.points[-1, 1] < route.points[1, 1]
