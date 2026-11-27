from runtime.controller import AdaptiveDriveController, SPEEDTRACK_CONTROLLER_OPTIONS


def controller():
    drive = AdaptiveDriveController(min_throttle=.20, max_throttle=.60, **SPEEDTRACK_CONTROLLER_OPTIONS)
    for _ in range(12):
        drive.update(0., dt=1/30, external_risk=.65)
    return drive


def test_straight_plan_can_release_rl_risk_within_auto_cap():
    drive = controller()
    fallback = drive.update(0., dt=1/30, external_risk=.65)
    command = drive.update(0., dt=1/30, external_risk=.65, speed_plan=(1., True))
    assert round(fallback.target_throttle, 2) == .34
    assert command.target_throttle == .60
    assert fallback.throttle < command.throttle <= fallback.throttle + .18 / 30 + 1e-9


def test_turn_or_recent_turn_cannot_release_rl_risk():
    drive = controller()
    immediate_turn = drive.update(.65, dt=1/30, external_risk=1., speed_plan=(.60, True))
    first_frame_after_turn = drive.update(0., dt=1/30, external_risk=1., speed_plan=(.60, True))
    assert immediate_turn.target_throttle == first_frame_after_turn.target_throttle == .20


def test_plan_without_boost_can_brake_earlier():
    drive = controller()
    result = drive.update(0., dt=1/30, external_risk=0., speed_plan=(.25, False))
    assert result.target_throttle == .25
