"""V11 centre driving and light lock on synthetic images only.

The floor is drawn with a pinhole camera from the course dimensions. It
proves logic and signs of steering, not behaviour of the real car.
"""
import json
import math

import cv2
import numpy as np
import pytest

from runtime.jet5_center_v11 import RoadCenter
from runtime.jet5_lane import Jet5LaneAssist
from runtime.jet5_lane_v11 import CONFIG, Jet5LaneAssistV11, load_config
from runtime.jet5_light_v11 import LightGate, read_lamps, read_zebra


CFG = load_config(CONFIG)
WHITE, YELLOW, RED = (225, 225, 225), (15, 195, 215), (55, 55, 190)


def draw(shapes, x=0., z=0., yaw=0., horizon=150, noise=0):
    """Shapes are (colour, floor polygon) with x to the right, z ahead."""
    frame = np.full((360, 640, 3), 70, np.uint8)
    frame[:horizon] = (170, 175, 175)
    c, s = math.cos(yaw), math.sin(yaw)
    for color, polygon in shapes:
        p = np.array(polygon, float)-(x, z)
        side, ahead = p[:, 0]*c-p[:, 1]*s, p[:, 0]*s+p[:, 1]*c
        points = []
        for i in range(len(p)):  # Clip against a near plane.
            a, b = (side[i-1], ahead[i-1]), (side[i], ahead[i])
            if (a[1] < .2) != (b[1] < .2):
                t = (.2-a[1])/(b[1]-a[1])
                points.append((a[0]+t*(b[0]-a[0]), .2))
            if b[1] >= .2:
                points.append(b)
        if len(points) > 2:
            q = [(320+CFG["camera_focal_px"]*u/v, horizon+CFG["camera_focal_px"]*CFG["camera_height_m"]/v)
                 for u, v in points]
            cv2.fillPoly(frame, [np.clip(np.round(q), -9000, 9000).astype(np.int32)], color)
    if noise:
        frame = np.clip(frame.astype(int)+np.random.RandomState(noise).randint(-8, 9, frame.shape),
                        0, 255).astype(np.uint8)
    return frame


def box(x0, x1, z0, z1):
    return [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]


def straight(half, dashes=False, left=True, right=True, length=9.):
    shapes = []
    if left:
        shapes.append((WHITE, box(-half-.05, -half, -1, length)))
    if right:
        shapes.append((WHITE, box(half, half+.05, -1, length)))
    if dashes:
        shapes += [(RED, box(half+.05, half+.25, -1, length))]
        shapes += [(YELLOW, box(-.015, .015, k*.27, k*.27+.09)) for k in range(-3, int(length/.27))]
    return shapes


def lamp(frame, color, x=440, y=80, size=20):
    cv2.circle(frame, (x, y), size//2, {"red": (60, 62, 150), "green": (70, 185, 100)}[color], -1)
    return frame


def zebra(z):
    return [(WHITE, box(-.17+.10*k, -.13+.10*k, z, z+.10)) for k in range(4)]


def feed(tracker, frame, count=20, start=0., dt=.04):
    for i in range(count):
        tracker.update(frame, start+i*dt)
    return start+count*dt


@pytest.mark.parametrize("half,dashes,source", [(.20, False, "two_borders"), (.30, True, "yellow")])
@pytest.mark.parametrize("horizon", [90, 150, 180])
def test_centre_and_steering_sign(half, dashes, source, horizon):
    for offset in (-.10, 0., .10):
        tracker = RoadCenter(CFG)
        feed(tracker, draw(straight(half, dashes), x=offset, horizon=horizon))
        assert tracker.source == source
        assert tracker.center.x == pytest.approx(-offset, abs=.03)
        assert tracker.weight == 1.
        if offset:
            assert tracker.steering*offset < 0  # Positive steering is right.


def test_dash_gaps_do_not_move_the_target():
    tracker, values = RoadCenter(CFG), []
    for i in range(70):
        tracker.update(draw(straight(.30, True), x=.08, z=i*.01, noise=i+1), i*.04)
        values.append(tracker.steering)
    assert np.ptp(values[25:]) < .12
    assert max(abs(np.diff(values[25:]))) < .05


def test_one_border_uses_the_recent_road_width_then_gives_up():
    tracker = RoadCenter(CFG)
    end = feed(tracker, draw(straight(.20), x=.05))
    only = draw(straight(.20, left=False), x=.05)
    end = feed(tracker, only, 20, end)
    assert tracker.source == "right_border"
    assert tracker.center.x == pytest.approx(-.05, abs=.03)
    end = feed(tracker, only, 80, end)
    assert tracker.source == "one_border" and tracker.weight == 0.


def test_no_line_blends_back_to_the_network_without_a_step():
    tracker = RoadCenter(CFG)
    end = feed(tracker, draw(straight(.20), x=.08))
    blank, weights = draw([]), []
    for i in range(30):
        tracker.update(blank, end+i*.04)
        weights.append(tracker.weight)
    assert weights[0] == 1. and weights[-1] == 0. and tracker.source == "no_paint"
    assert max(-np.diff(weights)) <= .101


def test_a_sudden_other_target_is_not_followed_at_once():
    tracker = RoadCenter(CFG)
    end = feed(tracker, draw(straight(.30, True), x=.18))
    before = tracker.steering
    tracker.update(draw(straight(.30, True), x=-.18), end)
    assert tracker.source == "jump_check" and tracker.steering == before
    for i in range(1, 6):
        tracker.update(draw(straight(.30, True), x=-.18), end+i*.04)
    # A confirmed new target restarts from the network, not at full weight.
    assert tracker.steering > 0 and tracker.weight < .5


def test_dashes_of_a_crossing_road_are_ignored():
    tracker = RoadCenter(CFG)
    cross = [(YELLOW, box(-.9+.27*k, -.81+.27*k, .72, .75)) for k in range(7)]
    feed(tracker, draw(straight(.20, length=.6)+cross))
    assert tracker.source != "yellow"


def test_simulated_drive_settles_in_the_middle():
    """Bicycle model with the same 40 ms loop, 2.4/s steering rate, 0.1 m/s."""
    for half, dashes, start in ((.30, True, .15), (.30, True, -.15), (.20, False, .07)):
        assist = Jet5LaneAssistV11(config=CFG)
        x, z, yaw, wheel, worst = start, 0., 0., 0., 0.
        for i in range(700):
            camera = (x+.17*math.sin(yaw), z+.17*math.cos(yaw))
            assist.observe(draw(straight(half, dashes), camera[0], camera[1], yaw), i*.04)
            assert not assist.stop_reason
            wanted, tau = assist.adjust(0., wheel, .14)
            step = (1-math.exp(-.04/tau))*(wanted-wheel)
            wheel += max(-.096, min(.096, step))
            angle = math.radians(wheel/CFG["steer_per_degree"])
            yaw += .1*.04*math.tan(angle)/CFG["wheelbase_m"]
            x, z = x+.004*math.sin(yaw), z+.004*math.cos(yaw)
            worst = max(worst, abs(x))
        assert abs(x) < .03 and abs(yaw) < .06 and worst < abs(start)+.03


def test_left_of_yellow_no_longer_stops_but_v10_did():
    """Same picture as the V10 opposite-lane test, in camera resolution."""
    small = np.full((90, 160, 3), 80, np.uint8)
    small[37:39, 32:52] = 230
    cv2.fillConvexPoly(small, np.array([[133, 36], [159, 36], [159, 60]]), (45, 45, 185))
    cv2.line(small, (133, 36), (159, 60), (230, 230, 230), 4)
    small[41:47, 91:98] = small[62:74, 102:114] = (18, 176, 210)
    frame = cv2.resize(small, (640, 360), interpolation=cv2.INTER_NEAREST)
    old, new = Jet5LaneAssist(), Jet5LaneAssistV11(config=CFG)
    for i in range(30):
        old.observe(frame, i*.04)
        new.observe(frame, i*.04)
    assert old.stop_reason == "opposite_lane"
    assert new.stop_reason == ""


@pytest.mark.parametrize("enabled", [True, False])
def test_red_zone_still_stops(enabled):
    cfg = dict(CFG, center_enabled=enabled, light_enabled=enabled)
    assist = Jet5LaneAssistV11(config=cfg)
    frame = np.full((360, 640, 3), 80, np.uint8)
    frame[264:, 202:438] = (55, 55, 193)
    for i in range(4):
        assist.observe(frame, i*.04)
    assert assist.stop_reason == "red_zone"


def test_both_switches_off_is_v10():
    cfg = dict(CFG, center_enabled=False, light_enabled=False)
    new, old = Jet5LaneAssistV11(True, cfg), Jet5LaneAssist(True)
    for i in range(60):
        frame = draw(straight(.30, True), x=.12-.004*i, z=.01*i, noise=i+1)
        assert new.observe(frame, i*.04) == old.observe(frame, i*.04)
        assert new.adjust(.2, .1, .14) == old.adjust(.2, .1, .14)
        assert new.stop_reason == old.stop_reason and not new.light_hold


def test_config_rejects_typos_and_bad_values(tmp_path):
    for text in ('{"center_enable": false}', '{"stop_distance_m": -1}', '{"light_enabled": 1}'):
        path = tmp_path/"c.json"
        path.write_text(text)
        with pytest.raises(ValueError):
            load_config(path)
    path.write_text(json.dumps({"light_enabled": False}))
    assert load_config(path)["light_enabled"] is False


def approach(color, distance, size=None):
    size = size or int(round(CFG["lamp_size_px_m"]/(distance+CFG["lamp_beyond_crosswalk_m"])))
    frame = draw(straight(.20)+zebra(distance))
    return lamp(frame, color, size=size) if color else frame


class Clock:
    def __init__(self):
        self.gate, self.now = LightGate(CFG), 0.

    def __call__(self, frame, count=1, **kwargs):
        for _ in range(count):
            self.now += .04
            self.gate.update(frame, self.now, 150, **kwargs)
        return self.gate


def test_crosswalk_distance_and_lamp_colour():
    for z in (.35, .50, .70):
        found, horizon = read_zebra(approach(None, z), CFG, 150)
        assert found.distance == pytest.approx(z, abs=.05) and horizon == pytest.approx(150, abs=8)
    for color in ("red", "green"):
        assert [p.color for p in read_lamps(approach(color, .5), CFG, 150)] == [color]
    assert read_zebra(draw(straight(.30, True)), CFG, 150)[0] is None


def test_red_stops_before_the_crosswalk_and_stable_green_releases():
    run = Clock()
    gate = run(approach("red", .70), 5)
    assert not gate.hold and gate.slow and gate.reason == "red_ahead"
    gate = run(approach("red", .36), 2)
    assert gate.hold and gate.reason in ("stop_red", "wait_red")
    # Four greens and a gap must not release it. Neither may a blank lamp.
    assert run(approach("green", .36), 4).hold and gate.reason == "wait_green_confirm"
    assert run(approach(None, .36), 500).hold and gate.reason == "wait_unreadable"
    assert not run(approach("green", .36), 5).hold and gate.reason == "green_go"


def test_one_red_frame_is_not_enough_and_another_lamp_cannot_release():
    run = Clock()
    assert not run(approach("red", .36), 1).hold
    assert run(approach("red", .36), 1).hold
    other = lamp(approach(None, .36), "green", x=120, y=80, size=24)
    assert run(other, 50).hold


def test_red_after_entering_the_junction_does_not_stop_midway():
    run = Clock()
    run(approach("red", .36), 3)
    run(approach("green", .36), 6)
    assert run(approach(None, .36), 15).state == "committed"
    assert not run(approach("red", .36), 50).hold
    assert run.gate.reason == "inside_junction"
    # Afterwards a new junction is obeyed again.
    run(draw([]), int(CFG["commit_s"]/.04))
    assert run(approach("red", .36), 3).hold


def test_red_again_before_the_line_stops_again():
    run = Clock()
    run(approach("green", .60), 6)
    assert run.gate.reason == "green_ahead"
    assert run(approach("red", .36), 3).hold


def test_no_light_or_foreign_light_never_locks():
    run = Clock()
    for z in (.7, .5, .36, .3):
        assert not run(approach(None, z), 20).hold
    # Lamp of a later junction: too small for this crosswalk.
    run = Clock()
    assert not run(approach("red", .36, size=14), 30).hold
    # Lamp of another road: no crosswalk across our own path.
    run = Clock()
    assert not run(lamp(draw(straight(.30, True)), "red"), 30, two_way=True).hold
    # Turning inside a junction.
    run = Clock()
    assert not run(approach("red", .36), 30, turning=True).hold


def test_camera_gap_does_not_join_two_reds_or_release_a_stop():
    run = Clock()
    run(approach("red", .36), 1)
    run.now += 1.
    assert not run(approach("red", .36), 1).hold
    assert run(approach("red", .36), 1).hold
    run(approach("green", .36), 4)
    run.now += 1.
    assert run(approach("green", .36), 1).hold


def test_long_red_freezes_sign_timeouts(monkeypatch):
    assist = Jet5LaneAssistV11(True, CFG)
    seen, held = [], [False]
    monkeypatch.setattr("runtime.jet5_signs.SignGuide.observe",
                        lambda self, frame, stamp, *a: seen.append(stamp))
    monkeypatch.setattr(assist.light, "update", lambda *a: held[0])
    frame = draw(straight(.20))
    for i in range(1500):
        held[0] = 10 <= i < 1490
        assist.observe(frame, i*.04)
    assert len(seen) == 20
    assert max(np.diff(seen)) < .05


def test_light_lock_works_with_centre_driving_off():
    assist = Jet5LaneAssistV11(True, dict(CFG, center_enabled=False))
    for i in range(12):
        assist.observe(approach("red", .36), i*.04)
    assert assist.light_hold and assist.center_weight == 0.
    assert assist.signs is not None and not assist.stop_reason
    # Steering stays exactly V10 while the throttle is locked.
    assert assist.adjust(.2, .1, .14) == Jet5LaneAssist.adjust(assist, .2, .1, .14)
