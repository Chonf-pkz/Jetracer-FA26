"""V12: one test per fault seen in the V11 runs of 2026-12-24, plus reverse.

Pictures are drawn; see jet5_v12_world.py. Nothing here proves the real car.
"""
import json
import math

import cv2
import numpy as np
import pytest

from jet5_v12_world import CFG, CROSS, OUTER, ROW, TEE, World, drive
from runtime.jet5_corner_v12 import CornerTrack, TopView, find_corners
from runtime.jet5_guide_v12 import SignGuideV12, read_ban
from runtime.jet5_lane_v11 import Jet5LaneAssistV11, load_config as load_v11
from runtime.jet5_lane_v12 import CONFIG, Jet5LaneAssistV12, LightGateV12, load_config
from runtime.jet5_signs import LEFT, RIGHT
from runtime.jet5_turn_v12 import Geometry, Pose, TurnDriver


def rad(d):
    return math.radians(d)


@pytest.fixture(scope="module")
def cross_run():
    return drive(World(CROSS, 1), Pose(-.2, -1.2, 0.), RIGHT)


# ---- configuration --------------------------------------------------------
@pytest.mark.parametrize("bad", [{"nope": 1}, {"reverse_enabled": 1}, {"turn_radius_m": -1},
                                 {"reverse_throttle": .2}, {"reverse_limit": 3}, {"neutral_s": .3},
                                 {"min_clearance_m": float("nan")}])
def test_config_rejects(tmp_path, bad):
    path = tmp_path/"c.json"
    path.write_text(json.dumps(bad))
    with pytest.raises(ValueError):
        load_config(path)


def test_switches_off_gives_v11():
    world, base = World(OUTER, 1), load_v11()
    off = dict(CFG, corner_lock_enabled=False, late_turn_enabled=False, outer_red_filter_enabled=False,
               red_lost_hold_enabled=False)
    new, old = Jet5LaneAssistV12(True, off, base), Jet5LaneAssistV11(True, base)
    for k in range(25):
        frame, t = world.frame(Pose(-.27, -1.3+.006*k, .02)), .1+.06*k
        assert new.observe(frame, t) == old.observe(frame, t)
        assert new.adjust(.2, .1, .1) == old.adjust(.2, .1, .1)
        assert new.gear == 1


# ---- corner lock (runs 201849, 201926, 202226) ------------------------------
@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("place", [CROSS, OUTER])
def test_corner_is_measured_in_metres(side, place):
    world, view = World(place, side), TopView(CFG)
    for z in (.9, .6, .4):
        paint, seen = view.white(world.frame(Pose(-.5*place.road, -z-.17, 0.)), ROW, side)
        near = find_corners(paint, seen)
        assert near and near[0].z == pytest.approx(z, abs=.03)
        assert near[0].x == pytest.approx(.5*place.road, abs=.03)


def follow(track, world, poses, t=0.):
    for pose in poses:
        t += .1
        track.update(world.frame(pose), t, ROW, (.15, 1.2))
        yield t


def test_lock_never_jumps_to_the_far_corner():
    world, track = World(OUTER, 1), CornerTrack(CFG)
    track.reset(1)
    ys = np.arange(-1.1, -.20, .01)
    for y, _ in zip(ys, follow(track, world, [Pose(-.3, y, 0.) for y in ys])):
        if track.locked:
            assert track.z == pytest.approx(-y-.17, abs=.06)
    assert track.locked and not track.lost and track.source != "near"


def test_tee_is_told_from_a_crossing():
    for place, tee in ((TEE, True), (CROSS, False), (OUTER, False)):
        track = CornerTrack(CFG)
        track.reset(1)
        for _ in follow(track, World(place, 1), [Pose(-.5*place.road, y, 0.) for y in np.arange(-1.1, -.55, .012)]):
            pass
        assert track.tee is tee


def test_memory_ends_by_distance_and_by_time():
    blank = np.full((360, 640, 3), 70, np.uint8)
    for speed, limit in ((.15, "m"), (.01, "s")):
        track = CornerTrack(CFG)
        track.reset(1)
        list(follow(track, World(CROSS, 1), [Pose(-.2, y, 0.) for y in np.arange(-.8, -.6, .01)]))
        assert track.locked
        track.speed, t = speed, track.last
        while not track.lost:
            t += .1
            track.update(blank, t, ROW)
            assert t < 30
        if limit == "m":
            assert track.blind > CFG["corner_memory_m"]
        else:
            assert track.last-track.seen > CFG["corner_memory_s"]


# ---- timing and clearance (runs 201926, 201958, 202121, 202036) ---------------
def test_turn_starts_later_than_v11_and_clears_the_corner(cross_run):
    assert cross_run["done"] and cross_run["clearance"] > .02
    start = next(p for p in cross_run["path"] if p.psi > rad(3))
    assert -.30 < start.y < -.12          # V11 started at about -0.45.


@pytest.mark.parametrize("place,side,order", [(CROSS, -1, LEFT), (OUTER, 1, RIGHT),
                                              (OUTER, -1, LEFT), (TEE, -1, LEFT)])
def test_closed_loop_turns_clear_the_paint(place, side, order):
    result = drive(World(place, side), Pose(-.5*place.road, -1.2, 0.), order)
    assert result["done"], result["stop"]
    assert result["clearance"] > .02
    assert -1 not in result["gears"]      # No reverse when a wide turn fits.


def test_losing_the_corner_does_not_stop(cross_run):
    assert "corner" not in cross_run["stop"]
    assert all(m in ("forward", "brake", "reverse", "settle") for m in cross_run["modes"])


def test_wide_offset_goes_to_the_outside():
    for side, order in ((1, RIGHT), (-1, LEFT)):
        shifts = []
        drive(World(OUTER, side), Pose(-.3, -1.2, 0.), order, seconds=5.,
              hook=lambda t, a, p: shifts.append(a.center.shift))
        assert shifts[-1] == pytest.approx(-side*CFG["wide_outer_m"], abs=.005)


# ---- no-entry sign (run 202201) ------------------------------------------------
def test_no_entry_turns_right_before_the_sign():
    orders = set()
    result = drive(World(OUTER, 1, ban=True), Pose(-.3, -1.2, 0.),
                   hook=lambda t, a, p: orders.add((a.signs.order, a.signs.order_from)))
    assert (RIGHT, "no_entry") in orders and not any(o == LEFT for o, _ in orders)
    assert result["done"] and result["clearance"] > .02
    assert max(p.y for p in result["path"]) < OUTER.arm


def test_no_entry_uses_the_left_opening_when_only_that_exists():
    world = World(OUTER, -1, ban=True)
    result = drive(world, Pose(-.3, -1.2, 0.))
    assert result["done"] and result["clearance"] > .02


def test_no_entry_without_opening_stops_before_the_sign():
    world = World(OUTER, 1, ban=True)
    world.floor = [f for f in world.floor if f[1] < -.2 or f[3] > 1.]   # No islands.
    result = drive(world, Pose(-.3, -1.2, 0.), seconds=20.)
    assert result["stop"] == "no_entry_no_turn"
    assert result["end"].y+CFG["car_front_m"] < world.ban[1]


def test_no_entry_reader():
    frame = np.full((360, 640, 3), 150, np.uint8)
    assert read_ban(frame) is None
    for radius in (16, 28, 45):
        sign = frame.copy()
        cv2.circle(sign, (430, 130), radius, (50, 50, 200), -1)
        assert read_ban(sign) is None     # A red lamp has no bar.
        cv2.rectangle(sign, (int(430-.8*radius), int(130-.17*radius)),
                      (int(430+.8*radius), int(130+.17*radius)), (230, 230, 230), -1)
        found = read_ban(sign)
        assert found and found.h == pytest.approx(2*radius, abs=6)
    box = frame.copy()
    cv2.rectangle(box, (400, 100), (450, 150), (50, 50, 200), -1)
    assert read_ban(box) is None


def test_red_box_beside_the_outer_road_never_holds():
    gate = LightGateV12(load_v11())
    frame = np.full((360, 640, 3), 120, np.uint8)
    for two_way in (True, False):
        gate = LightGateV12(load_v11())
        for k in range(10):
            gate.lit = type("L", (), dict(h=40, w=40, x=500, y=60, color="red"))()
            gate.reds, gate.outer_seen = 5, (.1*k if two_way else None)
            gate.lit_seen = .1*k
            gate._decide(.1*k, False)
        assert gate.hold is (not two_way)


@pytest.mark.parametrize("reds,enabled,distance,hold", [(8, True, .40, True), (8, False, .40, False),
                                                        (3, True, .40, False), (8, True, .70, False)])
def test_confirmed_red_lost_at_the_crosswalk_still_stops(reds, enabled, distance, hold):
    """Run 201958: one more unread frame and V11 would have driven on."""
    gate = LightGateV12(load_v11())
    gate.lost_hold = enabled
    lamp = type("L", (), dict(h=20, w=20, x=450, y=100, color="red"))()
    gate.zebra = type("Z", (), dict(distance=distance))()
    for k in range(reds):
        t = .1*k
        gate.lit, gate.lit_seen, gate.zebra_seen, gate.reds, gate.color = lamp, t, t, k+1, "red"
        gate._decide(t, False)
    assert gate.state == "approach" and not gate.hold
    for k in range(6):
        t += .1
        gate.reds, gate.color, gate.zebra_seen = 0, "", t
        gate._decide(t, False)
    assert gate.hold is hold
    if hold:
        gate.color, gate.greens = "green", gate.cfg["green_frames"]
        gate._decide(t+.1, False)
        assert not gate.hold


# ---- automatic reverse (Huy's blue path) -----------------------------------------
def test_late_corner_reverses_by_itself():
    log = []
    result = drive(World(CROSS, 1), Pose(-.2, -.20, 0.), RIGHT,
                   hook=lambda t, a, p: log.append((t, a.gear, a.signs.driver.steer if a.signs.driver else 0.,
                                                    a.report()["v12_event"])))
    assert result["done"], result["stop"]
    assert "reverse" in result["modes"] and result["modes"].count("reverse") <= 2
    assert result["clearance"] > 0
    # Opposite lock while reversing, neutral on both sides of it.
    assert all(steer < 0 for _, gear, steer, _ in log if gear < 0)
    gears = [g for _, g, _, _ in log]
    first = gears.index(-1)
    quiet = 0
    while gears[first-1-quiet] == 0:
        quiet += 1
    assert quiet*.055 >= .65
    assert all(not (a == -1 and b == 1) for a, b in zip(gears, gears[1:]))
    event = next(e for *_, e in log if "event=reverse" in e)
    for key in ("clearance_m", "distance_m", "goal_deg", "psi_deg", "steer"):
        assert key+"=" in event


def test_reverse_switch_off_never_reverses():
    result = drive(World(CROSS, 1), Pose(-.2, -.20, 0.), RIGHT, cfg={"reverse_enabled": False})
    assert -1 not in result["gears"]


def test_reverse_without_motion_stops():
    result = drive(World(CROSS, 1), Pose(-.2, -.20, 0.), RIGHT, reverse_works=False)
    assert result["stop"] in ("reverse_no_motion", "turn_unverified")


def braked(**cfg):
    driver = TurnDriver(dict(CFG, **cfg), CROSS)
    driver.pose, driver.mode, driver.gear = Pose(-.03, .21, rad(52)), "brake", 0
    return driver


def test_reverse_limits():
    driver = braked()
    gain, clear = driver.geo.best_reverse(driver.pose, CROSS)
    assert 0 < gain*CFG["reverse_radius_m"] <= CFG["reverse_max_m"]+.03 and clear > 0
    driver.drive(1., rad(52))
    assert driver.mode == "reverse" and driver.gear == -1
    driver.drive(1.1, rad(40))
    assert driver.reason == "reverse_wrong_way" and driver.gear == 0
    spent = braked()
    spent.mode, spent.gear, spent.reverses = "forward", 1, CFG["reverse_limit"]
    spent.pose = Pose(.0, .27, rad(52))
    spent.drive(.1, rad(53))
    assert spent.reason == "reverse_limit" and spent.gear == 0


def test_red_light_and_stop_keep_neutral():
    assist = Jet5LaneAssistV12(True, dict(CFG))
    assist.signs.driver = braked()
    assist.signs.driver.gear = -1
    assert assist.gear == -1
    assist.light_hold = True
    assert assist.gear == 0
    assist.light_hold, assist.stop_reason = False, "x"
    assert assist.gear == 0


def test_frame_gap_during_a_turn_stops():
    guide = Jet5LaneAssistV12(True, dict(CFG)).signs
    world = World(CROSS, 1)
    guide.observe(world.frame(Pose(-.2, -.5, 0.)), 1.)
    guide.driver = braked()
    guide.observe(world.frame(Pose(-.2, -.5, 0.)), 1.5)
    assert guide.reason == "turn_frame_gap"


def test_clearance_signs():
    geo = Geometry(CFG)
    at = lambda x, y, d: float(geo.clearance([x], [y], np.array([rad(d)]), CROSS)[0])  # noqa: E731
    assert at(-.2, -.6, 0) == pytest.approx(.11, abs=.01)
    assert at(-.05, -.6, 0) < 0           # Over the inside tape.
    assert at(.4, .2, 90) == pytest.approx(.11, abs=.01)
