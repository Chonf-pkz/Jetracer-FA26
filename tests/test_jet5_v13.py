"""V13: one test per way in which V12 did not find an opening on 2026-12-24.

Pictures are drawn; see jet5_v12_world.py. Nothing here proves the real car.
"""
import json
import math

import numpy as np
import pytest

from jet5_v12_world import CFG, CROSS, OUTER, ROW
from jet5_v13_world import SEARCH, World, drive
from runtime.jet5_corner_v13 import CornerTrackV13
from runtime.jet5_guide_v12 import BAN, SignGuideV12
from runtime.jet5_guide_v13 import Look, SignGuideV13
from runtime.jet5_lane_v12 import Jet5LaneAssistV12
from runtime.jet5_lane_v13 import CONFIG, Jet5LaneAssistV13, load_config
from runtime.jet5_signs import RIGHT
from runtime.jet5_turn_v12 import Pose


BLANK = np.full((360, 640, 3), 70, np.uint8)
ALL = dict(CFG, **SEARCH)


def rad(d):
    return math.radians(d)


def assist_with_order(source="arrow", sign=.30, driven=0., **search):
    a = Jet5LaneAssistV13(True, dict(CFG), search=dict(SEARCH, **search))
    a.observe(BLANK, .05)
    a.signs.odo = driven
    a.signs._give_order(RIGHT, source, .05, 60)
    a.signs.sign_z = sign
    return a


def run(a, seconds, t=.05, frame=BLANK, dt=.06):
    """Feed one picture; returns [(look mode, gear, request)] per frame."""
    out = []
    for k in range(int(seconds/dt)):
        a.observe(frame, t+(k+1)*dt)
        out.append((a.signs.look.mode if a.look else "", a.gear, a.signs.request))
        if a.stop_reason:
            break
    return out


# ---- configuration ----------------------------------------------------------
@pytest.mark.parametrize("bad", [{"nope": 1}, {"search_enabled": 1}, {"look_back_m": .5}, {"look_limit": 9},
                                 {"look_peek_m": -1}, {"yaw_reckon_s": float("nan")}, {"look_back_m": True}])
def test_config_rejects(tmp_path, bad):
    path = tmp_path/"c.json"
    path.write_text(json.dumps(bad))
    with pytest.raises(ValueError):
        load_config(path)


def test_config_does_not_repeat_v12_keys():
    assert not set(json.loads(CONFIG.read_text(encoding="utf-8"))) & set(CFG)


def test_switch_off_is_v12():
    world = World(OUTER, 1)
    new = Jet5LaneAssistV13(True, dict(CFG), search=dict(SEARCH, search_enabled=False))
    old = Jet5LaneAssistV12(True, dict(CFG))
    assert type(new.signs) is SignGuideV12
    for a in (new, old):
        a.signs._give_order(RIGHT, "arrow", .1, 40)
        a.signs.sign_z = .8
    for k in range(40):
        frame, t = world.frame(Pose(-.3, -1.0+.012*k, .02)), .1+.06*k
        assert new.observe(frame, t) == old.observe(frame, t)
        assert new.adjust(.2, .1, .1) == old.adjust(.2, .1, .1)
        assert new.gear == old.gear and new.stop_reason == old.stop_reason


# ---- opening known by its opposite tip (213149, 213058, 212638) ----------------
@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("degrees", [-9., 0.])
def test_lock_from_the_opposite_tip_with_heading(side, degrees):
    world, track = World(CROSS, side), CornerTrackV13(ALL)
    track.reset(side)
    pose = Pose(-.22, -.24, rad(degrees))
    for k in range(8):
        track.update(world.frame(pose), .1*(k+1), ROW, (.10, .8, .55))
    assert track.locked and track.by_far
    assert track.known_heading == pytest.approx(pose.psi, abs=rad(3.5))
    s, c = math.sin(track.known_heading), math.cos(track.known_heading)
    z = track.z+.17
    assert -(track.x*c+z*s) == pytest.approx(pose.x, abs=.04)
    assert -(-track.x*s+z*c) == pytest.approx(pose.y, abs=.04)


def test_opposite_tip_far_before_the_sign_is_not_taken():
    world, track = World(OUTER, 1), CornerTrackV13(ALL)
    track.reset(1)
    for k in range(12):
        track.update(world.frame(Pose(-.3, -.30, 0.)), .1*(k+1), ROW, (.10, 1.35, 1.30))
    assert not track.by_far


def test_v12_stops_after_a_turn_and_v13_turns():
    start = Pose(-.23, -.27, rad(-9.))
    world, sign = World(CROSS, 1), (-.43, .44)
    assert drive(world, start, 12, sign)["stop"] == "turn_no_room"
    new = drive(world, start, 13, sign)
    assert new["done"] and not new["stop"] and new["clearance"] > 0


# ---- outer road without a horizon (212728, 213139) ------------------------------
def test_road_width_from_the_corner_side():
    g = Jet5LaneAssistV13(True, dict(CFG)).signs
    g.track.z, g.track.x, g.psi_seen = .36, .47, 0.
    assert g._place().road == .60 and SignGuideV12._place(g).road == .40
    g.track.x = .25
    assert g._place().road == .40


def test_v12_stops_without_road_width_and_v13_turns():
    start, world = Pose(-.45, -.9, 0.), World(OUTER, -1)
    old = drive(world, start, 12, (-.62, .1), no_width=True)
    assert old["stop"] == "turn_no_room" and old["end"].y < -.40
    new = drive(world, start, 13, (-.62, .1), no_width=True)
    assert new["done"] and new["clearance"] > 0 and "look_back" not in new["modes"]


# ---- the good runs stay as they are (213200, 213532) ------------------------------
@pytest.mark.parametrize("place,x,side", [(CROSS, -.2, -1), (OUTER, -.3, 1)])
def test_normal_turn_is_the_same_as_v12(place, x, side):
    sign = (-place.road-.03, place.arm+.04 if place is CROSS else .1)
    old, new = [drive(World(place, side), Pose(x, -.95, 0.), v, sign) for v in (12, 13)]
    assert old["done"] and new["done"] and new["modes"] == old["modes"]
    assert new["path"] == old["path"]


# ---- searching ----------------------------------------------------------------------
def test_passed_opening_is_found_by_reversing():
    world, start, sign = World(OUTER, -1), Pose(-.3, -.75, 0.), (-.62, .35)
    assert not drive(world, start, 12, sign, order_y=-.12, seconds=20.)["done"]
    new = drive(world, start, 13, sign, order_y=-.12)
    assert new["done"] and new["clearance"] > 0 and "look_back" in new["modes"]
    assert .10 < new["back"] < .36


def test_gear_never_changes_without_a_pause():
    out = run(assist_with_order(driven=.6), 30.)
    gears = [g for _, g, _ in out]
    assert {-1, 0, 1} <= set(gears)
    for a, b in zip(gears, gears[1:]):
        assert a*b >= 0
    first = gears.index(-1)
    assert gears[first-12:first] == [0]*12       # At least .7 s in neutral.


@pytest.mark.parametrize("driven", [0., .15, .8])
def test_reverse_only_over_the_way_it_came(driven):
    a = assist_with_order(sign=.5, driven=driven)
    a.signs._begin_look("turn_no_room", .05)
    allowed, back = min(SEARCH["look_back_m"], driven), 0.
    assert a.look.mode == ("neutral" if allowed >= .08 else "peek")
    t = .05
    while a.look is not None and a.look.mode in ("neutral", "back"):
        t += .06
        a.observe(BLANK, t)
        back = max(back, a.look.moved if a.look.mode == "back" else 0.)
        assert t < 6.
    assert back+CFG["reverse_coast_m"] <= allowed+.02 or back == 0.


def test_reverse_leads_back_along_a_begun_turn():
    a = assist_with_order(driven=.8)
    g = a.signs

    class Turned:
        pose = Pose(-.2, 0., rad(30.))
    g.driver = Turned()
    g._begin_look("turn_unverified", .05)
    assert g.look.back_steer == pytest.approx(CFG["turn_steer"])   # Same lock, right.
    g.driver = None
    g.look = None
    g._begin_look("turn_unverified", .05)
    assert g.look.back_steer == 0.


def test_search_ends_with_a_reason():
    a = assist_with_order(driven=.8)
    out = run(a, 60.)
    assert a.stop_reason == "opening_not_found" and a.gear == 0 and a.signs.request is None
    assert a.signs.looks == SEARCH["look_limit"]
    backs = sum(1 for (m, _, _), (n, _, _) in zip(out, out[1:]) if n == "back" != m)
    assert backs <= SEARCH["look_limit"]


def test_sign_is_kept_until_it_is_reached():
    a = assist_with_order(sign=1.3)
    run(a, 5.)
    assert a.signs.order == RIGHT and not a.stop_reason
    assert a.signs._sign_now() == pytest.approx(1.3-5*CFG["speed_mps"], abs=.05)
    old = Jet5LaneAssistV12(True, dict(CFG))
    old.signs._give_order(RIGHT, "arrow", .05, 30)
    old.signs.sign_z = 1.3
    for k in range(80):
        old.observe(BLANK, .1+.06*k)
    assert old.signs.order == ""                 # V12 forgot it and drove on.


def test_no_entry_search_keeps_the_order_and_does_not_reach_the_sign():
    a = assist_with_order(source=BAN, sign=.45, driven=0.)
    a.signs._begin_look("no_entry_no_turn", .05)
    a.signs.sign_z, a.signs.sign_odo = .45, a.signs.odo
    low, t = 1., .05
    while not a.stop_reason:
        t += .06
        a.observe(BLANK, t)
        assert a.signs.order in (RIGHT, "") and t < 60.
        low = min(low, a.signs._sign_now() or 1.)
    assert low > .25


def test_no_search_while_red_or_without_an_order(monkeypatch):
    a = assist_with_order(driven=.8)
    monkeypatch.setattr(a.light, "update", lambda *x, **k: True)
    assert all(m == "" and g == 0 for m, g, _ in run(a, 8.))
    a = Jet5LaneAssistV13(True, dict(CFG))
    assert all(m == "" for m, _, _ in run(a, 8.)) and not a.stop_reason


def test_red_during_the_search_freezes_it(monkeypatch):
    a = assist_with_order(driven=.8)
    t = .05
    while a.look is None or a.look.mode != "back":
        t += .06
        a.observe(BLANK, t)
        assert t < 10.
    moved = a.look.moved
    monkeypatch.setattr(a.light, "update", lambda *x, **k: True)
    for _ in range(50):
        t += .06
        a.observe(BLANK, t)
    assert a.look.moved == pytest.approx(moved, abs=.02) and a.look.mode == "back"


def test_lost_pictures_stop_the_search():
    a = assist_with_order(driven=.8)
    a.signs._begin_look("turn_no_room", .05)
    a.observe(BLANK, .10)
    a.observe(BLANK, .60)
    assert a.stop_reason == "turn_frame_gap" and a.signs.request is None


def test_stop_has_no_gear_and_no_way_back():
    a = assist_with_order(driven=.8, look_limit=1)
    run(a, 60.)
    for k in range(20):
        a.observe(BLANK, 100.+.06*k)
        assert a.stop_reason == "opening_not_found" and a.gear == 0


def test_a_farther_corner_is_not_taken_while_searching():
    g = assist_with_order(sign=.35, driven=.8).signs
    g._begin_look("opening_unseen", .05)
    g.sign_z, g.sign_odo = .35, g.odo
    assert g._range()[1] <= .51


# ---- heading on a bare wall (212547) ---------------------------------------------------
def test_heading_is_reckoned_only_for_a_short_while():
    start, sign = Pose(-.2, -.95, 0.), (-.43, .44)
    world = World(CROSS, 1)
    bare = lambda p: p.psi > rad(12.)            # noqa: E731
    out = drive(world, start, 13, sign, blind=bare, seconds=30.)
    g = out["assist"].signs
    assert g.reckoned <= SEARCH["yaw_reckon_s"]+.2


def test_look_modes():
    look = Look(ALL, "x", 0., .3, 0.)
    assert (look.mode, look.gear) == ("neutral", 0)
    look._to("back", 1.)
    assert look.gear == -1
    assert Look(ALL, "x", 0., .0, 0.).gear == 1


def test_report_has_the_log_columns():
    a = assist_with_order(driven=.8)
    run(a, 4.)
    assert {"look_mode", "look_why", "look_count", "look_moved_m", "sign_z_m", "found_by"} <= set(a.report())
    assert type(a.signs) is SignGuideV13
