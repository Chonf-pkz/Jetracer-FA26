"""V13.1 from pixels to steering. No test here hands an order to the guide."""
from pathlib import Path

import cv2
import numpy as np
import pytest

from jet5_v13_1_world import CROSS, OUTER, Pose, SignWorld, drive, paint
from runtime.controller import AdaptiveDriveController, SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.jet5_guide_v12 import read_ban
from runtime.jet5_lane_v13 import Jet5LaneAssistV13
from runtime.jet5_lane_v13_1 import ASSIST_VERSION, Jet5LaneAssistV13_1
from runtime.jet5_signs import read_panels


DATA = sorted((Path(__file__).parent/"data/ban_202201").glob("*.jpg"))


def where(kind, place, side):
    """An arrow stands on the right of the car, a no-entry sign on the far right island."""
    right = (.10, place.arm+.10)
    return (kind,)+(right if side > 0 else (-place.road-.05, place.arm+.10))


def steer_through(make):
    """Pictures of the car, in the order and at the times of the run."""
    assist, wheels = make(True), AdaptiveDriveController(
        min_throttle=.10, max_throttle=.12, **SPEEDTRACK_CONTROLLER_OPTIONS)
    for path in DATA:
        assist.observe(cv2.imread(str(path)), int(path.stem)/1000.)
        command = wheels.update(0., dt=.12, steering_assist=assist)
        assert np.isfinite(command.steering)
    return assist


def test_v13_fails_on_a_real_no_entry_sign_and_v13_1_does_not():
    assert len(DATA) > 8 and ASSIST_VERSION == "13.1"
    with pytest.raises(ValueError):
        steer_through(Jet5LaneAssistV13)
    guide = steer_through(Jet5LaneAssistV13_1).signs
    assert (guide.order, guide.order_from) == ("right", "no_entry") and not guide.reason


@pytest.mark.parametrize("place", [OUTER, CROSS])
def test_v13_fails_on_the_drawn_no_entry_sign(place):
    world = SignWorld(place, 1, [where("no_entry", place, 1)])
    with pytest.raises(ValueError):
        drive(world, Pose(-.5*place.road, -.95, 0.), Jet5LaneAssistV13)


def test_drawn_signs_are_read_by_the_real_reader():
    for kind in ("left", "right", "straight", "no_entry"):
        for h in (34, 48, 62):
            image = np.full((360, 640, 3), 172, np.uint8)
            paint(image, kind, 420, 130, h)
            assert [p.name for p in read_panels(image)] == [kind]
            assert (read_ban(image) is not None) == (kind == "no_entry")


CASES = [(kind, side, place, y) for kind, side in (("right", 1), ("left", -1), ("no_entry", 1))
         for place in (OUTER, CROSS) for y in (-.95, -.27)]


@pytest.mark.parametrize("kind,side,place,y", CASES)
def test_turn_from_pixels(kind, side, place, y):
    """y -.95: the corner is in view. y -.27: it has already left the picture."""
    out = drive(SignWorld(place, side, [where(kind, place, side)]), Pose(-.5*place.road, y, 0.))
    assert out["done"] and not out["stop"] and out["clearance"] > 0


def test_no_entry_with_only_a_left_opening():
    """The second track becomes the only one and goes on under V13 rules."""
    world = SignWorld(OUTER, -1, [("no_entry", .09, .50)])
    seen = []
    out = drive(world, Pose(-.3, -.95, 0.), hook=lambda t, a, p: seen.append(a.signs.order))
    assert out["done"] and not out["stop"] and out["clearance"] > 0
    assert "right" in seen and "left" in seen


@pytest.mark.parametrize("y", [-.95, -.27])
def test_straight_sign_goes_straight_on(y):
    out = drive(SignWorld(CROSS, 1, [("straight", .10, .50)]), Pose(-.2, y, 0.), seconds=20.)
    assert not out["stop"] and out["end"].y > .5 and abs(out["end"].psi) < .1


def test_no_entry_missed_opening_searches_without_an_exception():
    """So near that the corner is gone: search or stop with a reason, never an error."""
    modes = []
    world = SignWorld(CROSS, 1, [("no_entry", .09, .50)])
    out = drive(world, Pose(-.2, -.22, 0.), hook=lambda t, a, p: modes.append(a.report()["look_mode"]))
    assert out["done"] and "peek" in modes


def test_left_track_starts_again_after_a_search_move():
    guide = steer_through(Jet5LaneAssistV13_1).signs
    assert guide.other is not None
    guide.other.z, guide.other.x, guide.other.locked = .3, .3, True
    guide._begin_look("no_entry_no_turn", guide.now)
    assert guide.other.z is None and not guide.other.locked and guide.other.side == -1


@pytest.mark.parametrize("kind", ["right", "no_entry"])
def test_red_then_green_then_the_turn(kind):
    """Order, red lamp, wait without a time limit, green lamp, turn. All from pixels."""
    world = SignWorld(CROSS, 1, [where(kind, CROSS, 1)], zebra=-.16)
    world.light, held = "red", []

    def hook(t, assist, pose):
        held.append(assist.light_hold)
        if t > 5.:
            world.light = "green"
    out = drive(world, Pose(-.2, -.75, 0.), hook=hook)
    assert held.count(True) > 60 and not held[-1]
    assert out["done"] and not out["stop"] and out["clearance"] > 0


def test_no_entry_takes_the_right_opening_when_both_are_there():
    """V13 confirms the right corner later: the left one must not win that race."""
    from jet5_v13_1_world import Jet5LaneAssistV13_1 as Assist
    for x, y, psi in ((-.16, -.65, -.03), (-.20, -.60, 0.), (-.24, -.50, .03)):
        world, assist = SignWorld(CROSS, 1, [("no_entry", .09, .50)]), Assist(True)
        for k in range(24):
            assist.observe(world.frame(Pose(x, y+.0055*k, psi)), .055*k)
            assert assist.signs.order in ("", "right")
        assert assist.signs.order == "right" and assist.signs.track.locked


def test_a_bare_wall_never_raises():
    """No wall texture: V13 measures the turn on weak points or counts its arc."""
    world = SignWorld(CROSS, 1, [where("right", CROSS, 1)])
    world.wall = []
    out = drive(world, Pose(-.2, -.45, 0.), seconds=12.)
    assert "forward" in out["modes"]


def test_a_sign_without_any_opening_ends_with_a_reason():
    world = SignWorld(CROSS, 1, [where("no_entry", CROSS, 1)])
    out = drive(world, Pose(-.2, -.75, 0.), blind=lambda pose: pose.y > -.72)
    assert out["stop"] == "opening_not_found" and "look_back" in " ".join(out["modes"])


@pytest.mark.parametrize("looks,after", [(0, "look"), (3, "opening_not_found")])
def test_locked_corner_which_gets_lost_keeps_the_order(looks, after):
    """V12 drops the order here. The memory of the corner is aged by hand."""
    world, assist = SignWorld(CROSS, 1, [where("right", CROSS, 1)]), Jet5LaneAssistV13_1(True)
    guide, k = assist.signs, 0
    while not guide.track.locked:
        k += 1
        assist.observe(world.frame(Pose(-.2, -1.+.0055*k, 0.)), .055*k)
    guide.track.blind, guide.looks = 9., looks
    image = world.frame(Pose(-.2, -1.+.0055*k, 0.))
    image[175:] = 68
    assist.observe(image, .055*(k+1))
    if after == "look":
        assert guide.look is not None and guide.order == "right" and guide.look_why == "corner_lost"
    else:
        assert guide.look is None and assist.stop_reason == after


def test_corner_is_locked_while_the_car_reverses():
    guide = Jet5LaneAssistV13_1(True).signs
    track, world = guide.track, SignWorld(CROSS, 1)
    track.reset(1)
    track.backing, track.speed = True, -.17
    for k in range(20):
        track.update(world.frame(Pose(-.2, -.55-.0094*k, 0.)), .055*k, 163., (.10, 1.))
    assert track.locked and .45 < track.z < .75
