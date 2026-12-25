"""Camera-only tests. No physical motor or ONNX session required."""
import cv2
import numpy as np
import pytest

from runtime.jet5_lane import Jet5LaneAssist, Perimeter
from runtime.jet5_signs import BAN, LEFT, RIGHT, STRAIGHT, SignGuide, read_panels, stopped_view


def scene(*panels):
    image = np.full((360, 640, 3), 82, np.uint8)
    white = (217, 217, 217)
    for name, x, radius in panels:
        y = 112
        paint = (60, 60, 184) if name == BAN else (170, 108, 56)
        cv2.circle(image, (x, y), radius, paint, -1)
        thickness = max(2, int(radius * .2))
        if name == BAN:
            cv2.line(image, (x-radius*3//4, y), (x+radius*3//4, y), white, thickness)
        elif name == STRAIGHT:
            cv2.arrowedLine(image, (x, y+radius-5), (x, y-radius+6), white,
                            thickness, tipLength=.22)
        elif name in (LEFT, RIGHT):
            dx = int(.42*radius) * (1 if name == LEFT else -1)
            tip = (x+dx, y-radius//2)
            cv2.line(image, (x+dx, y+radius-6), tip, white, thickness)
            cv2.arrowedLine(image, tip, (x-dx, tip[1]), white, thickness, tipLength=.22)
    return image


@pytest.mark.parametrize("name", [LEFT, RIGHT, STRAIGHT, BAN])
def test_read_matching_front_facing_panel(name):
    signs = read_panels(scene((name, 480, 42)))
    assert [p.name for p in signs] == [name]


def test_blank_cropped_and_ambiguous_are_not_instructions():
    assert not read_panels(scene(("blank", 455, 32), (RIGHT, 635, 40)))
    for image in (scene((LEFT, 410, 40), (RIGHT, 540, 40)), scene((LEFT, 150, 40))):
        g = SignGuide()
        for t in range(10):
            g.observe(image, t*.1)
        assert g.stage == "lane" and g.adjust(.35, .14) == (.35, .14)


def test_near_straight_precedes_distant_left_then_clears():
    near = scene((STRAIGHT, 500, 39), (LEFT, 365, 21))
    far = scene((LEFT, 365, 21))
    g = SignGuide()
    for j in range(5):
        g.observe(near, j*.1)
    assert g.stage == "through" and g.direction == STRAIGHT
    assert abs(g.adjust(.8, .14)[0]) <= .12
    for j in range(5, 19):
        g.observe(far, j*.1)
    assert g.stage == "approach" and g.direction == LEFT
    assert g.request is None


@pytest.mark.parametrize("name, side", [(LEFT, -1), (RIGHT, 1)])
def test_command_requires_repetition_and_visible_rotation(name, side):
    g = SignGuide()
    frame = scene((name, 504, 47))
    for j in range(3):
        g.observe(frame, j*.1)
        assert g.request is None
    g.observe(frame, .3)
    assert g.stage == "turn" and .5 < side*g.adjust(-side*.8, .14)[0] <= .85
    g.observe(scene(), .4)
    assert g.direction == name and g.request*side > 0
    g.observe(frame, .8)
    assert g.reason == "turn_frame_gap" and g.request is None


def test_centre_ban_only_and_opt_out():
    lane = Jet5LaneAssist()
    signs = Jet5LaneAssist(follow_signs=True)
    for i in range(5):
        signs.observe(scene((BAN, 160, 38)), .05*i)
    assert not signs.stop_reason
    for i in range(3):
        frame = scene((BAN, 320, 38))
        lane.observe(frame, .4 + .05*i)
        signs.observe(frame, .4 + .05*i)
    assert not lane.stop_reason and signs.stop_reason == "no_entry_ahead"


def test_rotation_finishes_turn_and_releases_steering():
    g = SignGuide()
    for j in range(4):
        g.observe(scene((LEFT, 490, 47)), .1*j)
    assert g.stage == "turn"
    g.turn.degrees = -71.
    g.observe(scene(), .32)
    assert g.stage == "turn"
    g.observe(scene(), .36)
    assert g.stage == "exit" and g.request == 0.
    for j in range(4, 11):
        g.observe(scene(), j*.1)
        assert abs(g.adjust(.85, .1)[0]) <= .12
    assert g.stage == "lane" and not g.reason
    g.observe(scene(), 1.38)
    assert g.adjust(.85, .1)[0] == .85


def test_t_junction_waits_for_transverse_edge_after_sign_disappears():
    g = SignGuide()
    panel = scene((LEFT, 518, 42))
    panel[175:183, 55:575] = (45, 52, 160)
    for j in range(5):
        g.observe(panel, j*.1)
    for j in range(5, 11):
        g.observe(scene(), j*.1)
    assert g.stage == "crossing" and g.request is None
    close = scene()
    close[211:226, 55:575] = (40, 63, 184)
    for j in range(11, 13):
        g.observe(close, j*.1)
    assert g.stage == "turn" and g.request < 0


def test_outward_left_sign_turns_before_it_is_clipped():
    g = SignGuide()
    for i, (x, radius) in enumerate([(490, 18), (501, 19), (520, 20),
                                     (555, 25), (578, 29), (584, 30)]):
        f = scene((LEFT, x, radius))
        f[180:245, 570:] = (45, 52, 163)
        g.observe(f, i*.1)
    assert g.stage == "turn" and g.entry == "shoulder" and g.request < 0
    g.observe(scene(), .6)
    assert g.stage == "turn"


def test_stationary_side_panel_does_not_trigger_early_turn():
    g = SignGuide()
    f = scene((LEFT, 580, 29))
    f[180:245, 570:] = (45, 52, 163)
    for i in range(9):
        g.observe(f, i*.1)
    assert g.stage == "approach" and g.request is None


def test_30px_straight_sign_limits_countersteer_without_waiting_for_42px():
    g = SignGuide()
    for i in range(5):
        g.observe(scene((STRAIGHT, 415, 15)), i*.1)
    assert g.stage == "through"
    assert 0 <= g.adjust(.85, .1)[0] <= .12
    for i, x in enumerate((390, 365, 340, 320), 5):
        g.observe(scene((STRAIGHT, x, 18)), i*.1)
    assert -.24 <= g.adjust(.85, .1)[0] < 0


def test_t_growth_can_trigger_before_detector_loses_the_disk():
    g = SignGuide()
    for i, radius in enumerate((33, 35, 38, 46, 54, 58)):
        f = scene((LEFT, 455, radius))
        y = 176 if i < 4 else 186
        f[y:y+8, 65:565] = (55, 55, 170)
        g.observe(f, i*.1)
    assert g.stage == "turn" and g.entry == "t_approach"


def test_transverse_border_vetoes_exit_but_does_not_prolong_turn_forever():
    g = SignGuide()
    for i in range(4):
        g.observe(scene((LEFT, 510, 47)), i*.1)
    edge = scene()
    edge[151:165] = (62, 63, 160)
    edge[165:174] = (235, 234, 242)
    for i, angle in enumerate((56., 66., 69., 74., 82.)):
        g.turn.degrees = -angle
        g.observe(edge, .31+i*.01)
        assert g.stage == "turn" and g.border_across and g.request < -.5
    g.turn.degrees = -94.
    g.observe(edge, .37)
    assert g.reason == "turn_exit_blocked" and g.request is None


def corner_scene(direction, x, y, panel=True):
    image = scene((direction, 498, 46)) if panel else scene()
    lines = np.array([[159, y], [x, y], [x+28, y+27]]) * 4
    if direction == LEFT:
        lines[:, 0] = 639-lines[:, 0]
    cv2.polylines(image, [lines], False, (230, 230, 230), 13)
    return image


@pytest.mark.parametrize("name,side", [(RIGHT, 1), (LEFT, -1)])
def test_arrow_commits_direction_but_waits_for_inside_corner(name, side):
    g = SignGuide()
    for j in range(6):
        g.observe(corner_scene(name, 115, 47), .1*j)
    assert g.stage == "align" and g.request is None and g.visible_corner
    assert (g.visible_corner[0]-320)*side > 0
    assert abs(g.adjust(.85*side, .1)[0]) <= .08
    # The nearby disk has left view. Still wait for an open path.
    for j, y in enumerate((50, 54, 58, 61, 63, 67, 71, 73, 74), 6):
        g.observe(corner_scene(name, 116+j-6+max(0, y-63), y, False), .1*j)
        if y <= 67:
            assert g.stage == "align"
        assert g.request is None
    assert g.stage == "advance" and g.adjust(side*.8, .12)[0] == 0.
    for j in range(15, 26):
        g.observe(scene(), .1*j)
        if g.stage == "turn":
            break
    assert g.stage == "turn" and g.direction == name and g.request*side > .5


def test_no_blind_turn_into_corner_or_after_losing_it():
    for failure in ("corner_blocked", "corner_lost", "turn_frame_gap"):
        g = SignGuide()
        for j in range(4):
            g.observe(corner_scene(RIGHT, 84, 55), .1*j)
        assert g.stage == "align" and g.adjust(.8, .1)[0] < 0
        if failure == "corner_blocked":
            for j in range(4, 9):
                g.observe(corner_scene(RIGHT, 83, 60), .1*j)
        elif failure == "corner_lost":
            for j in range(4, 17):
                g.observe(scene(), .1*j)
                assert g.visible_corner is None
        else:
            g.observe(corner_scene(RIGHT, 115, 70), .7)
        assert g.reason == failure and g.request is None


def test_large_clipped_blue_post_must_be_central_and_persistent():
    g = SignGuide()
    image = scene()
    image[:210, 440:] = (169, 118, 52)
    for j in range(6):
        g.observe(image, j*.1)
    image[:210, 200:440] = (169, 118, 52)
    g.observe(image, .6)
    g.observe(image, .7)
    assert not g.reason
    g.observe(image, .8)
    assert g.reason == "sign_post_ahead"


def test_a_second_clipped_corner_cannot_displace_the_nearer_track_instantly():
    g = SignGuide()
    for j in range(4):
        g.observe(corner_scene(LEFT, 114, 47), .1*j)
    original = g.corner
    assert original is not None
    for j in range(4, 7):
        g.observe(corner_scene(LEFT, 143, 70, False), .1*j)
        assert g.stage == 'align' and g.request is None
        assert g.corner == original and g.visible_corner is None


@pytest.mark.parametrize("name,side", [(RIGHT, 1), (LEFT, -1)])
def test_no_lock_if_inside_wheel_has_too_little_space(name, side):
    g = SignGuide()
    for j, y in enumerate((52, 52, 53, 55, 60, 65, 69, 71, 73, 75)):
        g.observe(corner_scene(name, 117, y), .1*j)
        if j == 5:
            assert g.adjust(.8*side, .12)[0]*side < 0
        assert g.request is None
    assert g.reason == 'corner_tight'


def test_perimeter_corner_must_grow_and_move_outward_before_side_exit():
    g = SignGuide()
    g.panel = read_panels(scene((LEFT, 522, 42)))[0]
    g.stage, g.entry = 'align', 'shoulder'
    for j, tip in enumerate(((131, 41), (136, 43), (141, 46), (146, 49), (148, 50))):
        g._align(scene(), .1*j, tip)
    assert g.stage == 'advance'
    g.observe(scene(), .5)
    g.observe(scene(), .95)
    assert g.reason == 'turn_frame_gap' and g.request is None
    g = SignGuide()
    g.stage, g.entry = 'align', 'shoulder'
    g.panel = read_panels(scene((LEFT, 522, 42)))[0]
    for j in range(7):
        g._align(scene(), .1*j, (149, 50))
    assert g.stage == 'align' and g.request is None


def test_close_straight_outward_track_prevents_right_snap_after_clipping():
    g = SignGuide()
    for j, x in enumerate((480, 493, 513, 535, 555, 576)):
        g.observe(scene((STRAIGHT, x, 36+j)), .1*j)
    for j in range(6, 50):
        g.observe(scene(), .1*j)
        assert g.straight_hold
        assert 0 <= g.adjust(.85, .13)[0] <= .035
    for j in range(50, 60):
        g.observe(scene(), .1*j)
    assert not g.straight_hold and g.adjust(.85, .13)[0] == .85


def test_reacquiring_an_arrow_does_not_reuse_straight_hold():
    g = SignGuide()
    for j, x in enumerate((480, 493, 513, 535, 555, 576)):
        g.observe(scene((STRAIGHT, x, 36+j)), .1*j)
    assert g.straight_hold
    for j in range(6, 20):
        g.observe(scene((LEFT, 424, 25)), .1*j)
    assert g.stage == "approach" and not g.straight_hold


def test_unseen_corner_cannot_keep_approaching_for_seven_seconds():
    g = SignGuide()
    g.stage, g.entry = 'align', 'shoulder'
    g.panel = read_panels(scene((LEFT, 522, 42)))[0]
    for j in range(13):
        g.observe(scene(), j*.1)
    assert g.reason == 'corner_lost' and g.request is None


def shoulder_left(x, radius):
    frame = scene((LEFT, x, radius))
    frame[180:245, 570:] = (45, 52, 163)
    return frame


def test_perimeter_left_keeps_tracking_until_advance_then_turns():
    g = SignGuide()
    road = Perimeter(122., 42., False)
    for j, (x, size) in enumerate(((448, 25), (459, 28), (466, 32), (480, 33), (495, 36))):
        g.observe(shoulder_left(x, size), j*.1, road)
        assert g.request is None
    assert g.stage == "align" and g.panel.x >= 495
    g.observe(shoulder_left(500, 37), .5, road)
    assert g.entry == 'perimeter' and g.stage == 'advance'
    assert g.wait_disk_until is not None
    for j, x in enumerate((518, 536, 552, 560), 6):
        g.observe(shoulder_left(x, 41), j*.1, road)
        assert g.stage == 'advance' and g.request is None
    assert g.wait_disk_until is None
    for j in range(10, 16):
        g.observe(scene(), j*.1)
        assert g.adjust(-.6, .13)[0] == 0.
    g.observe(scene(), 1.61)
    assert g.stage == "turn" and g.request < -.5


@pytest.mark.parametrize('failure', ['lost', 'frozen', 'end_of_road'])
def test_early_perimeter_advance_needs_visual_progress(failure):
    g = SignGuide()
    road = Perimeter(122., 42., False)
    for j, x in enumerate((448, 459, 466, 480, 495, 500)):
        g.observe(shoulder_left(x, 28+j*2), j*.1, road)
    assert g.wait_disk_until is not None
    f = scene() if failure == 'lost' else shoulder_left(500, 38)
    if failure == 'end_of_road':
        f[180:202, 50:595] = (55, 55, 180)
    for j in range(6, 34):
        g.observe(f, j*.1, road)
        assert g.request is None
    assert g.reason == 'perimeter_unverified'


@pytest.mark.parametrize("lost", ["road", "stationary", "opposite", "gap", "unseen"])
def test_perimeter_does_not_infer_turn_from_stale_or_ambiguous_data(lost):
    g = SignGuide()
    road = Perimeter(122., 42., False)
    for j in range(3):
        g.observe(shoulder_left(574, 47), .1*j, road)
    assert g.stage == "align"
    if lost == "road":
        road = None
    if lost == "opposite":
        road = Perimeter(146., 96., True)
    frame = shoulder_left(574 if lost == 'stationary' else 620, 47)
    for j in range(3, 15):
        g.observe(scene() if lost == "unseen" else frame, .1*j+(.4 if lost == "gap" else 0.), road)
        assert g.request is None and g.stage == "align"
    assert g.reason == ("turn_frame_gap" if lost == "gap" else "corner_lost")


def test_clipped_rim_needs_a_previous_confirmed_left_and_two_fresh_sightings():
    road = Perimeter(122., 42., False)
    g = SignGuide()
    for j in range(3):
        g.observe(shoulder_left(574, 47), .1*j, road)
    g.observe(shoulder_left(610, 47), .3, road)
    assert g.stage == "align"
    g.observe(shoulder_left(620, 47), .4, road)
    assert g.stage == "advance" and g.entry == "perimeter"
    g = SignGuide()
    for j in range(8):
        g.observe(shoulder_left(620, 47), .1*j, road)
    assert g.stage == "lane" and g.request is None


def paired_approach(tip=True, second=True):
    f = corner_scene(RIGHT, 108, 42, False) if tip else scene()
    disk = scene((RIGHT, 528, 35))[76:149, 492:565]
    f[76:149, 509:548] = cv2.resize(disk, (39, 73))
    if second:
        f[:, 565:] = scene((LEFT, 596, 23))[:, 565:]
    return f


def test_nearer_oblique_right_disk_requires_pair_and_matching_corner():
    frame = paired_approach()
    assert {p.name for p in read_panels(frame)} == {LEFT, RIGHT}
    assert [p.name for p in read_panels(paired_approach(tip=False))] == [LEFT]
    assert not read_panels(paired_approach(second=False))
    assert 'biển gần phải' in stopped_view(frame) and 'thấy góc đảo' in stopped_view(frame)
    g = SignGuide()
    for j in range(4):
        g.observe(frame, j*.1)
    assert g.direction == RIGHT and g.stage == 'align' and g.request is None


@pytest.mark.parametrize('missing', ['', 'paint', 'motion', 'side', 'fresh'])
def test_right_corner_near_edge_must_be_tracked_out_of_the_way(missing):
    g = SignGuide()
    g.panel = read_panels(scene((RIGHT, 586, 34)))[0]
    g.stage, g.entry = 'align', 'corner'
    g.seen = -3. if missing == 'fresh' else 0.
    for j, (x, y) in enumerate(((125, 40), (131, 43), (137, 46), (143, 51), (146, 54), (149, 56))):
        point = (148, 54) if missing == 'motion' else (x-20 if missing == 'side' else x, y)
        g._align(scene(), j*.1, point, right_lane=missing != 'paint')
    if missing:
        assert g.stage == 'align' and g.request is None
        g._align(scene(), 1.6, None)
        assert g.reason == 'corner_lost'
    else:
        assert g.entry == 'wide_right' and g.stage == 'advance'
        for j in range(6, 20):
            g.observe(scene(), .1*j)
            assert g.stage == 'advance' and g.request is None
        g.observe(scene(), 2.)
        assert g.stage == 'turn' and g.request > .5


@pytest.mark.parametrize('first,second,expected', [
    (2.30, 2.43, 'advance'), (2.43, 2.55, 'align'), (2.30, 2.55, 'align')])
def test_wide_confirmation_can_finish_one_frame_after_disk_deadline(first, second, expected):
    g = SignGuide()
    g.panel = read_panels(scene((RIGHT, 586, 34)))[0]
    g.stage, g.entry, g.seen = 'align', 'corner', 0.
    g.first_corner = (126, 40)
    g.corner, g.corner_seen = (144, 53), first-.12
    g._align(scene(), first, (147, 55), right_lane=True)
    assert g.stage == "align"
    g._align(scene(), second, (148, 56), right_lane=True)
    assert g.stage == expected


def test_left_next_to_crosswalk_waits_for_new_inside_corner():
    f = corner_scene(RIGHT, 96, 45, False)
    f[:162] = scene((LEFT, 448, 44))[:162]
    for x in (25, 49, 74):
        f[192:228, x*4:x*4+49] = 230
    g = SignGuide()
    for j in range(12):
        g.observe(f, .1*j)
        assert g.request is None
    assert g.stage == 'align' and g.entry == 'zebra'
    for j in range(12, 16):
        g.observe(scene(), .1*j)
    assert g.stage == 'align' and g.entry == 'corner'
    for j, y in enumerate((54, 58, 62, 65, 68, 71, 74, 75), 16):
        g.observe(corner_scene(LEFT, 128, y, False), j*.1)
    assert g.stage == 'advance'
    for j in range(24, 33):
        g.observe(scene(), j*.1)
    assert g.stage == 'turn' and g.request < -.5


def test_static_zebra_times_out_instead_of_starting_a_blind_turn():
    f = corner_scene(RIGHT, 100, 45, False)
    f[:162] = scene((LEFT, 448, 44))[:162]
    for x in (25, 49, 74):
        f[192:228, x*4:x*4+49] = 230
    g = SignGuide()
    for j in range(35):
        g.observe(f, j*.1)
        assert g.request is None
    assert g.reason == "junction_unverified"


def test_marginal_left_tip_still_needs_growth_and_two_road_paints():
    for road in (None, Perimeter(116., 45., False)):
        g = SignGuide()
        g.panel = read_panels(shoulder_left(450, 27))[0]
        g.stage, g.entry = 'align', 'shoulder'
        g.first_x, g.first_h = 390, 36
        g._align(scene(), 0., (145, 41))
        g._align(scene(), .1, (148, 43))
        for j in range(2, 7):
            g.observe(shoulder_left(470+j*4, 28+j), .1*j, road)
        if road:
            assert g.stage == 'advance' and g.entry == 'perimeter'
        else:
            assert g.stage == 'align' and not g.request
