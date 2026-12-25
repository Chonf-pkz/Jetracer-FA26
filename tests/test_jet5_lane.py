import cv2
import numpy as np
import pytest

from runtime.jet5_lane import Jet5LaneAssist, NONE, lane_cue


def road():
    return np.full((90, 160, 3), 80, np.uint8)


def hatch(frame):
    for x in range(0, 160, 14):
        cv2.line(frame, (x, 52), (x-20, 89), (165, 145, 111), 2)


def test_feedback_moves_away_from_near_edge_with_zero_prediction():
    frame = road()
    cv2.fillConvexPoly(frame, np.array([[75, 55], [159, 55], [159, 89], [99, 89]]),
                       (65, 65, 190))
    cv2.line(frame, (75, 55), (99, 89), (240, 240, 240), 5)
    a = Jet5LaneAssist()
    assert a.observe(frame, 0.) == NONE
    assert a.adjust(0., 0., .14)[0] == 0.
    assert a.observe(frame, .04).source == 'red_edge'
    assert -.24 <= a.adjust(0., 0., .14)[0] < 0
    assert a.adjust(-.7, 0., .1)[0] == -.7
    assert a.observe(frame, .5) == NONE


def test_island_edge_with_far_end_left_of_center():
    frame = road()
    hatch(frame)
    cv2.fillConvexPoly(frame, np.array([[0, 55], [70, 55], [91, 89], [0, 89]]),
                       (75, 75, 75))
    cv2.line(frame, (70, 55), (91, 89), (230, 230, 230), 5)
    assert lane_cue(frame).source == 'island_edge'


def test_only_move_right_over_a_divider_when_right_side_is_clear():
    frame = road()
    cv2.rectangle(frame, (74, 67), (80, 78), (15, 192, 208), -1)
    a = Jet5LaneAssist()
    a.observe(frame, 0.)
    assert a.observe(frame, .04).source == 'on_divider'
    assert 0 < a.adjust(0., 0., .14)[0] <= .16
    cv2.line(frame, (86, 55), (110, 89), (230, 230, 230), 4)
    assert lane_cue(frame) == NONE


@pytest.mark.parametrize('source', ['red_zone', 'hatched_zone'])
def test_departure_needs_four_consecutive_fresh_frames(source):
    frame = road()
    if source == 'red_zone':
        frame[-20:, 50:110] = (60, 55, 198)
    else:
        hatch(frame)
    a = Jet5LaneAssist()
    for stamp in (0., .04, .08):
        assert a.observe(frame, stamp).source == source
        assert a.hold_start and not a.stop_reason
    a.observe(road(), .12)
    assert not a.hold_start and not a.stop_reason
    for stamp in (.16, .20, .24, .55, .59, .63):
        a.observe(frame, stamp)
        assert not a.stop_reason
    a.observe(frame, .67)
    assert a.stop_reason == source
    a.observe(road(), .71)
    assert a.stop_reason == source


def test_road_glare_crosswalk_and_distant_island_do_not_stop_car():
    island = road()
    hatch(island)
    cv2.line(island, (0, 81), (159, 86), (238, 238, 238), 5)
    crosswalk = road()
    crosswalk[60:86, ::3] = (230, 230, 230)
    distant_red = road()
    distant_red[44:64] = (50, 40, 215)
    for frame in (island, crosswalk, distant_red, road(), 255-road(), road()[:, :120]):
        a = Jet5LaneAssist()
        for i in range(10):
            assert a.observe(frame, i/30.) == NONE
            assert not a.stop_reason and not a.hold_start


def preview_island(left):
    frame = road()
    for x in range(94, 210, 12):
        cv2.line(frame, (x, 35), (x-27, 89), (169, 153, 110), 2)
    cv2.fillConvexPoly(frame, np.array([[0, 35], [79, 35], [130, 89], [0, 89]]),
                       (75, 75, 75))
    cv2.line(frame, (79, 35), (130, 89), (225, 225, 225), 6)
    frame[36:39, 31:36] = (20, 195, 210)
    return frame[:, ::-1].copy() if left else frame


@pytest.mark.parametrize('left', [True, False])
def test_preview_counters_both_islands_even_with_a_turn_request(left):
    frame = preview_island(left)
    a = Jet5LaneAssist(follow_signs=True)
    side = 1. if left else -1.
    for j in range(5):
        cue = a.observe(cv2.resize(frame, (640, 360)), j*.04)
    assert cue.source == ('island_left' if left else 'island_right')
    a.signs.request = -.8*side
    assert .15 < side*a.adjust(-.8*side, 0., .12)[0] <= .46
    a.signs.request = None
    assert a.adjust(.7*side, 0., .12)[0] == .7*side


def test_curve_preview_before_red_reaches_the_lower_rows_and_reset_on_gap():
    frame = road()
    frame[31:34, 5:54] = (42, 55, 174)
    frame[34:36, 5:54] = (228, 228, 228)
    pts = np.array([[4, 35], [50, 38], [80, 43], [156, 60]])
    cv2.polylines(frame, [pts], False, (48, 52, 180), 6)
    cv2.polylines(frame, [pts+[0, 4]], False, (230, 230, 230), 3)
    a = Jet5LaneAssist()
    for j in range(5):
        a.observe(frame, j*.04)
    assert a.cue.source == 'red_curve'
    assert a.adjust(.08, 0., .12)[0] < -.1
    assert a.observe(frame, 1.) == NONE
    frame[:35] = 80
    frame[35:42, :70] = 80
    for j in range(1, 7):
        assert a.observe(frame, 1.+j*.04).source != 'red_curve'


def test_crosswalk_with_hatching_beyond_bars_is_not_a_side_edge():
    frame = road()
    hatch(frame)
    frame[:, 28:135] = 80
    for x in (43, 70, 97, 124):
        frame[54:68, x:x+11] = 230
    frame[36:39, 41:48] = (25, 190, 210)
    assert lane_cue(frame) == NONE


def test_diagonal_zebra_by_island_does_not_steer_car():
    frame = road()
    frame[36:39, 31:36] = (20, 195, 210)
    for x in range(130, 175, 9):
        cv2.line(frame, (x, 52), (x-10, 82), (165, 145, 111), 2)
    cv2.fillConvexPoly(frame, np.array([[100, 57], [111, 56], [126, 68], [112, 69]]),
                       (240, 240, 240))
    assert lane_cue(frame) == NONE


def outside_road(start=113):
    frame = road()
    frame[37:39, 32:52] = 230  # pitch reference
    cv2.fillConvexPoly(frame, np.array([[start, 36], [159, 36], [159, 60]]),
                       (45, 45, 185))
    cv2.line(frame, (start, 36), (159, 60), (230, 230, 230), 4)
    frame[68:72, 102:108] = 205  # specular reflection
    return frame


def test_yellow_dash_with_glare_needs_two_fresh_frames_and_room_on_right():
    frame = outside_road()
    frame[64:78, 63:74] = (18, 176, 210)
    a = Jet5LaneAssist()
    for j in range(3):
        assert a.observe(frame, .05*j) == NONE
    assert a.observe(frame, .15).source == 'yellow_drift'
    assert 0. < a.adjust(-.2, 0., .14)[0] <= .21
    assert a.observe(frame, .5) == NONE
    cv2.line(frame, (88, 59), (105, 84), (230, 230, 230), 4)
    for j in range(8):
        assert a.observe(frame, .55+.05*j).source != 'yellow_drift'


@pytest.mark.parametrize('absent', ['yellow', 'shoulder', 'transverse'])
def test_no_perimeter_feedback_on_single_paint_or_junction(absent):
    frame = outside_road()
    if absent != 'yellow':
        frame[64:78, 63:74] = (18, 176, 210)
    if absent == 'shoulder':
        frame[:65, 108:] = 80
    if absent == 'transverse':
        frame[45:49] = (60, 60, 176)
    a = Jet5LaneAssist()
    for j in range(8):
        assert a.observe(frame, .05*j).source != 'yellow_drift'
        assert a.perimeter is None and not a.stop_reason


def test_two_dashes_across_axis_only_stop_when_confirmed_outside_a_turn():
    frame = outside_road(133)
    frame[41:47, 91:98] = (18, 176, 210)
    frame[62:74, 102:114] = (18, 176, 210)
    a = Jet5LaneAssist()
    for j in range(5):
        a.observe(frame, .05*j)
        assert not a.stop_reason
    a.observe(frame, .25)
    assert a.stop_reason == 'opposite_lane'
    b = Jet5LaneAssist(follow_signs=True)
    b.signs.stage, b.signs.advance_until = 'advance', 1.
    for j in range(8):
        b.observe(cv2.resize(frame, (640, 360)), .05*j)
        assert not b.stop_reason and b.adjust(-.7, 0., .12)[0] == 0.


def test_drift_correction_never_overrides_a_left_turn():
    frame = outside_road()
    frame[64:78, 63:74] = (18, 176, 210)
    a = Jet5LaneAssist(follow_signs=True)
    for j in range(6):
        a.observe(cv2.resize(frame, (640, 360)), .05*j)
    assert a.cue.source == 'yellow_drift'
    a.signs.stage, a.signs.request = 'turn', -.8
    assert a.adjust(0., 0., .12)[0] == -.8


def left_border_road(bend=False):
    frame = road()
    frame[36:39, 74:92] = 230
    start, dx = (60, 125) if bend else (38, 46)
    cv2.fillConvexPoly(frame, np.array([[start, 36], [0, 36], [0, 60], [start-dx, 60]]),
                       (45, 45, 185))
    cv2.line(frame, (start, 36), (start-dx, 60), (230, 230, 230), 4)
    frame[51:56, 58:(77 if bend else 67)] = (18, 176, 210)
    return frame


def test_left_border_needs_a_dash_and_room_on_the_right():
    a = Jet5LaneAssist()
    frame = left_border_road()
    for j in range(6):
        a.observe(frame, j*.05)
    assert a.cue.source == 'left_border_drift' and 0. < a.adjust(0., 0., .14)[0] <= .21
    frame[65:82, 91:96] = 235
    assert a.observe(frame, .3).source != 'left_border_drift'
    frame[51:56, 58:67] = 80
    a.observe(frame, .35)
    assert a.left_border is None


@pytest.mark.parametrize('condition', ['clear', 'gap', 'island_missing', 'stripe', 'straight'])
def test_right_bend_requires_recent_island_and_clear_road(condition):
    a = Jet5LaneAssist(follow_signs=True)
    def see(frame, stamp):
        a.observe(cv2.resize(frame, (640, 360), interpolation=cv2.INTER_NEAREST), stamp)
    if condition != 'island_missing':
        for j in range(7):
            see(preview_island(False), j*.05)
        assert a.last_right_island is not None
    if condition == 'straight':
        a.signs.straight_until = 4.
    bend = left_border_road(bend=True)
    if condition == 'stripe':
        bend[65:82, 91:96] = 235
    for j in range(7, 14):
        see(bend, j*.05 + (1. if condition == 'gap' else 0.))
    if condition == 'clear':
        assert a.cue.source == 'right_bend' and .3 < a.adjust(0., 0., .14)[0] <= .62
    else:
        assert a.cue.source != 'right_bend'


@pytest.mark.parametrize("missing", ["", "arm", "red", "gap"])
def test_avoid_front_of_island_only_after_confirming_l_shape(missing):
    f = road()
    f[36:39, 30:44] = 230
    if missing != "red":
        f[37:42, :24] = (46, 54, 178)
    if missing != "arm":
        cv2.line(f, (73, 37), (78, 55), (229, 229, 229), 4)
    cv2.line(f, (78, 55), (159, 55), (229, 229, 229), 4)
    a = Jet5LaneAssist()
    for j in range(4):
        a.observe(f, j*.05 + (1. if missing == 'gap' and j == 3 else 0.))
    if missing:
        assert a.cue.source != 'island_front'
    else:
        assert a.cue.source == 'island_front'
        assert -.46 <= a.adjust(.6, 0., .12)[0] < 0.


@pytest.mark.parametrize("second", [True, False])
def test_left_border_opposite_lane_confirmation_needs_two_far_right_dashes(second):
    f = road()
    cv2.fillConvexPoly(f, np.array([[48, 36], [0, 36], [0, 60]]), (42, 44, 184))
    cv2.line(f, (48, 36), (0, 60), (235, 235, 235), 4)
    f[38:42, 97:105] = (18, 176, 210)
    if second:
        f[61:72, 100:112] = (18, 176, 210)
    a = Jet5LaneAssist()
    for j in range(5):
        a.observe(f, .05*j)
        assert not a.stop_reason
    a.observe(f, .25)
    assert a.stop_reason == ('opposite_lane' if second else '')
