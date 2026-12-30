"""Behavior checks requiring no camera, model weights or motor driver."""
import numpy as np
from runtime.jet5_preview import Traffic, filtered_boxes


def box(name, x=1):
    return {'class': name, 'score': .8, 'bbox': [x, 1, x+10, 11]}


def test_red_survives_missing_wrong_lamp_and_sparse_green():
    t = Traffic()
    red = box('traffic_light_red')
    green = box('traffic_light_green')
    other = box('traffic_light_green', 50)
    for i, b in enumerate(([red], [], [other], [other], [other], [green], [green], [red,green])):
        assert t.update(b, i*.1, .3)['steering_candidate'] is None
    for stamp in (1., 1.1, 3., 3.2):
        assert t.update([green], stamp, .3)['light_hold']
    assert t.update([green], 3.4, .3)['steering_candidate'] == .3


def test_sign_review_never_overrides_stop_or_forces_turn():
    t = Traffic()
    arrow = box('turn_right_only')
    assert t.update([arrow], 0., -.2)['reason'] == 'confirm_arrow'
    row = t.update([arrow], .1, -.2)
    assert row['direction'] == 'turn_right_only' and row['steering_candidate'] is None
    assert t.update([arrow, box('no_entry')], .2, -.2)['reason'] == 'check_no_entry'
    assert t.update([box('traffic_light_unknown'), arrow], .3, -.2)['light_hold']


def test_bgr_lamp_filter_and_no_input_mutation():
    settings = dict(sign=.2, lit=.005, dark=.06)
    raw = box('traffic_light_unknown')
    frame = np.zeros((16,16,3), np.uint8)
    for color, expected in (((0,0,170),'red'), ((0,160,0),'green'), ((90,90,90),'unknown')):
        frame[:] = color
        found = filtered_boxes(frame, [raw, raw], settings)
        assert len(found)==1 and found[0]['class']=='traffic_light_'+expected
    assert raw['class']=='traffic_light_unknown'
