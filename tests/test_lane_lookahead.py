import hashlib
import json

import cv2
import numpy as np
import pytest


def calibration(tmp_path, **overrides):
    config = {
        'schema_version': 1,
        'frame_size': [320, 240],
        'image_points': [[24, 225], [296, 225], [103, 37], [217, 37]],
        'ground_points_m': [[-.8, .2], [.8, .2], [-.8, 2.2], [.8, 2.2]],
        'lane_width_m': .60,
        'vehicle_half_width_m': .085,
        'near_m': .35,
        'far_m': 2.05,
        'hsv_ranges': [[[0, 0, 170], [179, 75, 255]]],
    }
    config.update(overrides)
    path = tmp_path / 'calibration.json'
    path.write_text(json.dumps(config), encoding='utf-8')
    return path, config


def painted_lane(config, center, strokes=(-.3, .3)):
    """Draw lanes in ground coordinates and project onto the camera frame."""
    image_w, image_h = config['frame_size']
    frame = np.zeros((image_h, image_w, 3), dtype=np.uint8)
    ground_to_image = cv2.getPerspectiveTransform(np.float32(config['ground_points_m']),
                                                   np.float32(config['image_points']))
    forward = np.linspace(.2, 2.2, 250)
    for stroke in strokes:
        points = np.column_stack((center(forward) + stroke, forward)).astype(np.float32)
        pixels = np.rint(cv2.perspectiveTransform(points[None], ground_to_image)[0]).astype(np.int32)
        cv2.polylines(frame, [pixels], False, (255, 255, 255), thickness=4)
    return frame


def test_straight_lane_returns_ordered_metric_samples_and_clearance(tmp_path):
    from runtime.lane_lookahead import LaneLookahead

    path, config = calibration(tmp_path)
    camera = LaneLookahead.load(path)
    samples = camera.observe(painted_lane(config, lambda y: y * 0 + .04))
    assert camera.sha256 == hashlib.sha256(path.read_bytes()).hexdigest()
    assert len(samples) >= 3
    distances, curvature, clearance = np.asarray(samples).T
    assert np.all(np.diff(distances) > 0)
    assert distances[0] == pytest.approx(config['near_m'])
    assert distances[-1] == pytest.approx(config['far_m'])
    assert max(abs(curvature)) < .10
    assert np.median(clearance) == pytest.approx(.175, abs=.023)


def test_curvature_preserves_sign_across_reverse_bend(tmp_path):
    from runtime.lane_lookahead import LaneLookahead

    path, config = calibration(tmp_path)
    camera = LaneLookahead.load(path)
    samples = camera.observe(painted_lane(config, lambda y: .19 * (y - 1.20)**3))
    assert len(samples) >= 3
    assert samples[1][1] < -.20
    assert samples[-2][1] > .20


def test_returns_no_evidence_for_missing_ambiguous_or_wrong_size_frames(tmp_path):
    from runtime.lane_lookahead import LaneLookahead

    path, config = calibration(tmp_path)
    camera = LaneLookahead.load(path)
    center = lambda y: y * 0
    assert camera.observe(painted_lane(config, center, strokes=())) == ()
    assert camera.observe(painted_lane(config, center, strokes=(.3,))) == ()
    assert camera.observe(painted_lane(config, center, strokes=(-.6, 0, .6))) == ()
    assert camera.observe(np.zeros((120, 160, 3), dtype=np.uint8)) == ()


def test_lane_edge_can_return_negative_clearance(tmp_path):
    from runtime.lane_lookahead import LaneLookahead

    path, config = calibration(tmp_path)
    samples = LaneLookahead.load(path).observe(painted_lane(config, lambda y: y * 0 + .24))
    assert len(samples) >= 3
    assert np.median([row[2] for row in samples]) < 0


def test_forward_clearance_follows_observed_bend_instead_of_vehicle_yaw(tmp_path):
    from runtime.lane_lookahead import LaneLookahead

    path, config = calibration(tmp_path)
    frame = painted_lane(config, lambda y: .125 * (y - .35)**2)
    samples = LaneLookahead.load(path).observe(frame)
    assert len(samples) >= 3
    assert samples[-1][1] > .10
    assert samples[-1][2] > .12


@pytest.mark.parametrize('overrides', [
    {'schema_version': True},
    {'frame_size': [320, 0]},
    {'image_points': [[20, 40], [40, 40], [60, 40], [80, 40]]},
    {'far_m': 3.0},
    {'hsv_ranges': [[[0, 180, 170], [180, 75, 255]]]},
])
def test_rejects_invalid_calibration(tmp_path, overrides):
    from runtime.lane_lookahead import LaneLookahead

    path, _ = calibration(tmp_path, **overrides)
    with pytest.raises(ValueError):
        LaneLookahead.load(path)
