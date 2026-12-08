import json
import math

import cv2
import numpy as np
import pytest

from runtime.camera_alignment import (
    MIN_CALIBRATION_SAMPLES,
    PATTERN_SIZE,
    calibrate,
    find_corners,
    measure,
    validate_calibration,
)


IMAGE_SIZE = (640, 480)
SQUARE_SIZE_MM = 25.0
CAMERA_MATRIX = np.array([[575.0, 0.0, 318.0], [0.0, 580.0, 239.0], [0.0, 0.0, 1.0]])
DIST_COEFFS = np.zeros(5)


def _reference_calibration():
    return {
        "schema_version": 1,
        "camera_matrix": CAMERA_MATRIX.tolist(),
        "dist_coeffs": DIST_COEFFS.tolist(),
        "image_size": list(IMAGE_SIZE),
        "square_size_mm": SQUARE_SIZE_MM,
        "sample_count": MIN_CALIBRATION_SAMPLES,
        "reprojection_error_px": 0.4,
    }


def _project_checkerboard(pitch_deg, roll_deg, center=(100.0, -220.0, 128.0), yaw_deg=0.0):
    pitch, roll, yaw = map(math.radians, (pitch_deg, roll_deg, yaw_deg))
    level = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    pitch_rotation = np.array([[1, 0, 0], [0, math.cos(pitch), -math.sin(pitch)],
                               [0, math.sin(pitch), math.cos(pitch)]])
    roll_rotation = np.array([[math.cos(roll), -math.sin(roll), 0],
                              [math.sin(roll), math.cos(roll), 0], [0, 0, 1]])
    yaw_rotation = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                             [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    rotation = roll_rotation.dot(pitch_rotation).dot(level).dot(yaw_rotation)
    translation = -rotation.dot(np.asarray(center))
    corners = np.zeros((PATTERN_SIZE[0] * PATTERN_SIZE[1], 3), dtype=np.float32)
    corners[:, :2] = np.mgrid[0:PATTERN_SIZE[0], 0:PATTERN_SIZE[1]].T.reshape(-1, 2) * SQUARE_SIZE_MM
    pixels, _ = cv2.projectPoints(corners, cv2.Rodrigues(rotation)[0], translation,
                                  CAMERA_MATRIX, DIST_COEFFS)
    return pixels


def test_find_corners_refines_a_nine_by_six_checkerboard():
    image = np.full((480, 640, 3), 255, dtype=np.uint8)
    square = 37
    for row in range(7):
        for column in range(10):
            if (row + column) % 2 == 0:
                top, left = 100 + row * square, 130 + column * square
                image[top:top + square, left:left + square] = 0
    corners = find_corners(image)
    assert corners.shape == (54, 1, 2)
    assert np.isfinite(corners).all()
    assert np.ptp(corners[:, 0, 0]) == pytest.approx(8 * square, abs=1)


@pytest.mark.parametrize("pitch, roll, reverse", [(25.0, -8.0, False), (19.0, 7.0, True)])
def test_measure_recovers_pitch_roll_independent_of_board_orientation(monkeypatch, pitch, roll, reverse):
    corners = _project_checkerboard(pitch, roll, yaw_deg=6.0)
    if reverse:
        corners = corners[::-1].copy()
    monkeypatch.setattr("runtime.camera_alignment.find_corners", lambda _: corners)
    frame = np.zeros((IMAGE_SIZE[1], IMAGE_SIZE[0], 3), dtype=np.uint8)
    result = measure(frame, _reference_calibration())
    assert result["pitch_deg"] == pytest.approx(pitch, abs=0.01)
    assert result["roll_deg"] == pytest.approx(roll, abs=0.01)
    assert result["reprojection_error_px"] < 0.001


def test_measure_rejects_a_different_camera_resolution():
    with pytest.raises(ValueError, match="resolution|image size"):
        measure(np.zeros((240, 320, 3), dtype=np.uint8), _reference_calibration())


def test_calibrate_uses_diverse_views_and_returns_json_safe_intrinsics():
    parameters = [
        (23.0, -6.0, (100.0, -205.0, 138.0), -4.0),
        (27.0, -2.0, (114.0, -225.0, 117.0), -2.0),
        (32.0, 3.0, (88.0, -242.0, 153.0), 6.0),
        (25.0, 7.0, (129.0, -220.0, 123.0), 0.0),
        (36.0, 2.0, (75.0, -172.0, 128.0), 4.0),
        (23.0, 11.0, (106.0, -180.0, 110.0), -6.0),
        (28.0, -11.0, (133.0, -200.0, 164.0), -3.0),
        (35.0, 0.0, (91.0, -220.0, 154.0), 9.0),
    ]
    samples = [_project_checkerboard(*pose) for pose in parameters]
    result = calibrate(samples, IMAGE_SIZE, SQUARE_SIZE_MM)
    assert result["sample_count"] == MIN_CALIBRATION_SAMPLES
    assert result["schema_version"] == 1
    assert result["image_size"] == list(IMAGE_SIZE)
    assert result["reprojection_error_px"] < 0.001
    np.testing.assert_allclose(result["camera_matrix"], CAMERA_MATRIX, atol=0.1)
    json.dumps(result, allow_nan=False)


def test_calibrate_rejects_eight_copies_of_the_same_board_view():
    corners = _project_checkerboard(25.0, 2.0)
    samples = [corners.copy() for _ in range(MIN_CALIBRATION_SAMPLES)]
    with pytest.raises(ValueError, match="distinct|different viewpoints"):
        calibrate(samples, IMAGE_SIZE, SQUARE_SIZE_MM)


def test_find_corners_rejects_an_image_without_a_visible_board():
    with pytest.raises(ValueError, match="checkerboard"):
        find_corners(np.full((480, 640, 3), 255, dtype=np.uint8))


@pytest.mark.parametrize("key, value", [("sample_count", 7), ("reprojection_error_px", float("nan")),
                                        ("reprojection_error_px", 2.5)])
def test_validate_calibration_rejects_an_unreliable_persisted_profile(key, value):
    calibration = _reference_calibration()
    assert validate_calibration(calibration) == calibration
    calibration[key] = value
    with pytest.raises(ValueError, match="calibration"):
        validate_calibration(calibration)
