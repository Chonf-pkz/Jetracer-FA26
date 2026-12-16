"""Fit a measured image-to-floor homography and fuse visible lane paint from a ROS1 bag."""

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from runtime.smartcity_saved_map import SavedGrid, compose, load_saved_map  # noqa: E402
from tools.f2_dashboard import grid_from_message  # noqa: E402


def write_json(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, ensure_ascii=False, allow_nan=False, indent=2) + "\n",
                    encoding="utf-8")


def measurements(rows, image_size):
    if not isinstance(rows, list):
        raise ValueError("expected a list of measured pixel/floor pairs")
    pixels = np.asarray([row["pixel"] for row in rows], dtype=np.float64).reshape(-1, 2)
    ground = np.asarray([row["base_xy_m"] for row in rows], dtype=np.float64).reshape(-1, 2)
    if not (np.isfinite(pixels).all() and np.isfinite(ground).all() and
            (pixels >= 0).all() and (pixels < image_size).all()):
        raise ValueError("measurements must be finite and inside the calibrated image")
    return pixels, ground


def correct_pixels(pixels, camera_matrix, dist_coeffs):
    return cv2.undistortPoints(pixels.reshape(-1, 1, 2), camera_matrix, dist_coeffs,
                              P=camera_matrix).reshape(-1, 2)


def project_pixels(pixels, homography):
    homogeneous = np.column_stack((pixels, np.ones(len(pixels)))) @ homography.T
    result = np.full((len(pixels), 2), np.nan)
    valid = np.abs(homogeneous[:, 2]) > 1e-9
    result[valid] = homogeneous[valid, :2] / homogeneous[valid, 2:]
    return result


def fit_projection(intrinsics, measured):
    intrinsics = intrinsics.get("calibration", intrinsics)
    image_size = tuple(intrinsics["image_size"])
    if len(image_size) != 2 or any(type(value) is not int or value <= 0 for value in image_size):
        raise ValueError("camera calibration must declare its image size")
    camera_matrix = np.asarray(intrinsics["camera_matrix"], dtype=np.float64)
    coeffs = np.asarray(intrinsics["dist_coeffs"], dtype=np.float64).reshape(-1)
    if (camera_matrix.shape != (3, 3) or not np.isfinite(camera_matrix).all() or
            camera_matrix[0, 0] <= 0 or camera_matrix[1, 1] <= 0 or
            len(coeffs) not in (4, 5, 8, 12, 14) or not np.isfinite(coeffs).all()):
        raise ValueError("invalid camera intrinsics")
    pixels, xy = measurements(measured["fit"], image_size)
    held_pixels, held_xy = measurements(measured["check"], image_size)
    if len(pixels) < 4 or len(held_pixels) < 2:
        raise ValueError("use at least four fit points and two separate check points")
    if any(np.linalg.norm(pixels - point, axis=1).min() < 1.0 for point in held_pixels):
        raise ValueError("check points must be independent of fit points")
    corrected = correct_pixels(pixels, camera_matrix, coeffs)
    hull = cv2.convexHull(corrected.astype(np.float32)).reshape(-1, 2)
    ground_hull = cv2.convexHull(xy.astype(np.float32))
    if cv2.contourArea(hull) < 10 or cv2.contourArea(ground_hull) <= 1e-4:
        raise ValueError("fit points must span a two-dimensional region of the floor")
    transform, _ = cv2.findHomography(corrected, xy, method=0)
    if transform is None:
        raise ValueError("could not solve image-to-floor homography")
    if not np.isfinite(transform).all() or np.linalg.matrix_rank(transform) < 3:
        raise ValueError("degenerate image-to-floor homography")
    denominators = np.column_stack((hull, np.ones(len(hull)))) @ transform[2]
    if denominators.min() <= 0 <= denominators.max():
        raise ValueError("the calibration region crosses the homography horizon")
    errors = np.linalg.norm(
        project_pixels(correct_pixels(held_pixels, camera_matrix, coeffs), transform) - held_xy, axis=1)
    if not np.isfinite(errors).all():
        raise ValueError("check points could not be projected")
    return {"schema_version": 1, "frame": "base_footprint", "image_size": list(image_size),
            "camera_matrix": camera_matrix.tolist(), "dist_coeffs": coeffs.tolist(),
            "image_to_floor": transform.tolist(), "undistorted_roi": hull.tolist(),
            "check_errors_m": errors.tolist(), "check_max_error_m": float(errors.max())}


class LaneProjection:
    def __init__(self, calibration):
        if calibration.get("schema_version") != 1 or calibration.get("frame") != "base_footprint":
            raise ValueError("unsupported floor calibration")
        self.width, self.height = calibration["image_size"]
        camera_matrix = np.asarray(calibration["camera_matrix"], dtype=np.float64)
        coeffs = np.asarray(calibration["dist_coeffs"], dtype=np.float64)
        self.transform = np.asarray(calibration["image_to_floor"], dtype=np.float64)
        self.maps = cv2.initUndistortRectifyMap(camera_matrix, coeffs, None, camera_matrix,
                                                (self.width, self.height), cv2.CV_16SC2)
        self.roi = np.zeros((self.height, self.width), dtype=np.uint8)
        cv2.fillConvexPoly(self.roi, np.rint(calibration["undistorted_roi"]).astype(np.int32), 255)

    def floor_points(self, bgr):
        if bgr.shape != (self.height, self.width, 3):
            raise ValueError("bag camera resolution does not match floor calibration")
        image = cv2.remap(bgr, *self.maps, interpolation=cv2.INTER_LINEAR)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        white = cv2.bitwise_and(cv2.inRange(hsv, (0, 0, 175), (179, 68, 255)), self.roi)
        contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        mask = np.zeros_like(white)
        for contour in contours:
            width, height = cv2.minAreaRect(contour)[1]
            if cv2.contourArea(contour) >= 20 and max(width, height) >= 1.8*max(1, min(width, height)):
                cv2.drawContours(mask, [contour], 0, 255, cv2.FILLED)
        rows, cols = np.nonzero(mask[::3, ::3])
        xy = project_pixels(np.column_stack((3*cols, 3*rows)), self.transform)
        return xy[np.isfinite(xy).all(axis=1) & (xy[:, 0] >= 0)]


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec/1e9


def quaternion_yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def image_data(message):
    channels = {"mono8": 1, "bgr8": 3, "rgb8": 3}.get(message.encoding)
    if not channels or message.step < message.width*channels:
        raise ValueError("expected raw mono8, bgr8 or rgb8 camera frames")
    rows = np.asarray(message.data, dtype=np.uint8).reshape(message.height, message.step)
    pixels = rows[:, :message.width*channels].reshape(message.height, message.width, channels)
    if message.encoding == "mono8":
        return cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR)
    if message.encoding == "rgb8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    return pixels


def scan_bag_metadata(reader, grid):
    pairs = {("map", "odom"), ("odom", "base_footprint")}
    poses = defaultdict(dict)
    map_matches = False
    connections = [c for c in reader.connections if c.topic in ("/map", "/tf", "/tf_static")]
    if not any(connection.topic == "/map" for connection in connections):
        raise ValueError("bag needs /map from the same ROS session as the saved map")
    for connection, _, raw in reader.messages(connections=connections):
        message = reader.deserialize(raw, connection.msgtype)
        if connection.topic == "/map":
            if not map_matches and message.header.frame_id.lstrip("/") == "map":
                sample = grid_from_message(message, 0)
                map_matches = sample is not None and SavedGrid(sample[0]).map_id == grid.map_id
            continue
        for tf in message.transforms:
            pair = (tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/"))
            if pair in pairs:
                p, q = tf.transform.translation, tf.transform.rotation
                poses[pair][stamp(tf.header)] = (p.x, p.y, quaternion_yaw(q))
    if not map_matches:
        raise ValueError("bag /map does not match the saved map; save the map while recording this bag")
    if not all(poses[pair] for pair in pairs):
        raise ValueError("bag needs map→odom→base_footprint TF")
    return [np.asarray([(t, *pose) for t, pose in sorted(poses[pair].items())])
            for pair in [("map", "odom"), ("odom", "base_footprint")]]


def pose_at(time_s, correction, odometry):
    before = int(np.searchsorted(correction[:, 0], time_s, side="right")) - 1
    right = int(np.searchsorted(odometry[:, 0], time_s, side="right"))
    if before < 0 or right == 0 or right == len(odometry):
        return None
    a, b = odometry[right - 1], odometry[right]
    if time_s - correction[before, 0] > 0.50 or b[0] - a[0] > 0.25:
        return None
    fraction = (time_s - a[0])/(b[0] - a[0])
    robot = a[1:] + fraction*(b[1:] - a[1:])
    turn = math.atan2(math.sin(b[3]-a[3]), math.cos(b[3]-a[3]))
    robot[2] = a[3] + fraction*turn
    return compose(correction[before, 1:], robot)


def vote_points(votes, points, pose, grid):
    x, y, angle = pose
    c, s = math.cos(angle), math.sin(angle)
    cells = {grid.cell(x + c*dx - s*dy, y + s*dx + c*dy) for dx, dy in points}
    votes.update(index for index in cells if index is not None and grid.cells[index] <= 35)


def build_layer(bag, bundle, calibration, topic, interval, min_votes):
    from rosbags.highlevel import AnyReader

    grid, _ = load_saved_map(bundle)
    projection = LaneProjection(calibration)
    votes = Counter()
    candidates = accepted = 0
    previous = -math.inf
    with AnyReader([bag]) as reader:
        images = [c for c in reader.connections if c.topic == topic and c.msgtype.endswith("/Image")]
        if not images:
            raise ValueError("no raw images on {}".format(topic))
        correction, odometry = scan_bag_metadata(reader, grid)
        for connection, _, raw in reader.messages(connections=images):
            msg = reader.deserialize(raw, connection.msgtype)
            time_s = stamp(msg.header)
            if time_s <= 0 or time_s - previous < interval:
                continue
            previous = time_s
            candidates += 1
            pose = pose_at(time_s, correction, odometry)
            if pose is not None:
                vote_points(votes, projection.floor_points(image_data(msg)), pose, grid)
                accepted += 1
    if not accepted:
        raise ValueError("no sampled image has a recent TF pose")
    return {"schema_version": 1, "map_id": grid.map_id, "frame": "map", "source_bag": bag.name,
            "candidate_frames": candidates, "frames_with_pose": accepted, "min_votes": min_votes,
            "cells": [[index, count] for index, count in sorted(votes.items()) if count >= min_votes],
            "calibration_check_max_error_m": calibration["check_max_error_m"]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="operation", required=True)
    fit = sub.add_parser("fit")
    fit.add_argument("--intrinsics", type=Path, required=True)
    fit.add_argument("--measurements", type=Path, required=True)
    fit.add_argument("--output", type=Path, required=True)
    mapping = sub.add_parser("map")
    mapping.add_argument("bag", type=Path)
    mapping.add_argument("--saved-map", type=Path, required=True)
    mapping.add_argument("--calibration", type=Path, required=True)
    mapping.add_argument("--output", type=Path, required=True)
    mapping.add_argument("--camera-topic", default="/csi_cam_0/image_raw")
    mapping.add_argument("--interval", type=float, default=0.20)
    mapping.add_argument("--min-votes", type=int, default=3)
    args = parser.parse_args(argv)

    def load(path):
        return json.loads(path.read_text(encoding="utf-8"))

    try:
        if args.operation == "fit":
            document = fit_projection(load(args.intrinsics), load(args.measurements))
            print("Check points: max error {:.1f} cm".format(100*document["check_max_error_m"]))
        else:
            if not math.isfinite(args.interval) or args.interval <= 0 or args.min_votes <= 0:
                raise ValueError("interval and minimum votes must be positive")
            document = build_layer(args.bag, args.saved_map, load(args.calibration),
                                   args.camera_topic, args.interval, args.min_votes)
            print("{} frames with pose, {} lane cells".format(document["frames_with_pose"], len(document["cells"])))
        write_json(args.output, document)
    except (OSError, ValueError, KeyError, TypeError, cv2.error) as exc:
        parser.exit(1, "F2 lane map: {}\n".format(exc))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
