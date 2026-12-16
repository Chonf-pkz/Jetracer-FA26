import base64
import json
from collections import Counter

import cv2
import numpy as np
import pytest

from runtime.smartcity_saved_map import SavedGrid, make_saved_map
from tools.f2_dashboard import grid_from_message
from tools.f2_lane_map import LaneProjection, build_layer, fit_projection, pose_at, vote_points


def pixel_to_floor(pixels):
    return [{"pixel": [x, y], "base_xy_m": [(120-y)*0.025, (80-x)*0.025]} for x, y in pixels]


def calibration():
    intrinsics = {"image_size": [160, 120], "dist_coeffs": [0]*5,
                  "camera_matrix": [[110, 0, 80], [0, 110, 60], [0, 0, 1]]}
    measured = {"fit": pixel_to_floor([(20, 25), (140, 25), (20, 110), (140, 110)]),
                "check": pixel_to_floor([(60, 50), (105, 92)])}
    return intrinsics, measured


def test_fuses_visible_white_line_at_camera_pose_without_extrapolating():
    document = fit_projection(*calibration())
    assert document["check_max_error_m"] < 1e-5
    image = np.zeros((120, 160, 3), dtype=np.uint8)
    cv2.rectangle(image, (58, 30), (64, 108), (255, 255, 255), -1)
    cv2.rectangle(image, (150, 30), (155, 108), (255, 255, 255), -1)
    points = LaneProjection(document).floor_points(image)
    assert len(points) > 20
    assert 0.35 < points[:, 1].min() < points[:, 1].max() < 0.60
    grid = SavedGrid({"width": 100, "height": 100, "resolution": 0.05, "origin": [0, 0, 0],
                      "cells": base64.b64encode(bytes(10000)).decode("ascii")})
    votes = Counter()
    vote_points(votes, points, (2.0, 1.0, np.pi/2), grid)
    assert votes and set(votes.values()) == {1}
    assert all(27 <= cell % 100 <= 33 for cell in votes)
    vote_points(votes, points, (2.0, 1.0, np.pi/2), grid)
    assert set(votes.values()) == {2}


def test_rejects_reused_check_points_and_stale_tf():
    intrinsics, measured = calibration()
    measured["check"][0] = measured["fit"][0]
    with pytest.raises(ValueError, match="independent"):
        fit_projection(intrinsics, measured)
    correction = np.array([[0.9, 1.0, 2.0, 0.0]])
    odometry = np.array([[1.0, 0.0, 0.0, 3.1], [1.2, 0.2, 0.0, -3.1]])
    pose = pose_at(1.1, correction, odometry)
    assert pose[:2] == pytest.approx((1.1, 2.0))
    assert abs(pose[2]) == pytest.approx(np.pi)
    assert pose_at(1.5, correction, odometry) is None


def test_maps_camera_frames_in_rosbag_with_the_right_saved_grid(tmp_path):
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg

    store = get_typestore(Stores.ROS1_NOETIC)
    store.register(get_types_from_msg("geometry_msgs/TransformStamped[] transforms\n", "tf2_msgs/msg/TFMessage"))
    types = store.types

    def message(name, *fields):
        return types[name](*fields)

    def header(ns, frame):
        return message("std_msgs/msg/Header", 0, message("builtin_interfaces/msg/Time", *divmod(ns, 10**9)), frame)

    def transform(ns, parent, child, x, y):
        translation = message("geometry_msgs/msg/Vector3", x, y, 0.0)
        rotation = message("geometry_msgs/msg/Quaternion", 0.0, 0.0, 0.0, 1.0)
        return message("geometry_msgs/msg/TransformStamped", header(ns, parent), child,
                       message("geometry_msgs/msg/Transform", translation, rotation))

    image = np.zeros((120, 160, 3), dtype=np.uint8)
    cv2.rectangle(image, (58, 30), (64, 104), (255, 255, 255), -1)
    bag = tmp_path / "synthetic.bag"
    with Writer(bag) as writer:
        tf = writer.add_connection("/tf", "tf2_msgs/msg/TFMessage", typestore=store)
        camera = writer.add_connection("/csi_cam_0/image_raw", "sensor_msgs/msg/Image", typestore=store)
        maps = writer.add_connection("/map", "nav_msgs/msg/OccupancyGrid", typestore=store)

        def append(conn, ns, msg):
            writer.write(conn, ns, store.serialize_ros1(msg, conn.msgtype))

        ns = 1_000_000_000
        origin = message("geometry_msgs/msg/Pose", message("geometry_msgs/msg/Point", 0., 0., 0.),
                         message("geometry_msgs/msg/Quaternion", 0., 0., 0., 1.))
        info = message("nav_msgs/msg/MapMetaData", header(ns, "map").stamp, float(np.float32(0.05)), 100, 100, origin)
        occupancy = message("nav_msgs/msg/OccupancyGrid", header(ns, "map"), info, np.zeros(10000, dtype=np.int8))
        append(maps, ns, occupancy)
        for index in range(5):
            ns = 1_000_000_000 + 100_000_000*index
            steps = [transform(ns, "map", "odom", 0.0, 0.0),
                     transform(ns, "odom", "base_footprint", 0.5, 0.5)]
            append(tf, ns, message(tf.msgtype, steps))
            if index < 4:
                ns += 50_000_000
                append(camera, ns, message(camera.msgtype, header(ns, "camera"), 120, 160, "bgr8", 0, 480,
                                           image.reshape(-1)))
    bundle_path = tmp_path / "f2_saved_map.json"
    grid, _ = grid_from_message(occupancy, 0)
    bundle_path.write_text(json.dumps(make_saved_map(grid, [(0.5, 0.5), (2, 0.5)])), encoding="utf-8")
    layer = build_layer(bag, bundle_path, fit_projection(*calibration()), "/csi_cam_0/image_raw", 0.09, 3)
    assert layer["frames_with_pose"] == 4
    assert layer["cells"] and all(votes == 4 for _, votes in layer["cells"])
    grid["origin"][0] += 0.10
    bundle_path.write_text(json.dumps(make_saved_map(grid, [(0.5, 0.5), (2, 0.5)])), encoding="utf-8")
    with pytest.raises(ValueError, match="does not match"):
        build_layer(bag, bundle_path, fit_projection(*calibration()), "/csi_cam_0/image_raw", 0.09, 3)
