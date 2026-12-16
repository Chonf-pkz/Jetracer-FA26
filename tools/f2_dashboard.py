#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Loopback F2 viewer for the Jetson. Opens ROS subscriptions only."""
from __future__ import division, print_function

import argparse
import base64
import binascii
import hashlib
import io
import json
import math
import os
import socket
import sys
import tempfile
import time

try:
    from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer
    from SocketServer import ThreadingMixIn
    from urlparse import parse_qs, urlsplit
except ImportError:
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from socketserver import ThreadingMixIn
    from urllib.parse import parse_qs, urlsplit

from array import array

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = HERE if os.path.isdir(os.path.join(HERE, "runtime")) else os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from runtime.obstacle_avoidance import _is_number
from runtime.smartcity_route import live_pose, load_route, route_points
from runtime.smartcity_saved_map import (
    ScanMatcher, compose, load_registration, load_saved_map, make_saved_map, read_json,
    registration, scan_returns, wrap,
)

LIVE_MAP_MAX_AGE_S = 6.0
wall_time = getattr(time, "monotonic", time.time)


def live_map_id(run, slam_uri):
    if not run or not slam_uri:
        return None
    return "live-" + hashlib.sha256(json.dumps([run, slam_uri]).encode("utf-8")).hexdigest()


def f3_live_state(sample, map_id, rev, snapshot, now_ros, now_wall, get_pose):
    result = {"map_id": map_id, "grid": None, "map_status": "waiting", "pose": None}
    if sample is None or map_id is None or sample[0] != map_id:
        return result
    _, grid, stamp, received = sample
    stamp_age = now_ros - stamp
    fresh = (stamp > 0 and -0.3 <= stamp_age <= LIVE_MAP_MAX_AGE_S and
             0 <= now_wall - received <= LIVE_MAP_MAX_AGE_S)
    result["map_status"] = "fresh" if fresh else "stale"
    if snapshot != map_id or rev != str(grid["rev"]):
        result["grid"] = grid
    position = get_pose()
    if position is not None and all(_is_number(value) for value in position):
        result["pose"] = position
    return result


def atomic_json(path, value):
    data = json.dumps(value, indent=2, allow_nan=False).encode("utf-8")
    fd, temporary = tempfile.mkstemp(dir=os.path.dirname(path))
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
        os.rename(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def grid_from_message(msg, revision):
    width, height = msg.info.width, msg.info.height
    if not width or not height or not msg.info.resolution > 0:
        return None
    resolution = msg.info.resolution
    raw = array("b", msg.data)
    byte_values = raw.tobytes() if hasattr(raw, "tobytes") else raw.tostring()
    rows = [byte_values[i:i + width] for i in range(0, len(byte_values), width)]
    bounds = [(i, row) for i, row in enumerate(rows) if row.strip(b"\xff")]
    if not bounds:
        return None
    margin = 6
    low_x = max(0, min(width - len(row.lstrip(b"\xff")) for _, row in bounds) - margin)
    high_x = min(width, max(len(row.rstrip(b"\xff")) for _, row in bounds) + margin)
    low_y = max(0, bounds[0][0] - margin)
    high_y = min(height, bounds[-1][0] + margin + 1)
    cropped = b"".join(row[low_x:high_x] for row in rows[low_y:high_y])
    p, q = msg.info.origin.position, msg.info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    origin = [p.x + resolution*(c*low_x - s*low_y), p.y + resolution*(s*low_x + c*low_y), yaw]
    return {"rev": revision, "width": high_x-low_x, "height": high_y-low_y, "resolution": resolution,
            "origin": origin, "cells": base64.b64encode(cropped).decode("ascii")}, bytearray(cropped)


def route_is_free(points, grid, cells):
    ox, oy, yaw = grid["origin"]
    c, s = math.cos(yaw), math.sin(yaw)
    r, w, h = grid["resolution"], grid["width"], grid["height"]
    for start, end in zip(points, points[1:]):
        length = math.hypot(end[0]-start[0], end[1]-start[1])
        count = max(1, int(math.ceil(length / (r / 2))))
        if count > 10000:
            return False
        for step in range(count + 1):
            f = step / count
            x, y = start[0] + f*(end[0]-start[0])-ox, start[1]+f*(end[1]-start[1])-oy
            column, row = int(math.floor((c*x+s*y)/r)), int(math.floor((-s*x+c*y)/r))
            if not (0 <= column < w and 0 <= row < h and cells[row*w + column] <= 35):
                return False
    return True


def measurement(origin, pose, x, y):
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    measured = [c*dx+s*dy, -s*dx+c*dy]
    return {"reference_xy_m": [x, y], "map_xy_in_reference_m": measured,
            "error_m": math.hypot(measured[0]-x, measured[1]-y)}


def lookup_planar(listener, parent, child, stamp):
    position, q = listener.lookupTransform(parent, child, stamp)
    yaw = math.atan2(2*(q[3]*q[2] + q[0]*q[1]), 1 - 2*(q[1]*q[1] + q[2]*q[2]))
    return position[0], position[1], yaw


def stationary(before, after):
    return (after is not None and math.hypot(after[0]-before[0], after[1]-before[1]) <= 0.025 and
            abs(wrap(after[2]-before[2])) <= math.radians(3))


class DashboardServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--recorded", default=os.path.join(HERE, "f2_recorded_map.json"))
    args = parser.parse_args()
    import rospy
    import rosgraph
    import tf
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan

    rospy.init_node("smartcity_f2_viewer", anonymous=True)
    listener = tf.TransformListener()
    master = rosgraph.Master(rospy.get_name())
    state = {"map": None, "f3_map": None, "revision": 0, "origin": None, "marks": [], "run": None, "source": None,
             "scan": None, "saved": None, "alignment": None}
    log_dir = os.path.join(ROOT, "logs")
    if not os.path.isdir(log_dir):
        os.makedirs(log_dir)
    saved_path = os.path.join(log_dir, "f2_saved_map.json")
    registered_path = os.path.join(log_dir, "f2_registration.json")
    lane_path = os.path.join(log_dir, "f2_lane_layer.json")
    live_route_path = os.path.join(log_dir, "f2_route.json")
    token = binascii.hexlify(os.urandom(24)).decode("ascii")
    f3_template = os.path.join(HERE, "f3_scenario.html")
    f3_page = None
    if os.path.isfile(f3_template):
        with io.open(f3_template, encoding="utf-8") as stream:
            f3_page = stream.read().replace("__F3_RECORDING__", '{"live":true}').encode("utf-8")
    with io.open(os.path.join(HERE, "f2_map.html"), encoding="utf-8") as stream:
        f3_link = u'<p class="f3-link"><a href="/f3">Xem xe trực tiếp trong F3</a></p>' if f3_page else ""
        page = stream.read().replace("__F2_TOKEN__", token).replace("__F3_LINK__", f3_link).encode("utf-8")

    def session():
        return rospy.get_param("/run_id", ""), master.lookupNode("/slam_gmapping")

    def current_map_id():
        try:
            return live_map_id(*session())
        except (rosgraph.MasterError, socket.error):
            return None

    def update_map(msg):
        if msg.header.frame_id.lstrip("/") == "map":
            received = wall_time()
            state["revision"] += 1
            current = grid_from_message(msg, state["revision"])
            state["map"] = current
            if f3_page:
                map_id = current_map_id()
                state["f3_map"] = ((map_id, current[0], msg.header.stamp.to_sec(), received)
                                   if map_id and current else None)

    subscriber = rospy.Subscriber("/map", OccupancyGrid, update_map, queue_size=1)

    def update_scan(message):
        state["scan"] = message

    laser_subscriber = rospy.Subscriber("/scan", LaserScan, update_scan, queue_size=1)

    def pose():
        try:
            return live_pose(listener, rospy)
        except tf.Exception:
            return None

    def align(seed, live_position, run, source):
        scan = state["scan"]
        if scan is None or not 0 <= (rospy.Time.now() - scan.header.stamp).to_sec() <= 0.40:
            raise ValueError("Chưa có LiDAR mới để định vị lại.")
        grid, _ = load_saved_map(saved_path)
        live = lookup_planar(listener, "map", "base_footprint", scan.header.stamp)
        if not stationary(live, live_position):
            raise ValueError("Để xe đứng yên khi định vị lại.")
        mount = lookup_planar(listener, "base_footprint", scan.header.frame_id.lstrip("/"), scan.header.stamp)
        endpoints = scan_returns(scan.angle_min, scan.angle_increment, scan.ranges,
                                 scan.range_min, scan.range_max, mount)
        matched, score = ScanMatcher(grid).match(endpoints, seed)
        if not stationary(live, pose()) or session() != (run, source):
            raise ValueError("Xe đã dịch chuyển hoặc phiên SLAM đổi. Chọn lại mốc.")
        data = registration(grid, run, source, live, matched, score)
        atomic_json(registered_path, data)
        state["saved"] = grid
        state["alignment"] = data
        return score

    def saved_pose(live):
        grid, alignment = state["saved"], state["alignment"]
        if grid is None or alignment is None or live is None:
            return None
        try:
            if session() != (alignment["run_id"], alignment["map_source"]):
                return None
        except (rosgraph.MasterError, socket.error):
            return None
        result = compose(alignment["saved_from_live"], live)
        return result if grid.free(*result[:2]) else None

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def respond(self, data, status=200, content_type="application/json"):
            if content_type == "application/json":
                data = json.dumps(data, allow_nan=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == "/":
                self.respond(page, content_type="text/html; charset=utf-8")
            elif url.path == "/f3" and f3_page:
                self.respond(f3_page, content_type="text/html; charset=utf-8")
            elif url.path == "/f3/live" and f3_page:
                query = parse_qs(url.query)
                map_id = current_map_id()
                self.respond(f3_live_state(state["f3_map"], map_id, query.get("rev", [""])[0],
                                           query.get("map_id", [""])[0], rospy.Time.now().to_sec(),
                                           wall_time(), pose))
            elif url.path == "/state":
                current = state["map"]
                rev = parse_qs(url.query).get("rev", [""])[0]
                grid = current[0] if current and str(current[0]["rev"]) != rev else None
                live = pose()
                self.respond({"pose": live, "grid": grid, "has_map": bool(current),
                              "saved_pose": saved_pose(live), "has_saved_map": os.path.isfile(saved_path),
                              "origin_set": state["origin"] is not None, "marks": state["marks"]})
            elif url.path == "/saved":
                try:
                    grid, points = load_saved_map(saved_path)
                    state["saved"] = grid
                    state["alignment"] = None
                    if os.path.isfile(registered_path):
                        try:
                            run, source = session()
                            transform = load_registration(registered_path, grid, run, source)
                            state["alignment"] = {"run_id": run, "map_source": source, "saved_from_live": transform}
                        except (ValueError, IOError, KeyError, rosgraph.MasterError, socket.error):
                            pass
                    lane_cells = []
                    if os.path.isfile(lane_path):
                        layer = read_json(lane_path)
                        if layer.get("schema_version") == 1 and layer.get("frame") == "map" and layer.get("map_id") == grid.map_id:
                            lane_cells = [entry[0] for entry in layer["cells"]
                                          if isinstance(entry, list) and len(entry) == 2 and
                                          isinstance(entry[0], int) and 0 <= entry[0] < grid.width*grid.height]
                    self.respond({"grid": grid.document, "points": points, "lane_cells": lane_cells})
                except (ValueError, TypeError, IOError, KeyError) as exc:
                    self.respond({"error": str(exc)}, status=404)
            elif url.path == "/health":
                self.respond({"service": "smartcity-f2"})
            elif url.path == "/recorded" and os.path.isfile(args.recorded):
                with io.open(args.recorded, "rb") as stream:
                    self.respond(stream.read(), content_type="application/octet-stream")
            else:
                self.respond({"error": "Không tìm thấy dữ liệu."}, status=404)

        def do_POST(self):
            if self.headers.get("X-F2-Token") != token:
                self.respond({"error": "Phiên trình duyệt chưa được xác thực."}, status=403)
                return
            try:
                size = int(self.headers.get("Content-Length", 0))
                if not 0 < size <= 16000:
                    raise ValueError("Dung lượng yêu cầu không hợp lệ.")
                data = json.loads(self.rfile.read(size).decode("utf-8"))
                position = pose()
                if position is None or not state["map"]:
                    raise ValueError("Chưa có bản đồ và vị trí TF mới.")
                run, source = session()
                if not run:
                    raise ValueError("Chưa xác định được phiên ROS.")
                if self.path == "/route":
                    points = route_points(data)
                    if math.hypot(points[0][0]-position[0], points[0][1]-position[1]) > 0.20:
                        raise ValueError("Điểm đầu cần nằm trong 0,20 m quanh vị trí xe.")
                    if not route_is_free(points, *state["map"]):
                        raise ValueError("Tuyến đi qua ô vật cản hoặc ô chưa xác định.")
                    atomic_json(live_route_path,
                                {"frame": "map", "run_id": run, "map_source": source, "points": points})
                elif self.path == "/save-map":
                    points = load_route(live_route_path, run, source)
                    current = state["map"]
                    if not route_is_free(points, *current):
                        raise ValueError("Lưu bản đồ nền khi tuyến còn trống.")
                    atomic_json(saved_path, make_saved_map(current[0], points))
                    state.update(saved=None, alignment=None)
                elif self.path == "/relocalize":
                    x, y, yaw = data.get("x"), data.get("y"), data.get("yaw_deg")
                    if not all(_is_number(value) for value in (x, y, yaw)):
                        raise ValueError("Chọn vị trí và hướng xe trên bản đồ lưu.")
                    score = align((x, y, math.radians(yaw)), position, run, source)
                    self.respond({"ok": True, "match": score})
                    return
                elif self.path == "/reference":
                    if data.get("origin"):
                        state.update(origin=position, marks=[], run=run, source=source)
                    else:
                        if state["origin"] is None or state["run"] != run or state["source"] != source:
                            raise ValueError("Đặt lại mốc gốc cho phiên SLAM hiện tại.")
                        x, y = data.get("x"), data.get("y")
                        if not _is_number(x) or not _is_number(y):
                            raise ValueError("Nhập tọa độ đã đo theo mét.")
                        state["marks"].append(measurement(state["origin"], position, x, y))
                        path = os.path.join(log_dir, "f2_reference_{}.json".format(run))
                        atomic_json(path, {"origin": state["origin"], "map_source": source, "marks": state["marks"]})
                else:
                    raise ValueError("Thao tác không hợp lệ.")
            except (ValueError, TypeError, AttributeError, KeyError, RuntimeError, OSError, IOError,
                    socket.error, rosgraph.MasterError, tf.Exception) as exc:
                self.respond({"error": str(exc)}, status=400)
                return
            self.respond({"ok": True})

    with_server = DashboardServer(("127.0.0.1", args.port), Handler)
    with_server.timeout = 0.5
    print("F2 dashboard: http://127.0.0.1:{}".format(args.port))
    try:
        while not rospy.is_shutdown():
            with_server.handle_request()
    finally:
        subscriber.unregister()
        laser_subscriber.unregister()
        with_server.server_close()


if __name__ == "__main__":
    main()
