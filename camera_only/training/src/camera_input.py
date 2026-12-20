"""Frame sources for the camera perception and recording tools."""

from __future__ import division

import os
import select
import struct
import subprocess
import sys
import threading
import time
from contextlib import contextmanager

import cv2
import numpy as np


_IMAGE_EXTENSIONS = {".bmp", ".jpeg", ".jpg", ".png", ".tif", ".tiff", ".webp"}
_ROS_HEADER = struct.Struct("!4sHHQI")
_ROS_MAGIC = b"JCAM"
_ROS_TIMEOUT = 15.0
_MAX_ROS_FRAME_BYTES = 32 * 1024 * 1024


def _metadata(source, index):
    return {
        "source": source,
        "frame_id": index,
        "timestamp_ns": int(time.time() * 1000000000),
        "received_monotonic_ns": int(time.monotonic() * 1000000000),
    }


def _fit_size(width, height, max_width, max_height):
    scale = min(1.0, (max_width or width) / width, (max_height or height) / height)
    return max(1, round(width * scale)), max(1, round(height * scale))


def _fit_frame(frame, width, height):
    original_height, original_width = frame.shape[:2]
    size = _fit_size(original_width, original_height, width, height)
    if size == (original_width, original_height):
        return frame
    return cv2.resize(frame, size, interpolation=cv2.INTER_AREA)


def _image_frames(paths, source, width, height):
    for index, path in enumerate(paths):
        # imdecode supports Unicode paths on Windows across OpenCV versions.
        payload = path.read_bytes()
        frame = None
        if payload:
            frame = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError("Cannot decode image: {}".format(path))
        metadata = _metadata(source, index)
        metadata["path"] = str(path)
        yield _fit_frame(frame, width, height), metadata


def _csi_pipeline(capture_width, capture_height, width, height):
    output_width, output_height = _fit_size(capture_width, capture_height, width, height)
    # OpenCV 4.1's GStreamer backend on the Nano misreads padded BGR rows.
    # Round to four pixels so that the stride is also valid for packed BGR.
    max_aligned_width = min(width, capture_width) // 4 * 4
    output_width = max(4, min(max_aligned_width, (output_width + 2) // 4 * 4))
    output_height = max(2, output_height - output_height % 2)
    return (
        "nvarguscamerasrc sensor-id=0 ! "
        "video/x-raw(memory:NVMM),width={cw},height={ch},format=NV12,framerate=30/1 ! "
        "nvvidconv ! video/x-raw,width={w},height={h},format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false"
    ).format(cw=capture_width, ch=capture_height, w=output_width, h=output_height)


def _read_first(capture):
    if capture.isOpened():
        ok, frame = capture.read()
        if ok and frame is not None:
            return frame
    return None


@contextmanager
def _open_csi(width, height):
    for capture_width, capture_height in ((1640, 1232), (1280, 720)):
        pipeline = _csi_pipeline(capture_width, capture_height, width, height)
        capture = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        try:
            first = _read_first(capture)
            if first is not None:
                yield capture, first
                return
        finally:
            capture.release()
    raise RuntimeError("Cannot read CSI camera via nvarguscamerasrc (sensor 0).")


def _capture_frames(capture, first, source, width, height, live=False):
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not np.isfinite(fps) or fps <= 0:
        fps = None
    index = 0
    frame = first
    last_position_ns = -1
    while True:
        metadata = _metadata(source, index)
        if fps is not None:
            metadata["source_fps"] = fps
        if not live:
            position_ms = capture.get(cv2.CAP_PROP_POS_MSEC)
            position_ns = round(position_ms * 1000000) if np.isfinite(position_ms) else -1
            if position_ns <= last_position_ns and fps is not None:
                position_ns = last_position_ns + round(1000000000 / fps) if index else 0
            if position_ns > last_position_ns:
                metadata["source_timestamp_ns"] = position_ns
                last_position_ns = position_ns
        yield _fit_frame(frame, width, height), metadata
        index += 1
        ok, frame = capture.read()
        if not ok or frame is None:
            if live:
                raise RuntimeError("CSI camera stopped delivering frames.")
            return


def _read_pipe(pipe, size):
    deadline = time.monotonic() + _ROS_TIMEOUT
    data = bytearray(size)
    view = memoryview(data)
    offset = 0
    while offset < size:
        remaining = max(0.0, deadline - time.monotonic())
        if not select.select([pipe], [], [], remaining)[0]:
            raise RuntimeError("No ROS camera frame received in {:.0f} seconds.".format(_ROS_TIMEOUT))
        count = pipe.readinto(view[offset:])
        if not count:
            raise RuntimeError("ROS camera bridge closed its frame stream.")
        offset += count
    return data


def _ros_frames(pipe, topic, width, height):
    index = 0
    while True:
        magic, raw_width, raw_height, stamp_ns, sequence = _ROS_HEADER.unpack(
            _read_pipe(pipe, _ROS_HEADER.size)
        )
        size = raw_width * raw_height * 3
        if magic != _ROS_MAGIC or not 0 < size <= _MAX_ROS_FRAME_BYTES:
            raise RuntimeError("Invalid frame header from ROS camera bridge.")
        payload = _read_pipe(pipe, size)
        frame = np.frombuffer(payload, dtype=np.uint8).reshape(raw_height, raw_width, 3)
        metadata = _metadata("ros:" + topic, index)
        metadata["source_sequence"] = sequence
        if stamp_ns:
            metadata["timestamp_ns"] = stamp_ns
            metadata["source_timestamp_ns"] = stamp_ns
        yield _fit_frame(frame, width, height), metadata
        index += 1


@contextmanager
def _open_ros(topic, width, height):
    if not topic.startswith("/") or topic == "/":
        raise ValueError("Use an absolute ROS image topic, for example ros:/csi_cam_0/image_raw.")
    if os.name == "nt":
        raise RuntimeError("Open the ROS camera source on the Linux ROS1 host.")
    command = [os.environ.get("ROS_CAMERA_PYTHON", "python2"), "-u", __file__, "--ros-bridge", topic]
    try:
        process = subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0)
    except FileNotFoundError:
        raise RuntimeError("ROS camera input needs Python 2 with rospy and cv_bridge from ROS Melodic.")
    try:
        yield _ros_frames(process.stdout, topic, width, height)
    finally:
        process.stdout.close()
        try:
            process.terminate()
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


@contextmanager
def open_source(name, width=None, height=None):
    """Yield an iterator of (BGR frame, metadata), then close the source."""
    from pathlib import Path

    source = str(name)
    if (width is not None and width <= 0) or (height is not None and height <= 0):
        raise ValueError("Frame dimensions must be positive.")

    if source.startswith("ros:"):
        with _open_ros(source[4:], width, height) as frames:
            yield frames
        return

    if source == "csi":
        max_width, max_height = width or 640, height or 480
        with _open_csi(max_width, max_height) as (capture, first):
            yield _capture_frames(capture, first, source, max_width, max_height, live=True)
        return

    path = Path(source)
    if not path.exists():
        raise FileNotFoundError("Camera input does not exist: {}".format(path))
    if path.is_dir():
        images = sorted(p for p in path.iterdir() if p.is_file() and p.suffix.lower() in _IMAGE_EXTENSIONS)
        if not images:
            raise ValueError("No supported images found in: {}".format(path))
        yield _image_frames(images, source, width, height)
        return
    if path.suffix.lower() in _IMAGE_EXTENSIONS:
        yield _image_frames([path], source, width, height)
        return

    capture = cv2.VideoCapture(str(path))
    try:
        orientation_property = getattr(cv2, "CAP_PROP_ORIENTATION_AUTO", None)
        if orientation_property is not None and capture.isOpened():
            capture.set(orientation_property, 1)
        first = _read_first(capture)
        if first is None:
            raise RuntimeError("Cannot read video: {}".format(path))
        yield _capture_frames(capture, first, source, width, height)
    finally:
        capture.release()


def _run_ros_bridge(topic):
    # Keep native and ROS logging out of the binary stream as well.
    stream = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    import rospy
    from cv_bridge import CvBridge, CvBridgeError
    from sensor_msgs.msg import Image

    latest = [None]
    lock = threading.Lock()
    available = threading.Event()
    bridge = CvBridge()

    def accept(message):
        with lock:
            latest[0] = message
            available.set()

    rospy.init_node("jetracer_camera_bridge", anonymous=True)
    subscriber = rospy.Subscriber(topic, Image, accept, queue_size=1, buff_size=16 * 1024 * 1024)
    try:
        while not rospy.is_shutdown():
            if not available.wait(0.2):
                continue
            with lock:
                message = latest[0]
                available.clear()
            try:
                frame = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            except CvBridgeError as error:
                rospy.logwarn_throttle(2, "Cannot convert camera image: %s", error)
                continue
            height, width = frame.shape[:2]
            if not 0 < frame.nbytes <= _MAX_ROS_FRAME_BYTES:
                raise RuntimeError("ROS camera frame is outside the supported size.")
            stream.write(_ROS_HEADER.pack(
                _ROS_MAGIC, width, height, message.header.stamp.to_nsec(), message.header.seq
            ))
            stream.write(frame.tobytes())
            stream.flush()
    finally:
        subscriber.unregister()
        stream.close()


if __name__ == "__main__" and len(sys.argv) == 3 and sys.argv[1] == "--ros-bridge":
    _run_ros_bridge(sys.argv[2])
