"""Run camera perception or collect frames without sending motion commands."""

import argparse
from collections import deque
from contextlib import ExitStack
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from .camera_input import open_source
from .camera_drive import GroundPlanner
from .camera_lane import LaneDetector, LaneMaskModel
from .camera_record import SessionRecorder
from .camera_signs import RoadDirection, SignDetector


def _render(frame, result):
    image = frame.copy()
    height, width = image.shape[:2]
    polygons = [
        np.rint(np.asarray(outline) * (width - 1, height - 1)).astype(np.int32)
        for outline in result.get("lane_mask_outline", [])
    ]
    if polygons:
        shaded = image.copy()
        for polygon in polygons:
            cv2.fillPoly(shaded, [polygon], (60, 200, 60))
        image = cv2.addWeighted(image, 0.72, shaded, 0.28, 0.0)
        cv2.polylines(image, polygons, True, (70, 210, 90), 2)
    lane = result["lane"] or {}
    for key, color in (("left", (255, 220, 50)), ("right", (65, 230, 255))):
        boundary = lane.get(key)
        if boundary:
            points = np.rint(np.asarray(boundary["points"]) * (width - 1, height - 1)).astype(np.int32)
            cv2.polylines(image, [points], False, color, 2)

    for sign in result["signs"] or []:
        x1, y1, x2, y2 = [int(value) for value in sign["bbox"]]
        cv2.rectangle(image, (x1, y1), (x2, y2), (50, 220, 70), 2)
        text = "{} {:.2f}".format(sign["class"], sign["score"])
        cv2.putText(image, text, (x1, max(12, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (50, 220, 70), 1, cv2.LINE_AA)

    status = "{} {}  road {}  ahead {}".format(
        lane.get("geometry", "geometry"), lane.get("status", "disabled"),
        result["road_direction"], result["direction_ahead"])
    cv2.putText(image, status, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (25, 25, 25), 3)
    cv2.putText(image, status, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return image


def _elapsed_ms(start):
    return round((time.perf_counter() - start) * 1000, 3)


def _append_frame(recorder, frame, row, quality):
    success, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not success:
        raise RuntimeError("Could not encode frame {}".format(row["frame_id"]))
    return recorder.append(jpeg.tobytes(), row)


def _run(args):
    lane_config = None
    if args.lane_config:
        with args.lane_config.open(encoding="utf-8") as profile:
            lane_config = json.load(profile)
    planner = None
    rules_by_frame = {}
    if args.drive_config:
        with args.drive_config.open(encoding="utf-8") as config:
            planner = GroundPlanner(json.load(config))
        if args.rules_input:
            with args.rules_input.open(encoding="utf-8") as trace:
                for line in trace:
                    rules = json.loads(line)
                    frame_id = rules["frame_id"]
                    if type(frame_id) is not int or frame_id < 0 or frame_id in rules_by_frame:
                        raise ValueError("Rules trace requires unique nonnegative integer frame IDs")
                    rules_by_frame[frame_id] = rules

    lane = None if args.collect_only else LaneDetector(lane_config)
    providers = [args.provider]
    if args.provider != "CPUExecutionProvider":
        providers.append("CPUExecutionProvider")
    lane_model = LaneMaskModel(args.lane_model, providers) if args.lane_model else None
    signs = SignDetector(args.sign_model, args.confidence, providers) if args.sign_model else None
    direction = RoadDirection(scope=args.direction_scope)
    live = args.source == "csi" or args.source.startswith("ros:")
    sign_hz = args.sign_hz if args.sign_hz is not None else (5 if live else 0)
    record_fps = args.record_fps if args.record_fps is not None else (10 if live else 0)
    last_sign_at = last_record_at = float("-inf")
    timings = deque(maxlen=2048)
    sign_timings = deque(maxlen=2048)
    processed = saved = sign_frames = 0
    start = time.monotonic()

    with ExitStack() as stack:
        if args.preview:
            stack.callback(cv2.destroyAllWindows)
        log = stack.enter_context(args.log.open("x", encoding="utf-8")) if args.log else None
        recorder = (stack.enter_context(SessionRecorder(args.spool, args.endpoint, args.session_id))
                    if args.spool else None)
        if recorder:
            print("Camera session: {}".format(recorder.session_id), file=sys.stderr)
        frames = stack.enter_context(open_source(args.source, args.width, args.height))
        try:
            for frame, metadata in frames:
                step_start = time.perf_counter()
                row = dict(metadata)
                # Video media time makes sign evidence reproducible when replayed at a different speed.
                frame_ns = metadata.get("source_timestamp_ns")
                if frame_ns is None:
                    frame_ns = metadata["received_monotonic_ns"]
                at = frame_ns / 1e9
                row["capture_ns"] = metadata["timestamp_ns"]
                row["frame_size"] = [frame.shape[1], frame.shape[0]]
                if args.camera_pose_id:
                    row["camera_pose_id"] = args.camera_pose_id
                if args.environment_id:
                    row["environment_id"] = args.environment_id
                row["lane"] = None
                if lane_model:
                    mask = lane_model.mask(frame)
                    row["lane"] = lane.detect_mask(mask)
                    height, width = mask.shape
                    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    outlines = []
                    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:3]:
                        if cv2.contourArea(contour) < 0.005 * mask.size:
                            continue
                        outline = cv2.approxPolyDP(contour, 0.003 * max(width, height), True)
                        outlines.append((outline[:, 0] / (width - 1, height - 1)).tolist())
                    row["lane_mask_outline"] = outlines
                elif lane:
                    row["lane"] = lane.detect(frame)
                row["signs"] = None
                sign_due = not sign_hz or at < last_sign_at or at - last_sign_at >= 1.0 / sign_hz
                if signs and sign_due:
                    sign_start = time.perf_counter()
                    row["signs"] = signs.detect(frame)
                    sign_timings.append(_elapsed_ms(sign_start))
                    direction.observe(row["signs"], at)
                    last_sign_at = at
                    sign_frames += 1
                row.update(direction.status(at))
                if planner:
                    row["drive_shadow"] = planner.plan(row["lane"], rules_by_frame.get(row["frame_id"]))
                row["processing_ms"] = _elapsed_ms(step_start)
                row["receive_to_result_ms"] = round(max(
                    0, (time.monotonic() - metadata["received_monotonic_ns"] / 1e9) * 1000), 3)
                timings.append(row["processing_ms"])
                record_due = (not record_fps or at < last_record_at
                              or at - last_record_at >= 1.0 / record_fps)
                if recorder and record_due:
                    row["record_id"] = _append_frame(recorder, frame, row, args.jpeg_quality)
                    last_record_at = at
                    saved += 1
                if log:
                    log.write(json.dumps(row, allow_nan=False) + "\n")
                    log.flush()
                processed += 1
                if args.preview:
                    cv2.imshow("JetRacer camera", _render(frame, row))
                    if (cv2.waitKey(1 if live else 30) & 0xFF) in (27, ord("q")):
                        break
                if args.limit and processed == args.limit:
                    break
        except KeyboardInterrupt:
            pass

    elapsed = max(time.monotonic() - start, 0.001)
    print(json.dumps({
        "frames": processed,
        "recorded": saved,
        "sign_frames": sign_frames,
        "fps_including_io": round(processed / elapsed, 2),
        "processing_p50_ms": round(float(np.percentile(timings, 50)), 2) if timings else None,
        "processing_p95_ms": round(float(np.percentile(timings, 95)), 2) if timings else None,
        "sign_p95_ms": round(float(np.percentile(sign_timings, 95)), 2) if sign_timings else None,
    }, allow_nan=False))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, help="csi, ros:/topic, image, folder or video")
    parser.add_argument("--width", type=int, help="maximum output width")
    parser.add_argument("--height", type=int, help="maximum output height")
    parser.add_argument("--lane-config", type=Path, help="JSON profile for road surface or lane markings")
    parser.add_argument("--lane-model", type=Path, help="ONNX model of the ego-lane mask")
    parser.add_argument("--sign-model", type=Path, help="trained YOLOv8 detect ONNX")
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--provider", default="CPUExecutionProvider", choices=(
        "CPUExecutionProvider", "CUDAExecutionProvider", "TensorrtExecutionProvider"))
    parser.add_argument("--sign-hz", type=float, help="sign inference limit, 0 for every frame")
    parser.add_argument("--direction-scope", choices=("ahead", "current"), default="ahead")
    parser.add_argument("--drive-config", type=Path, help="metric vehicle and camera calibration for shadow planning")
    parser.add_argument("--rules-input", type=Path, help="per-frame JSONL traffic rules assigned to the ego lane")
    parser.add_argument("--preview", action="store_true", help="show an OpenCV window")
    parser.add_argument("--log", type=Path, help="write observations to a new JSONL file")
    parser.add_argument("--limit", type=int, help="maximum number of frames")
    parser.add_argument("--collect-only", action="store_true", help="capture raw frames without inference")
    parser.add_argument("--spool", type=Path, help="record to durable Jetson spool database")
    parser.add_argument("--endpoint", help="PC recorder endpoint via SSH tunnel")
    parser.add_argument("--session-id", help="recording session name")
    parser.add_argument("--camera-pose-id", help="tag for the physical camera position and angle")
    parser.add_argument("--environment-id", help="tag for the room, surface and lighting setup")
    parser.add_argument("--record-fps", type=float, help="recording limit, 0 for every frame")
    parser.add_argument("--jpeg-quality", type=int, default=92)
    args = parser.parse_args(argv)

    if args.collect_only and (args.sign_model or args.lane_config or args.lane_model or args.drive_config):
        parser.error("--collect-only disables lane, sign and drive observations")
    if args.rules_input and (not args.drive_config or args.source == "csi" or args.source.startswith("ros:")):
        parser.error("--rules-input requires --drive-config and a replay source")
    if not args.spool and (args.session_id or args.endpoint or args.record_fps is not None):
        parser.error("--session-id, --record-fps and --endpoint require --spool")
    if any(value is not None and value <= 0 for value in (args.limit, args.width, args.height)):
        parser.error("--limit, --width and --height must be positive")
    if any(value is not None and (not math.isfinite(value) or value < 0)
           for value in (args.sign_hz, args.record_fps)):
        parser.error("rates must be finite and nonnegative")
    if not 0 < args.confidence <= 1 or not 1 <= args.jpeg_quality <= 100:
        parser.error("confidence must be in (0, 1] and JPEG quality in [1, 100]")

    try:
        _run(args)
    except (OSError, RuntimeError, ValueError, ImportError, KeyError) as exc:
        parser.exit(1, "Camera error: {}\n".format(exc))


if __name__ == "__main__":
    main()
