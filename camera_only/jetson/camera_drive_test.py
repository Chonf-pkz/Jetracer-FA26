"""Run the camera-only lane trial locally on a JetRacer."""

import argparse
from contextlib import contextmanager, ExitStack
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys
import time

os.environ.setdefault("OPENBLAS_CORETYPE", "ARMV8")

from build_camera_v4 import MODELS, NAMES, ROOT, engine_ready


@contextmanager
def motor_process(log_path):
    bridge = MODELS / "camera_motor.py"
    setup = ('source /opt/ros/melodic/setup.bash && '
             'source "$HOME/catkin_ws/devel/setup.bash" && '
             'export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && unset ROS_IP && '
             'exec /usr/bin/python "$1" --owner-pid "$2"')
    with log_path.open("wb") as log:
        process = subprocess.Popen(
            ["bash", "-c", setup, "camera-lane-test", str(bridge), str(os.getpid())],
            stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
            bufsize=0, start_new_session=True)
    try:
        deadline = time.monotonic() + 17.
        while b"CAMERA MOTOR READY\n" not in log_path.read_bytes():
            if process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("Motor chưa sẵn sàng. Xem {}".format(log_path))
            time.sleep(.08)
        os.set_blocking(process.stdin.fileno(), False)
        yield process
    finally:
        process.stdin.close()
        try:
            process.wait(timeout=4.)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def ros_command(decision, age):
    # Ground arcs are positive right. ROS on the recorded car is positive left.
    if not (0 <= age <= .55 and decision.speed > 0):
        return b"0 0\n"
    return "{:.3f} {:.4f}\n".format(decision.speed, -decision.steering).encode("ascii")


class SnapshotWriter:
    """Queue a bounded number of lossless captures off the control loop."""
    def __init__(self, folder):
        self.folder = folder
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pending = []

    def submit(self, name, frame, raw, refined, support):
        for job in self.pending[:]:
            if job.done():
                job.result()
                self.pending.remove(job)
        if len(self.pending) >= 2:
            return False
        self.pending.append(self.pool.submit(self._save, name, frame.copy(), raw.copy(),
                                             refined.copy(), support.copy()))
        return True

    def _save(self, name, frame, raw, refined, support):
        import cv2
        opts = [cv2.IMWRITE_PNG_COMPRESSION, 1]
        # B = model, G = refinement, R = actual paint before BEV.
        paint = cv2.resize(support, frame.shape[1::-1], interpolation=cv2.INTER_NEAREST)
        masks = cv2.merge((raw.astype('uint8'), refined.astype('uint8'), paint))
        for suffix, pixels in ((".png",frame),("_mask.png",masks*255)):
            if not cv2.imwrite(str(self.folder / (name+suffix)),pixels,opts):
                raise IOError("Could not save " + name + suffix)

    def close(self):
        self.pool.shutdown(wait=True)
        for job in self.pending:
            job.result()


def may_snapshot(stopped, was_moving, elapsed, since_last, count):
    # Catch short drive -> stop transitions as well as sustained stops.
    if not stopped:
        return False
    # Continue sampling late stops even after the initial burst budget.
    if count >= 30:
        return since_last >= 10.
    return (was_moving and since_last >= .5) or (elapsed >= .7 and since_last >= 5.)


def snapshot_event(rule, stopped, was_moving, elapsed, since_last, count, saved, mismatch=False, short_turn=False):
    # Reserve an independent first example for each confirmed direction and event.
    # A long stop at the first turn must not use up the right-turn evidence.
    if rule is not None and rule[1] is not None:
        key = (rule[0], int(rule[1]))
        for event, active in (("blocked", stopped), ("different", mismatch),
                              ("short_turn", short_turn and not stopped), ("sign", True)):
            if active and (key, event) not in saved and (event != "sign" or not stopped):
                return (key, event)
    if may_snapshot(stopped, was_moving, elapsed, since_last, count):
        return ("periodic", "stop")
    return None


def run(args):
    if args.drive and (args.shadow_b or args.trace_arcs or args.compare_original or args.compare_clean or args.compare_last or args.compare_mask):
        raise ValueError("Shadow comparison and full arc traces require motors off.")
    if not all(engine_ready(name) for name in NAMES):
        raise RuntimeError("Cần hai engine TensorRT đã kiểm tra. Chạy python3 build_camera_v4.py.")
    sys.path.insert(0, str(MODELS))
    import cv2
    from camera_preview_runtime_v2.backend import open_preview_models
    from camera_preview_runtime_v2.camera_input import open_source
    from lane_control import LaneController
    from preview_vision import add_no_entry_candidates, refine_orange_edge, review_arrow_boxes

    config = json.loads(args.calibration.read_text(encoding="utf-8-sig"))
    variant = "clean" if args.clean or args.compare_original or args.compare_clean or args.compare_last or args.compare_mask else "A"
    controller = LaneController(config, speed=args.speed, variant=variant, trace=args.trace_arcs)
    other = None
    for enabled, name in ((args.compare_mask, "clean_r3"), (args.compare_last, "clean_r2"),
                          (args.compare_clean, "clean_prev"), (args.compare_original, "A"),
                          (args.shadow_b, "B")):
        if enabled:
            other = name
            break
    shadow = (LaneController(config, speed=args.speed, variant=other, trace=args.trace_arcs)
              if other else None)
    print("Controller {} | comparison {} | motor {}".format(variant, other, args.drive), flush=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    record_dir = ROOT / "records" / ("camera_only_" + stamp)
    record_dir.mkdir(parents=True)
    print("Ghi log {}".format(record_dir), flush=True)
    (record_dir / "camera_ground.json").write_text(json.dumps(config, indent=2), encoding="utf8")
    last_sign = -1.
    last_print = -1.
    prior_status = None
    stop_key = None
    stop_since = -1.
    last_snapshot = -1.
    snapshots = 0
    saved = set()
    was_moving = False
    turn_until = -1.
    next_sample = -1.
    turn_samples = 0

    with ExitStack() as stack:
        output = stack.enter_context((record_dir / "decisions.jsonl").open("w", encoding="utf8", buffering=1))
        models = stack.enter_context(open_preview_models(MODELS, .24))
        lane_mask, detect_signs, backend = models
        if backend != "TensorRT":
            raise RuntimeError("Cần backend TensorRT.")
        frames = stack.enter_context(open_source("csi", 640, 480))
        frame0, _ = next(frames)
        if args.drive and frame0.shape[1::-1] != controller.view.calibration_frame:
            raise RuntimeError("Khung CSI không khớp độ phân giải khi căn camera.")
        if shadow is not None:
            if frame0.shape[1::-1] != controller.view.calibration_frame:
                raise RuntimeError("Kích thước ảnh khác kích thước căn camera.")
            if not cv2.imwrite(str(record_dir / "grid.png"), frame0):
                raise IOError("Could not save calibration image")
        lane_mask(frame0)
        detect_signs(frame0)
        writer = SnapshotWriter(record_dir)
        stack.callback(writer.close)
        # Unwind the motor before waiting for pending disk writes.
        motor = stack.enter_context(motor_process(record_dir / "motor.log")) if args.drive else None
        for frame, meta in frames:
            start = time.monotonic()
            capture = meta["received_monotonic_ns"] / 1e9
            if (args.drive or shadow is not None or args.clean) and frame.shape[1::-1] != controller.view.calibration_frame:
                raise RuntimeError("Khung CSI đổi kích thước trong khi chạy.")
            raw = lane_mask(frame)
            after_lane = time.monotonic()
            refined = refine_orange_edge(frame, raw)
            after_refine = time.monotonic()
            signs = None
            if start-last_sign >= .32:
                signs = add_no_entry_candidates(frame, review_arrow_boxes(frame, detect_signs(frame)))
                last_sign = start
            after_sign = time.monotonic()
            decision = controller.step(frame, raw, refined, signs, start)
            after_a = time.monotonic()
            trial = shadow.step(frame, raw, refined, signs, start) if shadow is not None else None
            now = time.monotonic()
            age = now-capture
            packet = ros_command(decision, age)
            if motor is not None:
                if motor.poll() is not None:
                    raise RuntimeError("Motor đã dừng. Xem {}".format(record_dir / "motor.log"))
                if os.write(motor.stdin.fileno(), packet) != len(packet):
                    raise RuntimeError("Gửi lệnh motor thất bại.")
            record = dict(frame=meta["frame_id"], age_s=round(age, 3), rule=controller.junction.rule,
                          camera_only=True, armed=args.drive, perception=controller.diagnostics,
                          **decision._asdict())
            record.update(variant=variant, filter_revision=3 if variant == "clean" else 2,
                          planner_revision=4 if variant == "clean" else None,
                          received_monotonic_ns=meta["received_monotonic_ns"], signs=signs,
                          stale=not 0. <= age <= .55, t_s=round(start, 6),
                          stage_ms=dict(lane=round((after_lane-start)*1000, 2),
                                        refine=round((after_refine-after_lane)*1000, 2),
                                        signs=round((after_sign-after_refine)*1000, 2),
                                        primary=round((after_a-after_sign)*1000, 2),
                                        comparison=round((now-after_a)*1000, 2) if shadow else None),
                          motor_packet=list(map(float, packet.split())) if motor is not None else None)
            if trial is not None:
                record["shadow_" + other.lower()] = dict(perception=shadow.diagnostics,
                                                         rule=shadow.junction.rule, **trial._asdict())
            blocked = decision.speed == 0. or record["stale"]
            current_stop = (decision.status, decision.branch) if blocked else None
            if current_stop != stop_key:
                stop_key, stop_since = current_stop, now
            mismatch = trial is not None and ((decision.speed > 0) != (trial.speed > 0))
            if (args.compare_last or args.compare_mask) and trial.speed > 0 and decision.speed > 0:
                turn_changed = (trial.status == "short_turn") != (decision.status == "short_turn")
                mismatch = mismatch or turn_changed
                record["short_turn_disagreement"] = turn_changed
            event = snapshot_event(record["rule"], blocked, was_moving, now-stop_since,
                                   now-last_snapshot if last_snapshot >= 0. else float("inf"),
                                   snapshots, saved, mismatch, decision.status == "short_turn")
            # Retain some moving frames after entry, including a possible
            # return to lane following. Stop evidence always takes priority.
            if not blocked and decision.status == "short_turn" and now > turn_until:
                turn_until = now + 5.
                next_sample = now
            if event is None and not blocked and next_sample <= now <= turn_until and turn_samples < 24:
                event = ("turn", "after_turn_start")
            if event is not None:
                prefix = "stop" if blocked else "event"
                name = "{}_{:06d}_{}".format(prefix, meta["frame_id"],
                                             "stale" if record["stale"] else decision.status)
                if writer.submit(name, frame, raw, refined, controller.support):
                    record[prefix+"_image"] = name+".png"
                    record[prefix+"_mask"] = name+"_mask.png"
                    record["capture_reason"] = event[1]
                    if now <= turn_until and not blocked:
                        next_sample = now + 1.
                    if event[0] == "turn":
                        turn_samples += 1
                    elif event[0] == "periodic":
                        snapshots += 1
                    else:
                        saved.add(event)
                        saved.add((event[0], "sign"))
                        if not blocked and decision.status == "short_turn":
                            saved.add((event[0], "short_turn"))
                        if mismatch:
                            saved.add((event[0], "different"))
                    last_snapshot = now
                else:
                    record["snapshot_skipped"] = "queue_full"
            was_moving = decision.speed > 0. and not record["stale"]
            output.write(json.dumps(record, ensure_ascii=False, allow_nan=False)+"\n")
            if now-last_print >= 1. or decision.status != prior_status:
                print("{} {} {}  ga {:.2f}  lái {:+.2f}  {:.0f} ms".format(
                    variant, decision.status, decision.branch or "-", decision.speed if age <= .55 else 0.,
                    decision.steering, age * 1000), flush=True)
                if trial is not None:
                    print("{} (preview) {} {}  ga {:.2f}  lái {:+.2f}".format(
                        other, trial.status, trial.branch or "-", trial.speed, trial.steering), flush=True)
                last_print, prior_status = now, decision.status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration", type=Path, default=MODELS / "camera_ground.json")
    parser.add_argument("--speed", type=float, default=.12, help="ROS speed command capped at 0.15 m/s")
    parser.add_argument("--drive", action="store_true", help="Enable the motor-only ROS bridge")
    parser.add_argument("--camera-checked", action="store_true", help="Operator checked the four floor markers")
    parser.add_argument("--clean", action="store_true",
                        help="Use the targeted zebra and floor speckle filter")
    parser.add_argument("--compare-mask", action="store_true",
                        help="Compare clean with the 072926 build, motors off")
    parser.add_argument("--compare-last", action="store_true",
                        help="Compare the new planner with the 071619 clean build, motors off")
    parser.add_argument("--compare-clean", action="store_true",
                        help="Compare updated clean with the 064721 build, motors off")
    parser.add_argument("--compare-original", action="store_true",
                        help="Run clean and original A on identical frames, motors off")
    parser.add_argument("--shadow-b", action="store_true",
                        help="Compare A and experimental B on identical inputs, motors off")
    parser.add_argument("--trace-arcs", action="store_true",
                        help="Log every path candidate in preview only")
    args = parser.parse_args()
    if sum((args.compare_mask, args.compare_last, args.compare_clean, args.shadow_b, args.compare_original)) > 1:
        parser.error("Choose only one comparison")
    if args.shadow_b and (args.compare_original or args.clean):
        parser.error("--shadow-b so sánh riêng A và B. Dùng --compare-original để thử clean.")
    if args.drive and (args.shadow_b or args.trace_arcs or args.compare_original or args.compare_clean or args.compare_last or args.compare_mask):
        parser.error("Chế độ so sánh và ghi mọi cung chỉ dùng khi không có --drive.")
    if not .05 <= args.speed <= .15:
        parser.error("--speed trong khoảng 0.05 đến 0.15")
    if args.drive and not args.camera_checked:
        parser.error("Căn bốn mốc mặt sàn rồi thêm --camera-checked.")
    try:
        run(args)
    except KeyboardInterrupt:
        print("Đã dừng phiên camera.", flush=True)


if __name__ == "__main__":
    main()
