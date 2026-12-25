"""Run the camera-only lane trial locally on a JetRacer."""

import argparse
from contextlib import contextmanager, ExitStack
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import time

os.environ.setdefault("OPENBLAS_CORETYPE", "ARMV8")

from build_camera_v4 import MODELS, NAMES, ROOT, engine_ready
from models.camera_v4.camera_motor import R5_SPEED_LIMIT

R5_REVISION = 7


@contextmanager
def motor_process(log_path, max_speed, reverse_once=False):
    bridge = MODELS / "camera_motor.py"
    setup = ('source /opt/ros/melodic/setup.bash && '
             'source "$HOME/catkin_ws/devel/setup.bash" && '
             'export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost && unset ROS_IP && '
             'exec /usr/bin/python "$1" --owner-pid "$2" --max-speed "$3"')
    if reverse_once:
        setup += ' --reverse-once'
    else:
        setup += ' --trace-odom'
    with log_path.open("wb") as log:
        process = subprocess.Popen(
            ["bash", "-c", setup, "camera-lane-test", str(bridge), str(os.getpid()), str(max_speed)],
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


def ros_command(decision, age, max_speed=R5_SPEED_LIMIT):
    # Ground arcs are positive right. ROS on the recorded car is positive left.
    angle = decision.steering
    if .45 < abs(angle) <= .45 + 1.e-12:
        angle = .45 if angle > 0 else -.45
    if not (0 <= age <= .55 and 0 < decision.speed <= max_speed and -.45 <= angle <= .45):
        return b"0 0\n"
    return "{:.3f} {:.4f}\n".format(decision.speed, -angle).encode("ascii")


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


def reset_requested():
    # Linux interactive terminal, canonical mode. Never wait for input in the loop.
    if not sys.stdin.isatty() or not select.select([sys.stdin], [], [], 0.)[0]:
        return False
    return os.read(sys.stdin.fileno(), 128).strip() == b'RESET'


def manual_reverse():
    """Separate operator action, never reachable from camera steering decisions."""
    if not sys.stdin.isatty():
        raise ValueError("Cần Terminal tương tác để lùi.")
    folder = ROOT / 'records'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / 'manual_reverse.log'
    with motor_process(path, .09, reverse_once=True) as motor:
        print("Xác nhận xe đã dừng, phía sau trống. Gõ LUI rồi Enter để lùi một nhịp.",flush=True)
        if input().strip() != 'LUI':
            print("Đã hủy.")
            return
        if motor.poll() is not None or os.write(motor.stdin.fileno(),b'REVERSE_ONCE\n') != 13:
            raise RuntimeError("Không gửi được lệnh lùi.")
        if motor.wait(timeout=4.) != 0 or b'REVERSE STOPPED' not in path.read_bytes():
            raise RuntimeError("Kiểm tra " + str(path))
        print("Bridge đã phát lệnh lùi rồi dừng. Xem " + str(path))


def run(args):
    if args.drive and not args.camera_checked:
        raise ValueError("Check the calibration marks before arming.")
    if args.drive and (args.shadow_b or args.trace_arcs or args.compare_original or args.compare_clean or args.compare_last or args.compare_mask or args.compare_v4):
        raise ValueError("Shadow comparison and full arc traces require motors off.")
    if not .05 <= args.speed <= R5_SPEED_LIMIT:
        raise ValueError("R5 speed outside 0.05 to 0.50 m/s")
    if not all(engine_ready(name) for name in NAMES):
        raise RuntimeError("Cần hai engine TensorRT đã kiểm tra. Chạy python3 build_camera_v4.py.")
    sys.path.insert(0, str(MODELS))
    import cv2
    from camera_preview_runtime_v2.backend import open_preview_models
    from camera_preview_runtime_v2.camera_input import open_source
    from lane_control_r5 import LaneController
    from preview_vision import add_no_entry_candidates, refine_orange_edge, review_arrow_boxes

    config = json.loads(args.calibration.read_text(encoding="utf-8-sig"))
    variant = "r5"
    controller = LaneController(config, speed=args.speed, variant=variant, trace=args.trace_arcs, tee=args.tee)
    other = None
    for enabled, name in ((args.compare_v4, "clean"), (args.compare_mask, "clean_r3"), (args.compare_last, "clean_r2"),
                          (args.compare_clean, "clean_prev"), (args.compare_original, "A"),
                          (args.shadow_b, "B")):
        if enabled:
            other = name
            break
    shadow = (LaneController(config, speed=args.speed, variant=other, trace=args.trace_arcs)
              if other else None)
    print("Controller {} | comparison {} | motor {}".format(variant, other, args.drive), flush=True)
    print("R5 revision {} | speed limit {:.2f} m/s | tee {}".format(R5_REVISION,args.speed,args.tee),flush=True)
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
    shot_turn_id = 0
    last_turn_shot = -1.
    last_phase = None
    speed_events = set()
    approach_events = set()
    ready_before = False
    capture_every = getattr(args, 'capture_every', 0)

    with ExitStack() as stack:
        output = stack.enter_context((record_dir / "decisions.jsonl").open("w", encoding="utf8", buffering=1))
        models = stack.enter_context(open_preview_models(MODELS, .24))
        lane_mask, detect_signs, backend = models
        if backend != "TensorRT":
            raise RuntimeError("Cần backend TensorRT.")
        frames = stack.enter_context(open_source("csi", 640, 480))
        frame0, _ = next(frames)
        if frame0.shape[1::-1] != controller.view.calibration_frame:
            raise RuntimeError("Khung CSI {} không khớp cấu hình {}. Kiểm tra chế độ ảnh và mốc sàn.".format(
                frame0.shape[1::-1], controller.view.calibration_frame))
        if shadow is not None:
            if not cv2.imwrite(str(record_dir / "grid.png"), frame0):
                raise IOError("Could not save calibration image")
        lane_mask(frame0)
        detect_signs(frame0)
        writer = SnapshotWriter(record_dir)
        stack.callback(writer.close)
        # Unwind the motor before waiting for pending disk writes.
        motor = stack.enter_context(motor_process(record_dir / "motor.log", args.speed)) if args.drive else None
        for frame, meta in frames:
            start = time.monotonic()
            capture = meta["received_monotonic_ns"] / 1e9
            if frame.shape[1::-1] != controller.view.calibration_frame:
                raise RuntimeError("Khung CSI đổi kích thước trong khi chạy.")
            raw = lane_mask(frame)
            after_lane = time.monotonic()
            refined = refine_orange_edge(frame, raw)
            after_refine = time.monotonic()
            signs = None
            if start-last_sign >= .32:
                signs = add_no_entry_candidates(frame, review_arrow_boxes(frame, detect_signs(frame), oblique=True))
                last_sign = start
            after_sign = time.monotonic()
            decision = controller.step(frame, raw, refined, signs, start)
            after_a = time.monotonic()
            trial = shadow.step(frame, raw, refined, signs, start) if shadow is not None else None
            now = time.monotonic()
            age = now-capture
            if not 0 <= age <= .55:
                controller.reset_cruise()
                controller.guard.gap("turn_stale")
                if decision.status=='exit_confirmed':
                    # Never allow a stale final verification to re-enable follow.
                    controller.guard.expired='turn_stale'
                controller.diagnostics["turn"]=controller.guard.describe()
            packet = ros_command(decision, age, args.speed)
            if motor is not None:
                if motor.poll() is not None:
                    raise RuntimeError("Motor đã dừng. Xem {}".format(record_dir / "motor.log"))
                if os.write(motor.stdin.fileno(), packet) != len(packet):
                    raise RuntimeError("Gửi lệnh motor thất bại.")
            packet_time = time.time() if motor is not None else None
            if motor is not None:
                requested = reset_requested()
                if controller.operator_restart(start, 0 <= age <= .55, signs, requested):
                    last_sign = -1.
                    print("Đã bỏ lượt rẽ cũ. Đánh giá lại từ khung kế tiếp.",flush=True)
                elif requested:
                    print("Chưa đủ điều kiện RESET. Lệnh đã hủy.",flush=True)
                ready = controller.diagnostics.get('restart_ready',False)
                if ready and not ready_before:
                    print("Làn thẳng ổn định. Gõ RESET rồi Enter để bắt đầu lại.",flush=True)
                ready_before = ready
            record = dict(frame=meta["frame_id"], age_s=round(age, 3), rule=controller.junction.rule,
                          camera_only=True, armed=args.drive, perception=controller.diagnostics,
                          **decision._asdict())
            record.update(variant=variant, filter_revision=4, tee=args.tee, packet_wall_s=packet_time,
                          planner_revision=5, r5_revision=R5_REVISION, requested_speed_mps=args.speed,
                          received_monotonic_ns=meta["received_monotonic_ns"], signs=signs,
                          capture_every=capture_every,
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
            blocked = (record["motor_packet"][0] == 0. if motor is not None
                       else decision.speed == 0. or record["stale"])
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
            milestones = []
            if not blocked and decision.status == "follow_one_edge":
                milestones.append("single_edge_follow")
            if not blocked and decision.status == "follow" and decision.branch == "straight":
                milestones.append("straight_follow")
                if controller.diagnostics.get("cruise_eligible"):
                    milestones.append("cruise_eligible")
                if decision.speed > .12:
                    milestones.append("cruise_accelerating")
                if args.speed > .12 and decision.speed >= args.speed:
                    milestones.append("cruise_ceiling")
            speed_event = next((label for label in reversed(milestones) if label not in speed_events), None)
            if controller.diagnostics.get('operator_reset'):
                event = ("entry", "operator_reset")
            elif controller.diagnostics.get('restart_ready') and ("lane","ready") not in saved:
                event = ("lane","ready")
            elif controller.guard.reconfirmed:
                event = ("entry", "entry_reconfirmed")
            elif (event is None and decision.status != prior_status and
                  decision.status in ('approach_blocked','await_mouth','entry_lost','tee_confirm','confirm_nearest_sign') and
                  decision.status not in approach_events):
                event = ("approach", decision.status)
            elif event is None and speed_event:
                event = ("cruise", speed_event)
            # Retain some moving frames after entry, including a possible
            # return to lane following. Stop evidence always takes priority.
            if not blocked and decision.status == "short_turn" and now > turn_until:
                turn_until = now + 5.
                next_sample = now
            if event is None and not blocked and next_sample <= now <= turn_until and turn_samples < 24:
                event = ("turn", "after_turn_start")
            turn = controller.guard
            if turn.seq != shot_turn_id:
                shot_turn_id, turn_samples, last_turn_shot = turn.seq, 0, -1.
            if turn.side or decision.status == 'exit_confirmed':
                turn_until = now+1.2
            if event is None and turn.seq and now <= turn_until and turn_samples < 30:
                if ((turn.phase != last_phase and now-last_turn_shot >= .2)
                        or now-last_turn_shot >= .52 or decision.status=='exit_confirmed'):
                    event=('turn','turn_window')
            if event is None and capture_every and meta['frame_id'] % capture_every == 0:
                event = ('sample', 'continuous_sample')
            last_phase=turn.phase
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
                    speed_events.update(milestones)
                    if event[0] == "turn":
                        last_turn_shot = now
                        turn_samples += 1
                    elif event[0] == "approach":
                        approach_events.add(event[1])
                    elif event[0] == "periodic":
                        snapshots += 1
                    elif event[0] not in ("cruise", "entry", "sample"):
                        saved.add(event)
                        saved.add((event[0], "sign"))
                        if not blocked and decision.status == "short_turn":
                            saved.add((event[0], "short_turn"))
                        if mismatch:
                            saved.add((event[0], "different"))
                    last_snapshot = now
                else:
                    record["snapshot_skipped"] = "queue_full"
            was_moving = (record["motor_packet"][0] > 0 if motor is not None
                          else decision.speed > 0. and not record["stale"])
            output.write(json.dumps(record, ensure_ascii=False, allow_nan=False)+"\n")
            if now-last_print >= 1. or decision.status != prior_status:
                print("{} {} {}  ga {:.2f}  lái {:+.2f}  {:.0f} ms".format(
                    variant, decision.status, decision.branch or "-", decision.speed if 0 <= age <= .55 else 0.,
                    decision.steering, age * 1000), flush=True)
                if decision.status == 'turn_reposition' and prior_status != decision.status:
                    print("Dừng giữ cua. Chờ làn thẳng để RESET hoặc Ctrl+C để kết thúc.",flush=True)
                if turn.side or turn.phase not in ('idle','approach_branch'):
                    diag=record['perception']['turn']
                    print("  T={} arms={} target={} yaw(cam/model)={}/{} inliers={} exit={} fault={}".format(
                        diag['far_y_m'],diag['open_sides'],diag['target_rad'],diag['visual_deg'],
                        diag['predicted_deg'],diag['inliers'],diag['exit_count'],diag['fault']),flush=True)
                if trial is not None:
                    print("{} (preview) {} {}  ga {:.2f}  lái {:+.2f}".format(
                        other, trial.status, trial.branch or "-", trial.speed, trial.steering), flush=True)
                last_print, prior_status = now, decision.status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration", type=Path, default=MODELS / "camera_ground.json")
    parser.add_argument("--speed", type=float, default=.12, help="Requested cruise ceiling from 0.05 to 0.50 m/s")
    parser.add_argument("--drive", action="store_true", help="Enable the motor-only ROS bridge")
    parser.add_argument("--reverse-once", action="store_true",
                        help="Manual terminal-only reverse pulse. Requires --drive, no camera loop.")
    parser.add_argument("--camera-checked", action="store_true", help="Operator checked the four floor markers")
    parser.add_argument("--tee", choices=("stop","left","right"),default="stop",
                        help="Preference only at an unsigned T with two visible legal arms")
    parser.add_argument("--compare-v4",action="store_true",help="Compare R5 with clean 092128, motors off")
    parser.add_argument("--clean", action="store_true",
                        help="Compatibility option. R5 always includes the clean filter")
    parser.add_argument("--compare-mask", action="store_true",
                        help="Compare R5 with the 072926 build, motors off")
    parser.add_argument("--compare-last", action="store_true",
                        help="Compare the new planner with the 071619 clean build, motors off")
    parser.add_argument("--compare-clean", action="store_true",
                        help="Compare R5 with the 064721 build, motors off")
    parser.add_argument("--compare-original", action="store_true",
                        help="Run R5 and original A on identical frames, motors off")
    parser.add_argument("--shadow-b", action="store_true",
                        help="Compare R5 and experimental B on identical inputs, motors off")
    parser.add_argument("--trace-arcs", action="store_true",
                        help="Log every path candidate in preview only")
    parser.add_argument("--capture-every", type=int, default=0,
                        help="Save the frame and masks every N decisions to the bounded capture queue")
    args = parser.parse_args()
    if sum((args.compare_mask, args.compare_last, args.compare_clean, args.shadow_b, args.compare_original, args.compare_v4)) > 1:
        parser.error("Choose only one comparison")
    if args.shadow_b and (args.compare_original or args.clean):
        parser.error("--shadow-b so sánh R5 và B. Bỏ --clean khi dùng --shadow-b.")
    if args.drive and (args.shadow_b or args.trace_arcs or args.compare_original or args.compare_clean or args.compare_last or args.compare_mask or args.compare_v4):
        parser.error("Chế độ so sánh và ghi mọi cung chỉ dùng khi không có --drive.")
    if not .05 <= args.speed <= R5_SPEED_LIMIT:
        parser.error("--speed trong khoảng 0.05 đến 0.50")
    if args.capture_every < 0:
        parser.error("--capture-every phải là số không âm")
    if args.reverse_once:
        if not args.drive or args.camera_checked or args.tee != "stop" or args.clean or args.speed != .12:
            parser.error("Dùng riêng python3 camera_drive_r5.py --drive --reverse-once")
        try:
            manual_reverse()
        except (KeyboardInterrupt, EOFError):
            print("Đã ngắt phiên lùi.",flush=True)
        return
    if args.drive and not args.camera_checked:
        parser.error("Căn bốn mốc mặt sàn rồi thêm --camera-checked.")
    try:
        run(args)
    except KeyboardInterrupt:
        print("Đã dừng phiên camera.", flush=True)


if __name__ == "__main__":
    main()
