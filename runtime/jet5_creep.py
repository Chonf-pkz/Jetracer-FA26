"""JetRacer 5 short, forward-only bench / straight-lane trial. Python 3.6."""
import argparse
from contextlib import ExitStack, contextmanager
import json
import multiprocessing
import os
from pathlib import Path
import time

MAX_GAS = .12
MAX_STEER = .25
FRESH = .45
RUN_LIMIT = 1.
BENCH_LIMIT = .35


def neutral(car):
    # Assigning an unchanged traitlets value may skip the PWM write.
    try:
        car.throttle_motor.throttle = 0.
    finally:
        car.steering_motor.throttle = 0.


def pump(car, pipe, owner, gas, bench, clock=time.monotonic):
    """Independent actuator deadline. No camera, inference, disk or SSH calls."""
    if not 0 < gas <= MAX_GAS:
        raise ValueError('Throttle outside trial range')
    deadline = None
    expires = clock()+20.
    previous = -1.
    try:
        while os.getppid() == owner:
            remaining = expires-clock()
            if remaining <= 0:
                return
            if not pipe.poll(min(.025,remaining)):
                continue
            try:
                command = pipe.recv()
            except EOFError:
                return
            if command is None:
                return
            stamp, steer = command
            now = clock()
            if (not previous < stamp <= now or now-stamp >= FRESH or now >= expires
                    or not -MAX_STEER <= steer <= MAX_STEER or (bench and steer != 0)):
                return
            previous = stamp
            if deadline is None:
                deadline = now+(BENCH_LIMIT if bench else RUN_LIMIT)
            expires = min(deadline,stamp+FRESH)
            car.steering = steer
            if clock() >= expires or os.getppid() != owner:
                return
            car.throttle = gas
    finally:
        neutral(car)


def worker(pipe, owner, gas, bench):
    import fcntl
    import signal
    import socket
    if socket.gethostname().split('.')[0] != 'jetracer-5':
        raise RuntimeError('This build is for jetracer-5 only')
    with (Path.home()/'.jet5-creep.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        try:
            from jetracer.nvidia_racecar import NvidiaRacecar
        except ModuleNotFoundError as exc:
            if exc.name not in ('jetracer','jetracer.nvidia_racecar'):
                raise
            from .jetracer_fallback import NvidiaRacecar
        def stop(*_):
            raise SystemExit(0)
        for sig in (signal.SIGHUP,signal.SIGINT,signal.SIGTERM):
            signal.signal(sig,stop)
        car = NvidiaRacecar()
        try:
            neutral(car)
            car.throttle_gain = 1.
            car.steering_gain = -1.
            car.steering_motor.set_pulse_width_range(500,2500)
            neutral(car)
            time.sleep(.5)
            pipe.send('ready')
            pump(car,pipe,owner,gas,bench)
        finally:
            neutral(car)
            pipe.close()


def scene_gate(row):
    if row['reason'] != 'lane_only':
        return row['reason']
    if row['boxes'] or not row['map_edges'] or row['traffic'] != 'lane_only':
        return 'inspect_scene'
    steer = row['steering_candidate']
    if steer is None or not -MAX_STEER <= steer <= MAX_STEER:
        return 'steering_limit'
    if not 0 < row['simulated_throttle'] <= 1:
        return 'policy_stop'
    # Reject large MobileNet demand and contrary steering on a straight.
    lane = row['lane_steering']
    if not abs(lane) <= .50 or not abs(lane-steer) <= .50 or (lane*steer<0 and abs(steer)>.10 and abs(lane)>.20):
        return 'lane_disagreement'
    return None


def gate(row, age):
    if not 0 <= age < FRESH:
        return 'stale_frame'
    return scene_gate(row)


def road(engine, throttle, log, preflight=False):
    import cv2
    # Drop queued frames while inference is busy. Only accept live CSI input.
    pipeline = ('nvarguscamerasrc ! video/x-raw(memory:NVMM),width=1280,height=720,'
                'format=NV12,framerate=30/1 ! nvvidconv flip-method=0 ! '
                'video/x-raw,width=640,height=360,format=BGRx ! videoconvert ! '
                'video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false')
    print('CSI | opening camera', flush=True)
    with ExitStack() as stack:
        cap = cv2.VideoCapture(pipeline,cv2.CAP_GSTREAMER)
        stack.callback(cap.release)
        if not cap.isOpened():
            raise RuntimeError('Cannot open CSI camera')
        print('CSI | waiting for first frame', flush=True)
        start = None
        pipe = child = None
        for i in range(100):
            stamp = time.monotonic()
            ok, frame = cap.read()
            if not ok or frame is None:
                raise RuntimeError('CSI frame lost')
            if i == 0:
                print('ONNX | first frame {}x{}, warming up MobileNet and YOLO'.format(
                    frame.shape[1], frame.shape[0]), flush=True)
            row = engine.process(frame,stamp)
            now = time.monotonic()
            reason = gate(row,now-stamp)
            if i == 0:
                print('ONNX | warm-up done lane={}ms YOLO={}ms'.format(
                    row['lane_ms'], row['detector_ms']), flush=True)
                engine.reset()
                continue
            if start is not None and now-start >= RUN_LIMIT:
                print('time_limit',flush=True)
                return
            if child is not None and not child.is_alive():
                raise RuntimeError('Motor watchdog stopped the trial')
            if reason is not None and pipe is not None:
                pipe.send(None)
            elif reason is None and pipe is not None:
                if start is None:
                    start = now
                pipe.send((stamp,row['steering_candidate']))
            scene_block = scene_gate(row) if reason == 'stale_frame' else None
            row.update(frame=i,age_ms=round((now-stamp)*1000,1),
                       requested=bool(start is not None and reason is None),stop=reason,
                       scene_block=scene_block)
            log.write(json.dumps(row,allow_nan=False)+'\n')
            log.flush()
            print('frame={} age={}ms lane={}ms YOLO={}ms steering={} detections={} {}'.format(
                  i, row['age_ms'], row['lane_ms'], row['detector_ms'],
                  row['steering_candidate'], ','.join(b['class'] for b in row['boxes']) or '-',
                  reason or ('request' if start is not None else 'checking')), flush=True)
            if reason:
                if scene_block:
                    print('SCENE | {} | MobileNet={:+.3f} | RL={:+.3f} | map_edges={}'.format(
                        scene_block, row['lane_steering'], row['simulated_steering'],
                        row['map_edges']), flush=True)
                snapshot = str(Path(log.name).with_suffix('.jpg'))
                if cv2.imwrite(snapshot, frame):
                    print('CSI | saved rejected frame to '+snapshot, flush=True)
                return
            if i == 3 and preflight:
                print('Preflight passed | motor off', flush=True)
                return
            if i == 3:
                pipe, child = stack.enter_context(motor_process(throttle, False))
                # Read a new frame after the motor process has opened the PWM.
                engine.reset()


@contextmanager
def motor_process(throttle, bench):
    ctx = multiprocessing.get_context('spawn')
    parent, child = ctx.Pipe()
    motor = ctx.Process(target=worker, args=(child, os.getpid(), throttle, bench))
    print('MOTOR | opening PWM at neutral', flush=True)
    motor.start()
    child.close()
    try:
        if not parent.poll(15) or parent.recv() != 'ready':
            raise RuntimeError('Motor initialization failed')
        print('MOTOR | ready', flush=True)
        yield parent, motor
    finally:
        parent.close()
        motor.join(2.)
        if motor.is_alive() or motor.exitcode != 0:
            raise RuntimeError('Check drive power and motor controller immediately')


def main():
    parser = argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--wheels-up',action='store_true',help='One straight bench pulse with wheels lifted')
    mode.add_argument('--drive',action='store_true',help='CSI only, straight section of the right lane')
    mode.add_argument('--preflight',action='store_true',help='Check the same CSI gates with motor off')
    parser.add_argument('--route',choices=['north-west'])
    parser.add_argument('--throttle',type=float)
    args = parser.parse_args()
    if bool(args.route) != (args.drive or args.preflight):
        parser.error('Specify --route for --drive or --preflight')
    if args.preflight and args.throttle is not None:
        parser.error('Preflight does not take --throttle')
    if not args.preflight and (args.throttle is None or not 0 < args.throttle <= MAX_GAS):
        parser.error('Motor tests require --throttle in (0,0.12]')
    if os.name != 'posix':
        parser.error('Jetson only')
    if args.wheels_up:
        with motor_process(args.throttle, True) as (parent, motor):
            parent.send((time.monotonic(),0.))
            motor.join(1.)
        return
    from .jet5_rl import Shadow
    engine = Shadow(Path('models'), args.route, 'auto')
    folder = Path('logs')
    folder.mkdir(exist_ok=True)
    with (folder/time.strftime('creep-%Y%m%d-%H%M%S.jsonl')).open('x') as log:
        road(engine, args.throttle, log, preflight=args.preflight)


if __name__=='__main__':
    main()
