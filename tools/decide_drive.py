"""Bai 3 on the car: lidar_drive.py drives, the camera only reads the traffic light. No ROS, Python 3.6.

  python3 decide_drive.py                    watch only: LiDAR and light are read and logged, the motor is never opened
  python3 decide_drive.py --drive --speed V  drives itself

All options are those of lidar_drive.py, plus --no-narrow: turn round at gaps that need an S-bend, as lidar_drive.py
does, instead of driving through them (runtime/narrow_gap.py), and --old-steer: steering commands as before 26/12. A red lamp at the crosswalk stops the car until the same lamp turns green.
Without pictures for 0.5 s the car stands still. The light never steers and never speeds the car up.

Files in logs/: decision_noros_*.jsonl (every sweep, with the picture used), camera_*.jsonl (every picture and what
was read from it) and camera_*.avi (the raw picture, 5 a second, for checking and tuning later).
"""
import os
import queue
import shutil
import sys
import threading
import time

import lidar_drive
from runtime.jet5_decide import DecidePilot, add_narrow_gap, make_gate  # lidar_drive has put the runtime folder on the path

SIZE = (640, 360)
CAMERA_HZ = 20.0  # more only takes time from the LiDAR loop
VIDEO_HZ = 5.0
VIDEO_FREE_BYTES = 500 * 1024 * 1024
LATEST = " max-buffers=1 drop=true sync=false"
PIPELINE = ("nvarguscamerasrc ! video/x-raw(memory:NVMM), width=1280, height=720, format=(string)NV12, "
            "framerate=(fraction)30/1 ! nvvidconv ! video/x-raw, width=640, height=360, format=(string)BGRx ! "
            "videoconvert ! video/x-raw, format=(string)BGR ! appsink")


def open_capture():
    """The camera as the Speed Track notebooks open it: jetcam, newest picture only."""
    import cv2
    try:
        from jetcam.csi_camera import CSICamera
    except ImportError:
        print("Camera: no jetcam on this car, opening it directly. CHECK that the picture is not upside down.")
        capture = cv2.VideoCapture(PIPELINE + LATEST, cv2.CAP_GSTREAMER)
        if not capture.isOpened():
            raise RuntimeError("the camera does not open")
        return capture

    class Newest(CSICamera):
        def _gst_str(self, *args, **kwargs):
            pipeline = super(Newest, self)._gst_str(*args, **kwargs).rstrip()
            return pipeline + LATEST if pipeline.endswith("appsink") else pipeline

    global jetcam_camera  # must outlive the capture
    jetcam_camera = Newest(width=SIZE[0], height=SIZE[1], capture_width=1280, capture_height=720, capture_fps=30)
    return jetcam_camera.cap


class LightCamera(object):
    """Reads pictures in a thread, gives each to pilot.see() and records it."""

    def __init__(self, log_dir, capture=None, writer=None):
        self.capture = capture or open_capture()
        self.running, self.count, self.thread, self.began = True, 0, None, None
        self.log = self.writer = self.video_thread = None
        self.frames = queue.Queue(10)
        try:
            ok, frame = self.capture.read()
            if not ok or frame is None or frame.shape != (SIZE[1], SIZE[0], 3):
                raise RuntimeError("the camera gives no {}x{} picture".format(*SIZE))
            os.makedirs(log_dir, exist_ok=True)
            base = os.path.join(log_dir, "camera_" + time.strftime("%Y%m%dT%H%M%S"))
            self.log = lidar_drive.DecisionLog(base + ".jsonl", asynchronous=True)
            if writer is None and shutil.disk_usage(log_dir).free < VIDEO_FREE_BYTES:
                print("Camera: less than 500 MB free, no video is recorded.")
            else:
                self.writer = writer or self._open_video(base + ".avi")
        except Exception:
            self.close()
            raise

    @staticmethod
    def _open_video(path):
        import cv2
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), VIDEO_HZ, SIZE)
        if not writer.isOpened():
            print("Camera: the video file does not open, no video is recorded.")
            return None
        return writer

    def start(self, pilot):
        self.pilot, self.began = pilot, time.monotonic()
        if self.writer is not None:
            self.video_thread = threading.Thread(target=self._write_video, name="camera-video", daemon=True)
            self.video_thread.start()
        self.thread = threading.Thread(target=self._work, name="camera", daemon=True)
        self.thread.start()

    def _write_video(self):  # a slow disk must not hold up reading the light
        while True:
            frame = self.frames.get()
            if frame is None:
                return
            self.writer.write(frame)

    def _work(self):
        shown, video_at, video_frame, gate = None, 0.0, 0, self.pilot.gate
        try:
            while self.running:
                ok, frame = self.capture.read()
                stamp, wall = time.monotonic(), time.time()
                if not self.running:
                    return
                if not ok or frame is None:
                    raise RuntimeError("no picture")
                self.pilot.see(frame, stamp, wall)
                in_video = None
                if self.writer is not None and stamp - video_at >= 1.0 / VIDEO_HZ:
                    video_at = stamp
                    try:
                        self.frames.put_nowait(frame)
                        in_video, video_frame = video_frame, video_frame + 1
                    except queue.Full:
                        pass
                zebra = None if gate.zebra is None or gate.zebra_seen != stamp else round(gate.zebra.distance, 3)
                self.log.log({"frame": self.count, "video_frame": in_video, "light_state": gate.state,
                              "light_reason": gate.reason, "light_color": gate.color, "light_hold": gate.hold,
                              "lamp": None if gate.lamp is None else [int(v) for v in gate.lamp[1:]],
                              "crosswalk_m": zebra}, {"camera": wall})
                self.count += 1
                if (gate.state, gate.reason) != shown:
                    shown = gate.state, gate.reason
                    print("   LIGHT {:10s} {:18s} {:6s} crosswalk={}".format(
                        gate.state, gate.reason, gate.color or "-", "-" if zebra is None else "{:.2f}m".format(zebra)), flush=True)
                time.sleep(max(0.0, 1.0 / CAMERA_HZ - (time.monotonic() - stamp)))
        except Exception as exc:  # the pilot sees the pictures stop and keeps the car standing
            print("CAMERA STOPPED: {!r}. The car stands still until this program is started again.".format(exc), flush=True)

    def close(self):
        self.running = False
        stuck = False
        if self.thread is not None:
            self.thread.join(2)
            stuck = self.thread.is_alive()  # inside read(): releasing now could crash
            seconds = max(1e-3, time.monotonic() - self.began)
            print("Camera: {} pictures in {:.0f} s = {:.1f} Hz".format(self.count, seconds, self.count / seconds))
        if self.video_thread is not None:
            self.frames.put(None)
            self.video_thread.join(5)
        if self.writer is not None:
            self.writer.release()
        if not stuck:
            self.capture.release()
        if self.log is not None:
            self.log.close()


class DecideLog(lidar_drive.DecisionLog):
    """Every driving decision also names the picture it used."""

    def log(self, decision, inputs=None):
        return super(DecideLog, self).log(decision, dict(inputs or {}, camera=decision.get("camera_wall_s")))


lidar_run, LidarPilot = lidar_drive.run, lidar_drive.Pilot


def run(args, motor=None, camera=None, gate=None, narrow=True, steer_fix=True):
    """lidar_drive.run with the light in front of the pilot. The loop, the limits and the motor stay those of lidar_drive."""
    try:
        camera = camera or LightCamera(args.log_dir)
    except BaseException:
        if motor is not None:
            motor.close()
        raise

    def pilot(config, speed=None, stop_distance=0.25):
        plain = LidarPilot(config, speed, stop_distance)
        if steer_fix:
            plain.turn_gain = lidar_drive.TURN_GAIN  # the car's real steering, measured on 26/12
        joined = DecidePilot(add_narrow_gap(plain) if narrow else plain, gate or make_gate(), time.monotonic)
        camera.start(joined)
        return joined

    plain_log = lidar_drive.DecisionLog
    lidar_drive.Pilot, lidar_drive.DecisionLog = pilot, DecideLog
    try:
        return lidar_run(args, motor)
    finally:
        lidar_drive.Pilot, lidar_drive.DecisionLog = LidarPilot, plain_log
        if motor is not None:
            motor.close()  # already closed by lidar_drive unless it failed before its loop
        camera.close()


def main(argv=None):
    lidar_drive.__doc__ = __doc__
    argv = list(sys.argv[1:] if argv is None else argv)
    narrow, steer_fix = "--no-narrow" not in argv, "--old-steer" not in argv
    lidar_drive.run = lambda args, motor=None: run(args, motor, narrow=narrow, steer_fix=steer_fix)
    return lidar_drive.main([a for a in argv if a not in ("--no-narrow", "--old-steer")])


if __name__ == "__main__":
    sys.exit(main())
