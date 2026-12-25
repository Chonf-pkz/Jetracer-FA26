"""Show the picture of another car the way the camera of jetracer-5 shows it.

Only a notebook which imports CSICamera from this module is affected. Nothing
is written to the car: not to jetcam, the ISP files, nvargus or the mount, so
other teams keep their own camera.

Three differences are removed, in this order:
1. the GStreamer pipeline (sensor mode, flip, white balance...) is the string
   read on jetracer-5, not the one of the jetcam installed on this car;
2. the view: mount angles, camera height and optical centre;
3. the colour: gain per channel, with a term growing towards the picture edge.

The numbers are in jet5_camera.json, made by tools/fit_jet5_camera.py from one
still of each car. Python 3.6, no motor access.
"""
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np


CONFIG = Path(__file__).with_name("jet5_camera.json")
SCHEMA = 1


def car_serial():
    """Hostnames repeat between cars flashed from one image; the board serial does not."""
    path = Path("/proc/device-tree/serial-number")
    serial = path.read_bytes().replace(b"\0", b"").decode("ascii", "ignore").strip()
    if not serial:
        raise RuntimeError("Không đọc được số seri của Jetson")
    return serial


def unproject(points, lens):
    """640x360 pixels to unit rays: x right, y down, z ahead."""
    f, k, cx, cy = lens
    d = (np.asarray(points, np.float64)-(cx, cy))/f
    r = np.hypot(d[..., 0], d[..., 1])
    a = r.copy()
    for _ in range(6):                      # Newton on angle + k*angle^3 = r.
        a -= (a+k*a**3-r)/(1.+3.*k*a*a)
    s = np.where(r > 1e-9, np.sin(a)/np.maximum(r, 1e-9), 1.)
    return np.stack((d[..., 0]*s, d[..., 1]*s, np.cos(a)), -1)


def project(rays, lens):
    f, k, cx, cy = lens
    side = np.hypot(rays[..., 0], rays[..., 1])
    a = np.arctan2(side, rays[..., 2])
    s = np.where(side > 1e-9, f*(a+k*a**3)/np.maximum(side, 1e-9), f/np.maximum(rays[..., 2], 1e-9))
    return np.stack((cx+rays[..., 0]*s, cy+rays[..., 1]*s), -1)


def move(rays, rotation, shift, pitch):
    """Rays of camera 5 to rays of the other camera.

    Below the horizon a ray ends on the floor, so the camera position matters.
    Above it the picture is far away and only the rotation matters. Both rules
    agree on the horizon. shift is in camera heights.
    """
    down = np.array([0., math.cos(pitch), math.sin(pitch)])
    floor = np.maximum(rays.dot(down), 0.)[..., None]
    return (rays+floor*np.asarray(shift)).dot(cv2.Rodrigues(np.asarray(rotation, np.float64))[0].T)


class View:
    """Turns one frame of this car into the frame camera 5 would have given."""
    def __init__(self, car, size):
        w, h = size
        self.shape = (h, w, 3)
        lens = car["lens"]
        dx, dy = car["center_shift_px"]
        pitch = car["pitch_rad"]
        grid = np.stack(np.meshgrid(np.arange(w), np.arange(h)), -1)
        down = np.array([0., math.cos(pitch), math.sin(pitch)])
        rays = move(unproject(grid, lens), car["rotation_rad"], car["height_ratio"]*down, pitch)
        seen = project(rays, (lens[0], lens[1], lens[2]+dx, lens[3]+dy)).astype(np.float32)
        if not np.isfinite(seen).all():
            raise ValueError("jet5_camera.json: góc nhìn không hợp lệ")
        x, y = seen[..., 0], seen[..., 1]
        self.inside = (x >= -.5) & (y >= -.5) & (x <= w-.5) & (y <= h-.5)
        self.maps = cv2.convertMaps(x, y, cv2.CV_16SC2)
        self.gain = gain_map(car["color"], size)
        flat = np.ptp(self.gain.reshape(-1, 3), axis=0).max() < .02
        self.lut = None
        if flat:
            steps = np.arange(256, dtype=np.float32)[:, None]*self.gain.reshape(-1, 3).mean(0)
            self.lut = np.clip(np.rint(steps), 0, 255).astype(np.uint8).reshape(256, 1, 3)

    def warp(self, frame):
        # The rim this camera cannot see repeats the nearest pixel: black would
        # look like road.
        return cv2.remap(frame, self.maps[0], self.maps[1], cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_REPLICATE)

    def __call__(self, frame):
        if frame is None or frame.shape != self.shape:
            raise RuntimeError("Khung hình camera khác cỡ đã căn: {}".format(getattr(frame, "shape", None)))
        frame = self.warp(frame)
        if self.lut is not None:
            return cv2.LUT(frame, self.lut)
        return cv2.multiply(frame, self.gain, dtype=cv2.CV_8U)


def gain_map(color, size):
    w, h = size
    x, y = np.meshgrid(np.arange(w), np.arange(h))
    r2 = ((x-w/2.)**2+(y-h/2.)**2)/((w/2.)**2+(h/2.)**2)
    log = np.asarray(color["log_gain"])+r2[..., None]*np.asarray(color["log_edge"])
    return np.clip(np.exp(log), .5, 2.).astype(np.float32)


def load_config(path=CONFIG):
    if not Path(path).is_file():
        raise RuntimeError("Thiếu {}. Làm theo docs/jet5-camera/README.md.".format(path))
    config = json.loads(Path(path).read_text(encoding="utf-8"))
    if config.get("schema") != SCHEMA:
        raise RuntimeError("jet5_camera.json sai phiên bản")
    return config


def for_this_car(config, serial):
    """(pipeline, view) for this car; (None, None) on jetracer-5 itself."""
    if serial == config["source"]["serial"]:
        return None, None
    car = config["cars"].get(serial)
    if car is None:
        raise RuntimeError(
            "Xe này (seri {}) chưa căn camera theo xe 5. Chụp và căn theo docs/jet5-camera/README.md, "
            "không chạy AUTO bằng ảnh chưa căn.".format(serial))
    return config["source"]["pipeline"], View(car, tuple(config["source"]["size"]))


def make_camera_class(base, config, serial):
    pipeline, view = for_this_car(config, serial)
    if view is None:
        print("Camera: đang ở xe 5, giữ nguyên ảnh gốc")
        return base
    # Without these two hooks the correction would be skipped without a word.
    for hook in ("_gst_str", "_read"):
        if not callable(getattr(base, hook, None)):
            raise RuntimeError("jetcam trên xe này không có {}; không áp được góc nhìn xe 5".format(hook))
    size = tuple(config["source"]["size"])

    class Jet5ViewCamera(base):
        def __init__(self, *args, **kwargs):
            if (kwargs.get("width"), kwargs.get("height")) != size:
                raise RuntimeError("Camera phải mở ở {}x{}".format(*size))
            super().__init__(*args, **kwargs)
            blank = np.zeros((size[1], size[0], 3), np.uint8)
            start = time.perf_counter()
            for _ in range(10):
                view(blank)
            print("Camera: ảnh đã nắn theo xe 5 ({:.1f} ms mỗi khung, thiếu {:.1f}% rìa ảnh)".format(
                (time.perf_counter()-start)*100., 100.*(1.-view.inside.mean())))

        def _gst_str(self, *args, **kwargs):
            return pipeline

        def _read(self):
            return view(super()._read())

    return Jet5ViewCamera


def camera_class():
    """The class the notebook uses in place of jetcam's CSICamera."""
    from jetcam.csi_camera import CSICamera
    return make_camera_class(CSICamera, load_config(), car_serial())
