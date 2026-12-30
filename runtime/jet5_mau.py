"""Overlay for the car at 192.168.137.220: colour of camera 5 and a green that may move.

Two things, both only inside the notebook which calls install():
1. its lens has no shading table, so the picture turns pink towards the edges
   (red/green 1.3 there, 1.0 on camera 5). Each frame gets a fixed gain map
   fitted from recordings of both cars; G, R and B keep the brightness.
2. the light gate releases only on a green where the red was. When the car is
   moved while holding, the same lamp shows up elsewhere. After MOVED_S without
   it the gate follows a red at a new place, and takes a green there if no red
   is in sight.
Nothing is written to the car. Python 3.6, no motor access.
"""
import json
from pathlib import Path

import cv2
import numpy as np

from .jet5_light_v11 import LightGate


CONFIG = Path(__file__).with_name("jet5_mau.json")
MOVED_S = 1.0        # The stopping red must be gone this long.
SIZE_RATIO = .6      # A much smaller green belongs to a farther junction.
CENTRE_PX = 200      # Half width around the middle for such a green.


def gain_map(config, width=640, height=360):
    """Per pixel B, G, R gain."""
    x, y = np.meshgrid(np.arange(width), np.arange(height))
    u = (x-width/2.)/(width/2.)
    v = (y-height/2.)/(height/2.)
    basis = np.stack((u**0, u, v, u*u, v*v, u*v, u**4, v**4, u*u*v*v, u**3, u*u*v), -1)
    red = np.clip(np.exp(basis.dot(config["r"])), .85, 1.5)
    blue = np.clip(np.exp(basis.dot(config["b"])), .85, 1.25)
    keep = .299*red+.587+.114*blue
    return np.stack((keep/blue, keep, keep/red), -1).astype(np.float32)


def relax_green(gate=LightGate):
    """Patch the gate once. V11 to V13 all choose their lamp through it."""
    if getattr(gate, "_moved_green", False):
        return
    choose = gate._choose

    def _choose(self, lamps):
        chosen = choose(self, lamps)
        if self.state != "hold" or self.lit is None:
            self.beside = []
            return chosen
        old, cfg = self.lit, self.cfg
        if chosen is not None:
            if chosen.color == "red":
                # A green seen together with our red is some other lamp.
                self.beside = getattr(self, "beside", [])[-20:] + [p for p in lamps if p.color == "green"]
            return chosen
        if self.lit_seen is None or self.last-self.lit_seen < MOVED_S:
            return None
        near = [p for p in lamps if p.h >= max(cfg["lamp_min_px"], SIZE_RATIO*old.h) and abs(p.x-320) <= CENTRE_PX]
        reds = [p for p in near if p.color == "red"]
        if reds:
            # Follow the red to its new place. This can only keep the car held.
            return max(reds, key=lambda p: p.h)
        edge = 2*cfg["lamp_margin_px"]
        # It left through an edge: the car rolled under it, nobody moved it.
        if old.y-old.h/2. <= edge or old.x+old.w/2. >= 640-edge or any(p.color == "red" for p in lamps):
            return None
        greens = [p for p in near if p.color == "green"
                  and not any(abs(p.x-q.x) < 30 and abs(p.y-q.y) < 30 for q in getattr(self, "beside", []))]
        return max(greens, key=lambda p: p.h) if greens else None

    gate._choose = _choose
    gate._moved_green = True


def make_camera_class(base, config):
    # Without this hook the correction would be skipped without a word.
    if not callable(getattr(base, "_read", None)):
        raise RuntimeError("jetcam trên xe này không có _read; không bù màu được")

    class Jet5TintCamera(base):
        def __init__(self, *args, **kwargs):
            self._gain = gain_map(config, kwargs.get("width", 640), kwargs.get("height", 360))
            super().__init__(*args, **kwargs)
            print("Camera: đã bù ám hồng cho xe 192.168.137.220; đèn xanh nhận cả khi xe bị xê dịch")

        def _read(self):
            return cv2.multiply(super()._read(), self._gain, dtype=cv2.CV_8U)

    return Jet5TintCamera


def camera_class():
    """The class the notebook uses in place of jetcam's CSICamera."""
    from jetcam.csi_camera import CSICamera
    relax_green()
    return make_camera_class(CSICamera, json.loads(CONFIG.read_text(encoding="utf-8")))
