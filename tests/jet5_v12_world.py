"""Closed loop for V12: a drawn course, the fitted lens and a kinematic car.

Everything on the way from pixels to steering is the real V12 code. The floor,
walls, car and motor are models, so passing here is not proof on the car.
"""
import math

import cv2
import numpy as np

from runtime.controller import AdaptiveDriveController, SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.jet5_corner_v12 import TopView
from runtime.jet5_lane_v12 import Jet5LaneAssistV12, load_config, CONFIG
from runtime.jet5_turn_v12 import Geometry, Place, Pose


CFG = load_config(CONFIG)
ROW = 163.
WHITE, YELLOW, RED = (228, 228, 228), (15, 195, 215), (55, 55, 190)


class World:
    """Frame of jet5_turn_v12: inside corner at (0, 0), turn towards +x."""
    def __init__(self, place, side=1, ban=False, post=None):
        self.place, self.side = place, side
        self.view = TopView(CFG)
        self.floor = []
        w, a, t = place.road, place.arm, .05

        def rect(x0, x1, y0, y1, color=WHITE):
            self.floor.append((color, x0, x1, y0, y1))
        # Near and far island of the turn side, tape outside the clear road.
        rect(0, t, -4, 0), rect(0, 1.55, -t, 0)
        if place.tee:
            rect(-4, 4, a, a+t), rect(-4, 4, a+t, a+.3, RED)
            rect(-w-t, -w, -4, 0), rect(-4, -w, -t, 0)
            for k in range(-8, 9):
                rect(.27*k, .27*k+.09, .285, .315, YELLOW)
        else:
            rect(0, t, a, a+1.55), rect(0, 1.55, a, a+t)
            if w > .5:
                rect(-w-t, -w, -4, 5), rect(-w-.3, -w-t, -4, 5, RED)
                for k in range(-14, 12):
                    rect(-.5*w-.015, -.5*w+.015, .27*k, .27*k+.09, YELLOW)
            else:
                rect(-w-t, -w, -4, 0), rect(-1.9, -w, -t, 0)
                rect(-w-t, -w, a, a+1.55), rect(-1.9, -w, a, a+t)
        self.ban = (.09, a+.10) if ban else None
        rng = np.random.RandomState(4)
        self.wall = [(rng.uniform(-math.pi, math.pi), rng.uniform(.03, .32), rng.uniform(.03, .10),
                      rng.uniform(.02, .06), int(rng.uniform(60, 235))) for _ in range(150)]

    def _pixel(self, right, up, ahead):
        """up is measured from the floor."""
        c, a = CFG, self.view.pitch(ROW)
        y = c["lens_height_m"]-np.asarray(up, float)
        z = np.asarray(ahead, float)
        depth = z*math.cos(a)+y*math.sin(a)
        u, v = np.asarray(right, float)/depth, (y*math.cos(a)-z*math.sin(a))/depth
        bend = 1.+c["lens_k1"]*np.minimum(1.3, u*u+v*v)
        return np.stack((320.+c["lens_focal"]*u*bend, c["lens_center_y"]+c["lens_focal"]*v*bend), -1)

    def frame(self, pose):
        cam = pose.x+.17*math.sin(pose.psi), pose.y+.17*math.cos(pose.psi)
        s, c = math.sin(pose.psi), math.cos(pose.psi)
        image = np.full((360, 640, 3), 68, np.uint8)
        image[:int(ROW)+11] = (172, 176, 176)
        for bearing, up, wide, high, grey in self.wall:
            b = (bearing-pose.psi+math.pi) % (2*math.pi)-math.pi
            if abs(b) < .9:
                p = self._pixel([9*math.tan(b-wide/2), 9*math.tan(b+wide/2)], [9*up+.3, 9*(up+high)+.3], [9, 9])
                p = np.clip(p, -2000, 2000).astype(int)
                cv2.rectangle(image, tuple(map(int, p[0])), tuple(map(int, p[1])), (grey,)*3, -1)
        for color, x0, x1, y0, y1 in self.floor:
            for i in range(max(1, int((x1-x0)/.12))):
                n = max(1, int((x1-x0)/.12))
                xa, xb = x0+(x1-x0)*i/n, x0+(x1-x0)*(i+1)/n
                m = max(1, int((y1-y0)/.12))
                for j in range(m):
                    ya, yb = y0+(y1-y0)*j/m, y0+(y1-y0)*(j+1)/m
                    px = np.array([xa, xb, xb, xa])-cam[0]
                    py = np.array([ya, ya, yb, yb])-cam[1]
                    right, ahead = px*c-py*s, px*s+py*c
                    if ahead.min() < .12 or ahead.max() > 5.5 or abs(right).min() > 2.2*ahead.max():
                        continue
                    q = np.round(4*self._pixel(right, 0*right, ahead)).astype(np.int32)
                    cv2.fillPoly(image, [np.clip(q, -20000, 20000)], color, cv2.LINE_AA, 2)
        if self.side < 0:
            image = image[:, ::-1].copy()
        if self.ban:
            px, py = self.ban[0]-cam[0], self.ban[1]-cam[1]
            right, ahead = px*c-py*s, px*s+py*c
            if ahead > .15:
                h = CFG["sign_px_m"]/ahead
                x, y = self._pixel(right, .125, ahead)
                x = x if self.side > 0 else 639-x
                cv2.ellipse(image, (int(x), int(y)), (int(h/2), int(h/2)), 0, 0, 360, (45, 45, 205), -1, cv2.LINE_AA)
                cv2.rectangle(image, (int(x-.40*h), int(y-.09*h)), (int(x+.40*h), int(y+.09*h)), WHITE, -1)
        noise = np.random.RandomState(int(1e4*abs(pose.y)) % 9999).randint(-5, 6, image.shape)
        return np.clip(image.astype(int)+noise, 0, 255).astype(np.uint8)


def drive(world, pose, order=None, cfg=None, seconds=45., speed=.10, radius=1., reverse_works=True, hook=None):
    """Run until the turn is complete or the assist stops."""
    assist = Jet5LaneAssistV12(True, dict(CFG, **(cfg or {})))
    wheels = AdaptiveDriveController(min_throttle=.10, max_throttle=.12, **SPEEDTRACK_CONTROLLER_OPTIONS)
    side, t, v, dt, path, modes, gears = world.side, 0., speed, .055, [], [], []
    begun = False
    while t < seconds:
        t += dt
        assist.observe(world.frame(pose), t)
        guide = assist.signs
        if order and not guide.order and not begun:
            guide._give_order(order, "arrow", t, 40)
            guide.order_seen = t
        if order and not begun:
            guide.order_seen = t
        steer = side*wheels.update(0., dt=dt, steering_assist=assist).steering
        if hook:
            hook(t, assist, pose)
        gear = assist.gear
        gears.append(gear)
        if guide.driver is not None:
            begun = True
            if not modes or modes[-1] != guide.driver.mode:
                modes.append(guide.driver.mode)
        if assist.stop_reason or begun and guide.driver is None and pose.psi > 1.2:
            break
        target = {1: speed, 0: 0., -1: -2.*speed*reverse_works}[gear]
        rate = speed**2/.06 if v > 0 else (2*speed)**2/.10
        v += max(-rate*dt, min(rate*dt, target-v)) if gear == 0 or v*target < 0 else .35*(target-v)
        base = CFG["turn_radius_m"] if v >= 0 else CFG["reverse_radius_m"]
        curve = math.tan(math.radians(19.*steer/.8))/math.tan(math.radians(19.))/(base*radius)
        psi = pose.psi+v*dt*curve
        pose = Pose(pose.x+v*dt*math.sin(psi), pose.y+v*dt*math.cos(psi), psi)
        path.append(pose)
    tyres = Geometry(dict(CFG, car_width_m=.17, car_front_m=.165, car_rear_m=.01))
    clear = tyres.clearance(*np.array(path).T, place=world.place)
    return dict(assist=assist, path=path, modes=modes, gears=gears, stop=assist.stop_reason,
                clearance=float(clear.min()), end=pose, seconds=t, done=begun and not assist.stop_reason)


CROSS, OUTER, TEE = Place(.40, .40, False), Place(.60, .40, False), Place(.40, .60, True)
