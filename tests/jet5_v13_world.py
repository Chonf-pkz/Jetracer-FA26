"""Closed loop for V13 on the drawn course of jet5_v12_world.py.

New here: a sign with a place, seen only while it is in the picture, which may
appear late, and the V12 or the V13 assist as driver. Still only a model.
"""
import math

import numpy as np

from jet5_v12_world import CFG, CROSS, OUTER, TEE, World as _World  # noqa: F401
from runtime.controller import AdaptiveDriveController, SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.jet5_lane_v12 import Jet5LaneAssistV12
from runtime.jet5_lane_v13 import Jet5LaneAssistV13, load_config
from runtime.jet5_turn_v12 import Geometry, Pose


SEARCH = load_config()


class World(_World):
    """Same course, without the floor that is too far away to matter."""
    def __init__(self, *args, **kwargs):
        _World.__init__(self, *args, **kwargs)
        cut = [(c, max(x0, -1.6), min(x1, 1.6), max(y0, -1.9), min(y1, 1.7))
               for c, x0, x1, y0, y1 in self.floor]
        self.floor = [f for f in cut if f[1] < f[2] and f[3] < f[4]]


def drive(world, pose, version=13, sign=(-.05, .10), order_y=-9., seconds=45., speed=.10, radius=1.,
          search=None, blind=None, no_width=False, hook=None, blank_yaw=False):
    """sign: (x, y) on the floor. order_y: the arrow is first read there.

    blind(pose) True hides every floor mark, no_width forgets the road width.
    """
    assist = (Jet5LaneAssistV12(True, dict(CFG)) if version == 12 else
              Jet5LaneAssistV13(True, dict(CFG), search=dict(SEARCH, **(search or {}))))
    wheels = AdaptiveDriveController(min_throttle=.10, max_throttle=.12, **SPEEDTRACK_CONTROLLER_OPTIONS)
    if no_width:
        assist.center.update = lambda *a, **k: None    # As in the runs with no_horizon.
    side, t, v, dt, path, modes, gears = world.side, 0., speed, .055, [], [], []
    begun, name = False, "right" if world.side > 0 else "left"
    while t < seconds:
        t += dt
        frame = world.frame(pose)
        if blind is not None and blind(pose):
            frame[175:] = 68
        guide = assist.signs
        assist.observe(frame, t)
        s, c = math.sin(pose.psi), math.cos(pose.psi)
        dx, dy = sign[0]-pose.x-.17*s, sign[1]-pose.y-.17*c
        ahead, right = dx*s+dy*c, dx*c-dy*s
        read = pose.y >= order_y and (order_y > -9. or ahead > .20 and abs(math.atan2(right, ahead)) < .60)
        ahead = max(.25, ahead)
        look = getattr(guide, "look", None)
        if read and guide.driver is None and look is None and not assist.stop_reason and not begun:
            guide._give_order(name, "arrow", t, 31./ahead)
            guide.sign_z = ahead
        steer = side*wheels.update(0., dt=dt, steering_assist=assist).steering
        if hook:
            hook(t, assist, pose)
        gear = assist.gear
        gears.append(gear)
        mode = guide.driver.mode if guide.driver is not None else "look_"+look.mode if look else ""
        if mode and (not modes or modes[-1] != mode):
            modes.append(mode)
        begun = begun or guide.driver is not None
        if assist.stop_reason or guide.driver is None and look is None and pose.psi > 1.2 or pose.y > .9:
            break
        target = {1: speed, 0: 0., -1: -2.*speed}[gear]
        rate = speed**2/.06 if v > 0 else (2*speed)**2/.10
        v += max(-rate*dt, min(rate*dt, target-v)) if gear == 0 or v*target < 0 else .35*(target-v)
        base = CFG["turn_radius_m"] if v >= 0 else CFG["reverse_radius_m"]
        curve = math.tan(math.radians(19.*steer/.8))/math.tan(math.radians(19.))/(base*radius)
        psi = pose.psi+v*dt*curve
        pose = Pose(pose.x+v*dt*math.sin(psi), pose.y+v*dt*math.cos(psi), psi)
        path.append(pose)
    tyres = Geometry(dict(CFG, car_width_m=.17, car_front_m=.165, car_rear_m=.01))
    clear = tyres.clearance(*np.array(path).T, place=world.place)
    ys = np.array([p.y for p in path])
    return dict(assist=assist, modes=modes, gears=gears, stop=assist.stop_reason, path=path,
                clearance=float(clear.min()), end=pose, seconds=t, done=pose.psi > 1.2 and not assist.stop_reason,
                back=float(max(0., (np.maximum.accumulate(ys)-ys).max())))
