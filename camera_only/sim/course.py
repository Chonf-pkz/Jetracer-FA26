"""Continuous Smart City trials. No state resets between junctions."""
import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from .layout import Layout, load_config
from .render import Camera, material_texture
from .scene import Scene, direction, footprint

HALF = math.pi/2
TURNS = {'straight':0, 'right':1, 'left':-1}
RADIUS = .446
HERE = Path(__file__).parent
BASE = HERE/'runs/jet5-reverse-03/policy.json'


def grid_layout(spacing, n=7):
    # Stress fixture: repeat the 40 cm interior junctions, without a divider.
    scale = 180
    side = round((n+1)*spacing*scale)
    road = np.zeros((side,side), np.uint8)
    for i in range(1,n+1):
        c = round(i*spacing*scale)
        d = round(.20*scale)
        road[c-d:c+d,:] = road[:,c-d:c+d] = 1
    rgb = np.empty((side,side,3),np.uint8)
    rgb[:] = (68,77,84)
    rgb[cv2.dilate(road,np.ones((19,19),np.uint8))>0] = 255
    rgb[road>0] = 0
    for i in range(1,n+1):
        for j in range(1,n+1):
            a,b = np.rint(np.array([i,j])*spacing*scale).astype(int)
            for s in [-1,1]:
                k = round(s*.53*scale)
                for l in (-27,-9,9,27):
                    rgb[a+l-3:a+l+4,b+k-21:b+k+21] = 255
                    rgb[a+k-21:a+k+21,b+l-3:b+l+4] = 255
    return Layout(side/scale, side/scale, scale, rgb, road.astype(bool),
                  cv2.distanceTransform(1-road,cv2.DIST_L2,5), np.zeros_like(road,bool),
                  {},0,.001)


@dataclass
class Trial:
    seed: int
    track: str
    effect: str = 'combined'


def course(layout, trial, rng):
    # Heading is measured clockwise in image/world coordinates (y south).
    if trial.track=='svg':
        a,b = (np.array(layout.junctions[k]) for k in ('A','B'))
        if trial.seed%2:
            a,b = b,a
        forward = 0. if b[0]>a[0] else math.pi
        first = 'right' if (trial.seed//2)%2 else 'left'
        heading = forward-TURNS[first]*HALF
        return [a,b], heading, [first,str(rng.choice(list(TURNS)))], .80, .675
    spacing = float(trial.track)
    h = (trial.seed%4)*HALF
    # Avoid revisiting a junction, overlapping the start, or going outside the board.
    while True:
        turns = [str(s) for s in rng.choice(list(TURNS),4)]
        if turns[0]=='straight' or turns.count('straight')>1:
            continue
        point = np.array([4.,4.])
        locs = [point-direction(h),point]
        yaw = h
        for turn in turns:
            yaw += TURNS[turn]*HALF
            locs.append(locs[-1]+direction(yaw))
        if len(set(map(tuple,np.rint(locs))))==6 and np.min(locs)>.5 and np.max(locs)<7.5:
            return [p*spacing for p in locs[1:-1]],h,turns,1.17,.72


class World:
    def __init__(self, track):
        self.track = track
        self.cfg = load_config()
        self.layout = Layout.load(self.cfg) if track=='svg' else grid_layout(float(track))
        self.cam = dict(self.cfg['camera'],width=320,height=180)
        self.vehicle = self.cfg['vehicle']
        self.texture = None
        self.sc = self.layout.scale

    def spawn(self, trial):
        assert trial.track==self.track
        self.trial = trial
        rng = np.random.default_rng(trial.seed)
        self.centers,h,self.labels,self.start_dist,self.after = course(self.layout,trial,rng)
        self.start_yaw = h
        self.start = self.centers[0]-direction(h)*self.start_dist
        self.scenery = Scene(self.layout,self.cfg,dict(approach='east'),trial.seed)
        self.signs = []
        self.headings = []
        for i,(point,label) in enumerate(zip(self.centers,self.labels)):
            self.headings.append(h)
            # Close to the first bend on the real SVG. Later signs become
            # visible on the right of the approach immediately after a turn.
            short = self.track=='svg' and i==0
            offset = rng.uniform(.248,.265) if short else rng.uniform(.49,.65)
            side = rng.uniform(.247,.27) if short else rng.uniform(.265,.338)
            pos = point-offset*direction(h)+side*direction(h+HALF)
            self.signs.append(pos)
            self.scenery.sign(pos,h,label)
            h += TURNS[label]*HALF
        self.finish = point+direction(h)*self.after
        self.end_yaw = h
        self.xy = self.start+direction(self.start_yaw+HALF)*rng.uniform(-.014,.014)
        self.yaw = self.start_yaw+np.deg2rad(rng.uniform(-2.,2.))
        self.speed = self.angle = self.delay = self.t = 0.
        self.reverse_m = 0.
        skew = rng.choice([-1,1])*rng.uniform(.9,2.4)
        self.bias = np.deg2rad(skew) if trial.effect in ('bias','combined') else 0.
        self.slip = trial.effect in ('slip','combined')
        self.grip_loss = rng.uniform(.07,.17)*self.slip
        self.slide = np.deg2rad(rng.uniform(2.,5.))*self.slip
        self.slip_phase = rng.uniform(0.,math.tau)
        self.glare = trial.effect in ('glare','combined')
        self.strength = rng.uniform(.48,.78)*self.glare
        self.sun = np.array([rng.uniform(.39,.74),rng.uniform(.48,.79)])
        self.gain = rng.uniform(.91,1.08)
        self.camera = Camera(self.layout,self.cam,self.scenery,texture=self.texture)
        self.texture = self.camera.texture
        self.patches = {}
        self.path = [self.xy.copy()]
        self.contacts = self.collisions = 0
        self.rear_blocked = False
        self.count = self.crossed = 0
        self.reason = 'running'
        self.line = False
        self.steps = 0
        self.peak = 0.
        self.err = 0.
        # Include the straight backing envelope before the first junction.
        self.reference = path_points(self.start-.6*direction(self.start_yaw),
                                     self.start_yaw,self.centers,self.labels,self.finish)
        self.sign_log = []

    def illuminate(self, rgb):
        h,w = rgb.shape[:2]
        if (h,w) not in self.patches:
            y,x = np.ogrid[:h,:w]
            x,y = x.astype(np.float32)/w,y.astype(np.float32)/h
            alpha = self.strength*np.exp(-((x-self.sun[0])/.205)**2-((y-self.sun[1])/.175)**2)
            self.patches[(h,w)] = (np.repeat(((1-alpha)*self.gain)[:,:,None],3,2),
                                   np.repeat((alpha*255)[:,:,None],3,2))
        mult,add = self.patches[h,w]
        return cv2.add(cv2.multiply(rgb,mult,dtype=cv2.CV_32F),add,dtype=cv2.CV_8U)

    def image(self):
        return self.illuminate(self.camera.render(self.xy,self.yaw,'green'))

    def rear_clear(self):
        rear = footprint(self.xy,self.yaw,.215,.15,.19)
        return not (self.scenery.collision(rear) or any(self.layout.contact(rear,True)))

    def step(self, steer, gas):
        v = self.vehicle
        if gas<0 and not self.rear_clear():
            gas = 0.
            self.rear_blocked = True
        self.steps += 1
        dt = self.cfg['dt_s']/self.cfg['physics_substeps']
        target = self.delay*math.atan(v['wheelbase_m']/v['min_radius_m'])+self.bias
        self.delay = min(1.,max(-1.,steer))
        # Wheel angle, drive lag and heading are continuous across every gate.
        for _ in range(self.cfg['physics_substeps']):
            self.angle += (target-self.angle)*-math.expm1(-dt/v['steering_tau_s'])
            self.speed += (gas*v['speed_limit_mps']-self.speed)*-math.expm1(-dt/v['motor_tau_s'])
            loss = max(0.,math.sin(3.1*self.t+self.slip_phase))**2
            ds = dt*self.speed*(1-self.grip_loss*loss)
            yaw_step = ds*math.tan(self.angle)/v['wheelbase_m']*(1-.6*self.grip_loss*loss)
            drift = -self.slide*loss*math.tanh(5*self.angle)
            self.xy += ds*direction(self.yaw+.5*yaw_step+drift)
            self.path.append(self.xy.copy())
            self.reverse_m += max(0.,-ds)
            self.yaw += yaw_step
            self.t += dt
            corners = footprint(self.xy,self.yaw,v['front_m'],v['rear_m'],v['width_m'])
            line,out = self.layout.contact(corners,True)
            if line and not self.line:
                self.contacts += 1
            self.line = line
            if out or self.scenery.collision(corners):
                self.collisions += 1
                self.reason = 'collision'
                return
        # The following truth is for scoring only. No pose or route fed to policy.
        errors = self.reference-self.xy
        dist = math.sqrt(np.min(np.einsum('ij,ij->i',errors,errors)))
        self.peak = max(self.peak,dist)
        self.err += dist**2
        if self.crossed < len(self.centers):
            i = self.crossed
            diff = self.xy-self.centers[i]
            heading = self.headings[i]+TURNS[self.labels[i]]*HALF
            if diff@direction(heading) >= .47 and abs(diff@direction(heading+HALF))<.16:
                self.crossed += 1
        if dist>.28:
            self.reason = 'off_route'
        elif self.crossed==len(self.centers) and np.linalg.norm(self.finish-self.xy)<.082 and math.cos(self.end_yaw-self.yaw)>.9:
            self.reason = 'completed'
        elif self.steps>=510:
            self.reason = 'timeout'


def path_points(start,yaw,centers,turns,finish):
    parts = []
    for center,turn in zip(centers,turns):
        s = TURNS[turn]
        end = center-direction(yaw)*(RADIUS if s else 0.)
        parts.append(np.linspace(start,end,100))
        start = end
        if s:
            theta = np.linspace(0, HALF,60)[:,None]
            arc = end+RADIUS*(np.sin(theta)*direction(yaw)+s*(1-np.cos(theta))*direction(yaw+HALF))
            parts.append(arc)
            start = arc[-1]
            yaw += s*HALF
    parts.append(np.linspace(start,finish,80))
    return np.vstack(parts)
