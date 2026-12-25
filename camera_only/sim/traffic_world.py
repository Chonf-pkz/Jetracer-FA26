"""Physical traffic fixtures and independent scoring for continuous trials."""
import math
import numpy as np
from .course import World, direction, HALF, TURNS
from .scene import LENS, footprint

from runtime.jet5_policy import BAN_POS, LIGHT, STOP, project


class TrafficWorld(World):
    """Signalized even-numbered junctions. Stop events use front bumper crossings."""
    def spawn(self, trial, conflict=False):
        super().spawn(trial)
        rng = np.random.default_rng(trial.seed+71000)
        self.controls = {}
        self.violations = []
        self.conflict = conflict
        self.stop_checks = []
        self.banned_crossings = []
        for i in range(1,len(self.centers),2):
            center,h = self.centers[i],self.headings[i]
            f,r = direction(h), direction(h+HALF)
            choices = [k for k in TURNS if k!=self.labels[i]]
            banned = self.labels[i] if conflict and i==1 else str(rng.choice(choices))
            x,y = BAN_POS[banned]
            self.scenery.sign(center+x*f+y*r,h,'no_entry')
            # A post-mounted lamp faces the approaching vehicle. The phase
            # changes the lens only, never the geometry or object identities.
            x,y,z = LIGHT
            xy = center+x*f+y*r
            self.scenery.box('Signal post',(*xy,.136),(.015,.015,.272),(99,100,99),h,solid=True)
            self.scenery.box('Housing',(*xy,z),(.032,.065,.065),(25,25,27),h)
            origin = np.r_[xy-.017*f,z]
            self.scenery.disk('Traffic lens',origin,np.r_[r,0.],.0225,LENS['red'])
            self.controls[i] = dict(face=len(self.scenery.faces)-1,ban=banned,
                                    offset=float(rng.uniform(0,24)),crossed=False)
        self.camera.prepare_faces()

    def phase(self, i, seconds):
        tick = (seconds+self.controls[i]['offset'])%24
        return 'red' if tick<12 else 'dark' if tick<14 else 'green'

    def image(self):
        for i,ctl in self.controls.items():
            self.camera.phase_colors['green'][ctl['face']] = LENS[self.phase(i,self.t)]
        return super().image()

    def front(self):
        return footprint(self.xy,self.yaw,.215,.035,.18)

    def step(self,steer,gas):
        prev = self.front()
        old_xy = self.xy.copy()
        t0 = self.t
        super().step(steer,gas)
        for i,ctl in self.controls.items():
            center,h = self.centers[i],self.headings[i]
            f,r = direction(h),direction(h+HALF)
            old = ((prev-center)@f).max()+STOP
            new = ((self.front()-center)@f).max()+STOP
            if not ctl['crossed'] and old<0<=new and abs((self.xy-center)@r)<.25:
                at = t0+(self.t-t0)*(-old)/(new-old)
                phase = self.phase(i,at)
                ctl['crossed'] = True
                self.stop_checks.append([i,phase,round(at,3)])
                if phase!='green':
                    self.violations.append([i,phase])
            yaw = h+TURNS[ctl['ban']]*HALF
            if ((old_xy-center)@direction(yaw)<.38<=(self.xy-center)@direction(yaw)
                    and abs((self.xy-center)@direction(yaw+HALF))<.23):
                self.banned_crossings.append(i)
        if self.violations or self.banned_crossings:
            self.reason = 'traffic_violation'
        elif self.reason=='timeout' and self.steps<900:
            self.reason='running'
