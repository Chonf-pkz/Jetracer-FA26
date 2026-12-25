"""Shared JetRacer 5 policy inference. RGB in, simulated actions out. No actuators."""
from collections import Counter
import math

import cv2
import numpy as np

HALF = math.pi/2
TURNS = {'straight':0, 'right':1, 'left':-1}
ARROWS = {'straight_only':'straight','turn_left_only':'left','turn_right_only':'right'}


def direction(yaw):
    return np.array((math.cos(yaw), math.sin(yaw)))


PULSES = (0, 1, 2, 4)
THROTTLE = .40
REST = 9


def observe(rgb):
    """Reject clipped disks and read the stem relative to the circular rim."""
    r,g,b = rgb.astype(np.int16).transpose(2,0,1)
    blue = (b>95) & (2*b>3*g) & (g>r+24)
    y,x = np.where(blue)
    if len(x)<25:
        return 'blind', None
    if x.max() >= rgb.shape[1]-2:
        return 'cropped', None
    (cx,cy), radius = cv2.minEnclosingCircle(np.column_stack([x,y]).astype(np.float32))
    # A tilted camera projects a complete rim as an ellipse. Allow modest
    # foreshortening, but still reject sparse pixels behind the panel.
    if (radius < 7 or x.min() > cx-.76*radius or x.max() < cx+.76*radius
            or len(x)<1.65*radius*radius):
        return 'partial', None
    v,u = np.ogrid[:rgb.shape[0],:rgb.shape[1]]
    stem = ((v>=cy) & (v<cy+.52*radius) & (abs(u-cx)<.64*radius)
            & (g>125) & (abs(g-r)<48))
    if stem.sum() < .049*radius*radius:
        return 'partial', None
    dx = (np.where(stem)[1].mean()-cx)/radius
    if .14 < abs(dx) < .21:
        return 'partial', None
    return 'readable', ('left' if dx>.17 else 'right' if dx<-.17 else 'straight')


# Forward/right meters from junction center, in the approaching car's axes.
BAN_POS = {'left':(.28,-.54),'straight':(.41,-.254),'right':(.28,.54)}
LIGHT = (.27,.25,.29)
STOP = .52


def project(relative, yaw_error, height):
    """Calibrated onboard projection of a roadside fixture, in RGB pixels."""
    x,y = relative
    c,s = math.cos(yaw_error),math.sin(yaw_error)
    x,y = c*x+s*y-.19,c*y-s*x
    c,s = math.cos(math.radians(6)),math.sin(math.radians(6))
    z = .17-height
    depth = max(.01,c*x+s*z)
    f = 160/math.tan(math.radians(39))
    return (159.5+f*y/depth,89.5+f*(c*z-s*x)/depth)


def arrow(rgb):
    # Local contrast compensates for additive white glare on a blue disk.
    r,g,b = rgb.astype(np.int16).transpose(2,0,1)
    # Relative chroma survives a locally white veil. The blue background
    # has a low green fraction compared with the blue road signs.
    chroma = b-r
    mask = ((chroma>22)&(b-g>.39*chroma)&(g-r>.32*chroma)&(b>100)).astype(np.uint8)
    n,labels,stats,_ = cv2.connectedComponentsWithStats(cv2.morphologyEx(
        mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8)))
    if n<2:
        return 'blind', None
    x,y,w,h,area = stats[1+np.argmax(stats[1:,4])]
    if area<57 or x<100 or h<12:
        return 'blind', None
    if x+w>=319:
        return 'cropped', None
    crop = rgb[y:y+h,x:x+w].copy()
    blue = mask[y:y+h,x:x+w].astype(bool)
    normalized = np.zeros_like(crop)
    normalized[blue] = (20,82,159)
    normalized[(~blue)&(crop[:,:,1]>140)] = (225,224,214)
    return observe(cv2.copyMakeBorder(normalized,3,3,3,3,cv2.BORDER_CONSTANT))


class Driver:
    def __init__(self, odom, weights, track, n):
        self.est = odom
        self.est.start()
        self.track = track
        self.weights = weights
        self.n = n
        self.i = 0
        self.yaw = self.est.yaw
        self.spacing = 1.966666667 if track=='svg' else float(track)
        self.center = self.est.xy+direction(self.yaw)*(.80 if track=='svg' else 1.17)
        self.turn = self.pending = None
        self.blocks = self.rest = self.back = self.hits = 0
        self.stalled = False
        self.readings = []

    def target(self):
        f,r = direction(self.yaw), direction(self.yaw+HALF)
        q = self.est.xy-self.center
        a,b = q@f,q@r
        side = TURNS.get(self.turn,0)
        if self.turn and (b*side if side else a)>.46:
            self.i += 1
            self.yaw += side*HALF
            self.center += direction(self.yaw)*self.spacing
            self.turn = self.pending = None
            self.hits = self.blocks = 0
            return self.target()
        return f,r,a,b,side

    def needs_image(self):
        _,_,a,b,side = self.target()
        return (self.i<self.n and not self.turn and (self.back<=3 and self.rest in (0, 1, 2, 8, 9)) and a>=-1.65
                and abs(self.est.yaw-self.yaw)<.38)

    def interpret_arrow(self, rgb):
        return arrow(rgb)

    def control(self, rgb, gains):
        look, lead, gain, cruise, bend, radius = gains
        f,r,a,b,side = self.target()
        # Retain a confirmed sign even if glare hides it at the final stop.
        if rgb is not None and (self.back or self.rest) and not self.turn:
            state,det = self.interpret_arrow(rgb)
            self.hits = (self.hits+1 if det==self.pending else 1) if det else 0
            self.pending = det
            if self.hits>=2:
                self.turn = det
                self.readings.append(dict(index=self.i,label=det,range_m=float(-a)))
                self.back = 0
                self.rest = REST
        if self.back:
            self.back -= 1
            if not self.back:
                self.rest = REST
            return 0.,-THROTTLE,'reverse'
        if self.rest:
            self.rest -= 1
            return 0.,0.,'brake'
        if rgb is not None and not self.turn and self.i<self.n:
            state,det = self.interpret_arrow(rgb)
            self.hits = (self.hits+1 if det==self.pending else 1) if det else 0
            self.pending = det
            if self.hits>=2:
                self.turn = det
                side = TURNS[det]
                self.readings.append(dict(index=self.i,label=det,range_m=float(-a)))
            elif a>-(.82 if self.track=='svg' and self.i==0 else 1.17) or self.blocks:
                if abs(self.est.speed)<.008 and not det:
                    pulse = PULSES[int(np.argmax(self.weights['reverse_q'][state]))]
                    pulse = min(pulse,8-self.blocks)
                    if pulse<=0:
                        self.stalled = True
                    self.back = pulse*4
                    self.blocks += pulse
                return 0.,0.,'check'
        if self.i<self.n and not self.turn and a>-.76:
            if not self.rest and rgb is None and abs(self.est.speed)<.008:
                self.stalled = True
            return 0.,0.,'check'
        # Predict the pose at actuation, then pure pursuit on a filleted path.
        yaw = self.est.yaw
        step = lead*self.est.speed
        future = self.est.xy + step*direction(yaw)
        yaw += step*math.tan(self.est.angle)/.18
        forward = (future-self.center)@f
        right = (future-self.center)@r
        if side:
            angle = math.atan2(forward+radius,radius-side*right)
            arc = radius*HALF
            if forward < -radius:
                s = forward+radius
            elif side*right>radius:
                s = arc+side*right-radius
            else:
                s = radius*np.clip(angle,0,HALF)
            aim = s+look
            if aim<0:
                goal = self.center+f*(aim-radius)
            elif aim<arc:
                goal = self.center+radius*((math.sin(aim/radius)-1)*f+side*(1-math.cos(aim/radius))*r)
            else:
                goal = self.center+side*r*(radius+aim-arc)
        else:
            goal = self.center+(forward+look)*f
        rel = goal-future
        angle = math.atan2(.36*(rel@direction(yaw+HALF)),rel@rel)
        steer = min(1.,max(-1.,angle/self.weights['limit']))
        gas = bend if (side and a>-.77) or abs(steer)>.45 else cruise
        return steer,gas,self.turn or ('exit' if self.i>=self.n else 'approach')


def near(box, uv, tol):
    x,y,u,v = box['bbox']
    return abs(.5*(x+u)-uv[0])<tol and abs(.5*(y+v)-uv[1])<tol


def patch(rgb, uv, size=10):
    x,y = map(round,uv)
    if not (0<=x<320 and 0<=y<180):
        return np.zeros((1,1,3),np.int16)
    return rgb[max(y-size,0):y+size+1,max(x-size,0):x+size+1].astype(np.int16)


def color(rgb, uv):
    r,g,b = patch(rgb,uv,9).transpose(2,0,1)
    if ((r>145)&(r>3*g)&(r>3*b)).sum()>=4:
        return 'red'
    if ((g>145)&(g>1.65*r)&(g>2*b)).sum()>=4:
        return 'green'
    return 'dark'


def red_disk(rgb, uv):
    r,g,b = patch(rgb,uv,14).transpose(2,0,1)
    red = (r>110)&(r-g>50)&(r-b>50)
    # A red board border or a lamp does not have a horizontal white bar
    # enclosed from both above and below by red in the same columns.
    white = (g>143)&(b>138)&(abs(r-g)<55)
    enclosed = white & np.maximum.accumulate(red,axis=0) & np.maximum.accumulate(red[::-1],axis=0)[::-1]
    if np.count_nonzero(enclosed.any(axis=0))<3:
        return 0
    return int(red.sum())


class Fusion(Driver):
    """Map provides locations of signalized approaches, not colors or legal exits."""
    def __init__(self, odom, weights, track, n, nets):
        super().__init__(odom,weights,track,n)
        self.nets = nets
        self.lane_weight,self.turn_weight,self.min_score,self.approach = weights['fusion']
        self.junction = -1
        self.step_id = 0
        self.lane_value = 0.
        self.blend = 0.
        self.counts = Counter()
        self.events = []
        self.denied = False
        self.light = None
        self.ban = None

    def new_approach(self):
        self.junction = self.i
        self.light = self.ban = None
        self.bans = Counter()
        self.greens = 0
        self.arrow_source = None
        self.disagreements = 0
        self.last_detection = -99
        self.last_light = None
        self.saw_red = False
        self.confirmed = False
        self.last_boxes = []
        self.raw = []
        self.light_source = self.ban_source = None
        self.is_signal = self.i%2==1 and self.i<self.n
        self.waited = False
        self.last_inference = -99

    def request(self):
        f,r,a,b,_ = self.target()
        if self.junction!=self.i:
            self.new_approach()
        self.range = -a
        self.shift = -b
        self.read_arrow = self.needs_image()
        self.check = (self.is_signal and .69<self.range<1.62
                      and abs(self.est.yaw-self.yaw)<.35)
        self.run_lane = self.step_id%4==0 and not self.back and not self.rest and not self.waited
        return self.run_lane or self.read_arrow or self.check

    def fixture(self, pos, z):
        return project((self.range+pos[0],self.shift+pos[1]),self.est.yaw-self.yaw,z)

    def interpret_arrow(self,rgb):
        state, visual = arrow(rgb)
        candidates = [b for b in self.last_boxes if b['class'] in ARROWS
                      and b['score'] >= self.min_score and 145<b['bbox'][0]
                      and b['bbox'][2]<318 and b['bbox'][3]-b['bbox'][1]>14]
        if candidates and self.last_detection==self.step_id:
            label = ARROWS[candidates[0]['class']]
            if visual==label:
                self.arrow_source='yolo+shape'
                self.counts['arrow_agree']+=1
                return state,label
            if visual and self.disagreements<2:
                # Require fresh evidence before accepting an inconsistent sign.
                self.disagreements+=1
                self.counts['arrow_veto']+=1
                return 'partial',None
        if visual:
            self.arrow_source='shape'
            self.counts['arrow_fallback']+=1
        return state,visual

    def sense(self,rgb):
        if self.run_lane:
            self.lane_value=self.nets.lane(rgb)
            self.counts['mobilenet']+=1
        if not (self.read_arrow or self.check):
            return
        visual = arrow(rgb)[1] if self.read_arrow else None
        uv = self.fixture(LIGHT,LIGHT[2])
        lamp = color(rgb,uv) if self.check else None
        detect = ((visual is not None and self.disagreements<2) or
                  (self.check and (lamp!=self.last_light or self.last_detection<0 or
                   (not self.ban and self.step_id-self.last_detection>=5))))
        if detect:
            self.raw,self.last_boxes=self.nets.detect(rgb)
            self.last_detection=self.step_id
            self.counts['yolo']+=1
        if not self.check:
            return
        if lamp!=self.last_light:
            self.greens=0
            self.last_light=lamp
        if detect:
            hits = [b for b in self.last_boxes if b['class'].startswith('traffic_light_') and near(b,uv,11)]
            value = hits[0]['class'].split('_')[-1] if hits else None
            # The Jetson color filter runs only on proposed detector boxes.
            self.light_source='yolo+color' if value==lamp and value in ('red','green') else 'pixels'
            self.counts['signal_'+self.light_source]+=1
            if value=='red' and lamp=='green':
                self.last_light='red'
                lamp='red'
        self.light=lamp
        if lamp == 'red':
            self.saw_red = True
        self.greens = self.greens+1 if lamp=='green' else 0
        if self.ban is None:
            votes=[]
            for name,pos in BAN_POS.items():
                xy = self.fixture(pos,.108)
                red = red_disk(rgb,xy)
                if red<23:
                    continue
                supported = detect and any(b['class']=='no_entry' and near(b,xy,15)
                                            and b['score']>=.04 for b in self.raw)
                votes.append((red,name,supported))
            if votes:
                _,name,supported=max(votes)
                self.bans[name] += 2 if supported else 1
                if self.bans[name]>=2:
                    self.ban=name
                    self.ban_source='yolo+red' if supported else 'red_disk'
                    self.counts['ban_'+self.ban_source]+=1

    def act(self,rgb):
        if rgb is not None:
            self.sense(rgb)
        before = self.turn
        steer,gas,stage = super().control(rgb if self.read_arrow else None,self.weights['continuous'])
        if self.turn and not before:
            self.readings[-1].update(source=self.arrow_source)
        if self.check and self.confirmed and self.light!='green' and self.range>.735:
            self.confirmed=False
        if self.check and not self.confirmed and self.turn and not self.rest and not self.back and self.range<=self.approach:
            if self.ban==self.turn:
                if not self.denied:
                    self.events.append(dict(junction=self.i,event='veto',ban=self.ban,
                                            ban_source=self.ban_source,light=self.light))
                self.denied=True
                steer,gas,stage=0.,0.,'NO ENTRY'
            # An initially green simulated lamp may switch at the bumper.
            # With no countdown, wait for a red-to-green cycle before release.
            elif not self.saw_red or self.greens<(3 if self.light_source=='yolo+color' else 5) or self.ban is None:
                if not self.waited:
                    self.events.append(dict(junction=self.i,event='wait',light=self.light,ban=self.ban))
                self.waited=True
                self.counts['wait_steps']+=1
                steer,gas,stage=0.,0.,'WAIT '+str(self.light)
            else:
                self.waited=False
                self.confirmed=True
                self.events.append(dict(junction=self.i,event='release',light=self.light,
                                        source=self.light_source,ban=self.ban,ban_source=self.ban_source))
        self.blend=0.
        if gas>0:
            # Bounded residual around the map controller. Avoid large corrections
            # when the real-image steering regressor saturates on synthetic RGB.
            alpha = self.turn_weight if abs(steer)>.45 else self.lane_weight
            self.blend=alpha*max(-.4,min(.4,self.lane_value-steer))
            corrected = max(-1.,min(1.,steer+self.blend))
            self.counts['steer_changes']+=int(abs(corrected-steer)>1e-5)
            steer=corrected
        self.step_id+=1
        return steer,gas,stage
