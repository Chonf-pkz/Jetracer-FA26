"""Camera-only offline checks. Uses no motors, no ROS and no network."""
import argparse
import json
import math
from pathlib import Path
import sys
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'models'/'camera_v4'))
from lane_control_r5 import LaneController, GroundView

CFG=json.loads((Path(__file__).with_name('reference_ground.json')).read_text(encoding='utf-8-sig'))
CFG.pop('camera_intrinsics',None)
cv2.setNumThreads(1)


class Track:
    """Flat synthetic road. A textured ground is rendered under a calibrated camera."""
    def __init__(self,depth,kind='tee',texture=True):
        self.d=depth
        self.kind=kind
        self.scale=220
        self.tx=440
        self.ty=460
        m=self.mask=np.zeros((660,880),np.uint8)
        def segment(x0,y0,x1,y1):
            def xy(x,y):
                return round(self.tx+self.scale*x),round(self.ty-self.scale*y)
            cv2.line(m,xy(x0,y0), xy(x1,y1),1,3)
        for sign in (-1,1):
            if kind in ('tee','cross') or (kind=='elbow' and sign==1):
                segment(.30*sign,-.70,.30*sign,depth-.30)
                segment(.30*sign,depth-.30,1.96*sign,depth-.30)
            else:
                segment(.30*sign,-.70,.30*sign,depth+.30 if kind=='elbow' else 2.)
            if kind=='cross':
                segment(.30*sign,depth+.30,.30*sign,2.)
                segment(.30*sign,depth+.30,1.96*sign,depth+.30)
        if kind=='tee':
            segment(-1.96,depth+.30,1.96,depth+.30)
        if kind=='elbow':
            segment(-.30,depth+.30,1.96,depth+.30)
        if kind=='wall':
            segment(-1.96,depth+.30,1.96,depth+.30)
        f=self.texture=np.full_like(m,78)
        if texture:
            rng=np.random.RandomState(4)
            for u,v,c in rng.randint(0,6000,size=(3100,3)):
                cv2.circle(f,(int(u%880),int(v%660)),2,int(c%105+15),-1)
        view=GroundView(CFG)
        self.cam=np.diag([640.,480.,1.]) @ view.image
        self.floor=np.linalg.inv([[self.scale,0,self.tx],[0,-self.scale,self.ty],[0,0,1.]])
    def render(self,x,y,heading):
        c,s=math.cos(heading),math.sin(heading)
        H=self.cam @ np.array([[c,-s,-c*x+s*y],[s,c,-s*x-c*y],[0,0,1.]]) @ self.floor
        mask=cv2.warpPerspective(self.mask,H,(640,480),flags=cv2.INTER_NEAREST)
        gray=cv2.warpPerspective(self.texture,H,(640,480))
        frame=cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR)
        frame[mask>0]=(15,70,225)
        return frame,mask
    def inside(self,x,y,h):
        # All edges of a 20 x 25 cm body. No physical actuator lag or slip.
        for a in (-.1,.1):
            for f in (-.035,0.,.08,.16,.215):
                X=x+a*math.cos(h)+f*math.sin(h)
                Y=y-a*math.sin(h)+f*math.cos(h)
                if (abs(X)<=.29 and (self.kind=='cross' or Y<=self.d+.29)):
                    continue
                if abs(Y-self.d)<=.29 and (self.kind!='elbow' or X>=-.29):
                    continue
                return False
        return True


def simulate(side=1,kind='tee',version='r5',depth=.57,dt=.20,sign=True,
             speed=.12,verbose=False,texture=True,preference='stop',
             offset=0.,expect_mismatch=False,approach_offset=0.,response=1.,ratio=1.):
    track=Track(depth,kind,texture)
    ctl=LaneController(CFG,speed,variant=version,tee=preference)
    x,y,h=offset,approach_offset,0.
    peak_speed=0.
    wheel=0.
    if sign:
        rule=('turn_right_only' if side==1 else 'turn_left_only',side,.22,.48)
        ctl.junction.observe(-.4,rule)
        ctl.junction.observe(0.,rule)
    engaged=False
    exit_at=None
    previous=None
    holds=0
    unsafe=False
    for i in range(120):
        now=i*dt
        frame,mask=track.render(x,y,h)
        dec=ctl.step(frame,mask,mask,[],now)
        json.dumps(ctl.diagnostics,allow_nan=False)
        diag=ctl.diagnostics.get('turn',{})
        if verbose and (i%3==0 or dec.status!=previous or dec.speed==0):
            print('%02d  xy %+.2f %.2f h%5.1f  %-22s s%+.3f  yaw %s/%s v %s m %s sides %s far %s support %s'%(
                i,x,y,math.degrees(h),dec.status,dec.steering,diag.get('predicted_deg'),diag.get('visual_deg'),
                diag.get('inliers'),diag.get('visual_distance_m'),diag.get('open_sides'),diag.get('far_y_m'),
                ctl.diagnostics.get('selected') or ctl.diagnostics.get('best_clear')))
        previous=dec.status
        peak_speed=max(peak_speed,dec.speed)
        if dec.status=='turning':
            engaged=True
        if version=='r5' and (ctl.guard.side or dec.status=='exit_confirmed'):
            assert dec.speed <= .12
        if dec.status=='exit_confirmed':
            exit_at=round(side*math.degrees(h),1)
        if dec.speed<=0:
            holds+=1
            if holds>=5:
                break
        else:
            holds=0
        assert dec.speed>=0 and abs(dec.steering)<=.450001
        if version=='r5' and engaged and exit_at is None:
            assert dec.status not in ('follow','recover_lane','approach_branch')
            if dec.status=='turning':
                assert dec.steering*side>=.149 and ctl.diagnostics['selected']['lead_m']==0
        ds=dec.speed*dt
        wheel += response*(dec.steering-wheel)
        da=ds*math.tan(wheel*ratio)/.18
        x+=ds*math.sin(h+.5*da)
        y+=ds*math.cos(h+.5*da)
        h+=da
        if not track.inside(x,y,h):
            unsafe=True
            break
        if x*side>.74:
            break
    ok=(not unsafe and x*side>.74 and abs(y-depth)<.15 and abs(math.degrees(h)*side-90)<18
        and (version!='r5' or exit_at is not None))
    print(version,kind,'side',side,'D',depth,'v',speed,'sign',sign, 'texture',texture,'offset',offset,'exit',exit_at,'end',round(x,3), round(y,3), round(math.degrees(h),1), 'unsafe',unsafe,dec.status,'OK' if ok else 'incomplete')
    if approach_offset<0. and speed==.50:
        assert peak_speed==.50, peak_speed
    if expect_mismatch:
        assert not unsafe and dec.speed==0 and exit_at is None and dec.status=='turn_motion_mismatch'
    return ok


def guard_checks():
    right=('turn_right_only',1,.24,.45)
    left=('turn_left_only',-1,-.24,.45)
    straight=('straight_only',0,.15,.45)
    banned=('no_entry',1,.52,.45)
    conflict=('ambiguous',None,0.,.45)
    def inspect(kind,rule=None,preference='stop',depth=.43):
        f,m=Track(depth,kind).render(0.,0.,0.)
        ctl=LaneController(CFG,.12,variant='r5',tee=preference)
        if rule:
            for t in (0.,.2):
                ctl.junction.observe(t,rule)
        first=ctl.step(f,m,m,None,.4)
        d=ctl.step(f,m,m,None,.6)
        return ctl,f,m,first,d
    for k,r,p in [('tee',None,'stop'),('wall',right,'right'),('wall',None,'left'),
                  ('elbow',left,'left'),('elbow',banned,'right'),('tee',straight,'right'),
                  ('tee',conflict,'left'),('straight',right,'right')]:
        ctl,f,m,d,e=inspect(k,r,p)
        assert d.speed==0. and e.speed==0., (k,r,d,e)
    for rule,kind in ((banned,'elbow'), (left,'elbow'), (straight,'tee')):
        ctl,f,m,_,_=inspect(kind,rule,'right')
        for i in range(1,12):
            assert ctl.step(f,m,m,[],.6+i*.20).speed==0.
    assert inspect('straight')[-1].speed>0
    assert inspect('tee',right,'right',.20)[-1].speed==0.
    assert inspect('tee',banned,'right')[-1].steering<-.29
    assert inspect('tee',left,'right')[-1].steering<-.29
    assert inspect('tee',right,'left')[-1].steering>.29
    # Long loss of paint or reappearance of a straight corridor never releases the turn.
    ctl,frame,mask,first,d=inspect('tee',right)
    assert first.status=='tee_confirm' and d.status=='turning'
    blank=np.zeros_like(frame)
    for i in range(1,27):
        e=ctl.step(blank,mask*0,mask*0,[],.6+.20*i)
        assert e.speed==0. and ctl.guard.side==1
    straight_frame,road=Track(.43,'straight').render(0,0,0)
    d=ctl.step(straight_frame,road,road,[],6.)
    assert d.status not in ('follow','recover_lane','exit_confirmed') and ctl.guard.side==1
    # A stale frame latches a fault. A stopped car cannot turn by advancing the clock.
    ctl,f,m,_,_=inspect('tee',left)
    d=ctl.step(f,m,m,[],1.2)
    assert d.speed==0. and d.status=='turn_frame_gap'
    assert ctl.step(f,m,m,[],1.4).speed==0.
    ctl,f,m,_,_=inspect('tee',right)
    for i in range(1,30):
        d=ctl.step(f,m,m,[],.6+.2*i)
        assert d.status not in ('follow','exit_confirmed')
    assert ctl.guard.expired=='turn_motion_mismatch' and d.speed==0.
    ctl,f,m,_,_=inspect('tee',right)
    for t in (.65,.75):
        ctl.guard.observe(banned,t)
    assert ctl.step(f,m,m,[],.8).status=='turn_prohibited'
    print('OK: blocked wall, prohibited branch, conflict, route overrides, blank frames, '
          'lost arrow, stale input and stationary frames')


def entry_recheck():
    from turn_guard_r5 import TurnGuard
    right = ('turn_right_only',1,.42,.56)
    straight = ('straight_only',0,.43,.41)
    banned = ('no_entry',1,.43,.41)
    ground = GroundView(CFG)
    frame,mask = Track(.43,'tee').render(0.,0.,0.)
    guard = TurnGuard(ground)
    guard.last_t = 10.0
    guard.entry = (9.,1,'seek')
    guard.approach_m = .093
    guard.observe(straight,10.1,right)
    guard.observe(straight,10.5,right)
    assert guard.expired == 'turn_sign_conflict'
    guard.before(frame,10.5)
    for t in np.arange(10.75,17.01,.25):
        guard.before(frame,t)
    assert guard.expired == 'turn_sign_conflict'
    assert not guard.observe(right,17.1,right)
    assert not guard.observe(None,17.4,right)
    assert not guard.observe(right,17.6,right)
    assert not guard.observe(right,18.0,right)
    assert guard.observe(right,18.4,right)
    assert guard.expired is None and guard.entry == (18.4,1,'seek')
    assert guard.approach_m == .093 and guard.reconfirmed

    for fault in ('entry_frame_gap','turn_stale','turn_prohibited','turn_motion_mismatch'):
        guard.expired = fault
        for t in (18.6,19.,19.4):
            assert not guard.observe(right,t,right)
        assert guard.expired == fault

    guard.expired = 'entry_unverified'
    assert not guard.observe(banned,19.5,right)
    assert guard.expired == 'turn_prohibited'

    ctl = LaneController(CFG,.12,variant='r5',tee='right')
    ctl.junction.rule,ctl.junction.last_sign = right,0.
    ctl.guard.entry,ctl.guard.last_t = (.0,1,'seek'),.1
    ctl.guard.expired = 'entry_unverified'
    ctl.guard.recheck_votes,ctl.guard.recheck_observation,ctl.guard.recheck_at = 2,right,.1
    blank = np.zeros_like(frame)
    ctl.junction.candidate = lambda *args, **kwargs: right
    stopped = ctl.step(blank,mask*0,mask*0,[{}],.2)
    assert ctl.guard.reconfirmed and stopped.speed == 0 and ctl.guard.side == 0

    # Once the bend started, the original visual-exit requirements still apply.
    guard.side = 1
    guard.expired = 'turn_sign_conflict'
    for t in (20.,20.4,20.8):
        assert not guard.observe(right,t,right)
    assert guard.expired == 'turn_sign_conflict'
    print('Entry reconfirmation: three observations, original budget, no blind motion and no rearming active turn')


def matrix(full):
    cases=[]
    for kind in ('tee','cross'):
        for side in (-1,1):
            for depth in ((.38,.43,.48,.52,.57,.60,.67) if full else (.43,.57)):
                cases.append(dict(kind=kind,side=side,depth=depth))
    versions=('clean','r5') if full else ('r5',)
    for version in versions:
        results=[simulate(version=version,**params) for params in cases]
        print(version,'signed, nominal',sum(results),'/',len(cases))
        if version=='r5':
            assert all(results)
    if full:
        for side in (-1,1):
            assert simulate(side=side,sign=False,preference='left' if side<0 else 'right')
            for kind in ('tee','cross'):
                assert simulate(side=side,kind=kind,speed=.08)
        print('Additional tests OK: two unsigned preferences and four slow runs')
        for side in (-1,1):
            for dt in (.12,.20,.28):
                assert simulate(side=side,depth=.70,dt=dt,sign=False,speed=.50,
                                approach_offset=-.65,preference='left' if side<0 else 'right')
        print('Cruise to T: 6/6 at the 0.50 ceiling, turning at or below 0.12')
        offset_results=[simulate(kind=k,side=s,offset=x,depth=d)
                        for k in ('tee','cross') for s in (-1,1)
                        for x in (-.04,.04) for d in (.43,.57)]
        print('offset 4cm',sum(offset_results),'/',len(offset_results))
        assert all(offset_results)
        # Negative cases: ordinary tracking cannot estimate rotation on an
        # untextured surface. These runs should stop safely without handover.
        for k in ('tee','cross'):
            for side in (-1,1):
                assert not simulate(kind=k,side=side,texture=False,expect_mismatch=True)
        print('OK: all four texture-poor controls stopped without handover')
        for kind in ('tee','elbow'):
            for response,ratio in ((.35,1.),(.35,.85),(.25,.8),(.25,.7)):
                ok = simulate(speed=.08,depth=.68,dt=.22,kind=kind,sign=False,
                              preference='right',response=response,ratio=ratio,
                              expect_mismatch=ratio==.7)
                assert ok == (ratio!=.7)
        print('Lag: 6/8 complete, two severe mismatches stopped')


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('Tests require Python without -O')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--full',action='store_true')
    args=parser.parse_args()
    guard_checks()
    entry_recheck()
    matrix(args.full)
