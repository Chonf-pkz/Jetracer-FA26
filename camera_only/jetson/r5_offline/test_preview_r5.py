"""Mock CSI, neural models and installed project paths. No ROS or motors."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
import zipfile

import cv2
import numpy as np

from test_turn_r5 import CFG, LaneController, Track, ROOT
from camera_motor import pump_motion
from review_run_r5 import review

sys.path.insert(0,str(ROOT))
with patch.dict(sys.modules,{'build_camera_v4':SimpleNamespace(MODELS=ROOT/'models'/'camera_v4',
        ROOT=ROOT,NAMES=('a','b'),engine_ready=lambda name:True)}):
    import camera_drive_r5 as drive


def packets():
    def send(v,angle,age=.1):
        return drive.ros_command(SimpleNamespace(speed=v,steering=angle),age)
    assert send(.12,.45)==b'0.120 -0.4500\n'
    assert send(.08,-.45)==b'0.080 0.4500\n'
    assert send(.50,.075)==b'0.500 -0.0750\n'
    assert drive.ros_command(SimpleNamespace(speed=.50,steering=0.),.1,.12)==b'0 0\n'
    for bad in [(-.01,.1,.1),(.501,.1,.05),(.1,.451,.1),(.1,.11,.56),
                (.1,.3,-1),(float('nan'),0.,0.),(.1,float('nan'),.3)]:
        assert send(*bad)==b'0 0\n'
    for limit, raw, accepted in ((None,b'0.15 0\n',True),
                                 (None,b'0.50 0\n',False),
                                 (.50,b'0.50 0\n',True),
                                 (.50,b'0.501 0\n',False),
                                 (.50,b'-0.01 0\n',False)):
        sent=[]
        rospy=SimpleNamespace(is_shutdown=lambda:False)
        options={} if limit is None else dict(max_speed=limit)
        with patch('camera_motor.CLOCK',return_value=0.), \
                patch('camera_motor.select.select',return_value=([7],[],[])), \
                patch('camera_motor.os.read',side_effect=[raw,b'']), \
                patch('camera_motor.os.getppid',return_value=99):
            try:
                pump_motion(rospy,None,lambda a,b:sent.append((a,b)),99,7,**options)
            except RuntimeError as error:
                assert not accepted and str(error)=='Velocity exceeds the camera trial limit'
            else:
                assert accepted and sent==[(float(raw.split()[0]),0.)]
    print('Packet and ROS bridge checks OK')


def cruise():
    track=Track(.57,'straight')
    controller=LaneController(CFG,.5,variant='r5')
    y=0.
    velocities=[]
    for i in range(15):
        frame,mask=track.render(0.,y,0.)
        decision=controller.step(frame,mask,mask,[],.2*i)
        y+=decision.speed*.2
        velocities.append(decision.speed)
    assert velocities[0]==.12 and velocities[-1]==.5
    assert all(0 <= b-a <= .070001 for a,b in zip(velocities,velocities[1:]))
    frame,mask=Track(.43,'tee').render(0.,0.,0.)
    assert controller.step(frame,mask,mask,[],3.).speed <= .12
    frame,mask=track.render(0.,0.,0.)
    assert controller.step(frame,mask,mask,[],3.2).speed == .12
    assert controller.step(frame*0,mask*0,mask*0,[],3.4).speed == 0.
    assert controller.step(frame,mask,mask,[],3.6).speed == .12
    assert controller.step(frame,mask,mask,[],4.2).speed == .12
    glare = frame.copy()
    glare[275:338,220:420] = 250
    result = controller.step(glare,mask,mask,[],4.4)
    assert result.speed == .08 and controller.diagnostics['path_glare_fraction'] >= .18
    assert 'floor_glare' in controller.diagnostics['cruise_blockers']
    print('Cruise reaches 0.50 with a ramp and slows or stops at a junction, blank frame or frame gap')


def preview():
    track=Track(.43)
    frame,mask=track.render(0.,0.,0.)
    @contextmanager
    def engine(*args):
        yield (lambda f:mask,lambda f:[],'TensorRT')
    clock = [100.]
    def simulated_frames():
        for i in range(5):
            clock[0] += .2
            yield frame,dict(frame_id=i,received_monotonic_ns=round(clock[0]*1e9))
    @contextmanager
    def camera(*args):
        yield simulated_frames()
    deps={'camera_preview_runtime_v2.backend':SimpleNamespace(open_preview_models=engine),
          'camera_preview_runtime_v2.camera_input':SimpleNamespace(open_source=camera),
          'preview_vision':SimpleNamespace(refine_orange_edge=lambda f,m:m,
                  add_no_entry_candidates=lambda f,s:s,review_arrow_boxes=lambda f,s,**options:s)}
    with tempfile.TemporaryDirectory() as work:
        root=Path(work)
        cfg=root/'config.json'
        cfg.write_text(json.dumps(CFG),encoding='utf8')
        argv=['camera_drive_r5.py','--compare-v4','--tee','right','--speed','0.08',
              '--calibration',str(cfg),'--capture-every','1']
        with patch.dict(sys.modules,deps), patch.object(drive,'ROOT',root), patch.object(sys,'argv',argv), \
                patch.object(drive.time,'monotonic',side_effect=lambda:clock[0]), \
                patch.object(drive,'motor_process',side_effect=AssertionError('Motor called')) as motor:
            drive.main()
            assert not motor.called
        folder=next((root/'records').glob('camera_only_*'))
        rows=[json.loads(row) for row in (folder/'decisions.jsonl').read_text(encoding='utf8').splitlines()]
        assert len(rows)==4 and all(r['motor_packet'] is None and not r['armed'] for r in rows)
        assert all('shadow_clean' in r and r['planner_revision']==5 and r['r5_revision']==drive.R5_REVISION for r in rows)
        assert all(r['capture_every']==1 and ('capture_reason' in r or 'snapshot_skipped' in r) for r in rows)
        assert [r['status'] for r in rows]==['tee_confirm']+['turning']*3
        assert (folder/'grid.png').exists()
        review(folder)
    print('Preview and trace checks OK')


def saved_entry(archive):
    from preview_vision import review_arrow_boxes
    with zipfile.ZipFile(archive) as bundle:
        rows = {r['frame']:r for r in map(json.loads,bundle.read('decisions.jsonl').splitlines())}
        config = json.loads(bundle.read('camera_ground.json'))
        def image(name):
            return cv2.imdecode(np.frombuffer(bundle.read(name),np.uint8),cv2.IMREAD_COLOR)

        conflict = rows[111]
        original = review_arrow_boxes(image(conflict['stop_image']),conflict['signs'])
        adjusted = review_arrow_boxes(image(conflict['stop_image']),conflict['signs'],oblique=True)
        assert original[0]['class']=='straight_only' and adjusted[0]['class']=='turn_right_only'

        # Hold the saved 134 geometry fixed; only the actual sign observations
        # and timestamps are replayed. This tests re-entry, not physical travel.
        frame = image(rows[134]['stop_image'])
        mask = image(rows[134]['stop_mask'])
        ctl = LaneController(config,.5,variant='r5')
        ctl.junction.rule = tuple(rows[84]['rule'])
        ctl.junction.last_sign = rows[84]['t_s']
        ctl.guard.entry = (rows[84]['t_s'],1,'seek')
        ctl.guard.last_t = rows[127]['t_s']
        ctl.guard.approach_m = .093
        ctl.guard.expired = 'turn_sign_conflict'
        for number in range(128,135):
            row = rows[number]
            decision = ctl.step(frame,mask[:,:,0]>0,mask[:,:,1]>0,row['signs'],row['t_s'])
            if number < 132:
                assert decision.speed == 0
            if number == 132:
                # Frame 134 lacks a paired lane for assigning these boxes to
                # the ego lane. Do not clear the hold using the box alone.
                assert not ctl.guard.reconfirmed and ctl.guard.approach_m == .093
                assert decision.status == 'turn_sign_conflict' and not decision.speed
            assert ctl.guard.side == 0
    print('103438 arrow correction and hold without an observable lane verified')


def manual_checks():
    import camera_motor as bridge
    clock = [0.]
    mock_ros = SimpleNamespace(is_shutdown=lambda:False)
    master = SimpleNamespace(getSystemState=lambda:(
        [('/cmd_vel',['/'+bridge.NODE])],[('/cmd_vel',['/jetracer'])],[]))
    def pulse(token,broken=False):
        clock[0] = 0.
        sent = []
        def select(*args):
            return ([7] if broken or args[-1] else [],[],[])
        def sleep(seconds):
            clock[0] = round(clock[0]+seconds,3)
        with patch.object(bridge.time,'monotonic',side_effect=lambda:clock[0]), \
                patch.object(bridge.time,'sleep',side_effect=sleep), \
                patch.object(bridge.select,'select',side_effect=select), \
                patch.object(bridge.os,'getppid',return_value=12), \
                patch.object(bridge.os,'read',return_value=token):
            bridge.reverse_once(mock_ros,master,lambda a,b:sent.append((a,b)),12,7)
        return sent
    assert pulse(b'REVERSE_ONCE\n') == [(-.09,0.)]*8+[(0.,0.)]
    assert pulse(b'REVERSE_ONCE\n',True) == [(0.,0.)]
    assert pulse(b'') == []
    try:
        pulse(b'REVERSE_ONCE\nREVERSE_ONCE\n')
    except RuntimeError:
        pass
    else:
        raise AssertionError('Duplicate reverse token')
    print('Reverse single pulse, timeout, disconnect and duplicate token checks OK')


def reposition():
    frame,mask = Track(.43,'straight').render(0.,0.,0.)
    ctl = LaneController(CFG,.5,variant='r5',tee='right')
    ctl.guard.start(0.,1,'tee')
    ctl.guard.last_t = 0.
    ctl.junction.committed = 0.
    for j in range(1,12):
        d = ctl.step(frame*0,mask*0,mask*0,[],j*.2)
        assert not d.speed
    assert ctl.guard.expired == 'turn_reposition'
    for j in range(12,21):
        t = j*.2
        # The final straight in 104907 still has a central zebra crossing.
        with patch('lane_control_r5.crossing_targets',return_value={0:(0.,.48,7)}):
            d = ctl.step(frame,mask,mask,[],t)
        assert d.speed == 0 and d.status == 'turn_reposition'
        done = ctl.operator_restart(t,j != 16,[],j in (12,16,17,20))
        assert done == (j == 20)
        if j == 15:
            assert ctl.diagnostics['restart_ready']
    assert ctl.guard.side == 0 and ctl.diagnostics['operator_reset']
    assert ctl.step(frame,mask,mask,[],4.2).speed == .12
    for fault in ('turn_stale','turn_prohibited','turn_frame_gap','turn_wrong_way'):
        ctl.guard.start(4.2,1,'tee')
        ctl.guard.expired = fault
        for j in range(22,30):
            t = j*.2
            assert not ctl.step(frame,mask,mask,[],t).speed
            assert not ctl.operator_restart(t,True,[],True)
    print('Reposition lock, fresh frames, explicit RESET, stale and prohibited cases OK')


def saved_motor(archive):
    import math
    with zipfile.ZipFile(archive) as bundle:
        rows = {r['frame']:r for r in map(json.loads,bundle.read('decisions.jsonl').splitlines())}
        cfg = json.loads(bundle.read('camera_ground.json'))
        def image(name):
            return cv2.imdecode(np.frombuffer(bundle.read(name),np.uint8),1)
        assert rows[175]['steering'] < -.45 and rows[175]['motor_packet'][0] == 0.
        for n in (139,157,172,174,181,184,198,200,206,223,236,243,262,271,283):
            r = rows[n]
            f,m = image(r['stop_image']),image(r['stop_mask'])
            c = LaneController(cfg,.08,'r5',tee='right')
            g = c.guard
            if n>=260:
                # Isolated input, estimated pose taken from the log, no invented flow.
                state = r['perception']['turn']
                g.start(0.,1,'tee')
                g.last_t = 0.
                g.open_votes = state['votes']
                g.model = math.radians(state['predicted_deg'])
                g.measured = math.radians(state['visual_deg'])
                c.junction.committed = 0.
                c.last = .4125
            d = c.step(f,m[:,:,0]>0,m[:,:,1]>0,[],.2)
            if d.status == 'tee_confirm':
                d = c.step(f,m[:,:,0]>0,m[:,:,1]>0,[],.4)
            if n == 283:
                assert not d.speed and d.status == 'turn_no_checked_arc'
            else:
                removed = c.diagnostics['removed']
                assert d.speed == .08 and (removed.get('floor_glare') or removed.get('floor_glare_wide'))
                if n in (174,181,184,223):
                    assert removed.get('floor_glare_wide')
                if n>=260:
                    assert d.status == 'turning' and d.steering > .3
                else:
                    assert d.status in ('follow','align_mouth') and abs(d.steering) <= .075
            if n == 157:
                # Simulated strong orange crossing must remain a blocker.
                f[390:425,:] = (15,60,220)
                m[390:425,:,0:2] = 255
                blocked = c.step(f,m[:,:,0]>0,m[:,:,1]>0,[],.4)
                assert not blocked.speed
        d = SimpleNamespace(speed=rows[175]['speed'],steering=rows[175]['steering'])
        assert drive.ros_command(d,rows[175]['age_s'],.08)==b'0.080 0.4500\n'
    print('104907 glare, actual boundary, blocked turn and float roundoff checks OK')


def signed_entry_without_geometry():
    from turn_guard_r5 import ARROW_APPROACH_LIMIT_M
    frame, mask = Track(.43,'straight').render(0.,0.,0.)
    ctl = LaneController(CFG,.50,variant='r5',tee='right')
    ctl.junction.rule = ('turn_left_only',-1,.15,.36)
    ctl.junction.last_sign = 0.
    with patch('lane_control_r5.crossing_targets',return_value={-1:(-.36,.51,6)}):
        result = ctl.step(frame,mask,mask,None,.2)
    assert result.status == 'approach_branch' and result.speed == .12
    assert result.branch == 'straight' and abs(result.steering) <= .075
    assert ctl.guard.entry[1:] == (-1,'seek')
    assert ctl.guard.seq == 0

    with patch('lane_control_r5.crossing_targets',return_value={}):
        assert ctl.step(frame,mask,mask,None,.4).status == 'approach_branch'
    with patch('lane_control_r5.crossing_targets',return_value={1:(.36,.51,6)}):
        result = ctl.step(frame,mask,mask,None,.6)
        assert not result.speed and result.status == 'mouth_conflict'
    assert ctl.guard.entry[1] == -1
    ctl.guard.approach_m = ARROW_APPROACH_LIMIT_M - .015
    with patch('lane_control_r5.crossing_targets',return_value={}):
        result = ctl.step(frame,mask,mask,None,.8)
        assert result.status == 'approach_branch' and 0. < result.speed <= .028
    ctl.guard.approach_m = ARROW_APPROACH_LIMIT_M
    with patch('lane_control_r5.crossing_targets',return_value={}):
        result = ctl.step(frame,mask,mask,None,1.)
        assert not result.speed and result.status == 'await_mouth'
    assert ctl.guard.seq == 0
    print('Arrow entry requires lane geometry, bounded center approach survives missing bars')


def saved_incomplete_entry(archive):
    with zipfile.ZipFile(archive) as bundle:
        rows = {r['frame']:r for r in map(json.loads,bundle.read('decisions.jsonl').splitlines())}
        config = json.loads(bundle.read('camera_ground.json'))
        def image(name):
            return cv2.imdecode(np.frombuffer(bundle.read(name),np.uint8),1)
        for n in (2,6,35,38,42,47,52,53,55,58,59,69):
            row = rows[n]
            f = image(row.get('event_image') or row['stop_image'])
            m = image(row.get('event_mask') or row['stop_mask'])
            ctl = LaneController(config,.50,'r5',tee='right')
            ctl.junction.rule, ctl.junction.last_sign = tuple(row['rule']), .0
            if n != 2:
                # Restore the approach before commitment. Test each image in
                # isolation since the archive lacks consecutive motion frames.
                ctl.guard.entry, ctl.guard.last_t = (.0,-1,'seek'), .0
                ctl.guard.approach_m = row['perception']['turn']['approach_m']
            result = ctl.step(f,m[:,:,0]>0,m[:,:,1]>0,None,.2)
            expected = 'approach_blocked' if n in (6,55) else 'approach_branch'
            assert result.status == expected, (n, result.status)
            assert ctl.guard.seq == 0 and ctl.guard.line is None
            if result.speed:
                assert result.speed == .12 and result.branch == 'straight'
                assert abs(result.steering) <= .075 and result.clearance >= .40
    print('111800 saved images: checked approach or stop, no commitment from bars alone')


def single_edge_following():
    from turn_guard_r5 import side_corner

    track = Track(.43,'straight')
    frame, mask = track.render(0.,0.,0.)
    for side in (-1,1):
        rail = mask.copy()
        if side < 0:
            rail[:,320:] = 0
        else:
            rail[:,:320] = 0
        single = frame.copy()
        single[(mask!=0) & (rail==0)] = (75,75,75)
        ctl = LaneController(CFG,.50,variant='r5')
        initial = ctl.step(single,rail,rail,[],.2)
        assert initial.status == 'follow_one_edge' and initial.branch == 'straight'
        assert initial.speed == .08 and abs(initial.steering) <= .1125
        assert not ctl.diagnostics['cruise_eligible']
        # A painted cross rail is still a contact. A previously seen rail
        # cannot enable a drive on a completely blank current frame.
        blocked = rail.copy()
        blocked[380:435,:] = 1
        stop_frame = single.copy()
        stop_frame[380:435,:] = (15,60,220)
        assert ctl.step(stop_frame,blocked,blocked,[],.4).speed == 0.
        blank = np.zeros_like(rail)
        assert ctl.step(single*0,blank,blank,[],.6).speed == 0.

    view = LaneController(CFG).view
    ox, oy = view.ORIGIN
    for side in (-1,1):
        road = np.zeros(view.SIZE[::-1],np.uint8)
        rail_x = ox + side*30
        cv2.line(road,(rail_x,oy-108),(rail_x,oy-76),1,2)
        cv2.line(road,(rail_x,oy-76),(rail_x+side*32,oy-76+7),1,2)
        seen = np.ones_like(road)
        assert .72 <= side_corner(view,road,seen,side) <= .82
        assert side_corner(view,road,seen,-side) is None
        seen[:,ox-39:ox+40] = 0
        assert side_corner(view,road,seen,side) is None
    print('Single-edge slow mode, actual blocker, blank input and angled corner checks OK')


def nearest_lane_sign():
    from lane_control_r5 import Junction
    from turn_guard_r5 import TurnGuard
    view = LaneController(CFG).view
    # Actual projection, with a lane shifted 12 cm towards the right.
    lane = (np.array([0.,0.,.12]), .30, .70)
    def sign(x,y,label):
        u,v = view.pixel([[x,y]],(480,640))[0]
        return dict(bbox=[u-15,v-49.5,u+15,v-19.5],score=.80, **{'class':label})
    side = sign(-.45,.54,'no_entry')
    close = sign(.14,.56,'turn_left_only')
    far = sign(.17,.65,'turn_right_only')
    assert Junction.candidate(view,[side,far,close],(480,640,3),lane,True)[:2] == ('turn_left_only',-1)
    assert Junction.candidate(view,[side],(480,640,3),lane,True) is None
    assert Junction.candidate(view,[close],(480,640,3),None,True) is None
    veto = sign(.43,.70,'no_entry')
    assert Junction.candidate(view,[close,veto],(480,640,3),lane,True)[:2] == ('turn_left_only',-1)
    assert Junction.candidate(view,[close,veto],(480,640,3),lane,True,held_side=1)[:2] == ('no_entry',1)
    g = TurnGuard(view)
    left = ('turn_left_only',-1,.14,.56)
    right = ('turn_right_only',1,.13,.40)
    prohibited = ('no_entry',1,.37,.39)
    junction = Junction()
    junction.observe(.1,left)
    junction.observe(.2,None)
    junction.observe(.3,left)
    assert junction.rule is None
    junction.observe(.4,left)
    assert junction.rule == left
    g.entry = (0.,-1,'seek')
    g.approach_m = .14
    assert not g.observe(right,.2,left,nearest=True)
    assert g.observe(right,.5,left,nearest=True)
    assert g.entry == (0.,1,'seek') and g.approach_m == .14
    g.start(.6,1,'cross')
    for now in (.8,1.1):
        assert not g.observe(left,now,right,nearest=True)
        assert g.expired is None and g.side == 1
    for now in (1.3,1.6):
        assert not g.observe(prohibited,now,right,nearest=True)
    assert g.expired == 'turn_prohibited'
    print('Nearest on-lane sign, confirmed reassignment, active-turn lock and no-entry checks OK')


def saved_sign_conflict(archive):
    from preview_vision import review_arrow_boxes
    with zipfile.ZipFile(archive) as bundle:
        rows = {r['frame']:r for r in map(json.loads,bundle.read('decisions.jsonl').splitlines())}
        config = json.loads(bundle.read('camera_ground.json'))
        ctl = LaneController(config,.50,variant='r5')
        def image(name):
            return cv2.imdecode(np.frombuffer(bundle.read(name),np.uint8),1)
        def replay(frame,now):
            row = rows[frame]
            f = image(row.get('event_image') or row['stop_image'])
            m = image(row.get('event_mask') or row['stop_mask'])
            signs = row['signs']
            if signs is not None:
                signs = review_arrow_boxes(f,signs,oblique=True)
                assert signs[0]['class'] == 'turn_left_only'
            return ctl.step(f,m[:,:,0]>0,m[:,:,1]>0,signs,now)
        replay(41,0.)
        assert replay(41,.2).status == 'approach_branch'
        ctl.guard.approach_m = .212
        ctl.guard.sent = (0.,0.)
        assert replay(53,.4).status == 'await_mouth'
        for n,t in ((75,.6),(96,.8),(117,1.)):
            d = replay(n,t)
            assert d.status == 'approach_branch' and 0. < d.speed <= .06
            assert ctl.guard.side == 0 and ctl.junction.rule[:2] == ('turn_left_only',-1)
            if n == 96:
                assert ctl.diagnostics['removed'].get('floor_glare_wide')
        ctl.guard.approach_m = .38
        assert replay(117,1.2).speed == 0.
    print('115334 saved images: left arrow, reflection, bounded crossing approach and stop verified')


def saved_lost_mouth(archive):
    # Sparse saved images. Repeat each still just to exercise the observation
    # gate, then feed no visible evidence or consume the approach allowance.
    with zipfile.ZipFile(archive) as bundle:
        rows = {r['frame']:r for r in map(json.loads,bundle.read('decisions.jsonl').splitlines())}
        config = json.loads(bundle.read('camera_ground.json'))
        for number in (2, 22, 41, 65, 82, 87, 93, 114):
            row = rows[number]
            frame = cv2.imdecode(np.frombuffer(bundle.read(row['stop_image']), np.uint8), cv2.IMREAD_COLOR)
            mask = cv2.imdecode(np.frombuffer(bundle.read(row['stop_mask']), np.uint8), cv2.IMREAD_COLOR)
            ctl = LaneController(config,.50,variant='r5',tee='right')
            ctl.junction.rule, ctl.junction.last_sign = tuple(row['rule']), .9
            if row['status'] == 'entry_lost':
                ctl.guard.entry = (.5,-1,'gate')
                ctl.guard.last_t = .5
                ctl.guard.approach_m = .11
            for at in (1., 1.25, 1.50):
                decision = ctl.step(frame, mask[:, :, 0]>0, mask[:, :, 1]>0, None, at)
            assert decision.status == 'approach_branch' and 0. < decision.speed <= .06
            assert abs(decision.steering) <= .075 and ctl.guard.side == 0
            assert ctl.junction.rule[:2] == ('turn_left_only', -1)
            ctl.guard.approach_m = .22
            assert ctl.step(frame, mask[:, :, 0]>0, mask[:, :, 1]>0, None, 1.75).speed == 0.
            blank = np.zeros_like(mask[:, :, 0])
            assert ctl.step(np.zeros_like(frame), blank, blank, None, 2.).speed == 0.
    print('121041 stills: 8/8 bounded approaches, with stops at budget and on blank input')


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('Tests require Python without -O')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', type=Path)
    parser.add_argument('--motor-record', type=Path)
    parser.add_argument('--entry-record', type=Path)
    parser.add_argument('--sign-record', type=Path)
    parser.add_argument('--mouth-record', type=Path)
    args = parser.parse_args()
    packets()
    manual_checks()
    reposition()
    signed_entry_without_geometry()
    single_edge_following()
    nearest_lane_sign()
    cruise()
    preview()
    if args.record:
        saved_entry(args.record)
    if args.motor_record:
        saved_motor(args.motor_record)
    if args.entry_record:
        saved_incomplete_entry(args.entry_record)
    if args.sign_record:
        saved_sign_conflict(args.sign_record)
    if args.mouth_record:
        saved_lost_mouth(args.mouth_record)
