"""Exercise turn geometry, route rules and the motor packet gate without hardware."""
import importlib.util
import json
from pathlib import Path
from unittest import mock
import sys

import cv2
import numpy as np

root = Path(__file__).resolve().parent
models = root.parent/'jetson/models/camera_v4'
sys.path.insert(0,str(models))
import lane_control as control
cfg = json.loads((models/'camera_ground.json').read_text(encoding='utf-8-sig'))
cfg.pop('camera_intrinsics', None)
image = np.zeros((480,640,3), np.uint8)
mask = np.zeros(image.shape[:2], np.uint8)


def ground_corridor(curve, approach=0.):
    view = control.GroundView(cfg)
    grid = np.zeros(view.SIZE[::-1], np.uint8)
    s = np.linspace(.04, 1.2, 120)
    k = curve
    theta = k*np.maximum(0., s-approach)
    x = (1-np.cos(theta))/k if k else np.zeros_like(s)
    y = np.minimum(s, approach)+np.sin(theta)/k if k else s
    for side in [-.30,.30]:
        iy, ix = view.indices(x+side*np.cos(theta), y-side*np.sin(theta))
        cv2.polylines(grid,[np.stack((ix,iy), axis=1).astype(np.int32)],False,1,2)
    uv_from_grid = np.diag([640.,480.,1.]) @ np.linalg.inv(view.warp)
    pixels = cv2.warpPerspective(grid,uv_from_grid,(640,480),flags=cv2.INTER_NEAREST)
    frame = image.copy()
    frame[pixels != 0] = (20,55,230)
    return frame, pixels


def geometry():
    for k in (-2.2,0.,2.2):
        controller = control.LaneController(cfg, .12)
        frame, pixels = ground_corridor(k, approach=.06)
        result = controller.step(frame,pixels,pixels,[],.2)
        print('geometry',k,result.branch,result.status,result.speed,result.steering)
        assert result.speed > 0.
        assert result.branch == ('left' if k < 0 else 'right' if k > 0 else 'straight')
    controller = control.LaneController(cfg)
    assert controller.step(image,mask,mask,[],.2).speed == 0.


def decision_for(rule, available, now=.5, short_only=False, blocked=False, variant='A'):
    controller = control.LaneController(cfg, variant=variant)
    n = len(controller.arcs.steer)
    score = np.linspace(.5, 1., n)
    viable = np.isin(controller.arcs.branch, list(available))
    clearance = np.where(viable, .28 if short_only else .60, 0.)
    end = np.full(n,20)
    paired = np.where(viable, 1 if short_only else 4, 0)
    one = np.where(viable & short_only, 1, 0)
    crossings = np.full(n,False)
    if short_only:
        viable[:] = False
    if blocked:
        clearance[:] = .10
    controller.junction.observe(.1, rule)
    controller.junction.observe(.4, rule)
    with mock.patch.object(controller.arcs, 'assess', return_value=(score,viable,clearance,end,paired,one,crossings)):
        decision = controller.step(image,mask,mask,None,now)
    return decision, controller


def rules(variant):
    from functools import partial
    decide = partial(decision_for, variant=variant)
    for sign, branch in control.ARROWS.items():
        decision,_ = decide((sign,branch,.20,.49),[-1,0,1])
        assert decision.speed and decision.branch == control.DIRECTIONS[branch], decision
    for forbidden in [-1,0,1]:
        decision, _ = decide(('no_entry',forbidden,0.,.49),[-1,0,1])
        assert decision.speed and decision.branch != control.DIRECTIONS[forbidden], decision
        decision, _ = decide(('no_entry',forbidden,0.,.49),[forbidden])
        assert decision.speed == 0. and decision.status == 'no_legal_branch', decision
    decision,_ = decide(('ambiguous',None,0.,.42),[-1,0,1])
    assert decision.speed == 0. and decision.status == 'sign_conflict', decision
    decision,_ = decide(('turn_left_only',-1,.2,.29),[0,1])
    assert decision.speed == 0. and decision.status == 'branch_unseen',decision
    for label, sign in [('left', -1), ('right', 1)]:
        rule = ('turn_'+label+'_only',sign,.2,.31)
        decision,controller = decide(rule,[sign],short_only=True)
        assert decision.speed and decision.status=='short_turn' and decision.steering*sign >= .14, decision
        assert controller.junction.committed is not None
        assert controller.diagnostics['branch_short'] > 0
        stopped,_ = decide(rule,[sign],short_only=True,blocked=True)
        assert stopped.speed==0. and stopped.status=='branch_unseen', stopped
    print('route selection, no-entry, short left/right turn, and stopping on a blocked arc verified')


def shadow():
    controller = control.LaneController(cfg,.12,variant='B',trace=True)
    arcs = controller.arcs
    assert len(arcs.steer) == 61
    for delay in (0.,.09,.18):
        curves = arcs.curve[arcs.delay == delay]
        np.testing.assert_allclose(curves, -curves[::-1], atol=1e-10)
    # Mirror paint in BEV, including a non-centered obstacle.
    grid = np.zeros(controller.view.SIZE[::-1],np.uint8)
    grid[73:125,80:82] = 1
    grid[90:124,138:140] = 1
    grid[92:95,85:114] = 1
    obs = np.ones_like(grid)
    original = arcs.assess(grid,obs,{})
    opposite = arcs.assess(grid[:,::-1].copy(),obs,{})
    for i in range(len(arcs.curve)):
        j = np.flatnonzero((arcs.delay == arcs.delay[i]) & np.isclose(arcs.curve, -arcs.curve[i]))[0]
        for a,b in zip(original,opposite):
            np.testing.assert_allclose(float(a[i]), float(b[j]), atol=1e-7)
    frame,pix = ground_corridor(2.2, approach=.06)
    actual = controller.step(frame,pix,pix,[],.1)
    assert actual.speed > 0 and actual.steering > 0 and controller.memory
    assert controller._continuity(.2) is not None
    assert controller._continuity(.51) is None
    controller.step(frame,pix,pix,[],.6)
    stopped = controller.step(image,mask,mask,None,.7)
    assert not stopped.speed and controller.memory is None
    assert len(controller.diagnostics['arcs']) == 61
    json.dumps(controller.diagnostics, allow_nan=False)
    assert not controller.step(image,mask,mask,None,2.).speed
    # Regression for a transverse line blocking all arcs.
    front = image.copy()
    cv2.line(front,(0,350),(639,350),(20,55,230),15)
    line = (front[:,:,2]>0).astype('uint8')
    for variant in ['A','B','clean']:
        c = control.LaneController(cfg,.12,variant=variant)
        for t in [.1,.2]:
            c.junction.observe(t,('turn_right_only',1,.2,.33))
        assert not c.step(front,line,line,None,.25).speed
        assert c.diagnostics['stop_reason']=='FOOTPRINT_BLOCKED', c.diagnostics
    print('Mirror, bounded memory, blank frame, blocked turn and JSON verified')


def detour():
    j=control.Junction()
    for t in (0.,.3):
        j.observe(t,('no_entry',0,.20,.44))
    for t in (.4, .9, 1.4, 1.9):
        j.update(t,1,.04,4,True,track_detour=True)
    assert j.committed is not None and j.rule[0]=='no_entry'
    j.update(2.,1,.32,2,True,track_detour=True)
    for t in (2.1,2.2,2.3):
        j.update(t,1,.04,5,True,track_detour=True)
    assert j.committed is None and j.rule is None
    print('No-entry detour remains active until a turn is observed')


def glare():
    # Synthetic zebra bars under a pink cast. The mask detector can still protect a
    # real connected line, and a saturated transverse boundary must still block.
    f = np.full_like(image,(60,55,75))
    for x in range(70,600,68):
        cv2.rectangle(f,(x,352),(x+30,392),(203,174,241),-1)
    noisy = control.orange_support(f,mask,mask)
    cleaned = control.orange_support(f,mask,mask,clean=True)
    assert noisy.sum()>0 and cleaned.sum() < noisy.sum()
    model = np.ones_like(mask)
    np.testing.assert_array_equal(control.orange_support(f,model,mask),
                                  control.orange_support(f,model,mask,clean=True))
    cv2.line(f,(0,380),(639,380),(20,50,235),14)
    c = control.LaneController(cfg,.12,variant='clean')
    assert c.step(f,mask,mask,[],.2).speed==0
    assert c.diagnostics['stop_reason']=='FOOTPRINT_BLOCKED'
    assert c.diagnostics['blocker']['at_m']<.24
    assert len(c.diagnostics['blocker']['approx_uv'])==2
    assert c.step(image,mask,mask,None,.3).speed==0
    print('Pink bars, model-backed paint, real boundary, blank image and contact location verified')


def packets():
    sys.path.insert(0,str(root.parent/'jetson'))
    from camera_drive_test import ros_command, may_snapshot, snapshot_event, main
    # The previous six images were all captured before the right arrow appeared.
    left = ('turn_left_only',-1,.17,.48)
    right = ('turn_right_only',1,-.18,.54)
    first = snapshot_event(left,True,False,.01,5.,0,set())
    assert first and first[1] == 'blocked'
    assert snapshot_event(right,True,False,0.,.1,30,{first}) == ((right[0],1),'blocked')
    assert snapshot_event(right,False,False,0.,.1,30,{first},True)[1]=='different'
    key = (right[0], 1)
    assert snapshot_event(right,False,True,0.,.1,30,{(key,'sign')},short_turn=True) == (key,'short_turn')
    assert snapshot_event(right,False,True,0.,.1,30,{(key,'sign'),(key,'short_turn')},short_turn=True) is None
    assert may_snapshot(True,True,0.,1.,2)
    assert not may_snapshot(True,True,0.,.45,2)
    assert not may_snapshot(True,True,0.,2.,30)
    assert may_snapshot(True,False,8.,11.,30)
    assert not may_snapshot(False,False,8.,11.,30)
    for arg in ('--trace-arcs','--shadow-b','--compare-original','--compare-clean','--compare-last','--compare-mask'):
        with mock.patch.object(sys,'argv',['camera_drive_test.py',arg,'--drive','--camera-checked']), mock.patch('sys.stderr'):
            try:
                main()
            except SystemExit as e:
                assert e.code == 2
            else:
                raise AssertionError('motor + debug flags should fail')
    command=control.Decision(.12,.28,'right','follow',[],.5)
    assert ros_command(command,.2) == b'0.120 -0.2800\n'
    assert ros_command(command,.6) == b'0 0\n'
    assert ros_command(control._stop('lane_unseen'),.1) == b'0 0\n'
    print('ROS sign and zero command on stale or invalid path verified')


def writer_queue():
    from camera_drive_test import SnapshotWriter
    import tempfile
    import threading
    gate = threading.Event()
    with tempfile.TemporaryDirectory() as folder:
        writer = SnapshotWriter(Path(folder))
        save = writer._save
        def delayed_save(*args):
            assert gate.wait(5.)
            save(*args)
        writer._save = delayed_save
        color = image.copy()
        color[0,0] = (7,8,9)
        raw, ref = mask.copy(), mask.copy()
        raw[0,0], ref[0,1] = 1, 1
        paint = np.zeros((240,320), np.uint8)
        paint[1,1] = 1
        try:
            assert writer.submit('one', color, raw, ref, paint)
            color.fill(0)
            raw.fill(0)
            ref.fill(0)
            paint.fill(0)
            assert writer.submit('two', color, raw, ref, paint)
            assert not writer.submit('three', color, raw, ref, paint)
        finally:
            gate.set()
            writer.close()
        actual = cv2.imread(str(Path(folder)/'one_mask.png'))
        np.testing.assert_array_equal(actual[0,0], [255,0,0])
        np.testing.assert_array_equal(actual[0,1], [0,255,0])
        np.testing.assert_array_equal(actual[2,2], [0,0,255])
        np.testing.assert_array_equal(cv2.imread(str(Path(folder)/'one.png'))[0,0], [7,8,9])
        assert (Path(folder)/'two_mask.png').exists()
        assert not (Path(folder)/'three.png').exists()
    print('Bounded PNG writer, copied buffers, B/G/R masks and queue shutdown verified')


def recorded_stop(folder):
    """Reproduce the blocker using the saved JPEG, then isolate the effect of paint."""
    from camera_preview_runtime_v2.backend import open_preview_models
    from preview_vision import refine_orange_edge
    config=json.loads((models/'camera_ground.json').read_text(encoding='utf-8-sig'))
    rows={r['frame']:r for r in map(json.loads,(folder/'decisions.jsonl').read_text().splitlines())}
    assert len(rows)==540 and not any(r['speed'] for k,r in rows.items() if k>=228)
    right=[k for k,r in rows.items() if r['branch']=='right']
    assert len(right)==254 and right[0]==254
    assert all(rows[i]['perception']['branch_clear_m']==0 for i in right)
    # Rule is injected, not inferred from future images. There is no photo at frame 254.
    with open_preview_models(models,.24) as (model,_,_):
        for number in (9,53,95,136,187,234):
            frame=cv2.imread(str(folder/rows[number]['stop_image']))
            raw=model(frame)
            ref=refine_orange_edge(frame,raw)
            for rule_id in ([234,254] if number==234 else [number]):
                rule=tuple(rows[rule_id]['rule'])
                for filtering in [False,True]:
                    paint=control.orange_support(frame,raw,ref,clean=filtering)
                    for variant in ('A','clean'):
                        c=control.LaneController(config,.12,variant=variant)
                        c.junction.observe(.1,rule)
                        c.junction.observe(.3,rule)
                        with mock.patch.object(control,'orange_support',return_value=paint):
                            d=c.step(frame,raw,ref,None,.4)
                        if number in (95,136,234) and not filtering:
                            assert d.speed==0 and c.diagnostics['blocker']['at_m']==0.
                        if rule_id==254 and filtering:
                            assert d.branch=='right' and d.steering>0 and d.status=='short_turn'
                            assert abs(d.clearance-.48)<1e-6
                        print('image',number,'rule',rule_id,'filter',filtering,'planner',variant,
                              d.status,round(d.steering,4),round(d.clearance,2))


def recorded_clean(archive):
    """Check the lossless snapshots from the 064721 trial against both builds."""
    from evaluate_lane_control import compare_record
    samples = {r['frame']: r for r in compare_record(archive)}
    assert len(samples) == 35
    assert all(s['clean_prev']['clear_m'] == s['clear_m'] for s in samples.values())
    assert sum(s['reproduced'] for s in samples.values()) >= 34
    for frame in (36, 40, 341, 367, 465):
        before, after = [samples[frame][k] for k in ('clean_prev','clean')]
        assert before['speed'] == 0 and after['speed'] > 0
        assert after['branch']=='right' and after['steering'] > 0 and after['selected_m'] >= .24
    for frame in (66, 92, 105, 188, 191, 295, 376, 418):
        assert samples[frame]['clean']['speed'] == 0
    print('Recorded masks, right turn, real borders and missing edge support verified')


def check_turn_entry(archive):
    from evaluate_lane_control import compare_record
    samples = {s['frame']: s for s in compare_record(archive)}
    first = samples[15]
    assert first['clean_r2']['status'] == 'approach_branch'
    assert first['clean']['status'] == 'short_turn' and first['clean']['branch'] == 'right'
    assert first['clean']['steering'] >= .15 and first['clean']['selected_m'] >= .32
    for frame in (26, 31, 56, 91):
        assert samples[frame]['clean']['speed'] == 0
        assert samples[frame]['reproduced']
    assert len(samples) == 35
    print('Recorded right-turn entry and subsequent unsupported arcs verified')


def check_cast_filter(archive):
    from evaluate_lane_control import compare_record
    samples = {s['frame']: s for s in compare_record(archive)}
    assert len(samples) == 58 and all(s['reproduced'] for s in samples.values())
    entry = samples[310]
    assert entry['clean_r2']['status'] == 'approach_branch'
    assert entry['clean_r3']['status'] == entry['clean']['status'] == 'short_turn'
    for frame in (17, 29, 51, 82, 309, 322, 348):
        assert samples[frame]['clean_r3_pc']['speed'] == 0
        assert samples[frame]['clean']['speed'] > 0
    assert samples[322]['clean']['branch'] == 'right'
    assert samples[322]['clean']['steering'] > 0
    for frame in (161, 312, 317, 370, 445, 758):
        assert samples[frame]['clean']['speed'] == 0
    print('072926 saved masks, glare, turn continuity and real boundaries verified')


if __name__ == '__main__':
    geometry()
    rules('A')
    rules('B')
    rules('clean')
    glare()
    detour()
    shadow()
    packets()
    writer_queue()
    if '--stop-log' in sys.argv:
        sys.path.insert(0,str(models))
        recorded_stop(Path(sys.argv[sys.argv.index('--stop-log')+1]))
    if '--cast-log' in sys.argv:
        check_cast_filter(Path(sys.argv[sys.argv.index('--cast-log')+1]))
    if '--turn-log' in sys.argv:
        check_turn_entry(Path(sys.argv[sys.argv.index('--turn-log')+1]))
    if '--clean-log' in sys.argv:
        recorded_clean(Path(sys.argv[sys.argv.index('--clean-log')+1]))
