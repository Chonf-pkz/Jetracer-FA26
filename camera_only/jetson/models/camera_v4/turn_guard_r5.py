"""Experimental camera-only guard for approximately 90 degree scale-track turns.

Axes in metres at the rear axle. x and yaw positive right. No actuator access.
A command integral acts only as a veto. Visual motion and lane geometry are
required for handover. Distances and thresholds need checking on each car.
"""
import math
import cv2
import numpy as np


ENTRY_RECHECKABLE = ('entry_unverified', 'turn_sign_conflict')
ARROW_APPROACH_LIMIT_M = .22
MAX_CROSSWALK_APPROACH_M = .38


def glare_features(gray):
    """Exclude patches dominated by clipped glare from floor motion matching."""
    bright = (gray >= 234).astype(np.uint8)
    return cv2.boxFilter(bright, cv2.CV_32F, (11, 11)) >= .45


def transverse(view, paint, visible):
    """Find an actual central back boundary AND evidence beyond each side.

    A stripe alone cannot authorize motion. A connected side needs visible
    clear space across the old rail and a continuation of the outer rail.
    Return (forward distance to the far paint, left/right openings).
    """
    # All thresholds below use the 1 cm/cell local grid from GroundView.
    ox, oy = view.ORIGIN
    limit = int(round(view.width * 50))
    if paint.sum() < 28:
        return None, ()
    lines = cv2.HoughLinesP(paint, 1., np.pi/180., 22, minLineLength=31, maxLineGap=5)
    if lines is None:
        return None, ()
    hits = []
    for x1,y1,x2,y2 in lines.reshape(-1,4).tolist():
        if abs(x2-x1)<30 or abs(y2-y1) > .32*abs(x2-x1):
            continue
        if min(x1,x2)>ox+6 or max(x1,x2)<ox-6:
            continue
        slope = (y2-y1)/float(x2-x1)
        c = y1 + (ox-x1)*slope
        if not 27 <= oy-c <= 110:
            continue
        xx = np.arange(-16,17)
        yy = np.rint(c+slope*xx).astype(int)
        if np.count_nonzero(paint[yy[:,None]+np.arange(-2,3), (ox+xx)[:,None]].any(axis=1)) < 25:
            continue
        hits.append((oy-c, -abs(x2-x1), slope))
    if not hits:
        return None, ()
    depth,_,slope = min(hits)
    arms = []
    for side in (-1,1):
        along = side*np.arange(limit-4,limit+16)
        h = np.rint(oy-depth+slope*along).astype(int)
        # Far edge really extends beyond the entrance. It cannot end at a corner.
        support = paint[h[:,None]+np.arange(-3,4), (ox+along)[:,None]].any(axis=1)
        if support.sum()<15 or support[-6:].sum()<3:
            continue
        # Look across the former side edge. A wall, rail, island or unseen
        # connection is not a mouth. Ignore isolated cells only in this test.
        across = side*np.arange(2,limit+11)
        yp = np.rint(oy-depth+slope*across).astype(int)[:,None]+np.arange(7,26)
        xp = (ox+across)[:,None]
        seen = visible[yp,xp] != 0
        hit = paint[yp,xp] != 0
        if (seen.all(axis=0) & ~hit.any(axis=0)).sum()>=6 and not (hit.sum(axis=1)>=7).any():
            arms.append(side)
    return depth/100.,tuple(arms)


def side_corner(view, paint, visible, side):
    """L-shaped far corner of the requested arm in an open intersection."""
    ox,oy=view.ORIGIN
    rail=int(round(50*view.width))
    xs=ox+side*np.arange(rail+1,rail+28)
    rows=np.arange(oy-105,oy-53)
    mask=cv2.dilate(paint, np.ones((5,1),np.uint8))
    side_area = ox+side*np.arange(0,rail+10)
    corner = ox+side*rail
    # Test the continuous side edge and the open channel at the same slope.
    # A strong stripe can otherwise hide a lower-scoring real corner, and a
    # few degrees of yaw can smear an outgoing boundary across several rows.
    candidates = []
    for slope in (0., -.22, -.11, .11, .22):
        edge_rows = rows[:,None]+np.rint(slope*(xs-corner)).astype(int)
        counts = mask[edge_rows,xs].sum(axis=1)
        for i in np.flatnonzero(counts >= 21):
            candidates.append((-int(counts[i]), abs(slope), int(rows[i]), slope))
    for _, _, r, slope in sorted(candidates):
        tip = paint[r-20:r-2,corner-6:corner+7]
        if tip.any(axis=1).sum() < 8 or paint[r-3:r+4,ox-12:ox+13].any():
            continue
        channel = np.arange(r+7,r+26)[:,None]+np.rint(slope*(side_area-corner)).astype(int)
        clear = visible[channel,side_area].all(axis=1) & ~paint[channel,side_area].any(axis=1)
        if clear.sum() >= 9:
            return (oy-r)/100.
    return None


def floor_delta(view, old, new, dt):
    """Incremental yaw and forward translation from matched floor corners.

    Track in camera pixels, fit in ground metres. Reject sparse, inconsistent
    and implausible motion. A missing observation never adds rotation.
    """
    if old is None or not 0. < dt <= .55:
        return None
    h,w = old.shape
    mask = np.zeros_like(old)
    mask[int(h*.49):int(h*.96),int(.06*w):int(.94*w)] = 255
    mask[glare_features(old)] = 0
    a = cv2.goodFeaturesToTrack(old, 100, .012, 6, mask=mask, blockSize=5)
    if a is None or len(a)<7:
        return None
    a=a.reshape(-1,1,2)
    lk = dict(winSize=(17,17), maxLevel=2,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 16, .03))
    b,ok,_ = cv2.calcOpticalFlowPyrLK(old,new,a,None,**lk)
    if b is None:
        return None
    b=b.reshape(-1,1,2)
    back,ok2,_ = cv2.calcOpticalFlowPyrLK(new,old,b,None,**lk)
    if back is None:
        return None
    good = (ok.ravel()!=0) & (ok2.ravel()!=0) & (np.linalg.norm((a-back.reshape(-1,1,2))[:,0],axis=1)<1.1)
    good &= np.isfinite(b[:, 0]).all(axis=1)
    selected = np.flatnonzero(good)
    xy = np.rint(b[selected, 0]).astype(int)
    in_frame = (xy[:, 0] >= 0) & (xy[:, 0] < w) & (xy[:, 1] >= 0) & (xy[:, 1] < h)
    good[selected[~in_frame]] = False
    x, y = xy[in_frame].T
    good[selected[in_frame]] &= ~glare_features(new)[y, x]
    if good.sum()<7:
        return None
    scale = np.float32([w,h])
    p = view.project(a[good,0]/scale)
    q = view.project(b[good,0]/scale)
    good = np.ones(len(p),dtype=bool)
    for pts in (p,q):
        good &= np.isfinite(pts).all(axis=1) & (np.abs(pts[:,0])<.52) & (pts[:,1]>.18) & (pts[:,1]<.84)
    p,q = p[good],q[good]
    if len(p)<7:
        return None
    matrix,inliers = cv2.estimateAffinePartial2D(p,q,method=cv2.RANSAC,
                         ransacReprojThreshold=.012,maxIters=100,confidence=.98,refineIters=6)
    if matrix is None or inliers is None or not np.isfinite(matrix).all():
        return None
    keep = inliers.ravel()!=0
    if keep.sum()<6 or keep.mean()<.62 or np.linalg.norm(np.ptp(p[keep],axis=0))<.17:
        return None
    theta = math.atan2(matrix[1,0],matrix[0,0])
    mag = math.hypot(matrix[1,0],matrix[0,0])
    dx,dy = matrix[:,2]
    if (abs(mag-1.)>.045 or abs(theta)>.64*dt+.015 or abs(dx)>.023
            or not -.012 <= -dy <= .25*dt+.014):
        return None
    return theta, float(-dy), int(keep.sum())


class TurnGuard:
    def __init__(self, view, preference='stop'):
        self.view = view
        self.preference = {'stop':0,'left':-1,'right':1}[preference]
        self.side = 0
        self.entry = None
        self.begin = None
        self.lock_source = None
        self.rearm = -1.
        self.expired = None
        self.last_open = None
        self.open_votes = 0
        self.seq = 0
        self.previous = None
        self.last_t = None
        self.sent = (0.,0.)
        self.model = self.measured = self.forward = self.exit_distance = self.lateral = 0.
        self.flow_count = self.exit_count = 0
        self.exiting = False
        self.last_flow = None
        self.flow = None
        self.target = 0.
        self.request = 0
        self.line = None
        self.arms = ()
        self.phase = 'idle'
        self.conflict_count = 0
        self.conflict_at = None
        self.conflict_forbidden = False
        self.recheck_observation = None
        self.recheck_at = None
        self.recheck_votes = 0
        self.reconfirmed = False
        self.mouth_kind=None
        self.special_support=False
        self.approach_m=0.
        self.gate_recovery_start_m = None
        self.approach_remaining = 0.
        self.approach_slow = False
        self.center_crosswalk = None
        self.center_crosswalk_votes = 0
        self.checks={}
        self.blocked_since = None

    def start(self, now, side, source):
        self.entry = None
        self.side, self.begin, self.lock_source = int(side), now, source
        self.seq += 1
        self.blocked_since = None
        self.model = self.measured = self.forward = self.exit_distance = self.lateral = 0.
        self.flow_count = self.exit_count = 0
        self.last_flow = None
        self.exiting = False
        self.expired = None
        self.conflict_count = 0
        self.conflict_at = None
        self.conflict_forbidden = False
        self.phase = 'turning'

    def before(self, frame, now):
        self.flow = None
        self.checks={}
        self.reconfirmed = False
        self.request = 0
        self.phase = 'turning' if self.side else 'idle'
        self.target = 0.
        if not self.side:
            if self.entry is not None:
                if self.last_t is None or not 0. < now-self.last_t <= .55:
                    self.expired = 'entry_frame_gap'
                elif not self.expired and now-self.entry[0] > 7.:
                    self.expired = 'entry_unverified'
            if self.entry and self.last_t is not None and 0.<now-self.last_t<=.55:
                self.approach_m+=self.sent[0]*(now-self.last_t)
            self.sent=(0.,0.)
            self.previous = None
            self.last_t = now
            return
        dt = now-self.last_t
        self.last_t = now
        gray = cv2.cvtColor(cv2.resize(frame,(320,240),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY)
        v,angle = self.sent
        if not self.expired and not 0.<dt<=.55:
            self.expired = 'turn_frame_gap'
        if v>0 and not self.expired:
            self.model += self.side * v * dt * math.tan(angle)/self.view.wheelbase
            self.flow = floor_delta(self.view, self.previous, gray, dt)
            if self.flow is not None:
                theta,ds,_ = self.flow
                self.lateral += ds*math.sin(self.measured+self.side*theta/2.)
                self.measured += self.side*theta
                self.forward += ds
                self.flow_count += 1
                self.last_flow = now
                if self.exiting:
                    self.exit_distance += ds
        self.previous = gray
        self.sent = (0.,0.)
        # An upper bound never releases the arrow into ordinary follow.
        if self.expired:
            return
        # Do not resume a tight turn from a single favourable frame after a
        # long standstill (104907, frame 315). Require explicit repositioning.
        if self.blocked_since is not None and now-self.blocked_since >= 1.6:
            self.expired = 'turn_reposition'
        elif now-self.begin>22. or self.measured>math.radians(108) or self.model>math.radians(119):
            self.expired = 'turn_unverified'
        elif self.measured < math.radians(-10):
            self.expired = 'turn_wrong_way'
        elif self.model>math.radians(32)+max(0.,self.measured) or self.measured>self.model+math.radians(34):
            self.expired = 'turn_motion_mismatch'

    def observe(self, obs, now, rule=None, nearest=False):
        """Reconfirm the original instruction only while stopped before starting a turn."""
        if not (self.side or self.entry):
            return False
        held = self.side or self.entry[1]
        forbidden = obs is not None and obs[0] == 'no_entry' and obs[1] == held
        if self.expired:
            if forbidden:
                self.expired = 'turn_prohibited'
                self.conflict_forbidden = True
                return False
            if self.side or not self.entry or self.expired not in ENTRY_RECHECKABLE:
                return False
            # The entry must be for a directional arrow. A different sign or
            # an unobserved frame cannot clear a latched conflict.
            matching = (obs is not None and rule is not None and held in (-1, 1)
                        and rule[0] in ('turn_left_only', 'turn_right_only')
                        and obs[:2] == rule[:2] and obs[1] == held
                        and abs(obs[2]-rule[2]) < .25 and abs(obs[3]-rule[3]) < .30)
            if not matching:
                self.recheck_votes = 0
                self.recheck_observation = self.recheck_at = None
                return False
            prev = self.recheck_observation
            consecutive = (prev is not None and 0. < now-self.recheck_at <= .85
                           and abs(obs[2]-prev[2]) < .18 and abs(obs[3]-prev[3]) < .20)
            self.recheck_votes = self.recheck_votes+1 if consecutive else 1
            self.recheck_observation, self.recheck_at = obs, now
            if self.recheck_votes < 3:
                return False
            # Keep the used approach distance. plan() still requires an
            # observed opening and/or usable current arcs before allowing motion.
            self.entry = (now, held, self.entry[2])
            self.expired = None
            self.conflict_count = 0
            self.conflict_at = None
            self.conflict_forbidden = False
            self.recheck_votes = 0
            self.recheck_observation = self.recheck_at = None
            self.reconfirmed = True
            return True

        if nearest and not forbidden:
            if self.side:
                # Other arrows can appear as the camera rotates into the
                # outgoing lane. Keep the turn that already started.
                self.conflict_count = 0
                self.conflict_at = None
                self.conflict_forbidden = False
                return False
            if obs is not None and rule is not None and obs[:2] == rule[:2]:
                self.recheck_observation = self.recheck_at = None
                self.recheck_votes = 0
                self.conflict_count = 0
                self.conflict_at = None
                self.conflict_forbidden = False
                return True
            # A new, closer on-lane arrow may replace the current instruction
            # before turning. Keep the consumed approach distance.
            if (obs is not None and rule is not None and obs[0].endswith('_only')
                    and math.hypot(obs[2],obs[3]) <= math.hypot(rule[2],rule[3]) + .05):
                prev = self.recheck_observation
                consistent = (prev is not None and obs[:2] == prev[:2]
                              and 0. < now-self.recheck_at <= .85
                              and math.hypot(obs[2]-prev[2],obs[3]-prev[3]) < .18)
                self.recheck_votes = self.recheck_votes+1 if consistent else 1
                self.recheck_observation, self.recheck_at = obs, now
                if self.recheck_votes >= 2:
                    self.entry = ((self.entry[0],obs[1],'seek')
                                  if obs[1] else None)
                    self.last_open, self.open_votes = None, 0
                    self.recheck_votes = 0
                    self.recheck_observation = self.recheck_at = None
                    self.conflict_count = 0
                    self.conflict_at = None
                    self.conflict_forbidden = False
                    return True
                return False
            self.recheck_votes = 0
            self.recheck_observation = self.recheck_at = None
        conflict = obs is not None and (
            forbidden or (not nearest and (obs[0] == 'ambiguous'
            or (self.entry and obs[0].endswith('_only') and obs[1] != held))))
        consecutive = self.conflict_at is not None and 0. < now-self.conflict_at <= .85
        self.conflict_count = (self.conflict_count+1 if consecutive else 1) if conflict else 0
        self.conflict_at = now if conflict else None
        self.conflict_forbidden = conflict and (forbidden or (consecutive and self.conflict_forbidden))
        if self.conflict_count >= 2:
            self.expired = 'turn_prohibited' if self.conflict_forbidden else 'turn_sign_conflict'
        return False

    def describe(self):
        return dict(id=self.seq, side=int(self.side), phase=self.phase, source=self.lock_source,
                    requested=int(self.request), far_y_m=None if self.line is None else round(self.line,3),
                    open_sides=list(self.arms), votes=self.open_votes, mouth_kind=self.mouth_kind,
                    lateral_m=round(self.lateral,3), support_from_mouth=bool(self.special_support),
                    predicted_deg=round(math.degrees(self.model),2),
                    visual_deg=round(math.degrees(self.measured),2),
                    visual_distance_m=round(self.forward,3), flow_count=self.flow_count,
                    inliers=self.flow[2] if self.flow is not None else 0,
                    approach_m=round(self.approach_m,3), checks=self.checks,
                    target_rad=round(self.target,4), exit_count=self.exit_count,
                    exit_m=round(self.exit_distance,3), fault=self.expired,
                    entry_phase=self.entry[2] if self.entry else None,
                    entry_reconfirmed=self.reconfirmed, recheck_votes=self.recheck_votes)

    def gap(self,reason):
        if self.side or self.entry:
            self.expired=reason
        self.sent=(0.,0.)

    def record(self,frame,now,decision):
        if self.entry and not self.side:
            self.sent=(decision.speed,decision.steering)
        if self.side:
            if self.previous is None:
                self.previous=cv2.cvtColor(cv2.resize(frame,(320,240),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY)
            self.sent=(decision.speed,decision.steering)
            if decision.speed > 0.:
                self.blocked_since = None
            elif self.blocked_since is None:
                self.blocked_since = now
            if decision.speed<=0.:
                self.exit_count=0
                self.exit_distance=0.
                self.exiting=False

    def plan(self, ctl, paint, crossings, now, rule, viable, short, travel, pairs, singles,
             cross, score, recent, lane_fit, refined=None):
        """Return a hard subset of the current checked arcs, or None for nominal lane following."""
        a=ctl.arcs
        immediate=a.delay==0.
        blank=np.zeros_like(viable,dtype=bool)
        self.line,self.arms=transverse(self.view,paint,ctl.visible_by_shape)
        direct = rule and rule[0] in ('turn_left_only','turn_right_only')
        straight = rule and rule[0]=='straight_only'
        forbidden = rule[1] if rule and rule[0]=='no_entry' else None
        self.mouth_kind='tee' if self.line is not None else None
        self.special_support=False
        self.approach_slow = False
        self.approach_remaining = 0.
        if self.line is None and (direct or self.side):
            direction=self.side or rule[1]
            branch_y=side_corner(self.view,paint,ctl.visible_by_shape,direction)
            if branch_y is not None:
                self.line,self.arms,self.mouth_kind=branch_y,(direction,),'cross'
        def hold(reason):
            self.phase=reason
            return blank.copy(), reason, self.side or self.request
        if self.expired:
            return hold(self.expired)
        if self.conflict_forbidden:
            return hold('turn_prohibited_pending')
        if not self.side and rule and rule[0]=='ambiguous':
            return None
        if not self.side:
            if direct and self.recheck_votes and not self.expired:
                self.request = self.entry[1]
                return hold('confirm_nearest_sign')
            if self.line is not None and self.line<1.05:
                if (self.last_open and self.arms==self.last_open[0] and
                    abs(self.line-self.last_open[1])<.10 and 0.<now-self.last_open[2]<.45):
                    self.open_votes+=1
                else:
                    self.open_votes=1
                self.last_open=(self.arms,self.line,now)
            else:
                self.open_votes=0
                self.last_open=None
            gate=self.line is not None and self.line<=1.04
            lost_gate = self.entry is not None and self.entry[2] in ('gate','rule') and not gate
            if lost_gate and not direct:
                return hold('entry_lost')
            if gate:
                # An unsigned single bend already followed by the ordinary
                # lane tracker is not an instruction to turn through 90 deg.
                if (rule is None and not self.entry and len(self.arms)==1
                        and ctl.last*self.arms[0]>.18):
                    return None
                # A T may have zero forward continuation. Never cut the bar.
                if rule is not None and self.entry is None and self.open_votes>=2:
                    # Losing the sign while stopped must not permit a forbidden fallback.
                    self.entry=(now,rule[1] if direct else 0,'rule')
                if straight:
                    return hold('straight_closed')
                legal=[k for k in self.arms if k!=forbidden]
                if self.entry and self.entry[1]:
                    self.request=self.entry[1]
                elif direct:
                    self.request=rule[1]
                elif (forbidden is None and len(ctl.diagnostics.get('side_bars',{}))==2):
                    self.request=self.preference
                elif len(legal)==1:
                    self.request=legal[0]
                elif self.preference in legal:
                    self.request=self.preference
                if not legal:
                    return hold('tee_no_opening')
                if not self.request:
                    return hold('tee_choose_route')
                if self.request not in legal:
                    return hold('tee_wrong_side')
                if self.open_votes<2:
                    return hold('tee_confirm')
                if rule is None and ctl.junction.votes==1 and now-ctl.junction.observed_at<.85:
                    return hold('tee_sign_pending')
                if rule is not None and (self.entry is None or self.entry[2]!='gate'):
                    self.entry=(now,self.request,'gate')
                if self.mouth_kind=='tee':
                    radius_min=self.view.wheelbase/math.tan(self.view.max_steer)
                    need=math.hypot(radius_min+self.view.half_width+.025,self.view.wheelbase+.035)+.021
                    self.checks['tangent_estimate_m']=round(need,3)
                    # One cell quantization. Tighter cases require repositioning.
                    if self.line+.01<need:
                        return hold('tee_too_close')
                # Give the steering actuator a 6 cm lead on a confirmed T.
                # A shorter corner still has to pass the tangent and sweep checks.
                lead = .06 if self.mouth_kind == 'tee' else 0.
                self.checks['start_at_m'] = round(self.view.width/2. + .465 + lead, 3)
                if self.line > self.view.width/2. + .465 + lead:
                    # The rear axle has not reached the tangent. Advance only
                    # on a repeatedly observed, open and collision-checked entry.
                    self.special_support=True
                    if self.entry is not None:
                        self.approach_remaining = max(0., MAX_CROSSWALK_APPROACH_M-self.approach_m)
                        if self.approach_remaining < .01:
                            return hold('entry_blocked')
                    self.phase='align_mouth'
                    move=immediate & (np.abs(a.steer)<=.075) & (travel>=.40) & a.visible_prefix
                    score-=9.*np.abs(a.steer)
                    return move,'align_mouth' if move.any() else 'entry_blocked',self.request
                source=self.mouth_kind
            elif direct:
                self.request = rule[1]
                # Bars indicate an intersection is nearby. They do not show that
                # the car can enter the required branch at its current position.
                matching_crossing = self.request in crossings
                if not matching_crossing and -self.request in crossings:
                    return hold('mouth_conflict')
                center_ahead = 0 in crossings and .255 <= crossings[0][1] <= .62
                if not (self.entry or rule[3] > .575 or center_ahead or matching_crossing):
                    return hold('await_mouth')
                used = self.approach_m if self.entry else 0.
                remaining = ARROW_APPROACH_LIMIT_M - used
                stripe = crossings.get(0)
                stripe_confirmed = False
                if stripe is not None and abs(stripe[0]) <= .22 and stripe[1] >= .32:
                    prev = self.center_crosswalk
                    continuous = (prev is not None and 0. < now-prev[0] <= .60
                                  and abs(stripe[1]-prev[1]) <= .12
                                  and abs(stripe[0]-prev[2]) <= .12)
                    self.center_crosswalk_votes = self.center_crosswalk_votes+1 if continuous else 1
                    self.center_crosswalk = (now,stripe[1],stripe[0])
                    stripe_confirmed = self.center_crosswalk_votes >= 2
                else:
                    self.center_crosswalk = None
                    self.center_crosswalk_votes = 0
                if lost_gate:
                    if self.gate_recovery_start_m is None:
                        self.gate_recovery_start_m = used
                    if not stripe_confirmed:
                        return hold('entry_lost')
                    recovered_m = max(0., used-self.gate_recovery_start_m)
                    remaining = min(.06-recovered_m, stripe[1]-.30, remaining)
                    self.approach_slow = True
                elif stripe_confirmed:
                    # A repeatedly observed crossing allows a little more
                    # approach, keeping its mark ahead of the car. This still
                    # needs a fresh swept path and cannot authorize the turn.
                    extension = min(MAX_CROSSWALK_APPROACH_M-used,stripe[1]-.38)
                    if extension > remaining:
                        remaining = extension
                        self.approach_slow = True
                near = immediate & (np.abs(a.steer) <= .075)
                move = viable & near & (travel >= .40) & (pairs >= 3) & a.visible_prefix
                if not move.any() and stripe_confirmed and recent:
                    # At the entrance paired samples can briefly disappear.
                    # Require current paired or coherent single-rail evidence.
                    one_rail = ctl._single_edge_paths(now,travel,pairs,None)[0]
                    move = near & (travel >= .32) & a.visible_prefix & ((pairs >= 2) | one_rail)
                    self.approach_slow = True
                if not move.any() and stripe_confirmed and stripe[2] >= 6 and refined is not None:
                    # One rail may be washed out close to the car. Accept a
                    # short correction only with fresh paint matched to the other rail.
                    model = cv2.resize(refined.astype(np.uint8, copy=False), (320, 240),
                                       interpolation=cv2.INTER_NEAREST)
                    rail = ctl._single_edge_paths(now, travel, pairs, self.view.raster(model), approach=True)[0]
                    move = near & viable & rail & (travel >= .34) & (pairs >= 1) & (singles >= 3)
                    if move.any():
                        remaining = min(remaining, .06-used, stripe[1]-.30)
                        self.approach_slow = True
                        self.checks['approach_single_rail'] = True
                self.approach_remaining = max(0.,remaining)
                self.checks['approach_remaining_m'] = round(self.approach_remaining,3)
                self.checks['approach_paths'] = int(move.sum())
                self.checks['approach_clear_m'] = round(float(travel[near].max()),3)
                self.checks['approach_pairs'] = int(pairs[near & (travel >= .32)].max()) if (near & (travel >= .32)).any() else 0
                if remaining < .01:
                    return hold('entry_lost' if lost_gate else 'await_mouth')
                if not move.any():
                    return hold('approach_blocked')
                if self.entry is None:
                    self.entry = (now, self.request, 'seek')
                    self.approach_m = 0.
                self.phase = 'approach_branch'
                return move,'approach_branch',self.request
            else:
                return None
            side=self.request
        else:
            side=self.side
            self.request=side
            source=self.lock_source
        recent_visual=(self.last_flow is not None and now-self.last_flow<=.42)
        # Command time or a reappearing straight lane alone cannot complete a turn.
        ready=(self.side and self.measured>=math.radians(69) and self.model>=math.radians(59)
               and self.forward>=.31 and self.flow_count>=5 and recent_visual)
        if ready:
            line=lane_fit(self.view,paint)
            if line is not None:
                poly,near,far=line
                xnear=float(np.polyval(poly,near))
                xfar=float(np.polyval(poly,far))
                slope=(xfar-xnear)/(far-near)
                aligned=abs(xnear)<.14 and abs(xfar)<.17 and abs(slope)<.36
                choices=viable & immediate & (pairs>=3) & (travel>=.34) & (np.abs(a.steer)<=.15)
                if aligned and choices.any():
                    # Target center in the outgoing lane, using only immediate paths.
                    y=min(.46,far)
                    x=float(np.polyval(poly,y))
                    self.target=float(np.clip(math.atan2(2*self.view.wheelbase*x,x*x+y*y),-.15,.15))
                    score-=7.*np.abs(a.steer-self.target)
                    self.phase='verify_exit'
                    return choices,'verify_exit',side
        self.exit_count=0
        self.exit_distance=0.
        self.exiting=False
        if self.measured>=math.radians(96) or self.model>=math.radians(105):
            return hold('exit_not_visible')
        # Select radius from the transverse edge; otherwise prefer a 43 cm
        # center arc for a 60 cm lane, bounded by measured steering capability.
        radius=self.view.width*.72
        if source in ('tee','cross') and self.line is not None and (not self.side or self.model<.20):
            radius=max(.20,self.line-self.view.width/2.)
            if source == 'tee':
                radius=min(radius,.465)
        goal=min(self.view.max_steer,math.atan(self.view.wheelbase/radius))
        if (self.side and source == 'tee' and self.measured < math.radians(50)
                and recent_visual and self.flow_count >= 3 and self.model-self.measured > math.radians(6)):
            # When the visual rotation lags, prefer a tighter currently visible
            # arc. The mismatch veto and the exit tests remain unchanged.
            goal = self.view.max_steer
            self.checks['yaw_lag'] = True
        if self.measured>math.radians(62):
            goal*=max(.4,min(1.,(math.pi/2-self.measured)/.45))
        self.target=side*goal
        route=immediate & (a.branch==side)
        # Even if a shallow, straight-looking path scores well, do not take
        # it during the bend. Only a current visible swept prefix may be used.
        options=route & (a.steer*side>=max(.149,goal-.105)) & (travel>=.24)
        options &= a.visible_prefix
        allowed=viable | short
        # A positively detected transverse outer edge is side evidence when
        # paired edges are absent. No clearing of paint or extrapolated path.
        self.special_support=(source in ('tee','cross') and side in self.arms and self.open_votes>=2)
        if self.special_support:
            allowed=allowed | ((travel>=.30) & (singles>=2))
        self.checks.update(n_sweep=int(options.sum()),n_supported=int((options&allowed).sum()),
                           max_turn_clear_m=round(float(travel[route].max()),3) if route.any() else 0.)
        options &= allowed
        if not self.side:
            options &= ((pairs>=2) | cross | ((singles>=3)&(travel>=.32)) |
                        (self.special_support & (singles>=2) & (travel>=.30)))
        # Apply the final edge-quality gate before choosing the best arc.
        # Otherwise a weaker winner can force a stop despite a checked alternative.
        if not recent:
            edge_quality=(pairs>=2)|cross|(singles>=3)|(short & ~viable)
            if self.special_support:
                edge_quality|=singles>=2
            # A short arc already passed the visible-prefix and consistent-angle
            # tests. Retain it only during confirmed motion with real current edges.
            if self.side and recent_visual and self.flow is not None and self.measured>.035:
                edge_quality|=short & (singles>=2) & (travel>=.32) & (np.abs(a.steer-ctl.last)<=.08)
            options &= edge_quality
        self.checks["n_checked"]=int(options.sum())
        if not options.any():
            return hold('turn_no_checked_arc')
        # Use the curvature of the chosen immediate arc. Avoid rewarding
        # zero-angle lead segments that would move the mouth forward again.
        score-=10.*np.abs(a.steer-self.target)
        self.phase='turning'
        return options,'turning',side

    def accepted(self, ctl, now, status, side):
        if status=='turning' and not self.side:
            self.start(now,side,self.mouth_kind)
            ctl.junction.committed=now
        elif status=='verify_exit':
            self.exiting=True
            self.exit_count+=1
            # Require the estimated tail to clear the original lane edge.
            tail=.035*abs(math.sin(self.measured))+self.view.half_width*abs(math.cos(self.measured))
            if (self.exit_count>=4 and self.exit_distance>=.065 and
                    self.lateral>=self.view.width/2.+tail+.015 and
                    self.measured>=math.radians(74) and self.model>=math.radians(64)):
                self.phase='exit_confirmed'
                self.side=0
                self.sent=(0.,0.)
                self.rearm=now+.7
                self.last_open=None
                self.approach_m=0.
                self.gate_recovery_start_m=None
                self.open_votes=0
                self.previous=None
                return True
        return False



def side_stripes(view,frame,support):
    """Identify repeated horizontal white bars before BEV merges their rims.

    A genuine bar sequence needs perspective, orientation, spacing, colour and
    floor-coordinate agreement. Only its local pink/white rims are candidates
    for suppression. Protect orange and warm linear features.
    """
    h,w=frame.shape[:2]
    if (w,h)!=(640,480):
        return support,{},0
    top=220
    img=frame[top:424]
    hsv=cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
    gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    bright=((gray>=126)&(hsv[:,:,1]<=96)&
            (cv2.subtract(gray,cv2.blur(gray,(7,15)))>=25)).astype(np.uint8)
    contours=cv2.findContours(bright,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[-2]
    bars=[]
    for c in contours:
        (x,y),size,angle=cv2.minAreaRect(c)
        a,b=max(size),min(size)
        if not (8<=a<=75 and 1.3<=b<=16 and a>=1.7*b and cv2.contourArea(c)>=a*b*.40):
            continue
        direction=math.radians(angle+(90. if size[1]>size[0] else 0))
        lean=math.tan(direction)
        if abs(lean)>.60:
            continue
        bars.append((x,y+top,lean,c))
    if len(bars)<6 or len(bars)>180:
        return support,{},0
    pts=view.project([[x/w,y/h] for x,y,_,_ in bars])
    marks=np.zeros_like(gray)
    found={}
    for side in (-1,1):
        ids=[j for j,(x,y) in enumerate(pts) if .19<side*x<.48 and .23<y<.94]
        ids.sort(key=lambda j:bars[j][1])
        best=[]
        for j in ids:
            line=[j]
            for k in ids:
                x,y,lean,_=bars[k]
                xx,yy,old,_=bars[line[-1]]
                dy=y-yy
                if (dy<3. or dy>20. or not .40<(x-xx)*side/dy<3.6 or
                        abs(lean-old)>.24 or abs(lean-bars[j][2])>.32 or
                        not .006<pts[line[-1],1]-pts[k,1]<.080 or
                        abs(pts[k,0]-pts[j,0])>.115):
                    continue
                line.append(k)
            if len(line)>len(best) and pts[j,1]-pts[line[-1],1]>=.085:
                best=line
        if len(best)<6:
            continue
        where=np.asarray([bars[j][:2] for j in best])
        yy=where[:,1]
        residual=np.polyval(np.polyfit(yy,where[:,0],1),yy)-where[:,0]
        if np.abs(residual).max()>6 or np.ptp(yy)<29.:
            continue
        xc,yc=np.median(pts[best],axis=0)
        found[side]=(float(xc),float(yc),len(best))
        cv2.drawContours(marks,[bars[j][3] for j in best],-1,1,-1)
    if not found:
        return support,{},0
    region=np.zeros((h,w),np.uint8)
    region[top:424]=cv2.dilate(marks,np.ones((11,13),np.uint8))
    region=cv2.resize(region,(320,240),interpolation=cv2.INTER_AREA)
    b,g,r=cv2.split(cv2.resize(frame,(320,240),interpolation=cv2.INTER_AREA).astype(np.int16))
    # Retain a margin around saturated or orange-core features.
    # Saturated red/orange pixels and coherent warm ridges are protected.
    core=(r-b>=72)|((r-b>=51)&(b-g<=3))|((r-g>=78)&(b-g<14))
    dense=cv2.boxFilter(core.astype(np.uint8),-1,(3,3),normalize=False)
    protected=(r-b>=78)|(dense>=4)
    # Only where the repeated white bars were directly located in this frame.
    remove=(region>0)&~protected&(support>0)
    result=support.copy()
    result[remove]=0
    return result,found,int(remove.sum())
