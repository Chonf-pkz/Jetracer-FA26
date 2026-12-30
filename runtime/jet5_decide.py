"""Bai 3: the LiDAR drives and avoids obstacles, the camera only reads the traffic light.

Joins tools/lidar_drive.Pilot and the V12 light gate. Python 3.6, no ROS, opens no device: the caller brings sweeps
and frames and sends the command. On the car the caller is tools/decide_drive.py, in simulation camera_only/sim/decide.py.

The light can only take speed away. It never steers and never lets the car go where the LiDAR said stop.
see() may run in another thread than decide().
"""
import threading

COMMIT_M = 1.0         # crosswalk to the far side of the junction; the gate counts seconds at camera speed instead
BACKED_OUT_M = 0.15
LIGHT_SLOW_MPS = 0.15  # while a red lamp is ahead
HORIZON_PX = 166.0     # median on jetracer-5, until the white lines of the road give it
LAMP_HEIGHT_RATIO = 2.8  # height above the horizon / lens size: lamps 3.0 to 5.5, the red bag 2.0 to 2.7
CAMERA_LOST_S = 0.5    # no picture for this long: stand still, a red light could not be seen


def make_gate():
    """The light reader that ran on jetracer-5 (V12): lamp colour, crosswalk ahead and the measured horizon.

    The lamp must hang high enough for its size and the crosswalk must be seen twice, because a car that holds for
    something red that is no lamp never leaves. Both come from the recordings of 24/12, where a red shopping bag stood on a table beside the course (docs/bai3-chay-xe.md).
    """
    from .jet5_center_v11 import RoadCenter
    from .jet5_lane_v11 import load_config
    from .jet5_lane_v12 import LightGateV12

    class LightReader(LightGateV12):
        def __init__(self, cfg):
            LightGateV12.__init__(self, cfg)
            self.road = RoadCenter(cfg)  # only its horizon and "this is the outer road" are used, never its steering
            self.horizon = HORIZON_PX
            self.crosswalk_at, self.crosswalk_sure = None, False
            self.outer_filter = False  # it hid the real red of run 201926, met while turning in from the outer road

        def update(self, frame, stamp):
            road = self.road
            road.update(frame, stamp)
            self.horizon = HORIZON_PX if road.horizon is None else road.horizon
            outer = road.center is not None and road.center.source == "yellow"
            hold = LightGateV12.update(self, frame, stamp, self.horizon, False, outer)
            road.hint(self.horizon_hint)
            return hold

        def _choose(self, lamps):
            return LightGateV12._choose(self, [p for p in lamps if self.horizon - p.y >= LAMP_HEIGHT_RATIO * p.h])

        def _decide(self, stamp, turning):
            seen = self.zebra_seen
            if seen == stamp:  # one picture alone can be glare; a second one within half a second confirms it
                self.crosswalk_sure = self.crosswalk_at is not None and stamp - self.crosswalk_at <= 0.5
                self.crosswalk_at = stamp
            unsure = seen is not None and not self.crosswalk_sure
            if unsure:
                self.zebra_seen = None
            LightGateV12._decide(self, stamp, turning)
            if unsure and self.zebra is not None:
                self.zebra_seen = seen

    return LightReader(load_config())


def add_narrow_gap(pilot):
    """Let lidar_drive.Pilot also pass gaps that need an S-bend. lidar_drive.py itself stays as it is."""
    from .narrow_gap import NarrowGap
    pilot.recovery.base = NarrowGap(pilot.eyes)
    return pilot


class DecidePilot(object):
    def __init__(self, pilot, gate, clock, speed_factor=0.87):
        self.pilot, self.gate, self.clock, self.speed_factor = pilot, gate, clock, speed_factor
        self.lock = threading.Lock()  # around the gate only, never while the LiDAR logic searches
        self.seen_at = self.seen_wall = self.sent_at = None
        self.sent = 0.0
        self.committed_m = self.backed_m = 0.0
        self.waiting = False

    @property
    def config(self):
        return self.pilot.config

    def see(self, frame_bgr, stamp, wall=None):
        """stamp is on the clock given to __init__; wall is epoch seconds, for the log."""
        with self.lock:
            self.gate.update(frame_bgr, stamp)
            self.seen_at, self.seen_wall = stamp, wall

    def _travel(self, now):
        """The gate ignores the lamps while the car is inside a junction. End that after COMMIT_M forward, and also
        when the LiDAR logic backs out again: the lamp then counts for the next try."""
        step = 0.0 if self.sent_at is None else min(0.3, now - self.sent_at) * self.sent * self.speed_factor
        if self.gate.state != "committed":
            self.committed_m = self.backed_m = 0.0
            return
        self.committed_m += max(0.0, step)
        self.backed_m += max(0.0, -step)
        if self.committed_m >= COMMIT_M or self.backed_m >= BACKED_OUT_M:
            self.gate.commit_until = now

    def _light(self, now):
        """What the camera said, as one consistent set of log fields, and whether the pictures are too old."""
        gate = self.gate
        blind = self.seen_at is None or now - self.seen_at > CAMERA_LOST_S
        return dict(light_state=gate.state, light_reason=gate.reason, light_color=gate.color, light_hold=gate.hold,
                    light_slow=gate.slow, camera_wall_s=self.seen_wall), blind

    def decide(self, ranges, driving=True):
        now = self.clock()
        with self.lock:
            self._travel(now)
            light, blind = self._light(now)
        if blind or light["light_hold"]:
            if not self.waiting:
                self.pilot.recovery.lost_scan()  # drop a back-up in progress; waiting is not being stuck
            self.waiting = True
            # The sweep still goes through the LiDAR logic, so the log shows both sensors all the time.
            decision, _, _ = self.pilot.decide(ranges, False)
            decision = dict(decision, lidar_state=decision["state"], lidar_reason=decision["reason"], state="stop",
                            reason="camera_lost" if blind else "red_light", linear=0.0, angular=0.0)
            linear = angular = 0.0
        else:
            self.waiting = False
            decision, linear, angular = self.pilot.decide(ranges, driving)
            if light["light_slow"] and linear > LIGHT_SLOW_MPS:
                if not getattr(self.pilot, "turn_gain", None):
                    angular *= LIGHT_SLOW_MPS / linear  # same wheel angle
                linear = LIGHT_SLOW_MPS
        self.sent, self.sent_at = linear if driving else 0.0, now
        return dict(decision, **light), linear, angular

    def lost(self):
        """No sweep: stop."""
        self.sent, self.sent_at = 0.0, self.clock()
        with self.lock:
            light, _ = self._light(self.sent_at)
        decision, linear, angular = self.pilot.lost()
        return dict(decision, **light), linear, angular
