"""Opt-in reversing at a signed junction, for simulation only."""
import cv2
import gymnasium as gym
import numpy as np

from .env import JetRacerEnv
from .scene import direction, footprint, HEADINGS

CASES = ('visible', 'edge', 'post')
LIMIT = 9  # blocks of four commands, ~0.65 m in total

from runtime.jet5_policy import PULSES, REST, THROTTLE, observe


class JunctionEnv(JetRacerEnv):
    """Signed throttle, randomized sign pose and optional real mesh occlusion.

    Only the reverse task opts in. The original forward PPO action space and
    steering task are unchanged. The rear interlock uses simulated geometry,
    separate from the front camera observation and the learned action choice.
    """
    def __init__(self, split='train'):
        super().__init__(split=split)
        self.cfg['camera'].update(width=320, height=180)
        self.observation_space = gym.spaces.Box(0, 255, (180,320,3), dtype=np.uint8)
        self.scenarios = {k:v for k,v in self.scenarios.items() if 'junction' in v}
        self.action_space = gym.spaces.Box(np.array([-1., -THROTTLE], np.float32),
                                           np.ones(2, np.float32))

    def reset(self, *, seed=None, options=None):
        opts = dict(options or {})
        rng = np.random.default_rng(seed)
        name = opts.get('scenario') or str(rng.choice(list(self.scenarios)))
        opts['scenario'] = name
        original = self.scenarios[name]
        settings = dict(original)
        self.case = opts.get('case') or str(rng.choice(CASES))
        if self.case == 'visible':
            lateral, depth = rng.uniform(.26,.30), rng.uniform(.59,.66)
        elif self.case == 'edge':
            lateral, depth = rng.uniform(.33,.405), rng.uniform(.255,.325)
        elif self.case == 'post':
            lateral, depth = rng.uniform(.43,.465), rng.uniform(.455,.53)
        elif self.case == 'original':
            lateral, depth = None, None
        else:
            raise ValueError(self.case)
        forward = direction(HEADINGS[settings['approach']])
        right = np.array([-forward[1], forward[0]])
        start = np.asarray(self.layout.junctions[settings['junction']]) - forward*1.23
        camera = start + forward*self.cfg['camera']['forward_m']
        if depth is not None:
            settings.update(sign_offset_m=1.23-self.cfg['camera']['forward_m']-.49-depth,
                            sign_right_m=float(lateral))
        objects = list(settings.get('clutter', []))
        if self.case == 'post':
            # A narrow roadside panel blocks the direct line of sight at reset.
            # Its pose stays fixed in the world throughout the episode.
            xy = camera + rng.uniform(.53,.565)*(depth*forward + lateral*right)
            objects.append([*xy, .014, .069, .215, [112,105,93]])
        if opts.get('blocked'):
            xy = start - .14*forward
            objects.append([*xy, .06, .23, .16, [87,90,92]])
        settings['clutter'] = objects
        self.scenarios[name] = settings
        try:
            rgb, info = super().reset(seed=seed, options=opts)
        finally:
            self.scenarios[name] = original
        self.reverse_m = 0.
        self.interlocked = False
        return rgb, info

    def rear_clear(self):
        v = self.vehicle
        # Full straight braking envelope, including the next command and coast.
        margin = .07 + max(abs(self.speed), THROTTLE*v['speed_limit_mps'])*(self.dt+v['motor_tau_s'])
        swept = footprint(self.xy, self.yaw, v['front_m'], v['rear_m']+margin, v['width_m']+.02)
        return not (self.scene.collision(swept) or any(self.layout.contact(swept, False)))

    def step(self, action):
        if np.shape(action) != (2,) or not np.isfinite(action).all():
            raise ValueError('Expected finite [steering, throttle]')
        if action[1] < 0:
            if (not self.rear_clear() or self.reverse_m >= .65 or self.speed > .01
                    or abs(self.steer) > .01 or abs(action[0]) > 1e-6):
                action = [0., 0.]
                self.interlocked = True
        before = self.xy.copy()
        rgb, reward, done, timeout, info = super().step(action)
        # A forward arc can pass 90 degrees. Projection on the initial
        # heading alone would count part of that arc as backing up.
        reverse = float(np.linalg.norm(before-self.xy)) if self.speed < 0 else 0.
        self.reverse_m += reverse
        info.update(reverse_m=self.reverse_m, interlocked=self.interlocked)
        return rgb, reward-2*reverse, done, timeout, info
