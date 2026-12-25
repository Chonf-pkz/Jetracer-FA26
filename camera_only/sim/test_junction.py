"""Regression tests for signed motion and observation at junctions."""
import unittest

import numpy as np

from .junction import JunctionEnv, observe, THROTTLE, REST
from .reverse_rl import cache_material, fit


class ReverseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.env = JunctionEnv()
        cls.cache = cache_material()
        cls.cache.__enter__()

    @classmethod
    def tearDownClass(cls):
        cls.cache.__exit__(None, None, None)

    def start(self, case='post', seed=7402, blocked=False):
        return self.env.reset(seed=seed, options=dict(scenario='a_straight', case=case,
                              camera_profile='nominal', blocked=blocked))[0]

    def test_random_and_reproducible(self):
        rgb = self.start()
        pos = self.env.scene.sign_xy.copy()
        self.assertTrue(np.array_equal(rgb,self.start()))
        self.start(seed=7486)
        self.assertTrue((abs(self.env.scene.sign_xy-pos)>1e-6).all())

    def test_behind_panel(self):
        env = self.env
        self.assertIsNone(observe(self.start())[1])
        xy = env.xy.copy()
        for throttle in [-THROTTLE]*16 + [0.]*REST:
            rgb, _, done, timeout, info = env.step([0.,throttle])
            self.assertFalse(done or timeout or info['interlocked'])
        self.assertAlmostEqual(float((xy-env.xy)@env.route.forward),.288,places=3)
        self.assertAlmostEqual(info['reverse_m'],.288,places=3)
        self.assertEqual(observe(rgb)[1],'straight')
        self.assertLess(abs(env.speed),.001)

    def test_blocked(self):
        self.start(blocked=True)
        env = self.env
        xy = env.xy.copy()
        for _ in range(4):
            *_, info = env.step([0.,-THROTTLE])
            self.assertTrue(info['interlocked'])
            self.assertEqual(info['collisions'],0)
            self.assertTrue(np.array_equal(env.xy,xy))

    def test_no_negative_projection_on_forward_arc(self):
        self.start()
        env = self.env
        env.yaw += np.pi*.51
        env.step([0.,.1])
        self.assertEqual(env.reverse_m,0.)

    def test_q_can_choose_to_read_or_back_up(self):
        trace = [('blind',None)]+[('readable','left')]*9
        q = fit([dict(trace=trace,truth='left')])[-1]
        self.assertEqual(np.argmax(q['readable']),0)
        self.assertGreater(np.argmax(q['blind']),0)
