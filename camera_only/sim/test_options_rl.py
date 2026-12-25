"""Regression tests for the simulator-only option policy."""
import unittest

import numpy as np

from .options_rl import Policy, clean, make_weights
from .env import JetRacerEnv
from .option_vision import classify


class OptionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.env = JetRacerEnv(split='train')
        cls.weights = make_weights(cls.env)

    def test_no_image_no_motion(self):
        frame = np.zeros((90,160,3), np.uint8)
        self.assertEqual(classify(frame)[0], 'stop')
        self.assertFalse(Policy(frame, self.weights).ready(frame))

    def test_red_latched_through_blackout(self):
        e = self.env
        red, _ = e.reset(seed=35,options={'scenario':'a_right_signal', 'camera_profile':'nominal'})
        dark = e.camera.render(e.xy,e.yaw,'dark')
        green = e.camera.render(e.xy,e.yaw,'green')
        policy = Policy(red, self.weights)
        self.assertEqual(policy.option, 'right')
        self.assertEqual([policy.ready(rgb) for rgb in (red,dark,green,dark,green,green)],
                         [False,False,False,False,False,True])
        commands = np.array([policy.drive() for _ in range(100)])
        self.assertTrue((commands[:,0] > .8).any())
        self.assertTrue(np.all(np.abs(commands)<=1))

    def test_completed_with_event_not_clean(self):
        info = dict(completed=1, collisions=0, red_lights=0, wrong_branch=0, line_contacts=0)
        self.assertTrue(clean(info))
        for key in info:
            self.assertFalse(clean(dict(info, **{key:1-info[key]})))

    def test_conflict_stops(self):
        class Conflict:
            def detect(self, bgr):
                return [{'class':'turn_right_only', 'bbox':[100,40,120,60]}]

        image, _ = self.env.reset(seed=123,options={'scenario':'a_left','camera_profile':'nominal'})
        self.assertEqual(Policy(image,self.weights).option, 'left')
        self.assertFalse(Policy(image,self.weights,Conflict()).ready(image))
