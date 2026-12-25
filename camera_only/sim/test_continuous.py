"""Independent checks for continuous driving and rendered feedback."""
import unittest
import json

import numpy as np

from .continuous import Driver, episode
from .course import BASE, Trial, World
from .fit_continuous import PRIOR
from .registration import Registration


class ContinuousTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.w = World('1.80')
        cls.est = Registration(cls.w)
        cls.weights = json.loads(BASE.read_text())

    def test_same_route_different_dynamics(self):
        w = self.w
        def drive(effect):
            w.spawn(Trial(5110,w.track,effect))
            points = np.array(w.signs)
            rgb = w.image()
            for _ in range(18):
                w.step(.25,.55)
            return points, rgb, w.xy, w.yaw
        p,r,x,h = drive('control')
        for effect in ('glare','bias','slip','combined'):
            q,s,y,k = drive(effect)
            np.testing.assert_allclose(p,q)
            self.assertEqual(np.array_equal(r,s),effect in ('bias','slip'))
            self.assertEqual(np.allclose(x,y),effect=='glare')

    def test_no_invisible_direction(self):
        w = self.w
        w.spawn(Trial(5101,w.track,'control'))
        d = Driver(self.est,self.weights,w.track,4)
        _,gas,_ = d.control(np.zeros((180,320,3),np.uint8),PRIOR)
        self.assertIsNone(d.turn)
        self.assertEqual(d.readings,[])

    def test_one_physical_trajectory(self):
        w = self.w
        result = episode(w,self.est,Trial(5100,w.track,'control'),self.weights,PRIOR)
        self.assertTrue(result['clean'],result)
        self.assertEqual(result['crossed'],4)
        self.assertEqual(result['expected'],result['read'])
        self.assertAlmostEqual(w.t,.1*w.steps)
        self.assertEqual(len(w.path),1+4*w.steps)
        steps = np.linalg.norm(np.diff(w.path,axis=0),axis=1)
        self.assertLessEqual(max(steps),.45*.025+1e-8)
        self.assertTrue(all(m['range_m']>0 for m in result['readings']))
