"""Simulation-only integration tests for learned steering and traffic controls."""
import json
import unittest
from unittest.mock import patch

import numpy as np

from .course import Trial, direction
from .registration import Registration
from .traffic_world import TrafficWorld, STOP, project, LIGHT
from .traffic_rl import PRIOR,PARENT
from .vehicle_models import Fusion, color, red_disk


class Dummy:
    def lane(self, rgb):
        return .8
    def detect(self, rgb):
        return [],[]


class TrafficTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.w=TrafficWorld('svg')
        cls.odom=Registration(cls.w)
        cls.weights=dict(json.loads(PARENT.read_text()),fusion=PRIOR)

    def setUp(self):
        self.w.spawn(Trial(373,'svg','control'))
        self.d=Fusion(self.odom,self.weights,'svg',2,Dummy())
        self.d.request()

    def approach(self, distance):
        w=self.w
        w.yaw=w.headings[1]
        w.xy=w.centers[1]-distance*direction(w.yaw)
        self.d.est.xy=w.xy.copy()
        self.d.est.yaw=w.yaw
        self.d.center=w.centers[1].copy()
        self.d.yaw=w.yaw
        self.d.i=1
        self.d.turn=w.labels[1]
        self.d.request()

    def test_traffic_lens_cycles_and_wait(self):
        self.approach(.90)
        d,w=self.d,self.w
        d.ban=w.controls[1]['ban']
        for t,s in [(2,'red'),(12.1,'dark'),(14.5,'green')]:
            w.controls[1]['offset']=t
            rgb=w.image()
            self.assertEqual(color(rgb,project((.90+LIGHT[0],LIGHT[1]),0,LIGHT[2])),s)
            _,gas,_=d.act(rgb)
            self.assertEqual(gas,0.)
            self.assertFalse(d.confirmed)
        for _ in range(4):
            d.request()
            _,gas,_=d.act(rgb)
        self.assertGreater(gas,0.)
        self.assertTrue(d.confirmed)

    def test_no_entry_overrules_green(self):
        self.approach(.91)
        self.d.ban=self.d.turn
        self.w.controls[1]['offset']=16
        for _ in range(5):
            self.d.request()
            _,gas,_=self.d.act(self.w.image())
            self.assertEqual(gas,0.)
        self.assertTrue(self.d.denied)

    def test_already_green_without_known_time_remaining(self):
        self.approach(.90)
        self.d.ban=self.w.controls[1]['ban']
        self.w.controls[1]['offset']=23.8
        for _ in range(7):
            self.d.request()
            _,gas,_=self.d.act(self.w.image())
            self.assertEqual(gas,0.)
        self.assertFalse(self.d.confirmed)

    def test_bumper_check_independent_of_driver(self):
        self.approach(STOP+.216)
        self.w.controls[1]['offset']=2.
        self.w.speed=.2
        self.w.step(0.,.45)
        self.assertEqual(self.w.violations,[[1,'red']])
        self.assertEqual(self.w.reason,'traffic_violation')

    def test_red_boundary_is_not_no_entry(self):
        rgb=np.zeros((180,320,3),np.uint8)
        rgb[71:75,:]=(200,45,41)
        self.assertEqual(red_disk(rgb,(100,74)),0)
        rgb[65:84,93:108]=(185,27,23)
        self.assertEqual(red_disk(rgb,(100,74)),0)
        rgb[73:76,94:107]=(232,231,221)
        self.assertGreater(red_disk(rgb,(100,74)),23)

    def test_block_if_no_ban_confirmed(self):
        self.approach(.91)
        self.d.greens=20
        self.d.light='green'
        steer,gas,stage=self.d.act(None)
        self.assertEqual((steer,gas),(0.,0.))
        self.assertTrue(stage.startswith('WAIT'))

    def test_banned_gate_independent_of_driver(self):
        self.approach(-.379)
        self.w.controls[1]['ban']='straight'
        self.w.speed=.2
        self.w.step(0.,.45)
        self.assertEqual(self.w.banned_crossings,[1])

    def test_lane_residual_changes_steering(self):
        self.d.turn='straight'
        self.d.request()
        steer,gas,_=self.d.act(self.w.image())
        self.assertAlmostEqual(steer,.4*PRIOR[0])
        self.assertGreater(gas,0.)

    def test_conflicting_yolo_defers_decision(self):
        self.approach(1.37)
        self.d.turn=None
        self.d.last_detection=self.d.step_id
        self.d.last_boxes=[{'class':'turn_right_only' if self.w.labels[1]!='right' else 'turn_left_only',
                            'score':.91,'bbox':[235,65,275,105]}]
        # Hold the shape reading fixed so this exercises the conflict gate
        # independently of whether the randomized sign is clipped.
        with patch(Fusion.__module__+'.arrow',
                   return_value=('readable',self.w.labels[1])):
            result=self.d.interpret_arrow(self.w.image())
        self.assertIsNone(result[1])
        self.assertEqual(self.d.counts['arrow_veto'],1)
