"""Regression coverage for the packaged controller, independent of Jetson hardware."""
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from runtime.jet5_rl import Shadow, validate
from runtime.jet5_routes import map_estimator
from .eval_jet5_perimeter import divider_gap, RUN
from .scene import footprint


class Jet5RuntimeTest(unittest.TestCase):
    def setUp(self):
        self.w = json.loads((RUN/'policy.json').read_text())

    def test_pair(self):
        validate(self.w,self.w['model_hashes'])
        with self.assertRaises(ValueError):
            validate(self.w,dict(self.w['model_hashes'],signals='other'))
        self.w['continuous'][0]=float('nan')
        with self.assertRaises(ValueError):
            validate(self.w,self.w['model_hashes'])

    def test_right_side(self):
        for east,x,y,yaw in [(True,4.9,.615,0),(False,2.1,.35,np.pi)]:
            self.assertGreater(divider_gap(footprint([x,y],yaw,.215,.035,.18),east),0)
            self.assertLess(divider_gap(footprint([x,.5],yaw,.215,.035,.18),east),0)

    def shadow(self, route):
        obj=Shadow.__new__(Shadow)
        obj.route=route
        obj.weights=self.w
        obj.models=SimpleNamespace(lane=Mock(),signs=Mock(),thresholds=dict(lit=.005,dark=.06,sign=.2))
        obj.models.lane.predict.return_value={'steering':.2}
        obj.models.signs.detect.return_value=[]
        cal=dict(scale=100,camera=dict(pitch_down_deg=6,horizontal_fov_deg=78,height_m=.17,forward_m=.19))
        obj.est=map_estimator(np.zeros((300,700),np.uint8),cal,route)
        obj.reset()
        return obj

    def test_camera_cannot_move_vehicle_or_integrate_proposed_reverse(self):
        obj=self.shadow('a-north')
        initial=obj.est.xy.copy()
        rows=[obj.process(np.zeros((360,640,3),np.uint8),k*.1) for k in range(6)]
        self.assertTrue(any(r['simulated_throttle']<0 for r in rows))
        self.assertTrue(all(not r['motor'] and not r['throttle'] and
                            r['steering_candidate'] is None for r in rows))
        np.testing.assert_array_equal(initial,obj.est.xy)

    def test_native_boxes_scaled_once_and_no_temporal_leak(self):
        obj=self.shadow('north-west')
        frame=np.zeros((360,640,3),np.uint8)
        box=dict(bbox=[400,120,460,180],score=.9,**{'class':'turn_right_only'})
        obj.models.signs.detect.return_value=[box]
        for k in range(3):
            row=obj.process(frame,k*.1,independent=True)
            self.assertEqual(row['boxes'],[box])
            self.assertEqual(obj.boxes[0]['bbox'],[200,60,230,90])
            self.assertIsNone(row['direction'])
            self.assertIsNone(row['steering_candidate'])
        self.assertEqual(obj.models.signs.detect.call_count,3)
