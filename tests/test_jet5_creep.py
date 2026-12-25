import os
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from runtime.jet5_creep import pump, gate, FRESH, RUN_LIMIT, BENCH_LIMIT


class FakePipe:
    def __init__(self, messages):
        self.messages = list(messages)
        self.now = 10.

    def poll(self, wait):
        if self.messages and self.messages[0][0] <= self.now+wait:
            self.now = self.messages[0][0]
            return True
        self.now += wait
        return False

    def recv(self):
        return self.messages.pop(0)[1]


def trial(messages, bench=False):
    pipe = FakePipe(messages)
    car = SimpleNamespace(throttle_motor=Mock(),steering_motor=Mock(),throttle=None)
    pump(car,pipe,os.getppid(),.12,bench,lambda:pipe.now)
    assert car.throttle_motor.throttle == 0 and car.steering_motor.throttle == 0
    return pipe.now-10.,car.throttle


class CreepTests(unittest.TestCase):
    def test_stalled_inference_and_wheels(self):
        for bench,limit in [(True,BENCH_LIMIT),(False,FRESH)]:
            elapsed,gas=trial([(10.,(10.,0.))],bench)
            self.assertAlmostEqual(elapsed,limit)
            self.assertEqual(gas,.12)

    def test_absolute_limit_while_fresh(self):
        elapsed,gas=trial([(10.+i/10,(10.+i/10,.08)) for i in range(15)])
        self.assertAlmostEqual(elapsed,RUN_LIMIT)
        self.assertEqual(gas,.12)

    def test_rejected_packets(self):
        for packet in [(9.5,0.),(10.,.251),(10.,float('nan')),(11.,0.),None]:
            self.assertIsNone(trial([(10.,packet)])[1])

    def test_explicit_stop(self):
        elapsed,_=trial([(10.,(10.,0.)),(10.05,None)])
        self.assertAlmostEqual(elapsed,.05)

    def test_only_clear_lane(self):
        row=dict(reason='lane_only',traffic='lane_only',boxes=[],map_edges=True,
                 lane_steering=.1,steering_candidate=.09,simulated_throttle=.6)
        self.assertIsNone(gate(row,.2))
        self.assertTrue(gate(row,.46))
        for change in [dict(reason='reverse_blocked'),dict(simulated_throttle=-.4),
                       dict(traffic='hold_red'),dict(boxes=[{}]),dict(map_edges=False),
                       dict(steering_candidate=None),dict(lane_steering=float('nan'))]:
            self.assertTrue(gate(dict(row,**change),.1))
