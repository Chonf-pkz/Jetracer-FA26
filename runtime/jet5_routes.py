"""Known starts on the supplied SVG. Distances in m, clockwise from east."""
import math
from types import SimpleNamespace

import cv2
import numpy as np

from .jet5_policy import Fusion, direction, HALF
from .jet5_registration import Registration

STARTS = {
    'north-east': (4.90, .615, 0.),
    'north-west': (2.10, .350, math.pi),
    'a-north': (2.516666667, 2.30, -HALF),
    'a-south': (2.516666667, .70, HALF),
    'b-north': (4.483333334, 2.30, -HALF),
    'b-south': (4.483333334, .70, HALF),
}


def map_estimator(white, calibration, route):
    x, y, yaw = STARTS[route]
    world = SimpleNamespace(sc=calibration['scale'], cam=calibration['camera'],
                            start=np.array([x,y]), start_yaw=yaw)
    return Registration(world, paint=white)


class Perimeter(Fusion):
    """Right-hand lane at a single 90-degree bend, with no intersection signs."""
    def __init__(self, odom, weights, route, nets):
        east = route == 'north-east'
        # The inner lane needs clearance for the leading outside corner.
        gains = list(weights['continuous'])
        gains[-1] = .425 if east else .70
        super().__init__(odom, dict(weights, continuous=gains), 'svg', 0, nets)
        self.turn = 'right' if east else 'left'
        self.center = np.array([6.38, .66] if east else [.30, .35])

    def target(self):
        # Keep the same fillet through the final straight instead of looking
        # for a new junction 46 cm into the outside curve.
        f, r = direction(self.yaw), direction(self.yaw+HALF)
        delta = self.est.xy-self.center
        return f, r, delta@f, delta@r, 1 if self.turn=='right' else -1


def controller(route, odom, weights, nets):
    if route not in STARTS:
        raise ValueError('Unknown start')
    if route.startswith('north-'):
        return Perimeter(odom, weights, route, nets)
    return Fusion(odom, weights, 'svg', 2, nets)


def camera_step(driver, rgb):
    """Same RGB update as traffic_rl.run(full=True), without advancing time."""
    if rgb.shape != (180, 320, 3):
        raise ValueError('Expected a 320x180 RGB image')
    driver.request()
    if not driver.waited:
        gray = cv2.cvtColor(rgb[110::2,2::2], cv2.COLOR_RGB2GRAY)
        driver.est.correct(gray, driver.weights['continuous'][2])
        driver.request()
    return driver.act(rgb)
