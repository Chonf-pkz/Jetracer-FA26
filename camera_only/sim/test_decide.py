"""Bai 3 simulator. Simulated only: nothing here proves how the car behaves."""
import json
import math

import numpy as np
import pytest

from . import decide
from .layout import load_config
from .lidar import Lidar
from .render import Camera
from .scene import Scene


def world(**scenario):
    return decide.DecideWorld(dict(start=(1.5, .5, 0.), **scenario), camera=False)


def test_calibrated_config_keeps_the_base_and_replaces_what_was_measured():
    base, car = load_config(), load_config(decide.CONFIG)
    assert car["vehicle"]["wheelbase_m"] == .155 and car["vehicle"]["min_radius_m"] == base["vehicle"]["min_radius_m"]
    assert car["scenarios"] == base["scenarios"]
    lens = json.loads((decide.ROOT / "runtime" / "jet5_v12.json").read_text(encoding="utf-8"))
    fx, fy, _, cy = car["camera"]["intrinsics_normalized"]
    assert [fx * 640, fy * 360, cy * 360] == pytest.approx([lens["lens_focal"]] * 2 + [lens["lens_center_y"]], abs=.1)
    assert car["camera"]["height_m"] == lens["lens_height_m"]


def test_lens_rim_is_drawn_and_not_smeared():
    cfg = load_config(decide.CONFIG)
    layout = decide.load_layout(decide.CONFIG)
    camera = Camera(layout, cfg["camera"], Scene(layout, cfg, {"approach": "east"}, 0))
    inside = camera.distortion_map
    assert inside.min() >= 0 and (inside.reshape(-1, 2).max(axis=0) <= (camera.width - 1, camera.height - 1)).all()
    assert camera.render(np.array((1., 1.5)), 0., "green").shape == (360, 640, 3)


def test_lidar_measures_a_tall_box_and_misses_a_low_one():
    settings = dict(load_config(decide.CONFIG)["lidar"], noise_m=0., missing=0.)
    for height, seen in ((.25, True), (.08, False)):
        w = world(boxes=[(3., .5, .2, .2, height)], walls=False)
        ranges = Lidar(w.scene, settings).scan((1.5, .5, 0.), (1.5, .5, 0.), np.random.default_rng(0))
        assert (abs(ranges[0] - (2.9 - 1.635)) < 1e-6) is seen
    # A box on the car's left must come back at + 90 degrees.
    w = world(boxes=[(1.635, 0., .2, .2, .25)], walls=False)
    ranges = Lidar(w.scene, settings).scan((1.5, .5, 0.), (1.5, .5, 0.), np.random.default_rng(0))
    assert ranges[90] == pytest.approx(.4) and math.isinf(ranges[270]) or ranges[270] > 1.


def test_road_between_panels_is_as_wide_as_measured():
    settings = dict(load_config(decide.CONFIG)["lidar"], noise_m=0., missing=0.)
    ranges = Lidar(world().scene, settings).scan((3.4, .5, 0.), (3.4, .5, 0.), np.random.default_rng(0))
    assert ranges[90] + ranges[270] == pytest.approx(.58, abs=.005)


@pytest.mark.parametrize("command,stop_m,speed", [(.3, .040, .262), (.5, .066, .44), (.8, .132, .70)])
def test_model_car_stops_and_drives_like_the_real_one(command, stop_m, speed):
    w = decide.DecideWorld(dict(start=(1.0, .5, 0.), walls=False), camera=False)
    w.y, w.yaw = .5, 0.
    w.send(command, 0.)
    w.advance(1.5)
    assert w.v == pytest.approx(speed, abs=.02)
    before = w.path
    w.send(0., 0.)
    w.advance(1.5)
    assert w.path - before == pytest.approx(stop_m, abs=.015)


def test_model_car_turns_like_the_real_one():
    for angular, radius in ((.2, .738), (.4, .422), (.6, .423)):
        w = decide.DecideWorld(dict(start=(3.5, 1.5, 0.), walls=False), camera=False)
        w.radius_factor = 1.
        w.touches = lambda corners: False
        w.layout.contact, contact = lambda *a: (False, False), w.layout.contact
        try:
            w.send(.15, angular)
            w.advance(2.)
            yaw, path = w.yaw, w.path
            w.advance(1.)
        finally:
            w.layout.contact = contact
        assert (w.path - path) / (yaw - w.yaw) == pytest.approx(radius, rel=.05)  # + angular turns left


def test_drives_round_boxes_without_touching():
    result = decide.run("boxes", seconds=22.)
    assert result["result"] == "ok" and result["end"][0] > 5.8


def test_stops_at_red_and_goes_at_green():
    result = decide.run("red_light", seconds=18.)
    assert result["result"] == "ok" and result["red_ages_s"] == []
    waiting = [row for row in result["rows"] if row["reason"] == "red_light"]
    assert 8. < result["waited_s"] < 14. and all(row["linear"] == 0. for row in waiting)
    nose = max(row["x"] for row in waiting) + load_config(decide.CONFIG)["vehicle"]["front_m"]
    assert nose < 2.5167 - decide.STOP_LINE_M
    assert result["end"][0] > 2.6
