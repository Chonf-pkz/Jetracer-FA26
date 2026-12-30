import json
from pathlib import Path

import numpy as np
import pytest

from runtime import jet5_light_v11 as light
from runtime import jet5_mau


ROOT = Path(__file__).resolve().parents[1]
CFG = json.loads((ROOT/"runtime/jet5_v11.json").read_text(encoding="utf-8"))
RED = light.Lamp("red", 360, 100, 30, 30)


def gate_class():
    class Gate(light.LightGate):
        pass
    Gate._choose = light.LightGate._choose
    Gate._moved_green = False
    jet5_mau.relax_green(Gate)
    return Gate


def run(monkeypatch, frames, gate=None):
    """frames: list of (seconds, lamps). Returns the gate after them."""
    monkeypatch.setattr(light, "read_zebra", lambda *a, **k: (None, None))
    gate = gate or gate_class()(CFG)
    for stamp, lamps in frames:
        monkeypatch.setattr(light, "read_lamps", lambda *a, _l=lamps, **k: list(_l))
        gate.update(np.zeros((360, 640, 3), np.uint8), stamp)
    return gate


def held(monkeypatch, red=RED, extra=()):
    gate = gate_class()(CFG)
    gate.state, gate.hold = "hold", True
    return run(monkeypatch, [(i*.1, [red]+list(extra)) for i in range(5)], gate)


def later(lamps, start=3., count=8):
    return [(start+i*.1, lamps) for i in range(count)]


def test_green_elsewhere_releases_after_the_red_is_gone(monkeypatch):
    gate = run(monkeypatch, later([light.Lamp("green", 240, 108, 22, 22)]), held(monkeypatch))
    assert gate.state == "go" and not gate.hold


@pytest.mark.parametrize("lamps", [
    [light.Lamp("green", 240, 108, 14, 14)],                                       # farther junction
    [light.Lamp("green", 40, 108, 22, 22)],                                        # far to the side
    [light.Lamp("green", 240, 108, 22, 22), light.Lamp("red", 120, 90, 22, 22)],   # a red still in sight
])
def test_doubtful_green_keeps_holding(monkeypatch, lamps):
    assert run(monkeypatch, later(lamps), held(monkeypatch)).hold


def test_moved_from_a_red_near_the_top_edge(monkeypatch):
    gate = held(monkeypatch, red=light.Lamp("red", 323, 31, 34, 34))
    gate = run(monkeypatch, later([light.Lamp("red", 355, 101, 22, 22)]), gate)
    assert gate.hold                                                     # Still red: keep holding.
    assert not run(monkeypatch, later([light.Lamp("green", 289, 108, 22, 22)], start=8.), gate).hold


def test_green_right_away_is_not_taken(monkeypatch):
    gate = run(monkeypatch, later([light.Lamp("green", 240, 108, 22, 22)], start=.5), held(monkeypatch))
    assert gate.hold


def test_red_lost_through_the_top_edge_keeps_holding(monkeypatch):
    gate = held(monkeypatch, red=light.Lamp("red", 360, 30, 30, 30))
    assert run(monkeypatch, later([light.Lamp("green", 240, 108, 30, 30)]), gate).hold


def test_green_seen_together_with_the_red_is_another_lamp(monkeypatch):
    other = light.Lamp("green", 200, 100, 20, 20)
    assert run(monkeypatch, later([other]), held(monkeypatch, extra=[other])).hold


def test_the_gain_map_removes_the_pink_edge():
    config = json.loads(jet5_mau.CONFIG.read_text(encoding="utf-8"))
    gain = jet5_mau.gain_map(config)
    blue, green, red = gain[180, 20]
    assert 1.2 < green/red < 1.45                      # The edge loses red.
    assert abs(gain[180, 320][1]/gain[180, 320][2]-1.) < .12
    assert gain.min() > .7 and gain.max() < 1.35
