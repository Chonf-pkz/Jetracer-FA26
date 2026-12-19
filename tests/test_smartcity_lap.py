import math

from runtime.smartcity_lap import ReturnToStart


class Base:
    config = {"max_scan_age_s": 0.5}

    def decide(self, *args, **kwargs):
        return {"state": "forward", "reason": "clear", "linear": 0.2, "angular": 0.0}

    def lost_scan(self):
        return {"state": "stop", "reason": "no_scan", "linear": 0.0, "angular": 0.0}


def test_lap_requires_departure_travel_return_heading_and_confirmation():
    pose = [0.0, 0.0, 0.0]
    lap = ReturnToStart(Base(), lambda: tuple(pose), leave_m=0.6, min_travel_m=2.0)
    assert lap.decide()["reason"] == "clear"
    for x in (0.15, 0.30, 0.45, 0.60, 0.75, 0.90):
        pose[0] = x
        assert lap.decide()["reason"] == "clear"
    for x in (0.75, 0.60, 0.45, 0.30, 0.15, 0.0):
        pose[0] = x
        assert lap.decide()["reason"] == "clear"
    assert not lap.completed  # returning too soon must not count
    pose[0] = 0.15
    lap.decide()
    pose[0] = 0.0
    pose[2] = math.pi
    assert lap.decide()["reason"] == "clear"  # facing backwards
    pose[2] = 0.0
    assert lap.decide()["reason"] == "clear"
    assert lap.decide()["reason"] == "clear"
    assert lap.decide()["reason"] == "lap_complete"
    assert lap.decide()["linear"] == 0.0
