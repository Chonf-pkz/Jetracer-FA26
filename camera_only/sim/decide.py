"""Bai 3 in the 3D course: the real LiDAR driver steers, the real light reader stops the car at red.

Runs tools/lidar_drive.Pilot, the V12 light gate and runtime/jet5_decide.DecidePilot unchanged against
simulated sweeps and pictures. Walls, obstacles and the car are models: passing here is no proof on the car.

  py -m camera_only.sim.decide                      all scenarios, three seeds each, in parallel
  py -m camera_only.sim.decide --scenario red_light --video out.mp4
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import sys

for _name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_name, "1")  # runs go in parallel processes; more threads only fight each other

import cv2
import numpy as np

from .layout import Layout, load_config
from .lidar import Lidar
from .render import Camera
from .scene import Scene, direction, footprint

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [p for p in (str(ROOT), str(ROOT / "tools")) if p not in sys.path]
import lidar_drive  # noqa: E402
from runtime.jet5_decide import DecidePilot, add_narrow_gap, make_gate  # noqa: E402

CONFIG = Path(__file__).with_name("config_jet5.json")
HALF = math.pi / 2
STOP_LINE_M = .45  # near edge of the crosswalk, from the junction centre
LATE_RED_S = .4    # the lamp changed when no car could stop any more
FOAM, CARTON = (196, 178, 140), (176, 120, 66)

# start: x, y, yaw in degrees (0 east, 90 south). boxes: x, y, size x, size y, height. All in metres on the drawing.
NORTH = (1.5, .50, 0.)
SCENARIOS = {
    "empty": dict(start=NORTH),
    "one_box": dict(start=NORTH, boxes=[(3.3, .31, .15, .20, .25)]),
    "boxes": dict(start=NORTH, boxes=[(3.0, .31, .15, .20, .25), (4.3, .69, .15, .20, .25), (5.5, .31, .20, .20, .25)]),
    "road_closed": dict(start=(3.2, 2.5, 0.), boxes=[(4.9, 2.5, .10, .66, .25)]),
    "inner_box": dict(start=(.95, 1.5, 0.), boxes=[(1.75, 1.36, .10, .10, .25)]),
    "red_light": dict(start=(1.0, 1.5, 0.), junction="A", phase=0.),
    "red_light_box": dict(start=(1.0, 1.5, 0.), junction="A", phase=0., boxes=[(3.4, 1.36, .10, .10, .25)]),
    # Expected to fail, they show what this approach cannot do.
    "low_box": dict(start=NORTH, boxes=[(3.3, .50, .15, .20, .08)], limit=True),
    # Turning right from the outer road into a junction: the lamp stays outside the picture until the line is crossed.
    "red_after_turn": dict(start=(2.0, .5, 0.), junction="A", phase=16., boxes=[(3.0, .5, .10, .66, .25)], limit=True),
    "no_walls": dict(start=NORTH, walls=False, limit=True),
}


def ring(x0, y0, x1, y1, radii):
    """Closed outline, radii for the corners (x0,y0), (x1,y0), (x1,y1), (x0,y1)."""
    points = []
    for (cx, cy), r, begin in zip(((x0, y0), (x1, y0), (x1, y1), (x0, y1)), radii, (2, 3, 0, 1)):
        ox, oy = cx + r * (1 if cx == x0 else -1), cy + r * (1 if cy == y0 else -1)
        steps = np.linspace(0, HALF, 9) if r > 0 else [0.]
        points += [(ox + r * math.cos(begin * HALF + a), oy + r * math.sin(begin * HALF + a)) for a in steps]
    return points + points[:1]


def add_walls(scene, settings, factor=1.):
    """Panels round the six islands and along the outer road, setback_m away from the black road (< 0: on it)."""
    back, height = settings["setback_m"], settings["height_m"]
    r = .85 + back
    scene.wall("Outer panel", ring(.15 - back, .20 - back, 6.85 + back, 2.80 + back, (r,) * 4), height, FOAM)
    for row, (y0, y1) in enumerate(((.8, 1.3), (1.7, 2.2))):
        for col, (x0, x1) in enumerate(((.75, 2.31667), (2.71667, 4.28333), (4.68333, 6.25))):
            radii = [0.] * 4
            if col != 1:
                radii[{(0, 0): 0, (0, 2): 1, (1, 2): 2, (1, 0): 3}[row, col]] = max(.02, .25 - back)
            scene.wall("Island panel", ring(x0 + back, y0 + back, x1 - back, y1 - back, radii), height, FOAM)


@lru_cache(maxsize=2)
def load_layout(config):
    return Layout.load(load_config(config))  # drawing the SVG takes about 3 s; nothing changes it afterwards


class DecideWorld:
    def __init__(self, scenario, seed=0, config=CONFIG, setback=None, camera=True):
        self.cfg = load_config(config)
        self.setup = scenario
        self.rng = np.random.default_rng(seed)
        self.layout = load_layout(config)
        settings = {"approach": "east"}
        if scenario.get("junction"):
            settings.update(junction=scenario["junction"], turn="straight",
                            signal_offset_s=scenario["phase"] + self.rng.uniform(0, 1.), lane_mode="two_way")
        self.scene = Scene(self.layout, self.cfg, settings, seed)
        self.junction = None if self.scene.junction is None else np.asarray(self.scene.junction)
        walls = dict(self.cfg["walls"])
        if setback is not None:
            walls["setback_m"] = setback
        if scenario.get("walls", True):
            add_walls(self.scene, walls)
        for x, y, length, width, height in scenario.get("boxes", ()):
            self.scene.box("Obstacle", (x, y, height / 2), (length, width, height), CARTON, solid=True)
        self.solid_low = np.array([s.min(axis=0) for s in self.scene.solids]).reshape(-1, 2)
        self.solid_high = np.array([s.max(axis=0) for s in self.scene.solids]).reshape(-1, 2)
        self.car = self.cfg["vehicle"]
        self.lidar = Lidar(self.scene, self.cfg["lidar"], lidar_drive.RANGE_MIN_M, lidar_drive.RANGE_MAX_M)
        self.camera = Camera(self.layout, self.cfg["camera"], self.scene) if camera else None
        x, y, yaw = scenario["start"]
        self.x, self.y = x, y + self.rng.uniform(-.03, .03)
        self.yaw = math.radians(yaw + self.rng.uniform(-3, 3))
        self.v = self.wheel = self.t = self.path = 0.
        self.radius_factor = self.rng.uniform(.95, 1.05)
        self.command, self.queue = (0., 0.), []  # commands on their way: (time they act, linear, angular)
        self.red_ages, self.reason, self.track = [], "running", [(self.x, self.y)]

    @property
    def pose(self):
        return self.x, self.y, self.yaw

    def corners(self):
        c = self.car
        return footprint((self.x, self.y), self.yaw, c["front_m"], c["rear_m"], c["width_m"])

    def send(self, linear, angular, late=0.):
        self.queue.append((self.t + late + self.car["command_delay_s"], linear, angular))

    def current(self):
        while self.queue and self.t >= self.queue[0][0]:
            self.command = self.queue.pop(0)[1:]
        return self.command

    def advance(self, seconds, dt=.0125):
        c = self.car
        lock = math.atan(c["wheelbase_m"] / (c["min_radius_m"] * self.radius_factor))
        for _ in range(max(1, round(seconds / dt))):
            linear, angular = self.current()
            if abs(linear) > .01:  # the board turns angular alone into a wheel angle; full lock 20 degrees
                want = math.atan(c["wheelbase_m"] * (c["turn_gain"] * angular + c["turn_bias"]))
                self.wheel += (max(-lock, min(lock, want)) - self.wheel) * -math.expm1(-dt / c["steering_tau_s"])
            self.v += (c["speed_factor"] * linear - self.v) * -math.expm1(-dt / c["motor_tau_s"])
            old = self.corners()
            step = self.v * dt
            turn = -step * math.tan(self.wheel) / c["wheelbase_m"]  # + angular is left, the world's yaw is clockwise
            self.x += step * math.cos(self.yaw + turn / 2)
            self.y += step * math.sin(self.yaw + turn / 2)
            self.yaw += turn
            self.path += abs(step)
            self.t += dt
            corners = self.corners()
            self.check_light(old, corners)
            if self.touches(corners):
                self.reason = "collision"
                return
            if any(self.layout.contact(corners, False)):
                # Panels stand on the road's edge, so this can only be reached where there are none.
                centre = np.array((self.x, self.y))
                inside = 0 < self.x < self.layout.width and 0 < self.y < self.layout.height
                if not inside or self.layout.distance_off_road(centre) > .035:
                    self.reason = "off_road"
                    return
        self.track.append((self.x, self.y))

    def touches(self, corners):
        near = np.flatnonzero((self.solid_low <= corners.max(axis=0)).all(axis=1)
                              & (self.solid_high >= corners.min(axis=0)).all(axis=1))
        shape = corners.astype(np.float32)
        return any(cv2.intersectConvexConvex(shape, self.scene.solids[i])[0] > 1e-8 for i in near)

    def check_light(self, old, new):
        if not self.scene.light:
            return
        for i in range(4):
            yaw = self.scene.approach + i * HALF
            f, r = direction(yaw), direction(yaw + HALF)
            before, after = ((old - self.junction) @ f).max(), ((new - self.junction) @ f).max()
            forward = self.v > 0 and direction(self.yaw) @ f > .7  # backing over the line of another arm is not entering
            if forward and before < -STOP_LINE_M <= after and abs((new.mean(axis=0) - self.junction) @ r) < .2:
                age = 0.
                while age < 5. and self.lamp(i, self.t - age) == "red":
                    age += .02
                if age:
                    self.red_ages.append(round(age, 2))  # how long the lamp had been red when the nose crossed

    def lamp(self, arm, seconds):
        phase = self.scene.phase(seconds)
        return {"red": "green", "green": "red"}.get(phase, phase) if arm % 2 else phase

    def picture(self):
        return cv2.cvtColor(self.camera.render(np.array((self.x, self.y)), self.yaw, self.scene.phase(self.t)),
                            cv2.COLOR_RGB2BGR)


def run(name, seed=0, seconds=60., speed=.3, setback=None, config=CONFIG, video=None, narrow=True, steer_fix=True):
    scenario = SCENARIOS[name]
    light = bool(scenario.get("junction"))
    world = DecideWorld(scenario, seed, config, setback)
    clock = lambda: world.t  # noqa: E731
    driver = lidar_drive.Pilot(lidar_drive.load_config(str(ROOT / "configs" / "smartcity_gap.json")), speed, clock=clock)
    if steer_fix:
        driver.turn_gain = lidar_drive.TURN_GAIN
    if narrow:
        add_narrow_gap(driver)
    gate = make_gate()
    pilot = DecidePilot(driver, gate, clock, world.car["speed_factor"])
    sweep = 1. / world.cfg["lidar"]["rate_hz"]
    rows, clear, writer = [], math.inf, None
    frame = world.picture()
    while world.t < seconds and world.reason == "running":
        before = world.pose
        for _ in range(2):  # the camera loop ran at about 16 Hz on the car, twice the LiDAR
            world.advance(sweep / 2)
            if light or video:
                frame = world.picture()
            pilot.see(frame, world.t)
            if world.reason != "running":
                break
        ranges = world.lidar.scan(before, world.pose, world.rng)
        decision, linear, angular = pilot.decide(ranges)
        world.send(linear, angular, world.car["decision_delay_s"])  # sweep, sums and messages take time
        clear = min(clear, min(ranges))
        rows.append(dict(t=round(world.t, 3), x=round(world.x, 3), y=round(world.y, 3), v=round(world.v, 3),
                         linear=round(linear, 3), angular=round(angular, 3), state=decision["state"],
                         reason=decision["reason"], light=decision["light_reason"]))
        if video:
            image = panel(world, frame, ranges, rows[-1], name)
            if writer is None:
                from imageio_ffmpeg import write_frames  # H264: OpenCV on this PC only writes MPEG-4, which browsers refuse
                writer = write_frames(str(video), image.shape[1::-1], pix_fmt_in="bgr24", fps=1 / sweep, macro_block_size=2,
                                      ffmpeg_log_level="error")
                writer.send(None)
            writer.send(np.ascontiguousarray(image))
    if writer is not None:
        writer.close()
    late = np.array(world.track[-round(40 / sweep):])  # two points a sweep: the last 20 s
    stuck = world.reason == "running" and np.ptp(late, axis=0).max() < .25
    result = "stuck" if stuck else "ok" if world.reason == "running" else world.reason
    if world.red_ages:  # the car needs about 0.3 s from the lamp changing to standing still
        result = "red_light" if max(world.red_ages) > LATE_RED_S else "late_red"
    waited = sum(row["reason"] == "red_light" for row in rows) * sweep
    return dict(scenario=name, seed=seed, setback=setback, result=result, seconds=round(world.t, 1),
                path_m=round(world.path, 2), mean_mps=round(world.path / world.t, 3), waited_s=round(waited, 1), red_ages_s=world.red_ages,
                nearest_m=round(clear, 3), end=[round(world.x, 2), round(world.y, 2)],
                reversed_s=round(sum(row["linear"] < 0 for row in rows) * sweep, 1),
                reasons=sorted({row["reason"] for row in rows}), rows=rows)


def panel(world, frame, ranges, row, name):
    """Top view with the LiDAR returns, and the car camera beside it."""
    scale = 180
    top = cv2.resize(cv2.cvtColor(world.camera.texture, cv2.COLOR_RGB2BGR),
                     (round(world.layout.width * scale), round(world.layout.height * scale)), interpolation=cv2.INTER_AREA)
    for solid in world.scene.solids:
        cv2.fillConvexPoly(top, np.rint(np.asarray(solid) * scale).astype(np.int32), (70, 150, 225), cv2.LINE_AA)
    if world.scene.light:
        for i in range(4):
            yaw = world.scene.approach + i * HALF
            xy = world.junction - .32 * direction(yaw) + .265 * direction(yaw + HALF)
            phase = world.lamp(i, world.t)
            cv2.circle(top, tuple(np.rint(xy * scale).astype(int).tolist()), 8,
                       {"red": (40, 40, 240), "green": (60, 220, 60)}.get(phase, (40, 40, 40)), -1, cv2.LINE_AA)
    ahead = world.cfg["lidar"]["ahead_of_rear_axle_m"]
    origin = np.array((world.x, world.y)) + ahead * direction(world.yaw)
    for i, distance in enumerate(ranges):
        if math.isfinite(distance):
            p = (origin + distance * direction(world.yaw - math.radians(i))) * scale
            cv2.circle(top, tuple(np.clip(np.rint(p), -99, 9999).astype(int).tolist()), 2, (60, 60, 255), -1)
    cv2.polylines(top, [np.rint(np.array(world.track) * scale).astype(np.int32)], False, (255, 190, 40), 2, cv2.LINE_AA)
    cv2.fillConvexPoly(top, np.rint(world.corners() * scale).astype(np.int32), (60, 200, 60), cv2.LINE_AA)
    side = np.full((top.shape[0], 640, 3), 24, np.uint8)
    side[:360] = frame
    for i, text in enumerate((name + "  (mo phong)", "t {t:5.1f} s   v {v:+.2f} m/s".format(**row),
                              "{state}: {reason}".format(**row), "den: {light}".format(**row))):
        cv2.putText(side, text, (12, 392 + 38 * i), cv2.FONT_HERSHEY_SIMPLEX, .7, (235, 235, 235), 1, cv2.LINE_AA)
    return np.hstack((top, side))


def job(arguments):
    cv2.setNumThreads(1)
    result = run(**arguments)
    result.pop("rows")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", action="append", choices=sorted(SCENARIOS))
    parser.add_argument("--seeds", type=int, default=3)
    parser.add_argument("--seconds", type=float, default=60.)
    parser.add_argument("--speed", type=float, default=.3)
    parser.add_argument("--setback", type=float, action="append", help="panel distance from the black road, metres")
    parser.add_argument("--video", type=Path, help="one scenario, seed 0")
    parser.add_argument("--workers", type=int, default=9)
    parser.add_argument("--output", type=Path, default=Path("camera_only/sim/runs/decide.json"))
    args = parser.parse_args()
    names = args.scenario or list(SCENARIOS)
    if args.video:
        args.video.parent.mkdir(parents=True, exist_ok=True)
        result = run(names[0], 0, args.seconds, args.speed, (args.setback or [None])[0], video=args.video)
        result.pop("rows")
        print(json.dumps(result), args.video)
        return
    jobs = [dict(name=name, seed=seed, seconds=args.seconds, speed=args.speed, setback=setback)
            for name in names for setback in (args.setback or [None]) for seed in range(args.seeds)]
    with ProcessPoolExecutor(max(1, args.workers)) as pool:
        results = list(pool.map(job, jobs))
    for r in results:
        print("{scenario:14s} {setback!s:5s} seed {seed} {result:10s} {seconds:5.1f}s path {path_m:5.2f} m wait {waited_s:4.1f}s "
              "back {reversed_s:4.1f}s end {end}".format(**r))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
