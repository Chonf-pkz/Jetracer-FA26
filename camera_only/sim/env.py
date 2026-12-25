"""Gymnasium environment for visual JetRacer steering and throttle."""

from collections import deque
import math

import gymnasium as gym
import numpy as np

from .layout import DEFAULT_CONFIG, Layout, load_config
from .render import Camera
from .scene import HEADINGS, TURNS, Scene, direction, footprint

METRICS = ("completed", "wrong_branch", "line_contacts", "collisions", "red_lights")
MOUNT_AXES = ("pitch_down_deg", "yaw_right_deg", "roll_deg")


class Route:
    def __init__(self, layout, scenario):
        self.yaw = HEADINGS[scenario["approach"]]
        self.forward = direction(self.yaw)
        self.right = direction(self.yaw + math.pi / 2)
        self.junction = layout.junctions.get(scenario.get("junction"))
        lane_mode = scenario.get("lane_mode", "one_way" if self.junction else "two_way")
        if lane_mode not in ("one_way", "two_way") or (self.junction and lane_mode != "one_way"):
            raise ValueError("Use one_way for the 40 cm junction approaches; the perimeter supports both modes")
        self.two_way = lane_mode == "two_way"
        self.turn = scenario.get("turn", "straight")
        if scenario.get("forbidden") == self.turn:
            raise ValueError("A required turn cannot also be forbidden")
        if self.junction:
            center = np.asarray(self.junction)
            start = center - self.forward * (1.23 if abs(self.forward[0]) > .5 else .74)
            after = .76 if self.turn != "straight" else .94
            angle = TURNS[self.turn] * math.pi / 2
            radius = .425
        else:
            if scenario["approach"] not in ("east", "west"):
                raise ValueError("North perimeter starts must be east or west")
            east = scenario["approach"] == "east"
            south = scenario.get("perimeter") == "south"
            # These tangents are in the supplied SVG (R850 outer black edge and R250 inner).
            factor = layout.meters_per_unit / .001
            radius = (.435 if east != south else .70) if self.two_way else .55
            radius *= factor
            center = np.array([6. if east else 1., 1.05]) * factor - (0, radius)
            if south:
                center[1] = layout.height - center[1]
            start = center - self.forward * 1.1 * factor
            angle = (1 if east != south else -1) * math.pi / 2
            after = .63 * factor
        final = center + direction(self.yaw + angle) * after
        if angle:
            d = 1. if angle > 0 else -1.
            tangent = center - radius * self.forward if self.junction else center
            arc_center = tangent + radius * d * self.right
            theta = np.linspace(0, math.pi / 2, 65)
            turn = arc_center + radius * (np.sin(theta)[:, None] * self.forward
                                          - d * np.cos(theta)[:, None] * self.right)
            if not self.junction:
                final = turn[-1] + direction(self.yaw + angle) * after
            self.points = np.vstack((start, turn, final))
        else:
            self.points = np.vstack((start, final))
        self.segments = np.diff(self.points, axis=0)
        self.lengths = np.linalg.norm(self.segments, axis=1)
        self.distance = np.r_[0, self.lengths.cumsum()]
        self.total = self.distance[-1]
        self.end_yaw = self.yaw + angle

    def project(self, xy):
        relative = xy - self.points[:-1]
        along = np.clip(np.einsum("ij,ij->i", relative, self.segments) / self.lengths**2, 0., 1.)
        nearest = self.points[:-1] + along[:, None] * self.segments
        distance_sq = np.sum((xy - nearest) ** 2, axis=1)
        index = np.argmin(distance_sq)
        return self.distance[index] + along[index] * self.lengths[index], math.sqrt(distance_sq[index])

    def point(self, progress):
        return np.array([np.interp(progress, self.distance, self.points[:, axis]) for axis in range(2)])

    def branch(self, before, after):
        if self.junction is None:
            return None
        for name, turn in TURNS.items():
            yaw = self.yaw + turn * math.pi / 2
            forward = direction(yaw)
            previous = (before - self.junction) @ forward
            current = (after - self.junction) @ forward
            if previous < .58 <= current:
                fraction = (.58 - previous) / (current - previous)
                cross = before + fraction * (after - before)
                if abs((cross - self.junction) @ direction(yaw + math.pi / 2)) <= .20:
                    return name
        return None


class JetRacerEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 10}

    def __init__(self, config=DEFAULT_CONFIG, split="train", scenario=None, render_mode="rgb_array",
                 camera_profile=None, steering_stage=False):
        self.cfg = load_config(config)
        self.steering_stage = steering_stage
        self.layout = Layout.load(self.cfg)
        self.vehicle = self.cfg["vehicle"]
        self.dt = self.cfg["dt_s"]
        self.substeps = self.cfg["physics_substeps"]
        self.render_mode = render_mode
        if self.dt <= 0 or self.substeps < 1 or self.cfg["max_seconds"] <= 0:
            raise ValueError("dt_s, physics_substeps and max_seconds must be positive")
        for key in ("width_m", "front_m", "rear_m", "wheelbase_m", "min_radius_m",
                    "speed_limit_mps", "motor_tau_s", "steering_tau_s"):
            if self.vehicle[key] <= 0:
                raise ValueError(f"vehicle.{key} must be positive")
        if self.vehicle["steering_delay_s"] < 0:
            raise ValueError("vehicle.steering_delay_s must be non-negative")
        self.metadata = {**type(self).metadata, "render_fps": round(1 / self.dt)}
        if split not in ("train", "heldout", "all"):
            raise ValueError("split must be train, heldout or all")
        settings_by_name = dict(self.cfg["scenarios"])
        if steering_stage:
            stage = self.cfg["steering_stage"]
            names = (*stage["train"], *stage["heldout"], *stage["extra_train_scenarios"])
            settings_by_name.update(stage["extra_train_scenarios"])
            settings_by_name = {name: settings_by_name[name] for name in names}
        self.scenarios = {name: settings for name, settings in settings_by_name.items()
                          if split in ("all", settings["split"]) and (scenario is None or scenario == name)}
        if not self.scenarios:
            raise ValueError(f"No scenarios selected in {split}: {scenario}")
        self.mount_config = self.cfg.get("camera_mount", {})
        self.train_mount_offsets = self.mount_config.get("train_offsets_deg", {})
        self.fixed_mount_offsets = self.mount_config.get("evaluation_offsets_deg", {})
        nominal_probability = self.mount_config.get("nominal_probability", 0.)
        if not 0. <= nominal_probability <= 1.:
            raise ValueError("camera_mount.nominal_probability must be in [0,1]")
        if set(self.train_mount_offsets) - set(MOUNT_AXES):
            raise ValueError("Unknown mount axis in train_offsets_deg")
        for axis, bounds in self.train_mount_offsets.items():
            if len(bounds) != 2 or not np.isfinite(bounds).all() or bounds[0] > bounds[1]:
                raise ValueError(f"Expected increasing finite offset range for {axis}")
        for name, offsets in self.fixed_mount_offsets.items():
            if (name in ("nominal", "randomized") or set(offsets) - set(MOUNT_AXES)
                    or any(not math.isfinite(x) for x in offsets.values())):
                raise ValueError(f"Invalid camera mount evaluation profile: {name}")
        self.camera_profiles = ("nominal", *self.fixed_mount_offsets)
        self.default_camera_profile = camera_profile or (
            "randomized" if split == "train" and self.train_mount_offsets else "nominal")
        cam = self.cfg["camera"]
        self.observation_space = gym.spaces.Box(0, 255, (cam["height"], cam["width"], 3), dtype=np.uint8)
        # First channel steers right for positive values. Second is forward throttle from zero to one.
        if steering_stage:
            self.action_space = gym.spaces.Box(-1., 1., (1,), dtype=np.float32)
        else:
            self.action_space = gym.spaces.Box(np.array([-1., 0.], np.float32), np.ones(2, np.float32))
        self.ended = True

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        names = tuple(self.scenarios)
        self.name = (options or {}).get("scenario") or names[self.np_random.integers(len(names))]
        settings = self.scenarios[self.name]
        self.route = Route(self.layout, settings)
        self.scene = Scene(self.layout, self.cfg, settings, self.np_random.integers(2**31))
        self.camera_profile = (options or {}).get("camera_profile", self.default_camera_profile)
        self.camera = Camera(self.layout, self.camera_settings(self.camera_profile), self.scene)
        self.xy = self.route.points[0].copy()
        self.yaw = self.route.yaw
        self.speed = self.steer = self.seconds = 0.
        self.progress = self.best = self.cross_track = 0.
        self.delay = deque([0.] * round(self.vehicle["steering_delay_s"] / self.dt))
        self.metrics = dict.fromkeys(METRICS, 0)
        self.on_line = False
        self.crossed_stop = False
        self.branch_taken = None
        self.reason = "running"
        self.ended = False
        self.last_image = self.camera.render(self.xy, self.yaw, self.light)
        return self.render(), self.info()

    def camera_settings(self, profile):
        settings = dict(self.cfg["camera"])
        if profile == "nominal":
            return settings
        if profile == "randomized":
            if self.np_random.random() < self.mount_config.get("nominal_probability", 0.):
                return settings
            offsets = {axis: float(self.np_random.uniform(*bounds))
                       for axis, bounds in self.train_mount_offsets.items()}
        elif profile in self.fixed_mount_offsets:
            offsets = self.fixed_mount_offsets[profile]
        else:
            raise ValueError(f"Unknown camera profile: {profile}. Use {', '.join(self.camera_profiles)}")
        for axis, offset in offsets.items():
            settings[axis] += offset
        return settings

    @property
    def light(self):
        return self.scene.phase(self.seconds)

    def corners(self):
        v = self.vehicle
        return footprint(self.xy, self.yaw, v["front_m"], v["rear_m"], v["width_m"])

    def stop_distance(self, corners):
        if not self.scene.light:
            return math.inf
        return -self.scene.scenario.get("stop_offset_m", .55) - np.max(
            (corners - self.route.junction) @ self.route.forward)

    def step(self, action):
        if self.ended:
            raise RuntimeError("Call reset before stepping a finished episode")
        action = np.asarray(action, dtype=np.float32)
        if action.shape != self.action_space.shape or not np.isfinite(action).all():
            raise ValueError(f"Expected finite action of shape {self.action_space.shape}")
        action = np.clip(action, self.action_space.low, self.action_space.high)
        if self.steering_stage:
            steer, throttle = float(action[0]), float(reference_action(self)[1])
        else:
            steer, throttle = action
        self.delay.append(float(steer))
        delayed = self.delay.popleft()
        v = self.vehicle
        limit = math.atan(v["wheelbase_m"] / v["min_radius_m"])
        dt = self.dt / self.substeps
        reward = -.035
        guide_steer = float(reference_action(self)[0]) if self.steering_stage else 0.
        for _ in range(self.substeps):
            before, old_corners, last_t = self.xy.copy(), self.corners(), self.seconds
            self.steer += (delayed * limit - self.steer) * -math.expm1(-dt / v["steering_tau_s"])
            self.speed += (throttle * v["speed_limit_mps"] - self.speed) * -math.expm1(-dt / v["motor_tau_s"])
            yaw_step = self.speed * math.tan(self.steer) * dt / v["wheelbase_m"]
            self.xy += self.speed * dt * direction(self.yaw + .5 * yaw_step)
            self.yaw += yaw_step
            self.seconds += dt
            corners = self.corners()
            line, outside_board = self.layout.contact(corners, self.route.two_way)
            if line:
                reward -= .012
                if not self.on_line:
                    self.metrics["line_contacts"] += 1
                    reward -= .7
            self.on_line = line

            if self.scene.light and not self.crossed_stop:
                old_gap, gap = self.stop_distance(old_corners), self.stop_distance(corners)
                if old_gap > 0. >= gap:
                    t = old_gap / (old_gap - gap)
                    at_crossing = old_corners + t * (corners - old_corners)
                    span = (at_crossing - self.route.junction) @ self.route.right
                    if span.min() <= .20 and span.max() >= -.20:
                        self.crossed_stop = True
                        if self.scene.phase(last_t + t * dt) == "red":
                            self.metrics["red_lights"] += 1
                            reward -= 8.

            if self.branch_taken is None:
                self.branch_taken = self.route.branch(before, self.xy)
                if self.branch_taken is not None and self.branch_taken != self.route.turn:
                    self.metrics["wrong_branch"] = 1
            self.progress, self.cross_track = self.route.project(self.xy)
            if self.progress > self.best and self.cross_track < .24:
                reward += 5. * (self.progress - self.best)
                self.best = self.progress
            if outside_board or self.scene.collision(corners):
                self.metrics["collisions"] += 1
                self.reason, reward = "collision", reward - 10.
                break
            if self.metrics["wrong_branch"]:
                self.reason, reward = "wrong_branch", reward - 8.
                break
            if (self.layout.distance_off_road(self.xy) > .035
                    or (self.route.junction is None and self.cross_track > .43)):
                self.reason, reward = "off_route", reward - 4.
                break
            if (self.progress >= self.route.total - .04 and self.cross_track < .12
                    and math.cos(self.yaw - self.route.end_yaw) > .8
                    and (self.route.junction is None or self.branch_taken == self.route.turn)):
                self.metrics["completed"] = 1
                self.reason, reward = "completed", reward + 10.
                break

        if self.steering_stage:
            reward -= .12 * (float(steer) - guide_steer) ** 2 + self.cross_track
        terminated = self.reason != "running"
        truncated = not terminated and self.seconds + 1e-9 >= self.cfg["max_seconds"]
        if truncated:
            self.reason = "timeout"
        self.ended = terminated or truncated
        self.last_image = self.camera.render(self.xy, self.yaw, self.light)
        return self.render(), float(reward), terminated, truncated, self.info()

    def render(self):
        return self.last_image.copy()

    def info(self):
        return {"scenario": self.name, "elapsed_s": self.seconds, "progress_m": float(self.progress),
                "cross_track_m": self.cross_track, "reason": self.reason, "branch_taken": self.branch_taken,
                "signal": self.light, "camera_profile": self.camera_profile,
                "camera_pose_deg": {axis: self.camera.settings[axis] for axis in MOUNT_AXES}, **self.metrics}


def reference_action(env, obey_signal=True):
    """Privileged geometric controller for fixture validation only."""
    turn = env.route.junction and env.route.turn != "straight"
    lookahead = .16 if turn else .19
    target = env.route.point(min(env.route.total, env.progress + lookahead))
    delta = target - env.xy
    yaw_error = math.atan2(delta[1], delta[0]) - env.yaw
    wheelbase = env.vehicle["wheelbase_m"]
    angle = math.atan2(2 * wheelbase * math.sin(yaw_error), np.linalg.norm(delta))
    limit = math.atan(wheelbase / env.vehicle["min_radius_m"])
    throttle = .51 if turn else .61
    if obey_signal and env.light != "green" and not env.crossed_stop:
        distance = env.stop_distance(env.corners())
        max_speed = max(0., (distance - .025) / max(.20, 2 * env.vehicle["motor_tau_s"]))
        throttle = min(throttle, max_speed / env.vehicle["speed_limit_mps"])
    return np.array([np.clip(angle / limit, -1., 1.), throttle], np.float32)

