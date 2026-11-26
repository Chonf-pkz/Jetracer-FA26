"""PC-only reactive track simulator, not a calibrated JetRacer digital twin.

Coordinates are distance along a procedural road, lateral offset and relative
heading. A lagged bicycle model reacts to the *applied* controller commands.
The scalar steering observation is a noisy geometry-derived proxy: no camera,
PilotNet checkpoint, real logs, or measured motor-speed calibration is used.
"""
from collections import deque
import math
import random

from runtime.controller import AdaptiveDriveController, SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.throttle_policy import RISK_LEVELS


SIM_DEFAULTS = {
    "dt": 0.05,
    "max_steps": 1000,
    "track_length": 10.0,
    "wheelbase": 0.26,
    "lane_half_width": 0.32,
    "vehicle_half_width": 0.085,
    "max_steering_angle": 0.52,
    "motor_speed_scale": 5.0,
    "motor_deadband": 0.09,
    "prediction_noise": 0.025,
    "progress_reward": 8.0,
    "contact_event_penalty": 8.0,
    "contact_time_penalty": 1.5,
    "exit_penalty": 45.0,
    "completion_bonus": 12.0,
    "time_penalty": 0.1,
    "smoothness_penalty": 0.4,
}


def simulation_config(values=None):
    values = values or {}
    if set(values) - set(SIM_DEFAULTS):
        raise ValueError("Unknown simulation options: " + str(sorted(set(values) - set(SIM_DEFAULTS))))
    config = dict(SIM_DEFAULTS, **values)
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
           for value in config.values()):
        raise ValueError("Simulation settings must be finite numbers")
    if not 1 / 120 <= config["dt"] <= .2:
        raise ValueError("Simulation dt must match the controller interval [1/120, .2]")
    if type(config["max_steps"]) is not int or config["max_steps"] < 1:
        raise ValueError("max_steps must be a positive integer")
    positive = ("track_length", "wheelbase", "lane_half_width", "vehicle_half_width",
                "max_steering_angle", "motor_speed_scale", "progress_reward")
    if any(config[key] <= 0 for key in positive):
        raise ValueError("Physical dimensions and progress reward must be positive")
    if config["vehicle_half_width"] >= config["lane_half_width"]:
        raise ValueError("Vehicle must fit inside the lane")
    if config["motor_deadband"] < 0 or config["prediction_noise"] < 0:
        raise ValueError("Deadband and observation noise must be nonnegative")
    if any(config[key] < 0 for key in ("contact_event_penalty", "contact_time_penalty", "exit_penalty",
                                      "completion_bonus", "time_penalty", "smoothness_penalty")):
        raise ValueError("Reward penalties and completion bonus must be nonnegative")
    return config


class ProceduralTrack:
    def __init__(self, length, amplitude, sign):
        self.length = float(length)
        self.edges = [fraction * self.length for fraction in (0., .15, .40, .55, .80, 1.)]
        self.amplitudes = (0., sign * amplitude, 0., -sign * amplitude * .85, sign * amplitude * .55)

    def curvature(self, progress):
        for index, amplitude in enumerate(self.amplitudes):
            if progress <= self.edges[index + 1]:
                fraction = max(0., (progress - self.edges[index]) / (self.edges[index + 1] - self.edges[index]))
                return amplitude * math.sin(math.pi * fraction) ** 2
        return 0.


class ReactiveTrackEnv:
    def __init__(self, config=None, min_throttle=.20, max_throttle=.45):
        self.config = simulation_config(config)
        if not 0 <= min_throttle < max_throttle <= 1:
            raise ValueError("Expected 0 <= min_throttle < max_throttle <= 1")
        self.min_throttle, self.max_throttle = float(min_throttle), float(max_throttle)
        self.controller = AdaptiveDriveController(min_throttle=self.min_throttle, max_throttle=self.max_throttle,
                                                 **SPEEDTRACK_CONTROLLER_OPTIONS)
        self.ended = True

    def reset(self, seed, stage=3, start_mode=None):
        if stage not in (0, 1, 2, 3):
            raise ValueError("Curriculum stage must be 0, 1, 2, or 3")
        self.seed, self.stage = int(seed), int(stage)
        self.rng = random.Random(self.seed)
        self.dt = self.config["dt"]
        self.start_mode = start_mode or ("straight" if stage == 0 else ("straight", "left", "right")[self.seed % 3])
        if self.start_mode not in ("straight", "left", "right"):
            raise ValueError("start_mode must be straight, left, or right")
        sign = -1 if self.start_mode == "left" else 1 if self.start_mode == "right" else self.rng.choice((-1, 1))
        amplitude = (.35, .85, 1.45, 2.1)[stage] * self.rng.uniform(.8, 1.2)
        length = self.config["track_length"] * self.rng.uniform(.9, 1.1)
        self.track = ProceduralTrack(length, amplitude, sign)
        self.progress = .25 * length if self.start_mode != "straight" else 0.
        self.start_progress = self.progress
        clearance = self.config["lane_half_width"] - self.config["vehicle_half_width"]
        self.offset = self.rng.uniform(-.60, .60) * clearance * (stage / 3.)
        self.heading = self.rng.uniform(-.10, .10) * (stage / 3.)
        self.speed, self.wheel_angle = 0., 0.
        self.motor_scale = self.config["motor_speed_scale"] * self.rng.uniform(.85, 1.15)
        self.motor_tau = self.rng.uniform(.16, .32)
        self.steering_tau = self.rng.uniform(.045, .12)
        self.lateral_acceleration_limit = self.rng.uniform(1.3, 2.1)
        self.lag_steps = self.rng.randint(1 + stage // 2, 3 + stage)
        self.observation_bias = self.rng.uniform(-.035, .035) * stage / 3.
        self.controller.reset()
        # The notebook's last *applied* command is STOP after a reset, although
        # the internal controller initializes its throttle accumulator to min.
        self.applied_steering, self.applied_throttle = 0., 0.
        self.previous_raw = None
        ideal = self._ideal_steering()
        self._predictions = deque([ideal] * self.lag_steps)
        self.raw_steering = self._observe()
        self.steps, self.contacts, self.contact_steps, self.return_sum = 0, 0, 0, 0.
        self.peak_offset, self.command_variation = abs(self.offset), 0.
        self.throttle_sum, self.supported_steps, self.risk_steps = 0., 0, 0
        self._contact_before = False
        self._stalled_seconds = 0.
        self.ended, self.reason = False, None
        return self.observation()

    def _ideal_steering(self):
        # Preview and correction are hidden simulator geometry, not image inference.
        preview = self.progress + .30 + .15 * self.speed
        feedforward = math.atan(self.config["wheelbase"] * self.track.curvature(preview))
        correction = -.95 * self.heading - 1.35 * self.offset
        normalized = (feedforward + correction) / (self.config["max_steering_angle"] * self.controller.steering_gain)
        return max(-1., min(1., normalized))

    def _observe(self):
        self._predictions.append(self._ideal_steering())
        lagged = self._predictions.popleft()
        noise = self.rng.gauss(0., self.config["prediction_noise"] * (.4 + .2 * self.stage))
        return max(-1., min(1., lagged + self.observation_bias + noise))

    def observation(self):
        return (self.raw_steering, self.previous_raw, self.applied_steering, self.applied_throttle)

    def step(self, action):
        if self.ended:
            raise RuntimeError("Episode ended; call reset before another step")
        if type(action) is not int or not 0 <= action < len(RISK_LEVELS):
            raise ValueError("Action must index RISK_LEVELS")
        old_steering, old_throttle, old_progress = self.applied_steering, self.applied_throttle, self.progress
        risk = RISK_LEVELS[action]
        command = self.controller.update(self.raw_steering, self.dt, external_risk=risk)
        self.applied_steering, self.applied_throttle = command.steering, command.throttle
        target_speed = max(0., command.throttle - self.config["motor_deadband"]) * self.motor_scale
        desired_angle = command.steering * self.config["max_steering_angle"]
        # Three integration substeps reduce numerical error at short-radius bends.
        integration_dt = self.dt / 3.
        for _ in range(3):
            self.speed += (target_speed - self.speed) * (1 - math.exp(-integration_dt / self.motor_tau))
            self.wheel_angle += (desired_angle - self.wheel_angle) * (1 - math.exp(-integration_dt / self.steering_tau))
            curvature = self.track.curvature(self.progress)
            progress_rate = self.speed * math.cos(self.heading) / max(.25, 1 - curvature * self.offset)
            yaw_rate = self.speed / self.config["wheelbase"] * math.tan(self.wheel_angle)
            grip_limit = self.lateral_acceleration_limit / max(.1, self.speed)
            yaw_rate = max(-grip_limit, min(grip_limit, yaw_rate))
            self.offset += self.speed * math.sin(self.heading) * integration_dt
            self.heading += (yaw_rate - curvature * progress_rate) * integration_dt
            self.progress = max(0., self.progress + progress_rate * integration_dt)
        self.progress = min(self.progress, self.track.length)
        delta_progress = self.progress - old_progress
        self.steps += 1
        contact = abs(self.offset) + self.config["vehicle_half_width"] >= self.config["lane_half_width"]
        new_contact = contact and not self._contact_before
        self.contacts += int(new_contact)
        self.contact_steps += int(contact)
        self._contact_before = contact
        variation = abs(command.throttle - old_throttle) + .2 * abs(command.steering - old_steering)
        self.command_variation += variation
        self.throttle_sum += command.throttle
        self.risk_steps += int(risk > 0)
        self.peak_offset = max(self.peak_offset, abs(self.offset))
        offset_ratio = self.offset / (self.config["lane_half_width"] - self.config["vehicle_half_width"])
        reward = (self.config["progress_reward"] * delta_progress - self.config["time_penalty"] * self.dt
                  - .2 * offset_ratio ** 2 * self.dt - self.config["smoothness_penalty"] * variation
                  - self.config["contact_event_penalty"] * int(new_contact)
                  - self.config["contact_time_penalty"] * self.dt * int(contact))
        self._stalled_seconds = self._stalled_seconds + self.dt if delta_progress < .0001 else 0.
        if abs(self.offset) >= self.config["lane_half_width"] + .02:
            self.reason = "lane_exit"
            reward -= self.config["exit_penalty"]
        elif self.progress >= self.track.length:
            self.reason = "completed"
            reward += self.config["completion_bonus"]
        elif self._stalled_seconds >= 4.:
            self.reason = "stalled"
            reward -= self.config["exit_penalty"]
        elif self.steps >= self.config["max_steps"]:
            self.reason = "time_limit"
        self.ended = self.reason is not None
        self.previous_raw = self.raw_steering
        self.raw_steering = self._observe()
        self.return_sum += reward
        if self.ended:
            # Finite-budget episodes stop here. Never apply actions or bootstrap
            # into a reset episode, including when the budget expires.
            self.applied_steering, self.applied_throttle = 0., 0.
        info = self.summary()
        info.update(truncated=self.reason == "time_limit", terminated=self.ended and self.reason != "time_limit",
                    target_throttle=command.target_throttle, external_risk=risk,
                    delta_progress_m=delta_progress)
        return self.observation(), reward, self.ended, info

    def summary(self):
        return dict(seed=self.seed, stage=self.stage, start_mode=self.start_mode, reason=self.reason,
                    completed=self.reason == "completed", steps=self.steps, simulated_seconds=self.steps * self.dt,
                    progress_m=self.progress - self.start_progress, available_distance_m=self.track.length - self.start_progress,
                    completion_fraction=(self.progress - self.start_progress) / (self.track.length - self.start_progress),
                    contacts=self.contacts, contact_steps=self.contact_steps, peak_offset_m=self.peak_offset,
                    mean_throttle=self.throttle_sum / max(1, self.steps), command_variation=self.command_variation,
                    risk_step_fraction=self.risk_steps / max(1, self.steps),
                    supported_step_fraction=self.supported_steps / max(1, self.steps), episode_return=self.return_sum)
