"""Generate simulated steering corrections and fit a saved steering policy."""

import math
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from .env import MOUNT_AXES, reference_action
from .scene import direction


def route_pose(route, progress):
    point = route.point(progress)
    tangent = route.point(min(route.total, progress + .02)) - route.point(max(0., progress - .02))
    return point, math.atan2(tangent[1], tangent[0])


def collect_recovery_examples(model, env, seed, synthetic_count=8192, rollout_count=2048):
    rng = np.random.default_rng(seed)
    count = synthetic_count + rollout_count
    rgb = np.empty((count, *env.observation_space.shape), dtype=np.uint8)
    steering = np.empty((count, 1), np.float32)
    offsets = np.empty((count, 2), np.float32)
    camera_angles = np.empty((count, len(MOUNT_AXES)), np.float32)
    scenario_names = np.empty(count, dtype=f"<U{max(map(len, env.scenarios))}")
    sources = np.full(count, "perturbed", dtype="<U16")
    sources[synthetic_count:] = "policy_rollout"
    names = tuple(env.scenarios)

    def record(i, frame):
        point, heading = route_pose(env.route, env.progress)
        lateral = float((env.xy - point) @ direction(heading + math.pi / 2))
        heading_error = math.degrees(math.remainder(env.yaw - heading, math.tau))
        offsets[i] = lateral, heading_error
        rgb[i] = frame
        steering[i, 0] = reference_action(env)[0]
        camera_angles[i] = tuple(env.camera.settings[axis] for axis in MOUNT_AXES)
        scenario_names[i] = env.name

    for start in range(0, synthetic_count, 256):
        name = names[(start // 256) % len(names)]
        env.reset(seed=int(rng.integers(2**31)), options={"scenario": name})
        for i in range(start, min(start + 256, synthetic_count)):
            # Angles change between independent synthetic poses, not within a driving rollout.
            settings = env.camera_settings("randomized")
            env.camera.settings.update({axis: settings[axis] for axis in MOUNT_AXES})
            progress = rng.uniform(.03, env.route.total - .18)
            point, yaw = route_pose(env.route, progress)
            if rng.random() < .70:
                lateral = rng.choice((-1., 1.)) * rng.uniform(.04, .13 if env.route.two_way else .15)
                heading = rng.uniform(-23., 23.)
            else:
                lateral = rng.uniform(-.04, .04)
                heading = rng.uniform(-9., 9.)
            env.xy = point + lateral * direction(yaw + math.pi / 2)
            env.yaw = yaw + math.radians(heading)
            env.progress, _ = env.route.project(env.xy)
            record(i, env.camera.render(env.xy, env.yaw, env.light))
        if (start + 256) % 2048 == 0:
            print(f"Generated {start + 256} perturbed camera frames", flush=True)

    filled, episode = synthetic_count, 0
    while filled < count:
        name = names[episode % len(names)]
        frame, _ = env.reset(seed=int(rng.integers(2**31)), options={"scenario": name})
        episode += 1
        step = 0
        while filled < count and not env.ended:
            if step % 2 == 0:
                record(filled, frame)
                filled += 1
            action = model.predict(frame, deterministic=True)[0]
            frame, _, _, _, _ = env.step(action)
            step += 1
    print(f"Collected {rollout_count} policy images across {episode} training rollouts", flush=True)

    return {"rgb": rgb, "steering": steering, "pose_error": offsets,
            "pose_error_columns": np.array(["lateral_m", "heading_error_deg"]),
            "camera_pose_deg": camera_angles, "camera_axis": np.array(MOUNT_AXES),
            "scenario": scenario_names, "source": sources, "seed": np.array(seed)}


def fit_recovery(model, env, seed, output):
    output = Path(output)
    dataset = collect_recovery_examples(model, env, seed)
    filename = output / "recovery-training-data.npz"
    np.savez_compressed(filename, **dataset)
    print(f"Saved {len(dataset['rgb'])} labeled images to {filename}", flush=True)

    images = torch.from_numpy(np.ascontiguousarray(dataset["rgb"].transpose(0, 3, 1, 2)))
    targets = torch.from_numpy(dataset["steering"])
    count = len(images)
    policy = model.policy
    policy.set_training_mode(True)
    optimizer = torch.optim.Adam(policy.parameters(), lr=1.4e-4)
    rng = np.random.default_rng(seed + 1)
    for epoch in range(12):
        total = 0.
        for batch in rng.permutation(count).reshape(-1, 128):
            expected = targets[batch].to(model.device)
            steer = policy.get_distribution(images[batch].to(model.device)).distribution.mean
            loss = F.smooth_l1_loss(steer, expected)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total += loss.item() * len(batch)
        print(f"Recovery fit {epoch + 1}/12: loss {total / count:.4f}", flush=True)
    model.policy.optimizer.state.clear()
    with torch.no_grad():
        policy.log_std.fill_(math.log(.22))

