"""Initialize the one-action policy with simulated reference steering."""

import math

import numpy as np
import torch
from torch.nn import functional as F

from .env import reference_action
from .scene import direction


def warm_start(model, env, seed, examples=4096):
    rng = np.random.default_rng(seed)
    frames = np.empty((examples, *env.observation_space.shape), dtype=np.uint8)
    labels = np.empty((examples, 1), dtype=np.float32)
    # Keep each camera fixed across a block of sampled poses on its route.
    names = tuple(env.scenarios)
    for start in range(0, examples, 128):
        scenario = names[(start // 128) % len(names)]
        env.reset(seed=int(rng.integers(2**31)), options={"scenario": scenario})
        route = env.route
        for index in range(start, min(start + 128, examples)):
            progress = rng.uniform(0., route.total - .02)
            point = route.point(progress)
            tangent = route.point(min(route.total, progress + .015)) - point
            yaw = math.atan2(tangent[1], tangent[0])
            env.xy = point + rng.uniform(-.07, .07) * direction(yaw + math.pi / 2)
            env.yaw = yaw + math.radians(rng.uniform(-13., 13.))
            env.progress = progress
            frames[index] = env.camera.render(env.xy, env.yaw, env.light)
            labels[index, 0] = reference_action(env)[0]

    policy = model.policy
    policy.set_training_mode(True)
    images = torch.from_numpy(np.ascontiguousarray(frames.transpose(0, 3, 1, 2)))
    targets = torch.from_numpy(labels)
    optimizer = torch.optim.Adam(policy.parameters(), lr=3e-4)
    for epoch in range(7):
        total = 0.
        for batch in rng.permutation(examples).reshape(-1, 64):
            samples = images[batch].to(model.device)
            expected = targets[batch].to(model.device)
            logits = policy.get_distribution(samples).distribution.mean
            loss = F.smooth_l1_loss(logits, expected)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total += loss.item() * len(batch)
        print(f"Steering warm start {epoch + 1}/7: loss {total / examples:.4f}", flush=True)
