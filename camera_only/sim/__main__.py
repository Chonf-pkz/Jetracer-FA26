"""Commands for scene export, rollout checks, training and held-out evaluation."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path

from .env import JetRacerEnv, METRICS, reference_action
from .layout import DEFAULT_CONFIG
from .render import save_rgb


def positive_int(value):
    result = int(value)
    if result <= 0:
        raise argparse.ArgumentTypeError("must be positive")
    return result


def run_train(args):
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import CheckpointCallback
    from stable_baselines3.common.monitor import Monitor

    torch.set_num_threads(args.threads)
    args.output.mkdir(parents=True, exist_ok=True)
    base_env = JetRacerEnv(args.config, "train", args.scenario, camera_profile=args.camera_profile,
                           steering_stage=args.steering_stage)
    if args.recover_lane:
        base_env.train_mount_offsets = base_env.cfg["steering_stage"]["recovery_offsets_deg"]
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    env = Monitor(base_env, filename=str(args.output / f"episodes-{timestamp}.monitor.csv"),
                  info_keywords=(*METRICS, "scenario", "camera_profile", "camera_pose_deg"))
    print(f"Training camera profile: {base_env.default_camera_profile}", flush=True)
    if args.resume:
        options = {"learning_rate": 2.5e-5, "n_epochs": 2, "target_kl": .015} if args.recover_lane else {}
        model = PPO.load(args.resume, env=env, device=args.device, **options)
        if args.recover_lane:
            from .recovery import fit_recovery
            fit_recovery(model, base_env, args.seed, args.output)
            model.save(args.output / "recovery_before_ppo.zip")
    else:
        model = PPO("CnnPolicy", env, n_steps=args.rollout_steps,
                    batch_size=min(64, args.rollout_steps), n_epochs=4,
                    seed=args.seed, device=args.device, verbose=1,
                    learning_rate=1e-4 if args.steering_stage else 3e-4,
                    policy_kwargs={"log_std_init": -1.2} if args.steering_stage else None)
        if args.steering_stage:
            from .steering import warm_start
            warm_start(model, base_env, args.seed)
            model.save(args.output / "steering_warm_start.zip")
    checkpoint = CheckpointCallback(save_freq=args.checkpoint_every, save_path=str(args.output), name_prefix="ppo")
    starting_steps = model.num_timesteps
    try:
        model.learn(args.steps, callback=checkpoint, reset_num_timesteps=not args.resume)
    except KeyboardInterrupt:
        print("Stopped by keyboard; saving the latest PPO state")
    finally:
        env.close()
    destination = args.output / f"ppo_{model.num_timesteps}_final.zip"
    model.save(destination)
    print(f"Saved {destination} ({starting_steps} -> {model.num_timesteps} steps)")


def run_episodes(args, split, model=None):
    env = JetRacerEnv(args.config, split, args.scenario, steering_stage=getattr(args, "steering_stage", False))
    if model is not None and model.action_space.shape != env.action_space.shape:
        raise ValueError("Checkpoint action space differs from the requested mode. Check --steering-stage.")
    profiles = env.camera_profiles if args.all_camera_profiles else tuple(dict.fromkeys(
        args.camera_profile or ["nominal"]))
    invalid = set(profiles) - set(env.camera_profiles)
    if invalid:
        raise ValueError(f"Unknown fixed camera profiles: {sorted(invalid)}")
    episodes = []
    try:
        for profile in profiles:
            for name in env.scenarios:
                for index in range(args.episodes):
                    seed = args.seed + index
                    frames = args.frames / name if args.frames and index == 0 else None
                    if frames and (len(profiles) > 1 or profile != "nominal"):
                        frames = args.frames / profile / name
                    episodes.append(run_episode(env, seed, name, profile, model, frames))
    finally:
        env.close()
    return episodes


def run_episode(env, seed, name, profile, model, frames):
    obs, info = env.reset(seed=seed, options={"scenario": name, "camera_profile": profile})
    if frames:
        save_rgb(frames / "start.png", obs)
    captured = False
    total = 0.
    contact_peak = 0.
    states = {info["signal"]}
    while not env.ended:
        if model is None:
            action = reference_action(env)
            if env.steering_stage:
                action = action[:1]
        else:
            action = model.predict(obs, deterministic=True)[0]
        obs, reward, _, _, info = env.step(action)
        total += reward
        states.add(info["signal"])
        contact_peak = max(contact_peak, info["cross_track_m"])
        if frames and not captured and info["progress_m"] > .50:
            save_rgb(frames / "approach.png", obs)
            captured = True
    if frames:
        save_rgb(frames / "finish.png", obs)
    return {**info, "seed": seed, "reward": round(total, 3),
            "max_cross_track_m": round(contact_peak, 4), "signal_states": sorted(states)}


def summarize(rows):
    counts = {key: int(sum(row[key] for row in rows)) for key in METRICS}
    rates = {f"{key}_episode_rate": round(sum(row[key] > 0 for row in rows) / len(rows), 4)
             for key in METRICS}
    clean = sum(row["completed"] and all(not row[key] for key in METRICS[1:]) for row in rows)
    return {"episodes": len(rows), **counts, **rates, "clean_completions": clean,
            "clean_completion_rate": round(clean / len(rows), 4)}


def report(episodes, split, args, controller):
    scenarios = sorted({row["scenario"] for row in episodes})
    profiles = sorted({row["camera_profile"] for row in episodes})
    metrics = {"all": summarize(episodes)}
    metrics.update((name, summarize([row for row in episodes if row["scenario"] == name])) for name in scenarios)
    by_camera = {}
    for profile in profiles:
        rows = [row for row in episodes if row["camera_profile"] == profile]
        by_camera[profile] = {"all": summarize(rows), **{
            name: summarize([row for row in rows if row["scenario"] == name]) for name in scenarios
        }}
    checkpoint = getattr(args, "checkpoint", None)
    result = {"controller": controller, "split": split, "checkpoint": str(checkpoint) if checkpoint else None,
              "metrics": metrics, "by_camera_profile": by_camera, "episodes": episodes}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(metrics["all"]))
    print(args.output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    sub = parser.add_subparsers(dest="command", required=True)
    scene = sub.add_parser("scene", help="Export GLB and optional camera/overview PNGs")
    scene.add_argument("--scenario", default="a_right_signal")
    scene.add_argument("--seed", type=int, default=42)
    scene.add_argument("--camera-profile", default="nominal")
    scene.add_argument("--output", type=Path, default=Path("camera_only/sim/runs/smart-city.glb"))
    scene.add_argument("--preview", type=Path)

    train = sub.add_parser("train", help="Train PPO on training scenarios only")
    train.add_argument("--scenario")
    train.add_argument("--steering-stage", action="store_true", help="Policy steers; reference supplies throttle")
    train.add_argument("--camera-profile", choices=("nominal", "randomized"),
                       help="Defaults to randomized if train_offsets_deg is configured")
    train.add_argument("--steps", type=positive_int, default=100_000)
    train.add_argument("--rollout-steps", type=positive_int, default=256)
    train.add_argument("--checkpoint-every", type=positive_int, default=10_000)
    train.add_argument("--seed", type=int, default=42)
    train.add_argument("--threads", type=positive_int, default=2)
    train.add_argument("--device", default="cpu")
    train.add_argument("--resume", type=Path)
    train.add_argument("--recover-lane", action="store_true",
                       help="Fit simulated lane recovery labels before resuming steering PPO")
    train.add_argument("--output", type=Path, default=Path("camera_only/sim/runs/train"))

    for command in ("smoke", "evaluate"):
        run = sub.add_parser(command, help="Run geometry baseline" if command == "smoke" else "Score held-out episodes")
        run.add_argument("--scenario")
        run.add_argument("--episodes", type=positive_int, default=3 if command == "evaluate" else 1)
        run.add_argument("--seed", type=int, default=1201 if command == "evaluate" else 42)
        run.add_argument("--frames", type=Path)
        mounts = run.add_mutually_exclusive_group()
        mounts.add_argument("--camera-profile", action="append", help="Fixed camera profile; repeat to compare")
        mounts.add_argument("--all-camera-profiles", action="store_true",
                            help="Compare nominal and every configured fixed camera profile")
        run.add_argument("--output", type=Path, default=Path(f"camera_only/sim/runs/{command}.json"))
        if command == "evaluate":
            run.add_argument("--steering-stage", action="store_true", help="Evaluate steering with reference throttle")
            controller = run.add_mutually_exclusive_group(required=True)
            controller.add_argument("--checkpoint", type=Path)
            controller.add_argument("--reference", action="store_true")
            run.add_argument("--device", default="cpu")
    args = parser.parse_args()
    if args.command == "scene":
        from .export import export_scene

        env = JetRacerEnv(args.config, "all", args.scenario, camera_profile=args.camera_profile)
        env.reset(seed=args.seed)
        export_scene(env, args.output, args.preview)
        env.close()
        print(args.output)
        return
    if args.command == "train":
        if args.rollout_steps < 2:
            parser.error("--rollout-steps must be at least 2")
        if args.recover_lane and (not args.steering_stage or not args.resume or args.camera_profile == "nominal"):
            parser.error("--recover-lane requires --steering-stage, --resume and a randomized camera")
        run_train(args)
        return
    split = "all" if args.command == "smoke" else "heldout"
    model = None
    if getattr(args, "checkpoint", None):
        import torch
        from stable_baselines3 import PPO

        torch.set_num_threads(2)
        model = PPO.load(args.checkpoint, device=args.device)
    controller = "ppo_camera_rgb" if model else "geometry_reference"
    if model and args.steering_stage:
        controller += "_reference_throttle"
    report(run_episodes(args, split, model), split, args, controller)


if __name__ == "__main__":
    main()

