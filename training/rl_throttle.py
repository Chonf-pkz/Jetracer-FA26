"""Train a tabular Q-learning throttle governor on procedural simulation only.

Run on PC: python -m training.rl_throttle --config configs/rl_throttle.json
    --output-dir .local/rl-throttle/run01
This does not train PilotNet and does not use its weights or real recordings.
"""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

from runtime.controller import SPEEDTRACK_CONTROLLER_OPTIONS
from runtime.throttle_policy import RISK_LEVELS, STATE_COUNT, ThrottlePolicy, state_index
from .rl_sim import ReactiveTrackEnv, simulation_config


DEFAULTS = {
    "episodes": 3000,
    "eval_episodes": 60,
    "seed": 42,
    "min_throttle": .20,
    "max_throttle": .45,
    "learning_rate": .12,
    "discount": .985,
    "epsilon_start": 1.,
    "epsilon_end": .05,
    "epsilon_decay_fraction": .8,
    "min_state_visits": 25,
    "min_action_visits": 5,
    "log_every": 100,
    "simulation": {},
}
LIMITATION = ("Procedural simulation only: steering feedback is a delayed/noisy geometry proxy, not actual PilotNet inference. "
              "Motor response, grip, lane geometry and reward are assumptions without hardware calibration. "
              "The small observation table aliases hidden geometry and controller history. "
              "Held-out simulator performance does not establish real-track safety or improvement; validate on the vehicle.")


def resolved_config(values=None):
    values = values or {}
    if set(values) - set(DEFAULTS):
        raise ValueError("Unknown training options: " + str(sorted(set(values) - set(DEFAULTS))))
    config = dict(DEFAULTS, **values)
    for key in ("episodes", "eval_episodes", "seed", "min_state_visits", "min_action_visits", "log_every"):
        if type(config[key]) is not int or config[key] < (0 if key == "seed" else 1):
            raise ValueError(key + " must be a nonnegative seed or positive integer")
    if config["episodes"] >= 1_000_000:
        raise ValueError("episodes must stay below 1000000 to keep train and evaluation seed ranges disjoint")
    for key in ("min_throttle", "max_throttle", "learning_rate", "discount", "epsilon_start", "epsilon_end", "epsilon_decay_fraction"):
        if isinstance(config[key], bool) or not isinstance(config[key], (int, float)) or not math.isfinite(config[key]):
            raise ValueError(key + " must be finite numeric data")
    if not 0 <= config["min_throttle"] < config["max_throttle"] <= 1:
        raise ValueError("Expected 0 <= min_throttle < max_throttle <= 1")
    if not 0 < config["learning_rate"] <= 1 or not 0 <= config["discount"] < 1:
        raise ValueError("Expected learning_rate in (0,1] and discount in [0,1)")
    if not 0 <= config["epsilon_end"] <= config["epsilon_start"] <= 1 or not 0 < config["epsilon_decay_fraction"] <= 1:
        raise ValueError("Invalid exploration schedule")
    config["simulation"] = simulation_config(config["simulation"])
    return config


def q_update(q, state, action, reward, next_state, learning_rate, discount, ended=False):
    target = reward if ended else reward + discount * float(np.max(q[next_state]))
    q[state, action] += learning_rate * (target - q[state, action])


def supported_policy(q, visits, min_state_visits=25, min_action_visits=5):
    table = []
    for values, counts in zip(q, visits):
        eligible = counts >= min_action_visits
        if counts.sum() < min_state_visits or not eligible.any():
            table.append(None)
        else:
            scores = np.where(eligible, values, -np.inf)
            table.append(int(np.argmax(scores)))  # Lower risk wins exact ties.
    return table


def observation_index(observation, environment):
    return state_index(*observation, environment.dt, environment.max_throttle)


def _write_csv(path, rows):
    with Path(path).open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _episode(environment, seed, policy=None):
    observation = environment.reset(seed=seed, stage=3)
    ended = False
    while not ended:
        risk = None if policy is None else policy.recommend(*observation, environment.dt,
                                                           environment.min_throttle, environment.max_throttle)
        if risk is not None:
            environment.supported_steps += 1
        action = 0 if risk is None else RISK_LEVELS.index(risk)
        observation, _, ended, _ = environment.step(action)
    return environment.summary()


def evaluate_policy(document, config):
    """No exploration or Q updates; baseline and policy share each held-out seed."""
    policy = ThrottlePolicy(document)
    environment = ReactiveTrackEnv(config["simulation"], config["min_throttle"], config["max_throttle"])
    seeds = [config["seed"] + 1_000_000 + index for index in range(config["eval_episodes"])]
    pairs = []
    for seed in seeds:
        baseline = _episode(environment, seed)
        governed = _episode(environment, seed, policy)
        pairs.append(dict(seed=seed, baseline=baseline, policy=governed))
    summaries = {}
    for name in ("baseline", "policy"):
        episodes = [pair[name] for pair in pairs]
        completions = [episode for episode in episodes if episode["completed"]]
        summaries[name] = dict(episodes=len(episodes), completed=len(completions),
                               completion_rate=len(completions) / len(episodes),
                               lane_exits=sum(episode["reason"] == "lane_exit" for episode in episodes),
                               time_limits=sum(episode["reason"] == "time_limit" for episode in episodes),
                               stalled=sum(episode["reason"] == "stalled" for episode in episodes),
                               contacts=sum(episode["contacts"] for episode in episodes),
                               mean_progress_m=float(np.mean([episode["progress_m"] for episode in episodes])),
                               mean_return=float(np.mean([episode["episode_return"] for episode in episodes])),
                               mean_seconds_completed=float(np.mean([episode["simulated_seconds"] for episode in completions])) if completions else None,
                               mean_throttle=float(np.mean([episode["mean_throttle"] for episode in episodes])),
                               mean_supported_step_fraction=float(np.mean([episode["supported_step_fraction"] for episode in episodes])))
    common = [pair for pair in pairs if pair["baseline"]["completed"] and pair["policy"]["completed"]]
    comparison = dict(episodes=len(pairs), delta_convention="policy minus baseline",
                      completion_rate_delta=summaries["policy"]["completion_rate"] - summaries["baseline"]["completion_rate"],
                      total_contact_delta=summaries["policy"]["contacts"] - summaries["baseline"]["contacts"],
                      mean_progress_delta_m=float(np.mean([pair["policy"]["progress_m"] - pair["baseline"]["progress_m"] for pair in pairs])),
                      mean_return_delta=float(np.mean([pair["policy"]["episode_return"] - pair["baseline"]["episode_return"] for pair in pairs])),
                      both_completed_count=len(common),
                      mean_seconds_delta_both_completed=float(np.mean([pair["policy"]["simulated_seconds"] - pair["baseline"]["simulated_seconds"]
                                                                      for pair in common])) if common else None,
                      timing_note="Per-controller completion times have different survivor subsets; the paired time delta uses only seeds both complete")
    return dict(seeds=seeds, paired_episodes=pairs, summaries=summaries, paired_comparison=comparison,
                selection="Evaluation only; these held-out outcomes do not select or update the learned table")


def run_training(values, output_dir):
    config = resolved_config(values)
    output = Path(output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    if (output / "throttle_policy.json").exists() or (output / "q_values.npz").exists():
        raise FileExistsError("Choose a fresh output directory to keep policy provenance distinct")
    (output / "config.json").write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")
    rng = np.random.default_rng(config["seed"])
    q = np.zeros((STATE_COUNT, len(RISK_LEVELS)), dtype=np.float64)
    visits = np.zeros(q.shape, dtype=np.int64)
    environment = ReactiveTrackEnv(config["simulation"], config["min_throttle"], config["max_throttle"])
    history, seeds, transitions = [], [], 0
    started = time.perf_counter()
    for episode in range(config["episodes"]):
        seed = config["seed"] + episode
        seeds.append(seed)
        stage = min(3, episode * 4 // config["episodes"])
        observation = environment.reset(seed=seed, stage=stage)
        state = observation_index(observation, environment)
        fraction = min(1., episode / max(1., config["episodes"] * config["epsilon_decay_fraction"]))
        epsilon = config["epsilon_start"] + fraction * (config["epsilon_end"] - config["epsilon_start"])
        ended = False
        while not ended:
            if rng.random() < epsilon:
                action = int(rng.integers(len(RISK_LEVELS)))
            else:
                best = np.flatnonzero(q[state] == q[state].max())
                action = int(rng.choice(best))
            next_observation, reward, ended, _ = environment.step(action)
            next_state = observation_index(next_observation, environment)
            visits[state, action] += 1
            q_update(q, state, action, reward, next_state, config["learning_rate"], config["discount"], ended)
            observation, state = next_observation, next_state
            transitions += 1
        row = dict(episode=episode + 1, epsilon=epsilon, **environment.summary())
        history.append(row)
        if (episode + 1) % config["log_every"] == 0 or episode + 1 == config["episodes"]:
            print(json.dumps(dict(episode=episode + 1, episodes=config["episodes"], stage=stage,
                                  transitions=transitions, last_return=row["episode_return"],
                                  supported_states=int(np.count_nonzero(visits.sum(axis=1) >= config["min_state_visits"])))), flush=True)
    table = supported_policy(q, visits, config["min_state_visits"], config["min_action_visits"])
    training = dict(algorithm="tabular_q_learning", episodes=config["episodes"], transitions=transitions,
                    seeds=seeds, curriculum_stages=4, q_nonzero_entries=int(np.count_nonzero(q)),
                    supported_states=sum(action is not None for action in table), state_count=STATE_COUNT,
                    risk_levels=list(RISK_LEVELS), min_state_visits=config["min_state_visits"],
                    min_action_visits=config["min_action_visits"],
                    end_semantics="Finite-budget task: completion, exit, stall and time limit stop commands and have zero bootstrap",
                    wall_seconds=time.perf_counter() - started)
    config_digest = hashlib.sha256(json.dumps(config, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    document = dict(schema_version=1, kind="speedtrack_throttle_q", model_id="pilotnet",
                    min_throttle=config["min_throttle"], max_throttle=config["max_throttle"], table=table,
                    metadata=dict(created_utc=datetime.now(timezone.utc).isoformat(), training=training,
                                  config_sha256=config_digest, config=config,
                                  controller_options=dict(SPEEDTRACK_CONTROLLER_OPTIONS), limitation=LIMITATION))
    # Validate precisely the same runtime consumer before writing the artifact.
    ThrottlePolicy(document)
    evaluation = evaluate_policy(document, config)
    result = dict(schema_version=1, training=training, evaluation=evaluation, config=config, limitation=LIMITATION)
    np.savez_compressed(output / "q_values.npz", q_values=q, action_visits=visits)
    _write_csv(output / "training_history.csv", history)
    evaluation_rows = [dict(controller=name, **pair[name]) for pair in evaluation["paired_episodes"] for name in ("baseline", "policy")]
    _write_csv(output / "evaluation_episodes.csv", evaluation_rows)
    (output / "throttle_policy.json").write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    (output / "report.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", help="JSON settings, overridden by explicit flags")
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--episodes", type=int)
    parser.add_argument("--eval-episodes", type=int)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--min-throttle", type=float)
    parser.add_argument("--max-throttle", type=float)
    parser.add_argument("--max-steps", type=int, help="Override simulation.max_steps for a tiny smoke")
    args = parser.parse_args(argv)
    try:
        values = json.loads(Path(args.config).read_text(encoding="utf-8")) if args.config else {}
        if not isinstance(values, dict):
            raise ValueError("Config must be a JSON object")
        for key in ("episodes", "eval_episodes", "seed", "min_throttle", "max_throttle"):
            if getattr(args, key) is not None:
                values[key] = getattr(args, key)
        if args.max_steps is not None:
            values["simulation"] = dict(values.get("simulation", {}), max_steps=args.max_steps)
        result = run_training(values, args.output_dir)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    compact_training = {key: value for key, value in result["training"].items() if key != "seeds"}
    print(json.dumps(dict(output_dir=str(Path(args.output_dir).resolve()), training=compact_training,
                          evaluation=result["evaluation"]["summaries"],
                          paired_comparison=result["evaluation"]["paired_comparison"], limitation=LIMITATION), indent=2))


if __name__ == "__main__":
    main()
