"""CEM policy search for the short, fixed-start RGB JetRacer tasks.

The policy commits to a motor primitive after reading the approach image and
waiting for green. Distance inside the primitive is integrated from commanded
throttle. This is NOT a general lane follower or a real-car control module.
"""
import argparse
import copy
import json
import math
from pathlib import Path

import numpy as np

from .env import JetRacerEnv, METRICS
from .option_vision import classify, lamp

ARROWS = {'turn_left_only': 'left', 'turn_right_only': 'right', 'straight_only': 'straight'}
# Gaussian means based on the nominal board dimensions. The remaining parameters
# are fitted using only episodic returns. Positive preload biases into the bend.
# Fields: turn onset (m), peak steering, additional arc (m), throttle, preload.
PRIOR = {
    'straight': [0., 0., 0., .45, 0.],
    'left': [.78, .96, 0., .50, 0.],
    'right': [.78, .96, 0., .50, 0.],
    'outer_left': [1.06, .63, 0., .50, 0.],
    'outer_right': [1.06, .98, 0., .50, 0.],
}


class Policy:
    def __init__(self, rgb, weights, detector=None):
        self.weights = weights
        self.option, self.stem = classify(rgb)
        self.detection = None
        self.wait = lamp(rgb) == 'red'
        self.distance = 0.
        self.greens = 0
        self.wait_steps = 0
        if detector is not None:
            detections = detector.detect(rgb[:, :, ::-1].copy())
            # The renderer differs from Jetson photos. Never advance on a YOLO
            # green alone. Veto conflicting high-confidence arrow observations.
            for box in detections:
                if box['class'] in ARROWS and box['bbox'][0] > rgb.shape[1] / 2:
                    self.detection = ARROWS[box['class']]
                    if self.option in ARROWS.values() and self.option != self.detection:
                        self.option = 'stop'
                    break
            if any(b['class'] == 'traffic_light_red' for b in detections):
                self.wait = True

    def ready(self, rgb):
        if self.option == 'stop':
            return False
        if self.wait:
            self.greens = self.greens + 1 if lamp(rgb) == 'green' else 0
            self.wait = self.greens < 2
            self.wait_steps += int(self.wait)
        return not self.wait

    def drive(self):
        start, lock, extra, throttle, bias = self.weights['params'][self.option]
        delta = self.weights['command_scale'] * throttle
        begin, end = self.distance, self.distance + delta
        self.distance = end
        if self.option == 'straight':
            return [0., throttle]
        # Integrate a rectangular pulse over the control interval. Fractional
        # first and last commands avoid rounding the arc to whole timesteps.
        radius = self.weights['wheelbase'] / math.tan(lock*self.weights['limit'])
        finish = start + math.pi*radius/2 + extra
        overlap = max(0., min(finish, end) - max(start, begin))
        steer = lock * overlap / delta
        if 0. <= begin and end <= start:
            steer += bias * math.sin(2*math.pi*(begin + delta/2)/start)
        sign = -1 if self.option.endswith('left') else 1
        return [sign * min(1., steer), throttle]


def make_weights(env):
    wheelbase = env.vehicle['wheelbase_m']
    return dict(params=copy.deepcopy(PRIOR), wheelbase=wheelbase,
                limit=math.atan(wheelbase/env.vehicle['min_radius_m']),
                command_scale=env.dt * env.vehicle['speed_limit_mps'])


def clean(info):
    return bool(info['completed'] and not any(info[key] for key in METRICS[1:]))


def rollout(env, policy, collect=None):
    total, peak, steps = 0., 0., 0
    rgb = env.render()
    released = False
    while True:
        released = released or policy.ready(rgb)
        action = policy.drive() if released else [0., 0.]
        if collect is not None:
            collect(rgb, action)
        rgb, reward, done, timeout, info = env.step(action)
        total += reward - 22. * info['cross_track_m']**2
        peak = max(peak, info['cross_track_m'])
        steps += 1
        if done or timeout:
            break
    total -= 4 * sum(info[k] for k in METRICS[1:]) + 8*peak
    return dict(**info, option=policy.option, detection=policy.detection,
                waiting=policy.wait_steps, clean=clean(info), score=total,
                steps=steps, peak_error_m=peak)


def trial(snapshot, decision, params):
    # Once committed, the primitive consumes no more images. Keep physics and
    # all scoring identical, skip only unused camera work during search.
    env = copy.copy(snapshot)
    env.xy, env.metrics, env.delay = snapshot.xy.copy(), snapshot.metrics.copy(), snapshot.delay.copy()
    env.camera = copy.copy(snapshot.camera)
    env.camera.render = lambda *args: snapshot.last_image
    policy = copy.deepcopy(decision)
    policy.weights['params'][policy.option] = params.tolist()
    return rollout(env, policy)


def train(folder, seed, generations, population):
    env = JetRacerEnv(split='train')
    extra = env.cfg['steering_stage']['extra_train_scenarios']['south_outer_east']
    assert extra['split'] == 'train'
    env.scenarios['south_outer_east'] = extra
    rng = np.random.default_rng(seed)
    weights = make_weights(env)
    results = {}
    with (folder/'search.jsonl').open('x') as log:
        for index, name in enumerate(env.scenarios):
            rgb, _ = env.reset(seed=seed+index, options={'scenario': name})
            policy = Policy(rgb, weights)
            while not policy.ready(rgb):
                rgb, _, done, truncated, _ = env.step([0., 0.])
                if done or truncated:
                    raise RuntimeError(f'No decision on {name}')
            key = policy.option
            if key in results:
                raise RuntimeError(f'Duplicate maneuver {key} on {name}')
            mean = np.array(weights['params'][key])
            std = np.array([.055, .05, .028, .09, .036])
            lower = np.array([.60, .48, -.095, .40, -.095])
            upper = np.array([1.24, 1., .095, .72, .095])
            if key == 'straight':
                lower[[0,1,2,4]] = upper[[0,1,2,4]] = 0.
            best = None
            for generation in range(2 if key == 'straight' else generations):
                batch = np.clip(rng.normal(mean, std, (population, len(mean))), lower, upper)
                batch[0] = mean
                if best is not None:
                    batch[1] = best[1]
                records = []
                for vec in batch:
                    info = trial(env, policy, vec)
                    row = dict(generation=generation, params=vec.tolist(), **info)
                    log.write(json.dumps(row)+'\n')
                    records.append((info['score'], vec, info))
                log.flush()
                records.sort(key=lambda row: -row[0])
                best = records[0]
                elite = np.array([r[1] for r in records[:max(2,population//4)]])
                mean = .25 * mean + .75 * elite.mean(0)
                std = .3 * std + .7 * elite.std(0)
                print(name, generation, round(best[0],3), best[2]['reason'],
                      'lines', best[2]['line_contacts'], flush=True)
                if generation >= 4 and best[2]['clean'] and sum(r[2]['clean'] for r in records) >= .7*population:
                    break
            weights['params'][key] = best[1].tolist()
            results[key] = best[2]
            (folder/'search-best.json').write_text(json.dumps(results,indent=2))
    assert set(results)==set(PRIOR)
    weights.update(seed=seed, generations=generations, population=population)
    (folder/'policy.json').write_text(json.dumps(weights,indent=2))
    return weights


def summary(rows):
    return dict(episodes=len(rows), **{k: sum(row[k] for row in rows) for k in (*METRICS, 'clean')},
                timeouts=sum(r['reason']=='timeout' for r in rows),
                detector_arrows=sum(r['detection'] is not None for r in rows),
                max_error_m=max(r['peak_error_m'] for r in rows))


def extend_approach(env, extra):
    """Separate diagnostic only. Extend the first straight segment backwards."""
    if not 0 < extra <= .30:
        raise ValueError('Expected a positive lead-in up to 30 cm')
    route = env.route
    route.points[0] -= extra * route.forward
    route.segments[0] = route.points[1] - route.points[0]
    route.lengths[0] = np.linalg.norm(route.segments[0])
    route.distance[1:] = route.lengths.cumsum()
    route.total = route.distance[-1]
    env.xy = route.points[0].copy()
    env.last_image = env.camera.render(env.xy, env.yaw, env.light)
    return env.render()


def evaluate(folder, weights, seeds, detector=None, split='heldout', preview=False, prefix='', lead=0.):
    from . import render
    from unittest.mock import patch
    import cv2

    env = JetRacerEnv(split=split)
    if split == 'train':
        env.scenarios['south_outer_east'] = env.cfg['steering_stage']['extra_train_scenarios']['south_outer_east']
    path = folder / (prefix + (f'lead-{lead:.3f}-' if lead else '') + split + '.json')
    if path.exists():
        raise FileExistsError(path)
    rows = []
    videos = {}
    # Material depends only on layout, yellow markings and glare, not pose.
    # Cache identical render inputs. Always run the complete environment step.
    material = render.material_texture
    cache = {}

    def texture(layout, scene):
        yellow = scene.scenario.get('show_yellow', scene.scenario.get('lane_mode') != 'one_way'
                                    or scene.junction is not None)
        key = (yellow, repr(scene.glare))
        if key not in cache:
            cache[key] = material(layout, scene)
        return cache[key]

    def play(rgb, name):
        policy = Policy(rgb, weights, detector)
        policy.distance = -lead
        renderer = env.camera.render
        stationary = {}

        def render_frame(xy, yaw, phase):
            if np.array_equal(xy, origin) and yaw == first_yaw:
                if phase not in stationary:
                    stationary[phase] = renderer(xy, yaw, phase)
                return stationary[phase]
            return renderer(xy, yaw, phase)

        origin, first_yaw = env.xy.copy(), env.yaw
        env.camera.render = render_frame
        clip = []

        def draw(image, action):
            tile = cv2.resize(image[:,:,::-1], (480,270), interpolation=cv2.INTER_NEAREST)
            cv2.rectangle(tile, (0,0), (479,24), (30,30,30), -1)
            text = f"{name}  {env.seconds:4.1f}s   steer {action[0]:+.2f}  gas {action[1]:.2f}"
            cv2.putText(tile, text, (6,17), cv2.FONT_HERSHEY_SIMPLEX, .48, (255,255,255), 1, cv2.LINE_AA)
            clip.append(tile)

        info = rollout(env, policy, draw if preview and seed == seeds[0] and mount=='nominal' else None)
        if clip:
            draw(env.render(), [0,0])
            videos[name] = clip
        return info

    with patch.object(render, 'material_texture', texture):
        for name in env.scenarios:
            for mount in env.camera_profiles:
                for seed in seeds:
                    rgb, _ = env.reset(seed=seed, options={'scenario':name, 'camera_profile':mount})
                    if lead:
                        rgb = extend_approach(env, lead)
                    info = play(rgb, name)
                    rows.append(dict(seed=seed, **info))
                    print(name, mount, seed, info['option'], info['reason'], info['clean'], flush=True)
                report = dict(lead_in_m=lead, detector_enabled=detector is not None,
                              total=summary(rows), by_scenario={n:summary([r for r in rows if r['scenario']==n])
                    for n in set(r['scenario'] for r in rows)}, episodes=rows)
                path.write_text(json.dumps(report, indent=2))
    if len(videos)==4:
        writer = cv2.VideoWriter(str(path.with_suffix('.mp4')), cv2.VideoWriter_fourcc(*'mp4v'),
                                 1/env.dt, (960,540))
        if not writer.isOpened():
            raise OSError('Could not open preview writer')
        for i in range(max(map(len, videos.values()))):
            a,b,c,d = [clip[min(i,len(clip)-1)] for clip in videos.values()]
            writer.write(np.vstack([np.hstack([a,b]), np.hstack([c,d])]))
        writer.release()
    print(report['total'])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=['train','check','evaluate'])
    p.add_argument('folder', type=Path)
    p.add_argument('--seed', type=int)
    p.add_argument('--episodes', type=int, default=3)
    p.add_argument('--generations', type=int, default=8)
    p.add_argument('--population', type=int, default=10)
    p.add_argument('--detector', type=Path)
    p.add_argument('--preview', action='store_true')
    p.add_argument('--lead-in', type=float, default=0., help='Separate extended-route evaluation, meters')
    p.add_argument('--prefix', default='')
    args = p.parse_args()
    if args.mode == 'train':
        args.folder.mkdir(parents=True, exist_ok=False)
        train(args.folder, args.seed or 735, args.generations, args.population)
    else:
        weights = json.loads((args.folder/'policy.json').read_text())
        detector = None
        if args.detector:
            from camera_only.training.src.camera_signs import SignDetector
            detector = SignDetector(args.detector, confidence=.65)
        first = args.seed or (1201 if args.mode == 'evaluate' else 501)
        evaluate(args.folder, weights, list(range(first, first+args.episodes)), detector,
                 'heldout' if args.mode == 'evaluate' else 'train', args.preview, args.prefix, args.lead_in)


if __name__ == '__main__':
    main()
