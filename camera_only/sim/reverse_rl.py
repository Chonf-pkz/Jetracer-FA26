"""Learn how far to back up from RGB, continuing the saved CEM maneuver policy."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from . import render
from .junction import JunctionEnv, CASES, LIMIT, PULSES, REST, THROTTLE, observe
from .options_rl import Policy, clean
from .option_vision import lamp


def cache_material():
    cache = {}
    original = render.material_texture

    def get(layout, scene):
        # This task only contains junctions. The floor is static per glare map.
        key = (id(layout), repr(scene.glare), scene.scenario.get('show_yellow', True))
        if key not in cache:
            cache[key] = original(layout, scene)
        return cache[key]
    return patch.object(render, 'material_texture', get)


def sample(env, name, case, seed):
    rgb, _ = env.reset(seed=seed, options=dict(scenario=name, case=case))
    trace = [observe(rgb)]
    # Sweep physical stops at 4-command intervals. Only the decision images
    # are needed for fitting. Keep integrating all physics and contacts.
    draw = env.camera.render
    env.camera.render = lambda *args: rgb
    for _ in range(LIMIT):
        for gas in [-THROTTLE]*4 + [0.]*REST:
            _, _, done, timeout, info = env.step([0.,gas])
            if done or timeout or env.interlocked or info['line_contacts']:
                raise RuntimeError((name, case, info))
        rgb = draw(env.xy, env.yaw, env.light)
        trace.append(observe(rgb))
    env.camera.render = draw
    return dict(seed=seed, scenario=name, case=case, truth=env.route.turn, trace=trace)


def fit(rows):
    # Offline fitted Q iteration on transitions between sampled stops.
    # Larger actions skip intermediate observations; the small residual
    # motor coast differs slightly from a continuous pulse, so evaluate live.
    states = ('blind','cropped','partial','readable')
    table = {s:np.zeros(len(PULSES)) for s in states}
    history = []
    for iteration in range(24):
        returns = {s:[[] for _ in PULSES] for s in states}
        for row in rows:
            trace = row['trace']
            for i, (state, turn) in enumerate(trace):
                returns[state][0].append(12. if turn == row['truth'] else -18.)
                for j, blocks in enumerate(PULSES[1:],1):
                    if i+blocks > LIMIT:
                        continue
                    after = trace[i+blocks][0]
                    cost = .55 + .34*blocks + (4. if turn else 0.)
                    returns[state][j].append(-cost + .96*max(table[after]))
        for s in states:
            table[s] = np.array([float(np.mean(v)) if v else -20. for v in returns[s]])
        history.append({s:q.tolist() for s,q in table.items()})
    return history


def train(args):
    folder = args.out
    folder.mkdir(parents=True, exist_ok=False)
    weights = json.loads(args.resume.read_text())
    env = JunctionEnv('train')
    if abs(env.dt*env.vehicle['speed_limit_mps']-weights['command_scale']) > 1e-7:
        raise ValueError('Incompatible forward checkpoint')
    rows = []
    with cache_material(), (folder/'samples.jsonl').open('w') as log:
        for i in range(args.seeds):
            for name in env.scenarios:
                for case in CASES:
                    row = sample(env, name, case, args.seed+len(rows))
                    rows.append(row)
                    log.write(json.dumps(row)+'\n')
                    log.flush()
                    print(name, case, row['seed'], row['trace'][0],
                          next((k for k,(_,v) in enumerate(row['trace']) if v==row['truth']),None),
                          flush=True)
    history = fit(rows)
    weights['reverse_q'] = history[-1]
    weights['reverse_actions'] = list(PULSES)
    weights['parent_policy'] = args.resume.as_posix()
    (folder/'q-history.json').write_text(json.dumps(history,indent=2))
    (folder/'policy.json').write_text(json.dumps(weights,indent=2))
    print(history[-1])


def signal(rgb):
    return lamp(cv2.resize(rgb, (160,90), interpolation=cv2.INTER_AREA))


class Maneuver(Policy):
    """Keep the original forward parameters, compensating for negative commands."""
    def __init__(self, weights, option, blocks):
        self.weights = weights
        self.option = option
        self.distance = -blocks * 4 * THROTTLE * weights['command_scale']


def run_episode(env, weights, name, case, mount, seed, video=None, blocked=False, baseline=False):
    rgb, _ = env.reset(seed=seed,options=dict(scenario=name, case=case, camera_profile=mount, blocked=blocked))
    initial, _ = observe(rgb)
    wait = signal(rgb) == 'red'
    draw = env.camera.render
    blocks = steps = greens = 0
    decision = None
    events = []
    info = env.info()
    reward = 0.
    phase_cache = {}
    inert = lambda *args: rgb

    def tick(action, stage, need_frame=True):
        nonlocal rgb, info, steps, reward
        if video is not None:
            tile = cv2.resize(rgb[:,:,::-1], (640,360),interpolation=cv2.INTER_NEAREST)
            cv2.rectangle(tile,(0,0),(639,28),(23,24,27),-1)
            label = f"{stage}    t {steps*env.dt:.1f}s    throttle {action[1]:+.2f}    reverse {100*env.reverse_m:.1f} cm"
            cv2.putText(tile,label,(8,20),cv2.FONT_HERSHEY_SIMPLEX,.49,(230,240,255),1,cv2.LINE_AA)
            video.write(tile)
        # No visual input consumed during pulses or fixed forward commands.
        # Previews render every frame; all runs execute every physics substep.
        if stage == 'WAIT' and abs(env.speed)<1e-8:
            def stationary(xy, yaw, phase):
                if phase not in phase_cache:
                    phase_cache[phase] = draw(xy, yaw, phase)
                return phase_cache[phase]
            env.camera.render = stationary
        else:
            env.camera.render = draw if (video is not None or need_frame) else inert
        rgb, r, _, _, info = env.step(action)
        reward += r
        steps += 1

    while not env.ended:
        state, arrow = observe(rgb)
        wait |= signal(rgb) == 'red'
        values = weights['reverse_q'][state]
        pulse = 0 if baseline else PULSES[int(np.argmax(values))]
        pulse = min(pulse, LIMIT-blocks)
        events.append(dict(time=round(env.seconds,2), state=state, arrow=arrow, blocks=pulse))
        if not pulse:
            if not arrow:
                info['reason'] = 'unreadable_stop'
                break
            # Reconfirm from a second camera capture while stationary.
            tick([0.,0.], 'CONFIRM')
            if observe(rgb)[1] != arrow:
                info['reason'] = 'unstable_stop'
                break
            decision = arrow
            break
        for _ in range(4*pulse):
            tick([0.,-THROTTLE], 'REVERSE', False)
            if env.ended or env.interlocked:
                break
        if env.ended or env.interlocked:
            if env.interlocked:
                info['reason'] = 'rear_blocked'
            break
        blocks += pulse
        for i in range(REST):
            tick([0.,0.], 'BRAKE', i==REST-1)
            if env.ended:
                break

    if decision is not None:
        while wait and not env.ended:
            greens = greens+1 if signal(rgb)=='green' else 0
            if greens>=2:
                break
            tick([0.,0.], 'WAIT')
        policy = Maneuver(weights, decision, blocks)
        while not env.ended:
            tick(policy.drive(), 'GO '+decision.upper(), False)
    env.camera.render = draw
    return dict(**info, seed=seed, case=case, initial=initial, decision=decision,
                true_turn=env.route.turn, correct=decision==env.route.turn,
                clean=clean(info), reversed_cm=round(env.reverse_m*100,2), reward=reward,
                sign_xy=env.scene.sign_xy.tolist(), steps=steps, decisions=events)


def summarize(rows):
    return dict(n=len(rows),clean=sum(r['clean'] for r in rows),
                correct=sum(r['correct'] for r in rows),
                initially_unreadable=sum(r['initial']!='readable' for r in rows),
                reversed=sum(r['reversed_cm']>0 for r in rows),
                avg_reverse_cm=round(np.mean([r['reversed_cm'] for r in rows]),2),
                stops=sum(r['decision'] is None for r in rows),
                **{k:sum(r[k] for r in rows) for k in ('wrong_branch','line_contacts','collisions','red_lights')})


def evaluate(args):
    weights = json.loads((args.out/'policy.json').read_text())
    assert weights['reverse_actions']==list(PULSES)
    env = JunctionEnv('heldout')
    rows = []
    cases = ('original',) if args.original else CASES
    path = args.out/(args.name+'.json')
    if path.exists():
        raise FileExistsError(path)
    with cache_material(), path.with_suffix('.jsonl').open('x') as log:
        for case in cases:
            for name in env.scenarios:
                for mount in (('randomized',) if args.random else env.camera_profiles):
                    for i in range(args.seeds):
                        seed = args.seed + len(rows)
                        row = run_episode(env, weights, name, case, mount, seed, baseline=args.baseline)
                        rows.append(row)
                        log.write(json.dumps(row)+'\n')
                        log.flush()
                        if not row['clean']:
                            print('FAIL', name,case,mount,seed,row['reason'],row['decisions'],flush=True)
                print(case,name,summarize([r for r in rows if r['case']==case and r['scenario']==name]),flush=True)
    total = summarize(rows)
    details = {case:summarize([r for r in rows if r['case']==case]) for case in cases}
    path.write_text(json.dumps(dict(total=total,cases=details,rows=rows),indent=2))
    print(total)


def preview(args):
    weights = json.loads((args.out/'policy.json').read_text())
    env = JunctionEnv('heldout')
    rows = json.loads((args.out/(args.name+'.json')).read_text())['rows']
    with cache_material():
        for case, name, mount in [('post','b_right_clutter','nominal'),('edge','b_left_signal','left_lean')]:
            r = next(r for r in rows if (r['case'],r['scenario'],r['camera_profile'])==(case,name,mount))
            file = args.out/(case+'.mp4')
            writer = cv2.VideoWriter(str(file),cv2.VideoWriter_fourcc(*'mp4v'),1/env.dt,(640,360))
            if not writer.isOpened():
                raise IOError(file)
            try:
                result = run_episode(env, weights, name, case, mount, r['seed'], video=writer)
                assert result['decisions']==r['decisions'] and result['clean']==r['clean']
                print(case,result['decisions'],result['clean'],flush=True)
            finally:
                writer.release()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=('train','evaluate','preview'))
    p.add_argument('out',type=Path)
    p.add_argument('--resume',type=Path,default=Path('camera_only/sim/runs/jet5-cem-01/policy.json'))
    p.add_argument('--seed',type=int, default=7400)
    p.add_argument('--seeds',type=int,default=3)
    p.add_argument('--name',default='heldout')
    p.add_argument('--random',action='store_true')
    p.add_argument('--original',action='store_true')
    p.add_argument('--baseline',action='store_true')
    args = p.parse_args()
    if args.seeds<1:
        p.error('Expected at least one seed')
    if args.mode=='train':
        train(args)
    elif args.mode=='evaluate':
        evaluate(args)
    else:
        preview(args)
