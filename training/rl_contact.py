"""Fit an offline contact cost and propose conservative changes to a PilotNet throttle policy."""

import argparse
import csv
import hashlib
import json
import math
import tempfile
from collections import defaultdict
from pathlib import Path
from statistics import mean

from runtime.throttle_policy import RISK_LEVELS, ThrottlePolicy

from .rl_contact_replay import load_contact_run


MIN_CONTACT_RATE_GAP = .15
MIN_THROTTLE_DROP = .01


def _reviewed_times(path):
    if path is None:
        return {}
    by_run = defaultdict(dict)
    fields = {'run_id', 'contact_index', 'contact_time_s'}
    with Path(path).open(encoding='utf-8-sig', newline='') as handle:
        reader = csv.DictReader(handle)
        if not fields.issubset(reader.fieldnames or ()):
            raise ValueError('Contact-times CSV requires run_id, contact_index, contact_time_s')
        for row in reader:
            try:
                run_id = row['run_id'].strip()
                index, timestamp = int(row['contact_index']), float(row['contact_time_s'])
                if not run_id or index < 1 or index in by_run[run_id] or not math.isfinite(timestamp) or timestamp < 0:
                    raise ValueError
            except (AttributeError, TypeError, ValueError) as error:
                raise ValueError('Invalid review at contact-times CSV row {}'.format(reader.line_num)) from error
            by_run[run_id][index] = timestamp
    result = {}
    for run_id, entries in by_run.items():
        indices = sorted(entries)
        if indices != list(range(1, len(entries) + 1)):
            raise ValueError('Contact indices must be consecutive starting from 1 for run {}'.format(run_id))
        result[run_id] = [entries[index] for index in indices]
    return result


def _reduce_exposures(runs):
    exposures = defaultdict(list)
    for run in runs:
        for lap in run['laps']:
            for cell, (contact, throttle) in lap['cells'].items():
                exposures[cell].append((run['run_id'], contact, throttle))

    totals = {}
    for cell, samples in exposures.items():
        contacts = sum(contact for _, contact, _ in samples)
        totals[cell] = {
            'laps': len(samples),
            'runs': len({run for run, _, _ in samples}),
            'associated_contact_laps': contacts,
            'associated_contact_runs': len({run for run, contact, _ in samples if contact}),
            'smoothed_contact_rate': (contacts + .5) / (len(samples) + 1),
            'mean_applied_throttle': mean(throttle for _, _, throttle in samples),
        }
    return totals


def _find_changes(document, reference_stats, alternative_stats, settings):
    by_state = defaultdict(dict)
    for (state, action), evidence in alternative_stats.items():
        if evidence['runs'] >= settings['min_runs'] and evidence['laps'] >= settings['min_laps']:
            by_state[state][action] = evidence

    proposals = []
    throttle_range = document['max_throttle'] - document['min_throttle']
    for state, actions in by_state.items():
        current = document['table'][state]
        baseline = reference_stats.get((state, current))
        if (baseline is None or baseline['associated_contact_runs'] < 2
                or baseline['runs'] < settings['min_runs'] or baseline['laps'] < settings['min_laps']):
            continue
        candidates = []
        for action, evidence in actions.items():
            if action <= current:
                continue
            delta_rate = baseline['smoothed_contact_rate'] - evidence['smoothed_contact_rate']
            throttle_drop = baseline['mean_applied_throttle'] - evidence['mean_applied_throttle']
            # Throttle drop is a bounded proxy for slowing, never a measured speed or lap time.
            gain = settings['contact_penalty'] * delta_rate - min(1., throttle_drop / throttle_range)
            if delta_rate >= MIN_CONTACT_RATE_GAP and throttle_drop >= MIN_THROTTLE_DROP and gain > 0:
                candidates.append({'state': state, 'old_action': current, 'new_action': action,
                                   'old_risk': RISK_LEVELS[current], 'new_risk': RISK_LEVELS[action],
                                   'score_gain': gain, 'baseline': baseline, 'alternative': evidence})
        if candidates:
            proposals.append(max(candidates, key=lambda row: (row['score_gain'], -row['new_action'])))
    proposals.sort(key=lambda row: (-row['score_gain'], row['state']))
    return proposals[:settings['max_changes']]


def run_training(reference_path, run_paths, output_dir, *, reaction_delay_s, lookback_s=.45,
                 contact_penalty=8., min_laps=4, min_runs=2, max_changes=5, contact_times=None):
    """Use completed observed laps. Export in a fresh directory only after scoring."""
    if (not all(math.isfinite(value) for value in (reaction_delay_s, lookback_s, contact_penalty))
            or reaction_delay_s < 0 or lookback_s <= 0 or contact_penalty < 0):
        raise ValueError('Use nonnegative reaction delay/contact penalty and a positive lookback')
    if min_runs < 2 or min_laps < min_runs or max_changes < 1:
        raise ValueError('Need at least two runs, min laps >= min runs, and max changes >= 1')
    settings = dict(reaction_delay_s=reaction_delay_s, lookback_s=lookback_s,
                    contact_penalty=contact_penalty, min_laps=min_laps, min_runs=min_runs,
                    max_changes=max_changes, min_contact_rate_gap=MIN_CONTACT_RATE_GAP,
                    min_throttle_drop=MIN_THROTTLE_DROP)
    output = Path(output_dir).resolve()
    if output.exists():
        raise FileExistsError('Choose a fresh output directory: {}'.format(output))

    contents = Path(reference_path).read_bytes()
    document = json.loads(contents.decode('utf-8'))
    reference_hash = hashlib.sha256(contents).hexdigest()
    reference = ThrottlePolicy(document, sha256=reference_hash)
    reviews = _reviewed_times(contact_times)
    runs = []
    seen = set()
    for path in map(Path, run_paths):
        try:
            reviewed = None
            if reviews:
                metadata = json.loads((path / 'run.json').read_text(encoding='utf-8-sig'))
                if isinstance(metadata, dict) and isinstance(metadata.get('run_id'), str):
                    reviewed = reviews.get(metadata['run_id'])
            run = load_contact_run(path, reference, reaction_delay_s=reaction_delay_s,
                                   lookback_s=lookback_s, contact_times_s=reviewed)
            if run['run_id'] in seen:
                raise ValueError('Duplicate benchmark run ID')
            if runs and run['context'] != runs[0]['context']:
                raise ValueError('Use runs with the same PilotNet artifact and track/controller settings')
            if run['policy_sha256'] == reference_hash and any(
                document['table'][state] != action for lap in run['laps'] for state, action in lap['cells']
            ):
                raise ValueError('Logged actions disagree with the reference policy table')
        except (OSError, ValueError) as error:
            raise ValueError('{}: {}'.format(path, error)) from error
        runs.append(run)
        seen.add(run['run_id'])
    if reviews.keys() - seen:
        raise ValueError('Contact-times CSV contains run IDs outside the selected benchmarks')
    if not any(run['policy_sha256'] == reference_hash and run['laps'] for run in runs):
        raise ValueError('Include usable laps recorded with the exact reference policy')

    reference_stats = _reduce_exposures(run for run in runs if run['policy_sha256'] == reference_hash)
    alternative_stats = _reduce_exposures(run for run in runs if run['policy_sha256'] != reference_hash)
    changes = _find_changes(document, reference_stats, alternative_stats, settings)
    provenance = {
        'reference_sha256': reference_hash, 'config': settings, 'context': runs[0]['context'],
        'runs': [{'run_id': run['run_id'], 'policy_sha256': run['policy_sha256'],
                  'usable_laps': len(run['laps']), 'excluded_laps': run['excluded_laps'],
                  'frames_without_fps_flag': run['frames_without_fps_flag'],
                  'video_reviewed_contacts': len(reviews.get(run['run_id'], [])),
                  'contacts_in_usable_laps': sum(lap['contact_count'] for lap in run['laps'])}
                 for run in runs],
        'changes': changes,
    }
    report = dict(
        provenance, status='candidate_exported' if changes else 'insufficient_evidence',
        evidence=[dict(evidence, source=source, state=state, action=action)
                  for source, stats in (('reference', reference_stats), ('alternative', alternative_stats))
                  for (state, action), evidence in sorted(stats.items())],
        note='Contact association is observational. Compare against held-out laps before relying on the candidate.',
    )
    candidate = None
    if changes:
        for change in changes:
            document['table'][change['state']] = change['new_action']
        document['metadata'] = {'controller_options': document['metadata']['controller_options'],
                                'contact_training': provenance, 'limitation': report['note']}
        ThrottlePolicy(document)
        candidate = json.dumps(document, indent=2, allow_nan=False) + '\n'

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.rl-contact-', dir=str(output.parent)) as staging:
        staging = Path(staging)
        (staging / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        if candidate is not None:
            (staging / 'throttle_policy.json').write_text(candidate, encoding='utf-8')
        staging.rename(output)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', dest='reference_path', required=True, help='Reference throttle_policy.json')
    parser.add_argument('--run', dest='run_paths', action='append', required=True,
                        help='Finished benchmark directory, repeat per run')
    parser.add_argument('--output-dir', required=True, help='Fresh candidate/report directory')
    parser.add_argument('--reaction-delay-s', required=True, type=float,
                        help='Estimate from video in seconds, subtracted from contact button timestamps')
    parser.add_argument('--contact-times', help='Optional video review CSV: run_id,contact_index,contact_time_s')
    parser.add_argument('--lookback-s', type=float, default=.45, help='Credit-assignment window before contact')
    parser.add_argument('--contact-penalty', type=float, default=8., help='Weight for associated contact risk')
    parser.add_argument('--min-laps', type=int, default=4, help='Minimum completed laps per action and state')
    parser.add_argument('--min-runs', type=int, default=2, help='Minimum distinct runs per action and state')
    parser.add_argument('--max-changes', type=int, default=5, help='Maximum number of states changed in a candidate')
    args = parser.parse_args(argv)
    try:
        report = run_training(**vars(args))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps({'status': report['status'], 'changed_states': len(report['changes']),
                      'report': str(Path(args.output_dir).resolve() / 'report.json')}))


if __name__ == '__main__':
    main()
