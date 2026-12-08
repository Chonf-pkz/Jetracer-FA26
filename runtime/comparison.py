"""Read and compare local run files without hardware or training dependencies."""

import csv
import html
import json
from pathlib import Path


def _read_json(path):
    try:
        with path.open('r', encoding='utf-8') as handle:
            result = json.load(handle)
        return result if isinstance(result, dict) else None
    except (OSError, ValueError):
        return None


def list_runs(root):
    """List valid metadata including unfinished runs; ignore broken JSON files."""
    root = Path(root)
    if (root / 'run.json').exists():
        directories = [root]
    elif root.is_dir():
        directories = sorted(path.parent for path in root.glob('*/run.json'))
    else:
        directories = []
    result = []
    for directory in directories:
        metadata = _read_json(directory / 'run.json')
        if metadata is None:
            continue
        summary = _read_json(directory / 'summary.json')
        row = dict(summary or {})
        row.update({'run_id': metadata.get('run_id', directory.name),
                    'run_dir': str(directory.resolve()), 'path': str(directory.resolve()),
                    'state': metadata.get('state', 'unknown'),
                    'metadata': metadata, 'summary': summary})
        if row['state'] == 'finished' and summary is None:
            row['state'] = 'incomplete'
        result.append(row)
    return result


def _flatten(value, prefix):
    result = {}
    if isinstance(value, dict):
        for key, child in value.items():
            result.update(_flatten(child, prefix + '.' + str(key)))
    else:
        result[prefix] = json.dumps(value, sort_keys=True)
    return result


def _lookahead_info(settings):
    value = settings.get('speed_lookahead')
    return value if isinstance(value, dict) else {}


def _on_car_profile(settings):
    learning = settings.get('on_car_learning')
    profile = learning.get('profile') if isinstance(learning, dict) else None
    return profile if isinstance(profile, str) and profile else None


def compare_runs(paths):
    """Return 1--3 finished runs in selection order, with comparability warnings.

    No composite score or ranking is produced: differing settings and provider
    conditions remain visible to the operator.
    """
    paths = list(paths)
    if not 1 <= len(paths) <= 3:
        raise ValueError('Select 1 to 3 finished runs')
    rows, configurations, identities, lookahead_calibrations = [], [], {}, []
    for path in paths:
        directory = Path(path)
        if directory.is_file():
            directory = directory.parent
        candidates = list_runs(directory)
        if len(candidates) != 1 or candidates[0]['state'] != 'finished':
            raise ValueError('Run must be finished with valid metadata and summary: {}'.format(path))
        source = candidates[0]
        row = dict(source['summary'])
        row.update({'run_dir': source['run_dir'], 'metadata': source['metadata']})
        row.setdefault('measured_speed', None)
        row['comparison_warnings'] = []
        settings = source['metadata'].get('settings', {})
        if isinstance(settings, dict):
            # Modes are treatments. Compare calibration hashes among the runs that use them.
            lookahead = _lookahead_info(settings)
            if lookahead.get('mode') in ('shadow', 'active'):
                lookahead_calibrations.append(lookahead)
            settings = {key: value for key, value in settings.items()
                        if key not in ('throttle_policy', 'speed_lookahead', 'on_car_learning')}
        configuration = _flatten(settings, 'settings')
        configuration.update(_flatten(source['metadata'].get('model', {}).get('providers'), 'model.providers'))
        configuration.update(_flatten(source['metadata'].get('event_observation'), 'event_observation'))
        configurations.append(configuration)
        model = source['metadata'].get('model', {})
        model_id = model.get('model_id')
        if model_id:
            contract = {}
            for key in ('manifest_sha256', 'onnx_sha256'):
                contract.update(_flatten(model.get(key), 'model.' + key))
            manifest = source['metadata'].get('manifest') or {}
            if isinstance(manifest, dict):
                for key in ('approach', 'input_name', 'output_name', 'preprocessing',
                            'steering', 'segmentation'):
                    contract.update(_flatten(manifest.get(key), 'manifest.' + key))
            identities.setdefault(model_id, []).append(contract)
        rows.append(row)
    keys = set(key for config in configurations for key in config)
    mismatches = sorted(key for key in keys if len(set(config.get(key, '<missing>')
                                                      for config in configurations)) > 1)
    for key in ('geometry_sha256', 'planner_sha256'):
        if any(calibration.get(key) != lookahead_calibrations[0].get(key)
               for calibration in lookahead_calibrations[1:]):
            mismatches.append('settings.speed_lookahead.' + key)
    # Input dimensions and contracts normally differ between model families.
    # Compare their identities only when the same model_id appears repeatedly.
    identity_mismatches = set()
    for contracts in identities.values():
        if len(contracts) < 2:
            continue
        identity_keys = set(key for contract in contracts for key in contract)
        identity_mismatches.update(key for key in identity_keys
                                   if len(set(contract.get(key, '<missing>')
                                              for contract in contracts)) > 1)
    mismatches = sorted(set(mismatches) | identity_mismatches)
    for row in rows:
        row['comparison_warnings'] = list(mismatches)
        row['comparable_configuration'] = not bool(mismatches)
    return rows


def _value(value, digits=2):
    if value is None:
        return 'unknown / not measured'
    if isinstance(value, float):
        return ('{:.' + str(digits) + 'f}').format(value)
    if isinstance(value, (dict, list)):
        return json.dumps(value, sort_keys=True)
    return str(value)


def _policy_info(settings):
    candidate = settings.get('throttle_policy')
    return candidate if isinstance(candidate, dict) else {}


def _camera_alignment_info(settings):
    measurement = settings.get('camera_alignment')
    return measurement if isinstance(measurement, dict) else {}


def _model_label(model, settings):
    name = str(model.get('model_id', '?'))
    policy = _policy_info(settings)
    mode = policy.get('mode')
    if mode in ('shadow', 'active'):
        digest = policy.get('sha256')
        suffix = ' ' + digest[:12] if isinstance(digest, str) and digest else ''
        name += ' [RL {}{}]'.format(mode, suffix)
    lookahead = _lookahead_info(settings).get('mode')
    if lookahead in ('shadow', 'active'):
        name += ' [Lookahead {}]'.format(lookahead)
    profile = _on_car_profile(settings)
    if profile is not None:
        name += ' [On-car {}]'.format(profile)
    return name


def _clean_lap_percentage(row):
    laps, clean = row.get('lap_count'), row.get('clean_laps')
    return 100.0 * clean / laps if laps and clean is not None else None


def _fastest_clean_lap(row):
    times = row.get('clean_lap_times_s')
    if times is None and row.get('lap_count') and row['lap_count'] == row.get('clean_laps'):
        times = row.get('lap_times_s')
    return min(times) if times else None


def _sample_frames(directory, limit=1500):
    """Bound plot memory with periodic decimation while preserving time order."""
    samples, stride, count = [], 1, 0
    try:
        with (Path(directory) / 'frames.csv').open('r', newline='', encoding='utf-8') as handle:
            for row in csv.DictReader(handle):
                count += 1
                if count % stride:
                    continue
                try:
                    samples.append((float(row['time_s']), float(row['steering']), float(row['throttle'])))
                except (KeyError, TypeError, ValueError):
                    continue
                if len(samples) > limit:
                    samples = samples[::2]
                    stride *= 2
    except OSError:
        pass
    return samples


def plot_comparison(paths):
    """Return a Matplotlib figure; import plotting only when explicitly needed."""
    import matplotlib.pyplot as plt
    rows = compare_runs(paths)
    labels = [_model_label(row.get('model', {}), row.get('settings', {})) + '\n' +
              str(row.get('run_id', '?'))[-8:] for row in rows]
    figure, axes = plt.subplots(2, 3, figsize=(15, 8), squeeze=False)
    palette = plt.rcParams['axes.prop_cycle'].by_key()['color']
    metrics = [
        ('Effective FPS (inter-frame)', lambda row: row.get('effective_fps'), axes[0, 0]),
        ('Callback-to-command p95 (ms)',
         lambda row: row.get('timings_ms', {}).get('callback_to_command_ms', {}).get('p95'), axes[0, 1]),
        ('Safety-stop proportion', lambda row: row.get('safety_stop_proportion'), axes[0, 2]),
        ('Mean absolute steering change', lambda row: row.get('steering_jitter'), axes[1, 0]),
    ]
    for title, getter, axis in metrics:
        for index, row in enumerate(rows):
            value = getter(row)
            if value is None:
                axis.text(index, 0, 'unknown', ha='center', va='bottom')
            else:
                axis.bar(index, value, color=palette[index % len(palette)])
                if value == 0:
                    axis.plot(index, 0, 'o', color=palette[index % len(palette)], markersize=3)
        axis.set_xticks(list(range(len(labels))))
        axis.set_xticklabels(labels, fontsize=8)
        axis.set_title(title)
        axis.set_xlim(-0.6, len(labels) - 0.4)
        axis.grid(axis='y', alpha=0.2)
    for index, row in enumerate(rows):
        samples = _sample_frames(row['run_dir'])
        if samples:
            axes[1, 1].plot([sample[0] for sample in samples], [sample[1] for sample in samples],
                            label=labels[index].replace('\n', ' ') + ' steering', color=palette[index % len(palette)])
            axes[1, 1].plot([sample[0] for sample in samples], [sample[2] for sample in samples],
                            label=labels[index].replace('\n', ' ') + ' throttle', color=palette[index % len(palette)],
                            linestyle='--')
        lap_times = row.get('lap_times_s')
        if lap_times:
            axes[1, 2].plot(range(1, len(lap_times) + 1), lap_times, 'o-',
                            label=labels[index].replace('\n', ' '), color=palette[index % len(palette)])
        elif lap_times is None:
            axes[1, 2].text(0.02, 0.9 - index * 0.15, labels[index].replace('\n', ' ') + ': unknown',
                            transform=axes[1, 2].transAxes, fontsize=8)
    axes[1, 1].set(title='Steering and throttle commands', xlabel='Relative monotonic seconds', ylabel='Normalized command')
    axes[1, 2].set(title='Operator-marked complete lap times', xlabel='Lap after baseline marker', ylabel='Seconds')
    for axis in (axes[1, 1], axes[1, 2]):
        if axis.lines:
            axis.legend(fontsize=7)
        axis.grid(alpha=0.2)
    warnings = rows[0]['comparison_warnings']
    title = 'Software timing and operator observations; throttle is not measured speed'
    if warnings:
        title += '\nConfiguration differs: ' + ', '.join(warnings)
    figure.suptitle(title, fontsize=10)
    figure.tight_layout(rect=[0, 0, 1, 0.92])
    return figure


def _comparison_html(rows):
    metrics = [('Model', lambda row: _model_label(row.get('model', {}), row.get('settings', {}))),
               ('RL throttle mode', lambda row: _policy_info(row.get('settings', {})).get('mode', 'off')),
               ('RL policy SHA256', lambda row: _policy_info(row.get('settings', {})).get('sha256')),
               ('Auto min throttle', lambda row: row.get('settings', {}).get('min_throttle')),
               ('Auto max throttle', lambda row: row.get('settings', {}).get('max_throttle')),
               ('Supervision', lambda row: row.get('metadata', {}).get('manifest', {}).get('training', {}).get('supervision')),
               ('Finish reason', lambda row: row.get('finish_reason')),
               ('Track', lambda row: row.get('settings', {}).get('track_label')),
               ('Frames', lambda row: row.get('frame_count')),
               ('Duration (s)', lambda row: row.get('duration_s')),
               ('Effective FPS', lambda row: row.get('effective_fps')),
               ('Contacts', lambda row: row.get('line_contacts')),
               ('Interventions', lambda row: row.get('interventions')),
               ('Complete laps', lambda row: row.get('lap_count')),
               ('Clean laps', lambda row: row.get('clean_laps')),
               ('Clean laps (%)', _clean_lap_percentage),
               ('Fastest clean lap (s)', _fastest_clean_lap),
               ('Providers', lambda row: row.get('model', {}).get('providers')),
               ('ONNX SHA256', lambda row: row.get('model', {}).get('onnx_sha256')),
               ('Manifest SHA256', lambda row: row.get('model', {}).get('manifest_sha256')),
               ('Preprocessing', lambda row: row.get('metadata', {}).get('manifest', {}).get('preprocessing')),
               ('Steering calibration', lambda row: row.get('metadata', {}).get('manifest', {}).get('steering')),
               ('Segmentation geometry', lambda row: row.get('metadata', {}).get('manifest', {}).get('segmentation'))]
    if any(_camera_alignment_info(row.get('settings', {})) for row in rows):
        metrics.extend([
            ('Camera pitch (deg)', lambda row: _camera_alignment_info(row.get('settings', {})).get('pitch_deg')),
            ('Camera roll (deg)', lambda row: _camera_alignment_info(row.get('settings', {})).get('roll_deg')),
        ])
    if any('sector_timing_status' in row for row in rows):
        metrics.extend([
            ('Sector timing status', lambda row: row.get('sector_timing_status')),
            ('Sector splits by completed lap (s)', lambda row: row.get('lap_sector_times_s')),
            ('Sector markers outside completed laps', lambda row: row.get('unfinished_sector_markers')),
        ])
    if any(_lookahead_info(row.get('settings', {})).get('mode') in ('shadow', 'active') for row in rows):
        metrics.extend([
            ('Speed lookahead mode', lambda row: _lookahead_info(row.get('settings', {})).get('mode', 'off')),
            ('Lookahead geometry SHA256', lambda row: _lookahead_info(row.get('settings', {})).get('geometry_sha256')),
            ('Speed planner SHA256', lambda row: _lookahead_info(row.get('settings', {})).get('planner_sha256')),
        ])
    if any(_on_car_profile(row.get('settings', {})) is not None for row in rows):
        metrics.append(('On-car learning profile', lambda row: _on_car_profile(row.get('settings', {})) or 'off'))
    body = '<table><tr><th>Metric</th>' + ''.join('<th>' + html.escape(row['run_id']) + '</th>' for row in rows) + '</tr>'
    for name, getter in metrics:
        body += '<tr><th>' + name + '</th>' + ''.join('<td>' + html.escape(_value(getter(row))) + '</td>' for row in rows) + '</tr>'
    body += '</table>'
    if rows[0]['comparison_warnings']:
        body += '<p><strong>Configuration differs:</strong> ' + html.escape(', '.join(rows[0]['comparison_warnings'])) + '. These runs are not directly comparable.</p>'
    body += '<p>Unknown means unavailable, not zero. Operator event observation is required for contact and clean-lap counts. Timings cover software only. Throttle is a normalized motor command, not measured speed.</p>'
    if any(row.get('metadata', {}).get('manifest', {}).get('training', {}).get('supervision') ==
           'weak_proposed_masks' for row in rows):
        body += '<p><strong>Weak supervision:</strong> segmentation was trained with generated, unreviewed masks. This does not establish reviewed lane-boundary accuracy.</p>'
    return body


def display_comparison(root):
    """Display rerunnable notebook controls without touching camera or car APIs."""
    import ipywidgets as widgets
    from IPython.display import HTML, display
    runs = list_runs(root)
    completed = [run for run in runs if run['state'] == 'finished']
    options = [(run['run_id'] + ' | ' + _model_label(run['metadata'].get('model', {}),
                                                   run['metadata'].get('settings', {})),
                run['run_dir']) for run in completed]
    selector = widgets.SelectMultiple(options=options, description='Runs (1-3)',
                                      layout=widgets.Layout(width='95%', height='140px'))
    button = widgets.Button(description='Compare selected runs')
    output = widgets.Output()
    def render(_=None):
        with output:
            output.clear_output(wait=True)
            if not selector.value:
                print('Select 1 to 3 finished runs. No finished runs exist yet.' if not completed else 'Select 1 to 3 finished runs.')
                return
            try:
                rows = compare_runs(selector.value)
                display(HTML(_comparison_html(rows)))
                figure = plot_comparison(selector.value)
                display(figure)
                import matplotlib.pyplot as plt
                plt.close(figure)
            except (ValueError, ImportError, OSError) as error:
                print(str(error))
    button.on_click(render)
    panel = widgets.VBox([widgets.HTML('<b>Local benchmark comparison</b><br>Select up to three completed AUTO runs.'),
                          selector, button, output])
    display(panel)
    render()
    return panel
