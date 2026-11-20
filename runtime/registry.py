"""Discover exported models without importing any inference engine."""

import json
import math
from pathlib import Path


def _number(value, name, minimum=None, maximum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('{} must be finite numeric data'.format(name))
    if minimum is not None and value < minimum or maximum is not None and value > maximum:
        raise ValueError('{} is outside its allowed range'.format(name))
    return value


def validate_manifest(manifest, directory):
    """Validate the portable v1 contract, including artifact containment."""
    if (not isinstance(manifest, dict) or type(manifest.get('schema_version')) is not int or
            manifest.get('schema_version') != 1):
        raise ValueError('Unsupported model manifest schema_version; expected 1')
    for key in ('model_id', 'display_name', 'onnx_path', 'input_name', 'output_name'):
        if not isinstance(manifest.get(key), str) or not manifest[key].strip():
            raise ValueError('Manifest requires a nonempty {}'.format(key))
    if manifest.get('approach') not in ('steering', 'segmentation'):
        raise ValueError('approach must be steering or segmentation')
    if Path(manifest['model_id']).name != manifest['model_id'] or any(
            part in manifest['model_id'] for part in ('/', '\\', '..')):
        raise ValueError('model_id must be a single safe directory name')
    directory = Path(directory).resolve()
    artifact = (directory / manifest['onnx_path']).resolve()
    try:
        artifact.relative_to(directory)
    except ValueError:
        raise ValueError('onnx_path must remain inside the model directory')
    if not artifact.is_file():
        raise ValueError('ONNX artifact is missing: {}'.format(artifact))
    preprocessing = manifest.get('preprocessing', {})
    if not isinstance(preprocessing, dict):
        raise ValueError('preprocessing must be a dictionary')
    for key in ('width', 'height'):
        value = preprocessing.get(key)
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError('preprocessing.{} must be a positive integer'.format(key))
    _number(preprocessing.get('crop_top_fraction', 0), 'crop_top_fraction', 0, 0.999999)
    for key in ('mean', 'std'):
        values = preprocessing.get(key)
        if not isinstance(values, list) or len(values) != 3:
            raise ValueError('preprocessing.{} must have three RGB values'.format(key))
        for value in values:
            _number(value, key)
            if key == 'std' and value <= 0:
                raise ValueError('preprocessing.std must be positive')
    steering = manifest.get('steering', {})
    if not isinstance(steering, dict):
        raise ValueError('steering must be a dictionary')
    _number(steering.get('scale', 1.0), 'steering.scale', 0)
    if steering.get('sign', 1.0) not in (-1, 1):
        raise ValueError('steering.sign must be -1 or 1')
    if manifest['approach'] == 'segmentation':
        from .geometry import validate_geometry_config
        validate_geometry_config(manifest.get('segmentation', {}))
    return artifact


class ModelRegistry(object):
    def __init__(self, root):
        self.root = Path(root)

    def _entries(self):
        if (self.root / 'manifest.json').is_file():
            paths = [self.root / 'manifest.json']
        elif self.root.is_dir():
            paths = sorted(self.root.glob('*/manifest.json'))
        else:
            paths = []
        entries = {}
        for path in paths:
            with path.open('r', encoding='utf-8') as handle:
                manifest = json.load(handle)
            artifact = validate_manifest(manifest, path.parent)
            model_id = manifest['model_id']
            if model_id in entries:
                raise ValueError('Duplicate model_id: {}'.format(model_id))
            entries[model_id] = (manifest, artifact)
        return entries

    def list_models(self):
        return [entry[0] for _, entry in sorted(self._entries().items())]

    def load(self, model_id):
        entries = self._entries()
        if model_id not in entries:
            raise KeyError('Unknown model_id: {}'.format(model_id))
        from .predictor import ONNXPredictor
        manifest, artifact = entries[model_id]
        return ONNXPredictor(manifest, artifact)
