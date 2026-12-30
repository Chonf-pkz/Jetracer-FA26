"""Portable ONNX inference with manifest-defined RGB preprocessing."""

import copy
import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np

from .geometry import mask_to_steering, validate_geometry_config


def _sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def create_onnx_session(ort, artifact, providers, graph_optimization='default'):
    kwargs = {'providers': providers}
    if graph_optimization == 'extended':
        options = ort.SessionOptions()
        options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_EXTENDED
        kwargs['sess_options'] = options
    elif graph_optimization != 'default':
        raise ValueError('Unsupported ONNX graph optimization: ' + str(graph_optimization))
    return ort.InferenceSession(str(artifact), **kwargs)


class ONNXPredictor(object):
    def __init__(self, manifest, artifact):
        # Deliberately lazy: collection and comparison work without ONNX Runtime.
        import onnxruntime as ort
        self.manifest = copy.deepcopy(manifest)
        actual_onnx_sha256 = _sha256(artifact)
        if ('onnx_sha256' in manifest and
                (not isinstance(manifest['onnx_sha256'], str) or
                 manifest['onnx_sha256'].lower() != actual_onnx_sha256)):
            raise ValueError('Manifest onnx_sha256 does not match the ONNX artifact')
        canonical_manifest = json.dumps(self.manifest, sort_keys=True, separators=(',', ':'),
                                       ensure_ascii=False, allow_nan=False).encode('utf-8')
        manifest_sha256 = hashlib.sha256(canonical_manifest).hexdigest()
        self._preprocessing = manifest['preprocessing']
        available = ort.get_available_providers()
        requested = [name for name in ('TensorrtExecutionProvider', 'CUDAExecutionProvider',
                                      'CPUExecutionProvider') if name in available]
        if not requested:
            raise RuntimeError('ONNX Runtime has no supported execution provider')
        self._session = create_onnx_session(ort, artifact, requested, manifest.get('onnx_graph_optimization', 'default'))
        self.providers = list(self._session.get_providers())
        inputs = self._session.get_inputs()
        outputs = self._session.get_outputs()
        expected = [1, 3, self._preprocessing['height'], self._preprocessing['width']]
        if len(inputs) != 1 or inputs[0].name != manifest['input_name']:
            raise ValueError('ONNX input name/count disagrees with manifest')
        if inputs[0].shape != expected or inputs[0].type != 'tensor(float)':
            raise ValueError('ONNX input must be static float32 NCHW {}'.format(expected))
        matching = [output for output in outputs if output.name == manifest['output_name']]
        if len(matching) != 1:
            raise ValueError('ONNX output name disagrees with manifest')
        if matching[0].type != 'tensor(float)':
            raise ValueError('ONNX output must be float32')
        shape = matching[0].shape
        expected_output = [1, 1, expected[2], expected[3]]
        if manifest['approach'] == 'segmentation':
            if shape != expected_output:
                raise ValueError('Segmentation output must be static {}'.format(expected_output))
        elif shape not in ([1], [1, 1]):
            raise ValueError('Steering output must be static [1] or [1, 1]')
        self.identity = {'model_id': manifest['model_id'],
                         'display_name': manifest['display_name'],
                         'approach': manifest['approach'],
                         'onnx_sha256': actual_onnx_sha256,
                         'manifest_sha256': manifest_sha256,
                         'providers': list(self.providers),
                         'onnxruntime_version': getattr(ort, '__version__', 'unknown')}

    def _preprocess(self, frame_bgr):
        frame = np.asarray(frame_bgr)
        if frame.ndim != 3 or frame.shape[2] != 3 or frame.size == 0:
            raise ValueError('frame_bgr must be a nonempty HxWx3 image')
        if frame.dtype != np.uint8:
            raise ValueError('frame_bgr must use uint8 BGR pixels')
        preprocessing = self._preprocessing
        top = int(frame.shape[0] * preprocessing.get('crop_top_fraction', 0))
        rgb = cv2.cvtColor(frame[top:], cv2.COLOR_BGR2RGB)
        rgb = cv2.resize(rgb, (preprocessing['width'], preprocessing['height']),
                         interpolation=cv2.INTER_LINEAR).astype(np.float32) / 255.0
        mean = np.asarray(preprocessing['mean'], dtype=np.float32)
        std = np.asarray(preprocessing['std'], dtype=np.float32)
        return np.ascontiguousarray(((rgb - mean) / std).transpose(2, 0, 1)[None])

    def predict(self, frame_bgr):
        started = time.perf_counter()
        tensor = self._preprocess(frame_bgr)
        preprocessed = time.perf_counter()
        raw = np.asarray(self._session.run([self.manifest['output_name']],
                                         {self.manifest['input_name']: tensor})[0])
        inferred = time.perf_counter()
        if not np.isfinite(raw).all():
            raise ValueError('Model prediction must contain finite values')
        result = {}
        if self.manifest['approach'] == 'segmentation':
            expected = (1, 1, self._preprocessing['height'], self._preprocessing['width'])
            if raw.shape != expected:
                raise ValueError('Segmentation prediction shape disagrees with manifest')
            config = validate_geometry_config(self.manifest.get('segmentation', {}))
            probabilities = 1.0 / (1.0 + np.exp(-np.clip(raw[0, 0], -80, 80)))
            mask = (probabilities >= config['threshold']).astype(np.uint8)
            result.update(mask_to_steering(mask, config))
            result['mask'] = mask
            steering = result['steering']
        else:
            if raw.shape not in ((1,), (1, 1)):
                raise ValueError('Steering prediction must contain one scalar')
            steering = float(raw.reshape(-1)[0])
        calibration = self.manifest.get('steering', {})
        result['steering'] = float(np.clip(steering * calibration.get('scale', 1.0) *
                                           calibration.get('sign', 1.0), -1, 1))
        finished = time.perf_counter()
        result.update({'preprocess_ms': (preprocessed - started) * 1000,
                       'inference_ms': (inferred - preprocessed) * 1000,
                       'postprocess_ms': (finished - inferred) * 1000,
                       'total_ms': (finished - started) * 1000})
        return result

    def predict_frame(self, frame_bgr):
        return self.predict(frame_bgr)
