import hashlib
import json
import sys
import types

import numpy as np
import pytest


def export(tmp_path, approach='steering', **changes):
    folder = tmp_path / 'example'
    folder.mkdir()
    manifest = {
        'schema_version': 1, 'model_id': 'example', 'display_name': 'Example',
        'approach': approach, 'onnx_path': 'model.onnx',
        'input_name': 'input', 'output_name': 'mask_logits' if approach == 'segmentation' else 'steering',
        'preprocessing': {'width': 8, 'height': 6, 'crop_top_fraction': 0.5,
                          'mean': [0.0, 0.0, 0.0], 'std': [1.0, 1.0, 1.0]},
        'steering': {'scale': 1.0, 'sign': 1.0},
    }
    manifest.update(changes)
    (folder / 'model.onnx').write_bytes(b'onnx-test-artifact')
    (folder / 'manifest.json').write_text(json.dumps(manifest))
    return folder, manifest


def fake_ort(monkeypatch, output, shape=None, output_type='tensor(float)'):
    captured = {}
    class Session:
        def __init__(self, path, providers):
            captured['path'] = path
        def get_inputs(self):
            return [types.SimpleNamespace(name='input', shape=shape or [1, 3, 6, 8], type='tensor(float)')]
        def get_outputs(self):
            name = 'mask_logits' if np.asarray(output).ndim == 4 else 'steering'
            return [types.SimpleNamespace(name=name, shape=list(np.asarray(output).shape), type=output_type)]
        def get_providers(self):
            return ['CPUExecutionProvider']
        def run(self, names, feeds):
            captured['input'] = feeds['input']
            return [output]
    monkeypatch.setitem(sys.modules, 'onnxruntime', types.SimpleNamespace(
        InferenceSession=Session, get_available_providers=lambda: ['CPUExecutionProvider']))
    return captured


def test_registry_lists_without_loading_inference_runtime(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    export(tmp_path)
    monkeypatch.delitem(sys.modules, 'onnxruntime', raising=False)
    models = ModelRegistry(tmp_path).list_models()
    assert models[0]['model_id'] == 'example'
    assert 'onnxruntime' not in sys.modules


def test_model_specific_crop_rgb_nchw_and_actual_identity(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    export(tmp_path)
    captured = fake_ort(monkeypatch, np.array([[0.25]], dtype=np.float32))
    frame = np.zeros((12, 8, 3), dtype=np.uint8)
    frame[:6] = 255
    frame[6:, :, 2] = 255
    predictor = ModelRegistry(tmp_path).load('example')
    prediction = predictor.predict(frame)
    assert prediction['steering'] == 0.25
    assert captured['input'].shape == (1, 3, 6, 8)
    assert captured['input'].dtype == np.float32
    assert np.all(captured['input'][0, 0] == 1)
    assert np.all(captured['input'][0, 1:] == 0)
    assert len(predictor.identity['onnx_sha256']) == 64
    assert predictor.providers == ['CPUExecutionProvider']
    assert all(prediction[key] >= 0 for key in ['preprocess_ms', 'inference_ms', 'postprocess_ms', 'total_ms'])
    assert predictor.predict_frame(frame)['steering'] == 0.25


def test_invalid_manifest_and_dynamic_contract_fail_clearly(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    folder, manifest = export(tmp_path)
    manifest['preprocessing']['std'][0] = 0
    (folder / 'manifest.json').write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match='std'):
        ModelRegistry(tmp_path).list_models()
    manifest['preprocessing']['std'][0] = 1
    (folder / 'manifest.json').write_text(json.dumps(manifest))
    fake_ort(monkeypatch, np.array([[0.25]], dtype=np.float32), shape=[None, 3, 6, 8])
    with pytest.raises(ValueError, match='static'):
        ModelRegistry(tmp_path).load('example')


def test_registry_rejects_path_escape(tmp_path):
    from runtime.registry import ModelRegistry
    export(tmp_path, onnx_path='../outside.onnx')
    with pytest.raises(ValueError, match='inside'):
        ModelRegistry(tmp_path).list_models()


def test_geometry_center_offset_and_absent_lane():
    from runtime.geometry import NoLaneDetectedError, mask_to_steering
    mask = np.zeros((96, 256), dtype=np.uint8)
    mask[48:, 64:67] = 1
    mask[48:, 188:191] = 1
    centered = mask_to_steering(mask)
    assert abs(centered['steering']) < 0.02
    right = np.zeros_like(mask)
    right[48:, 90:93] = 1
    right[48:, 214:217] = 1
    assert mask_to_steering(right)['steering'] > 0
    assert 0 < centered['lane_confidence'] <= 1
    with pytest.raises(NoLaneDetectedError):
        mask_to_steering(np.zeros_like(mask))
    with pytest.raises(NoLaneDetectedError):
        mask_to_steering(np.ones_like(mask))


def test_segmentation_logits_to_binary_mask(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    export(tmp_path, approach='segmentation', segmentation={'min_rows': 2})
    logits = np.full((1, 1, 6, 8), -20, dtype=np.float32)
    logits[0, 0, 3:, 1] = 20
    logits[0, 0, 3:, 6] = 20
    fake_ort(monkeypatch, logits)
    prediction = ModelRegistry(tmp_path).load('example').predict(np.zeros((12, 8, 3), dtype=np.uint8))
    assert prediction['mask'].shape == (6, 8)
    assert set(np.unique(prediction['mask'])) == {0, 1}
    assert abs(prediction['steering']) < 0.01


def test_invalid_model_output_is_not_silently_clamped(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    export(tmp_path)
    fake_ort(monkeypatch, np.array([[np.nan]], dtype=np.float32))
    with pytest.raises(ValueError, match='finite'):
        ModelRegistry(tmp_path).load('example').predict(np.zeros((12, 8, 3), dtype=np.uint8))


def test_required_approach_and_output_dtype_have_clear_errors(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    folder, manifest = export(tmp_path)
    manifest.pop('approach')
    (folder / 'manifest.json').write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match='approach'):
        ModelRegistry(tmp_path).list_models()
    manifest['approach'] = 'steering'
    (folder / 'manifest.json').write_text(json.dumps(manifest))
    fake_ort(monkeypatch, np.array([[1]], dtype=np.int64), output_type='tensor(int64)')
    with pytest.raises(ValueError, match='float32'):
        ModelRegistry(tmp_path).load('example')


def test_manifest_mean_std_and_steering_calibration(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    export(tmp_path, preprocessing={'height': 6, 'width': 8, 'crop_top_fraction': 0,
                                   'mean': [0.5] * 3, 'std': [0.5] * 3},
           steering={'scale': 2.0, 'sign': -1.0})
    captured = fake_ort(monkeypatch, np.array([[0.25]], dtype=np.float32))
    predictor = ModelRegistry(tmp_path / 'example').load('example')
    result = predictor.predict(np.zeros((6, 8, 3), dtype=np.uint8))
    assert np.all(captured['input'] == -1)
    assert result['steering'] == -0.5


@pytest.mark.parametrize('changes, message', [
    ({'preprocessing': None}, 'preprocessing'),
    ({'steering': []}, 'steering'),
    ({'schema_version': True}, 'schema_version'),
])
def test_malformed_manifest_types_report_value_error(tmp_path, changes, message):
    from runtime.registry import ModelRegistry
    export(tmp_path, **changes)
    with pytest.raises(ValueError, match=message):
        ModelRegistry(tmp_path).list_models()


def test_manifest_identity_is_canonical_and_changes_with_behavior_contract(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    folder, manifest = export(tmp_path)
    fake_ort(monkeypatch, np.array([[0.25]], dtype=np.float32))
    first = ModelRegistry(tmp_path).load('example').identity
    expected = hashlib.sha256(json.dumps(manifest, sort_keys=True, separators=(',', ':'),
                                         ensure_ascii=False, allow_nan=False).encode('utf-8')).hexdigest()
    assert first['manifest_sha256'] == expected
    reordered = dict(reversed(list(manifest.items())))
    (folder / 'manifest.json').write_text(json.dumps(reordered, indent=4))
    assert ModelRegistry(tmp_path).load('example').identity['manifest_sha256'] == expected
    for key, value in [('preprocessing', dict(manifest['preprocessing'], mean=[0.5] * 3)),
                       ('steering', {'scale': 0.5, 'sign': -1.0}),
                       ('segmentation', {'steering_gain': 2.0})]:
        changed = dict(manifest, **{key: value})
        (folder / 'manifest.json').write_text(json.dumps(changed))
        identity = ModelRegistry(tmp_path).load('example').identity
        assert identity['manifest_sha256'] != expected
        assert identity['onnx_sha256'] == first['onnx_sha256']


def test_declared_onnx_hash_must_match_artifact(tmp_path, monkeypatch):
    from runtime.registry import ModelRegistry
    folder, manifest = export(tmp_path, onnx_sha256='0' * 64)
    fake_ort(monkeypatch, np.array([[0.25]], dtype=np.float32))
    with pytest.raises(ValueError, match='onnx_sha256'):
        ModelRegistry(tmp_path).load('example')
    actual = hashlib.sha256((folder / 'model.onnx').read_bytes()).hexdigest()
    manifest['onnx_sha256'] = actual
    (folder / 'manifest.json').write_text(json.dumps(manifest))
    assert ModelRegistry(tmp_path).load('example').identity['onnx_sha256'] == actual
