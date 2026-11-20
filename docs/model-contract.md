# Model and measurement contract

Exports live under `models/<model_id>/manifest.json` and `model.onnx`. Models and datasets are local artifacts, not Git source files. Configuration examples live under `configs/`.

```json
{
  "schema_version": 1,
  "model_id": "mobilenet_v3_small",
  "display_name": "MobileNetV3-Small steering",
  "approach": "steering",
  "onnx_path": "model.onnx",
  "input_name": "input",
  "output_name": "steering",
  "preprocessing": {
    "width": 256,
    "height": 96,
    "crop_top_fraction": 0.32,
    "mean": [0.485, 0.456, 0.406],
    "std": [0.229, 0.224, 0.225]
  },
  "steering": {"scale": 1.0, "sign": 1.0},
  "training": {"split_file": "split.json", "pretrained": true}
}
```

PilotNet uses 200x66 RGB and mean/std [0.5,0.5,0.5]. MobileNet steering and segmentation use 256x96 RGB with ImageNet normalization. The common crop removes the top 32% and preserves full width. ONNX input is static float32 NCHW, batch one. Steering output is normalized [-1,1]. Segmentation uses `approach: segmentation`, output `mask_logits`, shape [1,1,96,256], with binary boundary labels and a manifest `segmentation` configuration. Segmentation steering comes from the runtime geometry adapter; its lane-confidence value is a heuristic, not calibrated safety probability.

Export parity uses `rtol=2e-4`, `atol=2e-5` on normalized steering or segmentation probabilities, with `export_validation.validation_domain` naming the comparison. Segmentation probabilities use the runtime sigmoid with logits clipped to [-80,80]; binary masks must also agree exactly at the manifest threshold. Both raw outputs must have the contract shape and finite values before postprocessing. `max_absolute_error` retains the raw output/logit difference; segmentation additionally records `max_probability_error`, `threshold_mismatch_count`, threshold and per-probe results. Passing probability parity does not imply raw-logit parity. These checks use three synthetic probes and do not measure dataset accuracy or certify other execution providers. See [export validation evidence](export-validation.md).

`runtime.registry.ModelRegistry(root)` scans manifests with `list_models()` and loads `load(model_id)`. A loaded predictor exposes `manifest`, `identity`, `providers`, `predict(frame_bgr)` and compatibility `predict_frame(frame_bgr)`. Predictions are dictionaries with `steering`, `preprocess_ms`, `inference_ms`, `postprocess_ms`, `total_ms`, and optional `lane_confidence` / `mask`. Identity includes the ONNX SHA256, canonical manifest SHA256 and actual provider metadata.

`runtime.benchmark.BenchmarkRun(root, model, settings, event_observation=False)` begins a durable run. `record_frame(row)` records every processed AUTO frame. `event(kind, **details)` records operator/system markers. `finish(reason='completed')` is idempotent and returns the saved summary. Persist `run.json`, `frames.csv`, `events.csv`, and `summary.json` below a unique run directory. Compare only finished runs; retain interrupted run reasons.

Frame rows contain `frame_id`, relative monotonic time, `steering`, `throttle`, preprocessing/inference/postprocessing timings, `callback_to_command_ms`, and `safety_stop`. Timings use a monotonic clock. Operator events include `lap`, `line_contact`, and `intervention`; lifecycle events include mode changes, failures and model changes. Missing observation is not a zero violation count. No online expert MAE or lane IoU is reported without corresponding labels. Throttle is a normalized motor command, never called measured vehicle speed.

All approaches share the common adaptive drive controller. Live runs snapshot throttle limits, steering calibration, camera dimensions, track label and observation availability for comparison. A model switch first stops the vehicle and finalizes the current run. A generation token plus the state lock prevents older predictions from applying motor commands after STOP.

Training uses explicit session split JSON with `train`, `validation`, and `test` arrays of session names. Training and validation select checkpoints without reading test labels. Offline evaluation records the split and artifact hashes. Binary segmentation masks require reviewed status by default. The explicitly requested weak-supervision experiment opts into proposed masks with `--allow-proposed-masks` (or its config equivalent); statuses remain proposed, provenance includes mask PNG hashes and the weak-label limitation, and IoU still uses only reviewed masks.
