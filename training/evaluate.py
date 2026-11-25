"""Offline human-label steering evaluation and reviewed-mask segmentation IoU."""
import argparse
import csv
import json
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from .data import (load_annotations, load_samples, preprocess_frame, read_mask,
                   mask_provenance, read_split, sha256_file)


def steering_metrics(truth, predictions):
    truth = np.asarray(truth, dtype=np.float64)
    predictions = np.asarray(predictions, dtype=np.float64)
    if truth.ndim != 1 or predictions.ndim != 1 or truth.shape != predictions.shape:
        raise ValueError("Steering truth and predictions must be equal-length one-dimensional arrays")
    if not np.isfinite(truth).all() or not np.isfinite(predictions).all():
        raise ValueError("Steering truth and predictions must be finite")
    if not len(truth):
        return dict(count=0, mae=None, rmse=None, median_absolute_error=None, p95_absolute_error=None,
                    bias=None, zero_baseline_mae=None, zero_baseline_rmse=None)
    error = predictions - truth
    absolute = np.abs(error)
    return dict(count=len(truth), mae=float(absolute.mean()), rmse=float(np.sqrt(np.mean(error ** 2))),
                median_absolute_error=float(np.median(absolute)), p95_absolute_error=float(np.percentile(absolute, 95)),
                bias=float(error.mean()), zero_baseline_mae=float(np.abs(truth).mean()),
                zero_baseline_rmse=float(np.sqrt(np.mean(truth ** 2))))


def evaluate(model_dir, dataset_dir, split_file, output_dir, annotations_file=None, partition="test", limit=None,
             steering_max_deg=None):
    from runtime.geometry import NoLaneDetectedError, mask_to_steering, validate_geometry_config
    from runtime.registry import ModelRegistry
    from runtime.steering_calibration import angle_error_degrees
    if steering_max_deg is not None and not 1.0 <= steering_max_deg <= 60.0:
        raise ValueError("steering_max_deg must be between 1 and 60 degrees")

    model_dir = Path(model_dir).resolve()
    if not (model_dir / "manifest.json").is_file():
        raise ValueError("--model-dir must be the direct exported directory containing manifest.json, not a registry root")
    registry = ModelRegistry(model_dir)
    manifests = registry.list_models()
    if len(manifests) != 1:
        raise ValueError("--model-dir must contain exactly one exported manifest.json")
    manifest = manifests[0]
    provenance = manifest.get("training", {})
    split_sha = sha256_file(split_file)
    if provenance.get("split_sha256") and provenance["split_sha256"] != split_sha:
        raise ValueError("Evaluation split hash differs from training; use the exported split.json")
    samples = load_samples(dataset_dir, provenance.get("min_throttle", 0.05), provenance.get("label_lookahead", 0))
    split = read_split(split_file, samples)
    if partition not in ("test", "validation"):
        raise ValueError("Evaluation partition must be test or validation")
    selected = [sample for sample in samples if sample.session in split[partition]]
    if limit is not None:
        if limit < 1:
            raise ValueError("limit must be positive")
        selected = selected[:limit]
    csv_hashes = {name: sha256_file(Path(dataset_dir) / name / "labels.csv") for name in sorted({s.session for s in samples})}
    expected_hashes = provenance.get("session_csv_sha256", {})
    if expected_hashes and expected_hashes != csv_hashes:
        raise ValueError("Dataset CSVs differ from the training provenance; restore the original dataset")
    artifact = model_dir / manifest["onnx_path"]
    actual_hash = sha256_file(artifact)
    if manifest.get("onnx_sha256") and manifest["onnx_sha256"] != actual_hash:
        raise ValueError("ONNX SHA256 differs from export manifest")
    segmentation = manifest["approach"] == "segmentation"
    annotations = load_annotations(annotations_file, allow_empty=True) if segmentation and annotations_file else {}
    reviewed_provenance = mask_provenance(selected, annotations)
    preprocessing = manifest["preprocessing"]
    if segmentation:
        # Evaluate every available reviewed mask even if lane geometry cannot
        # produce steering. This avoids scoring IoU only on successful frames.
        import onnxruntime as ort
        session = ort.InferenceSession(str(artifact), providers=["CPUExecutionProvider"])
        providers = session.get_providers()
        geometry = validate_geometry_config(manifest.get("segmentation", {}))
    else:
        predictor = registry.load(manifest["model_id"])
        providers = predictor.providers
    rows, truth, predictions = [], [], []
    intersection, union, image_ious = 0, 0, []
    failures = Counter()
    started = time.perf_counter()
    for sample in selected:
        image = cv2.imread(str(sample.image_path), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Cannot decode dataset image: " + str(sample.image_path))
        row = dict(session=sample.session, row_index=sample.row_index, image_path=str(sample.image_path),
                   human_steering=sample.steering, predicted_steering="", absolute_error="", status="ok", reviewed_mask_iou="")
        if segmentation:
            tensor = preprocess_frame(image, preprocessing)[None]
            logits = np.asarray(session.run([manifest["output_name"]], {manifest["input_name"]: tensor})[0])
            expected_shape = (1, 1, preprocessing["height"], preprocessing["width"])
            if logits.shape != expected_shape or not np.isfinite(logits).all():
                raise ValueError("Invalid segmentation logits shape/values")
            mask = (1 / (1 + np.exp(-np.clip(logits[0, 0], -80, 80)))) >= geometry["threshold"]
            if sample.image_path in annotations:
                target = read_mask(annotations[sample.image_path], image.shape, preprocessing).astype(bool)
                current_intersection = int(np.logical_and(mask, target).sum())
                current_union = int(np.logical_or(mask, target).sum())
                intersection += current_intersection
                union += current_union
                image_iou = current_intersection / current_union if current_union else 1.0
                image_ious.append(image_iou)
                row["reviewed_mask_iou"] = image_iou
            try:
                prediction = mask_to_steering(mask, geometry)["steering"]
                calibration = manifest.get("steering", {})
                prediction = float(np.clip(prediction * calibration.get("scale", 1.0) * calibration.get("sign", 1.0), -1, 1))
            except NoLaneDetectedError:
                failures["no_lane"] += 1
                row["status"] = "no_lane"
                rows.append(row)
                continue
        else:
            prediction = predictor.predict(image)["steering"]
        if not np.isfinite(prediction):
            raise ValueError("Non-finite steering prediction")
        truth.append(sample.steering)
        predictions.append(prediction)
        row.update(predicted_steering=prediction, absolute_error=abs(prediction - sample.steering))
        rows.append(row)
    metrics = steering_metrics(truth, predictions)
    all_truth = [sample.steering for sample in selected]
    baseline = steering_metrics(all_truth, np.zeros(len(all_truth)))
    report = dict(schema_version=1, model_id=manifest["model_id"], approach=manifest["approach"],
                  evaluated_utc=datetime.now(timezone.utc).isoformat(), partition=partition, split=split,
                  split_sha256=split_sha, onnx_sha256=actual_hash, manifest_sha256=sha256_file(model_dir / "manifest.json"),
                  session_csv_sha256=csv_hashes, providers=providers, training=provenance,
                  sample_limit=limit, eligible_frames=len(selected), prediction_coverage=len(predictions) / len(selected),
                  failures=dict(failures), steering=metrics, all_frames_zero_baseline=baseline,
                  steering_degrees=(angle_error_degrees(metrics, steering_max_deg)
                                    if steering_max_deg is not None else None),
                  segmentation=dict(reviewed_mask_count=len(image_ious), foreground_iou=(intersection / union if union else 1.0) if image_ious else None,
                                    mean_image_iou=float(np.mean(image_ious)) if image_ious else None,
                                    reviewed_mask_provenance=reviewed_provenance,
                                    annotations_sha256=sha256_file(annotations_file) if segmentation and annotations_file else None,
                                    missing_reason=None if image_ious else "No reviewed masks in this evaluated split"),
                  evaluation_wall_seconds=time.perf_counter() - started)
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    with (output / "predictions.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-dir", required=True)
    parser.add_argument("--dataset-dir", required=True)
    parser.add_argument("--split-file", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--annotations", help="Reviewed original-image-size boundary mask CSV; proposals are excluded")
    parser.add_argument("--partition", choices=("test", "validation"), default="test")
    parser.add_argument("--limit", type=int, help="Explicit subset for smoke checks; omitted for final evaluation")
    parser.add_argument("--steering-max-deg", type=float,
                        help="Measured full-lock wheel angle (see calibration/steering.json); adds MAE/bias in degrees")
    args = parser.parse_args(argv)
    try:
        report = evaluate(args.model_dir, args.dataset_dir, args.split_file, args.output_dir,
                          args.annotations, args.partition, args.limit, args.steering_max_deg)
    except (ValueError, FileNotFoundError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
