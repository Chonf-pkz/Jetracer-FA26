"""Export a selected checkpoint and verify ONNX Runtime numerical agreement."""
import argparse
import json
import shutil
from pathlib import Path

import numpy as np
import torch

from .data import preprocessing_for, sha256_file
from .models import build_model


PARITY_RTOL = 2e-4
PARITY_ATOL = 2e-5


def validate_output_agreement(actual, expected, output_shape, segmentation=False, threshold=0.5):
    """Validate runtime-visible parity, retaining raw-logit drift for diagnostics."""
    actual, expected = np.asarray(actual), np.asarray(expected)
    if actual.shape != tuple(output_shape) or expected.shape != tuple(output_shape):
        raise ValueError("Export output shape must match {}".format(tuple(output_shape)))
    if not np.isfinite(actual).all() or not np.isfinite(expected).all():
        raise ValueError("Both PyTorch and ONNX outputs must be finite before postprocessing")
    result = {"max_absolute_error": float(np.max(np.abs(actual - expected)))}
    if segmentation:
        # Match runtime.predictor exactly. Conv/BN FP32 reassociation can move
        # saturated logits without materially changing boundary probabilities.
        actual = 1.0 / (1.0 + np.exp(-np.clip(actual, -80, 80)))
        expected = 1.0 / (1.0 + np.exp(-np.clip(expected, -80, 80)))
        result["max_probability_error"] = float(np.max(np.abs(actual - expected)))
        mismatches = int(np.count_nonzero((actual >= threshold) != (expected >= threshold)))
        result["threshold_mismatch_count"] = mismatches
        if mismatches:
            raise AssertionError("Export changed {} pixels at mask threshold {}".format(mismatches, threshold))
    np.testing.assert_allclose(actual, expected, rtol=PARITY_RTOL, atol=PARITY_ATOL, equal_nan=False)
    return result


def export_model(model, model_name, output_dir, training=None, graph_optimization="default"):
    import onnx
    import onnxruntime as ort
    from runtime.predictor import create_onnx_session

    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    preprocessing = preprocessing_for(model_name)
    segmentation = model_name == "lane_segmentation"
    output_name = "mask_logits" if segmentation else "steering"
    shape = (1, 3, preprocessing["height"], preprocessing["width"])
    output_shape = (1, 1, shape[2], shape[3]) if segmentation else (1, 1)
    segmentation_config = dict(threshold=0.5, roi_top_fraction=0.5, min_rows=4,
                               min_boundary_width_fraction=0.1, max_boundary_width_fraction=0.95,
                               lookahead_fraction=0.65, steering_gain=1.0)
    model = model.cpu().eval()
    example = torch.from_numpy(np.random.default_rng(42).normal(size=shape).astype(np.float32))
    onnx_path = output / "model.onnx"
    torch.onnx.export(model, example, str(onnx_path), input_names=["input"], output_names=[output_name],
                      opset_version=13, dynamic_axes=None, dynamo=False)
    onnx.checker.check_model(str(onnx_path))
    ir_version = onnx.load(str(onnx_path)).ir_version
    session = create_onnx_session(ort, onnx_path, ["CPUExecutionProvider"], graph_optimization)
    probes = []
    for name, value in (("seeded_normal", example), ("zeros", torch.zeros(shape)), ("ones", torch.ones(shape))):
        with torch.no_grad():
            expected = model(value).numpy()
        actual = session.run([output_name], {"input": value.numpy()})[0]
        metrics = validate_output_agreement(actual, expected, output_shape, segmentation,
                                            segmentation_config["threshold"])
        probes.append(dict(name=name, **metrics))
    validation = dict(onnxruntime_version=ort.__version__, providers=session.get_providers(),
                      validation_domain="segmentation_probabilities" if segmentation else "normalized_steering",
                      rtol=PARITY_RTOL, atol=PARITY_ATOL,
                      max_absolute_error=max(probe["max_absolute_error"] for probe in probes),
                      opset=13, ir_version=ir_version, input_shape=list(shape), output_shape=list(output_shape),
                      probes=probes)
    if segmentation:
        validation.update(max_probability_error=max(probe["max_probability_error"] for probe in probes),
                          threshold=segmentation_config["threshold"],
                          threshold_mismatch_count=sum(probe["threshold_mismatch_count"] for probe in probes))
    display_names = {"pilotnet": "PilotNet steering", "mobilenet_v3_small": "MobileNetV3-Small steering",
                     "lane_segmentation": "MobileNetV3-Small lane boundaries"}
    display_name = display_names[model_name]
    if segmentation and (training or {}).get("supervision") == "weak_proposed_masks":
        display_name += " (weak supervision)"
    manifest = dict(schema_version=1, model_id=model_name, display_name=display_name,
                    approach="segmentation" if segmentation else "steering", onnx_path="model.onnx",
                    onnx_sha256=sha256_file(onnx_path), input_name="input", output_name=output_name,
                    preprocessing=preprocessing, steering={"scale": 1.0, "sign": 1.0},
                    training=training or {},
                    export_validation=validation)
    if segmentation:
        manifest["segmentation"] = segmentation_config
    if graph_optimization != "default":
        manifest["onnx_graph_optimization"] = graph_optimization
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def export_checkpoint(checkpoint_path, output_dir, graph_optimization="default"):
    checkpoint_path = Path(checkpoint_path).resolve()
    checkpoint = torch.load(checkpoint_path, map_location="cpu", weights_only=True)
    model = build_model(checkpoint["model_name"], pretrained=False)
    model.load_state_dict(checkpoint["model_state"])
    provenance = dict(checkpoint["training"], checkpoint_sha256=sha256_file(checkpoint_path),
                      selected_epoch=checkpoint["epoch"], validation_loss=checkpoint["validation_loss"])
    source_split = checkpoint_path.parent / provenance["split_file"]
    if sha256_file(source_split) != provenance["split_sha256"]:
        raise ValueError("Checkpoint split hash differs from split.json; restore the training split")
    output = Path(output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    if source_split != output / "split.json":
        shutil.copyfile(source_split, output / "split.json")
    return export_model(model, checkpoint["model_name"], output, training=provenance,
                        graph_optimization=graph_optimization)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--output-dir", required=True, help="Artifact directory, usually models/<model_id>")
    parser.add_argument("--cpu-threads", type=int, default=4)
    parser.add_argument("--graph-optimization", choices=("default", "extended"), default="default",
                        help="Record the ONNX Runtime optimization level used for parity and inference")
    args = parser.parse_args(argv)
    torch.set_num_threads(args.cpu_threads)
    manifest = export_checkpoint(args.checkpoint, args.output_dir, args.graph_optimization)
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
