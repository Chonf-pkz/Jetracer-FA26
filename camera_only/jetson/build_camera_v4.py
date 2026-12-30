"""Build the two Camera-only TensorRT engines in the model folder on Jetson."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
MODELS = ROOT / "models/camera_v4"
NAMES = ("ego_lane", "traffic_signs")


def fingerprint(path):
    return sha256(path.read_bytes()).hexdigest()


def engine_ready(name):
    model = MODELS / (name + ".onnx")
    engine = MODELS / (name + ".engine")
    stamp = MODELS / (name + ".engine.json")
    if not (model.is_file() and engine.is_file() and stamp.is_file()):
        return False
    try:
        expected = json.loads(stamp.read_text(encoding="ascii"))
        return expected == {"onnx": fingerprint(model), "engine": fingerprint(engine)}
    except (OSError, ValueError):
        return False


def smoke(folder):
    os.environ.setdefault("OPENBLAS_CORETYPE", "ARMV8")
    import cv2
    sys.path.insert(0, str(MODELS))
    from camera_preview_runtime_v2.backend import open_preview_models
    from camera_preview_runtime_v2.camera_signs import _iou

    tests = json.loads((MODELS / "smoke.json").read_text(encoding="utf8"))
    with open_preview_models(folder, .24) as (lane, signs, backend):
        if backend != "TensorRT":
            raise RuntimeError("Smoke test requires TensorRT")
        for row in tests:
            frame = cv2.imread(str(MODELS / row["image"]))
            if frame is None:
                raise RuntimeError("Missing smoke image " + row["image"])
            mask = lane(frame)
            hits = signs(frame)
            fraction = float(mask.mean())
            expected = row["lane_fraction"]
            if mask.shape != frame.shape[:2] or abs(fraction - expected) > max(.013, expected * .40):
                raise RuntimeError("Unexpected lane mask on " + row["image"])
            if row.get("class"):
                overlap = max([_iou(hit["bbox"], row["bbox"]) for hit in hits
                               if hit["class"] == row["class"]] or [0.])
                if overlap < .55:
                    raise RuntimeError("{} box differs from ONNX preview".format(row["class"]))
                print("{} · box IoU {:.2f} · mask {:.2%}".format(row["class"], overlap, fraction), flush=True)
            else:
                print("Lane mask {:.2%}".format(fraction), flush=True)


def build():
    import fcntl

    executable = Path("/usr/src/tensorrt/bin/trtexec")
    if not executable.is_file():
        found = shutil.which("trtexec")
        if not found:
            raise RuntimeError("Không tìm được trtexec trên Jetson.")
        executable = Path(found)
    with (MODELS / "build.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Đang có tiến trình build Camera-only.")
        if all(engine_ready(name) for name in NAMES):
            print("CAMERA_TRT_READY")
            return
        with tempfile.TemporaryDirectory(prefix="build_", dir=str(MODELS)) as tmp:
            stage = Path(tmp)
            rebuilt = {}
            for name in NAMES:
                model = MODELS / (name + ".onnx")
                target = MODELS / (name + ".engine")
                candidate = stage / target.name
                if engine_ready(name):
                    candidate.symlink_to(target)
                    continue
                if not model.is_file():
                    raise RuntimeError("Thiếu " + str(model))
                rebuilt[name] = fingerprint(model)
                print("Build {}".format(name), flush=True)
                subprocess.run([str(executable), "--onnx=" + str(model),
                                "--saveEngine=" + str(candidate), "--explicitBatch",
                                "--fp16", "--workspace=256", "--buildOnly"],
                               cwd=str(MODELS), check=True)
                if fingerprint(model) != rebuilt[name]:
                    raise RuntimeError("Model was replaced during the build")
            subprocess.run([sys.executable, str(Path(__file__).resolve()), "--check", str(stage)],
                           cwd=str(ROOT), check=True)
            for name, onnx_hash in rebuilt.items():
                engine = MODELS / (name + ".engine")
                candidate = stage / engine.name
                stamp = stage / (engine.name + ".json")
                stamp.write_text(json.dumps({"onnx": onnx_hash, "engine": fingerprint(candidate)}),
                                 encoding="ascii")
                candidate.replace(engine)
                stamp.replace(MODELS / stamp.name)
        print("CAMERA_TRT_READY", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--status", action="store_true")
    args = parser.parse_args()
    if args.check:
        smoke(args.check)
    elif args.status:
        for name in NAMES:
            print(name, "READY" if engine_ready(name) else "BUILD_REQUIRED")
        sys.exit(0 if all(engine_ready(name) for name in NAMES) else 1)
    else:
        build()
