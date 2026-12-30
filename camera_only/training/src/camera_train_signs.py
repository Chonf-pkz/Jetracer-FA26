"""Fine-tune YOLOv8n on PC and export the static Nano inference contract."""

import argparse
import os
from pathlib import Path
import shutil
import tempfile


def _export(model, checkpoint, destination, resolution):
    import onnx

    from .camera_signs import SignDetector

    if destination.exists():
        raise FileExistsError(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=str(destination.parent)) as temp:
        staged_weights = Path(temp) / "signs.pt"
        shutil.copyfile(str(checkpoint), str(staged_weights))
        exported = model(str(staged_weights), task="detect").export(
            format="onnx", imgsz=resolution, batch=1, opset=13, device="cpu",
            dynamic=False, simplify=False, half=False, nms=False,
        )
        graph = onnx.load(str(exported))
        if graph.ir_version > 8:
            raise ValueError("Exported ONNX IR {} exceeds Nano runtime target IR 8".format(graph.ir_version))
        onnx.checker.check_model(graph)
        SignDetector(exported)
        if os.name == "nt":
            os.rename(str(exported), str(destination))
        else:
            os.link(str(exported), str(destination))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--data", type=Path, help="YOLO dataset YAML with train and validation splits")
    mode.add_argument("--export-only", type=Path, help="export a previously trained best.pt")
    parser.add_argument("--output", required=True, type=Path, help="new .onnx destination")
    parser.add_argument("--base", default="yolov8n.pt")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--device", help="training device, e.g. 0 or cpu")
    args = parser.parse_args(argv)
    if args.output.suffix.lower() != ".onnx" or args.output.exists():
        parser.error("--output must be a new .onnx file")
    if args.imgsz < 32 or args.imgsz % 32 or args.epochs < 1 or args.batch < 1:
        parser.error("image size must be a positive multiple of 32 and epochs/batch must be positive")
    supplied = args.export_only or args.data
    if not supplied.is_file():
        parser.error("Input file does not exist: {}".format(supplied))

    from ultralytics import YOLO

    checkpoint = args.export_only
    if args.data:
        model = YOLO(args.base, task="detect")
        # Mirroring left and right changes their meaning while keeping the original label.
        model.train(data=str(args.data.resolve()), imgsz=args.imgsz, batch=args.batch,
                    epochs=args.epochs, device=args.device, fliplr=0.0, flipud=0.0,
                    degrees=7.0, translate=0.10, scale=0.35, perspective=0.0003,
                    seed=42, project="runs/camera_signs", name="yolov8n")
        checkpoint = model.trainer.best
    _export(YOLO, checkpoint, args.output, args.imgsz)
    print("Exported {}".format(args.output))


if __name__ == "__main__":
    main()
