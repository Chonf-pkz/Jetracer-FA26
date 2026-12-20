"""Train a compact binary ego-lane mask on PC and export static ONNX."""

import argparse
import copy
import json
from pathlib import Path
import tempfile

import cv2
import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, Dataset
from torchvision.models import MobileNet_V3_Large_Weights
from torchvision.models.segmentation import lraspp_mobilenet_v3_large


class LaneImages(Dataset):
    def __init__(self, split, size, augment=False):
        self.pairs = []
        for image in sorted((split / "images").glob("*")):
            if image.suffix.lower() not in (".png", ".jpg", ".jpeg"):
                continue
            mask = split / "masks" / (image.stem + ".png")
            if not mask.is_file():
                raise ValueError("Missing ego-lane mask for {}".format(image))
            self.pairs.append((image, mask))
        if not self.pairs:
            raise ValueError("No annotated images in {}".format(split))
        self.size = size
        self.augment = augment

    def __len__(self):
        return len(self.pairs)

    def __getitem__(self, index):
        image_path, mask_path = self.pairs[index]
        image = cv2.imdecode(np.frombuffer(image_path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
        mask = cv2.imdecode(np.frombuffer(mask_path.read_bytes(), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is None or mask is None or image.shape[:2] != mask.shape:
            raise ValueError("Invalid frame/mask dimensions for {}".format(image_path))
        mask = cv2.resize(mask, self.size, interpolation=cv2.INTER_NEAREST)
        image = cv2.dnn.blobFromImage(image, 1 / 255.0, self.size, swapRB=True)[0]
        if self.augment:
            image = np.clip(image * np.random.uniform(.75, 1.25) + np.random.uniform(-.08, .08), 0, 1)
        return torch.from_numpy(image), torch.from_numpy((mask > 0)[None].astype(np.float32))


class EgoLaneNet(nn.Module):
    def __init__(self, pretrained=True):
        super().__init__()
        weights = MobileNet_V3_Large_Weights.DEFAULT if pretrained else None
        self.segmenter = lraspp_mobilenet_v3_large(weights=None, weights_backbone=weights, num_classes=1)
        self.register_buffer("mean", torch.tensor([.485, .456, .406]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor([.229, .224, .225]).view(1, 3, 1, 1))

    def forward(self, image):
        return self.segmenter((image - self.mean) / self.std)["out"]


def _evaluate(model, validation, device):
    intersection = union = 0
    model.eval()
    with torch.no_grad():
        for image, mask in validation:
            guess = model(image.to(device)) > 0
            target = mask.to(device) > 0
            intersection += int((guess & target).sum())
            union += int((guess | target).sum())
    if union == 0:
        raise ValueError("Validation must include lane foreground pixels")
    return intersection / union


def _export(model, size, output):
    import onnx
    from .camera_lane import LaneMaskModel

    output.parent.mkdir(parents=True, exist_ok=True)
    width, height = size
    with tempfile.TemporaryDirectory(dir=str(output.parent)) as folder:
        staged = Path(folder) / "ego_lane.onnx"
        torch.onnx.export(model.cpu().eval(), torch.zeros(1, 3, height, width), str(staged),
                          input_names=["images"], output_names=["lane_logits"], opset_version=13)
        graph = onnx.load(str(staged))
        onnx.checker.check_model(graph)
        if graph.ir_version > 8:
            raise ValueError("ONNX IR {} exceeds Nano target IR 8".format(graph.ir_version))
        LaneMaskModel(staged).mask(np.zeros((height, width, 3), dtype=np.uint8))
        if output.exists():
            raise FileExistsError(output)
        staged.replace(output)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", required=True, type=Path, help="directory with train/val images and PNG masks")
    parser.add_argument("--output", required=True, type=Path, help="new .onnx destination")
    parser.add_argument("--width", type=int, default=384)
    parser.add_argument("--height", type=int, default=288)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--epochs", type=int, default=25)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--from-scratch", action="store_true")
    args = parser.parse_args(argv)
    size = (args.width, args.height)
    if (min(size) < 64 or any(n % 32 for n in size) or args.epochs < 1 or args.batch < 1
            or args.output.suffix.lower() != ".onnx" or args.output.exists()):
        parser.error("Provide a new .onnx file, positive epochs/batch, and image dimensions divisible by 32")
    torch.manual_seed(42)
    np.random.seed(42)
    training = DataLoader(LaneImages(args.data / "train", size, augment=True), args.batch, shuffle=True)
    validation = DataLoader(LaneImages(args.data / "val", size), args.batch)
    model = EgoLaneNet(pretrained=not args.from_scratch).to(args.device)
    loss_fn = nn.BCEWithLogitsLoss()
    optimizer = torch.optim.AdamW(model.parameters(), lr=3e-4)
    best_iou, best = -1.0, None
    for epoch in range(args.epochs):
        model.train()
        for images, masks in training:
            optimizer.zero_grad()
            logits = model(images.to(args.device))
            loss = loss_fn(logits, masks.to(args.device))
            loss.backward()
            optimizer.step()
        iou = _evaluate(model, validation, args.device)
        if iou > best_iou:
            best_iou, best = iou, copy.deepcopy(model.state_dict())
        print(json.dumps({"epoch": epoch + 1, "val_iou": iou}), flush=True)
    model.load_state_dict(best)
    _export(model, size, args.output)


if __name__ == "__main__":
    main()
