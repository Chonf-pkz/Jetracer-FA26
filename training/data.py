"""Read-only session datasets and explicit, leakage-resistant session splits."""
import argparse
import csv
import hashlib
import json
import math
import random
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import Dataset


MODEL_NAMES = ("pilotnet", "mobilenet_v3_small", "lane_segmentation")


@dataclass(frozen=True)
class Sample:
    session: str
    image_path: Path
    steering: float
    throttle: float
    row_index: int


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def preprocessing_for(model_name):
    if model_name not in MODEL_NAMES:
        raise ValueError("Unknown model: " + model_name)
    pilot = model_name == "pilotnet"
    return dict(width=200 if pilot else 256, height=66 if pilot else 96,
                crop_top_fraction=0.32,
                mean=[0.5] * 3 if pilot else [0.485, 0.456, 0.406],
                std=[0.5] * 3 if pilot else [0.229, 0.224, 0.225])


FLAG_EXCLUDED_KINDS = ("line_contact", "bad")


def read_flag_events(session_dir):
    """Operator flags recorded next to labels.csv; absent file means no flags.

    Each event is (elapsed_seconds, kind, lap_index). Lap markers have kind "lap".
    """
    path = Path(session_dir) / "flags.csv"
    if not path.is_file():
        return []
    events = []
    with path.open(newline="", encoding="utf-8-sig") as handle:
        for row in csv.DictReader(handle):
            try:
                elapsed = float(row["elapsed_seconds"])
                lap = int(float(row.get("lap_index") or 0))
            except (ValueError, TypeError, KeyError):
                continue
            if math.isfinite(elapsed):
                events.append((elapsed, (row.get("kind") or "").strip(), lap))
    return events


def flag_report(dataset_dir):
    """Per-session counts of flags and clean/dirty laps (no files are changed)."""
    report = {}
    for labels in sorted(Path(dataset_dir).glob("*/labels.csv")):
        events = read_flag_events(labels.parent)
        flagged = [event for event in events if event[1] in FLAG_EXCLUDED_KINDS]
        laps = {event[2] for event in events if event[1] == "lap"} | {0}
        dirty = {event[2] for event in flagged}
        report[labels.parent.name] = dict(flags=len(flagged), laps=len(laps), dirty_laps=len(dirty & laps),
                                          clean_laps=len(laps - dirty))
    return report


def load_samples(dataset_dir, min_throttle=0.05, label_lookahead=0, session_names=None,
                 flag_before=2.0, flag_after=1.0, clean_laps_only=False):
    """Only MANUAL forward rows are usable; lookahead cannot cross a rejected row.

    The last `label_lookahead` rows of every contiguous forward segment are
    excluded because no valid future expert command exists for those images.
    No label smoothing is performed.

    Rows flagged by the operator (a non-empty `flag` column, or within
    `flag_before`/`flag_after` seconds of a `line_contact`/`bad` event in
    flags.csv) are excluded; the lead time covers reaction delay after the
    contact happened. `clean_laps_only` additionally drops every row from a lap
    that contains any such flag. Sessions without flags behave exactly as before.
    """
    if flag_before < 0 or flag_after < 0:
        raise ValueError("flag_before and flag_after must be non-negative")
    if not math.isfinite(min_throttle) or min_throttle <= 0:
        raise ValueError("min_throttle must be positive")
    if label_lookahead < 0:
        raise ValueError("label_lookahead must be non-negative")
    root = Path(dataset_dir).resolve()
    sessions = sorted(path.parent for path in root.glob("*/labels.csv"))
    if session_names is not None:
        requested = set(session_names)
        available = {path.name for path in sessions}
        if not requested.issubset(available):
            raise ValueError("Unknown sessions: " + str(sorted(requested - available)))
        sessions = [path for path in sessions if path.name in requested]
    if not sessions:
        raise ValueError("No session */labels.csv files found in " + str(root))
    samples = []
    for session in sessions:
        with (session / "labels.csv").open(newline="", encoding="utf-8-sig") as handle:
            reader = csv.DictReader(handle)
            required = {"image_file", "steering_normalized", "throttle_normalized", "control_mode"}
            if not required.issubset(reader.fieldnames or []):
                raise ValueError("Missing required columns in " + str(session / "labels.csv"))
            segment = []
            events = [event for event in read_flag_events(session) if event[1] in FLAG_EXCLUDED_KINDS]
            dirty_laps = {event[2] for event in events}

            def flagged(row):
                if (row.get("flag") or "").strip():
                    return True
                try:
                    elapsed = float(row.get("elapsed_seconds") or "nan")
                except ValueError:
                    elapsed = float("nan")
                if math.isfinite(elapsed) and any(t - flag_before <= elapsed <= t + flag_after for t, _, _ in events):
                    return True
                if clean_laps_only and dirty_laps:
                    try:
                        return int(float(row.get("lap_index") or 0)) in dirty_laps
                    except ValueError:
                        return False
                return False

            def flush():
                for index in range(max(0, len(segment) - label_lookahead)):
                    image_row = segment[index]
                    label_row = segment[index + label_lookahead]
                    samples.append(Sample(session.name, image_row[1], label_row[2], image_row[3], image_row[0]))
                segment.clear()

            for row_index, row in enumerate(reader):
                try:
                    throttle = float(row["throttle_normalized"])
                    steering = float(row["steering_normalized"])
                except (ValueError, TypeError):
                    flush()
                    continue
                usable = (row["control_mode"].strip().upper() == "MANUAL"
                          and math.isfinite(throttle) and throttle >= min_throttle
                          and math.isfinite(steering) and -1 <= steering <= 1
                          and str(row.get("safety_stop", "false")).lower() not in ("true", "1")
                          and not flagged(row))
                if not usable:
                    flush()
                    continue
                image_path = (session / row["image_file"]).resolve()
                if not image_path.is_file():
                    raise FileNotFoundError("Missing dataset image: " + str(image_path))
                segment.append((row_index, image_path, steering, throttle))
            flush()
    if not samples:
        raise ValueError("No MANUAL forward samples remain after filtering")
    return samples


def make_split(session_names, seed=42):
    """Deterministic whole-session split; mapping input balances by sample count."""
    counts = dict(session_names) if isinstance(session_names, dict) else {name: 1 for name in session_names}
    names = sorted(counts)
    if len(names) < 3:
        raise ValueError("At least three (3) forward-driving sessions are required for train/validation/test")
    random.Random(seed).shuffle(names)
    target = sum(counts.values()) * 0.15
    test = min(names, key=lambda name: abs(counts[name] - target))
    names.remove(test)
    validation = min(names, key=lambda name: abs(counts[name] - target))
    names.remove(validation)
    return {"train": sorted(names), "validation": [validation], "test": [test]}


def validate_split(split, session_names):
    expected = set(session_names)
    if len(expected) < 3:
        raise ValueError("At least three sessions are required")
    if set(split) != {"train", "validation", "test"}:
        raise ValueError("Split JSON must contain exactly train, validation, and test arrays")
    for name, values in split.items():
        if not isinstance(values, list) or not values or not all(isinstance(value, str) for value in values):
            raise ValueError("Split " + name + " must be a non-empty session-name array")
    flattened = sum(split.values(), [])
    if len(flattened) != len(set(flattened)):
        raise ValueError("Session splits overlap or contain duplicate sessions")
    if set(flattened) != expected:
        raise ValueError("Split sessions must exactly match usable dataset sessions; missing/unknown: "
                         + str(sorted(set(flattened) ^ expected)))
    return split


def read_split(split_file, samples):
    split = json.loads(Path(split_file).read_text(encoding="utf-8"))
    return validate_split(split, {sample.session for sample in samples})


class AnnotationMap(dict):
    """Image-to-mask mapping retaining original annotation review status."""
    def __init__(self):
        super().__init__()
        self.statuses = {}


def load_annotations(csv_path, allow_proposed=False, allow_empty=False):
    """Read reviewed masks by default; weak proposals require explicit opt-in.

    This function never edits statuses or files. `allow_empty` lets offline
    evaluation report missing reviewed ground truth while scoring steering.
    """
    path = Path(csv_path).resolve()
    annotations = AnnotationMap()
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if not {"image_path", "mask_path", "status"}.issubset(reader.fieldnames or []):
            raise ValueError("Annotations require image_path,mask_path,status columns")
        for row in reader:
            status = row["status"].strip().lower()
            if status != "reviewed" and not (allow_proposed and status == "proposed"):
                continue
            if not row["image_path"].strip() or not row["mask_path"].strip():
                raise ValueError("Reviewed annotations require image_path and mask_path")
            image_path = (path.parent / row["image_path"]).resolve()
            mask_path = (path.parent / row["mask_path"]).resolve()
            if image_path in annotations:
                raise ValueError("Duplicate reviewed annotation: " + str(image_path))
            annotations[image_path] = mask_path
            annotations.statuses[image_path] = status
    if not annotations and not allow_empty:
        if allow_proposed:
            raise ValueError("No reviewed or proposed masks found; rejected masks are always excluded")
        raise ValueError("No reviewed masks found; review proposed masks first or explicitly pass --allow-proposed-masks for weak supervision")
    return annotations


def mask_provenance(samples, annotations):
    records = []
    statuses = getattr(annotations, "statuses", {})
    for sample in samples:
        if sample.image_path not in annotations:
            continue
        mask_path = annotations[sample.image_path]
        records.append(dict(image_path=str(sample.image_path), mask_path=str(mask_path),
                            mask_sha256=sha256_file(mask_path), status=statuses.get(sample.image_path, "reviewed")))
    records.sort(key=lambda record: record["image_path"])
    digest = hashlib.sha256(json.dumps(records, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()
    return dict(sha256=digest, records=records)


def resize_frame(frame_bgr, preprocessing):
    top = int(frame_bgr.shape[0] * preprocessing["crop_top_fraction"])
    cropped = frame_bgr[top:, :, :]
    return cv2.resize(cropped, (preprocessing["width"], preprocessing["height"]), interpolation=cv2.INTER_LINEAR)


def normalize_frame(resized_bgr, preprocessing):
    rgb = cv2.cvtColor(resized_bgr, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    rgb = (rgb - np.asarray(preprocessing["mean"], np.float32)) / np.asarray(preprocessing["std"], np.float32)
    return np.ascontiguousarray(rgb.transpose(2, 0, 1))


def preprocess_frame(frame_bgr, preprocessing):
    return normalize_frame(resize_frame(frame_bgr, preprocessing), preprocessing)


def read_mask(mask_path, image_shape, preprocessing):
    mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
    if mask is None:
        raise FileNotFoundError("Cannot read binary mask: " + str(mask_path))
    if mask.shape != tuple(image_shape[:2]):
        raise ValueError("Mask must match original image dimensions: " + str(mask_path))
    if not set(np.unique(mask).tolist()).issubset({0, 1, 255}):
        raise ValueError("Mask must be binary (0/1 or 0/255): " + str(mask_path))
    top = int(mask.shape[0] * preprocessing["crop_top_fraction"])
    mask = cv2.resize(mask[top:], (preprocessing["width"], preprocessing["height"]), interpolation=cv2.INTER_NEAREST)
    return (mask > 0).astype(np.float32)


def augment_sample(image, target, segmentation=False, flip_probability=0.5, rng=None):
    """Mild train-only photometric jitter and geometrically correct mirroring."""
    rng = rng or random
    image, target = image.copy(), target.copy()
    if rng.random() < flip_probability:
        image = image[:, ::-1].copy()
        target = target[:, :, ::-1].copy() if segmentation else -target
    contrast, brightness = rng.uniform(0.85, 1.15), rng.uniform(-15, 15)
    image = np.clip((image.astype(np.float32) - 127.5) * contrast + 127.5 + brightness, 0, 255).astype(np.uint8)
    return image, target


def balanced_sample_weights(samples, bins=9, max_ratio=3.0):
    if bins < 2 or max_ratio < 1:
        raise ValueError("Sampling requires at least two bins and max_ratio >= 1")
    indices = [min(bins - 1, max(0, int((sample.steering + 1) * 0.5 * bins))) for sample in samples]
    counts = Counter(indices)
    largest = max(counts.values())
    return [min(max_ratio, largest / counts[index]) for index in indices]


class FrameDataset(Dataset):
    def __init__(self, samples, preprocessing, segmentation=False, annotations=None, augment=False,
                 cache_images=False, cache_max_bytes=512 * 1024 * 1024):
        self.preprocessing = preprocessing
        self.segmentation = segmentation
        self.augment = augment
        self.annotations = annotations or {}
        if segmentation and not self.annotations:
            raise ValueError("Segmentation requires reviewed masks; pass --annotations with status=reviewed rows")
        self.samples = [sample for sample in samples if not segmentation or sample.image_path in self.annotations]
        if not self.samples:
            raise ValueError("No admissible masks in this session split; add reviewed masks or explicitly opt into weak proposals for each train/validation split")
        self._cache = None
        self.cached_bytes = 0
        if cache_images:
            estimate = len(self.samples) * preprocessing["width"] * preprocessing["height"] * (4 if segmentation else 3)
            if estimate > cache_max_bytes:
                raise ValueError("Image cache exceeds configured memory budget; increase --cache-max-mb or disable --cache-images")
            self._cache = []
            for sample in self.samples:
                image, target = self._read_sample(sample)
                image = resize_frame(image, preprocessing)
                if segmentation:
                    target = target.astype(np.uint8)
                self._cache.append((image, target))
                self.cached_bytes += image.nbytes + (target.nbytes if segmentation else 0)

    def __len__(self):
        return len(self.samples)

    def _read_sample(self, sample):
        image = cv2.imread(str(sample.image_path), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Cannot decode image: " + str(sample.image_path))
        target = (read_mask(self.annotations[sample.image_path], image.shape, self.preprocessing)[None]
                  if self.segmentation else np.array([sample.steering], np.float32))
        return image, target

    def __getitem__(self, index):
        image, target = (self._cache[index] if self._cache is not None else self._read_sample(self.samples[index]))
        target = target.astype(np.float32, copy=False)
        if self.augment:
            image, target = augment_sample(image, target, self.segmentation)
        tensor = normalize_frame(image, self.preprocessing) if self._cache is not None else preprocess_frame(image, self.preprocessing)
        return torch.from_numpy(tensor), torch.from_numpy(target)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Create an explicit whole-session split without changing source data")
    parser.add_argument("--dataset-dir", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--min-throttle", type=float, default=0.05)
    args = parser.parse_args(argv)
    samples = load_samples(args.dataset_dir, min_throttle=args.min_throttle)
    counts = Counter(sample.session for sample in samples)
    split = make_split(counts, args.seed)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(split, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"split_file": str(output), "session_counts": counts, "split": split,
                      "flags": flag_report(args.dataset_dir)}, indent=2))


if __name__ == "__main__":
    main()
