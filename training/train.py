"""Train on complete sessions, select by validation, and never score the test set."""
import argparse
import json
import math
import random
import shutil
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, WeightedRandomSampler

from .data import (MODEL_NAMES, FrameDataset, balanced_sample_weights, load_annotations, load_samples,
                   mask_provenance, preprocessing_for, sha256_file, validate_split)
from .models import build_model


def segmentation_loss(logits, labels, positive_weight=10.0):
    bce = nn.functional.binary_cross_entropy_with_logits(
        logits, labels, pos_weight=logits.new_tensor([positive_weight]))
    probabilities = logits.sigmoid()
    intersection = (probabilities * labels).sum(dim=(1, 2, 3))
    dice = (2 * intersection + 1) / (probabilities.sum(dim=(1, 2, 3)) + labels.sum(dim=(1, 2, 3)) + 1)
    return bce + (1 - dice).mean()


def configure_backbone(model, trainable):
    for parameter in model.features.parameters():
        parameter.requires_grad_(trainable)
    model.features.train(model.training and trainable)


def run_epoch(model, loader, device, optimizer=None, segmentation=False, positive_weight=10.0, freeze_backbone=False):
    model.train(optimizer is not None)
    if optimizer is not None and freeze_backbone:
        configure_backbone(model, trainable=False)
    total_loss = 0.0
    count = 0
    with torch.set_grad_enabled(optimizer is not None):
        for images, labels in loader:
            images, labels = images.to(device), labels.to(device)
            if optimizer is not None:
                optimizer.zero_grad(set_to_none=True)
            predictions = model(images)
            loss = (segmentation_loss(predictions, labels, positive_weight) if segmentation
                    else nn.functional.smooth_l1_loss(predictions, labels, beta=0.1))
            if not torch.isfinite(loss):
                raise ValueError("Non-finite training loss; check labels and learning rate")
            if optimizer is not None:
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), 5.0)
                optimizer.step()
            total_loss += loss.item() * len(images)
            count += len(images)
    return total_loss / count


def train(args):
    if args.epochs < 1 or args.batch_size < 1 or args.learning_rate <= 0 or args.patience < 0:
        raise ValueError("epochs/batch-size/learning-rate must be positive; patience must be non-negative")
    if args.positive_weight <= 0 or args.warmup_epochs < 0 or args.backbone_learning_rate <= 0 or args.head_learning_rate <= 0:
        raise ValueError("positive-weight must be positive")
    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(args.seed)
    device = torch.device(args.device)
    if device.type == "cuda" and not torch.cuda.is_available():
        raise ValueError("CUDA requested but unavailable; pass --device cpu")
    if args.cpu_threads:
        torch.set_num_threads(args.cpu_threads)
    available_sessions = {path.parent.name for path in Path(args.dataset_dir).glob("*/labels.csv")}
    split = validate_split(json.loads(Path(args.split_file).read_text(encoding="utf-8")), available_sessions)
    samples = load_samples(args.dataset_dir, args.min_throttle, args.label_lookahead,
                           session_names=split["train"] + split["validation"])
    segmentation = args.model == "lane_segmentation"
    if args.allow_proposed_masks and not segmentation:
        raise ValueError("--allow-proposed-masks is only valid for lane_segmentation")
    if segmentation and not args.annotations:
        raise ValueError("Segmentation requires --annotations PATH with reviewed binary masks; proposed masks are excluded")
    if segmentation and args.label_lookahead:
        raise ValueError("Segmentation requires --label-lookahead 0 because masks label the current image")
    annotations = load_annotations(args.annotations, allow_proposed=args.allow_proposed_masks) if segmentation else None
    preprocessing = preprocessing_for(args.model)
    # Only train and validation datasets are constructed or read. Test sessions
    # are retained in the split for the separate offline evaluation command.
    datasets = {}
    estimated_cache_bytes = len([sample for sample in samples if not segmentation or sample.image_path in annotations]) * preprocessing["width"] * preprocessing["height"] * (4 if segmentation else 3)
    cache_budget = args.cache_max_mb * 1024 * 1024
    if args.cache_images and estimated_cache_bytes > cache_budget:
        raise ValueError("Combined train/validation cache exceeds --cache-max-mb; increase budget or disable caching")
    for name in ("train", "validation"):
        selected = [sample for sample in samples if sample.session in split[name]]
        print(json.dumps(dict(stage="cache_images" if args.cache_images else "prepare_dataset", partition=name,
                              eligible_samples=len(selected))), flush=True)
        datasets[name] = FrameDataset(selected, preprocessing, segmentation, annotations,
                                      augment=args.augmentation and name == "train", cache_images=args.cache_images,
                                      cache_max_bytes=cache_budget)
        if args.cache_images:
            print(json.dumps(dict(stage="cache_ready", partition=name, cached_bytes=datasets[name].cached_bytes)), flush=True)
    generator = torch.Generator().manual_seed(args.seed)
    sampler = (WeightedRandomSampler(balanced_sample_weights(datasets["train"].samples, args.steering_bins, args.sampling_max_ratio),
                                     len(datasets["train"]), replacement=True, generator=generator)
               if args.balanced_sampling else None)
    loaders = {name: DataLoader(dataset, batch_size=args.batch_size, shuffle=name == "train" and sampler is None,
                               sampler=sampler if name == "train" else None,
                               num_workers=args.num_workers, pin_memory=device.type == "cuda",
                               generator=generator if name == "train" else None)
               for name, dataset in datasets.items()}
    pretrained = args.pretrained if args.pretrained is not None else args.model != "pilotnet"
    model = build_model(args.model, pretrained=pretrained).to(device)
    if pretrained:
        backbone_parameters = list(model.features.parameters())
        backbone_ids = {id(parameter) for parameter in backbone_parameters}
        head_parameters = [parameter for parameter in model.parameters() if id(parameter) not in backbone_ids]
        parameter_groups = [{"params": backbone_parameters, "lr": args.backbone_learning_rate},
                            {"params": head_parameters, "lr": args.head_learning_rate}]
    else:
        parameter_groups = model.parameters()
    optimizer = torch.optim.AdamW(parameter_groups, lr=args.learning_rate, weight_decay=args.weight_decay)
    output = Path(args.output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    split_destination = output / "split.json"
    if Path(args.split_file).resolve() != split_destination:
        shutil.copyfile(args.split_file, split_destination)
    session_csv_hashes = {name: sha256_file(Path(args.dataset_dir) / name / "labels.csv")
                          for name in sorted(available_sessions)}
    provenance = dict(split_file="split.json", split_sha256=sha256_file(split_destination), split=split,
                      pretrained=pretrained, pretrained_weights="IMAGENET1K_V1" if pretrained else None,
                      seed=args.seed, min_throttle=args.min_throttle, label_lookahead=args.label_lookahead,
                      dataset_dir=str(Path(args.dataset_dir).resolve()), session_csv_sha256=session_csv_hashes,
                      filtered_session_counts=dict(Counter(s.session for s in samples)),
                      supervised_counts={name: len(dataset) for name, dataset in datasets.items()},
                      annotations_sha256=sha256_file(args.annotations) if segmentation else None,
                      annotations_file=str(Path(args.annotations).resolve()) if segmentation else None,
                      selection_metric="validation_loss", test_evaluated=False,
                      torch_version=str(torch.__version__), started_utc=datetime.now(timezone.utc).isoformat(),
                      hyperparameters={name: getattr(args, name) for name in
                                       ("epochs", "batch_size", "learning_rate", "backbone_learning_rate", "head_learning_rate",
                                        "warmup_epochs", "weight_decay", "positive_weight", "patience", "augmentation",
                                        "balanced_sampling", "steering_bins", "sampling_max_ratio", "cache_images", "cache_max_mb")})
    provenance["effective_warmup_epochs"] = args.warmup_epochs if pretrained else 0
    if segmentation:
        mask_counts = {name: {status: sum(annotations.statuses[sample.image_path] == status for sample in dataset.samples)
                              for status in ("reviewed", "proposed")} for name, dataset in datasets.items()}
        weak = any(counts["proposed"] for counts in mask_counts.values())
        provenance.update(supervision="weak_proposed_masks" if weak else "reviewed_masks",
                          allow_proposed_masks=args.allow_proposed_masks, mask_status_counts=mask_counts,
                          mask_provenance={name: mask_provenance(dataset.samples, annotations) for name, dataset in datasets.items()},
                          validation_mask_truth="unreviewed_proposals" if mask_counts["validation"]["proposed"] else "reviewed_masks",
                          supervision_limitation=("Generated proposals are weak labels, not human-reviewed ground truth; validation loss measures proposal fit, not lane accuracy."
                                                  if weak else None))
    else:
        provenance["supervision"] = "human_steering_csv"
    history = []
    best_loss = math.inf
    stale_epochs = 0
    for epoch in range(1, args.epochs + 1):
        started = time.perf_counter()
        freeze_backbone = pretrained and epoch <= args.warmup_epochs
        if pretrained:
            configure_backbone(model, trainable=not freeze_backbone)
        training_loss = run_epoch(model, loaders["train"], device, optimizer, segmentation, args.positive_weight, freeze_backbone)
        validation_loss = run_epoch(model, loaders["validation"], device, segmentation=segmentation,
                                    positive_weight=args.positive_weight)
        row = dict(epoch=epoch, train_loss=training_loss, validation_loss=validation_loss,
                   seconds=time.perf_counter() - started)
        history.append(row)
        checkpoint = dict(schema_version=1, model_name=args.model, model_state=model.state_dict(),
                          preprocessing=preprocessing, training=provenance, epoch=epoch,
                          validation_loss=validation_loss)
        torch.save(checkpoint, output / "last.pt")
        if validation_loss < best_loss:
            best_loss = validation_loss
            stale_epochs = 0
            torch.save(checkpoint, output / "best.pt")
        else:
            stale_epochs += 1
        (output / "history.json").write_text(json.dumps(history, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(row), flush=True)
        if args.patience and stale_epochs >= args.patience:
            break
    result = dict(model=args.model, checkpoint=str(output / "best.pt"), best_validation_loss=best_loss,
                  epochs_completed=len(history), training=provenance)
    (output / "training.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main(argv=None):
    config_parser = argparse.ArgumentParser(add_help=False)
    config_parser.add_argument("--config", help="JSON hyperparameter defaults; explicit flags take precedence")
    config_args, _ = config_parser.parse_known_args(argv)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", help="JSON hyperparameter defaults; explicit flags take precedence")
    parser.add_argument("--model", choices=MODEL_NAMES)
    parser.add_argument("--dataset-dir", required=True)
    parser.add_argument("--split-file", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--annotations", help="Reviewed-mask CSV; required for lane_segmentation")
    parser.add_argument("--allow-proposed-masks", action="store_true", default=False,
                        help="Explicit weak supervision for segmentation; keep proposals unreviewed and exclude from IoU")
    parser.add_argument("--epochs", type=int, default=20)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    parser.add_argument("--backbone-learning-rate", type=float, default=1e-5, help="Pretrained backbone LR after warmup")
    parser.add_argument("--head-learning-rate", type=float, default=1e-4, help="Pretrained model head/decoder LR")
    parser.add_argument("--warmup-epochs", type=int, default=3, help="Freeze pretrained backbone and its BN statistics initially")
    parser.add_argument("--augmentation", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--balanced-sampling", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--cache-images", action=argparse.BooleanOptionalAction, default=False,
                        help="Cache cropped/resized uint8 pixels in RAM; decode each source image only once")
    parser.add_argument("--cache-max-mb", type=int, default=512, help="Combined train/validation cache budget")
    parser.add_argument("--steering-bins", type=int, default=9)
    parser.add_argument("--sampling-max-ratio", type=float, default=3.0)
    parser.add_argument("--weight-decay", type=float, default=1e-4)
    parser.add_argument("--positive-weight", type=float, default=10.0)
    parser.add_argument("--patience", type=int, default=5, help="Validation early stopping; 0 disables")
    parser.add_argument("--num-workers", type=int, default=0)
    parser.add_argument("--cpu-threads", type=int, default=4)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--min-throttle", type=float, default=0.05)
    parser.add_argument("--label-lookahead", type=int, default=0, help="Future expert command offset within uninterrupted forward segment")
    parser.add_argument("--pretrained", action=argparse.BooleanOptionalAction, default=None,
                        help="Actual ImageNet initialization for MobileNet encoders (default on); PilotNet uses scratch")
    if config_args.config:
        try:
            config = json.loads(Path(config_args.config).read_text(encoding="utf-8"))
            allowed = {action.dest for action in parser._actions} - {"help", "config"}
            if not isinstance(config, dict) or set(config) - allowed:
                raise ValueError("Config must be an object with known CLI option names using underscores")
            parser.set_defaults(**config)
        except (ValueError, OSError) as error:
            parser.error(str(error))
    args = parser.parse_args(argv)
    if args.model not in MODEL_NAMES:
        parser.error("Choose --model or set model in --config")
    try:
        result = train(args)
    except (ValueError, FileNotFoundError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
