"""Create weak white-boundary proposals and record explicit human review.

This module intentionally does not import torch. Proposed HSV masks are aids for
annotation or explicitly opted-in weak supervision, never reviewed ground truth.
Manifest paths are relative to the
CSV parent unless absolute; indices are zero-based CSV data-row indices.
"""

import argparse
import csv
import html
import json
import os
import tempfile
from pathlib import Path

import cv2
import numpy as np


FIELDS = ["image_path", "mask_path", "status"]
STATUSES = ("proposed", "reviewed", "rejected")
IMAGE_SUFFIXES = (".jpg", ".jpeg", ".png", ".bmp")
ROOM_CROP_FRACTION = 0.32


def resolve_path(manifest, value):
    """Resolve a manifest image or mask path independently of process cwd."""
    path = Path(value)
    if not path.is_absolute():
        path = Path(manifest).resolve().parent / path
    return path.resolve()


def _manifest_path(path, parent):
    try:
        return Path(os.path.relpath(str(Path(path).resolve()), str(parent))).as_posix()
    except ValueError:
        # Windows cannot make a relative path between two different drives.
        return str(Path(path).resolve())


def _read_manifest(manifest):
    with Path(manifest).open("r", newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames != FIELDS:
            raise ValueError("Manifest columns must be exactly: " + ",".join(FIELDS))
        rows = list(reader)
    for index, row in enumerate(rows):
        if row["status"] not in STATUSES:
            raise ValueError("Unknown status at index {}: {}".format(index, row["status"]))
        if not row["image_path"] or not row["mask_path"]:
            raise ValueError("Empty image or mask path at index {}".format(index))
    return rows


def _write_manifest(manifest, rows, replace=False):
    """Create exclusively, or atomically persist one explicit review edit."""
    manifest = Path(manifest)
    if not replace:
        with manifest.open("x", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        return
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", newline="", encoding="utf-8", dir=str(manifest.parent),
            prefix=".manifest-", suffix=".tmp", delete=False,
        ) as handle:
            temporary = Path(handle.name)
            writer = csv.DictWriter(handle, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        os.replace(str(temporary), str(manifest))
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def _read_image(path):
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("Cannot read image: {}".format(path))
    return image


def propose_mask(frame_bgr):
    """Return a weak binary white-paint proposal at original resolution.

    Bright room content is excluded in the top 32%. White reflections, shadows,
    and non-lane objects remain possible errors that require human correction.
    """
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([0, 0, 160]), np.array([179, 65, 255]))
    mask[:int(round(mask.shape[0] * ROOM_CROP_FRACTION)), :] = 0
    return mask


def _validate_mask(image_path, mask_path):
    image = _read_image(image_path)
    mask = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
    if mask is None:
        raise ValueError("Cannot read mask: {}".format(mask_path))
    if mask.ndim != 2 or mask.shape != image.shape[:2]:
        raise ValueError("Mask shape must equal raw image resolution: {}".format(mask_path))
    if mask.dtype != np.uint8 or not np.isin(mask, [0, 255]).all():
        raise ValueError("Mask must be an 8-bit binary image containing only 0 and 255")
    return image, mask


def _write_preview(output_dir, index, image, mask):
    overlay = image.copy()
    foreground = mask > 0
    overlay[foreground] = (
        0.40 * overlay[foreground] + 0.60 * np.array([0, 0, 255])
    ).astype(np.uint8)
    pair = np.concatenate((image, overlay), axis=1)
    if pair.shape[1] > 800:
        height = max(1, int(round(pair.shape[0] * 800.0 / pair.shape[1])))
        pair = cv2.resize(pair, (800, height), interpolation=cv2.INTER_AREA)
    preview_path = Path(output_dir) / "previews" / "sample_{:06d}.jpg".format(index)
    if not cv2.imwrite(str(preview_path), pair, [cv2.IMWRITE_JPEG_QUALITY, 85]):
        raise OSError("Cannot write review preview: {}".format(preview_path))


def _write_gallery(manifest, rows):
    """A local contact sheet; viewing it never changes annotation status."""
    cards = []
    for index, row in enumerate(rows):
        cards.append(
            '<article><h2>Index {index} <span class="{status}">{status}</span></h2>'
            '<img loading="lazy" src="previews/sample_{index:06d}.jpg" '
            'alt="Raw image at left and proposed boundary overlay at right">'
            '<p>Image: <code>{image}</code></p><p>Mask: <a href="{mask_uri}">'
            '<code>{mask}</code></a></p></article>'.format(
                index=index, status=html.escape(row["status"]),
                image=html.escape(row["image_path"]), mask=html.escape(row["mask_path"]),
                mask_uri=html.escape(resolve_path(manifest, row["mask_path"]).as_uri(), quote=True),
            )
        )
    page = """<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Boundary mask review</title><style>
body{font:15px system-ui,sans-serif;margin:24px;background:#f3f5f6;color:#18242c}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(360px,1fr));gap:16px}
article{background:white;border:1px solid #d4dce0;border-radius:8px;padding:14px;min-width:0}
h1{margin-bottom:8px}h2{font-size:17px}img{width:100%;height:auto}code{overflow-wrap:anywhere}
span{padding:3px 7px;border-radius:4px;font-size:13px}.proposed{background:#ffe8ac}
.reviewed{background:#c6efcf}.rejected{background:#ffd0d0}p{line-height:1.5}
</style><h1>White lane-boundary proposals</h1>
<p>These are weak HSV proposals, not reviewed ground truth. They are usable only
with the explicit weak-supervision training option or after review. Left: original image. Right:
red boundary overlay. Top 32% is excluded as a room heuristic. Review every pixel
for missing paint, thin reflections, room objects, shadows, and wrong road markings.
Edit the binary PNG if needed; use the explicit mark command only after human review.</p>
<p>Indices are zero-based manifest data rows. Viewing this gallery never approves masks.
Refresh this page after a mark command to see the saved status.</p><main>{cards}</main></html>
""".replace("{cards}", "\n".join(cards))
    (Path(manifest).parent / "gallery.html").write_text(page, encoding="utf-8")


def propose(dataset_dir, output_dir, stride=1, max_samples=None):
    """Generate a fresh proposal directory and return its manifest path.

    Existing output directories are refused. Source images are never modified.
    The output directory must be outside the dataset directory.
    """
    dataset_dir = Path(dataset_dir).resolve()
    output_dir = Path(output_dir).resolve()
    if not dataset_dir.is_dir():
        raise NotADirectoryError("Dataset directory does not exist: {}".format(dataset_dir))
    if int(stride) != stride or stride < 1:
        raise ValueError("stride must be a positive integer")
    if max_samples is not None and (int(max_samples) != max_samples or max_samples < 1):
        raise ValueError("max_samples must be a positive integer")
    if output_dir == dataset_dir or dataset_dir in output_dir.parents:
        raise ValueError("Output must be outside the read-only dataset directory")
    if output_dir.exists():
        raise FileExistsError("Output already exists; choose a fresh directory: {}".format(output_dir))
    images = sorted(
        path for path in dataset_dir.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
        and not any(part.startswith(".") for part in path.relative_to(dataset_dir).parts)
    )[::int(stride)]
    if max_samples is not None:
        images = images[:int(max_samples)]
    if not images:
        raise ValueError("No source images found in {}".format(dataset_dir))
    output_dir.mkdir(parents=True, exist_ok=False)
    (output_dir / "masks").mkdir()
    (output_dir / "previews").mkdir()
    rows = []
    for index, image_path in enumerate(images):
        image = _read_image(image_path)
        mask = propose_mask(image)
        mask_path = output_dir / "masks" / "sample_{:06d}.png".format(index)
        if not cv2.imwrite(str(mask_path), mask):
            raise OSError("Cannot write mask: {}".format(mask_path))
        _write_preview(output_dir, index, image, mask)
        rows.append({
            "image_path": _manifest_path(image_path, output_dir),
            "mask_path": _manifest_path(mask_path, output_dir),
            "status": "proposed",
        })
    manifest = output_dir / "manifest.csv"
    _write_manifest(manifest, rows)
    _write_gallery(manifest, rows)
    return manifest


def mark(manifest, index, status, mask=None):
    """Persist one user-requested review decision; never called by propose()."""
    manifest = Path(manifest).resolve()
    rows = _read_manifest(manifest)
    if status not in ("reviewed", "rejected"):
        raise ValueError("mark status must be reviewed or rejected")
    if int(index) != index or index < 0 or index >= len(rows):
        raise IndexError("Index is outside manifest data rows (zero-based)")
    index = int(index)
    row = dict(rows[index])
    if mask is not None:
        row["mask_path"] = _manifest_path(resolve_path(manifest, mask), manifest.parent)
    if status == "reviewed" or mask is not None:
        image, binary_mask = _validate_mask(
            resolve_path(manifest, row["image_path"]),
            resolve_path(manifest, row["mask_path"]),
        )
    row["status"] = status
    rows[index] = row
    _write_manifest(manifest, rows, replace=True)
    if (manifest.parent / "gallery.html").is_file():
        if status == "reviewed" or mask is not None:
            _write_preview(manifest.parent, index, image, binary_mask)
        _write_gallery(manifest, rows)
    return row


def summarize(manifest):
    rows = _read_manifest(manifest)
    counts = {status: 0 for status in STATUSES}
    counts["total"] = len(rows)
    for row in rows:
        counts[row["status"]] += 1
    return counts


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command")
    proposal = commands.add_parser("propose", help="Create unreviewed weak mask proposals")
    proposal.add_argument("--dataset-dir", required=True, type=Path)
    proposal.add_argument("--output-dir", required=True, type=Path)
    proposal.add_argument("--stride", type=int, default=1)
    proposal.add_argument("--max-samples", type=int)
    review = commands.add_parser("mark", help="Explicitly record one human review decision")
    review.add_argument("--manifest", required=True, type=Path)
    review.add_argument("--index", required=True, type=int, help="Zero-based CSV data-row index")
    review.add_argument("--status", required=True, choices=("reviewed", "rejected"))
    review.add_argument("--mask", type=Path, help="Replacement binary PNG, relative to CSV parent or absolute")
    summary = commands.add_parser("summary", help="Count proposed, reviewed, and rejected rows")
    summary.add_argument("--manifest", required=True, type=Path)
    args = parser.parse_args(argv)
    if not args.command:
        parser.error("choose propose, mark, or summary")
    try:
        if args.command == "propose":
            manifest = propose(args.dataset_dir, args.output_dir, args.stride, args.max_samples)
            print("Manifest: {}".format(manifest))
            print("Gallery: {}".format(manifest.parent / "gallery.html"))
        else:
            manifest = args.manifest
            if args.command == "mark":
                mark(manifest, args.index, args.status, args.mask)
                print("Saved explicit review: index {} -> {}".format(args.index, args.status))
        print(json.dumps(summarize(manifest), sort_keys=True))
    except (OSError, ValueError, IndexError) as error:
        parser.exit(2, "error: {}\n".format(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
