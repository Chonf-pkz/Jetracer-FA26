# Review white lane-boundary masks

The steering dataset contains images and human steering labels, but no reviewed
segmentation masks. Segmentation training therefore needs a separate annotation
step. The commands below run on the training computer with Python, NumPy, and
OpenCV; they do not import PyTorch. Run them from the project root.

## 1. Create a small proposal batch

```powershell
python -m training.annotations propose --dataset-dir "E:\CODE\Personal\JetRacer\FA26\Jetracer-FA26\dataset\track_lane_dataset\dataset_steering" --output-dir annotations/proposals/batch_001 --stride 20 --max-samples 120
```

`--stride` selects every Nth image from sorted image paths. `--max-samples` limits
the selected batch; omit it to process all selected images. Hidden directories
are excluded. Use a fresh output directory for every batch: existing output
directories are refused. The output must be outside the source dataset, and source
images are never changed.

The batch contains:

- `manifest.csv`: image path, mask path, and review status for each sample.
- `masks/sample_000000.png`: full-resolution binary mask proposals.
- `previews/`: small images showing the original frame beside a red mask overlay.
- `gallery.html`: a local contact sheet with zero-based sample indices and status.

The proposal threshold selects bright, low-saturation pixels using HSV. It zeros
the top 32% of each frame as a best-effort room exclusion. This is a starting point
for annotation. Thin reflections, white room objects, glare, gaps, and shadows can
still produce errors. Every generated row starts as `proposed` and is excluded
from reviewed-label training. The explicit weak-supervision option below may
consume proposals without changing their review status.

## 2. Inspect and correct each mask

Open `gallery.html` in a local browser. The left half of each preview is the raw
image; the right half overlays the proposed mask in red. The mask link opens the
original-resolution PNG. Viewing the gallery never approves an annotation.

For this task, white pixels identify **all visible white lane-boundary paint**.
Black pixels identify the background. Do not fill the drivable road interior,
select only a centerline, or treat bright reflections as lane paint. Correct
missing boundary sections and remove unrelated white objects.

Use an image editor to correct the mask, then save a single-channel, 8-bit PNG at
exactly the raw image width and height, containing only `0` and `255`. Disable
antialiasing and soft brushes. Store corrected masks outside the source dataset.
A frame with no visible boundary may correctly have an all-black reviewed mask.

## 3. Explicitly record a human decision

Only run `mark` after a person has reviewed that particular image and mask.
`--index` is the zero-based data-row index shown in the gallery, excluding the CSV
header. Each invocation updates one row. There is no bulk approval command.

Accept the current mask after inspection:

```powershell
python -m training.annotations mark --manifest annotations/proposals/batch_001/manifest.csv --index 0 --status reviewed
```

Accept a corrected replacement mask:

```powershell
python -m training.annotations mark --manifest annotations/proposals/batch_001/manifest.csv --index 1 --status reviewed --mask corrected/sample_000001.png
```

The `--mask` path is relative to the **manifest's directory**, so that example uses
`annotations/proposals/batch_001/corrected/sample_000001.png`. An absolute path also
works. Reviewed masks are checked for raw image dimensions, grayscale shape,
8-bit type, and binary values before saving the decision. These checks validate
the file format; the human review supplies the semantic judgment.

Reject a frame that cannot provide a useful annotation:

```powershell
python -m training.annotations mark --manifest annotations/proposals/batch_001/manifest.csv --index 2 --status rejected
```

Refresh the gallery after marking a row. Its preview is refreshed when a reviewed
or replacement mask is supplied. Decisions can be corrected by explicitly
running `mark` again for the same index.

## 4. Check readiness for training

```powershell
python -m training.annotations summary --manifest annotations/proposals/batch_001/manifest.csv
```

The summary reports `total`, `proposed`, `reviewed`, and `rejected` counts. A
proposal-only batch has `reviewed: 0` and cannot supply reviewed ground truth.
Review representative straight sections, bends, lighting conditions,
boundary positions, and difficult reflections before training. Separate training
and validation by recording session to avoid near-duplicate frame leakage.

The CSV contract is:

```csv
image_path,mask_path,status
../../../../dataset/session_001/images/frame_000000.jpg,masks/sample_000000.png,proposed
```

Both path fields may be absolute or relative to the CSV parent. Cross-drive image
paths on Windows are absolute. Preserve the referenced images and masks when
moving a manifest. Valid statuses are `proposed`, `reviewed`, and `rejected`;
reviewed-label training consumes only `reviewed` rows. Keep the manifest with the
training artifacts so mask provenance and excluded proposals remain inspectable.

## 5. Explicit weak-supervision experiment

For the requested third candidate, generate all proposals in a fresh directory:

```powershell
python -m training.annotations propose --dataset-dir $datasetDir --output-dir annotations/proposals/weak_all --stride 1
```

Then use `configs/lane_segmentation_weak.json` with `training.train`. That config
explicitly enables `allow_proposed_masks`. The checkpoint and ONNX manifest record
`supervision: weak_proposed_masks`, review-status counts, PNG hashes, and the
limitation that validation loss measures fit to generated proposals. CSV rows
remain `proposed`; rejected rows are never admitted. The model picker labels the
export as weak supervision.

Offline steering error can still be measured against the held-out human steering
CSV, with prediction coverage and lane-geometry failures reported alongside MAE.
Proposals never supply segmentation IoU ground truth; IoU remains unknown until
reviewed masks exist in the evaluated session. Do not interpret agreement with
the HSV heuristic as evidence of accurate lane boundaries.
