# Speedtrack model comparison implementation plan

Goal: build three comparable Speedtrack approaches, offline evaluation, selectable live inference, persistent per-run metrics, and a final notebook comparison cell. Smartcity is a later phase.

Architecture: PC-only training modules export ONNX plus versioned manifests. A Python 3.6-compatible runtime uses NumPy/OpenCV and lazy ONNX Runtime imports, never PyTorch. All approaches share the vehicle controller and benchmark protocol. Collection remains usable from the notebook without models.

## Global constraints

- Preserve the original dataset; filter MANUAL forward driving before label processing.
- Split by complete sessions; never silently fall back to random video frames.
- Approaches: compact PilotNet steering; ImageNet MobileNetV3-Small steering; MobileNetV3-Small lane-boundary segmentation plus geometry steering.
- Segmentation requires reviewed masks by default. The user explicitly authorized a weak-supervision candidate using proposed masks; retain status/provenance and never use proposals as IoU ground truth.
- Every export includes preprocessing, approach, model identity, input/output contracts and validation provenance.
- Runtime must parse as Python 3.6 and avoid importing training dependencies.
- Model switching and errors leave the car stopped; stale predictions cannot write after STOP.
- Software timings are callback-to-command measurements, not sensor-to-actuator latency.
- Lap/contact/intervention truth is operator-marked; unobserved values remain missing. Offline MAE and IoU require actual labels.
- Never commit datasets, recordings, checkpoints, credentials or downloaded weights. Each phase commit has a summary and description.

## Phase 0 — reproducible project and interfaces

- [x] Work on `main` per the user preference, retain separate phase commits and ignore local artifacts.
- [x] Define the model manifest and shared prediction contract in documentation.
- [x] Verify baseline notebook and dataset inventory without modifying the source data.
- [x] Commit the plan and contracts.

## Phase 1 — training, annotations, and offline benchmarks

Files: `training/data.py`, `training/models.py`, `training/train.py`, `training/evaluate.py`, `training/annotations.py`, `configs/`, `requirements-train.txt`, `tests/test_training*.py`.

- [x] Test forward/MANUAL filtering, disjoint session splits and small-data rejection before implementation.
- [x] Implement all three model factories; pretrained initialization is explicit and actual.
- [x] Implement training with checkpoint selection on validation and retain an untouched test split; the user runs full training.
- [x] Add binary lane-mask proposal/review workflow with explicit approval metadata.
- [x] Export ONNX with manifest and validate numerical agreement.
- [x] Implement per-model offline JSON/CSV with steering metrics; segmentation IoU only when reviewed masks exist.
- [x] Run CPU model/export smoke checks and commit the phase; full GPU training is delegated to the user.

## Phase 2 — Nano runtime and benchmark measurements

Files: `runtime/registry.py`, `runtime/predictor.py`, `runtime/geometry.py`, `runtime/benchmark.py`, `runtime/comparison.py`, `tests/test_runtime*.py`, `tests/test_benchmark*.py`.

- [x] Test manifest validation, model-specific preprocessing and segmentation geometry before implementation.
- [x] Implement `ModelRegistry(root).list_models()` and `.load(model_id)` with model hashes and runtime providers.
- [x] Implement `predict(frame_bgr)` returning steering, stage timings and optional lane confidence.
- [x] Implement benchmark begin/frame/event/finish, durable run metadata, frame CSV, event CSV and summary JSON.
- [x] Test missing operator truth, manual lap markers, finish idempotence and interrupted runs.
- [x] Add comparison loading and plots for 1–3 selected completed runs; show missing values explicitly.
- [x] Verify Python 3.6 syntax and no training imports, then commit.

## Phase 3 — live notebook and comparison cell

Files: `generate_notebook.py`, `live_inference.ipynb`, `runtime/controller.py`, `runtime/jetracer_fallback.py`, `tests/test_notebook.py`.

- [x] Preserve standalone MANUAL collection and existing raw recorder behavior.
- [x] Add safe model selection/loading, benchmark controls, operator events, settings and identity snapshots.
- [x] Guard motor writes using the state lock and a model generation token.
- [x] Finalize active runs on STOP, intervention, shutdown, model switch and inference errors.
- [x] Append a rerunnable visualization cell with run selection and clear explanations of each metric.
- [x] Execute dashboard smoke tests with fake hardware and real recording/benchmark files.
- [x] Commit notebook integration.

## Phase 4 — evidence, documentation, and Git delivery

Files: `README.md`, `docs/benchmark-protocol.md`, `docs/phase-status.md`.

- [x] Supply tested configs and exact train/export/evaluation commands for the user; do not run full dataset training per the latest instruction.
- [x] Clearly report segmentation annotation requirements and unavailable Jetson/track measurements.
- [x] Run full relevant tests, notebook/template parity, Python 3.6 runtime parsing and whitespace checks.
- [x] Review the whole change and fix important findings.
- [x] Commit usage instructions and verification evidence with summary and description; leave real accuracy/Nano/track results explicitly unavailable until the user runs them.
- [x] Keep the separate phase commits on main ready for GitHub; report the commit list and remaining hardware-only verification.
