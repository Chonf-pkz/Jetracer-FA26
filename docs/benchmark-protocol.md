# Speedtrack benchmark protocol

## Fixed conditions

Use the same session split for all offline candidates. Select checkpoints using
validation; do not choose hyperparameters using the held-out test session.
Warm up each loaded model in AUTO with maximum throttle zero before starting
the timed run, so initialization is not mistaken for steady-state performance.
For live comparisons retain track/direction, camera mounting, controller settings,
throttle limits, lighting and battery conditions where practical. Record a changed
condition in the track label or a separate run; do not silently compare it as equal.

PilotNet and MobileNet regress the human steering command. Segmentation predicts
binary boundary pixels and derives a normalized steering request from paired
boundaries in image rows; it does not implement a calibrated metric-space path
planner. All three requests pass through the same adaptive drive controller.

## Start, mark, finish

Start one run per selected model at the start/finish line. Starting inserts the
initial lap marker. Each subsequent lap button press completes one lap. If the
operator observation checkbox is enabled, contact/intervention markers determine
clean laps. The checkbox represents a complete operator log, not camera-detected
ground truth. With observation disabled, lap/contact/intervention summaries remain
unknown, even if isolated manual events were recorded.

Finish stops the vehicle. STOP, model change, manual takeover, camera/inference
errors, watchdog and shutdown finish with explicit reasons. Manual takeover or
the intervention button records an intervention. Incomplete files after a process
or storage failure are not presented as a completed run.

Model loading clears the active runtime until the new model validates and keeps
throttle at zero. A monotonically increasing generation invalidates old callbacks,
including callbacks from a dashboard rerun. The control lock excludes disk I/O;
STOP can neutralize motors while CSV flushing is blocked. A watchdog stops AUTO
without a fresh command for 0.5 seconds and rechecks freshness before acting.

## Measurement meanings

| Metric | Source and scope |
|---|---|
| preprocess/inference/postprocess/total milliseconds | Monotonic clocks around the model adapter |
| callback-to-command milliseconds | Camera callback receipt to motor command; not exposure-to-actuator latency |
| effective FPS | Intervals between processed AUTO frame records; not dataset-save FPS |
| steering jitter | Mean absolute change between consecutive normalized applied commands; compare at similar frame rates |
| safety-stop proportion | Fraction of recorded AUTO frames with controller safety-stop set; not time spent in STOP mode |
| lap time / contacts / interventions / clean laps | Operator markers; unknown without observation |
| offline MAE / RMSE | Human CSV steering labels in the evaluated partition |
| segmentation prediction coverage | Fraction of eligible frames with a valid geometry-derived steering prediction |
| foreground IoU | Reviewed binary boundary masks only; never generated proposals |

Live summaries use the latest 1,024 frames for timing quantiles/FPS/jitter, with
all-run frame and safety-stop counters. Final summaries stream over all saved
rows: exact timing quantiles up to 8,192 values and a deterministic bounded
reservoir above that count. The summary identifies the quantile method.

No encoder is supplied: throttle is not measured speed. No unlabeled live frame
provides expert steering truth: live MAE is not invented. CPU measurements on PC
or registered provider names do not establish Nano latency or per-node GPU use.

## Weak segmentation

The weak config explicitly admits proposed HSV masks while keeping their status
unchanged. Export provenance includes weak supervision, proposal counts, annotation
CSV SHA256 and consumed mask PNG SHA256 values. Validation loss for this model
measures agreement with the heuristic labels, not reviewed lane accuracy.

Evaluate geometry steering against every eligible held-out human frame. Frames
without a valid lane are failures, not removed from coverage. Steering MAE is
reported on successful predictions and must always be read beside coverage and
failure counts. A low error with low coverage cannot establish a better driver.

## Comparison and provenance

Run metadata snapshots the full manifest, ONNX SHA256, canonical manifest SHA256,
registered providers, effective throttle/controller limits and observation flag.
Controls are frozen during the run. The final notebook cell compares 1–3 selected
completed runs; it displays missing values, config/provider mismatches and changed
contracts/weights under the same model ID. Different architectures intentionally
have different input contracts and are not rejected for that fact alone.

The comparison does not fabricate an aggregate winner. Assess completion and lane
contacts before lap time. Repeat runs rather than declare a winner from one lap.
