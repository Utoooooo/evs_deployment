# EVS Stereo Tracking Pipeline — Developer Guide

A walk-through of `evs_stereo_sim_disparity.py` and the two algorithm modules it
drives, `bioroi.py` and `stereo_disparity.py`.

**What the pipeline produces:** for each 5 ms window, the target's

| output | comes from | available on |
|---|---|---|
| **pan, tilt** (deg) | CamA alone — bearing of the tracked pixel | 100% of TRACKING+GRACE windows |
| **depth** (m) | CamA↔CamB correspondence | only when CamB finds a match |

Pan/tilt and depth have *different availability*, by design. Bearing needs one
camera; range needs two. On the reference recording that's 3570 bearings and 583
depths out of 6170 windows.

---

## 1. File map

| file | role | depends on |
|---|---|---|
| `evs_stereo_sim_disparity.py` | **driver** — I/O, window loop, CamB epipolar search + follower, display, exports | both modules below |
| `bioroi.py` | **CamA algorithm** — ROI proposal, stable IDs, primary state machine, tracker | numpy only |
| `stereo_disparity.py` | **depth algorithm** — pan/tilt, registration, event matching, Kalman | numpy, `triangulator.py` |
| `triangulator.py` | calibration loading + `cv2.triangulatePoints` | cv2 |

`bioroi.py` is deliberately **numpy-only and self-contained** — it can be dropped
onto the Pi by itself. It has a built-in self-test: `python bioroi.py`.

### Related files, not used by this pipeline

- `evs_stereo_sim3.py` + `stereo_depth.py` — the **earlier** depth approach
  (triangulating ROI *centroids*). Kept for A/B comparison. Less precise; see §7.
- `evs_stereo_sim2.py`, `bioroi2.py`, `tracker_forward_ellipse*.py` — the legacy
  stack that `bioroi.py` replaced.
- `stereo_roi_disparity_plus2.py` — the offline analysis tool whose depth method
  `stereo_disparity.py` ports. Consumes *label files*, not live streams.

---

## 2. The window loop, end to end

Everything below happens once per `--window_ms` (default 5 ms).
Section markers in `main()` match these headings.

```
  CamA events ──► hot-pixel ──► BioROIPipeline ──► refractory ──► output NPZ
                                      │
                                      ├─► pan / tilt          (bearing)
                                      └─► reference (x,y,conf)
                                             │
                                             ▼
                                   epipolar line in CamB
                                             │
  CamB events ──► event pre-filter ──► BioROIProposer ──► ROI epipolar gate
                                             │
                                             ▼
                                    follower: score + match
                                             │
                                             ▼
                        DisparityDepthEstimator ──► depth
```

### Step 1 — CamA ROI + tracking (`bioroi.BioROIPipeline`)

```python
resA = pipe_A.process_window(xA1, yA1, tA1, pA1, t_start_us, t_end_us)
```

One call does proposal, ID assignment, the primary state machine and the tracker.
Returns a `PipelineResult` with `.rois`, `.primary_roi`, `.state`, `.track_state`,
`.feedback`, `.keep_mask`, `.primary_mask`, `.stats`.

**Watch:** empty windows are still passed in. That keeps GRACE dropout counting
and ROI ID expiry advancing. Skipping them (as sim2 did) freezes the state machine.

### Step 2 — the reference point

```python
refA = resA.reference()      # (x, y, confidence) or None
```

Tracker position if available, else the primary ROI centre at confidence 0, else
`None`. **During GRACE the tracker state is frozen but preserved**, so a reference
still comes out — this is what gives CamB a short coast across dropouts.

### Step 3 — epipolar line in CamB

```python
epi_line, source = choose_epipolar_line(F, ref_x, ref_y, direction, mode, y_offset)
```

`l = Fᵀ·[x,y,1]`, normalised so `a²+b²=1`, which makes `|a·x+b·y+c|` a **pixel
distance**. See §5.

### Step 4 — CamB narrowing

1. `filter_events_by_epipolar` — drop events >`--stereo_epi_event_gate_px` from the
   line. ~45× fewer events reach detection. Falls back to the full window if fewer
   than `--stereo_epi_event_min_events` survive.
2. `run_camb_roi_stage` — hot-pixel → `BioROIProposer` → refractory.
3. `filter_rois_by_epipolar` — drop ROIs whose *centre* is >`--stereo_epi_gate_px`
   from the line.

### Step 5 — follower match (`update_camb_follower`)

Scores surviving ROIs, lowest wins, accepted if ≤ `--stereo_match_score_max`:

```
score = 0.60·(epipolar_dist / gate)     how well it sits on the line
      + 0.25·(pred_dist / 120)          distance from predicted position
      + 0.15·(1 − n_events / max_ev)    prefer the busiest blob
```

`pred_dist` is *motion transfer*: last CamB match **+ CamA's displacement since the
previous window**.

**Watch:** on the reference recording **98.1% of matches had exactly one
candidate**. The epipolar gate does nearly all the work; the weights only matter in
the ~2% with real ambiguity. Tune `--stereo_epi_gate_px` and
`--stereo_arm_conf_min` first.

### Step 6 — pan / tilt / depth (`stereo_disparity.DisparityDepthEstimator`)

```python
sol = depth_est.update(uv_a, events_a, events_b, bbox_a, t_us)
```

Needs **event crops from both cameras**, not just centroids — that is the whole
point of this method. See §4.

---

## 3. `bioroi.py` — what's inside and how it's used

### Objects

| class | role |
|---|---|
| `BioROIProposer` | events → activity map → connected components → ROI rectangles |
| `ROIIDPool` | fixed pool of recycled IDs (`0..max_tracked_rois`) |
| `StableROITracker` | matches proposals to tracked ROIs by proximity, assigns stable IDs |
| `ForwardEllipseTracker` | single-target tracker on the primary ROI's events |
| `BioROIPipeline` | orchestrates all of the above + the primary state machine |

Configs nest: `BioROIConfig(roi=ROIConfig, tracker=TrackerConfig, pipeline=PipelineConfig)`.
The driver builds this in `build_bioroi_config(args)`.

**The driver also reuses `BioROIProposer` alone for CamB** — CamB needs proposals
only, no tracking and no state machine.

### ROI proposal

Bin events into an `--activity_bin`(8) px grid → threshold at `--min_activity`(8.0)
→ 8-connected components → rank by mass → keep top `--max_rois`.

- `--min_activity` is **the** detection-sensitivity knob.
- `--min_component_bins`(2) means a single pixel can never form a ROI — which is
  why the one stuck pixel on this rig produces no phantom detections.

### Stable IDs

`BioROIProposer` issues monotonically increasing IDs. `StableROITracker` maps them
onto a recycled pool by nearest-centre matching within `--roi_match_dist_px`(32).
An absent ROI keeps its ID for `--roi_ttl_windows`(3).

**Effect:** IDs stay in `0..19` instead of climbing into the thousands — 10
distinct IDs across a 6170-window run vs 6348 before.

### The primary state machine

```
TRACKING  primary found; tracker runs on its events
GRACE     primary missing; tracker FROZEN (not advanced) while the pipeline
          tries a spatial match, then a velocity-facilitated match,
          for up to --primary_dropout_grace_windows (5)
LOST      no primary; tracker cleared. Highest-mass proposal is adopted next.
```

**The single most important idea: the primary is held by POSITION, not by ID.**
Every window it looks for the proposal nearest the last known target position, so
IDs can churn underneath without disturbing the track. Once the tracker has a
confirmed position it becomes the anchor, being more accurate than a ROI centroid
for a fast target.

Release paths:
- **frame exit** — within `--frame_exit_margin_px`(64) of the border → release
  immediately *and* black out that spot for `--reacquire_blackout_windows`(6)
- **GRACE timeout** → release, **no** blackout (the target may reappear there)
- **stuck failsafe** → see below

Release and re-acquire can happen in the *same* window, so a handover costs no idle
window.

### Stuck-primary failsafe

A stale ROI that keeps being proposed would otherwise hold TRACKING forever with a
dead tracker. Fires when, for `--stuck_retarget_windows`(6) consecutive windows:

```
tracker not moving (≤ --stuck_speed_px_ms 0.03)
  AND (few events in primary (< --stuck_primary_min_events 12)
       OR weak lock (≤ --stuck_conf_max 0.35))
```

**Watch:** the confidence formula has a floor near 0.4 (an empty cluster scores
maximum "size" confidence), so `weak_lock` at 0.35 is nearly unreachable in
practice — **the failsafe rests almost entirely on `low_events`.** Bear that in
mind before tuning `--stuck_conf_max`.

### Tracker (`ForwardEllipseTracker`)

Per window: build a predictive **forward ellipse** from position+velocity → gate
events through it → segment the densest cluster → measure → reject impossible turns
→ EMA position, multi-point velocity → score confidence → ACQUIRING/LOCKED/
COASTING/LOST.

The ellipse is pushed forward along the velocity ray; its major axis grows with
predicted travel, the minor only with its square root — a fast target gets a long
narrow search corridor.

Key parameters:

| parameter | effect |
|---|---|
| `--alpha`(0.35) | position EMA. Lower = smoother, more lag. Lag ≈ `(1-α)/α · v·dt` |
| `--tracker_measurement_mode` | `centroid` or `forward_edge` (blends toward the leading edge) |
| `--tracker_velocity_mode` | `ols` \| `median` \| `finite_diff`, all px/µs |
| `--tracker_roi_jump_reset_px`(80) | ROI teleport → reset, assumed a different target |
| `--seed`(0) | **seeds the soft attention gate.** Unseeded, runs differ ~5% |

**Watch — `--seed` matters.** The attention gate randomly keeps a fraction of
events outside the ellipse (`attn_outside_weight`). Before this was seeded, two
identical runs gave 642 vs 612 stereo matches. Always fix the seed when comparing
tuning runs.

---

## 4. `stereo_disparity.py` — depth, and why it's built this way

### The problem it solves

The epipolar constraint pins the **perpendicular** offset to a few px but says
nothing about position **along** the line — and *position along the line is exactly
the disparity*. So depth error is dominated by the one direction the epipolar gate
does not constrain.

Measured: ROI-centroid correspondence needed a σ of ~4 px along the line. Event
matching achieves a **MAD of 1.00 px**. Raw depth jitter fell 2.64% → 1.50%.

### Stage 0 — pan / tilt (`PanTiltSolver`)

```python
pan  = atan2(x_n, 1)                    # azimuth, right positive
tilt = atan2(-y_n, hypot(x_n, 1))       # elevation, up positive
```

Pixel → undistort → normalised camera coords → angles. Uses **CamA's own
intrinsics**, which is `camera_b` in the calibration when `--stereo_epi_direction`
is `F_T`. Needs no CamB, so it is produced whenever CamA is tracking.

### Stage 1 — registration (`StereoRegistrar`)

1. coarse centroid shift `dx = mean(x_A) − mean(x_B)`, likewise `dy`
2. fine NCC residual over ±`--ncc_search_range_px`(20) on the coarse-aligned canvas
3. EMA with `--reg_shift_ema_alpha`(0.5) → `d_reg`

Accumulates `--reg_window_ms`(30) of history in an internal ring buffer, because a
live pipeline delivers only one short window at a time.

**Watch — the buffers are pushed as a synchronised PAIR only.** CamA has a target
on ~58% of windows, CamB on ~12%. Buffering them independently compares a long CamA
average against a sparse CamB sample; on a moving target that is a systematically
wrong disparity. Fixing this took valid depths 320 → 583 and out-of-range
rejections 265 → 1.

Sanity check: `dy_reg` measures **+12.87 px** here, matching the +13.5 px vertical
offset derived independently from the epipolar analysis.

### Stage 2 — event matching (`spatially_constrained_pairs`)

For each CamA event, predict its CamB position from `d_reg`, match **ON↔ON and
OFF↔OFF separately** within `--match_pixel_tol_px`(3) and `--pair_time_tol_ms`(8).
Each CamB event is consumed at most once, so a dense CamA cluster cannot collapse
onto one CamB event.

`robust_refine_from_pairs` then: band-filter around `d_reg` → median/MAD trim →
histogram (`--hist_bin_px` 0.5) → **parabolic sub-bin interpolation** of the peak.
That is where sub-pixel precision comes from.

**Watch — this is the performance hot spot.** It is a per-event Python loop:

| CamA events | 100 | 400 | 1000 | 3000 | 8000 |
|---|---|---|---|---|---|
| cost | 1.15 ms | 4.72 ms | 12.60 ms | 40.83 ms | 131.28 ms |

`--match_max_events_a`(400) stride-subsamples to bound the worst case, but at
reference-rig ROI densities (~36 pairs median) it changes nothing. **Vectorising
this is the main outstanding optimisation.**

### Stage 3 — depth + Kalman

```python
--depth_mode triangulate   # DEFAULT
--depth_mode rectified     # Z = fx·B/|d|
```

**Watch — this is the biggest trap in the whole pipeline.** `Z = fx·B/|d|` is only
valid on **rectified** images. `plus2` rectifies first (it carries cv2 remap maps);
this pipeline matches in **raw sensor coordinates**. Applied to raw pixels the
formula disagreed with triangulation by a **median factor of 2.43** (range
1.23–65.7): raw `|dx|` was 40 px where the true disparity was 100 px. So the
default rebuilds the CamB point from the refined disparity and triangulates
properly — you keep event-level precision *and* correct geometry.

`DepthKalmanFilter` is constant-acceleration on `[Z, vZ, aZ]` (Singer model), with
measurement noise derived from the pair MAD, which makes it range-adaptive:

```
σ_Z = Z² · MAD / (fx · B)
```

Decision policy, in order: `event_match` → `reg_direct` → `coast` → `blank_no_prior`,
with an adaptive jump clamp (a disparity step implying a range rate beyond
`--max_depth_rate_m_s` is not physical).

**Watch:** `depth_est.reset()` must be called on target handover. The driver does
this when `primary_roi_id` changes or the pipeline goes LOST — otherwise the filter
blends the ranges of two different objects.

---

## 5. Epipolar geometry — the gotchas

**`--stereo_epi_direction` does double duty.** `F_T` means CamA is the
calibration's `camera_b`. That single fact decides *both* the line orientation
*and* the camera order for triangulation, so it is derived once rather than
exposed as two flags that could disagree. Getting the order wrong does **not** fail
loudly — it still returns positive depth ~66% of the time at plausible metres.

Verified on this rig: `F_T` → 746 matches, `F` → 27.

**Normalisation is what makes the gates meaningful.** Dividing `l` by `√(a²+b²)`
forces `a²+b²=1`, so `|a·x+b·y+c|` is a true perpendicular pixel distance. Without
it, `--stereo_epi_gate_px 10` would compare against arbitrary units.

**On-line/off-line is a tolerance band, not a test.** A line has zero width; in a
real window the closest event was 0.018 px away and *none* were at exactly 0.
`gate_px = 8` means ±8, a 16 px corridor. Binary at the event stage; at the ROI
stage it is a hard reject followed by *continuous* weighting inside the score.

**`--stereo_epi_mode horizontal` needs `--stereo_epi_y_offset`.** A flat band at
the CamA target height ignores a real vertical offset. On this rig, offset 0 gives
**16** usable depths; offset −13.4 gives **673**. Measure the offset as the median
of `y_CamB − y_CamA` from a `fundamental`-mode run.

---

## 6. Parameters that actually matter

Ordered by how much they move the result.

| parameter | default | why it matters |
|---|---|---|
| `--min_activity` | 8.0 | primary detection sensitivity; drives everything downstream |
| `--stereo_epi_gate_px` | 8.0 | the epipolar gate does ~all the matching work |
| `--stereo_arm_conf_min` | 0.40 | below this CamB never runs — controls depth coverage |
| `--stereo_epi_y_offset` | 0.0 | **mandatory** in horizontal mode |
| `--depth_mode` | triangulate | wrong choice = 2.4× depth error |
| `--seed` | 0 | reproducibility; unseeded runs vary ~5% |
| `--primary_dropout_grace_windows` | 5 | how long a dropout is tolerated before re-acquiring |
| `--roi_match_dist_px` | 32.0 | how far the target may move between windows |
| `--alpha` | 0.35 | tracker smoothness vs lag |
| `--process_noise_accel` | 2.0 | depth filter responsiveness vs smoothness |

### Known no-ops / misleading names

- `--stereo_hold_windows` — set and decremented, **never read**. No effect.
- `--stereo_pred_gate_px` — despite the name, **not a gate**; only normalises the
  distance term. Accepted matches have reached `pred_dist` of 509 px against a
  nominal 120.
- `--hot_pixel` — off by default. On this rig it cost ~90% of the CamA budget to
  remove **one** stuck pixel (0.09% of events), with an identical ROI count either
  way.

---

## 7. Performance

Measured on the reference recording (desktop, not the Pi — treat *ratios* as
transferable, not absolutes).

```
CamA total          0.26 ms mean   (hot-pixel OFF)
  ROI proposal      0.22 ms
  tracker           0.08 ms
CamB                0.08 ms mean
depth (when run)    ~1-2 ms, on ~10% of windows   <-- the tail risk
```

With hot-pixel rejection **on**, CamA was 3.27 ms mean and 89.8% of that was the
hot-pixel filter alone — a `np.bincount(..., minlength=921600)` allocation per
window per camera, to tally ~9,600 events. Turning it off gave an 8× speedup with
an *identical* ROI count.

**The remaining risk is the event matcher** (§4, Stage 2). Mean cost is fine; the
~10% of windows that compute depth cost 1–2 ms extra and push p95 toward the 5 ms
budget.

---

## 8. Reading the output

`<prefix>_solution.json` is the product:

```json
{
  "window_idx": 1234, "t_us": 6172500,
  "pan_deg": 2.1413, "tilt_deg": -0.8712, "bearing_valid": true,
  "depth_valid": true, "depth_m": 13.06, "depth_kf_m": 13.02,
  "depth_std_m": 0.31, "vz_m_s": -1.85,
  "source": "event_match",
  "disparity_px": -61.7, "d_reg_px": -61.5, "dy_reg_px": 12.87,
  "d_mad_px": 1.0, "n_pairs": 36, "ncc_score": 0.30, "clamped": false
}
```

Diagnostic reading order when depth looks wrong:

1. `source` — `event_match` is good; lots of `reg_direct` means matching is failing
2. `n_pairs` — below `--match_min_pairs`(12) the refined value is discarded
3. `d_mad_px` — the achieved precision. ~1 px is healthy; several px means the
   correspondence is poor
4. `dy_reg_px` — should be stable and near your rig's true vertical offset. Drifting
   means registration is losing lock
5. `clamped` — frequent clamping means the jump limiter is fighting the data

Console summary:

```
[Solution] bearing=3570 (57.9% of windows, 100.0% of TRACKING+GRACE)
           depth=583 (9.4% of windows)
           sources={'blank_no_prior': 4824, 'coast': 761, 'event_match': 516, ...}
```

`bearing` at 100% of TRACKING+GRACE is the healthy signal — pan/tilt should never
be missing while CamA has a target.

---

## 9. Quick reference

```bash
# typical run
python evs_stereo_sim_disparity.py \
    --input_A rec_..._cam1_synced.npz --input_B rec_..._cam0_synced.npz \
    --calibration calibration_....json --output_prefix disparity \
    --show_display --show_stats --stereo_epi_direction F_T \
    --stereo_epi_event_gate_px 8 --stereo_epi_gate_px 10 \
    --stereo_epi_event_min_events 120

python bioroi.py          # self-test: synthetic target, asserts lock + accuracy
```

Display keys: `space` pause · `+`/`-` speed · `q` quit.
CamA overlay: green `TRACKING` · amber `GRACE n/5` (ghosted, frozen) · red `LOST`.

Full argument reference lives in the head docstring of
`evs_stereo_sim_disparity.py` (all 92 arguments, grouped by stage).
