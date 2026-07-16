# SubCam firmware quality-screen: implementation spec (for Craig)

**Purpose:** port the DesktopML "quality screen" (five standard image-quality metrics)
into the SubCam CM4 firmware as an **optional, on-device quality-control layer**, so a
deployment can score its own footage for brightness, water clarity, lens obstruction,
camera framing and focus without waiting to get back to the desktop app.

**Canonical source of truth:** `scripts/quality_screen/screen_video.py` +
`config.QUALITY_SCREEN` in the DesktopML repo. If anything below is ambiguous, that code
is the reference implementation. Keep the firmware output byte-compatible with its JSON
so device verdicts and desktop verdicts are identical and comparable.

---

## 1. What it does (behaviour contract)

- Computes **5 metrics per frame**, on a downscaled copy of the frame.
- Samples a set of frames (not every frame), takes the **median** of each metric across
  the sample (robust to a passing fish / transient silt cloud).
- Turns each median into a per-filter tier **PASS / REVIEW / CUT** by comparing to two
  thresholds ("dials").
- Overall verdict = the **worst** of the five tiers.
- **It never deletes or blocks footage.** It writes a verdict; the operator (or a
  firmware policy Craig defines) decides what to do with it.
- **Two of the five filters (turbidity, obscuration) are weak and are CAPPED AT REVIEW.**
  They may flag a clip but must **never** be allowed to force a CUT on their own. This is
  a hard requirement, not a tuning choice (see §4).

---

## 2. Where it should run in the capture pipeline (CM4-specific)

**Do NOT replicate the desktop approach of opening the finished .mp4 and random-seeking
to 30 frames.** On the CM4 that random-seek over H.264 is the expensive part and will
dominate everything. Instead:

**Recommended: live frame tap during capture.**
- Tap the camera stream while recording. Once every ~2 seconds of footage, pull one frame
  and run the 5 metrics on it. Accumulate the per-metric values in memory.
- At end of clip (or on a rolling window), take the median of each accumulated metric,
  apply thresholds, write the verdict sidecar.
- This gives the same statistics as the desktop (median of ~30 evenly-spaced frames for a
  ~60 s clip) with **zero decode/seek cost**, because you never re-read the file.

**Big CM4-native optimisation: use the ISP low-res stream.**
- `rpicam`/libcamera already produces a **lores YUV420 stream** in parallel with the main
  recording, for free from the ISP. Its **Y plane IS the grayscale frame** we need, and
  it is already downscaled. That eliminates both the `resize` and the `cvtColor` steps
  (the two "free" stages) and, more importantly, means the metric math runs on a small
  buffer you already have in hand.
- Four of the five metrics (light, obscuration, coverage, focus) need **only the Y/gray
  plane**. Only turbidity needs colour (G and B channels). Since turbidity is a weak,
  REVIEW-capped filter anyway, you can compute it from the main stream occasionally, or
  approximate/skip it, without hurting the gating that matters.

**Optional firmware-only feature the desktop can't do: early-abort.**
- Because it runs live, the firmware can detect a hopeless deployment in the first minute
  (e.g. lens fully dark/obscured, or pitch black) and raise a flag / shorten the clip /
  save power, instead of recording hours of unusable footage. Purely optional, but it's
  the main reason to do this on-device at all.

---

## 3. The five metrics (exact algorithm)

All operate on one analysis frame. Prepare once per sampled frame:
- `bgr` = frame downscaled so width = `analysis_width` (960). (Or the lores stream.)
- `gray` = grayscale of `bgr` (8-bit). (Or the lores Y plane directly.)
- `h, w` = analysis frame height, width.

### F1 — Low light (STRONG, full CUT power)
```
luminance = mean(gray)            # 0..255
```

### F2 — Turbidity / dark-channel veil (WEAK, REVIEW-capped)
```
B = bgr[:,:,0] as float
G = bgr[:,:,1] as float
veil = mean( min(B, G) ) / 255.0   # 0..1, high = turbid backscatter
```
(Red channel is deliberately excluded: it is absorbed underwater.)

### F3 — Obscuration / near-lens block (WEAK, REVIEW-capped)
Grid the **bottom half** of the frame into square cells and count cells that are both
dark and flat (a weed/rock/fouling lump against the lens):
```
roi_y0 = round(h * (1 - roi_bottom_frac))     # top of ROI = mid-frame
p = obsc_cell_px                               # 48 px on the 960-wide frame
n_blocked = n_total = 0
for y in range(roi_y0, h-p+1, p):
    for x in range(0, w-p+1, p):
        cell = gray[y:y+p, x:x+p]
        n_total += 1
        if mean(cell) < obsc_dark_max and std(cell) < obsc_flat_max:
            n_blocked += 1
obscured_frac = n_blocked / n_total            # 0..1
```

### F4 — Seabed coverage / framing (STRONG on representative data, full CUT power)
Find how much of the frame height is textured seabed vs open water column, using a per-row
image-structure profile (Sobel gradient magnitude, row-averaged):
```
gray_f = gray as float
gx = Sobel(gray_f, dx=1, dy=0, ksize=3)
gy = Sobel(gray_f, dx=0, dy=1, ksize=3)
prof = row_mean( magnitude(gx, gy) )           # length h
prof = boxblur(prof, k) with k = odd(max(3, h*0.05))   # vertical smoothing

water_base = median( prof[0 : h*0.25] )        # smooth water column near the top
peak       = max( prof[h*0.4 : ] )             # textured seabed lower down

if peak < seabed_struct_floor:      coverage = 0.0     # no seabed anywhere
elif peak <= water_base * 1.15:     coverage = 1.0     # textured top-to-bottom
else:
    thresh   = water_base + seabed_band_frac * (peak - water_base)
    coverage = fraction of rows where prof >= thresh    # 0..1
```

### F5 — In focus (STRONG, full CUT power)
Median variance-of-Laplacian over patches of the seabed region. **Median, not mean/max**,
so one sharp object (e.g. a white scale bar) can't mask a blurred seabed:
```
y0 = seabed_top_row if valid else round(h * (1 - roi_bottom_frac))
p  = focus_cell_px                              # 64 px
vols = []
for y in range(y0, h-p+1, p):
    for x in range(0, w-p+1, p):
        vols.append( variance( Laplacian(gray[y:y+p, x:x+p]) ) )
in_focus = median(vols)   # higher = sharper
```

---

## 4. Aggregation, tiering, and the REVIEW cap

**Per clip:** median of each metric across all sampled frames.

**Per-filter tier** from two dials (`_tier` in the source):
```
higher_is_better (light, coverage, focus):
    PASS if value >= pass_line ; CUT if value < cut_line ; else REVIEW
lower_is_better (turbidity veil, obscuration):
    PASS if value <= pass_line ; CUT if value > cut_line ; else REVIEW
```

**The cap (mandatory):** turbidity and obscuration are the two filters that did NOT
validate against either a 30-frame human calibration or an independent Gemini cross-check
(they don't track perceived clarity/obstruction). So after computing their raw tier,
**demote any CUT to REVIEW** for those two before combining:
```
if filter in {turbidity, obscuration} and tier == CUT: tier = REVIEW
```

**Overall verdict** = worst tier across all five (CUT > REVIEW > PASS). Because of the cap,
a clip can only be CUT overall on the strength of light, coverage, or focus.

---

## 5. Config / thresholds (exact values, all user-tunable dials)

These are the shipped defaults. Light and focus are **fitted** values from calibration;
the rest are engineering defaults. Expose them as firmware config so they can be tuned per
deployment site (the fitted values are from a single site's data and may need adjusting).

| Param | Value | Meaning |
|---|---|---|
| `n_frames` | 30 | frames sampled per clip (live: ~1 every 2 s) |
| `skip_start_sec` | 3.0 | ignore first N s (settling) |
| `skip_end_sec` | 3.0 | ignore last N s (retrieval) |
| `analysis_width` | 960 | downscale width before analysis |
| `roi_bottom_frac` | 0.5 | obscuration/focus ROI = bottom half |
| `light_pass` | 106.8268 | luminance >= PASS |
| `light_cut` | 25.0 | luminance < CUT |
| `veil_pass` | 0.35 | veil <= PASS (clear) |
| `veil_cut` | 0.50 | veil > CUT (turbid) *[capped to REVIEW]* |
| `obsc_cell_px` | 48 | obscuration cell size (px, on 960-wide frame) |
| `obsc_dark_max` | 55 | cell mean brightness below this = dark |
| `obsc_flat_max` | 6.0 | cell std below this = flat |
| `obsc_pass` | 0.20 | obscured frac <= PASS |
| `obsc_cut` | 0.40 | obscured frac > CUT *[capped to REVIEW]* |
| `seabed_band_frac` | 0.25 | structure threshold frac water->seabed |
| `seabed_struct_floor` | 1.2 | min row structure to see any seabed |
| `coverage_pass` | 0.45 | coverage >= PASS |
| `coverage_cut` | 0.25 | coverage < CUT |
| `focus_cell_px` | 64 | focus patch size (px) |
| `focus_pass` | 30.599 | median VoL >= PASS |
| `focus_cut` | 5.782 | median VoL < CUT |

Note: `obsc_cell_px` and `focus_cell_px` are specified on the **960-wide** analysis frame.
If the firmware uses a different analysis width (e.g. the lores stream size), scale these
cell sizes proportionally so the grid geometry is unchanged.

---

## 6. Output contract (match the desktop JSON)

Write one sidecar per clip, e.g. `<clip>_quality_screen.json`, with these fields (same
keys/rounding as the desktop `screen_video.py` record so both sides read the same file):
```json
{
  "video": "<clip filename>",
  "stem": "<clip stem>",
  "screened_at": "<iso8601 UTC>",
  "frames_sampled": 30,
  "fps": 25.0,
  "total_frames": 1500,
  "roi_bottom_frac": 0.5,
  "metrics": {
    "luminance": 0.0, "veil": 0.0, "contrast": 0.0,
    "obscured_frac": 0.0, "seabed_coverage": 0.0, "in_focus": 0.0
  },
  "frames_pass_frac": 0.0,
  "light": "PASS", "turbidity": "PASS", "obscuration": "PASS",
  "coverage": "PASS", "focus": "PASS",
  "verdict": "PASS",
  "method": "light=mean-luminance; turbidity=dark-channel-veil(min-G-B); obscuration=dark+flat-cell-fraction(bottom-half); coverage=seabed-textured-row-fraction; focus=median-variance-of-Laplacian(seabed-region)"
}
```
`contrast` = `std(gray)` is a secondary reported number only (not gated). Include it if
cheap; it can be dropped on-device to save time (see budget).

---

## 7. Performance budget

Measured per-frame on a desktop (Ryzen 7 8745HS, OpenCV 4.10, 960x540 analysis frame),
then scaled to a CM4 (BCM2711, 4x Cortex-A72 @ 1.5 GHz, NEON, no AVX). **CM4 numbers are
an estimate (~10-15x the desktop), not measured on real hardware.**

| Stage | Desktop ms/frame | CM4 est. ms/frame |
|---|---:|---:|
| resize + gray (FREE if lores stream used) | 0.37 | ~4-5 (≈0 via lores) |
| F1 low light | 0.26 | ~3 |
| F2 turbidity | 1.52 | ~18-23 |
| contrast (secondary, droppable) | 1.68 | ~20 |
| F3 obscuration | 0.45 | ~5 |
| F4 seabed coverage | 2.37 | ~28-36 |
| F5 in focus | 1.51 | ~18-23 |
| **all 5, per frame** | **~8.9** | **~100-135 (1 core)** |

- Per clip (30 sampled frames, compute only): ~0.27 s desktop; **~3-4 s CM4** on one core,
  and **it overlaps with recording** if done live, so the wall-clock cost to the operator
  is effectively zero.
- Levers if the CM4 budget is tight: use the **lores Y plane** (kills resize+gray, and
  makes 4 of 5 filters run on a buffer you already have), **drop `contrast`** (saves the
  single biggest non-gating line), lower the analysis width (cost falls ~quadratically),
  and/or lower `n_frames`. Turbidity is the most expensive gated filter and is only a
  REVIEW nudge, so it's the first candidate to run at reduced cadence.

---

## 8. Dependencies / port options

The reference uses **OpenCV + NumPy**. Two firmware routes:
1. **Python + OpenCV on the CM4** (fastest to get correct): the algorithm ports almost
   verbatim from `screen_video.py`. OpenCV ARM builds use NEON. Simplest if the firmware
   already has a Python layer.
2. **C++ with OpenCV** (or hand-written NEON): the ops needed are `resize`, `cvtColor`,
   `Sobel`, `Laplacian`, `min`, `mean`, `std`, `median` — all in OpenCV's C++ API. Only
   the two small grid loops (obscuration, focus) are hand-written; everything else is a
   library call. Use this if the firmware is C++ and you want no Python runtime.

Either way, validate the port against the desktop by screening the same handful of clips
on both and diffing the `metrics` block (should match to ~3 decimal places; small
differences from a different resize/interpolation are acceptable if the verdicts agree).

---

## 9. Decisions for Craig to confirm

1. **Trigger:** always-on QC, or an operator-set flag per deployment? (Spec assumes
   optional/off by default.)
2. **Live tap vs post-clip:** recommend live tap on the lores stream (§2). Confirm the
   firmware can subscribe to the lores stream while recording the main stream.
3. **What a verdict does:** flag-only (write sidecar, keep footage) vs act (early-abort,
   downsample, or tag the clip)? Spec's hard rule is that it must never delete on its own,
   and turbidity/obscuration must never drive a CUT.
4. **Thresholds per site:** ship the desktop defaults, but expose all dials in firmware
   config. The fitted light/focus values are from one site's calibration and may need
   per-deployment tuning.
5. **Turbidity colour source:** compute veil from the main stream occasionally, or skip on
   the lores-only path? (It's REVIEW-capped, so low stakes either way.)
6. **Clock/UTC:** `screened_at` should be UTC ISO8601; confirm the CM4 has a synced clock
   (relevant to the known ~2 s/day RTC drift noted elsewhere) or stamp against video time.

---

## 10. What is deliberately NOT in scope

- **Diffuse lens fouling** (a semi-transparent film) is not a filter. A temporal detector
  was tried and rejected (on a fixed camera, fouling vs smooth clean sand vs defocus are
  not separable by simple image stats). Fouling-induced softness is caught by the in-focus
  filter instead. Don't try to add a fouling filter without a learned classifier.
- **Species/organism detection** is a separate, later pipeline stage (Modal cloud), not
  this screen. This layer only answers "is the footage worth keeping/processing?".
