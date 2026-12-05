# K2 Plus Open-Source Nozzle-Camera Optical Calibration (`k2vision`)

100% open-source, pure-Rust optical calibration pipeline for the Creality K2 Plus
(`F008`) toolhead nozzle camera — replacing Creality's closed `master-server` +
`yolo_attention` + `EMdetection` + `cam_sub_app` stack with a single static
ARMv7 musl helper binary (`k2vision`) and a Klipper extra (`k2_nozzle_cam.py`).

Zero Creality daemons, zero cloud telemetry, zero OpenCV/NCNN C++ dependencies.

---

## 1. Verified Hardware (`192.168.1.146`, K2 Plus `F008`)

Live-probed directly on the printer:

| Property | Value |
| --- | --- |
| **Power control** | SoC `PF2` = `/sys/class/gpio/gpio162` (active-low: `0` = ON, `1` = OFF) |
| **USB hub port** | Internal EHCI hub port `1-1.2` (`usb-sunxi-ehci-1.2`) |
| **USB VID:PID / Product** | `32e6:9221` — `XWF-1080p6 Camera` |
| **Kernel driver** | Standard Linux `uvcvideo` |
| **Device symlink** | `/dev/v4l/by-id/sub-video*` (created by `/etc/hotplug.d/usb/60-v4l`) |
| **Capture formats** | Discrete `MJPG`: `1600×1200`, `1280×720`, `800×600`, `640×480`, `640×360` @ `5 fps` |
| **Nominal stock offset** | `dx ≈ 0 mm`, `dy ≈ +21 mm`, capture Z ≈ `3–5 mm` (to be exact-calibrated live in Phase 1) |

*(Distinct from the chamber camera `1d6c:0103 CREALITY CAM` on `3-1:1.0` →
`/dev/v4l/by-id/main-video0` H.264 stream owned by `k2cam`.)*

---

## 2. Why Pure-Rust Classical CV (Not Black-Box Neural Nets)

1. **Resolution advantage:** At `1600×1200` over a ~`15–25 mm` field of view
   (`~65–100 px/mm`, i.e., **10–15 µm/px**), a `0.42 mm` extrusion line spans
   ~`30–40 px` — plenty of resolution for sub-pixel edge and geometry fitting.
2. **Material & plate independence:** Using local illumination flattening +
   luminance/chroma contrast against the local bed background works across PLA,
   PETG, ABS, ASA, TPU, matte/glossy, and light/dark filaments (stock
   `EMdetection` is restricted to PLA).
3. **Self-calibrating scale:** Known pattern spacing (chevron leg length or
   parallel-line pitch) provides an in-frame `px/mm` ruler, eliminating
   sensitivity to small Z focus variations.
4. **Transparent diagnostics & confidence gating:** Every run writes an
   annotated summary PNG (viewable directly in Mainsail) showing fitted legs,
   measured widths, and per-candidate score curves. Low-confidence runs refuse
   to overwrite `hark_cfs_slots.json`.
5. **Static ARMv7 musl footprint:** Cross-compiled declaratively via Nix + `zig cc`
   (`armv7-unknown-linux-musleabihf`) using only `libc`, `serde`, `serde_json`,
   `zune-jpeg`, and `png` — zero dynamic shared library dependencies.

---

## 3. `k2vision` CLI & Subcommands

All subcommands emit structured JSON to `stdout` (matching `k2pa` and `k2busd`)
and return non-zero only on hard I/O or usage errors (low-confidence analyses
return exit `0` with `"ok": false` and `"reason"` so Klipper macros can handle
them cleanly).

### 3.1 `k2vision capture`
Powers on `gpio162` (with RAII `Drop` guaranteeing power-off on exit/error
unless `--keep-power` is requested during a multi-shot scan), waits for
`/dev/v4l/by-id/sub-video*`, opens V4L2 `MJPG` at `1600×1200`, discards warm-up
frames for auto-exposure settling, computes focus & exposure quality metrics,
and writes the JPEG (and optional PNG).

```sh
k2vision capture \
  --out /tmp/shot.jpg \
  --width 1600 --height 1200 \
  --warmup-frames 5 \
  [--gpio /sys/class/gpio/gpio162/value] \
  [--device /dev/v4l/by-id/sub-video2] \
  [--keep-power] [--no-power]
```

JSON response:
```json
{
  "ok": true,
  "device": "/dev/v4l/by-id/sub-video2",
  "width": 1600,
  "height": 1200,
  "bytes": 148320,
  "focus_score": 412.7,
  "mean_luma": 118.4,
  "clipped_dark_pct": 0.4,
  "clipped_bright_pct": 0.1,
  "out": "/tmp/shot.jpg"
}
```

### 3.2 `k2vision focus`
Scores a stack of `Z=image` inputs using Tenengrad gradient energy + Laplacian
variance (central ROI) and reports the sharpest focal Z height.

```sh
k2vision focus --sample 2.0=/tmp/z2.jpg --sample 4.0=/tmp/z4.jpg --sample 6.0=/tmp/z6.jpg
```

### 3.3 `k2vision calibrate-offset`
Detects printed calibration fiducial dot(s) against the build plate, returning
pixel centroids, self-calibrated `px_per_mm` (from a 2-dot pair of known
spacing, e.g. `10.0 mm`), and exact nozzle-to-camera `(offset_x, offset_y)`.

```sh
k2vision calibrate-offset \
  --image /tmp/dots.jpg \
  --dot1-mm 170,175 --dot2-mm 180,175 \
  --cam-pos-mm 175,196 \
  [--overlay /tmp/offset_overlay.png]
```

### 3.4 `k2vision analyze-pa`
Analyzes a sweep of printed 90° high-speed chevron corners (`PA = k_1 .. k_n`):

1. **Background flattening & filament contrast:** Estimates low-frequency
   illumination via wide separable box blur and computes signed luminance +
   chroma contrast against the local bed background.
2. **Segmentation:** Robust MAD/Otsu foreground mask with 3×3 morphological
   open/close to suppress textured-PEI speckle while preserving filament edges.
3. **Leg line fitting & ideal apex:** Finds the chevron ridge points on the
   outer steady-state regions of the two orthogonal legs (away from the corner
   accel/decel zone), fits both leg centerlines via IRLS, intersects them for
   the ideal geometric apex `(x_apex, y_apex)`, and measures steady-state line
   width `w_nom` (in pixels).
4. **Arc-length width profiling:** Samples perpendicular cross-sections at
   sub-pixel steps from `s = -4 mm` (approaching apex) through `s = 0` (apex)
   to `s = +4 mm` (exiting apex), measuring local line width `w(s)` and
   continuity.
5. **Per-chevron physical metrics:**
   - **Signed bulge index** `B(k) = (w_apex - w_nom) / w_nom` — transitions
     monotonically from `B > 0` (under-PA bulge) through `0` (ideal) to
     `B < 0` (over-PA pinch/void).
   - **Width uniformity RMSE** `U(k) = rms((w(s) - w_nom) / w_nom)` across the
     corner transition zone.
   - **Apex protrusion / rounding error** `A(k)`: signed radial error between
     the ideal intersection apex and actual outer material boundary.
   - **Starvation gap penalty** `G(k)`: fraction of cross-sections near the apex
     that drop below continuity threshold (flags over-PA breaks).
   - **Composite error** `E(k)` (convex bowl around true `k*`).
6. **Global sweep fit (sub-step precision):** Fits both a weighted linear
   zero-crossing on `B(k)` (monotonicity check) and a local quadratic minimum on
   `E(k)` across all valid chevrons, combines them with a confidence score
   (`0.0–1.0`), and writes an annotated diagnostic contact-sheet PNG.

### 3.5 `k2vision analyze-flow`
Analyzes stepped Extrusion Multiplier / Flow Ratio test patches (`m_1 .. m_n`,
e.g. `0.88 .. 1.08`), combining two complementary physical cues:

- **Mode `patch` (solid 2-layer raster patches at known line spacing):**
  - Measures **inter-line gap depth** (periodic dark valleys aligned with the
    raster direction at the known line spacing `s_mm`, detected via 1D projected
    periodogram/profile along the cross-raster axis) — high when under-extruded,
    drops to zero as lines fuse.
  - Measures **over-extrusion ridge roughness** (high-frequency cross-raster
    gradient/kurtosis & bright specular ridge peaks from squished plastic) — low
    when under/ideal, climbs sharply when over-extruded.
  - Locates the optimal flow ratio at the **knee** where inter-line valleys
    close just before ridge roughness escalates.
- **Mode `lines` (isolated parallel single lines at known pitch `pitch_mm`):**
  - Self-calibrates `px/mm` directly from center-to-center line pitch in the
    same image, measures sub-pixel optical line width `w_meas(m)` vs commanded
    `w_cmd`, and solves `w_meas(m*) = w_cmd` via linear regression across all
    flow steps.

---

## 4. Phased Bring-Up Plan

| Phase | Scope | Printer Needed? |
| --- | --- | --- |
| **Phase 0 (Now)** | Build `k2vision` Rust crate, synthetic textured-PEI + filament image test harness (PA chevrons, Flow patches & isolated lines, 2-dot offset, focus sweep), Nix ARMv7 static musl build + ABI/unit checks | **No** (100% offline) |
| **Phase 1 (Hardware Bring-Up)** | Deploy `k2vision`, take first real nozzle-cam snapshot over bed, check built-in LEDs & auto-exposure, run `focus` sweep (`Z=2..14 mm`), run 2-dot `calibrate-offset` to lock exact `(offset_x, offset_y, px_per_mm)` | Yes (idle bed, 2 dots) |
| **Phase 2 (Optical PA Calibration)** | Print compact 9-chevron PA strip, capture real frames, tune `analyze-pa` against real filament/PEI lighting, cross-check against visual inspection & `PA_CAL_STATIC` | Yes (1 PLA strip) |
| **Phase 3 (Optical Flow Ratio Calibration)** | Print compact 7-step flow patch/line strip, capture real frames, tune `analyze-flow` across PLA + PETG | Yes (1–2 strips) |
| **Phase 4 (Klipper & UI Integration)** | Add `k2-extras/k2_nozzle_cam.py`, `RUN_SAFE`-guarded `NOZZLE_CAM_SNAPSHOT` / `NOZZLE_CAM_PA_CAL` / `NOZZLE_CAM_FLOW_CAL` macros, automatic `hark_cfs_slots.json` updates, Mainsail diagnostic PNG viewer, and `PARITY-MASTER-PLAN.md` update | Yes (end-to-end test) |
