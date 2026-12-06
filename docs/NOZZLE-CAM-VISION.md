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
| **Lighting & AE** | Built-in coaxial white LEDs turn on automatically with `gpio162 = 0`; V4L2 AE (`exposure_auto=3`) needs `warmup_frames=10` (~2.0 s) on cold power-up and `3` on subsequent `--no-power` frames |
| **Live-calibrated geometry** | `offset_x ≈ -0.25 mm`, `offset_y ≈ -20.80 mm` (`±0.03 mm` repeatability across 4 independent prints; camera sits ~`20.8 mm` behind `+Y` and `0.25 mm` right `+X` of nozzle, pointing straight down with zero Z-parallax), `cam_rotation ≈ +1.2°`, sharpest focus at **`Z = 12.0 mm`** (`~48.5 px/mm`, FOV `33 × 25 mm`, bright coaxial-LED center `~16 × 14 mm`) |

*(Distinct from the chamber camera `1d6c:0103 CREALITY CAM` on `3-1:1.0` →
`/dev/v4l/by-id/main-video0` H.264 stream owned by `k2cam`.)*

---

## 2. Why Pure-Rust Classical CV (Not Black-Box Neural Nets)

1. **Resolution advantage:** At `1600×1200` and `Z = 12.0 mm` (`~48.5 px/mm`,
   i.e., **~20.6 µm/px**), a `0.45 mm` extrusion bead spans ~`22–40 px` —
   plenty of resolution for sub-pixel edge and geometry fitting.
2. **Sparkle-immune textured-PEI segmentation:** Textured black PEI under the
   coaxial white LED produces intense `220–255` specular glints (`5–14 px`) next
   to pitch-black valleys (`0–5`). `k2vision` applies an exact O(W·H) separable
   isotropic octagonal grayscale morphological opening (`erode → dilate`, `r = 7`
   at `1600×1200`, 99.5% circular) plus closing (`dilate → erode`), flattened
   against a single halo-free 2-pass masked IRLS 2D quadratic `open_luma`
   surface (`bright_fg = (open_luma - bg_open)+`, `dark_fg = (bg_open - close_luma)+`,
   plus border-neutralized opened chroma). Bare-PEI glints drop from `255` to
   `< 8` while opaque, dark, and colored/translucent filaments remain `150–230`
   SNR across PLA, PETG, ABS, ASA, and TPU.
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
Supports two zero-retract continuous PA patterns (`--mode nested` default, or `--mode chevron`):

- **Mode `nested` (default — single-layer closely nested speed-change hairpin zigzag):**
  1. Prints a compact single-layer (`~34 × 50 mm`, ~18 s) unbroken closely nested
     hairpin zigzag directly on the bed (`20 → 95 → 20 mm/s`, `ACCEL=5000`,
     `SCV=1.0`, `SMOOTH_TIME=0.02`, Input Shaper temporarily disabled and
     auto-restored in `finally:`). Each PA step prints a matched counter-propagating
     `+X` forward and `-X` return line `2.6 mm` apart.
  2. **Self-calibrating scale & tilt fit:** Locates both parallel lines via vertical
     projection, fits their shared camera rotation angle via Huber-IRLS, and
     self-calibrates `px_per_mm` directly from `2.6 mm` line spacing on every frame.
  3. **Illumination-cancelling double-difference:** Measures twin-normalized
     effective bead width (`peak_col = max(peak_top, peak_bot)`) across symmetric
     left (`L_win`) and right (`R_win`) transition windows (`±2.2..±7.8 mm`) and
     computes `bulge_index = 0.5 * ((w_top - w_bot)_L + (w_bot - w_top)_R) / w_steady`
     (10% trimmed mean). Comparing counter-propagating twins at the exact same
     image column cancels horizontal & vertical LED illumination gradients, bed
     tilt, and filament color/translucency bias while achieving 2× PA sensitivity
     (`bulge > 0` under-PA → `0` optimal → `bulge < 0` over-PA pinch/gap).
  4. Writes annotated overlay PNGs (green fitted centerlines, cyan transition boxes,
     orange/magenta detected decel/accel bead edges) and solves sub-step optimal PA
     by combining signed zero-crossing and local quadratic score minimum.
- **Mode `chevron` (unbroken 3-layer 90° continuous zigzag ribbon `/\/\/\/\`):**
  1. Uses sparkle-immune octagonal morphological opening (`open_gray`) and
     unbiased contiguous-span `sum(c)` per-slice ridge centroids with deterministic
     RANSAC leg fitting (`90.0° ± 0.9°`, `±3 px` apex repeatability).
  2. Measures steady-state leg width inside the bright coaxial-LED center (`s_eff_len`
     clamped to `0.32 * min(w,h)`) and radial apex bisector edges scanning outward
     from `peak_idx` at local FWHM (`apex_peak.max(c_nom)`).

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

## 4. Phased Bring-Up & Live Verification (`192.168.1.146`)

| Phase | Scope | Status |
| --- | --- | --- |
| **Phase 0 (Crate + Nix)** | `k2vision` pure-Rust crate (~840 KB stripped static ARMv7 musl ELF; zero OpenCV/NCNN), synthetic textured-PEI + specular-glint + bridged-dot + bisector-glare + nested lighting-tilt/dark-filament test suite (18/18 Rust tests), declarative Nix `k2vision-abi` & `k2vision-unit-tests` checks | **Done** (`e786b6d`..head) |
| **Phase 1 (Hardware Bring-Up & Offset)** | Verified `/dev/v4l/by-id/sub-video2`, `gpio162` RAII power-off, `NOZZLE_CAM_FOCUS_SWEEP` peak at `Z = 12–15 mm`, and live 2-dot `NOZZLE_CAM_CALIBRATE_OFFSET` with adaptive octagonal bridge splitting: **4/4** independent live prints across `Y = 130..270 mm` (`6 mm` & `7 mm` spacing) locked `offset_x = -0.25 ± 0.08 mm`, `offset_y = -20.80 ± 0.03 mm`, `cam_rotation = +1.3°`, `px_per_mm ≈ 48.5` (live `ok: true` on printer!) | **Live-verified** |
| **Phase 2 (Optical Flow Calibration)** | Live `NOZZLE_CAM_FLOW_CAL MODE=patch` (5 solid 2-layer `15×12 mm` raster patches across `0.88..1.04`, central 40% interior ROI) passed on the first run: symmetric defect bowl `0.224 → 0.186 → 0.151 → 0.149 → 0.235`, **`best_flow_ratio = 0.9705`**, **`confidence = 0.87`**, visually confirmed smooth at `0.96`, gaps at `0.88`, plowed ridges at `1.04`. Made `MODE=patch` the default (`MODE=lines` serpentine also verified self-calibrating `px_per_mm = 48.0–49.4` on all 5 stations). | **Live-verified** |
| **Phase 3 (Optical PA Calibration)** | Live `NOZZLE_CAM_PA_CAL MODE=nested` (default — single-layer zero-retract closely nested speed-change hairpin zigzag, `20 → 95 → 20 mm/s`, `ACCEL=5000`, `SCV=1.0`, `SMOOTH_TIME=0.02`, temporary Input Shaper disable/restore, 4-pass continuous prime, fresh 3×3 local Lagrange bed mesh at `140 °C`). On flat central-left PEI (`pa_nested_v3`, 8 steps `0.000..0.105`): **8/8 valid**, self-calibrated `50.0 ± 0.4 px/mm`, strictly monotonic `w_decel` (`36.7 → 36.6 → 32.8 → 31.0 → 29.2 → 26.8 → 20.2 → 13.2 px`), symmetric score bowl (`0.603 → 0.520 → 0.499 → 0.452 → 0.381 → 0.315 → 0.764 → 1.369`), **`ok: true`**, **`corr = -0.935`**, **`confidence = 0.77`**, **`best_pa = 0.0720`**, and **`zero_crossing_pa = 0.0771`** matching `PA_CAL_STATIC`'s **`0.0775`** to `0.0004` (`0.5%`). Full cold-start on-printer macro (`pa_nested_live3`, `X=215, Y=240`) also completed end-to-end with `ok: true` and automatic `_nozzle_cam_tmp` / shaper / kinematics restore (`MODE=chevron` continuous 3-layer 90° ribbon also kept as an explicit option, locking `90.0° ± 0.9°` on 8/8 frames). Note: run in the flat central bed region (`X=95, Y=70` default) rather than steep un-trammed bed edges (`-0.41 mm` right-edge warp) for uniform first-layer squish. | **Live-verified** |
| **Phase 4 (Klipper Integration)** | `k2-extras/k2_nozzle_cam.py` + `[k2_nozzle_cam]` in `tools/k2plus/make_k2plus_cfg.py` (`NOZZLE_CAM_POWER_OFF`, `NOZZLE_CAM_SNAPSHOT`, `NOZZLE_CAM_FOCUS_SWEEP`, `NOZZLE_CAM_CALIBRATE_OFFSET`, `NOZZLE_CAM_PA_CAL`, `NOZZLE_CAM_FLOW_CAL`), non-blocking reactor execution, cold-start `BED_MESH_CLEAR` + `140 °C` double cool-wipe + `Z_TILT_ADJUST` + local 3×3 adaptive Lagrange mesh (`_nozzle_cam_tmp`, auto-restored to `default`), shutdown/disconnect GPIO power-off guard, automatic shaper/kinematics/offset/heater restore in `finally:`, Mainsail-viewable overlay PNGs in `config/nozzle_cam/`, and `nix/deploy.py` `--checksum` rsync fix for epoch-mtime Nix store files. | **Done & Deployed** |
