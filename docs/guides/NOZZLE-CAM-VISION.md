# K2 Plus Open-Source Nozzle-Camera Optical Calibration (`k2vision`)

100% open-source, pure-Rust optical calibration and inspection pipeline for the Creality K2 Plus (`F008`) toolhead nozzle microscope — replacing Creality's closed `master-server` + `yolo_attention` + `EMdetection` + `cam_sub_app` stack with the native **`k2vision`** crate linked **directly in-process inside `k2klippy`** (and also exposed as the `k2vision` CLI applet inside `k2bin`).

Zero Creality daemons, zero cloud telemetry, zero OpenCV/NCNN C++ dependencies.

---

## 1. Verified Hardware (K2 Plus `F008`)

| Property | Measured Value |
| :--- | :--- |
| **Power control** | SoC `PF2` = `/sys/class/gpio/gpio162` (active-low: `0` = ON, `1` = OFF) |
| **USB hub port** | Internal EHCI hub port `1-1.2` (`usb-sunxi-ehci-1.2`) |
| **USB VID:PID / Product** | `32e6:9221` — `XWF-1080p6 Camera` |
| **Kernel driver** | Standard Linux `uvcvideo` |
| **Device symlink** | `/dev/v4l/by-id/sub-video*` (managed by BusyBox `mdev` via `/usr/libexec/k2-v4l-hotplug`) |
| **Capture formats** | Discrete `MJPG`: `1600×1200`, `1280×720`, `800×600`, `640×480`, `640×360` @ `5 fps` |
| **Lighting & AE** | Built-in coaxial white LEDs power on with `gpio162 = 0`; V4L2 AE (`exposure_auto=3`) needs `warmup_frames=10` (`~2.0 s`) on cold power-up and `3` on subsequent `--no-power` frames |
| **Live-calibrated geometry** | `offset_x ≈ -0.25 mm`, `offset_y ≈ -20.80 mm` (`±0.03 mm` repeatability across 4 independent prints; camera sits `~20.8 mm` behind `+Y` and `0.25 mm` right `+X` of nozzle, pointing straight down with zero Z-parallax), `cam_rotation ≈ +1.2°`, sharpest focus at **`Z = 12.0 mm`** (`~48.5 px/mm`, **`20.6 µm/px`**, FOV `33 × 25 mm`, bright coaxial-LED center `~16 × 14 mm`) |

*(Distinct from the chamber camera `1d6c:0103 CREALITY CAM` on `ehci0` → `/dev/v4l/by-id/main-video0` H.264 stream owned by `k2cam`.)*

---

## 2. Why Pure-Rust Classical CV (Not Black-Box Neural Nets)

1. **Resolution advantage:** At `1600×1200` and `Z = 12.0 mm` (`~48.5 px/mm`, **`~20.6 µm/px`**), a `0.45 mm` extrusion bead spans `~22–40 px` — ample resolution for sub-pixel edge and geometry fitting.
2. **Sparkle-immune textured-PEI segmentation:** Textured black PEI under the coaxial white LED produces intense `220–255` specular glints (`5–14 px`) next to pitch-black valleys (`0–5`). `k2vision` applies an exact $O(W \cdot H)$ separable isotropic octagonal grayscale morphological opening (`erode → dilate`, `r = 7` at `1600×1200`, `99.5%` circular) plus closing (`dilate → erode`), flattened against a halo-free 2-pass masked IRLS 2D quadratic `open_luma` surface (`bright_fg = (open_luma - bg_open)+`, `dark_fg = (bg_open - close_luma)+`, plus border-neutralized opened chroma). Bare-PEI glints drop from `255` to `< 8` while opaque, dark, and colored/translucent filaments remain `150–230` SNR across PLA, PETG, ABS, ASA, and TPU.
3. **Self-calibrating scale:** Known pattern spacing (parallel-line pitch or dot spacing) acts as an in-frame `px/mm` ruler, eliminating sensitivity to small Z focus variations.
4. **Transparent diagnostics & confidence gating:** Every run writes annotated summary PNGs/JPEGs under `config/nozzle_cam/` (viewable directly in Mainsail) showing fitted centerlines, detected edges, and per-candidate score curves. Low-confidence runs refuse to overwrite `hark_cfs_slots.json`.
5. **Zero dynamic dependencies:** Compiled directly into static ARMv7 NEON musl `k2bin` via `rust-lld` (`vld3.8` NEON luma/chroma unpack, `zune-jpeg`, `png`, `serde_json` — zero OpenCV or NCNN).

---

## 3. `k2vision` CLI & Subcommands

All subcommands emit structured JSON to `stdout` and return non-zero only on hard I/O or usage errors (low-confidence analyses return exit `0` with `"ok": false` and `"reason"` so Klipper macros handle them cleanly).

### 3.1 `k2vision capture`
Powers on `gpio162` (with RAII `Drop` guaranteeing power-off on exit/error unless `--keep-power` is requested during a multi-shot scan), waits for `/dev/v4l/by-id/sub-video*`, opens V4L2 `MJPG` at `1600×1200`, discards warm-up frames for auto-exposure settling, computes focus & exposure quality metrics, and writes the JPEG (and optional PNG).

```sh
k2vision capture \
  --out /tmp/shot.jpg \
  --width 1600 --height 1200 \
  --warmup-frames 5 \
  [--gpio /sys/class/gpio/gpio162/value] \
  [--device /dev/v4l/by-id/sub-video2] \
  [--keep-power] [--no-power]
```

### 3.2 `k2vision focus`
Scores a stack of `Z=image` inputs using Tenengrad gradient energy + Laplacian variance (central ROI) and reports the sharpest focal Z height:

```sh
k2vision focus --sample 10.0=/tmp/z10.jpg --sample 12.0=/tmp/z12.jpg --sample 14.0=/tmp/z14.jpg
```

### 3.3 `k2vision calibrate-offset`
Detects printed calibration fiducial dot(s) against the build plate, returning pixel centroids, self-calibrated `px_per_mm` (from a 2-dot pair of known spacing), and exact nozzle-to-camera `(offset_x, offset_y)`:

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
  1. Prints a compact single-layer (`~34 × 50 mm`, `~18 s`) unbroken hairpin zigzag directly on the bed (`20 → 95 → 20 mm/s`, `ACCEL=5000`, `SCV=1.0`, `SMOOTH_TIME=0.02`, Input Shaper temporarily disabled and auto-restored). Each PA step prints a matched counter-propagating `+X` forward and `-X` return line `2.6 mm` apart (`3.2 mm` at `0.8 mm` nozzle).
  2. Locates both parallel lines via vertical projection, fits shared camera rotation via Huber-IRLS, and self-calibrates `px_per_mm` from the pair spacing on every frame.
  3. Computes an **illumination-cancelling double-difference** `bulge_index = 0.5 * ((w_top - w_bot)_L + (w_bot - w_top)_R) / w_steady` across symmetric left/right transition windows (`10%` trimmed mean). Comparing counter-propagating twins at the same image column cancels LED gradients, bed tilt, and translucency bias while doubling PA sensitivity (`bulge > 0` under-PA → `0` optimal → `bulge < 0` over-PA pinch).
  4. Writes annotated overlay PNGs and solves sub-step optimal PA combining signed zero-crossing and local quadratic score minimum.
- **Mode `chevron` (unbroken 3-layer 90° zigzag ribbon `/\/\/\/\`):** Uses sparkle-immune octagonal morphological opening, unbiased ridge centroids, deterministic RANSAC leg fitting, and radial apex FWHM scoring.

### 3.5 `k2vision analyze-flow`
Analyzes stepped Extrusion Multiplier / Flow Ratio test patches (`m_1 .. m_n`, e.g. `0.88 .. 1.08`):

- **Mode `patch` (solid 3-layer cross-hatched raster patches):** Prints L0 (vertical anchor, `0.92 × base`), L1 (horizontal cross-bridge flattening bed texture), and L2 (vertical isolated top surface). Combines **inter-line gap depth** (periodic valleys at known raster pitch `s_mm`) with **over-extrusion ridge roughness** (high-frequency cross-raster gradient & specular ridge peaks) to find the exact fusion knee.
- **Mode `lines` (isolated parallel lines at known pitch):** Self-calibrates `px/mm` from line pitch and solves `w_meas(m*) = w_cmd` by linear regression.

---

## 4. Load-Cell + Camera Sensor Fusion & Automatic Print Pipelines

### 4.1 Unified `NOZZLE_CAM_PA_FUSED` & Multi-Nozzle Scaling (`0.2–1.2 mm`)
All optical macros (`NOZZLE_CAM_PA_CAL`, `NOZZLE_CAM_PA_FUSED`, `NOZZLE_CAM_FLOW_CAL`, `NOZZLE_CAM_CALIBRATE_OFFSET`, `SMART_PRIME_CAL`, `POST_PRINT_SURFACE_AUDIT`) read `[extruder] nozzle_diameter` (overridable via `NOZZLE=`) and scale bead width, layer height, line/patch spacing, and volumetric caps automatically.

Running load-cell + camera fusion in a single heat cycle (`NOZZLE_CAM_PA_FUSED` or `NOZZLE_CAM_PA_CAL USE_LOADCELL=1 MEASURE_FLOW=1`) eliminates blind spots of either sensor alone:
1. **Load-cell melt knee → optical speed cap:** Measures volumetric melt limit over the chute and caps optical print speed to `<= min(22, 0.85 × cap)` so large `0.6–0.8+ mm` nozzles never starve.
2. **Load-cell hydraulic time constant `τ_chute` → auto-bracketed optical sweep:** Centers and narrows the bed sweep automatically around `τ_chute × prior_scale`.
3. **Empirical `k_bed` self-calibration:** Computes `empirical_scale = PA_optical / τ_chute` and grades cross-sensor agreement (`strong`: `0.65–1.65`, `moderate`: `0.45–2.25`, else `divergent`). On a `0.8 mm` nozzle this measured `0.94` (vs. `1.34` on `0.4 mm` PLA), enabling accurate chute-only calibration on subsequent spool swaps.
4. **Transient local `3×3` Lagrange mesh + Z-squish check:** Probes `_nozzle_cam_tmp` at `140 °C` (auto-restoring `default` afterward) and reports `measured_width_mm`, `squish_ratio`, and estimated first-layer Z offset error (`est_z_error_mm`).

### 4.2 2-Stage Pre-Print `SMART_PRIME_CAL` (Hardened v4)
- **Zero-wait `PF2` pre-warm:** Powers `gpio162` before Stage 1's `5.0 s` `M106 S255` snap-off fan blast so USB enumeration and V4L2 auto-exposure settle in parallel (`0.0 s` added wait).
- **2-frame Zone A + Zone B solve (`k2vision::smart_prime`):** Captures Zone A (decoupling Layer-2 `flow_ratio` from first-layer `Z_ADJUST`) and Zone B (solving Carreau `(PA k0, pa_exponent)` + high-flow `flow_droop_beta`) with glare/U-turn hardening and cache invalidation on filament swaps, fuses them with Stage-1 `800 Hz` `CS1237` 2-state viscoelastic relaxation parameters, and saves EMA priors into `hark_cfs_slots.json`.
- **Post-camera anti-ooze recovery:** Retracts during capture and injects nozzle-scaled recovery extrusion directly into `_CREALITY_PRIME_LINE` so Layer 1 starts at full pressure.

### 4.3 Automatic Post-Print Top-Surface Audit (`POST_PRINT_SURFACE_AUDIT`)
- Enabled by default on normal print completion (`END_PRINT` `variable_surface_audit: 1`, skipped on `CANCEL_PRINT`).
- Positions the coaxial-LED microscope at `Z_cam = Z_top + 12.0 mm` (`48.5 px/mm`, `20.6 µm/px`) over the highest printed feature centroid, captures `config/nozzle_cam/post_print_audit.jpg`, isolates the top-plane coaxial-LED mask (`0.76 × p95`), and scores track fusion, inter-line gap ratio, and ridge roughness alongside `PRINT_MODEL_REPORT` (live K2 Plus calibration cube verified: **`verdict=well_fused`, `fusion=0.991`, `gap=0.28%`, `ridge=0.00%`**).

---

## 5. Live Hardware Verification Summary (K2 Plus `F008`)

| Milestone | Live-Verified Result |
| :--- | :--- |
| **Offset & Focus** | `/dev/v4l/by-id/sub-video2` + `gpio162` RAII power-off verified; `NOZZLE_CAM_FOCUS_SWEEP` peaks at `Z = 12.0 mm`; 4/4 live 2-dot prints locked `offset_x = -0.25 ± 0.08 mm`, `offset_y = -20.80 ± 0.03 mm`, `cam_rotation = +1.3°`, `48.5 px/mm`. |
| **Optical Flow (`MODE=patch`)** | `0.4 mm` symmetric defect bowl `0.224 → 0.149 → 0.235` (`best_flow_ratio = 0.9705`, `confidence = 0.87`); `0.8 mm` 3-layer cross-hatched tiles resolved clean fusion at `0.900` (`gap = 0.012`) vs plowed ridges at `0.960..1.080` while properly gating specular-clipped boundary tiles. |
| **Optical PA + Load-Cell Fusion** | Live `0.8 mm` `NOZZLE_CAM_PA_FUSED` solved melt knee `20.0 mm³/s`, load-cell `τ_chute = 0.0492 s`, and 7/7 nested optical frames (`SNR = 141–157`, `corr = -0.977`, `confidence = 0.83`, **`best_pa = 0.0461`**, `empirical_scale = 0.94` strong agreement). |
| **In-Process `k2klippy` Integration** | All optical macros, `SMART_PRIME_CAL` v4, and `POST_PRINT_SURFACE_AUDIT` run natively in-process with RAII `PF2` power-off across errors/shutdown/idle, `81.1%` crate line coverage, and Mainsail-viewable overlay PNGs in `config/nozzle_cam/`. |
